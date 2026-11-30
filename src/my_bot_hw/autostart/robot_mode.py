#!/usr/bin/env python3
"""模式管家：导航模式（定位 + 导航 + 任务层）和建图模式（只起建图）二选一，供 APP 切换。

由 robot_autostart.sh 起，接管原来脚本里的 slam、task 两条 launch；底盘和 APP 后端不归它管。
只在 127.0.0.1:8091 开 HTTP 口，APP 后端的 /mode/* 原样转发过来（:8090 是任务层的）：

  GET  /status         当前模式、正在做哪一步、出错原因
  POST /start_mapping  停任务层和导航 → 停定位 → 起建图
  POST /save {name}    后台调 save_map.sh（几秒到几十秒），结果看 status 的 saved / save_error
  POST /finish         记下车在图里的位置 → 停建图 → 用新图起定位（带上这个位置）→ 起任务层
  POST /cancel         不存图，回到原来那张图（车的位置要在 APP 上重定位）

模式不存盘：断电或重启服务后一律从导航模式起。
"""

import argparse
import json
import math
import os
import signal
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
import tf2_ros
from ament_index_python.packages import get_package_prefix
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time

PORT = 8091
MAPS_ROOT = os.path.expanduser('~/.maps')
SAVE_MAP = os.path.join(get_package_prefix('my_bot_slam'), 'lib', 'my_bot_slam', 'save_map.sh')
LOC_SETTLE_SEC = 5.0        # 起定位后等多久再起任务层，同原 robot_autostart.sh 的 sleep 5
FIRST_MAP_TIMEOUT_SEC = 60.0
STOP_TIMEOUT_SEC = 15.0     # 一条 launch 收到 SIGINT 后最多等这么久，再整组 SIGKILL


class Launch:
    """一条 ros2 launch，自成一个进程组：关的时候先 SIGINT 让它按顺序关，超时再整组强杀，不留孤儿。"""

    def __init__(self, name, args):
        self.name = name
        self.proc = subprocess.Popen(['ros2', 'launch', *args], start_new_session=True)

    def alive(self):
        return self.proc.poll() is None

    def signal(self, sig):
        try:
            os.killpg(self.proc.pid, sig)
        except ProcessLookupError:
            pass

    def wait_stopped(self, timeout):
        try:
            self.proc.wait(timeout)
        except subprocess.TimeoutExpired:
            pass
        # launch 自己退了，组里也可能还剩忽略 SIGINT 的子节点
        self.signal(signal.SIGKILL)
        self.proc.wait()


def stop_all(launches):
    """并行关：先全发 SIGINT 再逐个等，总耗时取最慢的那条而不是相加。"""
    launches = [l for l in launches if l is not None]
    for l in launches:
        l.signal(signal.SIGINT)
    for l in launches:
        l.wait_stopped(STOP_TIMEOUT_SEC)


def valid_map_name(name):
    """与 save_map.sh、后端 /saveMapEdit 同一套规则；返回出错原因，合法返回 None。"""
    if not name:
        return '地图名不能为空'
    if name == 'map':
        return '"map" 是保留名，换一个'
    if '/' in name or '..' in name or any(c.isspace() for c in name):
        return '地图名不能含 /、.. 或空格'
    if os.path.exists(os.path.join(MAPS_ROOT, name)):
        return f'已经有一张叫 "{name}" 的地图了，换个名字'
    return None


class RobotMode(Node):
    def __init__(self, sim):
        super().__init__('robot_mode')
        self.sim = sim
        self.lock = threading.Lock()     # 保护下面这些状态；切换/存图本身在后台线程里跑
        self.mode = 'navigation'
        self.busy = None                 # None / 'switching' / 'saving'
        self.step = ''
        self.error = ''
        self.saved = None                # 这次建图已存下的最新地图名，finish 用它
        self.save_error = ''             # 上一次存图失败的原因；和 error 分开，APP 在保存框里显示它
        self.mapping_since = None
        self.mapping_progress = None
        self.need_reloc = False          # 回到导航时没能把车的位置带过去
        self.slam = None
        self.task = None
        self.closing = False             # 正在退出：后台线程别再起新 launch，否则会成孤儿

        self.map_count = 0               # 收到的 /map 帧数，判断"建图已出第一帧"
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self._on_map, qos)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

    # ---------- 状态 ----------

    def _on_map(self, _msg):
        self.map_count += 1

    def _set(self, **kw):
        with self.lock:
            for k, v in kw.items():
                setattr(self, k, v)
        if kw.get('step'):
            self.get_logger().info(kw['step'])

    def status(self):
        with self.lock:
            return {
                'mode': self.mode,
                'busy': self.busy,
                'step': self.step,
                'error': self.error,
                'saved': self.saved,
                'save_error': self.save_error,
                'mapping_elapsed_sec': (int(time.monotonic() - self.mapping_since)
                                        if self.mapping_since is not None else None),
                'mapping_progress': self.mapping_progress,
                'need_reloc': self.need_reloc,
            }

    def _claim(self, want_mode, busy):
        """抢占：模式不对或正忙就拒绝，返回出错原因；抢到返回 None。"""
        with self.lock:
            if self.busy:
                return '正在切换或存图，等它做完'
            if self.mode != want_mode:
                return '现在是建图模式' if self.mode == 'mapping' else '现在不是建图模式'
            self.busy = busy
            self.error = ''
            return None

    # ---------- 启停 ----------

    def _slam_args(self, mode, start_pose=None):
        args = ['my_bot_slam', 'slam.launch.py', f'mode:={mode}']
        if self.sim:
            args.append('use_sim_time:=true')
        if start_pose is not None:
            args.append('start_pose:=' + ','.join(f'{v:.4f}' for v in start_pose))
        return args

    def _task_args(self):
        args = ['my_bot_task', 'task.launch.py']
        args.append('use_sim_time:=true' if self.sim else 'path_valid_service:=/path_center_check')
        return args

    def _launch(self, name, args):
        if self.closing:
            raise RuntimeError('正在退出')
        return Launch(name, args)

    def start_navigation(self, start_pose=None):
        self._set(step='启动定位')
        self.slam = self._launch('slam', self._slam_args('localization', start_pose))
        time.sleep(LOC_SETTLE_SEC)
        self._set(step='启动导航、任务层')
        self.task = self._launch('task', self._task_args())

    def stop_navigation(self):
        self._set(step='停止导航、任务层和定位')
        stop_all([self.task, self.slam])
        self.task = self.slam = None

    def _robot_pose(self):
        """车在 map 坐标系里的位置 (x, y, yaw)；查不到返回 None。"""
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_footprint', Time(),
                                                timeout=Duration(seconds=2.0))
        except Exception as exc:  # noqa: BLE001 - 任何 TF 异常都按"带不过去"处理
            self.get_logger().warn(f'查不到车的位置，回到导航后要重定位：{exc}')
            return None
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return (t.transform.translation.x, t.transform.translation.y, yaw)

    # ---------- 四个动作（都在后台线程里跑） ----------

    def do_start_mapping(self):
        stage = 0
        self._set(mapping_progress={'stage': stage, 'failed': False, 'recovery': None})
        try:
            self.stop_navigation()
            stage = 1
            self._set(step='启动建图',
                      mapping_progress={'stage': stage, 'failed': False, 'recovery': None})
            self.map_count = 0
            self.slam = self._launch('slam', self._slam_args('mapping'))
            stage = 2
            self._set(step='等待第一帧地图',
                      mapping_progress={'stage': stage, 'failed': False, 'recovery': None})
            deadline = time.monotonic() + FIRST_MAP_TIMEOUT_SEC
            while self.map_count == 0:
                if not self.slam.alive():
                    raise RuntimeError('建图程序启动后自己退出了，看 journalctl -u robot')
                if time.monotonic() > deadline:
                    raise RuntimeError(f'{FIRST_MAP_TIMEOUT_SEC:.0f} 秒内没等到第一帧地图（雷达在转吗？）')
                time.sleep(0.5)
            self._set(mode='mapping', saved=None, need_reloc=False, mapping_since=time.monotonic(),
                      step='', mapping_progress={'stage': 3, 'failed': False, 'recovery': None})
        except Exception as exc:  # noqa: BLE001 - 失败一律退回导航模式，不能把车晾在半路
            self.get_logger().error(f'切到建图失败：{exc}')
            self._set(error=str(exc), mapping_progress={
                'stage': stage, 'failed': True, 'recovery': 'recovering'})
            try:
                stop_all([self.task, self.slam])
                self.task = self.slam = None
                self.start_navigation()
                self._set(need_reloc=True, step='', mapping_progress={
                    'stage': stage, 'failed': True, 'recovery': 'recovered'})
            except Exception as recovery_exc:  # noqa: BLE001
                self.get_logger().error(f'恢复导航失败：{recovery_exc}')
                self._set(error=f'{exc}\n恢复导航失败：{recovery_exc}', step='',
                          mapping_progress={'stage': stage, 'failed': True, 'recovery': 'failed'})
        finally:
            self._set(busy=None)

    def do_finish(self, cancel):
        self._set(mapping_progress=None)
        try:
            pose = None if cancel else self._robot_pose()
            self._set(step='停止建图')
            stop_all([self.slam])
            self.slam = None
            self.start_navigation(pose)
            self._set(mode='navigation', saved=None, mapping_since=None, step='',
                      need_reloc=pose is None)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'切回导航失败：{exc}')
            self._set(mode='navigation', mapping_since=None, step='',
                      error=f'切回导航失败：{exc}')
        finally:
            self._set(busy=None)

    def save(self, name):
        """检查名字、抢占后在后台存图，返回出错原因；开始存了返回 None。
        不同步等：存图要几十秒，HTTP 请求挂这么久，中间一层超时就会丢掉结果。"""
        reason = valid_map_name(name)
        if reason:
            return reason
        err = self._claim('mapping', 'saving')
        if err:
            return err
        self._set(save_error='', step=f'保存地图 "{name}"')
        threading.Thread(target=self._do_save, args=(name,), daemon=True).start()
        return None

    def _do_save(self, name):
        try:
            # save_map.sh 里的 ros2 topic 命令要 daemon；WSL 下 daemon 没起时会挂 133 s 才失败
            subprocess.run(['ros2', 'daemon', 'start'], capture_output=True, timeout=20)
            r = subprocess.run([SAVE_MAP, name], capture_output=True, text=True, timeout=180)
            out = (r.stdout + r.stderr).strip()
            self.get_logger().info(f'save_map.sh 输出：\n{out}')
            if r.returncode == 0:
                self._set(saved=name)
            else:
                tail = '\n'.join(out.splitlines()[-4:])
                self._set(save_error=f'存图失败：{tail}')
        except subprocess.TimeoutExpired:
            self._set(save_error='存图超时（3 分钟）')
        finally:
            self._set(busy=None, step='')

    def shutdown(self):
        self.closing = True
        deadline = time.monotonic() + STOP_TIMEOUT_SEC
        while self.status()['busy'] == 'switching' and time.monotonic() < deadline:
            time.sleep(0.2)
        stop_all([self.task, self.slam])


def make_handler(rm):
    class Handler(BaseHTTPRequestHandler):
        def _reply(self, code, body):
            data = json.dumps(body, ensure_ascii=False).encode()
            self.send_response(code)
            self.send_header('Content-Type', 'application/json; charset=utf-8')
            self.send_header('Content-Length', str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            if self.path == '/status':
                self._reply(200, rm.status())
            else:
                self._reply(404, {'error': 'not found'})

        def do_POST(self):
            length = int(self.headers.get('Content-Length') or 0)
            try:
                body = json.loads(self.rfile.read(length) or b'{}')
            except ValueError:
                self._reply(400, {'error': 'invalid json'})
                return
            if self.path == '/save':
                err = rm.save(str(body.get('name', '')).strip())
                self._reply(409 if err else 200, {'error': err} if err else {'ok': True})
                return
            actions = {
                '/start_mapping': ('navigation', rm.do_start_mapping, ()),
                '/finish': ('mapping', rm.do_finish, (False,)),
                '/cancel': ('mapping', rm.do_finish, (True,)),
            }
            if self.path not in actions:
                self._reply(404, {'error': 'not found'})
                return
            want, fn, args = actions[self.path]
            if self.path == '/finish' and not rm.status()['saved']:
                self._reply(409, {'error': '还没存过图，先保存地图'})
                return
            err = rm._claim(want, 'switching')
            if err:
                self._reply(409, {'error': err})
                return
            threading.Thread(target=fn, args=args, daemon=True).start()
            self._reply(200, {'ok': True})

        def log_message(self, *_):
            pass   # 前端每秒轮询 /status，不刷 journal

    return Handler


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--sim', action='store_true', help='仿真：launch 带 use_sim_time:=true')
    opts = parser.parse_args()

    rclpy.init()
    rm = RobotMode(opts.sim)
    threading.Thread(target=rclpy.spin, args=(rm,), daemon=True).start()
    server = ThreadingHTTPServer(('127.0.0.1', PORT), make_handler(rm))
    threading.Thread(target=server.serve_forever, daemon=True).start()

    def on_signal(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, on_signal)

    try:
        rm._claim('navigation', 'switching')   # 开机这几秒也算切换中，挡住 APP 的请求
        try:
            rm.start_navigation()
        finally:
            rm._set(busy=None, step='')
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        rm.shutdown()
        rm.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
