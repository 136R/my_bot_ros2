// scan_deskew_node — /scan 运动去畸变：/scan → /scan_deskewed（网格与原始 scan 完全相同）
//
// C1 一帧约 100 ms，车在动时帧内各束的位姿不同。按每束真实采样时刻插值 odom→laser 位姿，
// 把所有点挪到"本帧最晚一束"时刻的 laser_frame 下，再按原始角度网格重新分格（同格取最近点）。
//
// 每束真实采样时刻经实机实测标定（2026-10-20 实机两次：倒序，c = +30 / +34 ms）：
//   reverse_order=true：  t_i = stamp + time_offset + (M-1-i)·time_increment   （序号越大越早）
//   reverse_order=false： t_i = stamp + time_offset + i·time_increment
// 换雷达 / scan_mode / angle_compensate 必须重新标定。
//
// 倾斜丢帧：过门槛时车身前后/左右歪，2D 雷达会打到地面，在图里留下弧形假墙。
// IMU 的 roll/pitch（减去平地偏差）任一超过 tilt_threshold_deg，从倾斜到恢复后
// tilt_hold_s 内开始的帧整帧不发布。
#include <atomic>
#include <cmath>
#include <limits>
#include <memory>
#include <string>

#include "laser_geometry/laser_geometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Transform.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

class ScanDeskew : public rclcpp::Node
{
public:
  ScanDeskew()
  : Node("scan_deskew")
  {
    fixed_frame_ = declare_parameter<std::string>("fixed_frame", "odom");
    time_offset_ = declare_parameter<double>("time_offset", 0.032);
    reverse_order_ = declare_parameter<bool>("reverse_order", true);
    tf_wait_ = declare_parameter<double>("tf_wait", 0.1);
    tilt_threshold_ = declare_parameter<double>("tilt_threshold_deg", 8.0) * M_PI / 180.0;
    tilt_hold_ = declare_parameter<double>("tilt_hold_s", 0.3);
    roll_offset_ = declare_parameter<double>("roll_offset_deg", 0.0) * M_PI / 180.0;
    pitch_offset_ = declare_parameter<double>("pitch_offset_deg", 0.0) * M_PI / 180.0;

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    pub_ = create_publisher<sensor_msgs::msg::LaserScan>("scan_deskewed", rclcpp::SensorDataQoS());
    sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "scan", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::ConstSharedPtr msg) {onScan(*msg);});

    // IMU 单独一个回调组：onScan 等 TF 最多 tf_wait，同线程的话 IMU 会积压丢包
    rclcpp::SubscriptionOptions imu_opts;
    imu_opts.callback_group = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      "imu_broad/imu", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Imu::ConstSharedPtr msg) {onImu(*msg);}, imu_opts);
  }

private:
  void onImu(const sensor_msgs::msg::Imu & imu)
  {
    tf2::Quaternion q;
    tf2::fromMsg(imu.orientation, q);
    double roll, pitch, yaw;
    tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
    if (std::abs(roll - roll_offset_) > tilt_threshold_ ||
      std::abs(pitch - pitch_offset_) > tilt_threshold_)
    {
      last_tilt_ns_ = rclcpp::Time(imu.header.stamp).nanoseconds();
    }
  }

  void onScan(const sensor_msgs::msg::LaserScan & in)
  {
    const size_t m = in.ranges.size();
    if (m < 2) {
      return;
    }
    const double dt = in.time_increment;
    const rclcpp::Time stamp(in.header.stamp);

    // 本帧最早一束在 stamp + time_offset；它若早于"最近一次倾斜 + hold"就整帧丢
    const int64_t last_tilt = last_tilt_ns_;
    if (last_tilt > 0) {
      const double since = (stamp.nanoseconds() - last_tilt) * 1e-9 + time_offset_;
      if (since < tilt_hold_) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "车身倾斜，丢弃扫描帧");
        return;
      }
    }

    // laser_geometry 认为第 0 束在 header.stamp、第 i 束在 stamp + i·time_increment。
    // 倒序时第 0 束最晚：把 stamp 挪到第 0 束的真实时刻，time_increment 取负。
    sensor_msgs::msg::LaserScan s = in;
    const double first = reverse_order_ ? time_offset_ + (m - 1) * dt : time_offset_;
    s.header.stamp = stamp + rclcpp::Duration::from_seconds(first);
    s.time_increment = reverse_order_ ? -dt : dt;

    // 参考时刻 = 本帧最晚一束；等首尾两个时刻的 TF 都到
    const rclcpp::Time t_first(s.header.stamp);
    const rclcpp::Time t_last = t_first + rclcpp::Duration::from_seconds((m - 1) * s.time_increment);
    const rclcpp::Time t_ref = t_first > t_last ? t_first : t_last;
    const auto wait = rclcpp::Duration::from_seconds(tf_wait_);
    std::string err;
    if (!tf_buffer_->canTransform(fixed_frame_, in.header.frame_id, t_first, wait, &err) ||
      !tf_buffer_->canTransform(fixed_frame_, in.header.frame_id, t_last, wait, &err))
    {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "TF 未就绪，本帧原样转发: %s", err.c_str());
      pub_->publish(in);
      return;
    }

    sensor_msgs::msg::PointCloud2 cloud;
    tf2::Transform ref;
    try {
      projector_.transformLaserScanToPointCloud(fixed_frame_, s, cloud, *tf_buffer_, -1.0,
        laser_geometry::channel_option::Intensity);
      // fixed_frame → 参考时刻的 laser_frame
      tf2::fromMsg(tf_buffer_->lookupTransform(in.header.frame_id, fixed_frame_, t_ref).transform, ref);
    } catch (const std::exception & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "去畸变失败，本帧原样转发: %s", e.what());
      pub_->publish(in);
      return;
    }

    // 按原始角度网格重新分格
    sensor_msgs::msg::LaserScan out = in;
    out.header.stamp = t_ref;
    out.time_increment = 0.0;   // 已全部对齐到 t_ref
    std::fill(out.ranges.begin(), out.ranges.end(), std::numeric_limits<float>::infinity());
    std::fill(out.intensities.begin(), out.intensities.end(), 0.0f);
    sensor_msgs::PointCloud2ConstIterator<float> ix(cloud, "x"), iy(cloud, "y"), iz(cloud, "z");
    sensor_msgs::PointCloud2ConstIterator<float> ii(cloud, "intensity");
    for (; ix != ix.end(); ++ix, ++iy, ++iz, ++ii) {
      const tf2::Vector3 p = ref * tf2::Vector3(*ix, *iy, *iz);
      const double r = std::hypot(p.x(), p.y());
      const long k = std::lround((std::atan2(p.y(), p.x()) - in.angle_min) / in.angle_increment);
      // 角度跨过 ±π 时折回网格
      const long n = static_cast<long>(m);
      const long kk = ((k % n) + n) % n;
      if (r < out.ranges[kk]) {
        out.ranges[kk] = static_cast<float>(r);
        if (!out.intensities.empty()) {
          out.intensities[kk] = *ii;
        }
      }
    }
    pub_->publish(out);
  }

  std::string fixed_frame_;
  double time_offset_;
  bool reverse_order_;
  double tf_wait_;
  double tilt_threshold_;
  double tilt_hold_;
  double roll_offset_;
  double pitch_offset_;
  std::atomic<int64_t> last_tilt_ns_{0};
  laser_geometry::LaserProjection projector_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 2);
  auto node = std::make_shared<ScanDeskew>();   // 执行器只持弱引用，节点要自己留住
  exec.add_node(node);
  exec.spin();
  rclcpp::shutdown();
  return 0;
}
