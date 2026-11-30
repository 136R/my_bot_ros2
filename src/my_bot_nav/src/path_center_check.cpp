// 按"车中心格子"判断路线还能不能走，替代 planner_server 的 /is_path_valid。
// planner_server 自带的检查用整个车身轮廓 + footprint_padding 去碰墙格子，SmacPlanner2D 只看
// 中心格子 —— 标准不一致，刚规划出的路线（尤其过 40cm 口子）就被判撞墙，BT 每秒都重规划。
// 这里改成和规划器同一标准：从车最近的路线点往后，中心格子是墙或贴墙区（>=253）就判走不通。
// bt_navigator 启动时传 path_valid_service:=/path_center_check，BT 里的 IsPathValid 就会来问这里。
// 原为 Python 节点；Python 收 /tf（每秒 160+ 条）实机吃近半个核，故改 C++。

#include <limits>
#include <memory>

#include "nav2_msgs/msg/costmap.hpp"
#include "nav2_msgs/srv/is_path_valid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace
{
constexpr unsigned char INSCRIBED = 253;  // 253 贴墙区、254 墙；255 未知不算（与 allow_unknown: true 一致）
constexpr unsigned char NO_INFO = 255;
}  // namespace

class PathCenterCheck : public rclcpp::Node
{
public:
  PathCenterCheck()
  : Node("path_center_check")
  {
    tf_buf_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buf_);
    costmap_sub_ = create_subscription<nav2_msgs::msg::Costmap>(
      "/global_costmap/costmap_raw", rclcpp::QoS(1).reliable().transient_local(),
      [this](nav2_msgs::msg::Costmap::SharedPtr msg) {costmap_ = msg;});
    srv_ = create_service<nav2_msgs::srv::IsPathValid>(
      "/path_center_check",
      [this](const std::shared_ptr<nav2_msgs::srv::IsPathValid::Request> req,
      std::shared_ptr<nav2_msgs::srv::IsPathValid::Response> res) {check(*req, *res);});
  }

private:
  void check(const nav2_msgs::srv::IsPathValid::Request & req,
    nav2_msgs::srv::IsPathValid::Response & res)
  {
    res.is_valid = false;
    const auto & poses = req.path.poses;
    const auto m = costmap_;
    if (poses.empty() || !m) {
      return;
    }

    // 从离车最近的路线点开始查，走过的不管；查不到车位置就从头查
    size_t start = 0;
    try {
      const auto tf = tf_buf_->lookupTransform(
        m->header.frame_id, "base_footprint", tf2::TimePointZero);
      const double rx = tf.transform.translation.x, ry = tf.transform.translation.y;
      double best = std::numeric_limits<double>::infinity();
      for (size_t i = 0; i < poses.size(); ++i) {
        const double dx = poses[i].pose.position.x - rx, dy = poses[i].pose.position.y - ry;
        const double d = dx * dx + dy * dy;
        if (d < best) {  // 严格小于：距离相同取第一个
          best = d;
          start = i;
        }
      }
    } catch (const tf2::TransformException &) {
    }

    const double res_m = m->metadata.resolution;
    const double ox = m->metadata.origin.position.x, oy = m->metadata.origin.position.y;
    const int w = static_cast<int>(m->metadata.size_x), h = static_cast<int>(m->metadata.size_y);
    for (size_t k = start; k < poses.size(); ++k) {
      // 向零取整，与原 Python 版 int() 一致
      const int i = static_cast<int>((poses[k].pose.position.x - ox) / res_m);
      const int j = static_cast<int>((poses[k].pose.position.y - oy) / res_m);
      if (!(0 <= i && i < w && 0 <= j && j < h)) {
        return;
      }
      const unsigned char c = m->data[j * w + i];
      if (INSCRIBED <= c && c < NO_INFO) {
        return;
      }
    }
    res.is_valid = true;
  }

  std::shared_ptr<tf2_ros::Buffer> tf_buf_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<nav2_msgs::msg::Costmap>::SharedPtr costmap_sub_;
  rclcpp::Service<nav2_msgs::srv::IsPathValid>::SharedPtr srv_;
  nav2_msgs::msg::Costmap::SharedPtr costmap_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PathCenterCheck>());
  rclcpp::shutdown();
  return 0;
}
