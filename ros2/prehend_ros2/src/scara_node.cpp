#include "prehend/kinematics/scara.hpp"
#include "prehend/version.hpp"
#include "prehend_ros2/srv/fk.hpp"
#include "prehend_ros2/srv/ik.hpp"

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>

using namespace std::chrono_literals;

namespace {

prehend::kinematics::Elbow parse_elbow(const std::string& s) {
  if (s == "right" || s == "Right" || s == "RIGHT") {
    return prehend::kinematics::Elbow::Right;
  }
  return prehend::kinematics::Elbow::Left;
}

}  // namespace

class ScaraNode final : public rclcpp::Node {
 public:
  ScaraNode() : Node("prehend_scara") {
    q_.t1 = declare_parameter<double>("t1", 0.2);
    q_.t2 = declare_parameter<double>("t2", 0.5);
    q_.z = declare_parameter<double>("z", 0.1);
    q_.t4 = declare_parameter<double>("t4", 0.0);
    L_.l1 = declare_parameter<double>("l1", 0.325);
    L_.l2 = declare_parameter<double>("l2", 0.275);

    joint_pub_ = create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);
    tcp_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("tcp_pose", 10);
    cmd_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        "joint_command", 10, [this](const sensor_msgs::msg::JointState::SharedPtr msg) { on_command(msg); });

    fk_srv_ = create_service<prehend_ros2::srv::Fk>(
        "fk", [this](const std::shared_ptr<prehend_ros2::srv::Fk::Request> req,
                     std::shared_ptr<prehend_ros2::srv::Fk::Response> res) { on_fk(req, res); });
    ik_srv_ = create_service<prehend_ros2::srv::Ik>(
        "ik", [this](const std::shared_ptr<prehend_ros2::srv::Ik::Request> req,
                     std::shared_ptr<prehend_ros2::srv::Ik::Response> res) { on_ik(req, res); });

    timer_ = create_wall_timer(20ms, [this]() { tick(); });
    RCLCPP_INFO(get_logger(), "prehend_scara ready (prehend %s)", prehend::version());
  }

 private:
  void on_command(const sensor_msgs::msg::JointState::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(mu_);
    for (std::size_t i = 0; i < msg->name.size() && i < msg->position.size(); ++i) {
      const auto& n = msg->name[i];
      const double v = msg->position[i];
      if (n == "t1" || n == "joint_1") q_.t1 = v;
      else if (n == "t2" || n == "joint_2") q_.t2 = v;
      else if (n == "z" || n == "joint_3") q_.z = v;
      else if (n == "t4" || n == "joint_4") q_.t4 = v;
    }
  }

  void on_fk(const std::shared_ptr<prehend_ros2::srv::Fk::Request> req,
             std::shared_ptr<prehend_ros2::srv::Fk::Response> res) {
    prehend::kinematics::Joints q{req->t1, req->t2, req->z, req->t4};
    const auto p = prehend::kinematics::fk(q, L_);
    res->x = p.x;
    res->y = p.y;
    res->z = p.z;
    res->yaw = p.yaw;
  }

  void on_ik(const std::shared_ptr<prehend_ros2::srv::Ik::Request> req,
             std::shared_ptr<prehend_ros2::srv::Ik::Response> res) {
    prehend::kinematics::Pose p{req->x, req->y, req->z, req->yaw};
    auto q = prehend::kinematics::ik(p, parse_elbow(req->elbow), L_);
    if (!q) {
      res->ok = false;
      res->fault = "unreachable_or_limits";
      return;
    }
    res->ok = true;
    res->t1 = q->t1;
    res->t2 = q->t2;
    res->z = q->z;
    res->t4 = q->t4;
    res->fault = "";
  }

  void tick() {
    prehend::kinematics::Joints q;
    {
      std::lock_guard<std::mutex> lock(mu_);
      q = q_;
    }
    const auto tcp = prehend::kinematics::fk(q, L_);

    sensor_msgs::msg::JointState js;
    js.header.stamp = now();
    js.name = {"t1", "t2", "z", "t4"};
    js.position = {q.t1, q.t2, q.z, q.t4};
    joint_pub_->publish(js);

    geometry_msgs::msg::PoseStamped pose;
    pose.header.stamp = js.header.stamp;
    pose.header.frame_id = "base_link";
    pose.pose.position.x = tcp.x;
    pose.pose.position.y = tcp.y;
    pose.pose.position.z = tcp.z;
    pose.pose.orientation.z = std::sin(tcp.yaw * 0.5);
    pose.pose.orientation.w = std::cos(tcp.yaw * 0.5);
    tcp_pub_->publish(pose);
  }

  prehend::kinematics::ArmLengths L_{};
  prehend::kinematics::Joints q_{};
  std::mutex mu_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr tcp_pub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr cmd_sub_;
  rclcpp::Service<prehend_ros2::srv::Fk>::SharedPtr fk_srv_;
  rclcpp::Service<prehend_ros2::srv::Ik>::SharedPtr ik_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ScaraNode>());
  rclcpp::shutdown();
  return 0;
}
