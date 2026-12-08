#include "prehend/cell/fsm.hpp"
#include "prehend/version.hpp"

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <memory>
#include <mutex>
#include <string>

using prehend::cell::CellFsm;
using prehend::cell::State;

class CellNode final : public rclcpp::Node {
 public:
  CellNode() : Node("prehend_cell") {
    state_pub_ = create_publisher<std_msgs::msg::String>("cell_state", 10);

    reset_srv_ = create_service<std_srvs::srv::Trigger>(
        "reset", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                        std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
          std::lock_guard<std::mutex> lock(mu_);
          auto r = fsm_.reset();
          res->success = r.ok;
          res->message = r.ok ? "homing" : r.error;
        });

    start_srv_ = create_service<std_srvs::srv::Trigger>(
        "start", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                        std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
          std::lock_guard<std::mutex> lock(mu_);
          if (fsm_.state == State::Boot) fsm_.request(State::Homing);
          if (fsm_.state == State::Homing) fsm_.request(State::Ready);
          auto r = fsm_.request(State::Running);
          res->success = r.ok;
          res->message = r.ok ? "running" : r.error;
        });

    pause_srv_ = create_service<std_srvs::srv::Trigger>(
        "pause", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                        std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
          std::lock_guard<std::mutex> lock(mu_);
          auto r = fsm_.request(State::Paused);
          res->success = r.ok;
          res->message = r.ok ? "paused" : r.error;
        });

    resume_srv_ = create_service<std_srvs::srv::Trigger>(
        "resume", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                         std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
          std::lock_guard<std::mutex> lock(mu_);
          fsm_.on_light_curtain(true);
          auto r = fsm_.request(State::Running);
          res->success = r.ok;
          res->message = r.ok ? "running" : r.error;
        });

    estop_srv_ = create_service<std_srvs::srv::Trigger>(
        "estop", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                        std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
          std::lock_guard<std::mutex> lock(mu_);
          auto r = fsm_.request(State::EStop);
          res->success = r.ok;
          res->message = r.ok ? "estop" : r.error;
        });

    timer_ = create_wall_timer(std::chrono::milliseconds(100), [this]() {
      std_msgs::msg::String msg;
      {
        std::lock_guard<std::mutex> lock(mu_);
        msg.data = prehend::cell::state_name(fsm_.state);
      }
      state_pub_->publish(msg);
    });

    // Boot into Ready for sim integration tests.
    fsm_.request(State::Homing);
    fsm_.request(State::Ready);
    RCLCPP_INFO(get_logger(), "prehend_cell ready (prehend %s)", prehend::version());
  }

 private:
  CellFsm fsm_;
  std::mutex mu_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr pause_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr resume_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr estop_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CellNode>());
  rclcpp::shutdown();
  return 0;
}
