#include <chrono>
#include <cstdlib>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "go_to_goal_cpp/action/go_to_goal.hpp"

using namespace std::chrono_literals;

class GoToGoalClient : public rclcpp::Node
{
public:
  using GoToGoal = go_to_goal_cpp::action::GoToGoal;
  using GoalHandle = rclcpp_action::ClientGoalHandle<GoToGoal>;

  GoToGoalClient(double goal_x, double goal_y, bool auto_cancel)
  : Node("go_to_goal_client"),
    goal_x_(goal_x),
    goal_y_(goal_y),
    auto_cancel_(auto_cancel)
  {
    client_ = rclcpp_action::create_client<GoToGoal>(this, "go_to_goal");

    timer_ = this->create_wall_timer(
      1s,
      std::bind(&GoToGoalClient::send_goal, this));
  }

private:
  rclcpp_action::Client<GoToGoal>::SharedPtr client_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::TimerBase::SharedPtr cancel_timer_;
  GoalHandle::SharedPtr goal_handle_;
  double goal_x_;
  double goal_y_;
  bool auto_cancel_;

  void send_goal()
  {
    timer_->cancel();

    if (!client_->wait_for_action_server(5s)) {
      RCLCPP_ERROR(this->get_logger(), "Action server not available");
      rclcpp::shutdown();
      return;
    }

    auto goal_msg = GoToGoal::Goal();
    goal_msg.x = goal_x_;
    goal_msg.y = goal_y_;

    RCLCPP_INFO(this->get_logger(), "Sending goal: x=%.2f y=%.2f", goal_msg.x, goal_msg.y);

    auto options = rclcpp_action::Client<GoToGoal>::SendGoalOptions();

    options.goal_response_callback =
      [this](GoalHandle::SharedPtr goal_handle)
      {
        if (!goal_handle) {
          RCLCPP_ERROR(this->get_logger(), "Goal rejected by server");
          return;
        }

        goal_handle_ = goal_handle;
        RCLCPP_INFO(this->get_logger(), "Goal accepted by server");

        if (auto_cancel_) {
          cancel_timer_ = this->create_wall_timer(
            3s,
            [this]() {
              cancel_timer_->cancel();
              if (goal_handle_) {
                RCLCPP_WARN(this->get_logger(), "Sending cancel request...");
                client_->async_cancel_goal(goal_handle_);
              }
            });
        }
      };

    options.feedback_callback =
      [this](GoalHandle::SharedPtr,
             const std::shared_ptr<const GoToGoal::Feedback> feedback)
      {
        RCLCPP_INFO(
          this->get_logger(),
          "Feedback: x=%.2f y=%.2f remaining=%.2f",
          feedback->current_x,
          feedback->current_y,
          feedback->distance_remaining);
      };

    options.result_callback =
      [this](const GoalHandle::WrappedResult & result)
      {
        switch (result.code) {
          case rclcpp_action::ResultCode::SUCCEEDED:
            RCLCPP_INFO(this->get_logger(), "Result: %s", result.result->message.c_str());
            break;
          case rclcpp_action::ResultCode::ABORTED:
            RCLCPP_ERROR(this->get_logger(), "Result: %s", result.result->message.c_str());
            break;
          case rclcpp_action::ResultCode::CANCELED:
            RCLCPP_WARN(this->get_logger(), "Result: %s", result.result->message.c_str());
            break;
          default:
            RCLCPP_WARN(this->get_logger(), "Unknown result code");
            break;
        }
        rclcpp::shutdown();
      };

    client_->async_send_goal(goal_msg, options);
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  if (argc < 3 || argc > 4) {
    std::cerr << "Usage: ros2 run go_to_goal_cpp go_to_goal_client <x> <y> [cancel]" << std::endl;
    return 1;
  }

  double x = std::atof(argv[1]);
  double y = std::atof(argv[2]);
  bool auto_cancel = false;

  if (argc == 4) {
    std::string mode = argv[3];
    if (mode == "cancel") {
      auto_cancel = true;
    }
  }

  rclcpp::spin(std::make_shared<GoToGoalClient>(x, y, auto_cancel));
  rclcpp::shutdown();
  return 0;
}
