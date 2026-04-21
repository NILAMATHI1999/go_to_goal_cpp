#include <chrono>
#include <cmath>
#include <memory>
#include <thread>
#include <algorithm>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "go_to_goal_cpp/action/go_to_goal.hpp"

using namespace std::chrono_literals;

class GoToGoalServer : public rclcpp::Node
{
public:
  using GoToGoal = go_to_goal_cpp::action::GoToGoal;
  using GoalHandle = rclcpp_action::ServerGoalHandle<GoToGoal>;

  GoToGoalServer()
  : Node("go_to_goal_server")
  {
    action_server_ = rclcpp_action::create_server<GoToGoal>(
      this,
      "go_to_goal",
      std::bind(&GoToGoalServer::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
      std::bind(&GoToGoalServer::handle_cancel, this, std::placeholders::_1),
      std::bind(&GoToGoalServer::handle_accepted, this, std::placeholders::_1)
    );

    RCLCPP_INFO(this->get_logger(), "GoToGoal server started");
  }

private:
  rclcpp_action::Server<GoToGoal>::SharedPtr action_server_;

  rclcpp_action::GoalResponse handle_goal(
    const rclcpp_action::GoalUUID &,
    std::shared_ptr<const GoToGoal::Goal> goal)
  {
    RCLCPP_INFO(this->get_logger(), "Received goal: x=%.2f y=%.2f", goal->x, goal->y);
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handle_cancel(const std::shared_ptr<GoalHandle>)
  {
    RCLCPP_WARN(this->get_logger(), "Cancel request accepted");
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handle_accepted(const std::shared_ptr<GoalHandle> goal_handle)
  {
    std::thread{std::bind(&GoToGoalServer::execute, this, goal_handle)}.detach();
  }

  void execute(const std::shared_ptr<GoalHandle> goal_handle)
  {
    const auto goal = goal_handle->get_goal();
    auto feedback = std::make_shared<GoToGoal::Feedback>();
    auto result = std::make_shared<GoToGoal::Result>();

    double current_x = 0.0;
    double current_y = 0.0;

    const double goal_tolerance = 0.1;
    const double step_size = 0.3;
    const auto timeout = 20s;
    auto start_time = this->now();

    while (rclcpp::ok()) {
      if (goal_handle->is_canceling()) {
        result->success = false;
        result->message = "Goal canceled";
        goal_handle->canceled(result);
        RCLCPP_WARN(this->get_logger(), "Goal canceled");
        return;
      }

      if ((this->now() - start_time) > rclcpp::Duration(timeout)) {
        result->success = false;
        result->message = "Goal aborted: timeout";
        goal_handle->abort(result);
        RCLCPP_ERROR(this->get_logger(), "Goal aborted بسبب timeout");
        return;
      }

      double dx = goal->x - current_x;
      double dy = goal->y - current_y;
      double distance = std::sqrt(dx * dx + dy * dy);

      if (distance <= goal_tolerance) {
        feedback->current_x = current_x;
        feedback->current_y = current_y;
        feedback->distance_remaining = distance;
        goal_handle->publish_feedback(feedback);

        result->success = true;
        result->message = "Reached goal";
        goal_handle->succeed(result);
        RCLCPP_INFO(this->get_logger(), "Goal reached");
        return;
      }

      double move = std::min(step_size, distance);
      current_x += move * dx / distance;
      current_y += move * dy / distance;

      feedback->current_x = current_x;
      feedback->current_y = current_y;
      feedback->distance_remaining = std::sqrt(
        (goal->x - current_x) * (goal->x - current_x) +
        (goal->y - current_y) * (goal->y - current_y));

      goal_handle->publish_feedback(feedback);

      RCLCPP_INFO(
        this->get_logger(),
        "Moving... x=%.2f y=%.2f remaining=%.2f",
        current_x,
        current_y,
        feedback->distance_remaining
      );

      std::this_thread::sleep_for(500ms);
    }
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GoToGoalServer>());
  rclcpp::shutdown();
  return 0;
}
