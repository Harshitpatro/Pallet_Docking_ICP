#ifndef PALLET_DOCKING_PALLET_DOCK_H
#define PALLET_DOCKING_PALLET_DOCK_H

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <memory>
#include <string>
#include <thread>

#include "pallet_docking/action/dock.hpp"
#include "pallet_docking/action/undock.hpp"

class DockingServer : public rclcpp::Node {
 public:
  using Dock = pallet_docking::action::Dock;
  using GoalHandleDock = rclcpp_action::ServerGoalHandle<Dock>;

  explicit DockingServer(
      const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

  void init_objects();
  std::shared_ptr<rclcpp::Node> shared_ptr_from_this();

 private:
  rclcpp_action::Server<Dock>::SharedPtr action_server_;

  rclcpp_action::GoalResponse handle_goal(
      const rclcpp_action::GoalUUID& uuid,
      std::shared_ptr<const Dock::Goal> goal);

  rclcpp_action::CancelResponse handle_cancel(
      const std::shared_ptr<GoalHandleDock> goal_handle);

  void handle_accepted(const std::shared_ptr<GoalHandleDock> goal_handle);

  void execute(const std::shared_ptr<GoalHandleDock> goal_handle);

  void initDockTimeout();
  bool isDockingTimedOut();
  bool continueDocking(std::shared_ptr<Dock::Result> result,
                       const std::shared_ptr<GoalHandleDock> goal_handle);
  bool isDocked(const geometry_msgs::msg::PoseStamped& dock_pose_base);
  void executeBackupSequence(rclcpp::Rate& r, double distance);
  void executeApproachSequence();

  // Parameters
  int NUM_OF_RETRIES_ = 5;
  double docked_distance_threshold_ = 0.20;
  double docked_angular_threshold_ = 0.15;
  double abort_distance_ = 0.40;
  double abort_angle_ = 0.10;
  double abort_y_threshold_ = 0.05;
  double max_backup_distance_ = 1.0;

  // State variables
  rclcpp::Time deadline_docking_;
  int num_of_retries_;
  bool aborting_ = false;
  bool charging_ = false;
  bool cancel_docking_ = false;
  double correction_angle_ = 0.0;
  double backup_limit_ = 1.0;

  // TF
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  // Publishers
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_cmd_;
};

class UndockingServer : public rclcpp::Node {
 public:
  using Undock = pallet_docking::action::Undock;
  using GoalHandleUndock = rclcpp_action::ServerGoalHandle<Undock>;

  explicit UndockingServer(
      const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

 private:
  rclcpp_action::Server<Undock>::SharedPtr action_server_;

  rclcpp_action::GoalResponse handle_goal(
      const rclcpp_action::GoalUUID& uuid,
      std::shared_ptr<const Undock::Goal> goal);

  rclcpp_action::CancelResponse handle_cancel(
      const std::shared_ptr<GoalHandleUndock> goal_handle);

  void handle_accepted(const std::shared_ptr<GoalHandleUndock> goal_handle);

  void execute(const std::shared_ptr<GoalHandleUndock> goal_handle);

  // TF
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  // Publishers
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_cmd_;

  // Parameters
  double undock_distance_ = 0.5;
  double undock_rotation_ = M_PI;
};

#endif  // PALLET_DOCKING_PALLET_DOCK_H
