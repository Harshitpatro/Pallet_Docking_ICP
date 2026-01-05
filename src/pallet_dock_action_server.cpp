#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <memory>
#include <string>
#include <thread>
#include <cmath>
#include <angles/angles.h>

#include "pallet_docking/action/dock.hpp"
#include "pallet_docking/action/undock.hpp"

using namespace std::chrono_literals;

class DockingServer : public rclcpp::Node {
 public:
  using Dock = pallet_docking::action::Dock;
  using GoalHandleDock = rclcpp_action::ServerGoalHandle<Dock>;

  explicit DockingServer(
      const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
      : Node("pallet_docking_server", options),
        tf_buffer_(this->get_clock()),
        tf_listener_(tf_buffer_) {
    using namespace std::placeholders;

    // Declare parameters
    this->declare_parameter<int>("retries", 5);
    this->get_parameter("retries", NUM_OF_RETRIES_);

    this->declare_parameter<double>("docked_distance_threshold", 0.20);
    this->get_parameter("docked_distance_threshold",
                        docked_distance_threshold_);

    this->declare_parameter<double>("docked_angular_threshold", 0.15);
    this->get_parameter("docked_angular_threshold",
                        docked_angular_threshold_);

    this->declare_parameter<double>("abort_distance", 0.40);
    this->get_parameter("abort_distance", abort_distance_);

    this->declare_parameter<double>("abort_angle", 0.10);
    this->get_parameter("abort_angle", abort_angle_);

    this->declare_parameter<double>("y_abort_threshold", 0.05);
    this->get_parameter("y_abort_threshold", abort_y_threshold_);

    this->declare_parameter<double>("max_backup_distance", 1.0);
    this->get_parameter("max_backup_distance", max_backup_distance_);

    RCLCPP_INFO(this->get_logger(), "Creating PalletDock action server...");
    
    // Initialize action server
    this->action_server_ = rclcpp_action::create_server<Dock>(
        this->get_node_base_interface(), this->get_node_clock_interface(),
        this->get_node_logging_interface(),
        this->get_node_waitables_interface(), "PalletDock",
        std::bind(&DockingServer::handle_goal, this, _1, _2),
        std::bind(&DockingServer::handle_cancel, this, _1),
        std::bind(&DockingServer::handle_accepted, this, _1));
    
    RCLCPP_INFO(this->get_logger(), "PalletDock action server created!");

    // Publishers
    pub_cmd_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

    RCLCPP_INFO(this->get_logger(), "Pallet Docking Server initialized");
  }

 private:
  rclcpp_action::Server<Dock>::SharedPtr action_server_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_cmd_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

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

  rclcpp_action::GoalResponse handle_goal(
      const rclcpp_action::GoalUUID& uuid,
      std::shared_ptr<const Dock::Goal> goal) {
    RCLCPP_INFO(this->get_logger(),
                "Received docking goal request!");
    (void)uuid;
    if (goal->dock_id != "") {
      RCLCPP_INFO(this->get_logger(),
                  "Dock ID: %s", goal->dock_id.c_str());
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handle_cancel(
      const std::shared_ptr<GoalHandleDock> goal_handle) {
    RCLCPP_INFO(this->get_logger(),
                "Received request to cancel docking goal");
    (void)goal_handle;
    cancel_docking_ = true;
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handle_accepted(const std::shared_ptr<GoalHandleDock> goal_handle) {
    using namespace std::placeholders;
    std::thread{std::bind(&DockingServer::execute, this, _1), goal_handle}
        .detach();
  }

  void initDockTimeout() {
    rclcpp::Time time_now = rclcpp::Clock().now();
    deadline_docking_ = time_now + rclcpp::Duration(120s);
    num_of_retries_ = NUM_OF_RETRIES_;
  }

  bool isDockingTimedOut() {
    rclcpp::Time time_now = rclcpp::Clock().now();
    if (time_now > deadline_docking_ || !num_of_retries_) {
      return true;
    }
    return false;
  }

  bool continueDocking(std::shared_ptr<Dock::Result> result,
                       const std::shared_ptr<GoalHandleDock> goal_handle) {
    if (charging_) {
      result->docked = true;
      goal_handle->succeed(result);
      RCLCPP_INFO(this->get_logger(), "DOCK REACHED!");
      return false;
    } else if (isDockingTimedOut() || cancel_docking_) {
      result->docked = false;
      RCLCPP_INFO(this->get_logger(), "Docking Cancelled");
      return false;
    } else if (goal_handle->is_canceling()) {
      return false;
    }
    return true;
  }

  void stopRobot(const char* why) {
    geometry_msgs::msg::Twist z;
    pub_cmd_->publish(z);
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 800,
                         "STOP: %s", why);
  }

  double backupDistance() {
    double distance = 1.0;
    distance *= 1.5 * fabs(correction_angle_);
    double retry_constant =
        2.0 - static_cast<double>(num_of_retries_) / NUM_OF_RETRIES_;
    retry_constant = std::max(1.0, std::min(2.0, retry_constant));
    distance *= retry_constant;
    backup_limit_ = std::min(max_backup_distance_, backup_limit_);
    distance = std::max(0.2, std::min(backup_limit_, distance));
    return distance;
  }

  bool getDockPose(geometry_msgs::msg::PoseStamped& dock_pose) {
    try {
      auto tf = tf_buffer_.lookupTransform("base_link", "dock",
                                           tf2::TimePointZero);
      dock_pose.header.stamp = this->now();
      dock_pose.header.frame_id = "base_link";
      dock_pose.pose.position.x = tf.transform.translation.x;
      dock_pose.pose.position.y = tf.transform.translation.y;
      dock_pose.pose.position.z = tf.transform.translation.z;
      dock_pose.pose.orientation = tf.transform.rotation;
      return true;
    } catch (const std::exception& e) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1500,
                           "TF lookup failed (base_link->dock): %s", e.what());
      return false;
    }
  }

  void executeBackupSequence(rclcpp::Rate& r) {
    RCLCPP_ERROR(this->get_logger(), "Poor Approach! Backing up!");
    // For simplicity, just command backward velocity for a duration
    geometry_msgs::msg::Twist cmd;
    cmd.linear.x = -0.15;

    auto t_end = this->now() + rclcpp::Duration(2s);
    while (rclcpp::ok() && this->now() < t_end &&
           !isDockingTimedOut()) {
      pub_cmd_->publish(cmd);
      r.sleep();
    }
    stopRobot("backup sequence complete");
  }

  bool isApproachBad(double& dock_yaw) {
    geometry_msgs::msg::PoseStamped dock_pose;
    if (!getDockPose(dock_pose)) {
      return true;
    }

    // Get yaw angle from quaternion
    tf2::Quaternion q;
    tf2::fromMsg(dock_pose.pose.orientation, q);
    double r, p, y;
    tf2::Matrix3x3(q).getRPY(r, p, y);
    dock_yaw = angles::normalize_angle(y);
    correction_angle_ = dock_yaw;

    // Allow approach unless we're getting close AND way off-center
    // Only enforce strict abort criteria when we're in the danger zone
    if (dock_pose.pose.position.x < abort_distance_) {
      // Only abort if we're close AND dangerously off
      if (fabs(dock_pose.pose.position.y) > abort_y_threshold_ &&
          dock_pose.pose.position.x < (abort_distance_ * 0.7)) {
        // Very close AND very off-center = bad
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 500,
                            "Too close and too off-center: y=%.3f", dock_pose.pose.position.y);
        return true;
      }
      
      // Only check angle if we're VERY close
      if (dock_pose.pose.position.x < (docked_distance_threshold_ + 0.05) &&
          fabs(dock_yaw) > abort_angle_) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 500,
                            "Too close with bad angle: yaw=%.3f", dock_yaw);
        return true;
      }
    }
    return false;
  }

  void execute(const std::shared_ptr<GoalHandleDock> goal_handle) {
    RCLCPP_INFO(this->get_logger(), "Executing pallet docking goal");

    rclcpp::Rate loop_rate(50);
    const auto goal = goal_handle->get_goal();
    auto feedback = std::make_shared<Dock::Feedback>();
    auto result = std::make_shared<Dock::Result>();

    result->docked = false;
    aborting_ = false;
    cancel_docking_ = false;
    charging_ = false;

    // Initialize timeout
    initDockTimeout();

    // Get initial dock pose
    geometry_msgs::msg::PoseStamped dock_pose;
    RCLCPP_INFO(this->get_logger(), "Finding dock...");

    int wait_count = 0;
    while (!getDockPose(dock_pose) && rclcpp::ok()) {
      if (!continueDocking(result, goal_handle)) {
        RCLCPP_ERROR(this->get_logger(),
                     "Docking failed: Initial dock not found.");
        return;
      }
      wait_count++;
      if (wait_count % 10 == 0) {
        RCLCPP_WARN(this->get_logger(),
                    "Waiting for dock detection... (%d attempts)", wait_count);
      }
      loop_rate.sleep();
    }

    RCLCPP_INFO(this->get_logger(), "Pre-orienting the robot!");
    tf2::Quaternion q;
    tf2::fromMsg(dock_pose.pose.orientation, q);
    double r, p, dock_yaw;
    tf2::Matrix3x3(q).getRPY(r, p, dock_yaw);
    dock_yaw = angles::normalize_angle(dock_yaw);

    if (!std::isfinite(dock_yaw)) {
      RCLCPP_ERROR(this->get_logger(), "Dock yaw is invalid.");
      return;
    }

    // Pre-orientation phase: rotate towards dock
    if (rclcpp::ok() && continueDocking(result, goal_handle)) {
      backup_limit_ = std::sqrt(std::pow(dock_pose.pose.position.x, 2) +
                                std::pow(dock_pose.pose.position.y, 2));
      backup_limit_ *= 0.9;

      // Rotate to face dock
      auto orient_start = this->now();
      while (rclcpp::ok() && continueDocking(result, goal_handle)) {
        if (!getDockPose(dock_pose)) {
          break;
        }

        tf2::fromMsg(dock_pose.pose.orientation, q);
        tf2::Matrix3x3(q).getRPY(r, p, dock_yaw);
        dock_yaw = angles::normalize_angle(dock_yaw);

        geometry_msgs::msg::Twist cmd;
        cmd.angular.z = 0.3 * dock_yaw;  // Simple proportional control
        pub_cmd_->publish(cmd);

        if (std::abs(dock_yaw) < 0.1) {
          break;
        }

        if ((this->now() - orient_start) > rclcpp::Duration(10s)) {
          RCLCPP_WARN(this->get_logger(),
                      "Orientation timeout, proceeding anyway");
          break;
        }

        loop_rate.sleep();
      }
    }

    stopRobot("orientation complete");
    std::this_thread::sleep_for(100ms);

    // Main docking approach
    RCLCPP_INFO(this->get_logger(), "Starting docking approach");
    while (rclcpp::ok() && continueDocking(result, goal_handle)) {
      if (!getDockPose(dock_pose)) {
        RCLCPP_WARN(this->get_logger(), "Lost dock detection");
        continue;
      }

      // Get dock pose components
      double dock_x = dock_pose.pose.position.x;
      double dock_y = dock_pose.pose.position.y;
      tf2::fromMsg(dock_pose.pose.orientation, q);
      tf2::Matrix3x3(q).getRPY(r, p, dock_yaw);
      dock_yaw = angles::normalize_angle(dock_yaw);

      RCLCPP_DEBUG_THROTTLE(
          this->get_logger(), *this->get_clock(), 500,
          "Dock pose: x=%.3f y=%.3f yaw=%.3f", dock_x, dock_y, dock_yaw);

      // Check if docked - more lenient criteria
      // Success when we're close enough and reasonably aligned
      if (dock_x <= docked_distance_threshold_ &&
          std::abs(dock_y) <= 0.15 &&
          std::abs(dock_yaw) <= docked_angular_threshold_) {
        charging_ = true;
        RCLCPP_INFO(this->get_logger(),
                   "🎉 DOCKING SUCCESSFUL! x=%.3f y=%.3f yaw=%.3f",
                   dock_x, dock_y, dock_yaw);
      } else {
        charging_ = false;

        if (aborting_) {
          RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 500,
                              "Executing backup sequence...");
          executeBackupSequence(loop_rate);
          aborting_ = false;
          num_of_retries_--;
        } else {
          if (isApproachBad(dock_yaw)) {
            RCLCPP_WARN(this->get_logger(),
                        "Poor approach detected! x=%.3f y=%.3f yaw=%.3f. Aborting.",
                        dock_x, dock_y, dock_yaw);
            stopRobot("approach too bad");
            aborting_ = true;
          } else {
            // Approach control - rotate and move forward simultaneously
            geometry_msgs::msg::Twist cmd;
            
            // Calculate distance to dock
            double dist_to_dock = std::sqrt(dock_x * dock_x + dock_y * dock_y);
            
            // Forward velocity - reduced when far off-center
            double forward_speed = 0.15;
            if (std::abs(dock_y) > 0.15) {
              forward_speed = 0.08;  // Slow down if far off-center
            }
            if (dist_to_dock < 0.3) {
              forward_speed = 0.05;  // Very slow near dock
            }
            if (dist_to_dock < 0.25) {
              forward_speed = 0.02;  // Crawl speed very close
            }
            cmd.linear.x = forward_speed;
            
            // Angular velocity for yaw correction (much more aggressive)
            // Use both yaw angle AND lateral offset to correct
            double yaw_error = dock_yaw;
            double lateral_error = dock_y;
            
            // Combined correction: prioritize angle first, then lateral
            cmd.angular.z = 2.0 * yaw_error;              // Strong yaw correction
            cmd.angular.z += 0.5 * lateral_error;         // Add lateral correction
            
            // Clamp to reasonable limits
            cmd.angular.z = std::min(1.0, std::max(-1.0, cmd.angular.z));

            pub_cmd_->publish(cmd);
            
            RCLCPP_WARN(this->get_logger(),
                        "→ Approaching: v=%.3f w=%.3f | x=%.3f y=%.3f yaw=%.3f (dist=%.3f)",
                        cmd.linear.x, cmd.angular.z, dock_x, dock_y, dock_yaw, dist_to_dock);
          }
        }
      }

      // Update feedback
      feedback->dock_pose = dock_pose;
      goal_handle->publish_feedback(feedback);

      loop_rate.sleep();
    }

    stopRobot("docking complete");
  }
};

class UndockingServer : public rclcpp::Node {
 public:
  using Undock = pallet_docking::action::Undock;
  using GoalHandleUndock = rclcpp_action::ServerGoalHandle<Undock>;

  explicit UndockingServer(
      const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
      : Node("pallet_undocking_server", options),
        tf_buffer_(this->get_clock()),
        tf_listener_(tf_buffer_) {
    using namespace std::placeholders;

    this->declare_parameter<double>("undock_distance", 0.5);
    this->get_parameter("undock_distance", undock_distance_);

    this->action_server_ = rclcpp_action::create_server<Undock>(
        this->get_node_base_interface(), this->get_node_clock_interface(),
        this->get_node_logging_interface(),
        this->get_node_waitables_interface(), "PalletUndock",
        std::bind(&UndockingServer::handle_goal, this, _1, _2),
        std::bind(&UndockingServer::handle_cancel, this, _1),
        std::bind(&UndockingServer::handle_accepted, this, _1));

    pub_cmd_ =
        this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

    RCLCPP_INFO(this->get_logger(), "Pallet Undocking Server initialized");
  }

 private:
  rclcpp_action::Server<Undock>::SharedPtr action_server_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_cmd_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  double undock_distance_ = 0.5;

  rclcpp_action::GoalResponse handle_goal(
      const rclcpp_action::GoalUUID& uuid,
      std::shared_ptr<const Undock::Goal> goal) {
    RCLCPP_INFO(this->get_logger(),
                "Received undocking goal request!");
    (void)uuid;
    if (goal->rotate_in_place == false) {
      RCLCPP_INFO(this->get_logger(), "Not going to rotate!");
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handle_cancel(
      const std::shared_ptr<GoalHandleUndock> goal_handle) {
    RCLCPP_INFO(this->get_logger(),
                "Received request to cancel undocking goal");
    (void)goal_handle;
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handle_accepted(const std::shared_ptr<GoalHandleUndock> goal_handle) {
    using namespace std::placeholders;
    std::thread{std::bind(&UndockingServer::execute, this, _1), goal_handle}
        .detach();
  }

  void execute(const std::shared_ptr<GoalHandleUndock> goal_handle) {
    RCLCPP_INFO(this->get_logger(), "Executing pallet undocking goal");

    rclcpp::Rate loop_rate(50);
    const auto goal = goal_handle->get_goal();
    auto feedback = std::make_shared<Undock::Feedback>();
    auto result = std::make_shared<Undock::Result>();
    result->undocked = false;

    // Backup distance
    double backup = 0.5;
    double turn = goal->rotate_in_place ? M_PI : 0.0;

    // Backup phase
    RCLCPP_INFO(this->get_logger(),
                "Undocking: Moving backward %.2f meters", backup);
    geometry_msgs::msg::Twist cmd;
    cmd.linear.x = -0.15;

    auto t_end = this->now() + rclcpp::Duration(std::chrono::duration<double>(backup / 0.15));
    while (rclcpp::ok() && this->now() < t_end) {
      pub_cmd_->publish(cmd);
      goal_handle->publish_feedback(feedback);
      loop_rate.sleep();
    }

    // Rotation phase
    if (turn > 0.0) {
      RCLCPP_INFO(this->get_logger(),
                  "Undocking: Rotating %.2f radians", turn);
      cmd.linear.x = 0.0;
      cmd.angular.z = 0.5;

      t_end = this->now() + rclcpp::Duration(std::chrono::duration<double>(turn / 0.5));
      while (rclcpp::ok() && this->now() < t_end) {
        pub_cmd_->publish(cmd);
        goal_handle->publish_feedback(feedback);
        loop_rate.sleep();
      }
    }

    // Stop
    cmd.linear.x = 0.0;
    cmd.angular.z = 0.0;
    pub_cmd_->publish(cmd);

    result->undocked = true;
    goal_handle->succeed(result);
    RCLCPP_INFO(this->get_logger(), "UNDOCKING COMPLETE!");
  }
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  
  try {
    rclcpp::executors::MultiThreadedExecutor executor;
    auto docking_server = std::make_shared<DockingServer>();
    auto undocking_server = std::make_shared<UndockingServer>();
    
    RCLCPP_INFO(rclcpp::get_logger("main"), "Starting docking servers...");
    
    executor.add_node(docking_server);
    executor.add_node(undocking_server);
    executor.spin();
  } catch (const std::exception& e) {
    RCLCPP_ERROR(rclcpp::get_logger("main"), "Error: %s", e.what());
    return 1;
  }
  
  rclcpp::shutdown();
  return 0;
}
