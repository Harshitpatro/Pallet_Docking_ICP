// dock_mpc_planner_node.cpp  (with robust stop latch + anti-hunting near goal)
//
// Subscribes: (choose one)
//   - TF base_link -> dock  (recommended)  [use_tf:=true]
//   - OR PoseStamped topic giving dock pose in base_link frame [use_tf:=false]
//
// Publishes:
//   - /cmd_vel (geometry_msgs/Twist)
// Optional debug:
//   - /dock_mpc/debug_path (visualization_msgs/Marker LINE_STRIP)
//   - /dock_mpc/debug_pred (visualization_msgs/Marker LINE_STRIP)
//
// Key idea:
//   - Plan a smooth SE(2) local trajectory (cubic Hermite) from (0,0,0) -> (ex,ey,e_yaw)
//   - Track using receding-horizon MPC (shooting method, few GD iterations)
//   - Add RPP-like speed regulation (curvature + remaining distance), plus accel limits
// Improvements added:
//   - Fix TF timeout bookkeeping (update last_pose_time_ when TF succeeds)
//   - Docked latch + hysteresis (prevents endless rotation after reaching goal)
//   - Allow min_speed_near_ to go to 0 very close to goal (reduces hunting)

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>

#include <cmath>
#include <vector>
#include <string>
#include <algorithm>
#include <limits>

struct State { double x, y, th; };
struct Control { double v, w; };

static inline double wrapPi(double a) {
  while (a > M_PI) a -= 2.0*M_PI;
  while (a < -M_PI) a += 2.0*M_PI;
  return a;
}
static inline double clamp(double v, double lo, double hi) {
  return std::max(lo, std::min(v, hi));
}
static inline double yawFromQuat(const geometry_msgs::msg::Quaternion& qmsg) {
  tf2::Quaternion q; tf2::fromMsg(qmsg, q);
  double r,p,y; tf2::Matrix3x3(q).getRPY(r,p,y);
  return wrapPi(y);
}

// Kinematic update (diff-drive)
static inline State stepModel(const State& s, const Control& u, double dt) {
  State n;
  n.x  = s.x + u.v * std::cos(s.th) * dt;
  n.y  = s.y + u.v * std::sin(s.th) * dt;
  n.th = wrapPi(s.th + u.w * dt);
  return n;
}

// ---- Cubic Hermite planner for 2D path (x(t), y(t)) ----
static inline double h00(double t){ return  2*t*t*t - 3*t*t + 1; }
static inline double h10(double t){ return      t*t*t - 2*t*t + t; }
static inline double h01(double t){ return -2*t*t*t + 3*t*t; }
static inline double h11(double t){ return      t*t*t -   t*t; }

class DockMPCPlannerNode : public rclcpp::Node
{
public:
  DockMPCPlannerNode()
  : Node("dock_mpc_planner_node"),
    tf_buffer_(this->get_clock()),
    tf_listener_(tf_buffer_)
  {
    // Input
    use_tf_      = declare_parameter<bool>("use_tf", true);
    base_frame_  = declare_parameter<std::string>("base_frame", "base_link");
    dock_frame_  = declare_parameter<std::string>("dock_frame", "dock");
    dock_topic_  = declare_parameter<std::string>("dock_pose_topic", "/dock_pose_base");
    dock_timeout_s_ = declare_parameter<double>("dock_timeout_s", 0.5);

    // Planner / sampling
    dt_          = declare_parameter<double>("dt", 0.10);
    horizon_N_   = declare_parameter<int>("horizon_N", 18);     // ~1.8s horizon at dt=0.1
    plan_N_      = declare_parameter<int>("plan_N", 60);        // reference points (>= horizon)
    stop_x_      = declare_parameter<double>("stop_x", 0.00);   // desired final offset along dock x
    tangent_gain_= declare_parameter<double>("tangent_gain", 0.8);

    // Constraints (RPP-like regulation)
    v_max_       = declare_parameter<double>("v_max", 0.35);
    v_min_       = declare_parameter<double>("v_min", -0.10);
    w_max_       = declare_parameter<double>("w_max", 1.20);
    a_v_max_     = declare_parameter<double>("a_v_max", 0.8);
    a_w_max_     = declare_parameter<double>("a_w_max", 2.0);

    // RPP-like speed scaling
    v_curv_scale_= declare_parameter<double>("v_curv_scale", 0.55);
    goal_scale_m_= declare_parameter<double>("goal_scale_m", 0.70);
    min_speed_near_= declare_parameter<double>("min_speed_near", 0.03);
    min_speed_disable_dist_= declare_parameter<double>("min_speed_disable_dist", 0.20); // NEW

    // MPC weights
    Qx_ = declare_parameter<double>("Qx", 14.0);
    Qy_ = declare_parameter<double>("Qy", 22.0);
    Qth_= declare_parameter<double>("Qth", 10.0);
    Rv_ = declare_parameter<double>("Rv", 0.8);
    Rw_ = declare_parameter<double>("Rw", 0.6);
    Rdv_= declare_parameter<double>("Rdv", 2.5);
    Rdw_= declare_parameter<double>("Rdw", 2.0);
    Qterm_mult_ = declare_parameter<double>("Qterm_mult", 2.5);

    // Optimizer settings
    opt_iters_   = declare_parameter<int>("opt_iters", 6);
    step_size_   = declare_parameter<double>("step_size", 0.08);
    fd_eps_      = declare_parameter<double>("fd_eps", 1e-3);

    // Stop tolerances (dock latch criteria)
    tol_x_   = declare_parameter<double>("tol_x", 0.03);
    tol_y_   = declare_parameter<double>("tol_y", 0.02);
    tol_yaw_ = declare_parameter<double>("tol_yaw", 0.04);

    // Undock hysteresis (unlock criteria)
    undock_x_   = declare_parameter<double>("undock_x", 0.08);
    undock_y_   = declare_parameter<double>("undock_y", 0.06);
    undock_yaw_ = declare_parameter<double>("undock_yaw", 0.12);

    // Debug
    debug_markers_ = declare_parameter<bool>("debug_markers", true);
    debug_verbose_ = declare_parameter<bool>("debug_verbose", true);

    pub_cmd_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    pub_path_= create_publisher<visualization_msgs::msg::Marker>("/dock_mpc/debug_path", 1);
    pub_pred_= create_publisher<visualization_msgs::msg::Marker>("/dock_mpc/debug_pred", 1);

    if (!use_tf_) {
      sub_pose_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        dock_topic_, 10, std::bind(&DockMPCPlannerNode::onDockPose, this, std::placeholders::_1));
      RCLCPP_INFO(get_logger(), "Dock MPC using Pose topic: %s", dock_topic_.c_str());
    } else {
      RCLCPP_INFO(get_logger(), "Dock MPC using TF: %s -> %s", base_frame_.c_str(), dock_frame_.c_str());
    }

    // Init control sequence
    u_seq_.assign(horizon_N_, {0.0, 0.0});
    last_pose_time_ = now() - rclcpp::Duration::from_seconds(999);
    last_cmd_ = {0.0, 0.0};
    docked_ = false;

    timer_ = create_wall_timer(
      std::chrono::duration<double>(dt_),
      std::bind(&DockMPCPlannerNode::tick, this));
  }

private:
  void onDockPose(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
    dock_pose_base_ = *msg;
    last_pose_time_ = now();
  }

  bool getDockPoseBase(geometry_msgs::msg::PoseStamped& out) {
    if (!use_tf_) {
      if (dock_pose_base_.header.frame_id.empty()) return false;
      out = dock_pose_base_;
      return true;
    }
    try {
      auto tf = tf_buffer_.lookupTransform(base_frame_, dock_frame_, tf2::TimePointZero);

      // IMPORTANT: when TF works, update last_pose_time_ (timeout should not stop you)
      last_pose_time_ = now();

      out.header.stamp = now();
      out.header.frame_id = base_frame_;
      out.pose.position.x = tf.transform.translation.x;
      out.pose.position.y = tf.transform.translation.y;
      out.pose.position.z = tf.transform.translation.z;
      out.pose.orientation = tf.transform.rotation;
      return true;
    } catch (const std::exception& e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1500,
        "TF lookup failed (%s->%s): %s", base_frame_.c_str(), dock_frame_.c_str(), e.what());
      return false;
    }
  }

  void stopRobot(const char* why) {
    geometry_msgs::msg::Twist z;
    pub_cmd_->publish(z);
    last_cmd_ = {0.0, 0.0};
    if (debug_verbose_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 800, "STOP: %s", why);
    }
  }

  // Plan reference trajectory in base frame: from (0,0,0) to (gx,gy,gth)
  std::vector<State> planHermite(double gx, double gy, double gth) {
    std::vector<State> ref;
    ref.reserve(plan_N_);

    double dist = std::sqrt(gx*gx + gy*gy);
    double m = std::max(0.2, tangent_gain_ * dist);

    State p0{0,0,0};
    State p1{gx,gy,gth};

    // tangents
    double m0x = m * std::cos(0.0);
    double m0y = m * std::sin(0.0);
    double m1x = m * std::cos(gth);
    double m1y = m * std::sin(gth);

    for (int i=0;i<plan_N_;i++) {
      double t = (double)i / (double)(plan_N_-1);

      double x = h00(t)*p0.x + h10(t)*m0x + h01(t)*p1.x + h11(t)*m1x;
      double y = h00(t)*p0.y + h10(t)*m0y + h01(t)*p1.y + h11(t)*m1y;

      // derivative for yaw
      double dh00 = 6*t*t - 6*t;
      double dh10 = 3*t*t - 4*t + 1;
      double dh01 = -6*t*t + 6*t;
      double dh11 = 3*t*t - 2*t;

      double dx = dh00*p0.x + dh10*m0x + dh01*p1.x + dh11*m1x;
      double dy = dh00*p0.y + dh10*m0y + dh01*p1.y + dh11*m1y;

      double yaw = (std::abs(dx)+std::abs(dy) < 1e-8) ? gth : std::atan2(dy, dx);

      // Blend yaw towards goal near the end for stable terminal heading
      double blend = clamp((t - 0.7)/0.3, 0.0, 1.0);
      yaw = wrapPi((1.0-blend)*yaw + blend*gth);

      ref.push_back({x,y,yaw});
    }

    if (debug_verbose_) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 800,
        "planHermite: goal=(%.2f,%.2f,%.2f) dist=%.2f tangent_m=%.2f refN=%d",
        gx, gy, gth, dist, m, plan_N_);
    }
    return ref;
  }

  // Curvature estimate along ref
  double curvatureAt(const std::vector<State>& ref, int i) {
    int i0 = std::max(0, i-1);
    int i2 = std::min((int)ref.size()-1, i+1);
    const auto& p0 = ref[i0];
    const auto& p2 = ref[i2];

    double dth = wrapPi(p2.th - p0.th);
    double ds = std::hypot(p2.x - p0.x, p2.y - p0.y);
    if (ds < 1e-6) return 0.0;
    return dth / ds;
  }

  double costFor(const std::vector<Control>& u, const std::vector<State>& ref) {
    State s{0,0,0};
    double J = 0.0;

    Control u_prev = last_cmd_;
    for (int k=0;k<horizon_N_;k++) {
      int ri = std::min((int)ref.size()-1, k);
      const State& r = ref[ri];

      double ex = s.x - r.x;
      double ey = s.y - r.y;
      double eth= wrapPi(s.th - r.th);

      double wterm = (k == horizon_N_-1) ? Qterm_mult_ : 1.0;

      J += wterm*(Qx_*ex*ex + Qy_*ey*ey + Qth_*eth*eth);
      J += Rv_*u[k].v*u[k].v + Rw_*u[k].w*u[k].w;

      double dv = u[k].v - u_prev.v;
      double dw = u[k].w - u_prev.w;
      J += Rdv_*dv*dv + Rdw_*dw*dw;
      u_prev = u[k];

      s = stepModel(s, u[k], dt_);
    }
    return J;
  }

  void applyConstraintsAndRegulation(std::vector<Control>& u,
                                     const std::vector<State>& ref,
                                     double goal_dist)
  {
    // Allow minimum speed to go to zero very near the goal (prevents hunting)
    double min_near = (goal_dist < min_speed_disable_dist_) ? 0.0 : min_speed_near_;

    for (int k=0;k<horizon_N_;k++) {
      double kappa = curvatureAt(ref, std::min((int)ref.size()-1, k));
      double v_curv = v_max_;
      if (std::abs(kappa) > 1e-6) {
        v_curv = std::min(v_curv, v_curv_scale_ / (std::abs(kappa) + 1e-3));
      }

      double v_goal = v_max_ * clamp(goal_dist / goal_scale_m_, 0.0, 1.0);
      double v_lim = std::min(v_curv, v_goal);
      v_lim = std::max(v_lim, min_near);

      u[k].v = clamp(u[k].v, v_min_, v_lim);
      u[k].w = clamp(u[k].w, -w_max_, w_max_);
    }

    // accel limits across horizon
    Control prev = last_cmd_;
    for (int k=0;k<horizon_N_;k++) {
      double dv = u[k].v - prev.v;
      double dw = u[k].w - prev.w;
      double dvmax = a_v_max_ * dt_;
      double dwmax = a_w_max_ * dt_;

      u[k].v = prev.v + clamp(dv, -dvmax, dvmax);
      u[k].w = prev.w + clamp(dw, -dwmax, dwmax);
      prev = u[k];
    }
  }

  void optimizeControls(std::vector<Control>& u,
                        const std::vector<State>& ref,
                        double goal_dist)
  {
    applyConstraintsAndRegulation(u, ref, goal_dist);

    for (int it=0; it<opt_iters_; it++) {
      double J0 = costFor(u, ref);

      std::vector<Control> grad(horizon_N_, {0,0});
      for (int k=0;k<horizon_N_;k++) {
        // v
        {
          auto up = u;
          up[k].v += fd_eps_;
          applyConstraintsAndRegulation(up, ref, goal_dist);
          double Jp = costFor(up, ref);
          grad[k].v = (Jp - J0) / fd_eps_;
        }
        // w
        {
          auto up = u;
          up[k].w += fd_eps_;
          applyConstraintsAndRegulation(up, ref, goal_dist);
          double Jp = costFor(up, ref);
          grad[k].w = (Jp - J0) / fd_eps_;
        }
      }

      for (int k=0;k<horizon_N_;k++) {
        u[k].v -= step_size_ * grad[k].v;
        u[k].w -= step_size_ * grad[k].w;
      }

      applyConstraintsAndRegulation(u, ref, goal_dist);

      double J1 = costFor(u, ref);
      if (debug_verbose_) {
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 800,
          "opt it=%d J0=%.2f J1=%.2f step=%.3f", it, J0, J1, step_size_);
      }
      if (J1 > J0) {
        step_size_ *= 0.7;
        if (step_size_ < 0.01) step_size_ = 0.01;
      }
    }
  }

  void publishPathMarker(const std::vector<State>& ref)
  {
    if (!debug_markers_) return;

    visualization_msgs::msg::Marker m;
    m.header.frame_id = base_frame_;
    m.header.stamp = now();
    m.ns = "dock_mpc_path";
    m.id = 1;
    m.type = visualization_msgs::msg::Marker::LINE_STRIP;
    m.action = visualization_msgs::msg::Marker::ADD;
    m.scale.x = 0.03;
    m.color.a = 1.0;
    m.color.r = 0.2; m.color.g = 0.6; m.color.b = 1.0;

    for (const auto& s : ref) {
      geometry_msgs::msg::Point p;
      p.x = s.x; p.y = s.y; p.z = 0.0;
      m.points.push_back(p);
    }
    pub_path_->publish(m);
  }

  void publishPredMarker(const std::vector<Control>& u)
  {
    if (!debug_markers_) return;

    visualization_msgs::msg::Marker m;
    m.header.frame_id = base_frame_;
    m.header.stamp = now();
    m.ns = "dock_mpc_pred";
    m.id = 2;
    m.type = visualization_msgs::msg::Marker::LINE_STRIP;
    m.action = visualization_msgs::msg::Marker::ADD;
    m.scale.x = 0.03;
    m.color.a = 1.0;
    m.color.r = 1.0; m.color.g = 0.8; m.color.b = 0.1;

    State s{0,0,0};
    for (int k=0;k<horizon_N_;k++) {
      geometry_msgs::msg::Point p;
      p.x = s.x; p.y = s.y; p.z = 0.0;
      m.points.push_back(p);
      s = stepModel(s, u[k], dt_);
    }
    pub_pred_->publish(m);
  }

  void tick()
  {
    geometry_msgs::msg::PoseStamped dock;
    if (!getDockPoseBase(dock)) {
      stopRobot("no dock pose");
      return;
    }

    double age = (now() - last_pose_time_).seconds();
    if (age > dock_timeout_s_) {
      stopRobot("dock pose timeout");
      return;
    }

    // Dock pose in base frame
    double ex = dock.pose.position.x - stop_x_;
    double ey = dock.pose.position.y;
    double eth = wrapPi(yawFromQuat(dock.pose.orientation));
    double goal_dist = std::hypot(ex, ey);

    if (debug_verbose_) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500,
        "dock_pose(base): ex=%.3f ey=%.3f eth=%.3f dist=%.3f age=%.3f docked=%d",
        ex, ey, eth, goal_dist, age, docked_ ? 1 : 0);
    }

    // ---- DOCKED LATCH + HYSTERESIS ----
    if (docked_) {
      if (std::abs(ex) > undock_x_ || std::abs(ey) > undock_y_ || std::abs(eth) > undock_yaw_) {
        docked_ = false;
        RCLCPP_WARN(get_logger(), "Undock triggered: ex=%.3f ey=%.3f eth=%.3f", ex, ey, eth);
      } else {
        stopRobot("latched docked");
        return;
      }
    }

    // If within tolerances, latch and stop
    if (std::abs(ex) < tol_x_ && std::abs(ey) < tol_y_ && std::abs(eth) < tol_yaw_) {
      docked_ = true;
      stopRobot("docked (latched)");
      return;
    }

    // Plan reference trajectory
    auto ref = planHermite(ex, ey, eth);

    // Warm start shift
    if ((int)u_seq_.size() != horizon_N_) u_seq_.assign(horizon_N_, {0,0});
    for (int k=0;k<horizon_N_-1;k++) u_seq_[k] = u_seq_[k+1];
    u_seq_[horizon_N_-1] = u_seq_[horizon_N_-2];

    // Optimize
    optimizeControls(u_seq_, ref, goal_dist);

    // Apply first control
    Control u0 = u_seq_[0];
    u0.v = clamp(u0.v, v_min_, v_max_);
    u0.w = clamp(u0.w, -w_max_, w_max_);

    geometry_msgs::msg::Twist cmd;
    cmd.linear.x = u0.v;
    cmd.angular.z = u0.w;
    pub_cmd_->publish(cmd);
    last_cmd_ = u0;

    // Debug markers
    publishPathMarker(ref);
    publishPredMarker(u_seq_);

    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 800,
      "dock_mpc: goal=(%.2f,%.2f,yaw=%.2f) dist=%.2f | cmd v=%.2f w=%.2f",
      ex, ey, eth, goal_dist, u0.v, u0.w);
  }

private:
  // Input
  bool use_tf_{true};
  std::string base_frame_, dock_frame_, dock_topic_;
  double dock_timeout_s_{0.5};

  // Planner / MPC
  double dt_{0.1};
  int horizon_N_{18};
  int plan_N_{60};
  double stop_x_{0.0};
  double tangent_gain_{0.8};

  // Constraints + regulation
  double v_max_{0.35}, v_min_{-0.10}, w_max_{1.2};
  double a_v_max_{0.8}, a_w_max_{2.0};
  double v_curv_scale_{0.55};
  double goal_scale_m_{0.70};
  double min_speed_near_{0.03};
  double min_speed_disable_dist_{0.20};

  // Weights
  double Qx_{14.0}, Qy_{22.0}, Qth_{10.0};
  double Rv_{0.8}, Rw_{0.6}, Rdv_{2.5}, Rdw_{2.0};
  double Qterm_mult_{2.5};

  // Optimizer
  int opt_iters_{6};
  double step_size_{0.08};
  double fd_eps_{1e-3};

  // Dock latch tolerances
  double tol_x_{0.03}, tol_y_{0.02}, tol_yaw_{0.04};
  double undock_x_{0.08}, undock_y_{0.06}, undock_yaw_{0.12};
  bool docked_{false};

  // Debug
  bool debug_markers_{true};
  bool debug_verbose_{true};

  // ROS
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_cmd_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pub_path_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pub_pred_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_pose_;
  rclcpp::TimerBase::SharedPtr timer_;

  // TF
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  // State
  geometry_msgs::msg::PoseStamped dock_pose_base_;
  rclcpp::Time last_pose_time_;
  Control last_cmd_{0.0, 0.0};
  std::vector<Control> u_seq_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DockMPCPlannerNode>());
  rclcpp::shutdown();
  return 0;
}

