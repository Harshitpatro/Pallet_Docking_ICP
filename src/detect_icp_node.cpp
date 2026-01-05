#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>

#include <cmath>
#include <vector>
#include <limits>
#include <algorithm>
#include <string>

struct Pt2 { double x, y; };

static inline double sqr(double v) { return v * v; }

static inline double wrapPi(double a) {
  while (a > M_PI) a -= 2.0 * M_PI;
  while (a < -M_PI) a += 2.0 * M_PI;
  return a;
}

static void computeCentroid(const std::vector<Pt2>& P, Pt2& mu) {
  mu = {0.0, 0.0};
  for (const auto& p : P) { mu.x += p.x; mu.y += p.y; }
  if (!P.empty()) { mu.x /= P.size(); mu.y /= P.size(); }
}

static Pt2 transformPt(const Pt2& p, double c, double s, const Pt2& t) {
  return { c*p.x - s*p.y + t.x,
           s*p.x + c*p.y + t.y };
}

// Template: L+L with inner faces at y=±gap/2, legs length=leg_len, step spacing
static std::vector<Pt2> makeTemplate(double gap, double leg_len, double step)
{
  std::vector<Pt2> T;
  const double yL = +gap/2.0;
  const double yR = -gap/2.0;
  const int n = (int)std::round(leg_len / step);

  // LEFT inner face: along +x at y=+gap/2
  for (int i = 0; i <= n; i++) T.push_back({step*i, yL});
  // LEFT outward perpendicular: x=0, y increases away from center
  for (int i = 1; i <= n; i++) T.push_back({0.0, yL + step*i});

  // RIGHT inner face: along +x at y=-gap/2
  for (int i = 0; i <= n; i++) T.push_back({step*i, yR});
  // RIGHT outward perpendicular: x=0, y decreases away from center
  for (int i = 1; i <= n; i++) T.push_back({0.0, yR - step*i});

  return T;
}

// ---- Point-to-line helpers (on template) ----
// We pre-store 4 line segments (in template frame):
//   L inner: y=+gap/2, x in [0, leg_len]
//   L perp : x=0,     y in [+gap/2, +gap/2+leg_len]
//   R inner: y=-gap/2, x in [0, leg_len]
//   R perp : x=0,     y in [-gap/2-leg_len, -gap/2]
struct Seg2 {
  Pt2 a;
  Pt2 b;
};

static inline Pt2 sub(const Pt2& u, const Pt2& v) { return {u.x - v.x, u.y - v.y}; }
static inline Pt2 add(const Pt2& u, const Pt2& v) { return {u.x + v.x, u.y + v.y}; }
static inline Pt2 mul(const Pt2& u, double k) { return {u.x*k, u.y*k}; }
static inline double dot(const Pt2& u, const Pt2& v) { return u.x*v.x + u.y*v.y; }

static Pt2 closestPointOnSegment(const Seg2& s, const Pt2& p)
{
  Pt2 ab = sub(s.b, s.a);
  double ab2 = dot(ab, ab);
  if (ab2 <= 1e-12) return s.a;

  double t = dot(sub(p, s.a), ab) / ab2;
  t = std::clamp(t, 0.0, 1.0);
  return add(s.a, mul(ab, t));
}

static void bestFit2D_pointToPoint(const std::vector<Pt2>& A, const std::vector<Pt2>& B,
                                   double& dtheta, Pt2& dt)
{
  Pt2 muA, muB;
  computeCentroid(A, muA);
  computeCentroid(B, muB);

  double Sxx=0, Sxy=0, Syx=0, Syy=0;
  for (size_t i = 0; i < A.size(); i++) {
    double ax = A[i].x - muA.x;
    double ay = A[i].y - muA.y;
    double bx = B[i].x - muB.x;
    double by = B[i].y - muB.y;
    Sxx += ax*bx; Sxy += ax*by;
    Syx += ay*bx; Syy += ay*by;
  }

  dtheta = std::atan2(Sxy - Syx, Sxx + Syy);

  double c = std::cos(dtheta), s = std::sin(dtheta);
  dt.x = muB.x - (c*muA.x - s*muA.y);
  dt.y = muB.y - (s*muA.x + c*muA.y);
}

class DockDetectTFPointToLineNode : public rclcpp::Node
{
public:
  DockDetectTFPointToLineNode()
  : Node("dock_detect_tf_point_to_line_node"),
    tf_buffer_(this->get_clock()),
    tf_listener_(tf_buffer_),
    tf_broadcaster_(std::make_shared<tf2_ros::TransformBroadcaster>(this))
  {
    base_frame_ = this->declare_parameter<std::string>("base_frame", "base_link");
    dock_frame_ = this->declare_parameter<std::string>("dock_frame", "dock");

    // Template params
    gap_     = this->declare_parameter<double>("gap", 2.0);
    leg_len_ = this->declare_parameter<double>("leg_len", 1.0);
    step_    = this->declare_parameter<double>("step", 0.05);

    // ICP params
    max_icp_iters_ = this->declare_parameter<int>("max_icp_iters", 40);
    max_corr_dist_ = this->declare_parameter<double>("max_corr_dist", 0.30);
    min_matches_   = this->declare_parameter<int>("min_matches", 10);

    // Crop (range + x only)
    crop_rmin_ = this->declare_parameter<double>("crop_rmin", 0.10);
    crop_rmax_ = this->declare_parameter<double>("crop_rmax", 8.0);
    crop_xmin_ = this->declare_parameter<double>("crop_xmin", -1.0);
    crop_xmax_ = this->declare_parameter<double>("crop_xmax",  3.5);

    // Publish robustness
    rmse_max_        = this->declare_parameter<double>("rmse_max", 0.12);
    min_matches_ok_  = this->declare_parameter<int>("min_matches_ok", 14);
    jump_xy_max_     = this->declare_parameter<double>("jump_xy_max", 0.35);
    jump_yaw_max_    = this->declare_parameter<double>("jump_yaw_max", 0.50);
    ema_alpha_       = this->declare_parameter<double>("ema_alpha", 0.25);
    require_stable_n_= this->declare_parameter<int>("require_stable_n", 2);

    debug_markers_ = this->declare_parameter<bool>("debug_markers", true);

    template_pts_ = makeTemplate(gap_, leg_len_, step_);
    buildTemplateSegments();

    sub_scan_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan", rclcpp::SensorDataQoS(),
      std::bind(&DockDetectTFPointToLineNode::onScan, this, std::placeholders::_1));

    pub_crop_ = this->create_publisher<visualization_msgs::msg::Marker>("/dock_debug/cropped_points", 1);
    pub_tpl_  = this->create_publisher<visualization_msgs::msg::Marker>("/dock_debug/template_in_scan", 1);
    pub_corr_ = this->create_publisher<visualization_msgs::msg::Marker>("/dock_debug/correspondences", 1);

    RCLCPP_INFO(this->get_logger(),
      "Point-to-line dock TF node ready. TF: %s -> %s | template points=%zu",
      base_frame_.c_str(), dock_frame_.c_str(), template_pts_.size());
  }

private:
  struct FitOut {
    bool ok{false};
    std::string reason;

    std::vector<Pt2> cloud;
    std::vector<Pt2> tpl_transformed;
    std::vector<std::pair<Pt2, Pt2>> pairs; // (template q, closest-on-seg target)

    int used{0};
    double rmse{0.0};
    double theta{0.0};
    Pt2 t{0.0, 0.0};
    double init_theta{0.0};
  };

  void buildTemplateSegments()
  {
    // Template frame segments (these represent the visible lines)
    const double yL = +gap_/2.0;
    const double yR = -gap_/2.0;

    segs_.clear();
    // LEFT inner: y=+gap/2, x: 0->leg
    segs_.push_back({{0.0, yL}, {leg_len_, yL}});
    // LEFT perp:  x=0, y: yL->yL+leg
    segs_.push_back({{0.0, yL}, {0.0, yL + leg_len_}});

    // RIGHT inner: y=-gap/2, x: 0->leg
    segs_.push_back({{0.0, yR}, {leg_len_, yR}});
    // RIGHT perp: x=0, y: yR->yR-leg
    segs_.push_back({{0.0, yR}, {0.0, yR - leg_len_}});
  }

  std::vector<Pt2> scanToCroppedCloud(const sensor_msgs::msg::LaserScan& msg) const
  {
    std::vector<Pt2> cloud;
    cloud.reserve(msg.ranges.size());

    double a = msg.angle_min;
    for (size_t i = 0; i < msg.ranges.size(); i++, a += msg.angle_increment) {
      double r = msg.ranges[i];
      if (!std::isfinite(r)) continue;
      if (r < crop_rmin_ || r > crop_rmax_) continue;

      double x = r * std::cos(a);
      double y = r * std::sin(a);
      if (x < crop_xmin_ || x > crop_xmax_) continue;

      cloud.push_back({x, y});
    }
    return cloud;
  }

  // For a scan point p (scan frame), find closest point on any transformed template segment
  // Return closest point (scan frame) and distance^2
  bool closestPointOnTransformedTemplate(const Pt2& p, double c, double s, const Pt2& t,
                                         Pt2& out_closest, double& out_d2) const
  {
    out_d2 = std::numeric_limits<double>::infinity();
    bool ok = false;

    for (const auto& seg : segs_) {
      // transform segment endpoints into scan frame
      Pt2 a = transformPt(seg.a, c, s, t);
      Pt2 b = transformPt(seg.b, c, s, t);
      Seg2 segT{a, b};

      Pt2 q = closestPointOnSegment(segT, p);
      double d2 = sqr(p.x - q.x) + sqr(p.y - q.y);
      if (d2 < out_d2) {
        out_d2 = d2;
        out_closest = q;
        ok = true;
      }
    }
    return ok;
  }

  // “Point-to-line ICP” style:
  // - For each scan point p, find closest point q on transformed template segments
  // - Build correspondences (q -> p) as if point-to-point (q maps to p)
  // This is a common practical approximation: q lies on the line => reduces sliding.
  FitOut runPointToLineICP(const std::vector<Pt2>& cloud, double init_theta) const
  {
    FitOut O;
    O.cloud = cloud;
    O.init_theta = init_theta;

    if ((int)cloud.size() < min_matches_) {
      O.reason = "Not enough cropped points: " + std::to_string(cloud.size());
      return O;
    }

    // Init: centroid translation, specified yaw
    Pt2 muCloud, muTpl;
    computeCentroid(cloud, muCloud);
    computeCentroid(template_pts_, muTpl);

    double theta = wrapPi(init_theta);
    Pt2 t{ muCloud.x - muTpl.x, muCloud.y - muTpl.y };

    double last_err = std::numeric_limits<double>::infinity();
    const double max_d2 = sqr(max_corr_dist_);

    for (int it = 0; it < max_icp_iters_; it++) {
      std::vector<Pt2> A; A.reserve(cloud.size()); // q on template
      std::vector<Pt2> B; B.reserve(cloud.size()); // p scan
      std::vector<std::pair<Pt2, Pt2>> pairs;
      pairs.reserve(cloud.size());

      const double c = std::cos(theta), s = std::sin(theta);

      double err = 0.0;
      int used = 0;

      for (const auto& p : cloud) {
        Pt2 q; double d2;
        if (!closestPointOnTransformedTemplate(p, c, s, t, q, d2)) continue;
        if (d2 > max_d2) continue;

        // A (template closest point) should move onto B (scan point)
        A.push_back(q);
        B.push_back(p);
        pairs.push_back({q, p});
        err += d2;
        used++;
      }

      O.used = used;
      O.pairs = pairs;

      if (used < min_matches_) {
        O.reason = "Used matches too low: " + std::to_string(used);
        return O;
      }

      err /= (double)used;

      double dtheta; Pt2 dt;
      bestFit2D_pointToPoint(A, B, dtheta, dt);

      theta = wrapPi(theta + dtheta);
      t.x += dt.x;
      t.y += dt.y;

      if (std::abs(last_err - err) < 1e-7) {
        last_err = err;
        break;
      }
      last_err = err;
    }

    O.theta = theta;
    O.t = t;
    O.rmse = std::sqrt(std::max(0.0, last_err));

    // For visualization: transform template POINTS into scan
    O.tpl_transformed.reserve(template_pts_.size());
    const double c = std::cos(theta), s = std::sin(theta);
    for (const auto& tp : template_pts_) O.tpl_transformed.push_back(transformPt(tp, c, s, t));

    O.ok = true;
    return O;
  }

  bool poseScanToBase(const geometry_msgs::msg::PoseStamped& in_scan_pose,
                      geometry_msgs::msg::PoseStamped& out_base_pose)
  {
    try {
      auto tf = tf_buffer_.lookupTransform(
        base_frame_, in_scan_pose.header.frame_id, tf2::TimePointZero);
      tf2::doTransform(in_scan_pose, out_base_pose, tf);
      return true;
    } catch (const std::exception& e) {
      RCLCPP_WARN(this->get_logger(),
        "TF lookup failed (%s -> %s): %s",
        in_scan_pose.header.frame_id.c_str(), base_frame_.c_str(), e.what());
      return false;
    }
  }

  static double yawFromQuatMsg(const geometry_msgs::msg::Quaternion& qmsg) {
    tf2::Quaternion q;
    tf2::fromMsg(qmsg, q);
    double r,p,y;
    tf2::Matrix3x3(q).getRPY(r,p,y);
    return wrapPi(y);
  }

  static geometry_msgs::msg::Quaternion quatFromYaw(double yaw) {
    tf2::Quaternion q;
    q.setRPY(0,0,yaw);
    return tf2::toMsg(q);
  }

  void publishDockTF(const rclcpp::Time& stamp, double x, double y, double yaw)
  {
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = stamp;
    t.header.frame_id = base_frame_;
    t.child_frame_id = dock_frame_;
    t.transform.translation.x = x;
    t.transform.translation.y = y;
    t.transform.translation.z = 0.0;
    t.transform.rotation = quatFromYaw(yaw);
    tf_broadcaster_->sendTransform(t);
  }

  visualization_msgs::msg::Marker makePointsMarker(
      const std::string& frame, const rclcpp::Time& stamp,
      const std::string& ns, int id, double scale,
      float r, float g, float b,
      const std::vector<Pt2>& pts) const
  {
    visualization_msgs::msg::Marker m;
    m.header.frame_id = frame;
    m.header.stamp = stamp;
    m.ns = ns;
    m.id = id;
    m.type = visualization_msgs::msg::Marker::POINTS;
    m.action = visualization_msgs::msg::Marker::ADD;
    m.pose.orientation.w = 1.0;
    m.scale.x = scale;
    m.scale.y = scale;
    m.color.a = 1.0;
    m.color.r = r; m.color.g = g; m.color.b = b;

    m.points.reserve(pts.size());
    for (const auto& p : pts) {
      geometry_msgs::msg::Point gp;
      gp.x = p.x; gp.y = p.y; gp.z = 0.0;
      m.points.push_back(gp);
    }
    return m;
  }

  visualization_msgs::msg::Marker makeCorrMarker(
      const std::string& frame, const rclcpp::Time& stamp,
      const std::string& ns, int id, double scale,
      const std::vector<std::pair<Pt2, Pt2>>& pairs) const
  {
    visualization_msgs::msg::Marker m;
    m.header.frame_id = frame;
    m.header.stamp = stamp;
    m.ns = ns;
    m.id = id;
    m.type = visualization_msgs::msg::Marker::LINE_LIST;
    m.action = visualization_msgs::msg::Marker::ADD;
    m.pose.orientation.w = 1.0;
    m.scale.x = scale;
    m.color.a = 0.6;
    m.color.b = 1.0;

    m.points.reserve(pairs.size() * 2);
    for (const auto& pr : pairs) {
      geometry_msgs::msg::Point a, b;
      a.x = pr.first.x;  a.y = pr.first.y;  a.z = 0.0;
      b.x = pr.second.x; b.y = pr.second.y; b.z = 0.0;
      m.points.push_back(a);
      m.points.push_back(b);
    }
    return m;
  }

  void onScan(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    // 1) Crop
    std::vector<Pt2> cloud = scanToCroppedCloud(*msg);

    if (debug_markers_) {
      pub_crop_->publish(makePointsMarker(
        msg->header.frame_id, msg->header.stamp,
        "dock_debug_crop", 1, 0.03f,
        1.0f, 0.0f, 0.0f,
        cloud));
    }

    if ((int)cloud.size() < min_matches_) {
      stable_count_ = 0;
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
        "Dock NOT detected: cropped_pts=%zu (need >= %d)",
        cloud.size(), min_matches_);
      return;
    }

    // 2) Run point-to-line ICP twice (0 and pi) and pick lower rmse
    FitOut F0 = runPointToLineICP(cloud, 0.0);
    FitOut F1 = runPointToLineICP(cloud, M_PI);

    FitOut* best = nullptr;
    if (F0.ok && F1.ok) best = (F0.rmse <= F1.rmse) ? &F0 : &F1;
    else if (F0.ok) best = &F0;
    else if (F1.ok) best = &F1;

    if (!best) {
      stable_count_ = 0;
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
        "Dock NOT detected: %s | alt: %s",
        F0.reason.c_str(), F1.reason.c_str());
      return;
    }

    // 3) Transform to base
    geometry_msgs::msg::PoseStamped dock_pose_scan;
    dock_pose_scan.header = msg->header;
    dock_pose_scan.pose.position.x = best->t.x;
    dock_pose_scan.pose.position.y = best->t.y;
    dock_pose_scan.pose.position.z = 0.0;
    dock_pose_scan.pose.orientation = quatFromYaw(best->theta);

    geometry_msgs::msg::PoseStamped dock_pose_base;
    if (!poseScanToBase(dock_pose_scan, dock_pose_base)) {
      stable_count_ = 0;
      return;
    }

    double x_b = dock_pose_base.pose.position.x;
    double y_b = dock_pose_base.pose.position.y;
    double yaw_b = yawFromQuatMsg(dock_pose_base.pose.orientation);

    // 4) Gate quality
    bool ok_quality = (best->used >= min_matches_ok_) && (best->rmse <= rmse_max_);

    // 5) Gate jumps
    bool ok_jump = true;
    if (has_last_raw_) {
      double dx = x_b - last_raw_x_;
      double dy = y_b - last_raw_y_;
      double dxy = std::sqrt(dx*dx + dy*dy);
      double dyaw = std::abs(wrapPi(yaw_b - last_raw_yaw_));
      if (dxy > jump_xy_max_ || dyaw > jump_yaw_max_) ok_jump = false;
    }

    if (!ok_quality || !ok_jump) {
      stable_count_ = 0;
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
        "Dock NOT published | used=%d rmse=%.3f okQ=%d okJump=%d | init_theta=%.2f | base=(%.2f,%.2f,yaw=%.2f)",
        best->used, best->rmse, (int)ok_quality, (int)ok_jump, best->init_theta,
        x_b, y_b, yaw_b);
      return;
    }

    // Update last raw
    last_raw_x_ = x_b; last_raw_y_ = y_b; last_raw_yaw_ = yaw_b;
    has_last_raw_ = true;

    // 6) EMA smoothing
    if (!has_filt_) {
      filt_x_ = x_b; filt_y_ = y_b; filt_yaw_ = yaw_b;
      has_filt_ = true;
    } else {
      const double a = std::clamp(ema_alpha_, 0.0, 1.0);
      filt_x_ = a * x_b + (1.0 - a) * filt_x_;
      filt_y_ = a * y_b + (1.0 - a) * filt_y_;
      double dyaw = wrapPi(yaw_b - filt_yaw_);
      filt_yaw_ = wrapPi(filt_yaw_ + a * dyaw);
    }

    stable_count_++;
    if (stable_count_ >= require_stable_n_) {
      publishDockTF(msg->header.stamp, filt_x_, filt_y_, filt_yaw_);
    }

    // Debug markers for best hypothesis
    if (debug_markers_) {
      pub_tpl_->publish(makePointsMarker(
        msg->header.frame_id, msg->header.stamp,
        "dock_debug_tpl", 2, 0.05f,
        0.0f, 1.0f, 0.0f,
        best->tpl_transformed));

      pub_corr_->publish(makeCorrMarker(
        msg->header.frame_id, msg->header.stamp,
        "dock_debug_corr", 3, 0.01f,
        best->pairs));
    }

    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
      "Dock OK (pt-to-line) | used=%d rmse=%.3f stable=%d/%d | init_theta=%.2f | base_raw=(%.2f,%.2f,yaw=%.2f) | base_filt=(%.2f,%.2f,yaw=%.2f)",
      best->used, best->rmse, stable_count_, require_stable_n_, best->init_theta,
      x_b, y_b, yaw_b, filt_x_, filt_y_, filt_yaw_);
  }

  // Frames
  std::string base_frame_;
  std::string dock_frame_;

  // Template
  double gap_, leg_len_, step_;
  std::vector<Pt2> template_pts_;
  std::vector<Seg2> segs_;

  // ICP + gating
  int max_icp_iters_;
  double max_corr_dist_;
  int min_matches_;

  // Crop
  double crop_rmin_, crop_rmax_, crop_xmin_, crop_xmax_;

  // Publish robustness
  double rmse_max_;
  int min_matches_ok_;
  double jump_xy_max_;
  double jump_yaw_max_;
  double ema_alpha_;
  int require_stable_n_;

  // State
  bool has_last_raw_{false};
  double last_raw_x_{0.0}, last_raw_y_{0.0}, last_raw_yaw_{0.0};

  bool has_filt_{false};
  double filt_x_{0.0}, filt_y_{0.0}, filt_yaw_{0.0};

  int stable_count_{0};

  // ROS
  bool debug_markers_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_scan_;

  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pub_crop_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pub_tpl_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pub_corr_;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DockDetectTFPointToLineNode>());
  rclcpp::shutdown();
  return 0;
}

