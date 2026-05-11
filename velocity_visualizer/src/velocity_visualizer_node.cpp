#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <tf2/transform_datatypes.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <deque>
#include <cmath>
#include <string>
#include <memory>
#include <algorithm>

namespace velocity_visualizer
{

struct VelocityHistory
{
  rclcpp::Time stamp;
  geometry_msgs::msg::Point position;
  geometry_msgs::msg::Vector3 linear;
  geometry_msgs::msg::Vector3 angular;
};

class VelocityVisualizerNode : public rclcpp::Node
{
public:
  explicit VelocityVisualizerNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("velocity_visualizer", options)
  {
    // --- Declare parameters ---
    this->declare_parameter<std::string>("odom_topic", "/odom");
    this->declare_parameter<std::string>("marker_topic", "/velocity_marker");
    this->declare_parameter<std::string>("marker_frame", "");
    this->declare_parameter<double>("marker_lifetime", 1.0);
    this->declare_parameter<double>("linear_scale", 1.0);
    this->declare_parameter<double>("angular_scale", 0.5);
    this->declare_parameter<double>("accel_scale", 0.5);
    this->declare_parameter<double>("min_speed_threshold", 0.01);
    this->declare_parameter<double>("min_accel_threshold", 0.08);
    this->declare_parameter<double>("accel_smoothing_alpha", 0.2);
    this->declare_parameter<double>("max_speed_for_color", 2.0);
    this->declare_parameter<bool>("show_linear", true);
    this->declare_parameter<bool>("show_angular", true);
    this->declare_parameter<bool>("show_acceleration", true);
    this->declare_parameter<bool>("show_trajectory", true);
    this->declare_parameter<int>("history_size", 20);
    this->declare_parameter<double>("arrow_width", 0.05);

    // --- Get parameters ---
    odom_topic_           = this->get_parameter("odom_topic").as_string();
    marker_topic_         = this->get_parameter("marker_topic").as_string();
    marker_frame_         = this->get_parameter("marker_frame").as_string();
    marker_lifetime_      = this->get_parameter("marker_lifetime").as_double();
    linear_scale_         = this->get_parameter("linear_scale").as_double();
    angular_scale_        = this->get_parameter("angular_scale").as_double();
    accel_scale_          = this->get_parameter("accel_scale").as_double();
    min_speed_threshold_  = this->get_parameter("min_speed_threshold").as_double();
    min_accel_threshold_  = this->get_parameter("min_accel_threshold").as_double();
    accel_smoothing_alpha_ = std::clamp(
      this->get_parameter("accel_smoothing_alpha").as_double(), 0.0, 1.0);
    max_speed_for_color_  = this->get_parameter("max_speed_for_color").as_double();
    show_linear_          = this->get_parameter("show_linear").as_bool();
    show_angular_         = this->get_parameter("show_angular").as_bool();
    show_acceleration_    = this->get_parameter("show_acceleration").as_bool();
    show_trajectory_      = this->get_parameter("show_trajectory").as_bool();
    history_size_         = this->get_parameter("history_size").as_int();
    arrow_width_          = this->get_parameter("arrow_width").as_double();

    // --- Publishers ---
    marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
      marker_topic_, rclcpp::QoS(10).reliable());

    // --- Subscribers ---
    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_, rclcpp::SensorDataQoS(),
      std::bind(&VelocityVisualizerNode::odomCallback, this, std::placeholders::_1));

    RCLCPP_INFO(this->get_logger(),
      "\n=== Velocity Visualizer Started ===\n"
      "  Subscribing to: %s\n"
      "  Publishing to:  %s\n"
      "  Marker frame:   %s\n"
      "  Lifetime:       %.2f s\n"
      "  Linear scale:   %.2f\n"
      "  Angular scale:  %.2f\n"
      "  Accel scale:    %.2f\n"
      "  History size:   %d\n"
      "  Arrow width:    %.2f",
      odom_topic_.c_str(), marker_topic_.c_str(),
      marker_frame_.empty() ? "<odom header frame>" : marker_frame_.c_str(),
      marker_lifetime_,
      linear_scale_, angular_scale_, accel_scale_,
      history_size_, arrow_width_);
  }

private:
  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    current_odom_ = msg;

    // --- Store history ---
    VelocityHistory hist;
    hist.stamp    = msg->header.stamp;
    hist.position = msg->pose.pose.position;
    hist.linear   = msg->twist.twist.linear;
    hist.angular  = msg->twist.twist.angular;

    history_.push_back(hist);
    if (history_.size() > static_cast<size_t>(history_size_)) {
      history_.pop_front();
    }

    // --- Calculate acceleration ---
    geometry_msgs::msg::Vector3 acceleration;
    acceleration.x = 0.0;
    acceleration.y = 0.0;
    acceleration.z = 0.0;
    bool acceleration_valid = false;

    if (history_.size() >= 2) {
      const auto & curr = history_.back();
      const auto & prev = history_[history_.size() - 2];
      double dt = (curr.stamp - prev.stamp).seconds();
      if (dt > 0.001) {
        acceleration.x = (curr.linear.x - prev.linear.x) / dt;
        acceleration.y = (curr.linear.y - prev.linear.y) / dt;
        acceleration.z = (curr.linear.z - prev.linear.z) / dt;
        acceleration_valid = true;
      }
    }

    if (acceleration_valid) {
      if (!has_smoothed_acceleration_) {
        smoothed_acceleration_ = acceleration;
        has_smoothed_acceleration_ = true;
      } else {
        const double a = accel_smoothing_alpha_;
        smoothed_acceleration_.x =
          a * acceleration.x + (1.0 - a) * smoothed_acceleration_.x;
        smoothed_acceleration_.y =
          a * acceleration.y + (1.0 - a) * smoothed_acceleration_.y;
        smoothed_acceleration_.z =
          a * acceleration.z + (1.0 - a) * smoothed_acceleration_.z;
      }
    }

    // --- Build MarkerArray ---
    visualization_msgs::msg::MarkerArray marker_array;
    const std::string frame_id =
      marker_frame_.empty() ? msg->header.frame_id : marker_frame_;
    const rclcpp::Time stamp = rclcpp::Time(0, 0, this->get_clock()->get_clock_type());

    // 1. Trajectory line (draw first so it's behind)
    if (show_trajectory_ && history_.size() >= 2) {
      addTrajectoryMarker(frame_id, stamp, marker_array);
    } else {
      addDeleteMarker("trajectory", 0, frame_id, stamp, marker_array);
    }

    // 2. Linear velocity arrow
    if (!show_linear_ || !addLinearVelocityMarker(msg, frame_id, stamp, marker_array)) {
      addDeleteMarker("linear_velocity", 0, frame_id, stamp, marker_array);
      addDeleteMarker("linear_velocity_text", 0, frame_id, stamp, marker_array);
    }

    // 3. Angular velocity indicator
    if (!show_angular_ || !addAngularVelocityMarker(msg, frame_id, stamp, marker_array)) {
      addDeleteMarker("angular_velocity_cylinder", 0, frame_id, stamp, marker_array);
      for (int i = 0; i < 3; ++i) {
        addDeleteMarker("angular_velocity_arrows", i, frame_id, stamp, marker_array);
      }
    }

    // 4. Acceleration arrow
    if (!show_acceleration_) {
      addDeleteMarker("acceleration", 0, frame_id, stamp, marker_array);
    } else if (has_smoothed_acceleration_) {
      addAccelerationMarker(msg, smoothed_acceleration_, frame_id, stamp, marker_array);
    }

    // --- Publish ---
    if (!marker_array.markers.empty()) {
      marker_pub_->publish(marker_array);
    }
  }

  // ================================================================
  //  Helper: marker in ODOM frame (world-fixed)
  // ================================================================
  visualization_msgs::msg::Marker makeMarker(
    const std::string & ns, int32_t id, int32_t type, int32_t action,
    const std::string & frame_id,
    const rclcpp::Time & stamp,
    const geometry_msgs::msg::Point & pos)
  {
    visualization_msgs::msg::Marker m;
    m.header.frame_id = frame_id;
    m.header.stamp    = stamp;
    m.ns              = ns;
    m.id              = id;
    m.type            = type;
    m.action          = action;
    m.lifetime        = rclcpp::Duration::from_seconds(marker_lifetime_);
    m.pose.position   = pos;
    return m;
  }

  // ================================================================
  //  Helper: transform vector from robot frame -> odom frame
  // ================================================================
  tf2::Vector3 toOdom(
    const geometry_msgs::msg::Vector3 & v_robot,
    const geometry_msgs::msg::Quaternion & q_msg)
  {
    tf2::Quaternion q;
    tf2::fromMsg(q_msg, q);
    tf2::Vector3 v(v_robot.x, v_robot.y, v_robot.z);
    return tf2::quatRotate(q, v);
  }

  // ================================================================
  //  Delete one marker by stable namespace/id
  // ================================================================
  void addDeleteMarker(
    const std::string & ns, int32_t id, const std::string & frame_id, const rclcpp::Time & stamp,
    visualization_msgs::msg::MarkerArray & array)
  {
    geometry_msgs::msg::Point p;
    auto m = makeMarker(ns, id,
      visualization_msgs::msg::Marker::SPHERE,
      visualization_msgs::msg::Marker::DELETE,
      frame_id, stamp, p);
    array.markers.push_back(m);
  }

  // ================================================================
  //  1. Linear velocity arrow
  // ================================================================
  bool addLinearVelocityMarker(
    const nav_msgs::msg::Odometry::SharedPtr & odom,
    const std::string & frame_id,
    const rclcpp::Time & stamp,
    visualization_msgs::msg::MarkerArray & array)
  {
    // Transform velocity from robot frame -> odom frame
    tf2::Vector3 v = toOdom(odom->twist.twist.linear, odom->pose.pose.orientation);
    double speed = v.length();
    if (speed < min_speed_threshold_) return false;

    double len = speed * linear_scale_;

    auto mk = makeMarker("linear_velocity", 0,
               visualization_msgs::msg::Marker::ARROW,
               visualization_msgs::msg::Marker::ADD,
               frame_id, stamp,
               odom->pose.pose.position);

    double yaw   = std::atan2(v.y(), v.x());
    double pitch = -std::atan2(v.z(), std::sqrt(v.x()*v.x() + v.y()*v.y()));
    tf2::Quaternion q;
    q.setRPY(0.0, pitch, yaw);
    mk.pose.orientation = tf2::toMsg(q);

    mk.scale.x = len;
    mk.scale.y = arrow_width_;
    mk.scale.z = arrow_width_ * 2.0;
    mk.color = speedToColor(speed, max_speed_for_color_);
    array.markers.push_back(mk);

    // Text label
    auto txt = makeMarker("linear_velocity_text", 0,
                visualization_msgs::msg::Marker::TEXT_VIEW_FACING,
                visualization_msgs::msg::Marker::ADD,
                frame_id, stamp,
                odom->pose.pose.position);
    txt.pose.position.z += 0.3;
    txt.scale.z = 0.1;
    txt.color.r = 1.0; txt.color.g = 1.0; txt.color.b = 1.0; txt.color.a = 0.9;
    char buf[32];
    snprintf(buf, sizeof(buf), "%.2f m/s", speed);
    txt.text = buf;
    array.markers.push_back(txt);
    return true;
  }

  // ================================================================
  //  2. Angular velocity (cylinder + rotating arrows)
  // ================================================================
  bool addAngularVelocityMarker(
    const nav_msgs::msg::Odometry::SharedPtr & odom,
    const std::string & frame_id,
    const rclcpp::Time & stamp,
    visualization_msgs::msg::MarkerArray & array)
  {
    double az = odom->twist.twist.angular.z;
    if (std::abs(az) < min_speed_threshold_) return false;

    auto cyl = makeMarker("angular_velocity_cylinder", 0,
                visualization_msgs::msg::Marker::CYLINDER,
                visualization_msgs::msg::Marker::ADD,
                frame_id, stamp,
                odom->pose.pose.position);
    cyl.pose.position.z += 0.4;
    double h = std::abs(az) * angular_scale_;
    cyl.scale.x = 0.08; cyl.scale.y = 0.08; cyl.scale.z = h;
    if (az > 0) { cyl.color.r = 0.0; cyl.color.g = 0.5; cyl.color.b = 1.0; }
    else        { cyl.color.r = 1.0; cyl.color.g = 0.0; cyl.color.b = 1.0; }
    cyl.color.a = 0.6;
    array.markers.push_back(cyl);

    double t = this->now().seconds();
    for (int i = 0; i < 3; ++i) {
      auto a = makeMarker("angular_velocity_arrows", i,
                visualization_msgs::msg::Marker::ARROW,
                visualization_msgs::msg::Marker::ADD,
                frame_id, stamp,
                odom->pose.pose.position);
      double ang = (2.0*M_PI*i)/3.0 + t*0.5;
      double R = 0.15;
      a.pose.position.x += R*std::cos(ang);
      a.pose.position.y += R*std::sin(ang);
      a.pose.position.z += 0.4;

      double tan = ang + (az > 0 ? M_PI/2.0 : -M_PI/2.0);
      tf2::Quaternion q; q.setRPY(0,0,tan);
      a.pose.orientation = tf2::toMsg(q);

      a.scale.x = 0.06; a.scale.y = 0.02; a.scale.z = 0.02;
      a.color = cyl.color; a.color.a = 0.8;
      array.markers.push_back(a);
    }
    return true;
  }

  // ================================================================
  //  3. Acceleration arrow (RED)
  // ================================================================
  bool addAccelerationMarker(
    const nav_msgs::msg::Odometry::SharedPtr & odom,
    const geometry_msgs::msg::Vector3 & accel_robot,
    const std::string & frame_id,
    const rclcpp::Time & stamp,
    visualization_msgs::msg::MarkerArray & array)
  {
    tf2::Vector3 a = toOdom(accel_robot, odom->pose.pose.orientation);
    double mag = std::sqrt(a.x()*a.x() + a.y()*a.y());
    if (mag < min_accel_threshold_) return false;

    double len = mag * accel_scale_;
    if (len < 0.02) return false;

    auto mk = makeMarker("acceleration", 0,
               visualization_msgs::msg::Marker::ARROW,
               visualization_msgs::msg::Marker::ADD,
               frame_id, stamp,
               odom->pose.pose.position);
    mk.pose.position.z += 0.15;

    double yaw = std::atan2(a.y(), a.x());
    tf2::Quaternion q; q.setRPY(0,0,yaw);
    mk.pose.orientation = tf2::toMsg(q);

    mk.scale.x = len;
    mk.scale.y = arrow_width_ * 0.6;
    mk.scale.z = arrow_width_ * 1.2;

    mk.color.r = 0.0; mk.color.g = 1.0; mk.color.b = 0.2; mk.color.a = 0.85;


    array.markers.push_back(mk);
    return true;
  }

  // ================================================================
  //  4. Trajectory line (green gradient)
  // ================================================================
  void addTrajectoryMarker(
    const std::string & frame_id, const rclcpp::Time & stamp,
    visualization_msgs::msg::MarkerArray & array)
  {
    geometry_msgs::msg::Point origin;
    auto marker = makeMarker("trajectory", 0,
                   visualization_msgs::msg::Marker::LINE_STRIP,
                   visualization_msgs::msg::Marker::ADD,
                   frame_id, stamp, origin);

    marker.scale.x = 0.02;

    marker.points.reserve(history_.size());
    marker.colors.reserve(history_.size());

    size_t n = history_.size();
    for (size_t i = 0; i < n; ++i) {
      geometry_msgs::msg::Point p;
      p.x = history_[i].position.x;
      p.y = history_[i].position.y;
      p.z = history_[i].position.z;
      marker.points.push_back(p);

      std_msgs::msg::ColorRGBA c;
      double t = static_cast<double>(i) / static_cast<double>(n - 1);
      c.r = 0.0;
      c.g = t;
      c.b = 0.0;
      c.a = t * 0.6;
      marker.colors.push_back(c);
    }

    array.markers.push_back(marker);
  }

  // ================================================================
  //  Utility: map speed to color (green -> yellow -> red)
  // ================================================================
  std_msgs::msg::ColorRGBA speedToColor(double speed, double max_speed)
  {
    double ratio = std::min(speed / max_speed, 1.0);

    std_msgs::msg::ColorRGBA c;
    c.a = 0.85;

    if (ratio < 0.5) {
      // Green -> Yellow
      c.r = ratio * 2.0;
      c.g = 1.0;
      c.b = 0.0;
    } else {
      // Yellow -> Red
      c.r = 1.0;
      c.g = (1.0 - ratio) * 2.0;
      c.b = 0.0;
    }
    return c;
  }

  // ================================================================
  //  Members
  // ================================================================
  // Sub / Pub
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;

  // Parameters
  std::string odom_topic_;
  std::string marker_topic_;
  std::string marker_frame_;
  double      marker_lifetime_;
  double      linear_scale_;
  double      angular_scale_;
  double      accel_scale_;
  double      min_speed_threshold_;
  double      min_accel_threshold_;
  double      accel_smoothing_alpha_;
  double      max_speed_for_color_;
  bool        show_linear_;
  bool        show_angular_;
  bool        show_acceleration_;
  bool        show_trajectory_;
  int         history_size_;
  double      arrow_width_;

  // State
  nav_msgs::msg::Odometry::SharedPtr current_odom_;
  std::deque<VelocityHistory> history_;
  geometry_msgs::msg::Vector3 smoothed_acceleration_;
  bool has_smoothed_acceleration_{false};
};

}  // namespace velocity_visualizer

// ================================================================
//  Main
// ================================================================
int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<velocity_visualizer::VelocityVisualizerNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
