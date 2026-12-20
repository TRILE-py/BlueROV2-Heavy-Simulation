#include <array>
#include <chrono>
#include <cmath>
#include <optional>
#include <stdexcept>

#include <gz/msgs/marker.pb.h>
#include <gz/msgs/vector3d.pb.h>
#include <gz/transport/Node.hh>
#include <nav_msgs/msg/odometry.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>

using namespace std::chrono_literals;

class OceanCurrent : public rclcpp::Node
{
public:
  OceanCurrent() : Node("rov2_ocean_current")
  {
    declare_parameter("enabled", false);
    declare_parameter("speed", 0.0, range("Water speed (m/s)", 0.30, 0.01));
    declare_parameter("heading", 0.0, range("Flow toward bearing (degrees clockwise from north)",
      360.0, 1.0));
    rcl_interfaces::msg::ParameterDescriptor render;
    render.read_only = true;
    show_marker_ = declare_parameter("gui", true, render);
    if (show_marker_) {
      odometry_ = create_subscription<nav_msgs::msg::Odometry>(
        "/odom", rclcpp::SensorDataQoS(), [this](const nav_msgs::msg::Odometry &message) {
          anchor_ = message.pose.pose.position;
        });
    }
    if (!publisher_) {
      throw std::runtime_error("Cannot advertise the Gazebo ocean current topic");
    }
    timer_ = create_wall_timer(200ms, [this]() { update(); });
  }

private:
  static rcl_interfaces::msg::ParameterDescriptor range(
    const std::string &description, double max, double step)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = description;
    rcl_interfaces::msg::FloatingPointRange bounds;
    bounds.from_value = 0.0;
    bounds.to_value = max;
    bounds.step = step;
    descriptor.floating_point_range.push_back(bounds);
    return descriptor;
  }

  void update()
  {
    const double speed = get_parameter("enabled").as_bool() ? get_parameter("speed").as_double() : 0.0;
    const double bearing = get_parameter("heading").as_double() * std::acos(-1.0) / 180.0;
    const double east = std::sin(bearing);
    const double north = std::cos(bearing);

    // The official Hydrodynamics system consumes water velocity in world ENU.
    gz::msgs::Vector3d current;
    current.set_x(speed * east);
    current.set_y(speed * north);
    current.set_z(0.0);
    publisher_.Publish(current);

    if (show_marker_ && anchor_) {
      update_marker(speed, east, north);
    }
  }

  void update_marker(double speed, double east, double north)
  {
    gz::msgs::Marker marker;
    marker.set_ns("rov2_ocean_current");
    marker.set_id(1);
    if (speed == 0.0) {
      if (marker_visible_) {
        marker.set_action(gz::msgs::Marker::DELETE_MARKER);
        transport_.Request("/marker", marker);
        marker_visible_ = false;
      }
      return;
    }

    marker.set_action(gz::msgs::Marker::ADD_MODIFY);
    marker.set_type(gz::msgs::Marker::TRIANGLE_LIST);
    marker.mutable_lifetime()->set_sec(1);
    auto *material = marker.mutable_material();
    material->set_lighting(false);
    auto *color = material->mutable_diffuse();
    color->set_r(0.15);
    color->set_g(1.0);
    color->set_b(0.82);
    color->set_a(1.0);
    *material->mutable_ambient() = *color;
    *material->mutable_emissive() = *color;

    // Arrow in world XY, hovering above the ROV. /marker is the GUI scene service.
    const double length = 0.30 + speed;
    const double neck = length - 0.13;
    const std::array<std::array<double, 2>, 9> vertices{{
      {0.0, -0.018}, {neck, -0.018}, {neck, 0.018},
      {0.0, -0.018}, {neck, 0.018}, {0.0, 0.018},
      {neck, -0.065}, {length, 0.0}, {neck, 0.065},
    }};
    for (const auto &vertex : vertices) {
      auto *point = marker.add_point();
      point->set_x(anchor_->x + east * vertex[0] - north * vertex[1]);
      point->set_y(anchor_->y + north * vertex[0] + east * vertex[1]);
      point->set_z(anchor_->z + 0.30);
    }
    transport_.Request("/marker", marker);
    marker_visible_ = true;
  }

  gz::transport::Node transport_;
  gz::transport::Node::Publisher publisher_ =
    transport_.Advertise<gz::msgs::Vector3d>("/model/bluerov2_heavy/ocean_current");
  std::optional<geometry_msgs::msg::Point> anchor_;
  bool show_marker_ = false;
  bool marker_visible_ = false;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<OceanCurrent>());
  rclcpp::shutdown();
}
