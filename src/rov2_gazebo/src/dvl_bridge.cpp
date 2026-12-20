#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <limits>
#include <mutex>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <gz/msgs/dvl_velocity_tracking.pb.h>
#include <gz/transport/Node.hh>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/range.hpp>

using namespace std::chrono_literals;

class DvlBridge : public rclcpp::Node
{
public:
  DvlBridge() : Node("rov2_dvl_bridge")
  {
    velocity_ = create_publisher<geometry_msgs::msg::TwistWithCovarianceStamped>(
      "/rov2/dvl/velocity", rclcpp::SensorDataQoS());
    range_ = create_publisher<sensor_msgs::msg::Range>(
      "/rov2/dvl/bottom_range", rclcpp::SensorDataQoS());
    status_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      "/rov2/dvl/status", rclcpp::SensorDataQoS());
    timer_ = create_wall_timer(5ms, [this]() { publish_ready(); });
    if (!transport_.Subscribe("/rov2/dvl/raw", &DvlBridge::receive, this)) {
      throw std::runtime_error("Cannot subscribe to Gazebo DVL");
    }
  }

  ~DvlBridge() override
  {
    transport_.Unsubscribe("/rov2/dvl/raw");
  }

private:
  using Sample = gz::msgs::DVLVelocityTracking;

  void receive(const Sample & sample)
  {
    if (!sample.has_header() || !sample.header().has_stamp()) {
      return;
    }
    const auto & stamp = sample.header().stamp();
    std::lock_guard<std::mutex> lock(mutex_);
    const rclcpp::Time time(stamp.sec(), stamp.nsec(), RCL_ROS_TIME);
    if (!pending_.empty() && time <= pending_.back().first) {
      pending_.clear();
    }
    if (pending_.size() == 8) {
      pending_.pop_front();
    }
    pending_.emplace_back(time, sample);
  }

  void publish_ready()
  {
    const auto current = now();
    std::lock_guard<std::mutex> lock(mutex_);
    if (current < last_time_) {
      pending_.clear();
      last_publish_ = current;
      timed_out_ = false;
    }
    last_time_ = current;
    while (!pending_.empty() &&
      (current - pending_.front().first).nanoseconds() >= 30000000)
    {
      const auto & [stamp, sample] = pending_.front();
      if (current - stamp < rclcpp::Duration(300ms)) {
        publish(stamp, sample);
        last_publish_ = current;
        timed_out_ = false;
      }
      pending_.pop_front();
    }
    if (!timed_out_ && current - last_publish_ > rclcpp::Duration(300ms)) {
      publish_status(current, "NO_DATA", diagnostic_msgs::msg::DiagnosticStatus::STALE, 0);
      timed_out_ = true;
    }
  }

  void publish_status(const rclcpp::Time & stamp, const char * state,
    uint8_t level, unsigned int beams)
  {
    diagnostic_msgs::msg::DiagnosticArray report;
    report.header.stamp = stamp;
    report.header.frame_id = "rov2_dvl_link";
    auto & status = report.status.emplace_back();
    status.name = "rov2/dvl/bottom_track";
    status.hardware_id = "gazebo_dvl";
    status.level = level;
    status.message = state;
    auto & beam_count = status.values.emplace_back();
    beam_count.key = "locked_beams";
    beam_count.value = std::to_string(beams);
    status_->publish(report);
  }

  void publish(const rclcpp::Time & stamp, const Sample & sample)
  {
    const auto & estimate = sample.velocity();
    const auto & mean = estimate.mean();
    const auto locked = std::count_if(sample.beams().begin(), sample.beams().end(),
      [](const auto & beam) {return beam.locked();});
    const double distance = sample.target().range().mean();
    const bool valid = sample.target().type() == gz::msgs::DVLTrackingTarget::DVL_TARGET_BOTTOM &&
      sample.target().has_range() && distance >= 0.05 && distance <= 50.0 &&
      locked >= 3 && estimate.has_mean() &&
      estimate.reference() == gz::msgs::DVLKinematicEstimate::DVL_REFERENCE_SHIP &&
      estimate.covariance_size() == 9 &&
      std::isfinite(mean.x()) && std::isfinite(mean.y()) && std::isfinite(mean.z());

    const double invalid = std::numeric_limits<double>::quiet_NaN();
    geometry_msgs::msg::TwistWithCovarianceStamped velocity;
    velocity.header.stamp = stamp;
    velocity.header.frame_id = "rov2_dvl_link";
    velocity.twist.twist.linear.x = valid ? mean.x() : invalid;
    velocity.twist.twist.linear.y = valid ? mean.y() : invalid;
    velocity.twist.twist.linear.z = valid ? mean.z() : invalid;
    velocity.twist.twist.angular.x = invalid;
    velocity.twist.twist.angular.y = invalid;
    velocity.twist.twist.angular.z = invalid;
    for (int row = 0; row < 3; ++row) {
      for (int col = 0; col < 3; ++col) {
        velocity.twist.covariance[row * 6 + col] =
          valid ? estimate.covariance(row * 3 + col) : invalid;
      }
      velocity.twist.covariance[(row + 3) * 7] = invalid;
    }
    sensor_msgs::msg::Range range;
    range.header = velocity.header;
    range.header.frame_id = "rov2_dvl_range";
    range.radiation_type = sensor_msgs::msg::Range::ULTRASOUND;
    range.field_of_view = 52.0 * std::acos(-1.0) / 180.0;
    range.min_range = 0.05;
    range.max_range = 50.0;
    range.range = valid ? distance : invalid;
    velocity_->publish(velocity);
    range_->publish(range);
    publish_status(stamp, valid ? "BOTTOM_LOCK" : "NO_BOTTOM_LOCK",
      valid ? diagnostic_msgs::msg::DiagnosticStatus::OK :
      diagnostic_msgs::msg::DiagnosticStatus::WARN, locked);
  }

  rclcpp::Publisher<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr velocity_;
  rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr range_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr status_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::mutex mutex_;
  std::deque<std::pair<rclcpp::Time, Sample>> pending_;
  rclcpp::Time last_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_publish_{0, 0, RCL_ROS_TIME};
  bool timed_out_{false};
  gz::transport::Node transport_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DvlBridge>());
  rclcpp::shutdown();
}
