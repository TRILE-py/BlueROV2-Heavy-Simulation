#pragma once

#include "rov2/frames.hpp"

#include <chrono>
#include <cmath>
#include <cstdint>
#include <optional>
#include <vector>

namespace rov2 {

using Duration = std::chrono::nanoseconds;

enum class Clock { simulation, monotonic };
enum class Status {
  missing, valid, invalid, stale, clock_mismatch, out_of_order,
  no_bottom_lock, below_range, no_echo
};

struct Stamp {
  // Adapters synchronize acquisition and reception within the same clock and epoch.
  // Increment epoch on reset and clear buffered samples and algorithm state.
  Clock clock{Clock::simulation};
  std::uint64_t epoch{};
  Duration time{};
};

struct Timing {
  Stamp acquired{};
  Stamp received{};
  std::optional<Duration> sample_period{};

  std::optional<Duration> latency() const
  {
    if (acquired.clock != received.clock || acquired.epoch != received.epoch ||
        acquired.time < Duration::zero() || received.time < acquired.time) {
      return std::nullopt;
    }
    return received.time - acquired.time;
  }
};

template<class Value>
struct Sample {
  Value value{};
  Timing timing{};
  Status status{Status::missing};
  std::optional<double> confidence{};  // [0, 1], absent if unavailable
};

// Call on ingress with the previous accepted acquisition stamp to reject duplicates.
// Call on each control tick without previous to recheck the age of buffered data.
template<class Value>
Status sample_status(const Sample<Value>& sample, Stamp now, Duration max_age,
                     std::optional<Stamp> previous = std::nullopt)
{
  if (sample.status == Status::missing) {
    return Status::missing;
  }
  const auto& stamp = sample.timing.acquired;
  if (now.clock != stamp.clock || now.epoch != stamp.epoch ||
      sample.timing.received.clock != stamp.clock ||
      sample.timing.received.epoch != stamp.epoch ||
      (previous && (previous->clock != stamp.clock || previous->epoch != stamp.epoch))) {
    return Status::clock_mismatch;
  }
  if (!sample.timing.latency() || sample.timing.received.time > now.time ||
      max_age <= Duration::zero() ||
      (sample.timing.sample_period && *sample.timing.sample_period <= Duration::zero()) ||
      (sample.confidence && (!std::isfinite(*sample.confidence) ||
       *sample.confidence < 0.0 || *sample.confidence > 1.0))) {
    return Status::invalid;
  }
  if (previous && stamp.time <= previous->time) {
    return Status::out_of_order;
  }
  return now.time - stamp.time > max_age ? Status::stale : sample.status;
}

struct Imu {
  Vec3 specific_force_frd_m_s2{};
  Vec3 angular_rate_frd_rad_s{};
  std::optional<Covariance3> specific_force_covariance{};
  std::optional<Covariance3> angular_rate_covariance{};
};

struct Depth {
  double below_surface_m{};  // positive down relative to calibrated water surface
  std::optional<double> pressure_pa{};
};

struct Dvl {
  // Bottom-relative velocity at the sensor origin, expressed in body FRD axes.
  Vec3 bottom_velocity_frd_m_s{};
  Vec3 sensor_offset_frd_m{};
  std::optional<Covariance3> velocity_covariance{};
  unsigned locked_beams{};
};

struct SlantRange {
  double distance_m{};
  double min_m{};
  double max_m{};
};

struct SensorPose {
  Vec3 offset_frd_m{};
  Quaternion sensor_to_frd{};
};

struct PingAltimeter {
  SlantRange range{};
  SensorPose pose{};
};

struct Ping360Beam {
  SensorPose pose{};
  // Angle in the sensor frame from +x towards +y about +z, in radians.
  double bearing_rad{};
  double first_bin_center_m{};
  double bin_spacing_m{};
  std::vector<std::uint8_t> intensity{};  // native Ping intensity counts
};

struct Ping360Scan {
  SensorPose pose{};
  double first_bearing_rad{};
  double bearing_step_rad{};  // signed in the same convention as Ping360Beam
  double min_range_m{};
  double max_range_m{};
  std::vector<double> ranges_m{};
  std::vector<Status> echo_status{};  // one status per bearing
};

struct EstimatedState {
  Sample<Vec3> position_ned_m{};
  Sample<Vec3> velocity_ned_m_s{};
  Sample<Quaternion> frd_to_ned{};
  Sample<Vec3> angular_rate_frd_rad_s{};
  Sample<Depth> depth{};
};

struct ControlInput {
  Stamp now{};
  Duration step{};
  Sample<Imu> imu{};
  Sample<Depth> depth{};
  Sample<Dvl> dvl{};
  Sample<PingAltimeter> altimeter{};
  Sample<Ping360Beam> ping360_beam{};
  Sample<Ping360Scan> ping360_scan{};
  EstimatedState estimate{};
};

}  // namespace rov2
