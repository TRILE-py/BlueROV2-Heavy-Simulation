#pragma once

#include "rov2/data.hpp"

#include <algorithm>
#include <limits>

namespace rov2 {

inline bool finite_vector(const Vec3& value)
{
  return std::all_of(value.begin(), value.end(), [](double x) { return std::isfinite(x); });
}

// Use when source IMU axes are FLU and aligned with the vehicle body.
// The current ArduSub Gazebo IMU already emits FRD.
inline Sample<Imu> imu_from_flu(Timing timing, Vec3 specific_force_m_s2, Vec3 angular_rate_rad_s)
{
  const bool valid = finite_vector(specific_force_m_s2) && finite_vector(angular_rate_rad_s);
  return {
    {flu_to_frd(specific_force_m_s2), flu_to_frd(angular_rate_rad_s), {}, {}},
    timing, valid ? Status::valid : Status::invalid, {},
  };
}

// Use for the existing aligned DVL bridge. Match velocity and lock by acquisition stamp.
inline Sample<Dvl> dvl_from_flu(Timing timing, Vec3 velocity_m_s, Vec3 offset_m,
                               const Covariance3& covariance, unsigned locked_beams,
                               Status lock_status)
{
  if (lock_status != Status::valid) {
    return {{}, timing, lock_status, {}};
  }
  const bool valid = finite_vector(velocity_m_s) && finite_vector(offset_m) &&
    std::all_of(covariance.begin(), covariance.end(), finite_vector);
  return {
    {flu_to_frd(velocity_m_s), flu_to_frd(offset_m),
     flu_to_frd_covariance(covariance), locked_beams},
    timing, valid ? Status::valid : Status::invalid, {},
  };
}

// ROS Range conventions used by the existing Ping bridge.
inline Sample<PingAltimeter> altimeter_from_range(
    Timing timing, SlantRange range, SensorPose pose_frd)
{
  Status status = Status::invalid;
  if (std::isfinite(range.min_m) && std::isfinite(range.max_m) &&
      range.min_m >= 0.0 && range.max_m >= range.min_m) {
    if (range.distance_m == std::numeric_limits<double>::infinity()) {
      status = Status::no_echo;
    } else if (range.distance_m == -std::numeric_limits<double>::infinity()) {
      status = Status::below_range;
    } else if (range.distance_m >= range.min_m && range.distance_m <= range.max_m) {
      status = Status::valid;
    }
  }
  return {{range, pose_frd}, timing, status, {}};
}

}  // namespace rov2
