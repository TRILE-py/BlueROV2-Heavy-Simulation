#pragma once

#include <array>
#include <cstddef>

namespace rov2 {

using Vec3 = std::array<double, 3>;
using Covariance3 = std::array<std::array<double, 3>, 3>;

struct Quaternion {
  double w{1.0};
  double x{};
  double y{};
  double z{};
};

constexpr Vec3 enu_to_ned(Vec3 v) { return {v[1], v[0], -v[2]}; }
constexpr Vec3 ned_to_enu(Vec3 v) { return enu_to_ned(v); }
constexpr Vec3 flu_to_frd(Vec3 v) { return {v[0], -v[1], -v[2]}; }
constexpr Vec3 frd_to_flu(Vec3 v) { return flu_to_frd(v); }

constexpr Quaternion multiply(Quaternion a, Quaternion b)
{
  return {
    a.w*b.w - a.x*b.x - a.y*b.y - a.z*b.z,
    a.w*b.x + a.x*b.w + a.y*b.z - a.z*b.y,
    a.w*b.y - a.x*b.z + a.y*b.w + a.z*b.x,
    a.w*b.z + a.x*b.y - a.y*b.x + a.z*b.w,
  };
}

// Both changes of basis are their own inverse as rotations.
constexpr Quaternion flu_enu_to_frd_ned(Quaternion body_to_world)
{
  constexpr double h = 0.7071067811865475244;
  return multiply(multiply({0, h, h, 0}, body_to_world), {0, 1, 0, 0});
}

constexpr Quaternion frd_ned_to_flu_enu(Quaternion body_to_world)
{
  return flu_enu_to_frd_ned(body_to_world);
}

namespace detail {
constexpr Covariance3 remap_covariance(
    const Covariance3& covariance, std::array<std::size_t, 3> index, Vec3 sign)
{
  Covariance3 result{};
  for (std::size_t i = 0; i < 3; ++i) {
    for (std::size_t j = 0; j < 3; ++j) {
      result[i][j] = sign[i] * sign[j] * covariance[index[i]][index[j]];
    }
  }
  return result;
}
}  // namespace detail

constexpr Covariance3 enu_to_ned_covariance(const Covariance3& covariance)
{
  return detail::remap_covariance(covariance, {1, 0, 2}, {1, 1, -1});
}

constexpr Covariance3 flu_to_frd_covariance(const Covariance3& covariance)
{
  return detail::remap_covariance(covariance, {0, 1, 2}, {1, -1, -1});
}

constexpr Vec3 cross(Vec3 a, Vec3 b)
{
  return {a[1]*b[2] - a[2]*b[1], a[2]*b[0] - a[0]*b[2], a[0]*b[1] - a[1]*b[0]};
}

constexpr Vec3 velocity_at_body_origin(
    Vec3 velocity_at_sensor_frd, Vec3 angular_rate_frd, Vec3 sensor_offset_frd)
{
  const Vec3 rotational = cross(angular_rate_frd, sensor_offset_frd);
  return {
    velocity_at_sensor_frd[0] - rotational[0],
    velocity_at_sensor_frd[1] - rotational[1],
    velocity_at_sensor_frd[2] - rotational[2],
  };
}

}  // namespace rov2
