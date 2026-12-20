#include "rov2/controller.hpp"
#include "rov2/sensor_conversions.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>

using namespace rov2;
using namespace std::chrono_literals;

#define CHECK(expression) do { \
  if (!(expression)) { std::cerr << "Failed at line " << __LINE__ << '\n'; return EXIT_FAILURE; } \
} while (false)

int main()
{
  const Vec3 v{1, 2, 3};
  CHECK((enu_to_ned(v) == Vec3{2, 1, -3}));
  CHECK((flu_to_frd(v) == Vec3{1, -2, -3}));
  CHECK(ned_to_enu(enu_to_ned(v)) == v);
  CHECK(frd_to_flu(flu_to_frd(v)) == v);
  const Quaternion q = flu_enu_to_frd_ned({});
  CHECK(std::abs(q.w + std::sqrt(0.5)) < 1e-12 && std::abs(q.z + std::sqrt(0.5)) < 1e-12);
  CHECK(std::abs(frd_ned_to_flu_enu(q).w - 1.0) < 1e-12);
  const Covariance3 covariance{{{1, 2, 3}, {2, 4, 5}, {3, 5, 6}}};
  CHECK(flu_to_frd_covariance(covariance)[0][2] == -3);
  CHECK(enu_to_ned_covariance(covariance)[0][2] == -5);
  CHECK((velocity_at_body_origin({0, 2, 0}, {0, 0, 1}, {1, 0, 0}) == Vec3{0, 1, 0}));

  const Timing timing{{Clock::simulation, 3, 10ms}, {Clock::simulation, 3, 12ms}, 10ms};
  const auto imu = imu_from_flu(timing, v, v);
  CHECK(imu.value.specific_force_frd_m_s2 == flu_to_frd(v));
  CHECK(timing.latency() == 2ms);
  CHECK(sample_status(imu, {Clock::simulation, 3, 15ms}, 10ms) == Status::valid);
  CHECK(sample_status(imu, {Clock::simulation, 3, 25ms}, 10ms) == Status::stale);
  CHECK(sample_status(imu, {Clock::simulation, 4, 0ms}, 10ms) == Status::clock_mismatch);
  CHECK(sample_status(imu, {Clock::simulation, 3, 15ms}, 10ms, timing.acquired) == Status::out_of_order);
  CHECK(sample_status(imu, {Clock::simulation, 3, 11ms}, 10ms) == Status::invalid);
  CHECK(dvl_from_flu(timing, v, {}, covariance, 0, Status::no_bottom_lock).status ==
        Status::no_bottom_lock);
  const auto dvl = dvl_from_flu(timing, v, {0, 0, -0.16}, covariance, 3, Status::valid);
  CHECK(dvl.status == Status::valid && dvl.value.sensor_offset_frd_m[2] == 0.16);
  CHECK(dvl.value.bottom_velocity_frd_m_s == flu_to_frd(v));
  const auto infinity = std::numeric_limits<double>::infinity();
  CHECK(altimeter_from_range(timing, {infinity, 0.3, 8.0}, {}).status == Status::no_echo);
  CHECK(altimeter_from_range(timing, {-infinity, 0.3, 8.0}, {}).status == Status::below_range);
  CHECK(altimeter_from_range(timing, {2.0, 0.3, 8.0}, {}).status == Status::valid);

  ThrusterArray<ThrustBounds> bounds;
  bounds.fill({-40.0, 50.0});  // test fixture only
  ThrusterCommand command{1.0, -1.0, 0.5, -0.5, 0, 0, 0, 1.0};
  const auto force = to_thrust_newtons(command, bounds);
  CHECK(force && (*force)[static_cast<unsigned>(Thruster::t2)] == -40.0 && (*force)[7] == 50.0);
  ThrusterCommand limits;
  limits.fill(0.6);
  ActuatorGate gate(Backend::ardusub, 100ms, limits);
  const WatchdogClock::time_point start{};
  CHECK(!gate.arm(Backend::custom_controller, start, true, true));
  CHECK(gate.arm(Backend::ardusub, start, true, true));
  CHECK(!gate.submit(Backend::custom_controller, command, start + 1ms, start + 1ms));
  CHECK(gate.submit(Backend::ardusub, command, start + 1ms, start + 1ms));
  CHECK(gate.tick(start + 2ms, true, true).command[1] == -0.6);
  CHECK(!gate.submit(Backend::ardusub, command, start + 101ms, start + 101ms));
  const auto timed_out = gate.tick(start + 101ms, true, true);
  CHECK(timed_out.status == OutputStatus::timeout && timed_out.command == ThrusterCommand{});
  CHECK(gate.arm(Backend::ardusub, start + 102ms, true, true));
  CHECK(!gate.submit(Backend::ardusub, command, start + 101ms, start + 103ms));
  CHECK(gate.tick(start + 103ms, true, true).status == OutputStatus::invalid_command);
  CHECK(gate.arm(Backend::ardusub, start + 104ms, true, true));
  CHECK(gate.submit(Backend::ardusub, command, start + 105ms, start + 105ms));
  CHECK(gate.tick(start + 106ms, false, true).status == OutputStatus::disconnected);
  CHECK(gate.tick(start + 107ms, true, true).command == ThrusterCommand{});
  CHECK(gate.arm(Backend::ardusub, start + 108ms, true, true));
  CHECK(gate.tick(start + 109ms, true, false).status == OutputStatus::invalid_inputs);
  CHECK(gate.emergency_stop().status == OutputStatus::emergency_stop);
  CHECK(gate.disarm().status == OutputStatus::emergency_stop);
  CHECK(!gate.arm(Backend::ardusub, start + 110ms, true, true));
  CHECK(gate.clear_emergency_stop());
  CHECK(gate.arm(Backend::ardusub, start + 111ms, true, true));
  command[0] = std::numeric_limits<double>::quiet_NaN();
  CHECK(!to_thrust_newtons(command, bounds));
  CHECK(!gate.submit(Backend::ardusub, command, start + 112ms, start + 112ms));
}
