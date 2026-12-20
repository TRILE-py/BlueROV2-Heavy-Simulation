#include "rov2/actuation.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace rov2 {

std::optional<ThrusterArray<double>> to_thrust_newtons(
    const ThrusterCommand& command, const ThrusterArray<ThrustBounds>& bounds)
{
  ThrusterArray<double> force{};
  for (std::size_t i = 0; i < force.size(); ++i) {
    const auto [reverse, forward] = bounds[i];
    const double value = command[i];
    if (!std::isfinite(value) || std::abs(value) > 1.0 ||
        !std::isfinite(reverse) || !std::isfinite(forward) ||
        reverse > 0.0 || forward < 0.0) {
      return std::nullopt;
    }
    force[i] = value < 0.0 ? -value * reverse : value * forward;
  }
  return force;
}

ActuatorGate::ActuatorGate(Backend owner, WatchdogClock::duration timeout,
                           ThrusterCommand magnitude_limits)
  : owner_(owner), timeout_(timeout), limits_(magnitude_limits)
{
  const auto valid_limit = [](double limit) {
    return std::isfinite(limit) && limit >= 0.0 && limit <= 1.0;
  };
  if (timeout_ <= WatchdogClock::duration::zero() ||
      !std::all_of(limits_.begin(), limits_.end(), valid_limit)) {
    throw std::invalid_argument("Invalid actuator timeout or magnitude limits");
  }
}

SafeOutput ActuatorGate::stop(OutputStatus status)
{
  armed_ = false;
  last_command_.reset();
  output_ = {{}, status};
  return output_;
}

bool ActuatorGate::check_time(WatchdogClock::time_point now)
{
  if (last_clock_ && now < *last_clock_) {
    stop(OutputStatus::clock_error);
    return false;
  }
  last_clock_ = now;
  return true;
}

bool ActuatorGate::arm(Backend source, WatchdogClock::time_point now,
                       bool connected, bool required_inputs_valid)
{
  if (source != owner_ || armed_ || output_.status == OutputStatus::emergency_stop ||
      !check_time(now)) {
    return false;
  }
  if (!connected || !required_inputs_valid) {
    stop(connected ? OutputStatus::invalid_inputs : OutputStatus::disconnected);
    return false;
  }
  armed_ = true;
  armed_at_ = now;
  output_ = {{}, OutputStatus::waiting_for_command};
  return true;
}

SafeOutput ActuatorGate::disarm()
{
  return output_.status == OutputStatus::emergency_stop ? output_ : stop(OutputStatus::disarmed);
}

SafeOutput ActuatorGate::emergency_stop()
{
  return stop(OutputStatus::emergency_stop);
}

bool ActuatorGate::clear_emergency_stop()
{
  if (output_.status != OutputStatus::emergency_stop) {
    return false;
  }
  stop(OutputStatus::disarmed);
  return true;
}

bool ActuatorGate::submit(Backend source, const ThrusterCommand& command,
                          WatchdogClock::time_point issued, WatchdogClock::time_point now)
{
  if (source != owner_ || !armed_ || !check_time(now)) {
    return false;
  }
  if (now - last_command_.value_or(armed_at_) >= timeout_) {
    stop(OutputStatus::timeout);
    return false;
  }
  if (issued <= armed_at_ || issued > now || now - issued >= timeout_ ||
      (last_command_ && issued <= *last_command_) ||
      !std::all_of(command.begin(), command.end(), [](double x) { return std::isfinite(x); })) {
    stop(OutputStatus::invalid_command);
    return false;
  }
  for (std::size_t i = 0; i < command.size(); ++i) {
    output_.command[i] = std::clamp(command[i], -limits_[i], limits_[i]);
  }
  last_command_ = issued;
  output_.status = OutputStatus::active;
  return true;
}

SafeOutput ActuatorGate::tick(WatchdogClock::time_point now,
                             bool connected, bool required_inputs_valid)
{
  if (!armed_ || !check_time(now)) {
    return output_;
  }
  if (!connected || !required_inputs_valid) {
    return stop(connected ? OutputStatus::invalid_inputs : OutputStatus::disconnected);
  }
  if (now - last_command_.value_or(armed_at_) >= timeout_) {
    return stop(OutputStatus::timeout);
  }
  return output_;
}

}  // namespace rov2
