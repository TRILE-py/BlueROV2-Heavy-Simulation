#pragma once

#include "rov2/data.hpp"

#include <array>
#include <chrono>
#include <optional>

namespace rov2 {

struct Wrench {
  Vec3 force_frd_n{};
  Vec3 moment_frd_nm{};
};

enum class Thruster { t1, t2, t3, t4, t5, t6, t7, t8 };
template<class Value>
using ThrusterArray = std::array<Value, 8>;
using ThrusterCommand = ThrusterArray<double>;

struct ThrustBounds {
  double reverse_n{};  // signed lower endpoint, <= 0
  double forward_n{};  // signed upper endpoint, >= 0
};

// A linear normalized-to-force mapping, with configurable endpoints per T200.
// PWM calibration and physical channel mapping belong to the actuator adapter.
std::optional<ThrusterArray<double>> to_thrust_newtons(
    const ThrusterCommand& command, const ThrusterArray<ThrustBounds>& bounds);

enum class Backend { ardusub, custom_controller };
enum class OutputStatus {
  disarmed, waiting_for_command, active, emergency_stop,
  disconnected, invalid_inputs, invalid_command, timeout, clock_error
};

using WatchdogClock = std::chrono::steady_clock;

struct SafeOutput {
  ThrusterCommand command{};
  OutputStatus status{OutputStatus::disarmed};
};

// One instance per actuator sink. Use from a single serialized actuator loop.
// The owner is fixed for the sink's lifetime. Stop the old sink before switching.
class ActuatorGate {
public:
  ActuatorGate(Backend owner, WatchdogClock::duration timeout,
               ThrusterCommand magnitude_limits);
  ActuatorGate(const ActuatorGate&) = delete;
  ActuatorGate& operator=(const ActuatorGate&) = delete;

  bool arm(Backend source, WatchdogClock::time_point now,
           bool connected, bool required_inputs_valid);
  SafeOutput disarm();
  SafeOutput emergency_stop();
  bool clear_emergency_stop();

  // Timestamp at command creation, mapped into the sink's steady clock.
  bool submit(Backend source, const ThrusterCommand& command,
              WatchdogClock::time_point issued, WatchdogClock::time_point now);
  SafeOutput tick(WatchdogClock::time_point now, bool connected, bool required_inputs_valid);

private:
  SafeOutput stop(OutputStatus status);
  bool check_time(WatchdogClock::time_point now);

  const Backend owner_;
  const WatchdogClock::duration timeout_;
  const ThrusterCommand limits_;
  SafeOutput output_{};
  bool armed_{};
  std::optional<WatchdogClock::time_point> last_clock_{};
  WatchdogClock::time_point armed_at_{};
  std::optional<WatchdogClock::time_point> last_command_{};
};

}  // namespace rov2
