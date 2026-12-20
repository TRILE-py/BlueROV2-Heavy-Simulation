#pragma once

#include "rov2/actuation.hpp"

#include <variant>

namespace rov2 {

struct DepthTarget { double below_surface_m{}; };
struct VelocityTarget { Vec3 ned_m_s{}; };
struct AttitudeTarget { Quaternion frd_to_ned{}; };
struct PositionTarget { Vec3 ned_m{}; };
using Target = std::variant<DepthTarget, VelocityTarget, AttitudeTarget, PositionTarget>;

enum class TargetSource { operator_command, mission };
struct Setpoint {
  Sample<Target> target{};
  TargetSource source{TargetSource::operator_command};
  Duration max_age{};
};

enum class ControllerStatus { idle, running, degraded, fault };
enum class ControllerIssue { none, invalid_step, invalid_setpoint, invalid_input, saturated };

struct ControlOutput {
  ControllerStatus status{ControllerStatus::idle};
  ControllerIssue issue{ControllerIssue::none};
  std::variant<std::monostate, Wrench, VelocityTarget, AttitudeTarget, ThrusterCommand> demand{};
};

class Controller {
public:
  virtual ~Controller() = default;
  virtual void reset() = 0;
  virtual ControlOutput update(const ControlInput& input, const Setpoint& setpoint) = 0;
};

}  // namespace rov2
