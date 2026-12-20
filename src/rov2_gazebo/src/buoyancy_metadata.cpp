#include <gz/plugin/Register.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/CenterOfVolume.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/Volume.hh>
#include <sdf/Box.hh>
#include <sdf/Geometry.hh>

namespace rov2
{
class BuoyancyMetadata final : public gz::sim::System,
  public gz::sim::ISystemConfigure,
  public gz::sim::ISystemConfigurePriority,
  public gz::sim::ISystemPreUpdate
{
public:
  void Configure(
    const gz::sim::Entity & entity, const std::shared_ptr<const sdf::Element> &,
    gz::sim::EntityComponentManager &, gz::sim::EventManager &) override
  {
    model_ = gz::sim::Model(entity);
  }

  PriorityType ConfigurePriority() override
  {
    return -10;
  }

  void PreUpdate(const gz::sim::UpdateInfo &, gz::sim::EntityComponentManager & ecm) override
  {
    using gz::sim::components::CenterOfVolume;
    using gz::sim::components::CollisionElement;
    using gz::sim::components::Volume;

    // Harmonic's Buoyancy system initializes these components only for new
    // entities. Reset World restores the original ECM without those components.
    const auto link = model_.LinkByName(ecm, "base_link");
    if (link == gz::sim::kNullEntity) {
      return;
    }
    const bool missing_volume = ecm.Component<Volume>(link) == nullptr;
    const bool missing_center = ecm.Component<CenterOfVolume>(link) == nullptr;
    if (!missing_volume && !missing_center) {
      return;
    }

    const auto collision = gz::sim::Link(link).CollisionByName(ecm, "displacement");
    const auto * element = ecm.Component<CollisionElement>(collision);
    if (!element || !element->Data().Geom() || !element->Data().Geom()->BoxShape()) {
      return;
    }

    if (missing_volume) {
      const double volume = element->Data().Geom()->BoxShape()->Shape().Volume();
      ecm.CreateComponent(link, Volume(volume));
    }
    if (missing_center) {
      ecm.CreateComponent(link, CenterOfVolume(element->Data().RawPose().Pos()));
    }
  }

private:
  gz::sim::Model model_{gz::sim::kNullEntity};
};
}  // namespace rov2

GZ_ADD_PLUGIN(
  rov2::BuoyancyMetadata,
  gz::sim::System,
  gz::sim::ISystemConfigure,
  gz::sim::ISystemConfigurePriority,
  gz::sim::ISystemPreUpdate)
