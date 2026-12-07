// Lunar gravity in a world that keeps Earth gravity (gz-sim 8 world system).
//
// PX4's EKF2 assumes 9.80665 m/s^2. With the world's gravity set to the Moon's,
// an IMU at rest reads 1.62 m/s^2 and the filter sees an 8 m/s^2 accelerometer
// bias. So the world keeps <gravity>0 0 -9.8</gravity>, which is what the IMU
// sensors subtract, and this system pushes every free link up by
// m (g_world - g_moon) at its centre of mass. The net pull on each body is
// 1.62 m/s^2: free fall, wheel loads and contact forces are lunar, while a
// resting IMU still reads 1 g and a falling one reads the 8.18 m/s^2 lift.
//
//   <plugin filename="lunar-gravity-system" name="lunar::LunarGravity">
//     <gravity>1.62</gravity>
//   </plugin>
//
// Links of static models and links with <gravity>false</gravity> are left alone.
#include <string>
#include <utility>
#include <vector>

#include <gz/math/Vector3.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Gravity.hh>
#include <gz/sim/components/Inertial.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Static.hh>

namespace lunar
{
using namespace gz;
using namespace sim;

class LunarGravity : public System, public ISystemConfigure, public ISystemPreUpdate
{
public:
  void Configure(const Entity &_entity, const std::shared_ptr<const sdf::Element> &_sdf,
                 EntityComponentManager &_ecm, EventManager &) override
  {
    const double target = _sdf->Get<double>("gravity", 1.62).first;
    math::Vector3d world(0, 0, -9.8);
    if (const auto *g = _ecm.Component<components::Gravity>(_entity))
      world = g->Data();
    // Force per kilogram: cancels all of the world's gravity but `target`.
    this->lift = world.Length() > 1e-6 ? -world * (1.0 - target / world.Length()) : math::Vector3d::Zero;
    gzmsg << "LunarGravity: world " << world << ", net " << target << " m/s^2" << std::endl;
  }

  void PreUpdate(const UpdateInfo &_info, EntityComponentManager &_ecm) override
  {
    if (this->first || _ecm.HasNewEntities() || _ecm.HasEntitiesMarkedForRemoval())
    {
      this->first = false;
      this->links.clear();
      _ecm.Each<components::Link, components::Inertial>(
          [&](const Entity &_e, const components::Link *, const components::Inertial *_in) -> bool
          {
            const Entity top = topLevelModel(_e, _ecm);
            const auto *isStatic = _ecm.Component<components::Static>(top);
            if (isStatic && isStatic->Data())
              return true;
            const auto *enabled = _ecm.Component<components::GravityEnabled>(_e);
            if (enabled && !enabled->Data())
              return true;
            Link link(_e);
            link.EnableVelocityChecks(_ecm, true);
            this->links.emplace_back(_e, _in->Data().MassMatrix().Mass());
            return true;
          });
    }
    if (_info.paused)
      return;
    for (const auto &[entity, mass] : this->links)
      Link(entity).AddWorldForce(_ecm, this->lift * mass);
  }

private:
  math::Vector3d lift;
  std::vector<std::pair<Entity, double>> links;
  bool first{true};
};
}  // namespace lunar

GZ_ADD_PLUGIN(lunar::LunarGravity, gz::sim::System, gz::sim::ISystemConfigure, gz::sim::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(lunar::LunarGravity, "lunar::LunarGravity")
