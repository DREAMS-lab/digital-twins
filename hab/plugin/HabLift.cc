// Buoyancy and quadratic drag for the hab balloon (gz-sim 8 model plugin).
//
// Gravity still acts on every link. This adds an upward force on the balloon
// link and a drag force -drag * |v| * v.
//
// A 0.65 m radius sphere displaces 1.15 m^3. At 1.225 kg/m^3 that is 13.8 N,
// which climbs the 1.32 kg vehicle at about 1.2 m/s.
//
// With hold_until_enabled, the force cancels the vehicle weight and a weak
// spring keeps the spawn height, until gz.msgs.Boolean true arrives on
// /model/<name>/lift_enable. The offboard mission sends that once the camera
// has held the rover, so the climb starts while someone is watching.
#include <atomic>
#include <cmath>
#include <iostream>

#include <gz/msgs/boolean.pb.h>
#include <gz/math/Vector3.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Gravity.hh>
#include <gz/transport/Node.hh>

namespace hab
{
using namespace gz;
using namespace sim;

class LiftHold : public System, public ISystemConfigure, public ISystemPreUpdate
{
public:
  void Configure(const Entity &_entity, const std::shared_ptr<const sdf::Element> &_sdf,
                 EntityComponentManager &_ecm, EventManager &) override
  {
    this->model = Model(_entity);
    const std::string linkName = _sdf->Get<std::string>("link_name", "balloon").first;
    this->lift = _sdf->Get<double>("lift_n", 13.8).first;
    this->drag = _sdf->Get<double>("drag", 0.6).first;
    this->mass = _sdf->Get<double>("mass", 1.32).first;
    const bool hold = _sdf->Get<bool>("hold_until_enabled", false).first;
    this->enabled = !hold;
    std::cerr << "hab lift hold_until_enabled=" << hold << std::endl;
    this->link = Link(this->model.LinkByName(_ecm, linkName));
    if (this->link.Entity() != kNullEntity)
      this->link.EnableVelocityChecks(_ecm, true);
    if (hold)
    {
      const std::string topic = "/model/" + this->model.Name(_ecm) + "/lift_enable";
      this->node.Subscribe(topic, &LiftHold::onEnable, this);
    }
  }

  void PreUpdate(const UpdateInfo &_info, EntityComponentManager &_ecm) override
  {
    if (_info.paused || this->link.Entity() == kNullEntity)
      return;
    double g = 9.8;
    if (const auto *grav = _ecm.Component<components::Gravity>(worldEntity(_ecm)))
      g = std::abs(grav->Data().Z());

    double fz = this->enabled ? this->lift : this->mass * g;
    if (!this->enabled)
    {
      if (const auto pose = this->link.WorldPose(_ecm))
      {
        if (!this->haveHold)
        {
          this->zHold = pose->Pos().Z();
          this->haveHold = true;
        }
        fz += 4.0 * (this->zHold - pose->Pos().Z());
      }
      if (const auto vel = this->link.WorldLinearVelocity(_ecm))
        fz -= 3.0 * vel->Z();
    }

    math::Vector3d force(0, 0, fz);
    if (const auto vel = this->link.WorldLinearVelocity(_ecm))
    {
      const double speed = vel->Length();
      if (speed > 1e-6)
        force -= (*vel) * (this->drag * speed);
    }
    this->link.AddWorldForce(_ecm, force);
  }

private:
  void onEnable(const msgs::Boolean &_msg)
  {
    if (_msg.data())
      this->enabled = true;
  }

  Model model{kNullEntity};
  Link link{kNullEntity};
  transport::Node node;
  std::atomic<bool> enabled{true};
  bool haveHold{false};
  double zHold{0.0};
  double lift{13.8};
  double drag{0.6};
  double mass{1.32};
};
}  // namespace hab

GZ_ADD_PLUGIN(hab::LiftHold, gz::sim::System, gz::sim::ISystemConfigure, gz::sim::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(hab::LiftHold, "hab::LiftHold")
