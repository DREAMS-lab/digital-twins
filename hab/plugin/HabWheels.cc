// Reaction-wheel torque for the hab payload (gz-sim 8 model plugin).
//
// PX4's wheel mixer publishes gz.msgs.Actuators on
// /model/<name>/command/motor_speed. The velocity field is (output - 100),
// so 0 is no torque and the sign follows the normalized motor command.
// A positive command torques both wheels about +Z and puts the opposite
// torque on the body. The wheel joint is free about that axis, so the
// reaction has to be applied to the body explicitly.
#include <mutex>

#include <gz/msgs/actuators.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/transport/Node.hh>

namespace hab
{
using namespace gz;
using namespace sim;

class Wheels : public System, public ISystemConfigure, public ISystemPreUpdate
{
public:
  void Configure(const Entity &_entity, const std::shared_ptr<const sdf::Element> &_sdf,
                 EntityComponentManager &_ecm, EventManager &) override
  {
    this->model = Model(_entity);
    this->scale = _sdf->Get<double>("torque_per_count", 0.00002).first;
    this->top = Link(this->model.LinkByName(_ecm, "wheel_top"));
    this->bottom = Link(this->model.LinkByName(_ecm, "wheel_bottom"));
    this->body = Link(this->model.LinkByName(_ecm, "base_link"));
    const std::string topic = "/model/" + this->model.Name(_ecm) + "/command/motor_speed";
    this->node.Subscribe(topic, &Wheels::onActuators, this);
  }

  void PreUpdate(const UpdateInfo &_info, EntityComponentManager &_ecm) override
  {
    if (_info.paused || this->top.Entity() == kNullEntity)
      return;
    double a = 0.0;
    double b = 0.0;
    {
      std::lock_guard<std::mutex> lock(this->mu);
      a = this->v0;
      b = this->v1;
    }
    this->torque(this->top, _ecm, this->scale * a);
    this->torque(this->bottom, _ecm, this->scale * b);
  }

private:
  void onActuators(const msgs::Actuators &_msg)
  {
    std::lock_guard<std::mutex> lock(this->mu);
    this->v0 = _msg.velocity_size() > 0 ? _msg.velocity(0) : 0.0;
    this->v1 = _msg.velocity_size() > 1 ? _msg.velocity(1) : 0.0;
  }

  void torque(Link &_link, EntityComponentManager &_ecm, double tau_z) const
  {
    math::Vector3d about{0, 0, tau_z};
    if (const auto pose = _link.WorldPose(_ecm))
      about = pose->Rot().RotateVector(about);
    _link.AddWorldWrench(_ecm, math::Vector3d::Zero, about);
    // Opposite torque on the body: clockwise from above, which is +yaw in NED.
    if (this->body.Entity() != kNullEntity)
      this->body.AddWorldWrench(_ecm, math::Vector3d::Zero, -about);
  }

  Model model{kNullEntity};
  Link top{kNullEntity};
  Link bottom{kNullEntity};
  Link body{kNullEntity};
  transport::Node node;
  std::mutex mu;
  double v0{0.0};
  double v1{0.0};
  double scale{0.00002};
};
}  // namespace hab

GZ_ADD_PLUGIN(hab::Wheels, gz::sim::System, gz::sim::ISystemConfigure, gz::sim::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(hab::Wheels, "hab::Wheels")
