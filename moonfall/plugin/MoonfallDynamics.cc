// Thrusters and orbital relative motion for a moonfall-dreams craft (gz-sim 8 model system).
//
//   in   /<model>/command/motor_speed   gz.msgs.Actuators, PX4's ESC output (SIM_GZ_EC)
//        8 reversible channels, PWM-ish 1100..1900 (1500 = off, 0 = disarmed)
//   out  /model/<model>/thrusters       gz.msgs.Actuators, 16 nozzle forces in N (20 Hz)
//        /model/<model>/truth           gz.msgs.Odometry, world pose and world-frame
//                                       linear and angular velocity (50 Hz)
//
// Nozzles: an Apollo-style block at each of the four arm tips, a +/- tangent pair
// (channels 0-3) and a +/- body-z pair (channels 4-7). A positive command fires the
// nozzle that pushes the craft along +axis.
//
// Orbit: Clohessy-Wiltshire (Hill) forces about a circular reference orbit whose
// origin is the world origin: world +Z radial (away from the Moon), +X along-track,
// +Y cross-track. The links carry <gravity>false</gravity> while the world keeps
// gravity, so the IMU still reads 1 g at rest (an air-bearing table, not orbit) and
// PX4's estimator aligns as usual.
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <mutex>
#include <string>

#include <gz/math/Pose3.hh>
#include <gz/math/Vector3.hh>
#include <gz/msgs/actuators.pb.h>
#include <gz/msgs/odometry.pb.h>
#include <gz/msgs/Utility.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/transport/Node.hh>

namespace moonfall
{
using namespace gz;
using namespace sim;

constexpr int kChannels = 8;
constexpr int kNozzles = 16;

class MoonfallDynamics : public System, public ISystemConfigure, public ISystemPreUpdate
{
public:
  void Configure(const Entity &_entity, const std::shared_ptr<const sdf::Element> &_sdf,
                 EntityComponentManager &_ecm, EventManager &) override
  {
    this->model = Model(_entity);
    const std::string name = this->model.Name(_ecm);
    const std::string linkName = _sdf->Get<std::string>("link_name", "base_link").first;
    this->link = Link(this->model.LinkByName(_ecm, linkName));
    this->link.EnableVelocityChecks(_ecm, true);
    this->maxThrust = _sdf->Get<double>("max_thrust", 1.0).first;
    this->arm = _sdf->Get<double>("arm", 0.174).first;
    this->armZ = _sdf->Get<double>("arm_z", 0.032).first;
    this->meanMotion = _sdf->Get<double>("mean_motion", 8.892e-4).first *
                       _sdf->Get<double>("orbit_scale", 1.0).first;
    this->timeout = _sdf->Get<double>("command_timeout", 0.5).first;

    const std::array<std::array<double, 2>, 4> tips{{{1, 1}, {-1, 1}, {1, -1}, {-1, -1}}};
    for (int i = 0; i < 4; ++i)
    {
      const math::Vector3d p(tips[i][0] * this->arm, tips[i][1] * this->arm, this->armZ);
      const math::Vector3d radial = math::Vector3d(tips[i][0], tips[i][1], 0).Normalized();
      this->pos[i] = p;
      this->axis[i] = math::Vector3d(-radial.Y(), radial.X(), 0);
      this->pos[4 + i] = p;
      this->axis[4 + i] = math::Vector3d::UnitZ;
    }

    const std::string cmd =
        _sdf->Get<std::string>("command_topic", "/" + name + "/command/motor_speed").first;
    this->node.Subscribe(cmd, &MoonfallDynamics::OnCommand, this);
    this->pub = this->node.Advertise<msgs::Actuators>("/model/" + name + "/thrusters");
    this->truthPub = this->node.Advertise<msgs::Odometry>("/model/" + name + "/truth");
  }

  void PreUpdate(const UpdateInfo &_info, EntityComponentManager &_ecm) override
  {
    if (_info.paused)
      return;
    const auto pose = this->link.WorldPose(_ecm);
    const auto vel = this->link.WorldLinearVelocity(_ecm);
    const auto inertial = this->link.WorldInertial(_ecm);
    if (!pose || !vel || !inertial)
      return;

    std::array<double, kChannels> u{};
    {
      std::lock_guard<std::mutex> lock(this->mutex);
      const double age = std::chrono::duration<double>(std::chrono::steady_clock::now() - this->stamp).count();
      if (age < this->timeout)
        u = this->command;
    }

    math::Vector3d force, torque;
    std::array<double, kNozzles> nozzle{};
    for (int k = 0; k < kChannels; ++k)
    {
      const double f = u[k] * this->maxThrust;
      nozzle[2 * k + (f < 0 ? 1 : 0)] = std::abs(f);
      const math::Vector3d fk = this->axis[k] * f;
      force += fk;
      torque += this->pos[k].Cross(fk);
    }
    const math::Quaterniond &q = pose->Rot();
    math::Vector3d worldForce = q.RotateVector(force);
    const math::Vector3d worldTorque = q.RotateVector(torque);

    const double m = inertial->MassMatrix().Mass();
    const double n = this->meanMotion;
    const math::Vector3d &p = pose->Pos();
    worldForce += m * math::Vector3d(-2.0 * n * vel->Z(), -n * n * p.Y(), 3.0 * n * n * p.Z() + 2.0 * n * vel->X());
    this->link.AddWorldWrench(_ecm, worldForce, worldTorque);

    if (_info.simTime - this->lastTruth >= std::chrono::milliseconds(20))
    {
      this->lastTruth = _info.simTime;
      const auto w = this->link.WorldAngularVelocity(_ecm);
      msgs::Odometry odom;
      const auto sec = std::chrono::duration_cast<std::chrono::nanoseconds>(_info.simTime).count();
      odom.mutable_header()->mutable_stamp()->set_sec(sec / 1000000000);
      odom.mutable_header()->mutable_stamp()->set_nsec(sec % 1000000000);
      msgs::Set(odom.mutable_pose(), *pose);
      msgs::Set(odom.mutable_twist()->mutable_linear(), *vel);
      if (w)
        msgs::Set(odom.mutable_twist()->mutable_angular(), *w);
      this->truthPub.Publish(odom);
    }

    if (_info.simTime - this->lastPub > std::chrono::milliseconds(50))
    {
      this->lastPub = _info.simTime;
      msgs::Actuators out;
      for (double f : nozzle)
        out.add_velocity(f);
      this->pub.Publish(out);
    }
  }

private:
  void OnCommand(const msgs::Actuators &_msg)
  {
    std::array<double, kChannels> u{};
    for (int k = 0; k < kChannels && k < _msg.velocity_size(); ++k)
    {
      const double raw = _msg.velocity(k);
      if (std::isfinite(raw) && raw > 500.0)
        u[k] = std::clamp((raw - 1500.0) / 400.0, -1.0, 1.0);
    }
    std::lock_guard<std::mutex> lock(this->mutex);
    this->command = u;
    this->stamp = std::chrono::steady_clock::now();
  }

  Model model{kNullEntity};
  Link link{kNullEntity};
  transport::Node node;
  transport::Node::Publisher pub, truthPub;
  std::chrono::steady_clock::duration lastTruth{0};
  std::mutex mutex;
  std::array<double, kChannels> command{};
  std::chrono::steady_clock::time_point stamp{};
  std::chrono::steady_clock::duration lastPub{0};
  std::array<math::Vector3d, kChannels> pos, axis;
  double maxThrust{1.0}, arm{0.174}, armZ{0.032}, meanMotion{8.892e-4}, timeout{0.5};
};
}  // namespace moonfall

GZ_ADD_PLUGIN(moonfall::MoonfallDynamics, gz::sim::System, gz::sim::ISystemConfigure,
              gz::sim::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(moonfall::MoonfallDynamics, "moonfall::MoonfallDynamics")
