// A non-rotating marker that rides with another model (gz-sim 8 model system).
//
// Every step the marker model is placed at the target link's world position plus a
// fixed world-frame offset, with identity orientation: it translates with the target
// but never turns with it, so it can be tracked from the world (LVLH) frame while the
// target spins. The marker has no collision and exerts nothing on the target. It lags
// the target by one physics step (4 ms).
//
//   out  <topic>   gz.msgs.Odometry, marker world pose and the target link's world
//                  linear velocity (angular velocity zero), at <rate> Hz
#include <chrono>
#include <string>

#include <gz/math/Pose3.hh>
#include <gz/math/Vector3.hh>
#include <gz/msgs/odometry.pb.h>
#include <gz/msgs/Utility.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/transport/Node.hh>

namespace moonfall
{
using namespace gz;
using namespace sim;

class MoonfallMarker : public System, public ISystemConfigure, public ISystemPreUpdate
{
public:
  void Configure(const Entity &_entity, const std::shared_ptr<const sdf::Element> &_sdf,
                 EntityComponentManager &_ecm, EventManager &) override
  {
    this->model = Model(_entity);
    const std::string name = this->model.Name(_ecm);
    this->targetModel = _sdf->Get<std::string>("target_model", "moonfall_station_0").first;
    this->targetLink = _sdf->Get<std::string>("target_link", "base_link").first;
    this->offset = _sdf->Get<math::Vector3d>("offset", math::Vector3d::Zero).first;
    const double rate = _sdf->Get<double>("rate", 50.0).first;
    this->period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(1.0 / rate));
    this->frameId = _sdf->Get<std::string>("frame_id", "world").first;
    this->childFrameId = name;
    const std::string topic = _sdf->Get<std::string>("topic", "/model/" + name + "/odometry").first;
    this->pub = this->node.Advertise<msgs::Odometry>(topic);
  }

  void PreUpdate(const UpdateInfo &_info, EntityComponentManager &_ecm) override
  {
    if (!this->link.Valid(_ecm))
    {
      // The target is spawned by PX4 after the world loads.
      const Entity m = _ecm.EntityByComponents(components::Name(this->targetModel), components::Model());
      if (m == kNullEntity)
        return;
      this->link = Link(Model(m).LinkByName(_ecm, this->targetLink));
      if (!this->link.Valid(_ecm))
        return;
      this->link.EnableVelocityChecks(_ecm, true);
    }
    const auto pose = this->link.WorldPose(_ecm);
    if (!pose)
      return;
    const math::Pose3d marker(pose->Pos() + this->offset, math::Quaterniond::Identity);
    this->model.SetWorldPoseCmd(_ecm, marker);

    if (_info.simTime - this->lastPub < this->period)
      return;
    this->lastPub = _info.simTime;
    msgs::Odometry odom;
    const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(_info.simTime).count();
    odom.mutable_header()->mutable_stamp()->set_sec(ns / 1000000000);
    odom.mutable_header()->mutable_stamp()->set_nsec(ns % 1000000000);
    auto *frame = odom.mutable_header()->add_data();
    frame->set_key("frame_id");
    frame->add_value(this->frameId);
    auto *child = odom.mutable_header()->add_data();
    child->set_key("child_frame_id");
    child->add_value(this->childFrameId);
    msgs::Set(odom.mutable_pose(), marker);
    if (const auto vel = this->link.WorldLinearVelocity(_ecm))
      msgs::Set(odom.mutable_twist()->mutable_linear(), *vel);
    this->pub.Publish(odom);
  }

private:
  Model model{kNullEntity};
  Link link{kNullEntity};
  std::string targetModel, targetLink, frameId, childFrameId;
  math::Vector3d offset;
  transport::Node node;
  transport::Node::Publisher pub;
  std::chrono::steady_clock::duration period{std::chrono::milliseconds(20)}, lastPub{0};
};
}  // namespace moonfall

GZ_ADD_PLUGIN(moonfall::MoonfallMarker, gz::sim::System, gz::sim::ISystemConfigure,
              gz::sim::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(moonfall::MoonfallMarker, "moonfall::MoonfallMarker")
