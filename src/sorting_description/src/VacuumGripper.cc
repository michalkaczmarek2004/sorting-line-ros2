// Copyright 2026 michal
// SPDX-License-Identifier: Apache-2.0
//
// VacuumGripper - Gazebo Harmonic (gz-sim 8) system plugin.
//
// Attach it to the robot model. While the command topic is `true`, the plugin
// looks for a model whose name starts with <model_prefix> and whose canonical
// link is within <max_distance> of the suction tip. When it finds one it creates
// a fixed joint between the tool link and that product (same mechanism as the
// built-in DetachableJoint system, but the child is chosen at run time).
// `false` removes the joint and the product falls under gravity.
//
// SDF parameters:
//   <parent_link>     tool link of the robot (default: link_6)
//   <tip_offset>      suction point in the parent-link frame (default: 0 0 0)
//   <max_distance>    attach radius [m] (default: 0.05)
//   <model_prefix>    only models whose name starts with this (default: product_)
//   <command_topic>   gz.msgs.Boolean in   (default: /gripper/command)
//   <state_topic>     gz.msgs.Boolean out  (default: /gripper/state) true = holding
//   <attached_topic>  gz.msgs.StringMsg out (default: /gripper/attached) model name

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/stringmsg.pb.h>

#include <chrono>
#include <limits>
#include <mutex>
#include <string>

#include <gz/common/Console.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Vector3.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/DetachableJoint.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/transport/Node.hh>

namespace sorting_description
{

class VacuumGripper
  : public gz::sim::System,
  public gz::sim::ISystemConfigure,
  public gz::sim::ISystemPreUpdate
{
public:
  void Configure(
    const gz::sim::Entity & entity,
    const std::shared_ptr<const sdf::Element> & sdf,
    gz::sim::EntityComponentManager & ecm,
    gz::sim::EventManager &) override
  {
    model_ = gz::sim::Model(entity);
    if (!model_.Valid(ecm)) {
      gzerr << "[VacuumGripper] must be attached to a model\n";
      return;
    }
    parentLinkName_ = sdf->Get<std::string>("parent_link", "link_6").first;
    tipOffset_ = sdf->Get<gz::math::Vector3d>("tip_offset", gz::math::Vector3d::Zero).first;
    maxDistance_ = sdf->Get<double>("max_distance", 0.05).first;
    prefix_ = sdf->Get<std::string>("model_prefix", "product_").first;
    const auto cmdTopic = sdf->Get<std::string>("command_topic", "/gripper/command").first;
    const auto stateTopic = sdf->Get<std::string>("state_topic", "/gripper/state").first;
    const auto attachedTopic =
      sdf->Get<std::string>("attached_topic", "/gripper/attached").first;

    node_.Subscribe(cmdTopic, &VacuumGripper::OnCommand, this);
    statePub_ = node_.Advertise<gz::msgs::Boolean>(stateTopic);
    attachedPub_ = node_.Advertise<gz::msgs::StringMsg>(attachedTopic);
    gzmsg << "[VacuumGripper] parent_link=" << parentLinkName_ << " cmd=" << cmdTopic
          << " state=" << stateTopic << " max_distance=" << maxDistance_ << "\n";
  }

  void PreUpdate(
    const gz::sim::UpdateInfo & info,
    gz::sim::EntityComponentManager & ecm) override
  {
    if (info.paused) {
      return;
    }
    if (parentLink_ == gz::sim::kNullEntity) {
      parentLink_ = model_.LinkByName(ecm, parentLinkName_);
      if (parentLink_ == gz::sim::kNullEntity) {
        return;
      }
    }

    bool want;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      want = requested_;
    }

    if (want && joint_ == gz::sim::kNullEntity) {
      TryAttach(ecm);
    } else if (!want && joint_ != gz::sim::kNullEntity) {
      ecm.RequestRemoveEntity(joint_, true);
      gzmsg << "[VacuumGripper] released " << attachedName_ << "\n";
      joint_ = gz::sim::kNullEntity;
      attachedName_.clear();
    }

    // Publish state at ~20 Hz of simulation time.
    if (info.simTime - lastPublish_ >= std::chrono::milliseconds(50)) {
      lastPublish_ = info.simTime;
      gz::msgs::Boolean state;
      state.set_data(joint_ != gz::sim::kNullEntity);
      statePub_.Publish(state);
      gz::msgs::StringMsg name;
      name.set_data(attachedName_);
      attachedPub_.Publish(name);
    }
  }

private:
  void OnCommand(const gz::msgs::Boolean & msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    requested_ = msg.data();
  }

  void TryAttach(gz::sim::EntityComponentManager & ecm)
  {
    const gz::math::Pose3d parentPose = gz::sim::worldPose(parentLink_, ecm);
    const gz::math::Vector3d tip = parentPose.Pos() + parentPose.Rot().RotateVector(tipOffset_);

    gz::sim::Entity bestLink = gz::sim::kNullEntity;
    std::string bestName;
    double bestDist = std::numeric_limits<double>::max();

    ecm.Each<gz::sim::components::Model, gz::sim::components::Name>(
      [&](const gz::sim::Entity & entity, const gz::sim::components::Model *,
      const gz::sim::components::Name * name) -> bool
      {
        if (name->Data().rfind(prefix_, 0) != 0) {
          return true;
        }
        gz::sim::Model candidate(entity);
        const gz::sim::Entity link = candidate.CanonicalLink(ecm);
        if (link == gz::sim::kNullEntity) {
          return true;
        }
        const double d = (gz::sim::worldPose(link, ecm).Pos() - tip).Length();
        if (d < bestDist) {
          bestDist = d;
          bestLink = link;
          bestName = name->Data();
        }
        return true;
      });

    if (bestLink == gz::sim::kNullEntity || bestDist > maxDistance_) {
      return;  // keep trying while the command stays true
    }

    joint_ = ecm.CreateEntity();
    ecm.CreateComponent(
      joint_,
      gz::sim::components::DetachableJoint({parentLink_, bestLink, "fixed"}));
    attachedName_ = bestName;
    gzmsg << "[VacuumGripper] attached " << bestName << " (d=" << bestDist << " m)\n";
  }

  gz::sim::Model model_{gz::sim::kNullEntity};
  gz::sim::Entity parentLink_{gz::sim::kNullEntity};
  gz::sim::Entity joint_{gz::sim::kNullEntity};
  std::string parentLinkName_;
  std::string prefix_;
  std::string attachedName_;
  gz::math::Vector3d tipOffset_;
  double maxDistance_{0.05};

  gz::transport::Node node_;
  gz::transport::Node::Publisher statePub_;
  gz::transport::Node::Publisher attachedPub_;
  std::mutex mutex_;
  bool requested_{false};
  std::chrono::steady_clock::duration lastPublish_{0};
};

}  // namespace sorting_description

GZ_ADD_PLUGIN(
  sorting_description::VacuumGripper,
  gz::sim::System,
  sorting_description::VacuumGripper::ISystemConfigure,
  sorting_description::VacuumGripper::ISystemPreUpdate)

GZ_ADD_PLUGIN_ALIAS(sorting_description::VacuumGripper, "sorting_description::VacuumGripper")
