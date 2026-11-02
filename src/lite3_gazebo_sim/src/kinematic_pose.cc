// Gazebo Fortress system plugin: teleports its model to the latest pose received on an
// ignition topic (default /model/<name>/set_pose, ignition.msgs.Pose, world frame).
//
// The Lite3's legs are not simulated. A kinematic driver (gz_lite3) integrates /cmd_vel with the
// gait limits, works out body height/roll/pitch from the terrain under the feet and publishes the
// pose here, so the Mid-360 and Gemini sensors on the model render from the right place.
#include <memory>
#include <mutex>
#include <string>

#include <ignition/gazebo/Model.hh>
#include <ignition/gazebo/System.hh>
#include <ignition/msgs/pose.pb.h>
#include <ignition/msgs/Utility.hh>
#include <ignition/plugin/Register.hh>
#include <ignition/transport/Node.hh>

namespace lite3_gazebo_sim
{
class KinematicPose : public ignition::gazebo::System,
                      public ignition::gazebo::ISystemConfigure,
                      public ignition::gazebo::ISystemPreUpdate
{
public:
  void Configure(const ignition::gazebo::Entity & entity,
                 const std::shared_ptr<const sdf::Element> & sdf,
                 ignition::gazebo::EntityComponentManager & ecm,
                 ignition::gazebo::EventManager &) override
  {
    model_ = ignition::gazebo::Model(entity);
    std::string topic = "/model/" + model_.Name(ecm) + "/set_pose";
    if (sdf->HasElement("topic")) {
      topic = sdf->Get<std::string>("topic");
    }
    node_.Subscribe(topic, &KinematicPose::OnPose, this);
    ignmsg << "lite3 KinematicPose listening on " << topic << std::endl;
  }

  void PreUpdate(const ignition::gazebo::UpdateInfo &,
                 ignition::gazebo::EntityComponentManager & ecm) override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!fresh_) {
      return;
    }
    model_.SetWorldPoseCmd(ecm, pose_);
    fresh_ = false;
  }

private:
  void OnPose(const ignition::msgs::Pose & msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    pose_ = ignition::msgs::Convert(msg);
    fresh_ = true;
  }

  ignition::gazebo::Model model_{ignition::gazebo::kNullEntity};
  ignition::transport::Node node_;
  std::mutex mutex_;
  ignition::math::Pose3d pose_;
  bool fresh_{false};
};
}  // namespace lite3_gazebo_sim

IGNITION_ADD_PLUGIN(lite3_gazebo_sim::KinematicPose,
                    ignition::gazebo::System,
                    lite3_gazebo_sim::KinematicPose::ISystemConfigure,
                    lite3_gazebo_sim::KinematicPose::ISystemPreUpdate)
