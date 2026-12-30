// Gazebo Classic: move actual kinematic collision geometry, not only a rendered actor.
#include <array>
#include <cmath>
#include <string>
#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/common/UpdateInfo.hh>
#include <gazebo/physics/Link.hh>
#include <gazebo/physics/Model.hh>
#include <ignition/math/Pose3.hh>
#include "shuttle_motion.hpp"

namespace b2_gazebo
{
class Shuttle : public gazebo::ModelPlugin
{
public:
  void Load(gazebo::physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    model_ = model;
    origin_ = model->WorldPose();
    length_ = sdf->Get<double>("length");
    speed_ = sdf->Get<double>("speed");
    wait_ = sdf->Get<double>("wait");
    reverse_ = sdf->Get<int>("reverse") != 0;
    if (!(length_ > 0 && speed_ > 0 && wait_ > 0)) {
      gzerr << "Invalid B2 shuttle parameters for " << model->GetName() << "\n";
      return;
    }
    for (int i = 0; i < 4; ++i) {
      limbs_[i] = model->GetLink("limb_" + std::to_string(i));
    }
    update_ = gazebo::event::Events::ConnectWorldUpdateBegin(
      [this](const gazebo::common::UpdateInfo & info) {advance(info.simTime.Double());});
  }

private:
  void advance(double time)
  {
    // Pose updates at 50 Hz suffice for the 10 Hz ray sensor.
    if (time >= last_ && time - last_ < .01999) {
      return;
    }
    last_ = time;
    const auto p = shuttlePose(time, length_, speed_, wait_, reverse_);
    using Pose = ignition::math::Pose3d;
    const Pose body = origin_ * Pose(p.distance, 0, 0, 0, 0, p.yaw);
    model_->SetWorldPose(body);
    for (int i = 0; i < 4; ++i) {
      if (!limbs_[i]) {
        continue;
      }
      const bool arm = i >= 2;
      const double side = i % 2 ? 1.0 : -1.0;
      const Pose pivot(0, side * (arm ? .244 : .108), arm ? 1.39 : .91,
        0, side * (arm ? -1.3 : 1.0) * p.swing, 0);
      limbs_[i]->SetWorldPose(body * pivot);
    }
  }

  gazebo::physics::ModelPtr model_;
  ignition::math::Pose3d origin_;
  std::array<gazebo::physics::LinkPtr, 4> limbs_;
  double length_, speed_, wait_, last_ = -1.0;
  bool reverse_;
  gazebo::event::ConnectionPtr update_;
};
GZ_REGISTER_MODEL_PLUGIN(Shuttle)
}  // namespace b2_gazebo
