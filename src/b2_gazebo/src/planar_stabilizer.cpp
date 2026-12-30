// B2 真实步态的"平面约束"插件
//
// 作用：让机身成为一个"只能在地面上平动 + 绕 z 转"的刚体，
//       从而去掉 planar_move 的瞬移驱动，让 x/y 方向的运动真正由四条腿
//       与地面的摩擦产生（这就是"真实步态"和"视觉步态"的本质区别）。
//
// 每个物理步：
//   1. z 方向做 PD：把机身高度拉回 target_height，抵消重力下落；
//   2. roll/pitch 角速度清零：接触力矩无法让机身翻转；
//   3. x/y 方向的速度完全不动 —— 交给腿部接触力；
//   4. 用机身真实位姿发布 /odom 和 odom -> base_link 的 TF（取代 planar_move）。
//
// SDF 参数（都可省略）：
//   <target_height>0.52</target_height>
//   <height_gain>3.0</height_gain>
//   <odom_frame>odom</odom_frame>
//   <base_frame>base_link</base_frame>
//   <publish_rate>50.0</publish_rate>

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>

#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/Link.hh>
#include <gazebo/physics/Model.hh>
#include <gazebo/physics/World.hh>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_broadcaster.h>

namespace b2_gazebo
{

class PlanarStabilizer : public gazebo::ModelPlugin
{
public:
  void Load(gazebo::physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    model_ = model;

    target_height_ = 0.52;
    height_gain_ = 3.0;
    odom_frame_ = "odom";
    base_frame_ = "base_link";
    publish_rate_ = 50.0;

    if (sdf->HasElement("target_height")) {
      target_height_ = sdf->Get<double>("target_height");
    }
    if (sdf->HasElement("height_gain")) {
      height_gain_ = sdf->Get<double>("height_gain");
    }
    if (sdf->HasElement("odom_frame")) {
      odom_frame_ = sdf->Get<std::string>("odom_frame");
    }
    if (sdf->HasElement("base_frame")) {
      base_frame_ = sdf->Get<std::string>("base_frame");
    }
    if (sdf->HasElement("publish_rate")) {
      publish_rate_ = sdf->Get<double>("publish_rate");
    }
    yaw_damping_ = 0.95;   // 默认几乎锁死偏航，站立/直行测试更稳
    if (sdf->HasElement("yaw_damping")) {
      yaw_damping_ = sdf->Get<double>("yaw_damping");
    }
    linear_damping_ = 1.5;   // 1/s，相当于滚动阻力，防止机身无限滑行
    if (sdf->HasElement("linear_damping")) {
      linear_damping_ = sdf->Get<double>("linear_damping");
    }
    level_gain_ = 8.0;
    if (sdf->HasElement("level_gain")) {
      level_gain_ = sdf->Get<double>("level_gain");
    }
    level_damping_ = 2.0;
    if (sdf->HasElement("level_damping")) {
      level_damping_ = sdf->Get<double>("level_damping");
    }
    settle_time_ = 4.0;   // 启动后先托住机身，等控制器接管
    if (sdf->HasElement("settle_time")) {
      settle_time_ = sdf->Get<double>("settle_time");
    }
    hold_height_ = true;
    publish_odom_ = true;
    if (sdf->HasElement("publish_odom")) {
      publish_odom_ = sdf->Get<bool>("publish_odom");
    }
    if (sdf->HasElement("hold_height")) {
      hold_height_ = sdf->Get<bool>("hold_height");
    }
    if (sdf->HasElement("kinematic_level")) {
      kinematic_level_ = sdf->Get<bool>("kinematic_level");
    }
    last_update_ = gazebo::common::Time::Zero;

    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
    node_ = std::make_shared<rclcpp::Node>("planar_stabilizer");
    odom_pub_ = node_->create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(node_);

    node_->declare_parameter("level_gain", level_gain_);
    node_->declare_parameter("level_damping", level_damping_);
    node_->declare_parameter("linear_damping", linear_damping_);
    node_->declare_parameter("yaw_damping", yaw_damping_);
    node_->declare_parameter("target_height", target_height_);
    node_->declare_parameter("hold_height", hold_height_);
    node_->declare_parameter("body_mass", body_mass_);
    node_->declare_parameter("support_ratio", support_ratio_);
    node_->declare_parameter("kz", kz_);
    node_->declare_parameter("cz", cz_);

    last_pub_ = gazebo::common::Time::Zero;
    update_conn_ = gazebo::event::Events::ConnectWorldUpdateBegin(
      std::bind(&PlanarStabilizer::OnUpdate, this, std::placeholders::_1));

    rclcpp::on_shutdown([]() {});
    RCLCPP_INFO(node_->get_logger(),
      "planar_stabilizer 已加载：target_height=%.2f gain=%.1f",
      target_height_, height_gain_);
  }

private:
  void OnUpdate(const gazebo::common::UpdateInfo & info)
  {
    if (!model_) {
      return;
    }

    // ---- 1/2/3：高度 PD + 抑制 roll/pitch，x/y 速度保持不动 ----
    auto pose = model_->WorldPose();
    auto lin = model_->WorldLinearVel();
    auto ang = model_->WorldAngularVel();

    rclcpp::spin_some(node_);
    level_gain_ = node_->get_parameter("level_gain").as_double();
    level_damping_ = node_->get_parameter("level_damping").as_double();
    linear_damping_ = node_->get_parameter("linear_damping").as_double();
    yaw_damping_ = node_->get_parameter("yaw_damping").as_double();
    target_height_ = node_->get_parameter("target_height").as_double();
    hold_height_ = node_->get_parameter("hold_height").as_bool();
    body_mass_ = node_->get_parameter("body_mass").as_double();
    support_ratio_ = node_->get_parameter("support_ratio").as_double();
    kz_ = node_->get_parameter("kz").as_double();
    cz_ = node_->get_parameter("cz").as_double();

    // ---- 姿态保持 ----
    // 只清角速度不够：每个物理步的接触冲量都会留下一点倾角，累积起来机身就翻了。
    // x/y 用物理解算出来的值，不做任何改动（位移必须由腿蹬地产生）。
    // 足地驱动模式保留角速度 PD。运动学模型只校正横滚和俯仰，
    // 之后用上面缓存的平面速度和偏航速度恢复 planar_move 的输出。
    const double roll = pose.Rot().Roll();
    const double pitch = pose.Rot().Pitch();
    double wr = std::clamp(-level_gain_ * roll - level_damping_ * ang.X(), -2.0, 2.0);
    double wp = std::clamp(-level_gain_ * pitch - level_damping_ * ang.Y(), -2.0, 2.0);
    if (kinematic_level_ && hold_height_) {
      wr = wp = 0.0;
      if (std::abs(roll) > 1e-5 || std::abs(pitch) > 1e-5) {
        pose.Rot() = ignition::math::Quaterniond(0.0, 0.0, pose.Rot().Yaw());
        model_->SetWorldPose(pose);
      }
    }

    // ---- 高度 PD + 角速度抑制 + 水平速度阻尼 ----
    // 水平阻尼很关键：腿一旦把机身推起来，如果不加阻力，它会一直滑（漂移），
    // 而且滑得太快时步态的速度调节器来不及生效。阻尼相当于"滚动阻力"。
    double step = (info.simTime - last_update_).Double();
    last_update_ = info.simTime;
    if (step <= 0.0 || step > 0.05) {
      step = 0.002;
    }
    const double k = std::exp(-linear_damping_ * step);

    // 启动阶段先托住（腿还没力矩，否则会被重力压趴）；
    // settle_time 之后交给腿承重，足端才有抓地力。
    const bool hold = info.simTime.Double() < settle_time_ || hold_height_;
    double vz = lin.Z();   // 不托举时必须保留竖直速度，否则机身被"悬空锁住"
    if (hold) {
      // 启动/显式托举：速度式高度保持（稳，但腿不承重）
      vz = std::clamp(height_gain_ * (target_height_ - pose.Pos().Z()),
                      -0.5, 0.5);
    } else {
      // 力式部分支撑：只承担 support_ratio 的体重 + 高度弹簧，
      // 其余体重由四条腿承担 —— 足端才有真实法向力，才能产生摩擦推进
      auto link = model_->GetLink(base_frame_);
      if (link) {
        const double fz = support_ratio_ * body_mass_ * 9.81
                        + kz_ * (target_height_ - pose.Pos().Z())
                        - cz_ * lin.Z();
        link->AddForce(ignition::math::Vector3d(0.0, 0.0, fz));
      }
    }
    model_->SetLinearVel(
      ignition::math::Vector3d(lin.X() * k, lin.Y() * k, vz));
    // yaw_damping=0 保留转向能力；=0.95 基本锁死偏航（站立测试用）
    model_->SetAngularVel(
      ignition::math::Vector3d(wr, wp, ang.Z() * (1.0 - yaw_damping_)));

    if (!publish_odom_) {
      return;   // 由 planar_move 发布 odom/TF，这里只做姿态控制
    }

    // ---- 4：发布 odom + TF ----
    double dt = (info.simTime - last_pub_).Double();
    if (dt < 1.0 / publish_rate_) {
      return;
    }
    last_pub_ = info.simTime;

    const auto stamp = rclcpp::Time(
      static_cast<int64_t>(info.simTime.sec),
      static_cast<uint32_t>(info.simTime.nsec),
      RCL_ROS_TIME);

    const double yaw = pose.Rot().Yaw();
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);

    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = odom_frame_;
    odom.child_frame_id = base_frame_;
    odom.pose.pose.position.x = pose.Pos().X();
    odom.pose.pose.position.y = pose.Pos().Y();
    odom.pose.pose.position.z = pose.Pos().Z();
    odom.pose.pose.orientation.x = pose.Rot().X();
    odom.pose.pose.orientation.y = pose.Rot().Y();
    odom.pose.pose.orientation.z = pose.Rot().Z();
    odom.pose.pose.orientation.w = pose.Rot().W();
    // 世界系速度转到机身系
    odom.twist.twist.linear.x = c * lin.X() + s * lin.Y();
    odom.twist.twist.linear.y = -s * lin.X() + c * lin.Y();
    odom.twist.twist.angular.z = ang.Z();
    odom_pub_->publish(odom);

    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = stamp;
    tf.header.frame_id = odom_frame_;
    tf.child_frame_id = base_frame_;
    tf.transform.translation.x = pose.Pos().X();
    tf.transform.translation.y = pose.Pos().Y();
    tf.transform.translation.z = pose.Pos().Z();
    tf.transform.rotation.x = pose.Rot().X();
    tf.transform.rotation.y = pose.Rot().Y();
    tf.transform.rotation.z = pose.Rot().Z();
    tf.transform.rotation.w = pose.Rot().W();
    tf_broadcaster_->sendTransform(tf);
  }

  gazebo::physics::ModelPtr model_;
  gazebo::event::ConnectionPtr update_conn_;
  gazebo::common::Time last_pub_;
  gazebo::common::Time last_update_;

  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  double target_height_{0.52};
  double height_gain_{3.0};
  double publish_rate_{50.0};
  double yaw_damping_{0.95};
  double linear_damping_{1.5};
  bool hold_height_{true};
  bool kinematic_level_{false};
  bool publish_odom_{true};
  double body_mass_{74.0};
  double support_ratio_{0.6};
  double kz_{2500.0};
  double cz_{250.0};
  double level_gain_{8.0};
  double level_damping_{2.0};
  double settle_time_{4.0};
  std::string odom_frame_{"odom"};
  std::string base_frame_{"base_link"};
};

}  // namespace b2_gazebo

GZ_REGISTER_MODEL_PLUGIN(b2_gazebo::PlanarStabilizer)
