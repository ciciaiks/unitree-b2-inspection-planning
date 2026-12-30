// Trigger scripted crossings from Nav2 path geometry and Gazebo simulation time.
// No velocity commands, costmap updates or navigation goals are sent by this plugin.
#include <cmath>
#include <fstream>
#include <iomanip>
#include <memory>
#include <string>
#include <vector>
#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/common/UpdateInfo.hh>
#include <gazebo/physics/Link.hh>
#include <gazebo/physics/Model.hh>
#include <gazebo/physics/World.hh>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/int32.hpp>
#include "encounter_geometry.hpp"

namespace b2_gazebo
{
using Pose = ignition::math::Pose3d;
using Path = nav_msgs::msg::Path;
using Station = std_msgs::msg::Int32;

struct Trial {
  std::string name;
  int station;
  double length, speed, hx, hy;
  gazebo::physics::ModelPtr model;
  Body start{};
  Crossing crossing;
  double trigger = -1, arrival = -1, passed = -1, minimum = 1e9, min_time = -1;
  double direction = 1.;
  bool stopped = false, moved = false, finished = false;

  void arm()
  {
    auto pose = model->WorldPose();
    start = {{pose.Pos().X(), pose.Pos().Y()}, axis(pose.Rot().Yaw()), hx, hy};
    // A forklift drives backwards on alternate laps. Pedestrians turn around.
    if (length > 0 && direction < 0) start.u = start.u*(-1.);
    crossing = {};
    trigger = arrival = passed = min_time = -1;
    minimum = 1e9;
    stopped = moved = finished = false;
  }

  void advance(double now)
  {
    if (length == 0 || trigger < 0 || finished) return;
    const double t = now-trigger;
    const double walk = std::clamp(t - std::clamp(now-arrival, 0., 2.5), 0., length/speed);
    const double d = walk*speed;
    const XY pos = start.p + start.u*d;
    const double yaw = std::atan2(start.u.y, start.u.x);
    const bool worker = hy == 0;
    const Pose body(pos.x, pos.y, 0, 0, 0,
      worker || direction > 0 ? yaw : yaw + 3.141592653589793);
    model->SetWorldPose(body);
    if (worker) {
      const bool walking = (now < arrival || now > arrival+2.5) && d < length;
      const double swing = walking ? .235*std::sin(2*3.141592653589793*d/.78) : 0.;
      for (int i=0; i<4; ++i) {
        const bool arm = i>=2;
        const double side = i%2 ? 1. : -1.;
        auto link = model->GetLink("limb_"+std::to_string(i));
        if (link) link->SetWorldPose(body * Pose(0,side*(arm?.244:.108),
          arm?1.39:.91,0,side*(arm?-1.3:1.)*swing,0));
      }
    }
    if (walk >= length/speed) {
      finished = true;
      direction = worker ? -1. : -direction;
    }
  }
};

class Encounters : public gazebo::WorldPlugin
{
public:
  void Load(gazebo::physics::WorldPtr world, sdf::ElementPtr sdf) override
  {
    world_ = world;
    auto report = sdf->Get<std::string>("report");
    log_.open(report);
    if (!log_) {
      gzerr << "Cannot write encounter log " << report << "\n";
      return;
    }
    log_ << "lap,station,model,type,result,trigger_s,planned_x,planned_y,path_m,"
            "arrival_s,passed_s,min_gap_m,min_time_s,stopped,diverted\n" << std::fixed
         << std::setprecision(3) << std::flush;
    for (auto t=sdf->GetElement("trial"); t; t=t->GetNextElement("trial")) {
      Trial tr;
      tr.name = t->Get<std::string>("model");
      tr.station = t->Get<int>("station");
      tr.length = t->Get<double>("length");
      tr.speed = t->Get<double>("speed");
      tr.hx = t->Get<double>("hx");
      tr.hy = t->Get<double>("hy");
      trials_.push_back(tr);
    }
    node_ = std::make_shared<rclcpp::Node>("b2_encounters");
    path_sub_ = node_->create_subscription<Path>("/plan", rclcpp::QoS(1).best_effort(),
      [this](Path::ConstSharedPtr msg) {
        path_.clear();
        if (msg->header.frame_id != "map") return;
        for (const auto & p : msg->poses) {
          path_.push_back({p.pose.position.x, p.pose.position.y});
        }
        path_time_ = now_;
      });
    station_sub_ = node_->create_subscription<Station>("/inspection_station", 10,
      [this](Station::ConstSharedPtr msg) {onStation(msg->data);});
    executor_.add_node(node_);
    update_ = gazebo::event::Events::ConnectWorldUpdateBegin(
      [this](const gazebo::common::UpdateInfo & info) {step(info.simTime.Double());});
    RCLCPP_INFO(node_->get_logger(), "B2 encounter report: %s", report.c_str());
  }

private:
  void record(const Trial & t, const std::string & result)
  {
    auto & c = t.crossing;
    log_ << lap_ << ',' << t.station << ',' << t.name << ','
         << (t.length>0?"dynamic":"static") << ',' << result << ',' << t.trigger
         << ',' << c.point.x << ',' << c.point.y << ',' << c.arc << ',' << t.arrival
         << ',' << t.passed << ',' << t.minimum << ',' << t.min_time << ','
         << t.stopped << ',' << t.moved << std::endl;
    RCLCPP_INFO(node_->get_logger(), "lap=%d %s %s gate=(%.2f,%.2f) min_gap=%.3f",
      lap_, t.name.c_str(), result.c_str(), c.point.x, c.point.y, t.minimum);
  }

  void onStation(int event)
  {
    path_.clear();
    if (event > 0) {
      station_ = event;
      if (event == 1) {++lap_; wins_ = valid_ = 0;}
      for (auto & t : trials_) {
        if (t.station == event) t.arm();
      }
      return;
    }
    if (-event != station_) return;
    for (auto & t : trials_) {
      if (t.station != station_) continue;
      std::string result;
      if (t.trigger < 0) result = "MISSED";
      else if (t.minimum <= 0) result = "OVERLAP";
      else if (t.passed < 0 || t.passed-t.trigger>45) result = "TIMEOUT";
      else if (t.minimum < .10) result = "TOO_CLOSE";
      else result = "PASS";
      if (t.trigger >= 0) ++valid_;
      if (result == "PASS") ++wins_;
      record(t, result);
    }
    if (station_ == 4) {
      RCLCPP_INFO(node_->get_logger(), "B2 lap %d: PASS=%d triggered=%d scheduled=%zu",
        lap_, wins_, valid_, trials_.size());
    }
    station_ = 0;
  }

  void step(double time)
  {
    if (time>=now_ && time-now_<.01999) return;
    now_ = time;
    for (auto & t : trials_) {
      if (!t.model) t.model = world_->ModelByName(t.name);
      if (!t.model) return;
    }
    executor_.spin_some();
    auto b2 = world_->ModelByName("b2");
    if (!b2) return;
    const auto p = b2->WorldPose();
    const Body robot{{p.Pos().X(),p.Pos().Y()},axis(p.Rot().Yaw()),.56,.28};
    const auto v = b2->WorldLinearVel();
    const double speed = std::hypot(v.X(),v.Y());
    for (auto & t : trials_) {
      t.advance(time);
      if (t.station != station_) continue;
      const auto q = t.model->WorldPose();
      const Body obs{{q.Pos().X(),q.Pos().Y()},axis(q.Rot().Yaw()),t.hx,t.hy};
      const double clearance = gap(robot,obs);
      if (clearance < t.minimum) {t.minimum = clearance; t.min_time = time;}
      if (t.trigger < 0 && now_-path_time_<2.5 && speed>.12) {
        const auto c = intersect(path_,robot,t.start,t.length);
        if (c.arc < .5) continue;
        // The fastest allowed B2 (0.45 m/s) would meet the obstacle at the
        // locked crossing while it occupies it. Never chase a replanned path.
        const double travel = t.length>0 ? c.travel/t.speed : 0.;
        if (t.length>0) {
          const double lead = c.arc/.45-travel;
          if (lead<0 || lead>1.25) continue;
        } else if (c.arc>7) continue;
        t.trigger = time;
        t.crossing = c;
        t.arrival = time+travel;
        record(t,"TRIGGER");
      }
      if (t.trigger<0 || t.passed>=0) continue;
      const XY offset = robot.p-t.crossing.point;
      const double along = offset.dot(t.crossing.heading);
      if (speed<.05) t.stopped = true;
      if (std::abs(along)<.75 && std::abs(offset.dot(t.crossing.heading.left()))>.45) {
        t.moved = true;
      }
      if (along>1.6 && time>=t.arrival) t.passed = time;
    }
  }

  gazebo::physics::WorldPtr world_;
  std::vector<Trial> trials_;
  std::vector<XY> path_;
  double now_ = -1., path_time_ = -10.;
  int station_ = 0, lap_ = 0, wins_ = 0, valid_ = 0;
  std::ofstream log_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Subscription<Path>::SharedPtr path_sub_;
  rclcpp::Subscription<Station>::SharedPtr station_sub_;
  gazebo::event::ConnectionPtr update_;
};
GZ_REGISTER_WORLD_PLUGIN(Encounters)
}  // namespace b2_gazebo
