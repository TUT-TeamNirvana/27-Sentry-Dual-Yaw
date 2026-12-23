#include "tdt_navigation/map_loader.hpp"
#include "tdt_navigation/runtime_inputs.hpp"
#include "tdt_navigation/obstacles.hpp"
#include "tdt_navigation/supervisor.hpp"
#include "tdt_navigation/tracker.hpp"
#include "nv1_output.hpp"
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/create_timer.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <std_msgs/msg/string.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <yaml-cpp/yaml.h>
#include <condition_variable>
#include <thread>
#include <mutex>
#include <filesystem>
#include <cstring>
#include <sstream>
#include <iomanip>
#include <algorithm>
#include <iostream>

namespace tdt_navigation {
namespace {
Time ns(double seconds) {
  if(!std::isfinite(seconds)||seconds<=0||seconds>3600)throw std::invalid_argument("invalid duration");
  return Time(seconds*1e9);
}
Vec3 vector(const YAML::Node& y) {
  auto v=y.as<std::vector<double>>();
  if(v.size()!=3||!Vec3(v[0],v[1],v[2]).allFinite())throw std::invalid_argument("missing/invalid 3-vector");
  return {v[0],v[1],v[2]};
}
Eigen::Matrix3d rotation(const YAML::Node& y) {
  Vec3 v=vector(y)*(M_PI/180);
  return (Eigen::AngleAxisd(v.z(),Vec3::UnitZ())*Eigen::AngleAxisd(v.y(),Vec3::UnitY())*Eigen::AngleAxisd(v.x(),Vec3::UnitX())).toRotationMatrix();
}
struct Job {BaseState base;Goal goal;MapSnapshot map;PlannerLimits limits;Time now;uint64_t id;};
// One pending/in-flight job and one completion. Only this thread owns T-DT solver
// instances. The executor never waits for a solver or holds its mutex during work.
class Worker {
 public:
  Worker():thread_([this]{run();}){}
  ~Worker(){{std::lock_guard<std::mutex> lock(mutex_);stop_=true;}cv_.notify_one();thread_.join();}
  bool busy(){std::lock_guard<std::mutex> lock(mutex_);return busy_||job_.has_value();}
  void submit(Job j){std::lock_guard<std::mutex> lock(mutex_);if(busy_||job_)throw std::logic_error("planning worker overflow");job_=std::move(j);cv_.notify_one();}
  std::optional<PlanResult> take(){std::lock_guard<std::mutex> lock(mutex_);auto r=std::move(result_);result_.reset();return r;}
 private:
  void run() {
    for(;;){std::optional<Job> j;
      {std::unique_lock<std::mutex> lock(mutex_);cv_.wait(lock,[&]{return stop_||job_.has_value();});if(stop_)return;j=std::move(job_);job_.reset();busy_=true;}
      PlanResult result;
      try{result=plan(j->base,j->goal,j->map,j->limits,j->now,j->id);}
      catch(const std::exception& e){result.request_id=j->id;result.reason=std::string("planner exception: ")+e.what();}
      {std::lock_guard<std::mutex> lock(mutex_);result_=std::move(result);busy_=false;}
    }
  }
  std::mutex mutex_;std::condition_variable cv_;bool stop_=false,busy_=false;
  std::optional<Job> job_;std::optional<PlanResult> result_;std::thread thread_;
};
const char* stateName(NavState s){switch(s){case NavState::WAITING:return "WAITING";case NavState::READY:return "READY";
  case NavState::MOVING:return "MOVING";case NavState::BLOCKED:return "BLOCKED";case NavState::ARRIVED:return "ARRIVED";default:return "FAULT";}}
}
class NavigationNode:public rclcpp::Node {
 public:
  NavigationNode():Node("navigation_node") {
    auto file=std::filesystem::absolute(declare_parameter<std::string>("config_file",""));
    if(!std::filesystem::is_regular_file(file))throw std::invalid_argument("config_file is required");
    auto cfg=YAML::LoadFile(file.string());
    std::string override=declare_parameter<std::string>("site_file","");
    auto sitepath=override.empty()?file.parent_path()/cfg["site_file"].as<std::string>():std::filesystem::path(override);
    auto site=YAML::LoadFile(sitepath.string());auto tuning=YAML::LoadFile((file.parent_path()/cfg["tuning_file"].as<std::string>()).string());
    const auto output=cfg["output"].as<std::string>();
    if(output!="preview" && output!="nv1")throw std::invalid_argument("invalid output");
    profile_=site["profile"].as<std::string>();if(profile_!="offline"&&profile_!="deployment")throw std::invalid_argument("invalid profile");
    frames_={site["frames"]["map"].as<std::string>(),site["frames"]["odom"].as<std::string>(),site["frames"]["imu"].as<std::string>()};
    if(frames_.map!="map")throw std::invalid_argument("planning map frame must be map");
    const auto cal=site["calibration"];calibration_.R_gimbal_imu=rotation(cal["rpy_gimbal_from_imu_deg"]);
    calibration_.imu_to_axis_imu=vector(cal["imu_to_axis_imu_m"]);calibration_.axis_to_base_chassis=vector(cal["axis_to_base_chassis_m"]);
    if(calibration_.axis_to_base_chassis.norm()>0)throw std::invalid_argument("non-coaxial joint feedback is not configured");
    alignment_.linear()=rotation(site["alignment"]["rpy_deg"]);alignment_.translation()=vector(site["alignment"]["translation_m"]);
    auto raw=loadMap((sitepath.parent_path()/site["map"]["metadata_file"].as<std::string>()).string());
    const auto f=tuning["freshness"],o=tuning["obstacles"],p=tuning["planner"],t=tuning["tracker"],e=site["error_budget_m"];
    pose_age_=ns(f["pose_s"].as<double>());cloud_age_=ns(f["corrected_cloud_s"].as<double>());validity_=ns(cfg["command_validity_s"].as<double>());
    if(output=="nv1"){
      const auto contract=site["bridge"]["firmware_navigation_contract"].as<std::string>();
      const auto clock_mapping=site["timing"]["mcu_clock_mapping"].as<std::string>();
      const bool valid_contract=(contract=="NV1" && clock_mapping=="host_unix_ns") ||
                                (contract=="NV1_RX_TTL" && clock_mapping=="mcu_rx_mono_us");
      if(profile_!="deployment" || get_parameter("use_sim_time").as_bool() ||
         !site["bridge"]["protocol_approved"].as<bool>() ||
         !valid_contract ||
         !site["timing"]["host_lidar_time_verified"].as<bool>() ||
         validity_>100000000)
        throw std::invalid_argument("NV1 requires live deployment, approved NV1/host_unix_ns or NV1_RX_TTL/mcu_rx_mono_us contract, and verified sensor timing");
      nv_.emplace(cfg["navigation_socket"].as<std::string>());
    }
    auto brake=cal["braking_lower_bound_mps2"].as<double>();
    const Time evidence_ttl_ns=o["evidence_ttl_s"]?ns(o["evidence_ttl_s"].as<double>()):0;
    const double base_height_above_ground=cal["base_height_above_ground_m"]?cal["base_height_above_ground_m"].as<double>():0.0;
    obstacle_=std::make_unique<ObstacleLayer>(raw,ObstacleLimits{cal["ground_z_map_m"].as<double>(),cal["obstacle_min_height_m"].as<double>(),
      cal["obstacle_max_height_m"].as<double>(),cal["self_filter_radius_m"].as<double>(),o["detection_range_m"].as<double>(),
      o["evidence_resolution_m"].as<double>(),cal["swept_radius_m"].as<double>(),cal["uncertainty_margin_m"].as<double>(),cloud_age_,o["max_evidence_cells"].as<size_t>(),evidence_ttl_ns,base_height_above_ground});
    planner_={p["max_speed_mps"].as<double>(),p["max_acceleration_mps2"].as<double>(),p["budget_s"].as<double>(),
      p["corridor_range_m"].as<double>(),p["collision_iterations"].as<int>(),p["sample_dt_s"].as<double>(),p["simplify_m"].as<double>(),ns(cfg["plan_max_age_s"].as<double>())};
    const double track_speed=t["max_speed_mps"]?t["max_speed_mps"].as<double>():planner_.max_speed;
    const double track_acc=t["max_acceleration_mps2"]?t["max_acceleration_mps2"].as<double>():planner_.max_acc;
    tracking_={track_speed,track_acc,brake,t["lookahead_m"].as<double>(),t["position_gain"].as<double>(),
      t["arrival_position_m"].as<double>(),t["arrival_translation_speed_mps"].as<double>(),t["arrival_settled_s"].as<double>(),
      e["localization"].as<double>(),e["startup_anchor"].as<double>(),e["external_measurement"].as<double>(),pose_age_,planner_.result_age_ns};
    validateTracking(tracking_);
    supervisor_=std::make_unique<Supervisor>(SupervisorLimits{pose_age_,cloud_age_,validity_,ns(p["replan_period_s"].as<double>()),planner_.result_age_ns,brake,cfg["planning_latency_s"].as<double>()});
    projection_=std::make_unique<ProjectionInput>(frames_,cfg["correction_thresholds"]["translation_m"].as<double>(),cfg["correction_thresholds"]["rotation_deg"].as<double>()*M_PI/180);
    auto topic=[&](const char* name){return cfg["topics"][name].as<std::string>();};
    command_pub_=create_publisher<std_msgs::msg::String>(topic("command_preview"),rclcpp::QoS(1));
    status_pub_=create_publisher<std_msgs::msg::String>(topic("status"),rclcpp::QoS(1).transient_local());
    path_pub_=create_publisher<nav_msgs::msg::Path>(topic("path"),rclcpp::QoS(1).transient_local());
    prediction_sub_=create_subscription<localization_interfaces::msg::FrontendOdometry>(topic("prediction"),rclcpp::QoS(1),
      [this](localization_interfaces::msg::FrontendOdometry::ConstSharedPtr p){guard([&]{prediction_=*p;});});
    session_sub_=create_subscription<localization_interfaces::msg::FrontendSession>(topic("session"),rclcpp::QoS(1).transient_local(),
      [this](localization_interfaces::msg::FrontendSession::ConstSharedPtr s){guard([&]{projection_->session(*s);});});
    frame_sub_=create_subscription<localization_interfaces::msg::FrontendFrame>(topic("frame"),rclcpp::QoS(1),
      [this](localization_interfaces::msg::FrontendFrame::ConstSharedPtr f){guard([&]{projection_->frame(*f);tryCommit();});});
    state_sub_=create_subscription<std_msgs::msg::String>(topic("state"),rclcpp::QoS(1).transient_local(),
      [this](std_msgs::msg::String::ConstSharedPtr s){guard([&]{projection_->status(parseBackendStatus(s->data));tryCommit();});});
    tf_sub_=create_subscription<tf2_msgs::msg::TFMessage>(topic("transforms"),rclcpp::QoS(10),[this](tf2_msgs::msg::TFMessage::ConstSharedPtr m){guard([&]{
      for(const auto& tf:m->transforms)if(tf.header.frame_id==frames_.map&&tf.child_frame_id==frames_.odom){
        nav_msgs::msg::Odometry o;o.pose.pose.position.x=tf.transform.translation.x;o.pose.pose.position.y=tf.transform.translation.y;o.pose.pose.position.z=tf.transform.translation.z;
        o.pose.pose.orientation=tf.transform.rotation;projection_->correction(alignment_*odometryPose(o),stampNs(tf.header.stamp));tryCommit();}
    });});
    goal_sub_=create_subscription<geometry_msgs::msg::PoseStamped>(topic("goal"),rclcpp::QoS(1),[this](geometry_msgs::msg::PoseStamped::ConstSharedPtr g){
      const Vec2 target(g->pose.position.x,g->pose.position.y);
      if(g->header.frame_id!=frames_.map||!target.allFinite()){goal_.reset();tracker_.reset();RCLCPP_ERROR(get_logger(),"invalid map goal; goal revoked");return;}
      goal_=Goal{target,++goal_revision_};arrival_={};tracker_.reset();
    });
    cancel_=create_service<std_srvs::srv::Trigger>(topic("cancel"),[this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,std::shared_ptr<std_srvs::srv::Trigger::Response> response){goal_.reset();tracker_.reset();arrival_={};response->success=true;response->message="goal cancelled";});
    timer_=rclcpp::create_timer(this,get_clock(),rclcpp::Duration(std::chrono::nanoseconds(ns(t["control_period_s"].as<double>()))),[this]{guard([&]{tick();});});
    if(nv_) RCLCPP_INFO(get_logger(),"NV1 enabled: gimbal FLU velocity via SP25");
    else RCLCPP_INFO(get_logger(),"navigation preview ready; profile=%s; no serial output",profile_.c_str());
  }
 private:
  template<class F>void guard(F&& f){try{f();}catch(const std::exception& e){
    projection_->reset();tracker_.reset();prediction_={};error_=e.what();RCLCPP_ERROR(get_logger(),"navigation input rejected: %s",e.what());}}
  void tryCommit() {
    const auto now=get_clock()->now().nanoseconds();
    if(!projection_->commit(now,cloud_age_))return;
    auto& f=projection_->observation();const auto& pc=f.cloud;
    if(pc.is_bigendian||pc.height==0||pc.width==0||uint64_t(pc.width)*pc.height>1000000||pc.point_step==0||
       uint64_t(pc.row_step)<uint64_t(pc.width)*pc.point_step||pc.data.size()!=uint64_t(pc.row_step)*pc.height)
      throw std::invalid_argument("invalid/empty synchronized cloud layout");
    uint32_t offsets[3];int k=0;
    for(const char* name:{"x","y","z"}) {
      auto field=std::find_if(pc.fields.begin(),pc.fields.end(),[&](const auto& v){return v.name==name;});
      if(field==pc.fields.end()||field->datatype!=sensor_msgs::msg::PointField::FLOAT32||field->count!=1||uint64_t(field->offset)+4>pc.point_step)
        throw std::invalid_argument("synchronized cloud requires FLOAT32 XYZ");
      offsets[k++]=field->offset;
    }
    SynchronizedCloud scan;scan.stamp_ns=projection_->committedStamp();scan.version=projection_->version();
    scan.T_odom_imu=odometryPose(f.odometry);scan.T_map_odom=projection_->transform();
    scan.base_odom=scan.T_odom_imu*calibration_.imu_to_axis_imu;
    scan.points_imu.reserve(uint64_t(pc.width)*pc.height);
    for(uint32_t row=0;row<pc.height;++row)for(uint32_t col=0;col<pc.width;++col){
      float v[3];auto data=pc.data.data()+size_t(row)*pc.row_step+size_t(col)*pc.point_step;
      for(int i=0;i<3;++i)std::memcpy(&v[i],data+offsets[i],4);
      scan.points_imu.emplace_back(v[0],v[1],v[2]);
    }
    const auto begin=std::chrono::steady_clock::now();map_=obstacle_->update(scan,now);
    obstacle_ms_=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-begin).count();
    cloud_stamp_=scan.stamp_ns;error_.clear();
  }
  void tick() {
    const Time now=get_clock()->now().nanoseconds();
    if(previous_now_&&now<previous_now_){projection_->reset();tracker_.reset();prediction_={};goal_.reset();}
    previous_now_=now;
    auto l=projection_->project(prediction_,now,pose_age_,cloud_age_);auto base=makeBaseState(l,std::nullopt,calibration_);
    RuntimeInputs i;i.now=now;i.base=base;i.map=map_;i.cloud_stamp=cloud_stamp_;i.goal=goal_;
    // Local submission freshness only. A first invalid frame establishes the local path.
    i.bridge_ready=!nv_ || nv_->last_submission>0;
    i.bridge_stamp=nv_?nv_->last_submission:now;i.orientation_version=l.version;i.worker_busy=worker_.busy();
    i.completed=worker_.take();i.active_segment=tracker_.activeSegment();
    if(i.completed&&!i.completed->success)RCLCPP_WARN(get_logger(),"plan rejected: %s",i.completed->reason.c_str());
    auto decision=supervisor_->step(i);MapVelocity velocity;velocity.stamp_ns=now;velocity.version=l.version;
    const bool settled=goal_&&base.trusted&&map_.healthy&&sameFrame(base.version,map_.version)&&fresh(now,cloud_stamp_,cloud_age_)&&arrived(*goal_,base,tracking_,arrival_,now);
    if(settled) {decision.state=NavState::ARRIVED;decision.request_plan=false;velocity.valid=true;tracker_.reset();}
    else if(decision.motion_allowed) {
      velocity=tracker_.track(*supervisor_->activePlan(),base,map_,tracking_,now);
      if(!velocity.valid){decision.state=NavState::BLOCKED;decision.reason="tracking connection or stopping corridor rejected";}
    } else {tracker_.reset();}
    if(decision.request_plan&&goal_)worker_.submit(Job{base,*goal_,map_,planner_,now,decision.request_id});
    const auto R=l.T_map_imu.linear()*calibration_.R_gimbal_imu.transpose();double yaw=std::atan2(R(1,0),R(0,0));
    auto c=command(velocity,l.version,yaw,validity_,now,++sequence_);
    if(nv_){
      if(get_parameter("use_sim_time").as_bool())throw std::runtime_error("NV1 disallows simulated clock");
      nv_->submit(c);
    }
    std::ostringstream text;text<<std::setprecision(17)<<"{\"sequence\":"<<c.sequence<<",\"stamp_ns\":"<<c.stamp_ns<<",\"expires_ns\":"<<c.expires_ns
      <<",\"instance_id\":"<<c.version.instance_id<<",\"epoch\":"<<c.version.localization_epoch<<",\"frame_revision\":"<<c.version.frame_revision
      <<",\"map_revision\":"<<map_.version.map_revision<<",\"goal_revision\":"<<goal_revision_<<",\"vx_map\":"<<c.vx<<",\"vy_map\":"<<c.vy
      <<",\"gimbal_yaw_map_rad\":"<<c.gimbal_yaw_map<<",\"valid\":"<<(c.valid?"true":"false")<<",\"preview_only\":"<<(nv_?"false":"true")<<",\"output\":\""<<(nv_?"nv1":"preview")<<"\",\"state\":\""<<stateName(decision.state)<<"\"}";
    std_msgs::msg::String msg;msg.data=text.str();command_pub_->publish(msg);
    if(decision.state!=last_state_||decision.reason!=last_reason_) {
      std_msgs::msg::String state;state.data=std::string(stateName(decision.state))+": "+decision.reason;status_pub_->publish(state);
      RCLCPP_INFO(get_logger(),"%s obstacle_ms=%.3f",state.data.c_str(),obstacle_ms_);last_state_=decision.state;last_reason_=decision.reason;
    }
    if(supervisor_->activePlan()&&decision.motion_allowed&&supervisor_->activePlan()->request_id!=published_plan_) {
      const auto& p=*supervisor_->activePlan();nav_msgs::msg::Path path;path.header.frame_id=frames_.map;path.header.stamp=rclcpp::Time(now);
      for(const auto& xy:p.path_map){geometry_msgs::msg::PoseStamped pose;pose.header=path.header;pose.pose.position.x=xy.x();pose.pose.position.y=xy.y();pose.pose.orientation.w=1;path.poses.push_back(pose);}
      path_pub_->publish(path);published_plan_=p.request_id;
    }
  }
  std::optional<Nv1Output> nv_;
  std::string profile_,error_,last_reason_;InputFrames frames_;SiteCalibration calibration_;Eigen::Isometry3d alignment_=Eigen::Isometry3d::Identity();
  std::unique_ptr<ProjectionInput> projection_;std::unique_ptr<ObstacleLayer> obstacle_;std::unique_ptr<Supervisor> supervisor_;
  PlannerLimits planner_;TrackingLimits tracking_;Tracker tracker_;ArrivalHistory arrival_;Worker worker_;
  MapSnapshot map_;localization_interfaces::msg::FrontendOdometry prediction_;std::optional<Goal> goal_;
  Time pose_age_=0,cloud_age_=0,validity_=0,cloud_stamp_=0,previous_now_=0;
  uint64_t goal_revision_=0,sequence_=0,published_plan_=0;double obstacle_ms_=0;NavState last_state_=NavState::WAITING;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr command_pub_,status_pub_;rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Subscription<localization_interfaces::msg::FrontendOdometry>::SharedPtr prediction_sub_;
  rclcpp::Subscription<localization_interfaces::msg::FrontendSession>::SharedPtr session_sub_;
  rclcpp::Subscription<localization_interfaces::msg::FrontendFrame>::SharedPtr frame_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr state_sub_;rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr cancel_;rclcpp::TimerBase::SharedPtr timer_;
};
}
int main(int argc,char** argv){rclcpp::init(argc,argv);try{rclcpp::spin(std::make_shared<tdt_navigation::NavigationNode>());}
  catch(const std::exception& e){std::cerr<<"navigation startup/runtime failure: "<<e.what()<<std::endl;rclcpp::shutdown();return 1;}rclcpp::shutdown();return 0;}
