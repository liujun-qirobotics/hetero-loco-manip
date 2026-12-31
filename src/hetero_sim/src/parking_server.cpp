#include "parking.hpp"
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <legged_wbc_interfaces/msg/robot_state.hpp>
#include <whole_body_interfaces/msg/control_state.hpp>
#include <whole_body_interfaces/srv/plan_parking.hpp>
#include <chrono>
#include <iostream>

using Service=whole_body_interfaces::srv::PlanParking;
using Base=geometry_msgs::msg::PoseStamped;
using Robot=legged_wbc_interfaces::msg::RobotState;
using Control=whole_body_interfaces::msg::ControlState;
using Clock=std::chrono::steady_clock;
using namespace parking;

class Server : public rclcpp::Node {
  Planner planner;
  paper_model::Kinematics kin;
  Base::SharedPtr base;
  Robot::SharedPtr robot;
  Control::SharedPtr control;
  Clock::time_point arrival;
  rclcpp::Subscription<Base>::SharedPtr poses;
  rclcpp::Subscription<Robot>::SharedPtr states;
  rclcpp::Subscription<Control>::SharedPtr commands;
  rclcpp::Service<Service>::SharedPtr service;
  State snapshot(bool verify) {
    if(!base || !robot || !control || base->header.frame_id!="world" ||
        !robot->arm_valid || !robot->imu_valid || !robot->leg_valid ||
        Clock::now()-arrival>std::chrono::milliseconds(200))
      throw std::runtime_error("feedback_unavailable");
    auto time=rclcpp::Time(control->header.stamp);
    for(auto stamp:{base->header.stamp,robot->header.stamp})
      if(std::abs((rclcpp::Time(stamp)-time).seconds())>.05) throw std::runtime_error("feedback_skew");
    if(verify && ((control->mode!="stance" && control->mode!="hold") ||
        control->support_count!=4 || !(control->linear_speed<.09 && control->angular_speed<.25)))
      throw std::runtime_error("not_stationary");
    const auto& p=base->pose.position;
    const auto& q=base->pose.orientation;
    Eigen::Quaterniond rotation(q.w,q.x,q.y,q.z);
    if(!(std::abs(rotation.norm()-1)<.001)) throw std::runtime_error("invalid_base");
    auto R=rotation.normalized().toRotationMatrix();
    State x;
    x.head<6>()<<p.x,p.y,p.z,std::atan2(R(1,0),R(0,0)),
      std::asin(std::clamp(-R(2,0),-1.,1.)),std::atan2(R(2,1),R(2,2));
    for(int i=0;i<6;++i) {
      if(robot->joint_names[i+12]!="joint"+std::to_string(i+1)) throw std::runtime_error("arm_order");
      x[6+i]=robot->position[i+12];
    }
    return x;
  }
  void plan(const Service::Request& req,Service::Response& out) {
    auto x=snapshot(req.verify_only);
    RCLCPP_INFO_STREAM(get_logger(),(req.verify_only?"verify":"plan")<<" measured xyz yaw pitch roll q = "<<x.transpose());
    if(!req.verify_only) {x[2]=.33; x[5]=0;} // nominal post-policy stance, corrected on verify
    const auto& q=req.orientation_wxyz;
    Eigen::Quaterniond rotation(q[0],q[1],q[2],q[3]);
    if(!(std::abs(rotation.norm()-1)<.001)) throw std::invalid_argument("invalid_orientation");
    Task task;
    task.grasp.translation()=Eigen::Map<const Vec3>(req.position.data());
    task.grasp.linear()=rotation.normalized().toRotationMatrix();
    task.pre=req.pre_height; task.lift=req.lift_height;
    if(!std::isfinite(req.target_yaw) || !(req.yaw_tolerance>=0 && req.yaw_tolerance<=mjPI))
      throw std::invalid_argument("invalid heading filter");
    task.preferFrontal=!req.verify_only && req.yaw_tolerance>0.;
    task.heading=req.target_yaw;
    auto result=planner.search(x,task,req.verify_only);
    const auto beforeHeading=result.region.size();
    if(req.yaw_tolerance>0) {
      auto& region=result.region;
      region.erase(std::remove_if(region.begin(),region.end(),[&](const auto& c){
        return std::abs(std::remainder(c.parking[2]-req.target_yaw,2*mjPI))>req.yaw_tolerance;
      }),region.end());
    }
    out.evaluated=result.evaluated;
    out.collision_rejections=result.collisions;
    if(result.region.empty()) {
      RCLCPP_WARN_STREAM(get_logger(),"no_feasible_path verify="<<req.verify_only
        <<" poses="<<result.evaluated<<" pitch trials rejected: ik_or_limits="<<result.ikFailures
        <<" joint_jump="<<result.jumps<<" collision="<<result.blockedPaths
        <<" poses rejected by yaw="<<beforeHeading);
      out.reason="no_feasible_path";
      return;
    }
    for(const auto& c:result.region)
      out.region.insert(out.region.end(),c.parking.data(),c.parking.data()+3);
    const auto& c=result.region.front();
    std::copy_n(c.parking.data(),3,out.parking.begin());
    std::copy_n(c.path.front().data()+6,6,out.pre_arm.begin());
    std::copy_n(c.path[c.grasp_index].data()+6,6,out.grasp_arm.begin());
    std::copy_n(c.path.back().data()+6,6,out.lift_arm.begin());
    out.pitch=c.pitch; out.score=c.score;
    out.joint_margin=c.margin;
    out.clearance=c.clearance;
    out.max_position_error=c.position_error;
    out.max_angle_error=c.angle_error;
    State reach=c.path.front();
    reach[4]=0;
    reach.tail<6>()=.55*x.tail<6>()+.45*reach.tail<6>();
    const Pose tcp=kin.evaluate(reach);
    const Eigen::Quaterniond a(tcp.linear());
    std::copy_n(tcp.translation().data(),3,out.approach_position.begin());
    out.approach_orientation_wxyz={a.w(),a.x(),a.y(),a.z()};
    out.success=true;
    out.reason=req.verify_only?"verified":"planned";
  }
 public:
  explicit Server(mjModel* m):Node("parking_planner"),planner(m,declare_parameter<std::string>("controller","rl")=="guide"),kin(m) {
    poses=create_subscription<Base>("sim/base_pose",1,[this](Base::SharedPtr msg){base=msg;});
    states=create_subscription<Robot>("wbc/robot_state",1,[this](Robot::SharedPtr msg){robot=msg;});
    commands=create_subscription<Control>("wbc/control_state",1,[this](Control::SharedPtr msg){
      control=msg;arrival=Clock::now();
    });
    service=create_service<Service>("wbc/plan_parking",[this](Service::Request::SharedPtr req,Service::Response::SharedPtr out){
      try {plan(*req,*out);} catch(const std::exception& e) {out->reason=e.what();}
    });
  }
};

int main(int argc,char** argv) {
  rclcpp::init(argc,argv);
  char error[1024]{};
  if(argc<2) return 1;
  std::unique_ptr<mjModel,decltype(&mj_deleteModel)> m(mj_loadXML(argv[1],nullptr,error,sizeof(error)),mj_deleteModel);
  if(!m) {std::cerr<<error<<'\n';return 1;}
  rclcpp::spin(std::make_shared<Server>(m.get()));
  rclcpp::shutdown();
}
