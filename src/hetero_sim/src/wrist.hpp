#pragma once
#include "joints.hpp"
#include <cmath>
#include <vector>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <rclcpp/rclcpp.hpp>
#include <GLFW/glfw3.h>
#include <mujoco/mujoco.h>
#include <cstring>

// Optical axes are right, down, forward. MuJoCo reads from the bottom row.
class Wrist {
  using Image=sensor_msgs::msg::Image;
  using Info=sensor_msgs::msg::CameraInfo;
  rclcpp::Publisher<Image>::SharedPtr rgb,depth;
  rclcpp::Publisher<Info>::SharedPtr info;
  mjvCamera cam{};
  mjvScene scene{};
  mjvOption opt{};
  mjrContext ctx{};
  GLFWwindow* window{};
  static constexpr int w=640,h=480;
  std::vector<unsigned char> pixels;
  std::vector<float> raw;
 public:
  Wrist(rclcpp::Node& node,mjModel* m):pixels(w*h*3),raw(w*h){
    if(!glfwInit()) throw std::runtime_error("Wrist camera requires a GL display");
    auto prev=glfwGetCurrentContext();
    glfwWindowHint(GLFW_VISIBLE,GLFW_FALSE);
    window=glfwCreateWindow(w,h,"wrist",nullptr,nullptr);
    if(!window) throw std::runtime_error("Wrist context unavailable");
    glfwMakeContextCurrent(window);
    mjv_defaultCamera(&cam); mjv_defaultOption(&opt);
    opt.geomgroup[4]=opt.geomgroup[5]=1;
    cam.type=mjCAMERA_FIXED;cam.fixedcamid=lookup(m,mjOBJ_CAMERA,"wrist_rgbd");
    mjv_defaultScene(&scene);mjv_makeScene(m,&scene,2000);
    mjr_defaultContext(&ctx);mjr_makeContext(m,&ctx,mjFONTSCALE_100);
    mjr_resizeOffscreen(w,h,&ctx);
    mjr_setBuffer(mjFB_OFFSCREEN,&ctx);
    glfwMakeContextCurrent(prev);
    rgb=node.create_publisher<Image>("camera/wrist/rgb",1);
    depth=node.create_publisher<Image>("camera/wrist/depth",1);
    info=node.create_publisher<Info>("camera/wrist/camera_info",1);
  }
  ~Wrist(){
    auto prev=glfwGetCurrentContext();
    glfwMakeContextCurrent(window);
    mjr_freeContext(&ctx);mjv_freeScene(&scene);glfwDestroyWindow(window);
    glfwMakeContextCurrent(prev);
  }
  void publish(mjModel* m,mjData* d,const std_msgs::msg::Header& header){
    if(!rgb->get_subscription_count() && !depth->get_subscription_count())return;
    auto prev=glfwGetCurrentContext();
    glfwMakeContextCurrent(window);
    mjv_updateScene(m,d,&opt,nullptr,&cam,mjCAT_ALL,&scene);
    mjrRect area{0,0,w,h};
    mjr_render(area,&scene,&ctx);
    mjr_readPixels(pixels.data(),raw.data(),area,&ctx);
    glfwMakeContextCurrent(prev);
    Info k;
    k.header=header;k.header.frame_id="wrist_camera_optical_frame";
    k.width=w;k.height=h;
    double f=.5*h/std::tan(m->cam_fovy[cam.fixedcamid]*mjPI/360);
    k.k={f,0,319.5,0,f,239.5,0,0,1};
    k.p={f,0,319.5,0,0,f,239.5,0,0,0,1,0};
    k.r={1,0,0,0,1,0,0,0,1};k.distortion_model="plumb_bob";k.d.resize(5);
    Image color,z;
    for(auto im:{&color,&z}){im->header=k.header;im->width=w;im->height=h;}
    color.encoding="rgb8";color.step=3*w;color.data.resize(h*color.step);
    z.encoding="32FC1";z.step=4*w;z.data.resize(h*z.step);
    const double near=m->vis.map.znear*m->stat.extent,far=m->vis.map.zfar*m->stat.extent;
    for(int y=0;y<h;y++){
      int row=(h-1-y)*w;
      std::memcpy(color.data.data()+y*color.step,pixels.data()+3*row,color.step);
      for(int x=0;x<w;x++){
        float v=near/(1-raw[row+x]*(1-near/far));
        std::memcpy(z.data.data()+y*z.step+4*x,&v,4);
      }
    }
    rgb->publish(color);depth->publish(z);info->publish(k);
  }
};
