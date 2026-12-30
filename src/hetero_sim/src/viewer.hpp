#pragma once
#include <GLFW/glfw3.h>
#include <mujoco/mujoco.h>
#include <stdexcept>
#include <array>
#include <deque>

class Viewer {
  GLFWwindow* window=nullptr;
  mjvCamera camera{};
  mjvOption option{};
  mjvScene scene{};
  mjrContext context{};
  using Point=std::array<mjtNum,3>;
  std::deque<Point> reference_path,measured_path;
  void trail(std::deque<Point>& path,const mjtNum* xyz,const float color[4]) {
    path.push_back({xyz[0],xyz[1],xyz[2]});
    if(path.size()>250) path.pop_front();
    for(size_t i=1;i<path.size() && scene.ngeom<scene.maxgeom;++i) {
      auto& g=scene.geoms[scene.ngeom++];
      mjv_initGeom(&g,mjGEOM_CAPSULE,nullptr,nullptr,nullptr,color);
      mjv_connector(&g,mjGEOM_CAPSULE,.002,path[i-1].data(),path[i].data());
    }
  }
 public:
  explicit Viewer(mjModel* model) {
    if(!glfwInit()) throw std::runtime_error("GLFW could not open a display");
    window=glfwCreateWindow(960,640,"Go2 + Piper",nullptr,nullptr);
    if(!window) { glfwTerminate(); throw std::runtime_error("Window creation failed"); }
    glfwMakeContextCurrent(window);
    mjv_defaultCamera(&camera); mjv_defaultOption(&option);
    mjv_defaultScene(&scene); mjr_defaultContext(&context);
    mjv_makeScene(model,&scene,2000); mjr_makeContext(model,&context,mjFONTSCALE_100);
    option.geomgroup[4]=1; option.geomgroup[5]=1;
    camera.distance=1.7; camera.azimuth=85; camera.elevation=-15; camera.lookat[2]=.35;
  }
  bool render(mjModel* model,mjData* data,const mjtNum* ref,const mjtNum* tip) {
    camera.lookat[0]=data->qpos[0]+.15;
    mjrRect rect{};
    glfwGetFramebufferSize(window,&rect.width,&rect.height);
    mjv_updateScene(model,data,&option,nullptr,&camera,mjCAT_ALL,&scene);
    if(ref) {
      const float orange[4]={1,.45f,.05f,1},blue[4]={.05f,.6f,1,1};
      trail(reference_path,ref,orange); trail(measured_path,tip,blue);
    }
    mjr_render(rect,&scene,&context); glfwSwapBuffers(window); glfwPollEvents();
    return !glfwWindowShouldClose(window);
  }
  ~Viewer() { mjr_freeContext(&context); mjv_freeScene(&scene); glfwDestroyWindow(window); glfwTerminate(); }
};
