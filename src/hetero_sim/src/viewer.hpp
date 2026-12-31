// Camera controls adapted from LeggedManip_Deploy/legged_mujoco_bridge.
#pragma once

#include <mujoco/mujoco.h>
#include <GLFW/glfw3.h>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <array>
#include <deque>

struct Viewer {
  GLFWwindow* window = nullptr;
  mjvCamera camera{};
  mjvScene scene{};
  mjvOption options{};
  mjrContext context{};
  const mjModel* model = nullptr;
  enum Mode { Free, Front, Chase };
  Mode mode = Chase;
  bool low_walls = false;
  bool initialized = false;
  double last_x = 0, last_y = 0;
  double last_time = 0, heading = 0, orbit = 0;
  double initial_distance = 2.8, initial_elevation = -24;

  static Viewer& self(GLFWwindow* w) {
    return *static_cast<Viewer*>(glfwGetWindowUserPointer(w));
  }

  void title() {
    std::string name = mode==Free ? "F1 Free" : mode==Front ? "F2 Front" : "F3 Chase";
    glfwSetWindowTitle(window, ("Go2 + PiPER | "+name+
        (low_walls ? " | H: Low walls" : " | H: Full walls")).c_str());
  }

  void select(Mode next) {
    mode = next;
    if (mode != Free) {
      orbit = 0;
      camera.distance = initial_distance;
      camera.elevation = initial_elevation;
      initialized = false;
    }
    title();
  }

  void rotate(double dx, double dy) {
    if (dx==0 && dy==0) return;
    if (mode==Free) camera.azimuth += dx;
    else orbit += dx;
    camera.elevation = std::clamp(camera.elevation+dy,-89.,-2.);
  }

  void zoom(double delta) {
    // Native zoom bottoms out at 1% of the whole building's extent.
    // Allow close inspection while staying in front of the near clipping plane.
    const double near_limit = std::max(.035, 1.5*model->vis.map.znear*model->stat.extent);
    camera.distance = std::clamp(camera.distance*std::exp(delta), near_limit, 90.);
  }

  void drag(double x, double y) {
    int w,h;
    glfwGetWindowSize(window,&w,&h);
    double dx=(x-last_x)/std::max(h,1), dy=(y-last_y)/std::max(h,1);
    last_x=x;
    last_y=y;
    const bool shift=glfwGetKey(window,GLFW_KEY_LEFT_SHIFT) || glfwGetKey(window,GLFW_KEY_RIGHT_SHIFT);
    if (glfwGetMouseButton(window,GLFW_MOUSE_BUTTON_RIGHT)) {
      if (mode!=Free) select(Free);
      mjv_moveCamera(model,shift ? mjMOUSE_MOVE_H : mjMOUSE_MOVE_V,dx,dy,&scene,&camera);
    } else if (glfwGetMouseButton(window,GLFW_MOUSE_BUTTON_LEFT)) {
      const double before=camera.azimuth;
      mjv_moveCamera(model,shift ? mjMOUSE_ROTATE_H : mjMOUSE_ROTATE_V,dx,dy,&scene,&camera);
      if (mode!=Free) orbit+=std::remainder(camera.azimuth-before,360.);
    } else if (glfwGetMouseButton(window,GLFW_MOUSE_BUTTON_MIDDLE)) {
      zoom(-3*dy);
    }
  }

  Viewer(const Viewer&)=delete;
  Viewer& operator=(const Viewer&)=delete;
  explicit Viewer(mjModel* m, const std::string& view, double distance, double elevation) {
    if (view!="free" && view!="follow" && view!="chase")
      throw std::runtime_error("viewport.mode must be free, follow or chase");
    if (!(distance>=.035 && distance<=90 && elevation>=-89 && elevation<=-2))
      throw std::runtime_error("Invalid viewport distance or elevation");
    model=m;
    initial_distance=distance;
    initial_elevation=elevation;
    if (!glfwInit()) throw std::runtime_error("GLFW unavailable. Try --headless");
    window = glfwCreateWindow(1280,800,"Go2 + PiPER",nullptr,nullptr);
    if (!window) { glfwTerminate(); throw std::runtime_error("Cannot create MuJoCo window"); }
    glfwMakeContextCurrent(window);
    glfwSwapInterval(0);
    mjv_defaultCamera(&camera);
    camera.azimuth = 135;
    camera.distance = distance;
    camera.elevation = elevation;
    mjv_defaultOption(&options);
    options.geomgroup[4] = options.geomgroup[5] = 1;
    mjv_defaultScene(&scene);
    mjv_makeScene(m,&scene,2000);
    mjr_defaultContext(&context);
    mjr_makeContext(m,&context,mjFONTSCALE_150);
    glfwSetWindowUserPointer(window,this);
    select(view=="free" ? Free : view=="follow" ? Front : Chase);
    glfwSetKeyCallback(window, [](GLFWwindow* w,int key,int,int action,int) {
      if (action!=GLFW_PRESS) return;
      auto& v=self(w);
      if (key==GLFW_KEY_F1) v.select(Free);
      if (key==GLFW_KEY_F2) v.select(Front);
      if (key==GLFW_KEY_F3) v.select(Chase);
      if (key==GLFW_KEY_H) { v.low_walls=!v.low_walls; v.title(); }
    });
    glfwSetMouseButtonCallback(window, [](GLFWwindow* w,int,int,int) {
      glfwGetCursorPos(w,&self(w).last_x,&self(w).last_y);
    });
    glfwSetCursorPosCallback(window, [](GLFWwindow* w,double x,double y) { self(w).drag(x,y); });
    glfwSetScrollCallback(window, [](GLFWwindow* w,double,double dy) { self(w).zoom(-.12*dy); });
  }

  void track(const mjData* d, int base) {
    if (mode==Free && initialized) return;
    const auto* pos=d->xpos+3*base;
    const auto* rot=d->xmat+9*base;
    const double yaw=std::atan2(rot[3],rot[0])*180/mjPI;
    const double dt=std::max(0.,d->time-last_time);
    for (int i=0;i<3;++i) {
      const double target=pos[i]+(i==2 ? .13 : 0.);
      double alpha=initialized ? -std::expm1(-dt/(i==2 ? .35 : .15)) : 1.;
      camera.lookat[i]+=alpha*(target-camera.lookat[i]);
    }
    heading+= (initialized ? -std::expm1(-dt/.25) : 1.)*std::remainder(yaw-heading,360.);
    if (mode!=Free) camera.azimuth=heading+orbit+(mode==Front ? 180 : 0);
    last_time=d->time;
    initialized=true;
  }

  // Render-only skirting and horizontal trim. No collision or lidar geometry.
  void walls(const mjModel* m) {
    const int count=scene.ngeom;
    for (int i=0;i<count;++i) {
      auto& g=scene.geoms[i];
      if (g.objtype!=mjOBJ_GEOM || g.objid<0 || m->geom_group[g.objid]!=4 || g.type!=mjGEOM_BOX) continue;
      const float floor=g.pos[2]-g.size[2];
      if (low_walls) {
        g.size[2]=.1f;
        g.pos[2]=floor+.1f;
        continue;
      }
      for (int j=0;j<2 && scene.ngeom<scene.maxgeom;++j) {
        auto& trim=scene.geoms[scene.ngeom++];
        trim=g;
        trim.size[0]+=.002f;
        trim.size[1]+=.006f;
        trim.size[2]=j ? .018f : .065f;
        trim.pos[2]=floor+(j ? 1.02f : .065f);
        for (int c=0;c<3;++c) trim.rgba[c]*=j ? .72f : .46f;
      }
    }
  }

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

  bool render(mjModel* m, mjData* d, int base, const mjtNum* ref, const mjtNum* tip) {
    glfwPollEvents();
    rotate(2.*(glfwGetKey(window,GLFW_KEY_RIGHT)-glfwGetKey(window,GLFW_KEY_LEFT)),
           2.*(glfwGetKey(window,GLFW_KEY_DOWN)-glfwGetKey(window,GLFW_KEY_UP)));
    track(d,base);
    mjrRect rect{};
    glfwGetFramebufferSize(window,&rect.width,&rect.height);
    mjv_updateScene(m,d,&options,nullptr,&camera,mjCAT_ALL,&scene);
    walls(m);
    if(ref) {
      const float orange[4]={1,.45f,.05f,1},blue[4]={.05f,.6f,1,1};
      trail(reference_path,ref,orange); trail(measured_path,tip,blue);
    }
    mjr_render(rect,&scene,&context);
    glfwSwapBuffers(window);
    return !glfwWindowShouldClose(window);
  }

  ~Viewer() {
    if (!window) return;
    mjr_freeContext(&context);
    mjv_freeScene(&scene);
    glfwDestroyWindow(window);
    glfwTerminate();
  }
};
