# QuadArm-WBC

**Go2 + Piper 四足机械臂分层全身协同控制系统**

本项目在 MuJoCo 中使用 ROS 2 Humble 和 C++17 实现四足移动操作。Guide 负责步态、机身姿态和足端支撑力分配，名义 MPC 通过 Pinocchio 与 OCS2 SQP 协调底盘和机械臂。导航可直接发速度指令，抓取时先停车站稳，再调整机身俯仰与末端位姿。

## 快速开始

仓库地址为 [liujun-qirobotics/quadarm-wbc](https://github.com/liujun-qirobotics/quadarm-wbc)。已有本地副本时，在新终端执行以下命令。首次构建的依赖见下文。

```bash
cd /home/ub/wbc/quadarm-wbc
./scripts/build.sh
export ROS_DOMAIN_ID=120
source scripts/setup_sim_env.sh
./scripts/run_mujoco.sh --teleop-only --controller guide
```

手柄回中后按 LB + Y，等待 WBC ready。

目录改名不影响 ROS 2 包名，仿真包仍为 `hetero_sim`。若移动其他已有工作副本，请在新终端将旧的 `build/`、`install/`、`.deps/build/` 和 `.deps/install/` 移出工作区再重建。保留 `.deps/ocs2_ros2/` 和 `results/`。

## 功能与测试

[全身 MPC 预测模型与轨迹预览](docs/dynamics.md)

[D3-5 Guide 与上层控制接口](docs/guide.md) 已接入。住宅启动脚本默认使用 Guide，可用 `--controller rl` 切换。支持手柄、QiNav 速度和上层名义 MPC。

手柄单独测试见 [遥操与按键映射](docs/teleop.md)，运行 `./scripts/run_mujoco.sh --teleop-only`。

ROS 2 Humble / C++17 / MuJoCo / Pinocchio / OCS2 SQP。已接入 [Phase 3 双模式全身 MPC](docs/mpc.md)、[Phase 4 抓取可达性与停车规划](docs/parking.md) 和 [Phase 5 已知目标抓取](docs/grasp.md)。实时入口支持移动伸臂、站立低头及世界系末端位姿跟踪。已接入 [Phase 6 QiNav 操作技能与腕部视觉](docs/skills.md)。单目标运输见 [Phase 7 携物与住宅导航](docs/transport.md)，阶段验收见 [总体设计与阶段验收](docs/architecture.md)。

住宅单苹果及三目标连续抓放联调见 [四终端启动与验收](docs/qinav.md)。使用 QiNav 原生导航、点云定位和 workflow_bt。腕部识别结果在项目根目录 `ggcnn_results/` 查看，滚动保留最近 10 组。

## 构建与运行

运行 [Phase 2 控制接口与仿真交接](docs/control.md) 可使用独立的 ROS 2 联调入口。

```bash
./scripts/build.sh
./scripts/check_parking.sh    # 搜索、WALK 接近、站稳复检，可加 --viewer
./scripts/check_grasp.sh --viewer  # 自主接近、抓取、实际离地、放回与收臂
VIEWER=true ./scripts/check_skills.sh qinav  # 原版 QiNav 操作叶节点、腕部 GG-CNN、物理抓放
./scripts/check_mpc.sh        # 10 维闭环自动验收，可加 --viewer 观察仿真
./scripts/check_control.sh  # 自动联调，结束后退出
./scripts/check_dynamics.sh  # 双模式导数验证与 MuJoCo 站立回放
./scripts/run_control.sh --ros-args -p viewer:=true  # 手动操作
```

首次构建由 scripts/build_ocs2.sh 拉取固定版本 OCS2 并应用项目补丁，需要网络。本机依赖为 ros-humble-pinocchio、colcon、ament_cmake、Eigen3、yaml-cpp、GLFW3、MuJoCo 3.3.7、ONNX Runtime 1.23.2。脚本默认从本机 SDK 和相邻 LeggedManip_Deploy 读取动态库；可用 MUJOCO_ROOT、ORT_ROOT 指向带 include/lib 的 SDK。项目内包含权重和模型副本。修改 SDK 路径后重新配置 CMake 缓存。

## 来源与范围

- Go2 policy 为 [unitree_cpp_deploy](https://github.com/wty-yy/unitree_cpp_deploy/tree/4f71bf3d7133f3f20f1a4830730d30bb0d63c91e) 的 Velocity_Up，74k checkpoint。SHA-256 为 `8384f2baffd1e3bb1a6ba2aa60dd4d1ac26cdbbe0f3dae9ec8fe3a5266be4633`。保留对应 deploy.yaml 和上游许可。C++ 适配器针对这份固定的配置，使用 FL/FR/RL/RR、每腿 hip/thigh/calf、按观测项拼接十帧历史。
- 机器人及网格复制自相邻工作区 simulator/robot/go2_piper；flat.xml 添加实验地面和 2 ms 步长。TCP 采用 MJCF 自带 grasp_tcp。其与实物夹爪的标定有待真机验证。
