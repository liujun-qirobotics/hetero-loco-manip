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

手柄回中后按 LB + Y，等待 WBC ready。退出手柄仿真后，可单独运行 `./scripts/check_d4.sh --laps 1` 检查螺旋跟踪。住宅仿真与独立测试分别启动。

目录改名不影响 ROS 2 包名，仿真包仍为 `hetero_sim`。若移动其他已有工作副本，请在新终端将旧的 `build/`、`install/`、`.deps/build/` 和 `.deps/install/` 移出工作区再重建。保留 `.deps/ocs2_ros2/` 和 `results/`。

## 功能与测试

[D4 名义 MPC 联调与螺旋测试](docs/d4.md) 使用 `./scripts/check_d4.sh`，平地仿真与指令由脚本启动。

[D3-5 Guide 与上层控制接口](docs/guide.md) 已接入。住宅启动脚本默认使用 Guide，可用 `--controller rl` 切换。支持手柄、QiNav 速度和上层名义 MPC。

手柄单独测试见 [遥操与按键映射](teleop.md)，运行 `./scripts/run_mujoco.sh --teleop-only`。

ROS 2 Humble / C++17 / MuJoCo / Pinocchio / OCS2 SQP。已接入 [Phase 3 双模式全身 MPC](docs/mpc.md)、[Phase 4 抓取可达性与停车规划](docs/parking.md) 和 [Phase 5 已知目标抓取](docs/grasp.md)。实时入口支持移动伸臂、站立低头及世界系末端位姿跟踪。历史 9 维螺旋实验独立保留。已接入 [Phase 6 QiNav 操作技能与腕部视觉](docs/skills.md)。单目标运输见 [Phase 7 携物与住宅导航](docs/transport.md)，阶段验收见 [总体设计与阶段验收](docs/architecture.md)。

住宅单目标联调见 [四终端启动与验收](docs/qinav.md)。使用 QiNav 原生导航、点云定位和 workflow_bt。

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

```bash
./scripts/build.sh
./scripts/run_sim.sh handoff          # 带窗口，按仿真时间播放
./scripts/run_experiment.sh handoff   # 无窗口，加速运行
./scripts/check_phase_one.sh          # 行走、站立、控制交接回归
./scripts/check_nominal.sh            # 构建、CTest 和平地六圈名义 MPC 回归
./scripts/run_experiment.sh helix     # 无窗口三圈 OCS2，默认平地
```

| 实验 | 内容 |
|---|---|
| walk | 收拢臂姿下行走并停车 |
| walk_extended | 改变肩关节初始角，重复行走与停车 |
| walk_arm | 行走中给肩关节 0.2 rad/s 的速度参考，持续 2 s |
| stance | 从静止进入四足支撑，俯仰并伸臂，随后回位 |
| handoff | 从行走开始，停车后完成 stance 流程 |

例如，下面两条在相同的停稳状态测量不同俯仰指令下的可达性。目标投影位于交接时机身前方，目标高度相对于世界地面。pitch 为绕机身横轴的弧度，正值表示低头。

```bash
./scripts/run_experiment.sh handoff --ros-args -p pitch_rad:=0.0 -p goal_height_m:=0.10
./scripts/run_experiment.sh handoff --ros-args -p pitch_rad:=0.16 -p goal_height_m:=0.10 -p goal_forward_m:=0.47
```

## 执行与验收

物理与力矩伺服 500 Hz，policy 50 Hz，ROS 发布 /clock 和 /grasp_tcp（world，仿真时间戳），每次运行在 results/ 生成独立的 50 Hz CSV。实验在单进程中按仿真时钟推进；无窗口模式可快于实时。CSV 包含命令、机身位置和实际 pitch、触地足数、TCP 实际和参考、足部位移、臂关节限位余量和其他部位触地数。行走期间 TCP 参考列填入实测值，位置误差统计使用 stance 段。

行走参考在 1 s 内升至 0.2 m/s，从仿真第 5 s 开始降速。机身线速度模低于 0.09 m/s、角速度模低于 0.25 rad/s 且四足连续触地 0.15 s 后交接。零速下仍缺足接触时，低速落足过渡将腿目标平滑移向中立站姿，再以相同条件检查。交接前后共用同一个腿力矩写入路径。

站立控制器记录支撑足锚点，在俯仰参考下用腿雅可比将足部阻抗力映射为关节力矩。机械臂用 TCP 位置雅可比做阻尼最小二乘速度控制。默认预抓取目标高 0.10 m、前向距离 0.47 m、pitch 0.16 rad。保持段最后 0.5 s 每个物理步检查位置误差小于 2.5 cm、pitch 误差小于 0.04 rad、四足接触且无其他部位触地；随后检查回位误差小于 3 cm、站立期间足部几何中心最大平面位移小于 3.5 cm。足部中心位移包含足底滚动。行走实验要求实测前进超过 0.3 m 并完成停车。退出码 0 表示通过，2 表示未达到实验阈值，1 表示运行异常或超时。

## 来源与范围

- Go2 policy 为 [unitree_cpp_deploy](https://github.com/wty-yy/unitree_cpp_deploy/tree/4f71bf3d7133f3f20f1a4830730d30bb0d63c91e) 的 Velocity_Up，74k checkpoint。SHA-256 为 `8384f2baffd1e3bb1a6ba2aa60dd4d1ac26cdbbe0f3dae9ec8fe3a5266be4633`。保留对应 deploy.yaml 和上游许可。C++ 适配器针对这份固定的配置，使用 FL/FR/RL/RR、每腿 hip/thigh/calf、按观测项拼接十帧历史。
- 机器人及网格复制自相邻工作区 simulator/robot/go2_piper；flat.xml 添加实验地面和 2 ms 步长。TCP 采用 MJCF 自带 grasp_tcp。其与实物夹爪的标定有待真机验证。

## 名义 MPC 回归

从仓库根目录运行上述脚本。单独调用 CTest 前执行 `source install/setup.bash` 加载 OCS2 与 HPIPM 的动态库路径。保留 `hetero_sim` 包名和 `phase_one` 节点名以兼容现有脚本。控制模型参数位于 [paper_nominal.yaml](src/hetero_sim/config/paper_nominal.yaml)，六圈配置位于 [nominal.yaml](docs/baselines/nominal.yaml)。

`check_nominal.sh` 在 `results/nominal-*/` 保存配置、校验和、逐帧 CSV 与 nominal.json。1 秒预热后，每圈 5 秒、250 帧。C++ 控制台仅打印第 2 至 6 圈，Python 汇总包含全部六圈。脚本检查时间戳、热启动、有限值、预测约束和逐圈世界系 TCP 三维位置误差。求解耗时仅作本机诊断。

历史实验及旧日志格式见 Git 提交 `020ffc3`。当前 CSV 已移除学习诊断列，旧的学习参数和脚本不再支持。原有 results 目录仅作本地记录，不参与构建。
