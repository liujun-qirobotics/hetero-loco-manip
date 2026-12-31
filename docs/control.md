# Phase 2 · ROS 2 控制接口与仿真交接

Guide 的俯仰控制见 [Guide 说明](guide.md)，轨迹接口见 [预测模型](dynamics.md)。下文的原始范围适用于 RL 对照。
在本仓库根目录执行。平台为 ROS 2 Humble、MuJoCo 平地、Go2 + Piper。新入口为 live_sim，原有 phase_one 继续用于固定工况回归。

```bash
./scripts/build.sh
./scripts/check_control.sh
./scripts/run_control.sh --ros-args -p viewer:=true
```

联调测试自动启动、退出独立的无窗口仿真，使用本机隔离的域和命名空间。手动运行可省略 viewer 参数。另开终端在仓库根目录执行以下命令，确保同一 ROS 域内没有其他机器人或同名控制器。

```bash
source install/setup.bash
ros2 topic echo /wbc/control_state
# 在另一终端执行，停止发布后触发看门狗
ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.15}}'
```

## 数据流

[live.cpp](../src/hetero_sim/src/live.cpp) 在单线程中以 2 ms 仿真步长执行关节控制，每 10 步处理 ROS 指令、更新行走策略和发布反馈。按墙钟节拍运行，非硬实时。ROS 消息使用节点时间，命令超时使用本机单调时钟。行走与支撑共用一条最终力矩输出路径。

| 接口 | 语义 |
|---|---|
| /cmd_vel | Twist 的 x、y 和偏航速度直接进策略，经过仲裁、限幅和斜率限制 |
| wbc/input/manual | Deploy ManualCommand 的 active 和 base_velocity。接管时撤销旧会话，退出后需新命令。手柄臂和夹爪字段暂未接入 |
| wbc/skill_session | Deploy SkillSession 服务。START 申请独占会话，END 仅接受匹配的 session_id |
| wbc/input/motion | [MotionCommand](../src/whole_body_interfaces/msg/MotionCommand.msg)，按会话接收底盘速度、Pitch 目标角和六维臂速。与 MPC 目标互斥，同一有效会话内最后收到的指令生效 |
| wbc/input/mpc_goal | [MpcGoal](mpc.md)，接收世界系 TCP 目标并启动 10 维控制 |
| wbc/skill_interruption | 手动接管、超时或锁存停止时通知失效会话 |
| wbc/stop | std_srvs/SetBool，true 撤销会话并锁存制动，false 解锁，需重新发指令 |
| wbc/robot_state | Deploy RobotState，18 关节实测位置、速度、执行器力矩、基座四元数及角速度 |
| wbc/joint_command | Deploy JointCommand，每 20 ms 抽样输出最终限幅力矩至 effort_ff，增益为零，仅用于观测 |
| wbc/control_state | [ControlState](../src/whole_body_interfaces/msg/ControlState.msg)，当前所有者、模式、原因、参考指令、实测俯仰、速度模和支撑足数 |
| sim/base_pose | 世界系 PoseStamped |
| sim/tcp_pose | Pinocchio 计算的世界系 grasp_tcp 位姿，见 [Phase 3A](kinematics.md) |

Deploy 的 legged_wbc_interfaces 原样复制到 src。策略内部 FL、FR、RL、RR，外部 FR、FL、RR、RL，每腿 hip、thigh、calf，之后为 joint1 到 joint6。优先使用本工作区接口，避免同时启动 Deploy。控制状态与 Deploy 的 wbc/status 语义不同。Action 和视觉接入见 [Phase 6](skills.md)，内部沿用本项目的 MpcGoal 与 MotionCommand。

## 交接与限制

[仲裁器](../src/hetero_sim/src/coordinator.hpp) 的优先级为锁存停止、手柄、技能、导航、零速保持。申请后 1 s 内发送首帧，之后每帧续期 0.30 s。推荐 20–50 Hz 持续发送，包括零速。失效后不恢复旧指令。无活动会话时新鲜导航指令可以接管。技能必须持续请求目标模式直至实测到位。

- WALK 要求 Pitch 指令为零。底盘速度上限依次为 0.6 m/s、0.4 m/s、0.6 rad/s。平移加速度限制为 0.5 m/s²，角加速度限制为 1 rad/s²。
- STANCE 要求三维底盘速度全零。先制动，实测线速度低于 0.09 m/s、角速度低于 0.25 rad/s，四足连续接触 0.15 s 方可切换。必要时平滑落足。支撑力矩用 0.2 s 混入。Pitch 暂限 ±0.16 rad，变化率 0.25 rad/s。
- 取消或退出站立时先回正。实测俯仰绝对值小于 0.045 rad 且满足停稳条件后，重置策略历史并用 0.4 s 交还控制权。策略恢复后机身会回到自身自然俯仰角。
- Piper 速度限幅 ±1.5 rad/s，积分目标距关节限位保留 0.03 rad，从限位启动时只允许向内运动。过渡期冻结积分，导航与空闲保持最后目标。该入口没有自动生成运输姿态。
- 非有限输入、模式冲突会撤销当前有效来源。交接阶段单段超过 6 s、非法反馈、异常触地或基座失稳将中止仿真。锁存停止采用受控制动和回正，不能替代硬件急停。

## 验证范围

[单元测试](../src/hetero_sim/test/coordinator_test.cpp) 检查优先级、错误会话、非法值、限幅、超时与接触条件中断。[联调测试](../scripts/check_control.py) 通过真实 ROS 2 话题和服务验证导航位移、肩关节运动、站立俯仰、取消回正、手动抢占、会话过期、停止和复位。尚未验证实物、硬件手柄驱动、住宅避障或抓放。
