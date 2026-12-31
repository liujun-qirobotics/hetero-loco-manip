# Phase 3C–3E · Go2 + Piper 全身 MPC

Guide 的俯仰控制见 [Guide 说明](guide.md)，轨迹接口见 [预测模型](dynamics.md)。下文的原始范围适用于 RL 对照。
## 操作入口

从仓库根目录执行。自动测试会在独立 ROS 域启动平地 MuJoCo，申请技能会话、运行任务、取消会话、确认恢复行走模式后关闭。运行前不需要另启仿真。

```bash
./scripts/build.sh
./scripts/check_mpc.sh
./scripts/check_mpc.sh --viewer
```

手动接入使用 `./scripts/run_control.sh --ros-args -p viewer:=true`。单独的 ROS 2 客户端通过 wbc/skill_session 申请 START，取得 session_id，以 20–50 Hz 向 wbc/input/mpc_goal 发布 [MpcGoal](../src/whole_body_interfaces/msg/MpcGoal.msg)。示例见 [check_mpc.py](../scripts/check_mpc.py)。模式 1 为 WALK，2 为 STANCE。position 为世界系 grasp_tcp 位置（米），orientation_wxyz 为世界系单位四元数。目标在整个预测时域保持，客户端可连续更新。当前不接受 map 坐标或 Deploy 的混合坐标，转换见[运动学](kinematics.md)。

技能按关键点决定切换模式和完成条件。WALK 只按末端目标协调机身平面速度与臂速。切至 STANCE 后先制动、确认四足支撑，待 Pitch 参考进入优化范围才开始站立求解。结束时显式发 END，或停止发送后由看门狗取消。技能会话第一次命令期限 1 s，续期窗口 0.30 s。手柄、停止、会话失效和原始 MotionCommand 可中断优化。普通导航与运输沿用 /cmd_vel 直通策略。

## 求解和控制

[控制入口](../src/hetero_sim/src/mpc_control.hpp) 使用 [16 维增广状态和 10 维输入](dynamics.md)。[求解器](../src/hetero_sim/src/whole_body_mpc.cpp) 使用 OCS2 SQP、HPIPM、Euler 离散，20 ms 一步，30 步共 0.6 s，每次至多 3 次 SQP 迭代。50 Hz 读取实测状态与当前限速参考、重算轨迹、发送首拍，500 Hz 执行。每次平移上一拍的输入序列，从最新状态重新积分。切换模式、会话或异常中断后清除热启动。

[代价](../src/hetero_sim/src/whole_body_cost.hpp) 包括世界系 TCP 位置、SO(3) 旋转误差、终端位姿、进入当前模式时的臂姿偏好、输入幅值与前四维指令变化。末端姿态等效力臂在 WALK 为 0.13 m/rad，STANCE 为 0.23 m/rad。站立阶段使用更高臂速和俯仰变化代价，减轻机身与机械臂相互修正产生的振荡。

- 非活动通道不参与动力学，正定代价将其最优值置零。检查预测结果后再由执行适配器强制屏蔽。
- 约束包括输入幅值、活动参考的变化率、臂关节 0.20 s 制动位置和终端限位。每个节点的下一拍关节角介于当前值和制动位置之间。
- 站立 MPC 的目标角限幅 ±0.13 rad，低层通用指令上限仍为 ±0.16 rad。实测角可能超调。该余量只经平地仿真验证。
- MuJoCo 软限位带来的初态越界在 0.01 rad 以内时投影回关节范围，超过则拒绝。解非有限、预测边界违反超过 1e-5 或离散缺陷超过 0.001 时撤销会话并制动。控制器不自行续期。
- wbc/control_state 返回 mpc_active、mpc_warm、求解链路耗时（ms）、实测状态算出的世界系位置与旋转误差（m、rad）、预测约束违反量和离散缺陷。非活动帧诊断值清零，不能据此判断已到位。

## 验收口径

[单元测试](../src/hetero_sim/test/mpc_test.cpp) 覆盖代价梯度、双模式预测、热启动、异常输入与租约失效。完整 ROS 联调输出到 results/mpc-*/trace.csv 和 trace.json。

| 平地测试段 | 目标 | 判定 |
|---|---|---|
| 移动伸臂 | 从当前 TCP 沿世界 X 前进 34 cm，Z 下降 7 cm，末端绕 Y 旋转至 0.36 rad | 机身实际前进超过 10 cm，肩关节变化超过 0.2 rad，末段位置均误差小于 25 mm |
| 站立低头 | 切换前的 TCP 沿世界 X 前进 7 cm，Z 下降 16 cm，末端绕 Y 旋转至 1.05 rad | 底盘速度命令为零，机身实测与目标 Pitch 峰值均超过 0.05 rad，末段位置均误差小于 15 mm |
| 空载抬升 | 保持站立，沿世界 Z 以平滑插值抬升 6 cm | 运动段均误差小于 25 mm，末段小于 15 mm |

各段只统计 MPC 活动帧。末段为最后 50 帧，约 1 s，平均旋转误差须小于 0.10 rad。移动伸臂和低头各采集 200 帧，抬升 175 帧，其中前 125 帧更新参考。以上是工程回归条件，不能推出任意目标均可达。位姿误差按同时刻采样的机器人状态计算，耗时统计不含 ROS 传输、仿真和渲染。

本阶段未接入环境碰撞规划、自动停车区域、任务成功判断、抓取物体或视觉。测试使用预选的平地目标。Phase 4 再做可达性与停车区域选择。
