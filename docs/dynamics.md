# Phase 3B · 双模式名义动力学

[模型](../src/hetero_sim/src/whole_body_dynamics.cpp) 实现 OCS2 SystemDynamicsBase，支持克隆、连续流、解析线性化和固定 20 ms 前向 Euler 预测。已用于[实时 MPC](mpc.md)，历史 9 维求解器继续用于螺旋回归。

## 状态与输入

| 变量 | 顺序与单位 |
|---|---|
| z[0:4] | 上一拍实际采用的 vx、vy、偏航角速度和限速后的 Pitch 参考角，依次为 m/s、m/s、rad/s、rad |
| z[4:16] | [Phase 3A](kinematics.md) 的 12 维物理状态，世界位置 XYZ、yaw、pitch、roll、Piper 六关节角 |
| u[0:10] | 机身水平速度 vx、vy、偏航角速度、Pitch 目标角、六关节速度 |

用 z.tail<12>() 调用运动学。记忆项导数为 (本拍有效参考 − 上拍参考) / 0.02，仅在指定 Euler 步长下精确更新。Pitch 参考在 z[3]，实际 Pitch 在 z[8]。初始化从 ControlState 读出当前参考，清空非活动通道。过渡状态不得启动优化。

- WALK 采用既有名义模型，水平速度按航向旋转到世界系，高度、Pitch、Roll 按原响应参数回归。主动 Pitch 通道关闭，实际 Pitch 仍随运动变化。
- STANCE 保持当前实测 XYZ、yaw、roll。Pitch 以 (目标角 − 实际角) / τ 预测。τ 暂取 0.06 s，见 [配置](../src/hetero_sim/config/paper_nominal.yaml)。安装座偏移通过 Pinocchio 随基座姿态旋转。该模型忽略支撑足微滑和机身平移，后续闭环每拍刷新测量。
- 两种模式均使用六关节速度积分。当前未预测夹爪、接触力和伺服跟踪误差。

## 使用边界

[运动接口](../src/hetero_sim/src/motion_adapter.hpp) 负责反馈初始化和有会话令牌的消息生成。project 将输入投影到活动模式、幅值与速率允许范围，使用与 [交接控制器](../src/hetero_sim/src/coordinator.hpp) 共用的 [限值](../src/hetero_sim/src/motion_limits.hpp)。若切换时的实际 Pitch 参考在 ±0.16 rad 以外，内部参考按限速逐步返回，外发目标仍限制在范围内。

预测时用 step(z, project(z, request))。OCS2 流函数对活动输入保持光滑，不在内部做分段裁剪。Phase 3C 已将活动通道、输入幅值、变化率和机械臂关节边界写入求解约束，并处理切换初值。Phase 3D 已整合实时求解、热启动和失效处理。

## 验证

```bash
./scripts/check_dynamics.sh
./scripts/check_nominal.sh
```

首条脚本构建、执行 CTest、启动隔离的 ROS 2 + MuJoCo 联调并生成 results/dynamics-*/。测试覆盖两种模式共 80 组随机状态与输入、全部 26 列导数、9 维 WALK 对照、10 个底层步长与 1 个预测步长的命令一致性、安装座随俯仰移动和无效输入拒绝。

stance.csv 记录联调中目标 0.12 rad 的站立段。回放从第一帧实测角出发，用各帧限速后的参考递推，期间不重置实测角。至少 150 帧，暂以 Pitch 均方根误差小于 0.03 rad 作工程检查。该结果仅验证所测工况的响应近似，不代表完整 10 维 MPC 已闭环。第二条脚本验证原有 9 维基线。
