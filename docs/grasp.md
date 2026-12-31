# Phase 5 已知目标自主抓取

## 运行和验收

```bash
./scripts/build.sh
./scripts/check_grasp.sh --viewer
```

无界面运行去掉 `--viewer`。测试自动启动 live_sim 和独立停车服务。消息定义已更新，重新构建后再启动其他客户端。夹爪控制和测量只在 live_sim 的 grasp 参数为 true 时启用。

[棋盘场景](../src/hetero_sim/model/grasp.xml)中放置 42 × 42 × 100 mm、50 g 的自由刚体。已知抓取目标为 world 系 (0.80, 0, 0.05) m，TCP 绕 Y 轴旋转 π/2。物体由重力落稳。夹爪两个滑动关节独立施力，单指限幅 5 N。没有焊接、吸附或运行时改写物体位姿。地面保护只放行目标物体与地面的正常接触。

[联调客户端](../scripts/check_parking.py)负责申请和维持会话，复用 [Phase 4](parking.md) 的接近与站稳复检。[抓取流程](../scripts/grasp_fixture.py)在复检成功后发送 STANCE 关键位姿。预抓点在目标上方 100 mm，抬升点在目标上方 150 mm。预抓从实测 TCP 位置、四元数及臂姿开始，使用同半球归一化四元数插值。预抓、下降、抬升和测试复位采用平滑插值，180 个反馈周期约 3.6 s。C++ MPC 同时跟踪世界 TCP，使用复检得到的 Pitch 与臂关节角作为可选软参考。通过 MpcGoal 的 guided、pitch_reference、arm_reference 启用。非引导模式保留原代价。

实际 TCP 误差持续小于 9 mm 和 0.07 rad 后才请求闭爪。闭爪要求双指分别接触目标。抬升通过要求连续 20 个 50 Hz 反馈样本同时满足以下条件。

- 物体中心相对静止初始高度上升超过 60 mm，且没有地面接触。
- 双指同时接触物体，TCP 达到上述位置与姿态容差。

抬升验收后，测试客户端将物体放回地面、张开夹爪、上撤、回正收臂并结束会话。收臂回到本次使用的工作构型。超时或控制权丢失会使测试失败。夹持依赖有效 STANCE MPC 会话，退出或失效不能保证保载。该流程仅验证固定已知目标的 MuJoCo 仿真。

## 状态记录

每次运行输出 results/parking-*/parking.json。initial_arm 为启动时实测六关节角。approach 每行记录底盘 x、y、剩余距离、指令 vx、vy、yaw 角速度、实测 Pitch 和六关节角。grasp_trace 每行记录阶段、样本编号、TCP xyz、Pitch、TCP 位置与姿态误差、物体中心 xyz、双指接触、地面接触。位置单位 m，角度单位 rad。

启动采用 Deploy 的六关节零位。抓取客户端在行走策略激活后平滑进入工作构型 [0, 1.776, -0.587, 0, -1.10, 0] rad。该解按机身高度 0.33 m、Pitch 0 rad、水平 TCP 近似求得，对照 Deploy 的 initial_ee_pose 验证安装座系 XY 与世界高度 (0.450, 0, 0.578) m，允许 20 mm 误差。working_pose 保存实测结果。进入停车接近后 WALK MPC 主动伸臂。行走 policy 的输入只有平面速度和转向，负 Pitch 表示仰头。实时仿真默认启用[行走调平](walk_level.md)，站稳后由姿态控制器接收主动 Pitch 目标。
