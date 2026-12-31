# Phase 4 抓取可达性与停车规划

Guide 的俯仰控制见 [Guide 说明](guide.md)，轨迹接口见 [预测模型](dynamics.md)。下文的原始范围适用于 RL 对照。
从已知世界系抓取位姿出发，先选停车点，再让 WALK MPC 同时接近停车点和中间 TCP 目标。站稳后重新求解整段抓取路径。此阶段到复检结束，夹爪保持张开。

## 运行

```bash
./scripts/build.sh
source install/setup.bash
ctest --test-dir build/hetero_sim -R parking --output-on-failure
./scripts/check_parking.sh --viewer
```

无界面运行去掉 `--viewer`。测试使用独立 ROS 域和命名空间。结果写入 `results/parking-*/parking.json`。单独联调时，可在两个终端分别启动 `scripts/run_control.sh` 和 `scripts/run_parking.sh`。修改了 MpcGoal 消息，已有客户端需重新构建并重新加载环境。

## 接口和接管

[PlanParking](../src/whole_body_interfaces/srv/PlanParking.srv) 服务名为 `wbc/plan_parking`，只计算方案，不申请控制权。目标为 world 系 grasp_tcp 位姿，单位 m，单位四元数顺序 wxyz。预抓和抬升高度分别相对抓取点沿世界 +Z 给出，范围 (0, 0.4] m。示例见 [闭环客户端](../scripts/check_parking.py)。

1. 传入目标并将 verify_only 置为 false。规划器读取当前位置、航向和臂姿，以站立高度 0.33 m、横滚为零估计停车状态。region 每三个数是一组可行 x、y、yaw，按代价升序排列。首组为 parking。
2. 客户端申请 skill 会话，零速启动行走策略并等待稳定。将 parking 和 approach 位姿填入 WALK 的 MpcGoal，启用 park。MPC 跟踪底盘停车位姿，六关节保持进入停车 MPC 时的实测构型，每关节限速 0.25 rad/s。兼容字段 approach_position 和 approach_orientation_wxyz 不参与停车代价。合成平移速度上限 0.18 m/s，侧向 0.10 m/s，转向 0.25 rad/s。前向、侧向及偏航变化率上限分别为 0.30 m/s²、0.25 m/s²、0.60 rad/s²。每 20 ms 按实测水平距离 d（米）更新预测窗的内接十二边形速度约束。5 cm 内限速为 1.2d，外侧为 min(0.18, √(0.0036+0.144(d−0.05)))。若上拍指令无法一步降至上限，则临时放宽到允许按最大变化率制动。应从低速进入。普通目标保持 park=false。
3. 客户端在距目标小于 30 mm、实测三维线速度低于 0.06 m/s 且住宅任务航向误差小于 5° 后发送零速，再请求 STANCE。四足支撑且低速连续 12 个反馈周期后，以相同目标请求 verify_only=true。服务冻结实测底盘位置、航向、高度与横滚，重新搜索期望 Pitch 和臂姿。只允许复检成功后使用新解。住宅抓取首次停车复检返回 no_feasible_path 时，重新查询一次停车区域。在距实测位置 4–10 cm、相对当前航向差不超过 5° 且与上次目标相距至少 1 cm 的候选中取评分最优者。重停后再次复检，无候选或再次失败则退出。其他故障不重试。skills.log 记录制动前后位姿，parking.log 统计各俯仰候选因逆解或限位、关节跳变和碰撞被拒绝的次数。
4. 响应中的 pre_arm、grasp_arm、lift_arm 为关节初值。max_position_error 和 max_angle_error 为离散逆解节点的最大误差。复检不执行低头、闭爪或负载抬升。

## 搜索与边界

[规划器](../src/hetero_sim/src/parking.cpp) 检查当前位置以及目标周围 0.30 至 0.65 m 的 11 个距离、5 个方位和 3 个朝向，限制局部移动不超过 0.85 m、转向不超过 1.3 rad。住宅抓取指定目标航向时，沿该航向增加 42–46 cm、间隔 1 cm 的正面候选，优先让物体处于基座正前方 43 cm。考虑到提前制动，预期实际距离约 45 cm，具体见 skills.log 中的 planned_range_m 和 parked_range_m。站稳复检仍只使用实测位姿。每个候选尝试固定 Pitch 0、±0.065、±0.13 rad，Guide 另含 ±0.19 rad。Pinocchio 雅可比阻尼逆解沿预抓、下降和抬升按最多 1 cm 间隔连续求解，位置和姿态容差为 1 mm、0.008 rad，关节限位余量至少 0.035 rad，相邻节点单关节变化不超过 0.20 rad。评分综合移动、转向、Pitch、关节余量、加权雅可比最小奇异值和碰撞间隙。

MuJoCo 副本按固定腿姿、张开夹爪检查插值过渡及抓取路径。对臂部启用 20 mm 探测余量，拒绝检测距离小于 4 mm 的相关接触。忽略腿与平地支撑及非臂部机器人内部接触。clearance 上限 20 mm。默认服务使用空旷棋盘场景，障碍测试用独立 XML。场景未同步动态物体，直线插值无法保证实际 WALK 轨迹避障。离散搜索失败仅表示当前采样和逆解初值下未找到方案。
