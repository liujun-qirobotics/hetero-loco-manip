# Phase 4 抓取可达性与停车规划

Guide 的俯仰范围及轨迹接口见 [D4 联调说明](d4.md)。下文的原始范围适用于 RL 对照。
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
2. 客户端申请 skill 会话，零速启动行走策略并等待稳定。将 parking 和 approach 位姿填入 WALK 的 MpcGoal，启用 park。MPC 同时优化底盘和机械臂。当前接近速度上限为前后 0.27 m/s、侧向 0.15 m/s 和转向 0.50 rad/s。应从低速进入。普通目标保持 park=false。
3. 测试客户端在距目标小于 45 mm 且线速度低于 0.18 m/s 后发送零速，再请求 STANCE。四足支撑且低速连续 12 个反馈周期后，以相同目标请求 verify_only=true。服务冻结实测底盘位置、航向、高度与横滚，重新搜索期望 Pitch 和臂姿。只允许复检成功后使用新解。失败则停止推进，交由上层重新定位或重新规划。
4. 响应中的 pre_arm、grasp_arm、lift_arm 为关节初值。max_position_error 和 max_angle_error 为离散逆解节点的最大误差。复检不执行低头、闭爪或负载抬升。

## 搜索与边界

[规划器](../src/hetero_sim/src/parking.cpp) 检查当前位置以及目标周围 0.30 至 0.65 m 的 11 个距离、5 个方位和 3 个朝向，限制局部移动不超过 0.85 m、转向不超过 1.3 rad。每个候选尝试固定 Pitch 0、±0.065、±0.13 rad。Pinocchio 雅可比阻尼逆解沿预抓、下降和抬升按最多 1 cm 间隔连续求解，位置和姿态容差为 1 mm、0.008 rad，关节限位余量至少 0.035 rad，相邻节点单关节变化不超过 0.20 rad。评分综合移动、转向、Pitch、关节余量、加权雅可比最小奇异值和碰撞间隙。

MuJoCo 副本按固定腿姿、张开夹爪检查插值过渡及抓取路径。对臂部启用 20 mm 探测余量，拒绝检测距离小于 4 mm 的相关接触。忽略腿与平地支撑及非臂部机器人内部接触。clearance 上限 20 mm。默认服务使用空旷棋盘场景，障碍测试用独立 XML。场景未同步动态物体，直线插值无法保证实际 WALK 轨迹避障。离散搜索失败仅表示当前采样和逆解初值下未找到方案。
