# D3-3 四足站立平衡与动态行走

实时入口在启动时读取只读参数 controller。省略参数默认 rl，切换时请先退出上一轮。两个后端共用机器人模型、手柄、Piper、夹爪、控制仲裁和最后的电机力矩限幅。

```bash
cd /home/ub/wbc/hetero-loco-manip
export ROS_DOMAIN_ID=120
source scripts/setup_sim_env.sh
./scripts/run_mujoco.sh --teleop-only --controller guide
```

启动后为 fixed_stand。先回中摇杆，再按 LB + Y。四足接触后经过 0.45 s 平滑切换到 balance_stand，再展开机械臂。等待约 4 秒后用 LT + 右摇杆前后、左右伸臂，用 LT + 十字键上下调高度。LB + A 回到固定关节保持，LB + Y 可再次进入平衡。用 F1 观察机身。Guide 仅开放手柄测试，未接入导航或自动抓放。

## 动态行走手测

看到 WBC ready 后小幅推左摇杆前进，回中等四足站稳，再分别试后退、横移和右摇杆左右转向。松开 LT 后才能用右摇杆转向。等待收步后再用 LB + A，直接切换会立即回到固定 PD。关闭 guide_balance 时无法行走。

- 前后、横移、偏航速率上限为 0.4 m/s、0.3 m/s、0.5 rad/s，分别限制加速度至 0.65 m/s²、0.5 m/s²、1.2 rad/s²。
- trot 使用 0.45 s 周期和 60% 支撑相，对角腿交替，摆线抬脚 65 mm。摇杆回中后先减速，再完成当前摆动（trot_stop），四足到位后回到 balance_stand。
- 仅针对 z=0 平地及球形足端。摆动腿不参与支撑 QP。实际接触的计划支撑腿少于两条时短暂按计划落足点分配力，持续超过 0.10 s 或收步后超过 0.10 s 未恢复四足接触会退回固定 PD。留意 wait_support 和 qp_failed。

可选的固定关节对照命令，退出前一轮后执行。

```bash
./scripts/run_mujoco.sh --teleop-only --controller guide -p guide_balance:=false
```

## 观察平衡

在另一个终端加载相同的环境和 ROS 域，执行以下命令查看某个时刻的状态。

```bash
ros2 topic echo --once /wbc/guide_balance
```

- 模式依次为 fixed_stand、balance_ramp、balance_stand。solved 为 true 且 blend 为 1 表示已完全使用 QP。wait_support 表示等待有效接触，qp_failed 表示求解异常。进入平衡要求四足接触。静态站立短暂失去单足时，QP 只给其余三足分配力，离地腿使用关节 PD。少于三足或求解失败则退回固定 PD 并暂停机械臂目标积分，四足恢复后重新渐入。
- base_xyz 和 com 是世界坐标中的基座位置和整机重心，单位 m。base_rpy 为滚转、俯仰、偏航，单位 rad。inertia_row_major 是绕当前重心、按世界轴表达的组合惯量，单位 kg·m²。
- target_fz 和 contact_fz 依次为左前、右前、左后、右后，单位 N。前者是混合与力矩限幅前的 QP 目标，后者是当前 MuJoCo 接触解，两者不保证相同。该话题按 50 Hz 发布。
- 每个物理周期按机器人子树更新质量、重心与组合惯量，排除独立自由物体。站立目标保持接管时的平面位置与偏航，高度 0.33 m，Roll、Pitch 为零。控制器用基座平动近似重心加速度，适用于慢速伸臂，未前馈补偿机械臂各连杆的相对角动量变化。QP 沿用 Guide 权重和摩擦系数 0.4，使用平地接触假设。实际电机力矩在下发前限幅，未将力矩限制写入 QP。

## RL 对照

```bash
./scripts/run_mujoco.sh --teleop-only --controller rl
```

RL 保留原 Policy、50 Hz 推理、500 Hz 关节 PD 和原有站立姿态控制。额外的 walk_level 补偿默认关闭。Guide 不加载 ONNX 模型，当前共用可执行程序仍依赖 ONNX Runtime 动态库。历史 phase_one 实验保持原有入口。

## 实现范围

- [核心算法与来源](../src/hetero_sim/guide/ORIGIN.md) 记录了 Humble 提交及修改。独立 guide_core 库只依赖 C++17，以仿真秒计时，默认周期 0.45 s，支撑比例 0.5。以 FR、FL、RR、RL 为 Guide 顺序，进入本项目时交换为 FL、FR、RL、RR。
- [仿真接口](../src/hetero_sim/src/locomotion.hpp) 采集关节和机身状态，接收限速后的机身速度和切换状态，返回本项目顺序的 12 路力矩。固定站立沿用 P0 角度 (0, 0.8, −1.5) rad，Guide 的 Kp 和 Kd 为 80、3.5。与 RL 的保持增益不同。
- D3-3 将实时重心、惯量和支撑力 QP 与 Guide 落足点、摆线和足端 PD 结合。离线验证覆盖两个对角支撑组合、收步和失去支撑。实际行走稳定性待手测。尚未接入真机 SDK。
- 离线测试不启动 ROS 节点或推进物理仿真。Guide 检查腿序、接触相、落足点、摆线边界、50 万次时钟更新。后端测试检查非法参数、无策略文件的 Guide 初始化、站姿 PD 和 RL 在 150 个合成输入帧上的力矩一致性。

```bash
ctest --test-dir build/hetero_sim -R 'guide_core|guide_balance|locomotion_backends' --output-on-failure
```
