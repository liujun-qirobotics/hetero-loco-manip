# D3-5 Guide 与上层控制接口

实时入口在启动时读取只读参数 controller。住宅入口 run_mujoco.sh 默认 guide，底层 run_control.sh 和历史回归脚本保留 rl 默认值。切换时请先退出上一轮。两个后端共用机器人模型、手柄、Piper、夹爪、控制仲裁和最后的电机力矩限幅。

```bash
cd /home/ub/wbc/hetero-loco-manip
export ROS_DOMAIN_ID=120
source scripts/setup_sim_env.sh
./scripts/run_mujoco.sh --teleop-only --controller guide
```

启动后为 fixed_stand。先回中摇杆，再按 LB + Y。四足接触后经过 0.45 s 平滑切换到 balance_stand，再展开机械臂。等待约 4 秒后用 LT + 右摇杆前后、左右伸臂，用 LT + 十字键上下调高度。LB + A 回到固定关节保持，LB + Y 可再次进入平衡。用 F1 观察机身。--teleop-only 隔离导航和技能会话。

## 完整模式

按[住宅四终端说明](qinav.md)启动。第一条有效运动指令会自动激活 Guide，无需按 LB + Y。需要手柄接管时去掉 --no-gamepad。完整模式下，手柄主动调姿会接管并中断技能，左右键回正可退出姿态保持。--teleop-only 保持原有独立测试方式。

| 接口 | 处理方式 |
|---|---|
| /cmd_vel | 机身坐标系 x、y 速度与偏航角速度，直接进入行走控制 |
| /wbc/skill_session | 技能申请和释放控制权，会话期间屏蔽导航 |
| /wbc/input/motion | WALK 发送三维速度，STANCE 发送俯仰角，两种模式均接受臂关节速度 |
| /wbc/input/mpc_goal | 持有会话时发送末端目标，等待对应模式就绪后由名义 MPC 求解 |
| /wbc/control_state | 上层模式、控制来源、限速后的指令、实测俯仰和 MPC 状态 |
| /wbc/guide_balance | Guide 底层步态和 QP 状态 |

行走转站立时先制动收步，四足接触且低速保持 0.15 s 后进入 stance。回到行走前先回正，经过 recover 和 release。Guide 始终自行计算腿部力矩。导航和技能运动指令超时 0.30 s 后撤销。MPC 采用 Guide 的 0.33 m 高度、零行走俯仰以及 0.4、0.3 m/s 和 0.5 rad/s 限速。时间常数暂沿用名义模型，待闭环验证。

可在根目录依次单独运行以下带窗口的平地测试。每个脚本自启仿真并自动发指令，无需连接手柄或启动 QiNav。前者检查导航、技能、俯仰、接管、超时与急停，后者执行末端目标跟踪并沿用已有精度评估。

```bash
./scripts/check_control.sh --controller guide --viewer
./scripts/check_mpc.sh --controller guide --viewer
```

## 站立俯仰手测

等 WBC ready 后，松开 LT 和两个摇杆。十字键下低头、上抬头，松开保持。点左或右自动回正。先松开十字键再按 LT，可在保持机身倾角时操作机械臂。LT + 十字键上下仍然控制末端升降。退出到固定 PD 前先回正。

手柄仅在 Guide 模式通过 wbc/input/guide_pitch_key 发送按键状态，超过 0.30 s 未收到更新会请求回正。正 Pitch 表示低头，限幅 ±0.22 rad，限速 0.25 rad/s。四足稳定 0.12 s 后才接受调节。以当前足心和目标基座位姿计算 Go2 三关节逆解，预留 0.05 rad 关节余量。pitch_limit 表示目标受限，pitch_stand 表示站立调姿，leveling 表示回正中。可用 /wbc/guide_balance 的 pitch_target 与 base_rpy[1] 比较目标和实测值。

有行走指令时先撤销俯仰目标。调姿后需目标归零、实际俯仰小于 0.035 rad、俯仰角速度小于 0.12 rad/s 并稳定 0.10 s 后才允许起步。回正期间松开摇杆会取消行走。行走期间不执行主动俯仰。完整模式由技能或手柄通过仲裁申请站立，导航始终只发速度。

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
- D3-3 将实时重心、惯量和支撑力 QP 与 Guide 落足点、摆线和足端 PD 结合。离线验证覆盖两个对角支撑组合、收步和失去支撑。D3-3 行走已通过手测。尚未接入真机 SDK。
- 离线测试不启动 ROS 节点或推进物理仿真。Guide 检查腿序、接触相、落足点、摆线边界、50 万次时钟更新。后端测试检查非法参数、无策略文件的 Guide 初始化、站姿 PD 和 RL 在 150 个合成输入帧上的力矩一致性。

```bash
source install/setup.bash
ctest --test-dir build/hetero_sim -R 'guide_|locomotion_backends|coordinator|whole_body_|parking' --output-on-failure
```
