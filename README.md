# Go2 + Piper 分层控制仿真

ROS 2 Humble / C++17。第二阶段提供住宅场景下的名义 MPC 移动螺旋跟踪。第一阶段在平地完成速度策略行走、停车、四足支撑俯仰、Piper 低位预抓取和 TCP 回位。当前实验给定位置参考，机械臂姿态和夹爪闭合留给后续抓取阶段。

## 构建与运行

本机依赖为 colcon、ament_cmake、Eigen3、yaml-cpp、GLFW3、MuJoCo 3.3.7、ONNX Runtime 1.23.2。脚本默认从本机 SDK 和相邻 LeggedManip_Deploy 读取动态库；可用 MUJOCO_ROOT、ORT_ROOT 指向带 include/lib 的 SDK。项目内包含权重和模型副本。修改 SDK 路径后重新配置 CMake 缓存。

```bash
./scripts/build.sh
./scripts/run_sim.sh handoff          # 带窗口，按仿真时间播放
./scripts/run_experiment.sh handoff   # 无窗口，加速运行
./scripts/check_phase_one.sh          # 完整回归，任一失败即中止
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
- 本阶段是固定参考下的执行层实验。OCS2 对照、异构残差学习、目标感知、真实夹取及 QiNav 联动属于后续阶段。

## 本机基线

同一平地、初始配置和政策权重下，完整回归通过，可视化 handoff 也通过。收拢臂姿在 6.244 s 完成交接，实测前进 0.440 m，从开始减速到停稳前进 0.023 m。前伸臂姿经落足过渡在 7.360 s 停稳。默认 handoff 重复两次，预抓取保持段末的位置误差均为 12.37 mm，TCP 回位误差 1.61 mm，足部中心最大平面位移 5.23 mm。重复运行使用相同的确定性初始条件。

下表为交接后同一前向距离 0.47 m 下，预抓取保持段末的三维位置误差（mm）。这是固定目标实验，螺旋跟踪需要单独验收。

| 目标 TCP 高度 | pitch 0 rad | pitch 0.08 rad | pitch 0.16 rad |
|---|---:|---:|---:|
| 0.06 m | 74.90 | 45.55 | 20.65 |
| 0.10 m | 47.72 | 25.37 | 12.37 |
| 0.14 m | 30.34 | 20.32 | 0.57 |

表中六个和十厘米目标均仅在 0.16 rad 通过本阶段验收。此扫描限定了站位、臂初始姿态和接近方向，不能直接作为全工作空间边界。

## 第二阶段 · 住宅中的移动螺旋

```bash
./scripts/build.sh
./scripts/run_sim.sh helix                                  # 住宅，橙色参考、蓝色实测轨迹
./scripts/run_experiment.sh helix                           # 同一住宅，无窗口
./scripts/run_experiment.sh helix --ros-args -p scene:=flat  # 平面对照
```

住宅复用 LeggedManip_Deploy/simulator/mujoco/home.xml、home/interior.xml 和对应的网格纹理，引用项目内机器人副本。住宅是可碰撞的双卧室场景。可视化运行默认使用住宅，第一阶段的无窗口回归继续使用平地。从住宅中央通道的 x=1.5 m、y=0 m 出发，给三圈移动留出空间。检测到机体与家具接触或非脚部位落地会中止螺旋实验。

螺旋起点取稳定准备姿态的实测 TCP；随后参考完全固定在世界坐标系。半径 0.15 m，周期 5 s，沿世界负 X 方向每秒推进 0.2 m。每圈推进 1 m。第一圈作为过渡，之后两圈各取 250 个同步位置样本，分别计算误差均值、P95 和最大值。螺旋精度初级验收已通过。后续完整执行返回 0，逐圈误差仅作统计，不设逐圈 10 mm 门槛。CSV 保留过渡段和完整轨迹，可选用 `python3 scripts/plot_helix.py <实验CSV>` 生成 PNG（需要 NumPy、Matplotlib）。

名义 MPC 每 20 ms 根据当前机身朝向和 MuJoCo TCP 雅可比重新线性化，用 50 步有限时域二次优化联合计算机身纵向速度、横向速度、偏航角速度和六个臂关节速度。代价包括世界 TCP 位置误差、姿态偏离和控制代价。对实测 TCP 速度中未被上一拍命令解释的初始分量采用 35 ms 衰减预测。C++/Eigen 通过 Riccati 递推求解局部无约束二次问题，在执行首个控制量时施加速度和关节范围限制。未来各步未施加硬约束。行走过程中俯仰来自冻结策略与动力学；算法使用仿真真值反馈。

该实现是工程名义基线，使用 MJCF 运动学，未集成 OCS2 SQP、Pinocchio 或论文的在线残差学习器。CSV 的 mpc_us 是雅可比、求解和首步限幅的主机耗时，不包含策略推理和物理积分。

本机住宅同初值重复两次，第 2 圈均值/P95/最大值为 5.62/8.32/9.64 mm，第 3 圈为 5.51/9.23/10.57 mm。无障碍平面对照在相同初值下得到相同误差。该结果限于当前权重、轨迹、场景通道和仿真真值状态。

## 第三阶段 · 在线残差学习模块

```bash
./scripts/build.sh
ctest --test-dir build/hetero_sim --output-on-failure
./scripts/run_experiment.sh helix --ros-args -p residual_model:=heterogeneous
```

`residual_model` 可选 nominal（默认）、homogeneous（同质 RFF 梯度更新）、heterogeneous（污染高斯后验加权）。每个实验独立冷启动。模块每 20 ms 用上一拍实际下发的命令和下一拍实测基座位移构造有标签转移。输入为重力方向对应的姿态特征、三维底盘命令和六个臂关节角。输出为上一拍航向系中三维基座平移速度相对命令的偏差，单位 m/s。名义方案直接使用零预测。

异构模型使用种子 44、长度尺度 0.25、64 个随机 Fourier 特征。三个输出分别估计后验均值，共用特征协方差和样本权重。两分量的观测协方差比为 25，较宽分量先验为 0.1，参考噪声标准差为 0.08 m/s。这些噪声参数是本项目设定。创新按更新前的模型计算，CSV 记录残差范数、预测创新范数、异常分量后验和送入 MPC 的修正幅度。

与论文的差异包括只学习基座平移、局部 MPC 在上一命令处查询预测、对预测协方差和异常后验进行标量衰减，以及沿预测窗口以 80 ms 尺度衰减外推修正。此实现尚未包含完整六维基座模型、候选轨迹上的特征重算、保守动力学/安全臂姿代价混合或 OCS2。把单次查询的偏差沿整秒持续外推曾使两种学习控制器的螺旋均值恶化到约 32–35 mm，因此两个学习对照共享同一套有限外推尺度。

### 当前验证记录

- CTest 验证固定偏差学习、单次大离群值抑制、正常样本恢复；同质模型在相同离群输入下产生明显参数偏移。
- 同一住宅起点和三圈螺旋的集成冒烟测试，第 2/3 圈的均值分别为：nominal 5.62/5.51 mm，homogeneous 5.14/5.15 mm，heterogeneous 5.54/5.37 mm。此单工况中同质方案均值最低。异构模型第 2 圈 P95 为 10.54 mm，高于名义的 8.32 mm。
- 后续验收应保留三种方案相同的轨迹、扰动与初始条件；优先补齐固定末端目标下多方向外力、安装位置变化、预测误差与恢复时间对照，报告失败工况和实现差异。按任务优先级，完成上述实验后再推进住宅三目标实际抓放流程。

## 论文工况初级验收与住宅抓放

`./scripts/check_paper_experiments.sh` 顺序执行 12 个独立实验。标准输出给出 results/ 下的目录，包含各工况的原始 CSV、日志和退出码；任一工况失败，整套脚本返回 2。`python3 scripts/summarize_paper.py <实验目录>` 汇总完整运行，保留中止工况。外扰单项入口为 `./scripts/run_experiment.sh disturbance --ros-args -p residual_model:=heterogeneous`。安装偏移参数为 `mount_x_m`，单位米。参见 [初级验收结果](docs/initial-validation.md)。

`./scripts/run_sim.sh pick_three` 在住宅中运行单次连续的三物体桌面抓放，`./scripts/run_experiment.sh pick_three` 为无窗口版本。机器人行走后停稳，以足部锚点保持站姿；机械臂使用位置与腕部朝向闭环，依次对苹果、香蕉和罐子预抓取、下降、闭爪、抬起、平移、放下、开爪和退出。夹爪直接驱动两根滑动关节，物体各有自由关节。每件物体必须通过双侧夹指接触、至少 7 cm 抬升，以及放置后支撑面接触、脱离夹指、落点和速度检查。CSV 记录工件编号（从 0 起）、阶段、物体世界坐标与双侧接触；开始夹取前目标编号尚未用于闭环。

实验复用原模型、物体网格、纹理和碰撞形状，在中央通道设置高 24 cm 的工作台，三个目标按已知工位布置。使用 MuJoCo 物体真值生成参考位置；这是单站连续物理抓放，尚未接入 QiNav 的跨房间导航、视觉识别或地面垃圾拾取。站立支撑的重力前馈使用机器人子树质量，可用于含可动门和自由物体的住宅场景。

正式复现的第一阶段接口、转移时序和公式映射见[论文模型约定](docs/paper-model-contract.md)。

[OCS2 名义模型模块、构建与核验](docs/nominal-modules.md)
[异构残差公式核查与 Go2 观测预览](docs/heterogeneous-modules.md)
运行 `./scripts/check_nominal.sh` 构建并复核住宅场景 OCS2 名义基线。脚本报告回归结果与逐圈误差。

3B-2 状态转移采集与核验运行 `./scripts/check_nominal.sh --record`，详见[字段说明](docs/heterogeneous-modules.md)。

3B-3 平地标定和住宅留出验证运行 `./scripts/check_scales.sh`，详见[统计及参数说明](docs/heterogeneous-modules.md)。

3C-1 六维高斯过程的合成测试和住宅记录核验已并入 `./scripts/check_nominal.sh --record`，见[公式与接口](docs/heterogeneous-modules.md)。

3C-3 递归学习回放随 `./scripts/check_nominal.sh --record` 运行，输出 recursive.csv 和 recursive_summary.csv，见[实验说明](docs/heterogeneous-modules.md)。

3C-4 离线异常响应与参数敏感性验证运行 `./scripts/check_replay.sh`，详见[试验协议与结果](docs/heterogeneous-modules.md)。

3C-5 在线旁路学习与离线一致性验证运行 `./scripts/check_nominal.sh --shadow`，见[参数与计时说明](docs/heterogeneous-modules.md)。

3D-1 每拍只读后验和观测快照已纳入 `./scripts/check_nominal.sh --shadow`，见[快照与验证说明](docs/heterogeneous-modules.md)。

3D-2 候选轨迹逐点预测验证随 `./scripts/check_nominal.sh --shadow` 运行，输出 *.rollouts.csv，见[统计口径](docs/heterogeneous-modules.md)。

3D-3 概率预测及闭式解核验随 `./scripts/check_nominal.sh --shadow` 运行，见[递推与参数说明](docs/heterogeneous-modules.md)。

3D-4 不确定性补偿系数核验随 `./scripts/check_nominal.sh --shadow` 运行，输出 *.eta.csv，见[参数及统计说明](docs/heterogeneous-modules.md)。

3D-5 多步动力学对照随 `./scripts/check_nominal.sh --shadow` 运行，输出 prediction_summary.csv，见[短窗改善与长窗退化分析](docs/heterogeneous-modules.md)。

3E-1 RFF 解析雅可比及中心差分验证随 `./scripts/check_nominal.sh --shadow` 运行，见[公式与验证范围](docs/heterogeneous-modules.md)。

3E-2 均值与认知协方差导数核验已并入 `./scripts/check_nominal.sh --shadow`，见[计算方法和验证范围](docs/heterogeneous-modules.md)。

3E-3 补偿系数导数及重根验证随 `./scripts/check_nominal.sh --shadow` 运行，见[分支约定](docs/heterogeneous-modules.md)。

3E-4 学习增强动力学雅可比验证随 `./scripts/check_nominal.sh --shadow` 运行，输出 learned_linearization.txt，见[等效流与核验说明](docs/heterogeneous-modules.md)。

3E-5 学习增强 OCS2 接入检查运行 `./scripts/check_learned_solver.sh`，见[模式选择与配对结果](docs/heterogeneous-modules.md)。

3E-6a 住宅螺旋闭环对照运行 `./scripts/check_learned_solver.sh --sweep`，见[对照结果与验收口径](docs/heterogeneous-modules.md)。

保守动力学、安全臂姿混合与两轮闭环验证见 [3E-6b 专项报告](docs/heterogeneous-modules.md#3e-6b--保守动力学与安全臂姿混合专项验证)。

## 3E-7 多步预测、在线适应与外扰

螺旋轨迹精度已通过初级验收。运行 `./scripts/check_adaptation.sh` 可在棋盘格空场重现六圈预测记录、连续及单轴外力、无外力定点共 12 场试验。固定采用名义 0.01、异构 Σ₀ 0.02。汇总脚本完成只表示数据处理成功，接触中止、恢复超时和未施加的方向单独记录。见[实验结果与统计口径](docs/adaptation.md)。

[3E-7a 未来节点输入核对与离线诊断](docs/prediction-inputs.md) 可通过 `./scripts/check_prediction_inputs.sh` 复现。

[3E-7a-2 输入尺度与多步泛化](docs/feature-scales.md) 使用 3E-7a 已有六圈数据离线重放，不修改闭环。
