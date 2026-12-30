# Phase 3A · 运动学与坐标系

## 启动和显示

执行 `./scripts/run_control.sh --ros-args -p viewer:=true`。平地复用 Deploy 的天空、棋盘格、头灯、方向主光和补光。保留原 ground 几何体、接触参数及 2 ms 步长。窗口启动后先预热 1 秒，保持 Deploy 的仿真站姿，每腿 [0, 0.67, -1.3] rad，Piper 六关节为零。首次收到有效运动命令后用 0.5 秒混合至行走策略。请持续发布指令。关节 2、3 的零位位于边界，积分器允许从边界向内移动，避免零速时跳入安全余量。

Deploy 启动站姿来自 simulator 对应的 legged_mujoco_bridge/src/main.cpp。进入其 RL WBC 后的 [0.45, 0, 0.578] 是另一个任务参考，不能当成启动世界坐标。live_sim 使用本项目的臂伺服和行走策略，激活后不会自动执行该抓取参考。固定实验程序 phase_one 仍使用各自的初始姿态。

## 约定

[运动学接口](../src/hetero_sim/src/paper_kinematics.hpp) 和 [实现](../src/hetero_sim/src/kinematics.cpp) 使用本机 ROS 2 Humble 的 Pinocchio。直接从编译后的 MuJoCo 模型建立六转动关节运动链，复用关节锚点、轴、零点、限位、固定变换和站点偏移。无需单独维护 URDF。模型仅计算基座与机械臂运动学，未包含四腿动力学或碰撞几何。每个求解器副本有独立的 Pinocchio Data，同一实例不并行调用。

| 名称 | 坐标约定 |
|---|---|
| world | MuJoCo 仿真世界，米、弧度，非 QiNav map |
| base_link | 机身。状态为世界 XYZ、yaw、pitch、roll、joint1…6。旋转顺序 Rz Ry Rx |
| link0 | MJCF 中的 Piper 安装座，默认相对机身 [0,0,0.07] m |
| grasp_tcp | link6 经 end_effector 固定变换后的站点，含站点偏移。与夹爪接触中心需分别标定 |
| sim/tcp_pose | 50 Hz geometry_msgs/PoseStamped，world 系，姿态按 ROS 命名字段赋值 |
| PoseJac | 6×12，前三行世界系 TCP 线速度，后三行世界系角速度，对应 12 维状态的时间导数 |

worldBase、worldLink0 和 evaluate 返回局部到世界的刚体变换。toDeployPosition 保留 link0 局部 XY 与世界高度，fromDeployPosition 利用完整安装座旋转矩阵反解局部 Z。安装座 Z 轴近水平时拒绝逆转换。仅转换位置，未假定旧策略四元数的参考系。

## 验证和已知差异

```bash
./scripts/build.sh
source install/setup.bash
ctest --test-dir build/hetero_sim -V -R paper_model
./scripts/check_control.sh
./scripts/check_nominal.sh
# 单独检查 Pinocchio 在历史九维求解器中的表现
./scripts/run_experiment.sh helix --ros-args --params-file docs/baselines/nominal.yaml -p pinocchio_fk:=true
```

随机状态测试覆盖零偏移和安装座前后各 0.15 m，共 90 组。与 mj_forward 比较位置和姿态，使用 mj_jacSite 对照全部 12 列，将 MuJoCo 自由关节的局部角速度转换到 ZYX 欧拉角速率对应的列，并做中心差分和混合位置往返校验。

Pinocchio 为新运动学接口及 live_sim 默认实现。历史九维 OCS2 螺旋与外扰入口默认保留 LegacyHelix 的计算顺序。切到 Pinocchio 后，六圈均误差依次为 15.557、11.015、12.470、14.989、14.195、13.136 mm。第 4 至 6 圈超出原回归容差。两种实现的单点位姿和雅可比差异在浮点精度附近，闭环差异原因尚未确定。原六圈基线与容差均保持不变。后续 10 维求解器需独立验证闭环表现。
