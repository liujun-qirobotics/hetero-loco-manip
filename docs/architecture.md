# Go2 + Piper 分层全身协调控制

## 实现边界

Phase 1 已完成名义控制基线清理。Phase 2 已实现[独立控制入口、接口和交接测试](control.md)。历史版本为 Git 提交 `020ffc3`。保留 ROS 2 Humble、C++17、MuJoCo、OCS2 SQP、Go2 ONNX 策略和 Piper 速度积分伺服。运行与回归命令见 [README](../README.md)。不再维护在线 GP、异构残差预测、异常概率混合和论文对照实验。

当前 [仿真主循环](../src/hetero_sim/src/phase_one.cpp) 以 500 Hz 执行物理与伺服，以 50 Hz 更新策略与移动 MPC。当前运动学来自 MJCF，站立控制采用足端支撑与机械臂阻尼最小二乘。现有 pick_three 为独立仿真实验，无法替代 QiNav 联调验收。下文描述目标系统。

## 控制权和接口

| 场景 | 控制链路 | 运动权限 |
|---|---|---|
| 远距离导航和携物运输 | QiNav → 指令仲裁 → Go2 Policy | 绕过 MPC，保留限幅、超时和急停。Piper 保持运输关节角，末端相对 link0 固定 |
| 观察区对齐、移动伸臂 | Skill Manager → 仲裁 → WALK MPC | 优化平面速度、偏航速度和臂速。行走中禁止主动低头 |
| 停车交接 | 仲裁器制动、检查实测速度与四足接触、重新验证可达性 | 单一腿部指令源，未站稳不开放 Pitch |
| 预抓、下降、抬升、放置 | Skill Manager → 仲裁 → STANCE MPC | 底盘平面指令为零，联合优化机身目标 Pitch 和臂速 |
| 恢复运输 | STANCE MPC → 中立姿态确认 → 行走策略 | 确认回正与收臂后释放技能控制权 |

控制权优先级由高到低为安全保护、人工接管、有效技能会话、导航、默认保持。停车指令本身不能授权低头。取消、失联、超时和求解失败应撤销运动权限，安全保持或制动，反馈失败原因。避免重复 Action Server 和多个腿部命令发布者。

QiNav 与 LeggedManip_Deploy 源目录保持只读。复用接口包时使用唯一构建来源，需要改动的实现先复制至本仓库。控制核心用 C++，编译和启动用 Shell，允许复用已有视觉及技能代码。

| 外部接口 | 保留语义 |
|---|---|
| /cmd_vel | geometry_msgs/Twist 的 linear.x、linear.y、angular.z，机身系 |
| /skills/approach_object | object_id、object_position、target_yaw，移动至观察区域或对齐桶 |
| /skills/grasp_object | object_id、object_position，结合腕部 GG-CNN 锁定抓取位姿 |
| /skills/place_object | object_id，依赖已抓物体及放置目标上下文 |
| /skills/move_end_effector | target_pose、duration_sec，四元数 wxyz |

复用 Deploy 的 wbc/skill_session、wbc/input/manual、wbc/task_target、wbc/robot_state、wbc/status、wbc/joint_command 等接口。TaskTarget 的末端 XY 相对 link0、Z 在世界系。适配层明确姿态参考系、时间戳及 TCP 标定，避免重复补偿。地图目标通过定位和实测机身姿态转换到统一操作坐标系。状态反馈区分指令已采用、实际到位和物体抓放成功。

内部任务随技能会话传递关键位姿、参考系、允许自由度、速度上限、路径约束和到位容差。Skill Manager 管理视觉、阶段、夹爪及取消，不逐周期指定接近速度或伸臂进度。MPC 在关键位姿之间自主规划运动。

## 运动模型和停车选择

[当前状态定义](../src/hetero_sim/src/model_types.hpp) 按世界系 XYZ、yaw、pitch、roll、六个臂关节角排列。保持该顺序以避免姿态维度错位。当前 [求解器](../src/hetero_sim/src/paper_solver.cpp) 输入为三维机身速度和六维臂速，预测 50 步，每步 20 ms。开启平滑时额外记忆上一拍三维机身速度。

Phase 3 已将输入统一为 `[vx, vy, wz, pitch_target, dq1…dq6]`。Pitch 直接优化目标角度，站立模型反映实际响应和安装座位移。WALK 禁用主动 Pitch，STANCE 固定前三维为零。共用优化框架，通过模式切换动力学、代价和约束。历史命令与物理状态分别管理，交接时重置不兼容的热启动。[Phase 3A](kinematics.md) 已接入 Pinocchio 并验证安装变换、关节顺序和 TCP。

代价涵盖末端位置与姿态、停车区域、臂舒适姿态、底盘运动、Pitch、输入大小与变化率、终端误差。约束覆盖关节角与速度、底盘加速度、俯仰范围与速率、地面、自碰撞、局部障碍物和操作方向。局部接管后仍需环境感知和安全制动。

视觉锁定后采样底盘 x、y、yaw。对每个候选联合搜索站立 Pitch 和臂姿，验证预抓、下降、抓取、抬升的连续可达性和碰撞余量。按移动距离、转向、关节余量、可操作性、Pitch 与安全距离排序。输出可行区域、推荐停车位姿和求解初值。WALK MPC 自主选择接近速度，停车后以实测位姿重新校验。不可达则先微调或请求重新定位，无可行解时返回失败。

## 任务流与验收

每个物体沿用 QiNav 的 GoToGoal → ApproachObject → GraspObject → GoToGoal → ApproachObject（桶）→ PlaceObject。抓取内部按观察、锁定、可达性检查、移动伸臂、停车复检、预抓、垂直下降、实测到位、闭爪确认、抬升、回正收臂执行。放置后验证物体实际落点。

| 阶段 | 工作与通过条件 |
|---|---|
| **1 已完成** | 清理学习依赖，重新构建，运行 CTest、行走站立交接及六圈名义回归 |
| **2 已完成** | 统一状态与关节指令，独立验证 Policy、站立与臂伺服，测试交接、超时、取消和手柄接管 |
| **3A 已完成** | 统一世界、机身、安装座和 TCP 坐标，验证 Pinocchio 正运动学与雅可比 |
| **3B 已完成** | [10 维 WALK 与 STANCE 动力学](dynamics.md)、解析导数与命令适配 |
| **3C 已完成** | 末端位姿、姿态偏好、动作平滑、输入和关节制动约束 |
| **3D 已完成** | 双模式求解、热启动、技能会话与在线反馈 |
| **3E 已完成** | [平地移动伸臂、站立低头与抬升闭环验证](mpc.md) |
| [4 可达性停车](parking.md)（已实现） | 验证多高度目标、过近过远、碰撞与不可达分支，检查停车后完整抓取路径 |
| [5 已知目标](grasp.md)（已实现） | 平地完成移动伸臂、停车复检、协同低头、抓取与抬升，验证物体实际离地 |
| [6 技能与视觉](skills.md)（单物体平地验证） | 接入四个 Action、GG-CNN、夹爪与关键位姿，验证取消、视觉失败和误抓处理 |
| [7 QiNav 联调](transport.md) | [四终端原生导航、定位和 workflow_bt](qinav.md) 已 完成单目标导航、抓取、运输、投放，检查运输不掉落 |
| 8 住宅验收 | 连续抓放苹果、香蕉、易拉罐，逐个核验落桶、碰撞和任务结果 |

## Phase 1 回归记录

平地六圈，名义输入平滑权重 0.01。清理前参考来自本机 six-laps-sTbx9LnI 的 nominal.csv。按每圈 250 帧统计，含第一圈起点。逐圈平均三维误差为 15.557、10.986、12.166、13.057、12.001、12.327 mm。含预热共 1550 帧，除耗时外所有保留 CSV 字段逐帧一致。最大预测约束违反量为 0，最大离散动力学缺陷为 7.424×10⁻⁷。

[回归检查](../scripts/check_nominal.py) 暂以各圈均值相对原基线劣化不超过 0.5 mm 作为代码回归容差，约束和动力学缺陷上限为 1e-5。该容差用于检测实现漂移。最终验收以实际抓取、运输和投放为准，不要求每圈低于 10 mm。
