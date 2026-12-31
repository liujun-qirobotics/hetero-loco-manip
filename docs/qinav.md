# 住宅单目标与三目标抓取投放

在本项目根目录运行一次 `./scripts/build.sh`。依赖 ROS 2 Humble、已安装的 Livox 消息包、已构建的 QiNav 和 Deploy 的 GG-CNN 环境。路径可通过 LIVOX_INSTALL、QINAV_WS、DEPLOY_ROOT 和 GGCNN_PYTHON 指定。仿真和 RViz 需要图形环境。不要同时启动 Deploy、实体驱动、其他速度发布器或真值定位脚本。

四个 Bash 终端均先执行以下命令。选择一个没有其他机器人使用的 ROS 域。

```bash
cd /home/ub/wbc/quadarm-wbc
export ROS_DOMAIN_ID=120
source scripts/setup_sim_env.sh
```

## 1　仿真和技能

```bash
./scripts/run_mujoco.sh --controller guide --no-gamepad
```

自动启动仿真、停车规划、技能和腕部视觉，日志位于终端打印的 log/home-*/。等窗口出现，机器人站稳后再启动导航。第一条运动命令会激活控制，无需手柄切换。可用 --headless 关闭主窗口，腕部相机仍需 OpenGL。

### MuJoCo 视角控制

点击仿真窗口使其获得焦点，标题栏显示当前视角和墙体状态。操作与 Deploy 一致。

| 按键或鼠标 | 效果 |
|---|---|
| F1 | 自由视角，保留切换时的镜头位置，停止跟随 |
| F2 / F3 | 从机器人前方回看 / 从后方追踪，重置旋转偏移、距离和俯角 |
| 左键拖动 / 方向键 | 旋转视角，跟随模式下保留相对机器人朝向的偏移 |
| 右键拖动 | 平移并自动切换到自由视角 |
| Shift + 左键或右键拖动 | 使用 MuJoCo 的水平旋转或水平平移 |
| 滚轮 / 中键上下拖动 | 缩放 |
| H | 切换完整墙和低墙，只影响观察窗口，不改变碰撞、雷达或腕部相机 |

默认使用 chase，距离 2.8 m，俯角 24°。可在终端 1 替换启动命令，模式支持 free、follow（前方回看）、chase。

```bash
./scripts/run_mujoco.sh -p viewport.mode:=follow -p viewport.distance:=2.2 -p viewport.elevation:=-18.0
```

## 2　QiNav 导航与点云定位

```bash
ros2 launch nav2d_core navigation_stack.launch.py \
  robot_type:=unitree_go2 use_sim_time:=false max_speed:=0.25 \
  map_yaml:="$MAPS_DIR/f1_mujoco.yaml" map_pcd:="$MAPS_DIR/f1_mujoco.pcd"
```

等待导航服务激活和定位节点提示 Waiting for initial pose。仿真发布 /livox/lidar 和 /livox/imu，QiNav 的 Super LIO、点云匹配与融合节点负责定位。使用墙钟时间，禁用实体 Livox 驱动。

## 3　RViz 与初始位姿

```bash
rviz2 -d "$MAPS_DIR/home.rviz"
```

用 2D Pose Estimate 在地图 (−0.55, 0) 处向正 X 方向拖动。也可用终端 4 的命令代替鼠标初始化。检查点云与地图是否重合。

## 4　初始化与下发任务

仅在新场景、机器人尚未移动且未手工给定初始位姿时执行一次。

```bash
ros2 run nav_server publish_initial_pose -0.55 0 0 0 0 0
ros2 action info /navigate_to_pose
ros2 action list | grep /skills/
```

确认终端 2 打印 localize success，导航 Action 有一个服务端且可见四个技能，再执行以下任务。

```bash
ros2 run nav_server workflow_bt --ros-args \
  -p workflow_file:="$PWD/docs/examples/home_apple.json" \
  -p backend:=2d -p task_id:=home_pick_test -p goto_settle_sec:=1.0
```

[任务文件](examples/home_apple.json) 依次导航、对齐苹果 Apple_01、抓取、返桶、对齐垃圾桶和投放。GoToGoal 满足提前交接条件时会主动取消导航，须结合工作流结果查看。请在收臂后检查物体位置。

```bash
ros2 topic echo --once /wbc/control_state --field payload_xyz
```

物体应位于桶心 (0.90, 2.18) 水平半径 0.145 m 内，高度在 0.06 至 0.25 m 之间。工作流结束不会重置物体。重跑前按 4、3、2、1 的顺序退出并等待各进程结束，然后重新启动和定位。

## 三目标工作流

新开住宅仿真并按前述步骤完成定位。终端 4 只运行以下工作流，不要先运行单苹果任务。

```bash
ros2 run nav_server workflow_bt --ros-args \
  -p workflow_file:="$PWD/docs/examples/home_three_objects.json" \
  -p backend:=2d -p task_id:=home_three_objects -p goto_settle_sec:=1.0
```

[三目标任务](examples/home_three_objects.json) 采用 Deploy 的物体导航点，沿用本项目苹果测试的返桶位置和 0.22 m 导航交接距离。依次抓取 Apple_01、Banana_01 和 Can_01，每件单独送入 TrashBin_01。任一动作失败时停止序列。检查本轮 log/home-*/skills.log 是否依次包含三条 verified inside bin。每次验证的是该次投放后的落点。

技能通过 /sim/payload_target 选择测量对象，等待 /wbc/control_state 的 payload_id 确认。位置来自物体刚体原点，双指和地面接触汇总该刚体全部碰撞体。夹持、抬升和落桶判断只读取当前目标。香蕉使用腕部视觉估计的夹爪方向和 10 mm 下探量（TCP 目标离地至少 28 mm），苹果为 26 mm，易拉罐默认 50 mm。三目标闭环待手动验收。

### 香蕉观察与抓取停车

香蕉观察时以地图目标为基准，规划水平距离 51.5 cm，实测小于 50.5 cm 时停止任务。腕部观察统一限制 TCP 相对基座前伸不超过 41.4 cm，保留高度和俯视角。识别后先原地检查抓取路径。仅当返回 no_feasible_path 时，收臂回正，依据视觉点再规划一次，允许最多 15 cm 的目标位移，站稳复检通过才闭爪抓取。最终抓取距离可以小于观察距离。skills.log 中 observation_range_m 为相对地图目标的观察距离，grasp_range_m 为调整后相对视觉点的距离。

重停后先恢复向下观察的腕部姿态，继续使用第一次获得的世界坐标抓取点。香蕉预抓和下降各用 240 个反馈周期插值。检查 skills.log 的 tracking 行可对比实际 TCP 高度、位置误差和最大关节跟踪偏差。

住宅三物体场景下，非预期触地或站立时手指离地不足 2 mm 会锁定控制，终止本次任务。仿真保持运行，simulation.log 的 Ground protection 行给出刚体、几何体、距离和仿真时间。请先检查接触原因，再重新启动场景进行测试。

## 识别结果

仓库根目录 ggcnn_results 是 log/vision/ggcnn_results 的相对软链接。启动视觉节点时创建存储目录。复用 Deploy 的 GraspImages，每个获得图像的识别请求结束时保存一组代表帧，优先选择识别进度最高的最新帧。所有类别合计滚动保留最近 10 组。每组含 rgb.png、yolo26_seg.png、ggcnn.png 和 candidate.json。可用 skills.log 的 vision request 和 candidate.json 的 request_id 对应。无图像时没有归档，检查 vision.log。代表帧可能与控制器接受的帧不同。

## 边界和排查

- GoToGoal 使用 QiNav 自带的 approach_handoff_m。当前半径 0.22 m，另有原生路径剩余距离、航向误差和取消确认检查。日志中的 Nav2 stopped for fine alignment 表示成功交接。单独看到 Goal canceled 不能判断是否成功。
- 地图、RViz 配置和 [雷达模拟代码](../src/hetero_sim/src/navigation.hpp) 从 Deploy 复制后在本项目适配。32 × 360 束按 10 Hz 分扇区采样住宅静态几何，IMU 为 500 Hz。仿真预览点云为 /navigation/points。导航没有使用 /sim/base_pose 生成 TF，近场操作仍使用仿真机器人状态和腕部视觉，地图与场景按既有平面坐标约定对齐。
- 旧的 check_skills.sh home 是使用真值定位和脚本调度的独立回归。不要与本流程同时启动。原生工作流从 JSON 加载，脚本不会向 QiNav 仓库写入任务文件。
- 如果导航 Action 服务端为 0，请先确认上一轮组件容器已退出。新终端需要加载相同 ROS 域和接口包。不要在移动过程中重复发送初始位姿。

## 历史蓝色圆柱场景通过记录

以下为旧场景数据，复现时在终端 1 使用 --blue-can，在终端 4 改用 home_can.json。

四进程入口使用 ROS 域 120，RViz 加载 home.rviz，初始位姿由 publish_initial_pose 下发。工作流耗时约 71 s，两个导航点分别在航向误差 2.0° 和 17.8° 时由 QiNav 确认交接。视觉估计圆柱中心为 (0.7998, −0.0025, 0.0500) m。从抓取后首次进入 WALK 到桶前再次进入 STANCE 前共 1394 个状态样本，全程双指接触且未触地，中心最低 0.254 m。workflow_bt 输出 Workflow behaviour tree finished，退出码 0。约 10 s 后中心位于 (0.8308, 2.1208, 0.1042) m，水平距桶心约 91 mm。

本机日志位于 log/home-wPpZLBcg/。control.log 的列依次为整秒时间、模式、控制权、双指接触、触地和物体中心 XYZ。导航、RViz、工作流和状态采样日志由本次联调额外保存。日常启动脚本只自动保存仿真、视觉、停车和技能日志。

这是单次功能联调。之前使用默认速度和较小交接半径时曾发生越过交接点、导航反复调整。未调整携物控制。退出时本机有一次 QiNav 组件容器未及时响应 Ctrl+C，ROS launch 等待约 15 秒后强制结束该容器。请等退出完成再复用同一 ROS 域。
