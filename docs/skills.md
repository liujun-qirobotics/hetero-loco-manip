# Phase 6 · QiNav 操作技能与腕部视觉
本页描述默认的原地抓放模式。启用 [Phase 7 运输模式](transport.md) 后，成功抬升会触发回正、收臂和导航交接，夹持保持跨越会话结束，放置前须先对齐桶口。

本阶段在空旷平地上使用一个蓝色圆柱验证本地操作。QiNav 原版 Manipulation 叶节点调用本项目的 ROS 2 Action，GG-CNN 读取 MuJoCo 腕部 RGB-D 图像。当前只在取物点放回物体。整棵导航行为树、携物移动和对桶投放属于后续联调。

## 复现

```bash
./scripts/build.sh
VIEWER=true ./scripts/check_skills.sh qinav
```

无窗口观察时去掉 VIEWER=true。相机仍使用隐藏的 GLFW 上下文，需可用的 OpenGL 显示。测试在独立的本机 ROS 域启动仿真、停车服务、视觉推理和技能服务，自动清理进程。每次在 results/skills-*/ 留下 actions.log、skills.log、sim.log、vision.log 和 parking.log。图像和候选记录位于 log/vision/ggcnn_results/，沿用原视觉程序最近十次的保留规则。

| 命令 | 检查内容 |
|---|---|
| `scripts/check_skills.sh qinav` | 只读导入 QiNav 原版 Manipulation，依次运行 ApproachObject、GraspObject、PlaceObject、MoveEndEffector |
| `scripts/check_skills.sh` | 独立 Action 客户端验证成功、无抓取上下文、无效姿态及取消 |
| `scripts/check_skills.sh no-vision` | 使用不匹配的橙色方块，要求视觉超时、禁止闭爪并拒绝放置 |
| `scripts/check_skills.sh miss` | 闭爪力上限为零，要求双指接触检查失败并拒绝放置 |
| `source install/setup.bash && python3 scripts/check_wrist_target.py` | 检查外参、请求匹配、置信度、图像时效、深度和位置过滤 |
| `source install/setup.bash && python3 src/legged_skill_interfaces/test/check_qinav_examples.py` | 对复制的四个示例做字段、序列化和结果码检查 |

默认只读使用 /home/ub/xjy/QiNav_ws 的 nav_server 源码、/home/ub/wbc/LeggedManip_Deploy 的视觉脚本和 third_party/downloads 下的 GG-CNN、YOLO 权重。可用 QINAV_WS、DEPLOY_ROOT、GGCNN_PYTHON 指定路径。视觉沿用本机 py310 环境，技能编排使用 ROS Humble Python、NumPy、SciPy 和 py_trees。Action 定义复制自 Deploy，和 QiNav 的字段一致。不要在同一 ROS 域再启动 Deploy 的同名服务。

## 手动联调

以下命令分别在同一个 ROS 域的四个终端运行。先启动仿真及停车服务，再启动感知和技能。默认地图坐标和世界坐标重合。

```bash
scripts/run_control.sh --ros-args -p grasp:=true -p blue_target:=true -p wrist:=true -p viewer:=true
scripts/run_parking.sh
scripts/run_vision.sh
scripts/run_skills.sh
```

[服务端](../scripts/skill_server.py) 使用独占技能会话和原有控制仲裁。底层动力学、求解、伺服、物理接触和相机为 C++。Action 和视觉请求在 Python 层编排。每次只接受一个活动目标。

- /skills/approach_object 使用地图 XY、相对地面的高度及航向。map_origin 为地图原点在世界系的 [x,y,yaw]，floor_z 为参考地面高度。先规划候选停车点，WALK MPC 移动伸臂，站稳后复检。目标朝向与停车方案不符时返回失败。尚未接入动态定位。
- /skills/grasp_object 需要已接近的同一对象。观察位由目标上方 34 cm、后方 4 cm 生成。锁定视觉目标后按实测停车状态再次验证可达性。双指接触并离地保持后才成功。
- /skills/place_object 需要匹配的已抓取 ID。按锁定的取物点下降、开爪、确认落地、上撤并恢复工作构型。两次 Action 间继续发送保持指令，最长等待 30 秒。超时、失联、取消或人工接管会退出技能控制，当前仿真夹爪在失去会话后无法保证保载。等待放置时不会把运动权限交给导航。
- /skills/move_end_effector 输入 [link0 系 x,y,世界 z,w,x,y,z]。姿态按相对机身四元数解释，站稳后转到世界系。duration_sec 指参考插值时间，到达后还需连续确认。

## 视觉约定与边界

[腕部相机](../src/hetero_sim/src/wrist.hpp) 以 5 Hz 发布 640×480 的 camera/wrist/rgb、depth 和 camera_info，分别采用 rgb8、32FC1 米和针孔内参，时间戳与 TCP 相同。[视觉转换](../scripts/wrist_target.py) 按 MJCF 相机外参和 TCP 的 0.789 mm 偏移把光学点转换到世界系。ggcnn/target 和 ggcnn/candidate 沿用 Deploy 的 JSON 格式。仅接受匹配请求、类别和模式的帧，图像不超过 400 ms，TCP 时间差不超过 40 ms，候选分数至少 0.3，开口不超过 80 mm。不得用物体真值替代视觉点。

蓝色圆柱直径 48 mm、高 100 mm、质量 50 g，使用原检测器的蓝色掩膜和 GG-CNN 抓取候选。根据顶面向下深入 50 mm，参数 insertion 可配置。轴对称圆柱保留停车航向。Apple_01、Banana_01 已映射标签和夹爪方向，但需各自标定深入量并实测。物体真值仅用于接触、离地和释放验收。当前场景限单个物体，尚未验证多目标身份区分。
