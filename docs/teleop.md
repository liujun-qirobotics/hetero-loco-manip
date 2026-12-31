# 住宅手柄独立测试

若需切换四足控制器，见 [Guide 与 RL 后端](guide.md)。住宅脚本默认使用 Guide。以下为 RL 对照操作，Guide 俯仰按键见上方链接。
仅用于 MuJoCo 仿真。使用 Linux Xbox 手柄接口，输入读取和按键映射复制自 Deploy 的 legged_teleop，参数见 [teleop.yaml](../src/hetero_sim/config/teleop.yaml)。首次构建使用 ./scripts/build.sh。

```bash
cd /home/ub/wbc/hetero-loco-manip
export ROS_DOMAIN_ID=120
source scripts/setup_sim_env.sh
./scripts/run_mujoco.sh --teleop-only --controller rl
```

默认采用 Go2 FixStand 的最终站姿，每条腿的髋、大腿、小腿目标依次为 0、0.8、−1.5 rad。行走附加 Pitch 补偿默认关闭，站立姿态控制保留。夹爪启动时闭合，单指目标范围 0 至 40 mm，速度 35 mm/s，完整开合单程约 1.14 s。

只启动仿真和手柄，屏蔽导航与自动操作会话。默认设备 /dev/input/js0。如需指定设备，可在最后一条命令前加 GAMEPAD_DEVICE=/dev/input/js1。未连接时自动重试，连接和模式请求见终端所列目录中的 gamepad.log，进入工作构型后 simulation.log 输出 WBC ready。

先让摇杆、扳机和按键回中。等站稳后按住 LB 再点 Y，松开并等约 4 秒。先观察静止时的机身和机械臂，再分别试直行、横移、原地转向和末端运动。F1 固定观察位置，F2 前视，F3 跟随。用 F1 观察可减少镜头跟随对晃动判断的影响。

| 操作 | 功能 |
|---|---|
| LB + Y | 进入行走控制，平滑移动到工作臂姿，再次请求会重新回到该臂姿 |
| LB + A 或 LB + X | 制动并站立保持。再次进入行走需 LB + Y。未实现趴下 |
| 左摇杆上下、左右 | 前后、横移，末端控制期间仍有效 |
| 右摇杆左右 | 转向 |
| LT + 右摇杆上下、左右 | 末端前后、左右 |
| LT + 十字键上下 | 末端升降 |
| LT + RB + 右摇杆上下、左右 | 末端 Pitch、Yaw |
| LT + RB + 十字键左右 | 末端 Roll |
| LT + X / B | 打开 / 闭合夹爪 |

LT 阈值 0.6，切换控制层时先使右摇杆和十字键回中。底盘指令上限依次为 0.6 m/s、0.4 m/s、0.6 rad/s。平移和角速度输入分别为 0.05 m/s 和 0.3 rad/s 上限。手动末端采用安装座坐标系的速度指令和 Pinocchio 阻尼微分逆解，受关节限位和速度限制，不做世界坐标稳姿或自动避碰。回中后保持关节目标，底盘速度逐渐回零。断流超过 0.3 秒由仲裁器撤销手动速度指令。夹爪保持最后一次开合状态。

完整模式默认也启动手柄。自动任务可使用 --no-gamepad，防止意外接管。默认场景为 Deploy 三物体，当前自动抓取只接入苹果，见 [四终端命令](qinav.md)。
