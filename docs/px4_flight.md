# PX4 SITL 动力学飞行

## 入口

```bash
cd /home/gbc/projects/USVdaohang
bash scripts/run_px4_flight.sh
```

默认 GUI、1 倍仿真速度、600 s 参考航迹。还需要等待飞控初始化、窗口跟随就绪和最后降落，因此一次完整运行通常超过 10 分钟。完成后本入口会结束自有进程，日志与截图保留。

`bash scripts/preview_gazebo.sh` 也进入这一真实飞行流程。旧的纯真值回放已单独命名为 `scripts/replay_truth.sh`，不作为实际飞行验收证据。

其他运行形式：

```bash
bash scripts/run_px4_flight.sh --headless --speed 3
bash scripts/run_px4_flight.sh --duration 120
```

`--duration 120` 只表示短程检查，不能当作完成 600 s 课程飞行。`--speed` 改变物理仿真时钟的运行速率，不改变参考轨迹的速度、600 s 数据时间轴或电机动力学。性能不足时实际加速比可能低于设定值。

## 与之前回放的区别

| 项目 | 旧真值回放 | 当前 PX4 飞行 |
|---|---|---|
| 飞行器模型 | 去重力的派生运动学模型 | 原始 `x500`，包含重力、惯量与碰撞 |
| 位姿来源 | Python 按真值直接设置位姿 | Gazebo 根据电机产生的力和力矩积分 |
| 控制 | 无飞控 | PX4 4001 X500 空架、正常 Offboard、正常解锁 |
| 旋翼 | 静态展示 | 四个电机插件驱动四个旋翼关节 |
| 验收 | 只能验证回放几何 | 记录电机指令、实际关节转速、实际位姿、飞控状态和正常降落 |

物理世界 `simulation/worlds/urban_canyon_px4.sdf` 从课程峡谷派生，显式删除回放模型及插件，加入 PX4 原生 IMU、气压、GNSS、地磁等 Gazebo 系统。加载的是本项目复制的原始 `model://x500`，不是 `navigation_x500`。

机体没有使用 `set_pose` 或 `SetWorldPoseCmd`。启动器通过 `PX4_GZ_MODEL_NAME=navigation_px4` 把 PX4 连接到已存在的动态 X500。电机模型的 `rotorVelocitySlowdownSim=10` 是原模型的视觉旋转减速系数；因此约 750 rad/s 的电机指令对应约 75 rad/s 的实际仿真关节速度，正负号由旋向决定。高速旋转在单张截图里不能可靠判断，需结合关节转速记录。

## 控制与进程

ROS 2 Offboard 节点持续发布位置控制心跳和位置/速度/加速度前馈。世界坐标 ENU 转为 PX4 局部 NED，航向从 ENU 转为 NED。等待位置估计有效和窗口跟随后，预发送设定值至少 3 个仿真秒，再切入 Offboard、请求正常解锁；没有使用 21196 强制解锁魔数。

项目没有连接 QGroundControl 或 RC，因此使用无 RC 的 SITL 配置，并在 PX4 启动脚本完成后将 `NAV_DLL_ACT` 设置为 0。原因是空架在环境参数导入后会重新设置默认值；需要显式落实无 GCS 场景。Offboard 丢链保护保留。加速情况下，消息时间戳从最新 PX4 遥测时间戳及仿真时钟外推，以匹配 XRCE 时间基准。

GUI 自动跟随 `navigation_px4`，飞行前等待相机确认。截图在独立进程执行，避免 Gazebo 同步 RPC 持有 Python GIL 时阻断 Offboard 心跳。

每次运行创建独立 Gazebo 分区，ROS domain 为 61，ROS namespace 为 `/usv_px4`，XRCE UDP 端口为 8897。兼容此机的旧 XRCE Agent 需要正常 DDS 接口发现，因此没有启用 Humble 的 `ROS_LOCALHOST_ONLY=1`。PX4 的 MAVLink 默认只在本机工作。若 PX4 instance 1 已被其他仿真占用，入口会拒绝启动，不会连接或改写已有飞控实例。

所有自有 PX4 工作文件、数据、日志、截图均保存在 `outputs/px4/时间戳/`。退出时只清理本入口创建的进程组，不会全局 kill Gazebo 或旧项目进程。系统 ROS 和现有 PX4 编译产物作为软件依赖使用，旧项目源码不被修改。

## 证据文件

| 文件 | 内容 |
|---|---|
| `run_config.json` | 实际模式、世界、模型、速度倍率、时长、分区及端口 |
| `gazebo_truth.csv` | PosePublisher 发布的实际模型位置与姿态、仿真时间 |
| `flight.csv` | 参考航迹、实际位姿、解锁状态、导航模式、电机指令、四个旋翼实际角速度 |
| `command_ack.csv` | 飞控命令及应答结果，正常接受为 0 |
| `flight_summary.json` | 完成时长、起飞高度、实际旋翼转速、跟踪误差、降落解锁状态、碰撞检查 |
| `physical_flight.png` | 实际轨迹、高度和旋翼关节转速曲线 |
| `stored_record_check.json` | 对保存记录的独立复核 |
| `screenshots/t20`、`t120`、`t240` | GUI 原生截图，目录名为截图触发的轨迹时间阈值 |
| `px4.log`、`agent.log`、`gazebo.log`、`gui.log`、`mission.log` | 各进程日志 |

实际记录使用 Gazebo 模型原点；PX4 IMU/link 坐标原点存在约 0.24 m 固定安装偏移，直接比较参考点时可能包含这部分高度差。后续若用实际飞行轨迹生成 IMU，还应先转换到 IMU 坐标原点并处理时间同步，不能直接把模型原点二阶差分冒充传感器量测。

`outputs/px4/latest_successful.json` 指向最新完成并通过检查的任务。失败或中止的原始日志保留，不会被标记为成功。

## 已完成的完整飞行记录

`outputs/px4/20261125_183346/` 已在 GUI、3 倍物理仿真速度下完成完整 600 s 参考航线及自动降落上锁。保存了 32375 个实际模型位姿样本和 6473 条控制/电机/旋翼状态记录，实际东西方向跨度约 1955.806 m。最大模型原点高度 24.746 m，最大电机指令 941 rad/s，最大实际旋翼关节转速 94.061 rad/s；原点参考跟踪 RMSE 为 2.792 m，最大误差 5.795 m，没有进入建筑。这里的跟踪误差包含时延和模型/IMU 原点差异，不是课程 ESKF 导航误差。

已从保存的位姿和关节记录做独立复核。便于查看的副本为 `outputs/step3/px4_physical_flight.png`、`outputs/step3/px4_flight_screenshot.png`。

依赖复用来源见 `docs/px4_reuse_sources.json`：复制了大创环境中兼容的 XRCE Agent 和已构建 px4_msgs 到本项目 `.deps/`，使用同一个现有 PX4 安装；原始 X500 模型来源及许可证仍见 `simulation/models/source_manifest.json`。
