# 城市峡谷无人机组合导航仿真

课程目标：IMU / GNSS / 单目视觉组合导航，验证两次 60 s GNSS 中断时视觉对惯导漂移的抑制作用。使用 Python，自主生成真值和量测。项目实际路径为 `/home/gbc/projects/USVdaohang`（Linux 区分大小写）。

## 直接运行真正的 PX4 SITL 飞行

先关闭之前的仿真窗口，在终端逐行执行：

```bash
cd /home/gbc/projects/USVdaohang
bash scripts/run_px4_flight.sh
```

`bash scripts/preview_gazebo.sh` 现在也进入上述 PX4 动力学飞行。飞机由 PX4 正常解锁并控制，四个电机驱动旋翼产生力和力矩；窗口自动跟随，等待窗口就绪后才起飞。默认原速执行 600 s 航线，随后自动降落，完整过程超过 10 分钟。结果位于 `outputs/px4/时间戳/`，包含实际位姿、电机指令、旋翼转速、命令应答和截图。

这与之前直接改位姿的回放不同；旧回放只保留在显式命名的 `scripts/replay_truth.sh` 中。飞控和动力学过程不使用该回放插件。详细运行方法、模型、依赖和证据解释见 [PX4 飞行说明](docs/px4_flight.md)。

课程自主 ESKF 在第二步量测上独立评估；PX4 自带估计器用于稳定飞行，两类结果不混同。

## 城市场景与起降平台

当前场景默认隐藏原来的悬空黄色航迹方块；它们只是调试采样点，不参与导航或飞控。城市加入了窗格建筑立面、远景街区、道路与人行道、斑马线、路灯、绿化和停放车辆。起点为绿色 **START / PAD A（起点·起飞区）**，终点为蓝色 **FINISH / PAD B（终点·降落区）**，均有 H 标识、平台边灯及中文/英文立牌。

重新生成外观资源与场景（不重算传感器数据、不改真值）：

```bash
cd /home/gbc/projects/USVdaohang
bash scripts/update_city_scene.sh
bash scripts/run_px4_flight.sh --speed 3
```

起飞及降落时镜头拉远以展示平台，巡航时靠近跟随。外观开关位于 `config/city_visuals.json`。原始主建筑碰撞范围及旧导航数据保持，外圈街区和街道设施作为装饰；详情见 [场景说明](docs/city_scene.md)。

## 最终验收入口

运行课程导航对照、20 项检查，再启动已验证的 PX4 真实动力学飞行；默认不重新生成报告：

```bash
cd /home/gbc/projects/USVdaohang
bash scripts/run_final_demo.sh --speed 3
```

仅重新生成导航结果可用 `bash scripts/run_final_demo.sh --analysis-only`。加 `--with-report` 会从已保存扩展结果生成纯文本正文。旧报告已按要求删除；新交付为 [完整报告正文](deliverables/完整报告正文.txt)、[数据表汇总](deliverables/报告数据表汇总.txt) 和 [素材说明](deliverables/交付内容说明.txt)，便于自行排版。

## 扩展实验与报告材料

当前默认组合对位置、速度和姿态分别限幅反馈。原位置反馈实验保留于 `outputs/step4_position_only/` 作为消融；`deliverables/materials/` 包含 20 个扩展场景（10 个独立种子及 10 个参数／故障扫描），每个场景保存完整量测和两种配对估计。

```bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 /usr/bin/python3 -s scripts/expanded_experiments.py
OPENBLAS_NUM_THREADS=1 /usr/bin/python3 -s scripts/report_materials.py
/usr/bin/python3 -s scripts/build_report.py
```

正文覆盖模型、编号公式、12篇代表性文献（近五年6篇）、对照实验、统计、局限、代码及复现。真实成员分工、会议和个人精读记录留待填写。

## 四步计划与当前状态

每步完成后等待用户验收和明确指令，再执行下一步。

| 步骤 | 交付与验收 | 状态 |
|---|---|---|
| 1：项目、场景与真值 | 独立目录、约 2 km / 600 s 连续航迹、数据及检查结果 | 已完成 |
| 2：传感器仿真 | IMU 50 Hz、GNSS 1 Hz、单目像素 10 Hz；噪声、中断、Allan 分析、数据说明 | 已完成 |
| 3：惯导与 GNSS/INS | 纯 INS、15 维 ESKF、同数据对照、中断漂移指标；PX4 实际动力学飞行 | 已完成 |
| 4：视觉接续与最终实验 | 米制尺度先验、视觉/惯性相对约束、连续位置反馈、失效对照与报告 | 已实现，待用户验收 |

## 第一步数据生成与可选真值回放

先关闭之前打开的旧场景窗口。在终端逐行执行（第一行切换到项目目录）：

```bash
cd /home/gbc/projects/USVdaohang
bash scripts/run_step1.sh
bash scripts/replay_truth.sh
```

生成程序检查轨迹与建筑的 2 m 膨胀边界、位置/速度/加速度微分一致性、四元数范数、有限值与端点速度，再生成输出。Gazebo 启动后自动跟随 X500，待相机确认就绪后开始回放。默认 6 倍速：600 s 航迹对应 100 s 回放仿真时间，受机器负载影响实际等待可能更长。暂停按钮同步停止回放。调试航迹采样方块默认隐藏。

这是 Python 插件驱动的运动学真值回放，尚未接入 PX4 闭环飞控或导航估计器。速度倍率只影响展示，第二步量测仍使用原始 600 s 时间轴。以原速观看可运行：

```bash
USV_REPLAY_SPEED=1 bash scripts/replay_truth.sh
```

无 GUI 加载检查：

```bash
bash scripts/replay_truth.sh -s --iterations 20
```

该命令只运行本项目的独立 Gazebo 分区，不需要启动旧配送项目或 PX4。

SDF 格式检查：

```bash
SDF_PATH="$PWD/simulation/models" gz sdf -k simulation/worlds/urban_canyon.sdf
```

PX4 原始模型中的 `gz_frame_id` 是 Gazebo 扩展字段，SDF 检查器会提示非标准字段，结尾为 `Valid.`。已验证整段 Gazebo 实际模型位姿和自动跟随，并保存了原生 GUI 截图：`outputs/step1/screenshots/t120/`、`t210/`。目录名为捕获触发阈值，实际观测时间见 `gui_verification.json`。

## 第二步运行与验收

```bash
cd /home/gbc/projects/USVdaohang
bash scripts/run_step2.sh
bash scripts/check_sensors.sh
xdg-open outputs/step2/allan.png
xdg-open outputs/step2/camera_feature_counts.png
xdg-open outputs/step2/camera_frames.png
```

生成程序需要先有第一步输出；使用四个独立随机流生成 IMU、GNSS、相机和静止实验，固定种子可重复生成。运行不需要开启 Gazebo。结果保存在 `outputs/step2/`；字段、误差方程、单位和读取示例见 [第二步数据说明](docs/step2_data.md)。独立检查使用系统 OpenCV 4.5.4 复核相机投影、畸变和保存数据；另验证时间戳、中断标志、遮挡边界和 GM 统计特性，共 5 项测试。

本次实际生成：30001 条飞行 IMU、601 个 GNSS 历元（481 个有效、120 个无效）、6001 帧单目数据和 3080791 条像素观测，另有 10800 s 静止 IMU 数据。飞行量测都含首末端样本，因此样本数为“时长 × 频率 + 1”。像素噪声配置为 0.75 px，实测 u/v 标准差为 0.75053 / 0.74976 px。

两次中断内每帧最少分别有 148 / 258 个特征，与前帧共享的特征最少为 147 / 238 个。末段前方没有建筑时会出现零特征帧，数据没有人为补点。视觉直接生成像素及正确特征对应关系，尚未渲染图像或执行 ORB；这项理想匹配假设需要在最终报告中说明。此阶段没有输出视觉位姿或 VIO 结果。

静止 Allan 分析验证白噪声和一阶 GM 模型；六轴短时对数斜率均约 -0.5。平均时间不超过 100 s 时，测得偏差与理论曲线的比值范围为 0.942—1.074。有限时长的大平均时间估计会存在统计波动；该结果不等价于某款真实器件的零偏稳定性标定。

## 第三步：纯惯导与 GNSS/INS

```bash
cd /home/gbc/projects/USVdaohang
bash scripts/run_step3.sh
bash scripts/check_navigation.sh
xdg-open outputs/step3/position_errors.png
xdg-open outputs/step3/trajectories.png
```

已实现 15 维 ESKF，包含误差传播、Joseph 更新、状态注入和姿态误差重置。纯惯导与组合导航使用相同量测和初始化；481 个有效 GNSS 历元参与更新，两次中断内仅用惯性续航。5 项独立导航测试已通过。

当前固定种子实验中，纯惯导 600 s 末位置误差约 23.39 km；GNSS/INS 在三个 GNSS 正常时段的三维 RMSE 为 4.756 / 4.776 / 5.291 m，两段中断内最大误差为 118.322 / 30.959 m。全程误差及中断新增漂移见 `outputs/step3/summary.json`、`metrics.csv`。这些是导航误差，不是 PX4 轨迹跟踪误差。推导、参数假设、可观测性与指标说明见 [第三步说明](docs/step3_navigation.md)。

本阶段自身不包含视觉更新；视觉接续与改善结论见下一节。

## 第四步：视觉接续、连续反馈与报告

```bash
cd /home/gbc/projects/USVdaohang
bash scripts/run_step4.sh
bash scripts/check_vio.sh
xdg-open outputs/step4/comparison.png
```

视觉估计器从像素出发，维护历史相机随机克隆、估计未知深度并消去特征增量，生成相对位姿约束；不读取真实地图、位姿或深度。GNSS 正常时维持待用关键帧，中断时使用视觉约束，视觉失效时回退惯性。位置、速度和姿态分别限幅反馈，50 Hz 单周期校正最多 0.04 m、0.04 m/s 和 0.04°，各自反馈比例独立，避免大位置偏差拖延重力补偿。

两段中断内，视觉接续三维 RMSE 为 **16.387 / 5.290 m**，相对相同反馈策略的惯性续航基准下降 **70.10% / 69.05%**。新增漂移下降 **90.09% / 83.10%**。第一段额外删除 40 s 像素数据时，算法停止视觉更新并进入惯性回退。10 项本阶段测试及 20 项全项目测试通过。

详细模型、参数、状态维数、结果字段与限制见 [第四步说明](docs/step4_vio.md)。本次仍采用理想特征对应的稀疏像素模型，没有运行真实图像 ORB 前端，也未将课程 VIO 写入 PX4 的机载估计器。

## 场景与数据约定

- 导航系：ENU（东、北、天）；机体系：FLU（前、左、上）；相机系：右、下、前，光轴沿机体前向。
- 四元数：`xyzw`，主动旋转，将机体系向量变换到 ENU。长度单位 m、角速度 rad/s，时间单位 s。
- 重力：`[0, 0, -9.80665] m/s²`。姿态根据所需推力 `a-g` 和航向生成，不假设转弯时始终水平。
- 轨迹：0—60 s 从模型中心高度 0.25 m 爬升至 25 m；之后沿峡谷巡航、两次转向、末段减速，600 s 结束时在终点悬停，不包含降落。
- 连续轨迹在 50 Hz 上含首末端共 30001 个真值样本。
- 中断区间采用左闭右开 `[180, 240)`、`[420, 480)`，对应第二步 GNSS 观测无效且坐标为 NaN。
- 位置、速度、加速度使用平滑函数解析求值；姿态角速度用旋转群上的有限差分近似，端点单边差分。
- `config/scenario.json` 是场景配置；修改后重新运行第 1 步会覆盖本阶段输出。配置必须满足课程时间、频率和两次 60 s 中断约束。

| 文件 | 内容 |
|---|---|
| `outputs/step1/scenario.png` | 航线与建筑俯视、飞行高度、速度和加速度曲线；红色表示预设 GNSS 中断 |
| `outputs/step1/truth.npz` | 完整真值数组，字段包括时间、ENU 位置/速度/加速度、姿态、机体系角速度 |
| `outputs/step1/truth.csv` | 相同真值，带字段名和单位，便于表格软件检查 |
| `outputs/step1/buildings.json` | 建筑名称、中心和尺寸；与 Gazebo 场景一致 |
| `outputs/step1/config_used.json` | 本次参数快照 |
| `outputs/step1/summary.json` | 时长、航程、极值和自动检查结果 |
| `simulation/worlds/urban_canyon.sdf` | 本项目生成的城市与 X500 真值回放场景 |
| `outputs/step1/replay_verification.json` | 整段实际 Gazebo 模型位姿与真值的比较结果 |
| `outputs/step1/gui_verification.json` | 自动跟随、模型移动及截图时刻记录 |
| `outputs/step2/summary.json` | 三类传感器和 Allan 验证汇总 |

真值属于数据生成与评估层；后续估计器只能读取传感器量测和明确声明的初始化信息，不能读取飞行中的真实姿态、真实位置或真实特征深度。

## 大创资源复用与依赖

已查看 `../multi_uav_payload_transport` 的 README、Gazebo 场景、环境入口、A* 和轨迹模块。沿用 ENU 场景组织方式；原城市场景约 80 × 60 m，不满足本题约 2 km 峡谷，因此新建参数化场景。旧 A*、PPO、配送控制器与载荷逻辑未接入，也未修改旧项目。

旧项目三架无人机来自 PX4 X500 的多个实例，并非必须移植三套不同模型。本次直接从其实际模型来源 `../PX4-Autopilot/Tools/simulation/gz/models/` 复制 `x500` 与 `x500_base`，保留各自 LICENSE。回放模型 `navigation_x500` 从 `x500_base` 自动派生，为各 link 设置无重力和运动学属性，原始复制资源保持不变；`x500` 保留以便后续选择。模型位于本项目内，运行不依赖原项目路径。原始复制资源逐文件来源与 SHA-256 见 `simulation/models/source_manifest.json`。

GUI 配置基于本机 Gazebo 默认配置裁减；相机跟踪使用 Gazebo 原生 [CameraTracking](https://gazebosim.org/api/gui/9/classplugins_1_1CameraTracking.html) 接口，启动后经 `/gui/track` 设置目标并等待确认。

当前机器默认 Python 用户包的 NumPy 2.x 与系统 SciPy / Matplotlib 不兼容，入口固定使用 `/usr/bin/python3 -s` 排除用户包；已验证系统 NumPy 1.21.5、SciPy 1.8.0、Matplotlib 3.5.1 可用。没有变更全局依赖或旧项目虚拟环境。`requirements.txt` 记录本阶段已验证的 Python 包版本，Gazebo 为本机已有 Harmonic 8.14.0。将来如需新依赖，应在本项目内建立独立环境。

所有新项目代码、复制资源、运行数据和显式指定的 Gazebo 日志目录都在本目录内。`111.py` 和原课程文档保持原样。
