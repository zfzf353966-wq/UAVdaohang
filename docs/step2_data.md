# 第二步：传感器模型、数据字段和验收

## 配置与运行

`config/scenario.json` 定义时长、频率和中断；第一步保存其快照。`config/sensors.json` 定义误差和相机参数。改变场景后先重跑第一步，再运行 `bash scripts/run_step2.sh`。改变传感器参数只需重跑第二步。程序会覆盖当前第二步输出。

输出根目录是 `outputs/step2/`。`measurements/` 供未来导航算法读取，`truth/` 仅供生成检查和精度评估。`config_used.json` 保存传感器参数快照，`summary.json` 保存实际指标、检查结果和输入文件 SHA-256。不能把 `truth/landmarks.npz` 中的三维坐标输入未来 VIO 来替代未知深度估计。

Gazebo 用于第一步真值运动展示；第二步量测由 Python 根据保存的同一份真值离线生成，不从 PX4 估计位置或 Gazebo 原生传感器话题取数。显示倍率不改变数据时间戳和噪声参数。第一步回放插件的 `/navigation/replay_pose` 是展示用真值遥测，消息时间戳为原始航迹时间，不能作为后续估计器的定位量测。

随机种子默认为 20261125，使用 SeedSequence 派生四个独立随机流。相机点数、停航阶段和中断时间都不会通过修改观测来强行满足精度指标。

## IMU 模型与单位

采样频率 50 Hz。陀螺测量机体系角速度；加速度计测量比力：

`f_b = R_nb.T @ (a_n - g_n)`，其中 `g_n = [0, 0, -9.80665] m/s²`。

量测统一为 `measurement = ideal + constant_bias + GM_bias + white_noise`。

一阶高斯—马尔可夫过程采用精确离散形式：

`b[k+1] = phi*b[k] + sigma_gm*sqrt(1-phi²)*N(0,1)`，`phi=exp(-dt/T)`。

初值从稳态分布抽取，`sigma_gm` 为稳态标准差、`T` 为相关时间。GM 是有界相关过程，不等同于无界随机游走。文件中“一阶马尔可夫随机游走”的表述在此明确解释为 GM 零偏。

白噪声的离散标准差采用 `density/sqrt(dt)`，因此每轴离散方差为 `density²/dt`，相应的白噪声 Allan 偏差为 `density/sqrt(tau)`。配置中的密度按这一约定使用，不能未经换算直接混用不同单双边 PSD 约定的器件手册指标。

| 参数 | 陀螺 | 加速度计 |
|---|---|---|
| 常值零偏 XYZ | `[12,-10,15] deg/h` | `[0.020,-0.015,0.010] m/s²` |
| GM 稳态标准差 | `10 deg/h` | `0.005 m/s²` |
| GM 相关时间 | 300 s | 200 s |
| 白噪声密度 | `0.005 (deg/s)/sqrt(Hz)` | `0.002 (m/s²)/sqrt(Hz)` |

这些是低成本 MEMS 量级的教学仿真假设，不声称等于某一实际型号的标定数据。10 deg/h 的 GM 参数不能直接解释为 Allan 零偏稳定性平台；该模型未包含独立的闪烁噪声。全部陀螺数据保存为 rad/s，deg/h 只出现在配置及参数说明中。

| 文件 | 数组字段 | 形状与含义 |
|---|---|---|
| `measurements/imu.npz` | `time_s` | `(30001,)`，0—600 s |
| 同上 | `gyro_radps` | `(30001,3)`，带误差机体系角速度 |
| 同上 | `specific_force_mps2` | `(30001,3)`，带误差机体系比力 |
| `measurements/imu.csv` | 列名含单位 | 相同量测的文本形式 |
| `truth/imu_components.npz` | `time_s`、`gyro_ideal_radps`、`specific_force_ideal_mps2`、`gyro_bias_radps`、`accel_bias_mps2` | 理想量测与“常值+GM”零偏，白噪声可由量测减去这两项求得 |

已检查 `R_nb @ f_b + g_n` 恢复真值加速度，最大数值误差小于 1e-10 m/s²。姿态及角速度真值来自第一步，角速度使用旋转群上的有限差分近似。

## GNSS

采样频率 1 Hz，ENU 位置模型为“真值 + 时间相关多路径 + 白噪声”。白噪声各轴标准差 `[1,1,1.8] m`；多路径采用独立三轴 GM，稳态标准差 `[2,2,3] m`，相关时间 25 s。本阶段不模拟卫星星历、伪距和接收机解算。

`[180,240)` 和 `[420,480)` 两段各 60 个历元无效。无效历元保留时间戳，`valid=False`，位置为 NaN；未来估计器必须跳过它们，不能插值当作 GNSS 更新。240 s 和 480 s 为恢复后的有效历元。

| 文件 | 字段 |
|---|---|
| `measurements/gnss.npz` | `time_s (601,)`、`position_enu_m (601,3)`、`valid (601,) bool` |
| `measurements/gnss.csv` | 相同量测，valid 保存为 0/1 数值 |
| `truth/gnss_components.npz` | `time_s`、真实 `position_enu_m`、`multipath_enu_m`、`white_enu_m` |

本次有效 GNSS 的三维量测 RMSE 为 4.904 m；它是传感器量测误差，不是组合导航定位精度。

## 单目相机

相机频率 10 Hz，分辨率 640 × 480。内参 `fx=fy=320 px, cx=320 px, cy=240 px`。相机系为右、下、前，光轴沿机体前向。机体系 FLU 中的相机中心为 `[0.15,0,0.05] m`。

`R_bc = [[0,0,1],[-1,0,0],[0,-1,0]]` 把相机系向量变换到机体系。

相机中心 `p_nc = p_nb + R_nb*t_bc`，姿态 `R_nc = R_nb*R_bc`，特征在相机系下的位置为 `P_c = R_nc.T*(P_n-p_nc)`。

对归一化坐标使用 Brown–Conrady 径向/切向畸变，系数按 OpenCV 的 `[k1,k2,p1,p2,k3]` 顺序：`[-0.03,0.005,0.0002,-0.0002,0]`。随后乘内参并叠加独立的二维高斯像素噪声，每轴标准差 0.75 px。

三维特征布置在与 Gazebo 一致的建筑内侧墙及前后墙上，间距 4 m；共 20225 个特征。筛选墙面朝向、正深度、140 m 范围、图像边界，再通过相机到特征的线段与所有建筑 AABB 求交剔除遮挡点；特征所在墙面仅作为线段终点，不视为遮挡。图像边界保留 3 px 裕量，再添加噪声。

量测提供仿真中正确的特征 ID，代表理想的数据关联。没有渲染纹理图像、提取 ORB 描述子或模拟误匹配；这使实验主要评估融合算法，不能据此推断真实图像前端性能。`camera_frames.png` 是像素散点示意图，不是渲染的真实图像。未来视觉解算仍需从像素估计运动和深度，不能读取真实深度或米制位移。

`measurements/camera.npz` 按变长稀疏观测存储：

| 字段 | 形状/类型 | 含义 |
|---|---|---|
| `frame_time_s` | `(6001,) float` | 每帧时间，即使零特征也保留 |
| `observation_frame_index` | `(M,) int32` | 每条观测对应的帧序号，按帧排列 |
| `landmark_id` | `(M,) int32` | 特征唯一 ID |
| `pixel_uv` | `(M,2) float` | 带畸变和噪声的像素坐标 |
| `feature_count` | `(6001,) int` | 每帧可见特征数量 |
| `shared_with_previous` | `(6001,) int` | 与前一帧共享的特征数，首帧为 0 |

`M=3080791`。`measurements/camera_frames.csv` 提供帧号、时间、特征数、共享特征数。全部像素量测只保存 NPZ，避免生成超大的重复 CSV。`truth/landmarks.npz` 包含 `position_enu_m`、`normal_enu`、`building_id`，仅供评估。

两次中断期间的最少特征数为 148 / 258，最少跨帧共享特征数为 147 / 238。末段前方建筑离开视野后，前视相机会自然退化至零特征；这时 GNSS 已恢复。零特征帧保留，不能当作成功视觉更新。

读取示例（在项目目录运行 `/usr/bin/python3 -s`）：

```python
import numpy as np
d = np.load('outputs/step2/measurements/camera.npz')
frame = 2100
mask = d['observation_frame_index'] == frame
time_s = d['frame_time_s'][frame]
ids = d['landmark_id'][mask]
uv = d['pixel_uv'][mask]
print(time_s, ids.shape, uv.shape)
```

## Allan 验证

单独生成 10800 s、50 Hz 静止 IMU 记录（含端点为 540001 样本）。水平静止时理想陀螺为零、理想比力为 `[0,0,9.80665]`；不从飞行数据中截取“静止段”替代。使用重叠 Allan 偏差：比较间隔为 m 个样本的两个长度 m 的相邻滑动均值，均方差的一半开方。

理论曲线为白噪声与 GM 方差之和开方。GM 连续模型在平均时间 tau 下的 Allan 方差为：

`sigma_gm² * (2*a - 3 + 4*exp(-a) - exp(-2*a)) / a²`，其中 `a=tau/T`。

最短平均时间处会有微小的连续/离散模型差异；大平均时间处由于有限记录长度，统计波动更明显。常值零偏被相邻均值相减消除，不能用 Allan 曲线验证常值偏移大小。

本次六轴短时对数斜率范围约 -0.5007 至 -0.4986，符合白噪声 -0.5 斜率。tau≤100 s 时实测/理论比值为 0.942—1.074，通过模型一致性检查。该结果验证所生成噪声，不构成真实器件标定。

| 文件 | 内容 |
|---|---|
| `measurements/imu_stationary.npz` | `time_s`、`gyro_radps`、`specific_force_mps2`，独立静止实验 |
| `allan.npz` | `tau_s`、六轴 `deviation`、`gyro_theory_radps`、`accel_theory_mps2` |
| `allan.csv` | 相同 Allan 曲线数值，列名带单位 |
| `allan.png` | 双对数实测/理论曲线 |
| `imu_errors.png`、`gnss_errors.png` | 飞行 IMU 和 GNSS 量测误差 |
| `camera_feature_counts.png`、`camera_frames.png` | 可见/共享特征数和典型帧像素散点 |
| `test_results.log` | 5 项独立测试结果 |

验收到此为止；第二步本身不包含纯 INS、ESKF 或 VIO，因此本阶段输出没有导航定位误差曲线或 VIO 改善结论；第三步导航结果另见对应说明。
