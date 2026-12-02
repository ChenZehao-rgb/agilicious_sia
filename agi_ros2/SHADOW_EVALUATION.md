# 实机数据驱动的无输出评估

`shadow.launch.py` 接入两条独立串口：MSP 查询接收机、模式、配置和电池；
MAVLink 接入 IMU、普通 GPS 和独立绝对气压。它运行本地坐标转换、EKF、悬停/CSV 参考和 MPC，
**不发送 MSP_SET_RAW_RC（code 200）**。不要同时在 MSP 串口启动 `msp.launch.py`。
本入口不提供开启输出的参数；控制端和输出端的 `shadow_only=true` 都是只读参数。
输出端收到伪造允许命令也会在映射/发送之前返回。普通 flight 的硬件分支现在同样使用 GNSS，
并由 `hardware.yaml` 的 `flight.shadow_only: true` 默认禁止输出；SITL 保留 RTK 路径。

## 启动

先构建并 source，填写 [hardware.yaml](config/hardware.yaml) 的两条 UART 和真实机体模型。
模型、rate、精度与围栏的零值表示尚未配置；shadow 同样拒绝不完整的机体模型。
模型未知时先运行 `python3 agi_ros2/scripts/launch_realtime.py --normal mode:=hardware diagnostic_only:=true`，
读取传感器与 MSP 而不构造 MPC。无需创建单独参数目录。

```bash
./agi_ros2/scripts/build.sh
source install/agi_ros2/local_setup.bash
# 安装入口读取安装包中的hardware.yaml；源码入口读取源码配置。
ros2 launch agi_ros2 shadow.launch.py
# 或指定同一完整配置：
# ros2 launch agi_ros2 shadow.launch.py runtime_config:=/absolute/path/hardware.yaml
```

修改 `hardware.yaml` 的 `mavlink.altitude_source`、`navigation.heading_confirmed`、
`navigation.heading_correction_rad`、`navigation.fc_declination_applied`，依据实际验证结果填写。

这些字段需要核实后填写：

- `altitude_source=unknown` 为默认值，不产生可用于三维融合的观测；选择 `msl` 须确认
  FC 的 GPS_RAW_INT.alt 是 MSL 高度，选择 `ellipsoid` 须确认真实椭球高字段有效。
- `heading_confirmed=false` 为默认值，适配器不输出本地导航观测。确认 FC 使用已校准
  磁罗盘辅助航向、安装方向与北向基准后才能设为 true。FC `trust_mag=ON` 同样是操作者声明；
  配套固件检查 MAG 存在、未校准中、磁采样与磁航向校正新鲜有效，但不能证明标定质量。
  校准流程结束不等于标定成功；本轮不用 COG 替代静止航向。
- `heading_correction_rad` **加到已转成 ENU 的 FC 航向**；不是直接填入罗盘顺时针
  磁偏角。`fc_declination_applied` 记录 FC 是否已处理磁偏角，不自动修改修正量。
  若 FC 已正确输出真北航向，应使用 0；避免两次修正。此声明本身不构成健康证据。

`flight.thrust_model=table` 时不要求提供推力表；提供 `thrust_table` 时仍验证其格式并报告可用性。
当前 hardware 配置选择 `quadratic`，按用户提供的厂家两点估算，启动时校验系数与最大总推力，
不读取残留 CSV 路径。两种模式在 shadow 下都不会映射成 RC 或发送控制帧。
quadratic 不使用电压补偿，电池缺失、非正或过期仍阻止输出授权；模型与限制见
[README](README.md#二次推力近似模式)。
默认空 `trajectory` 使用悬停参考；需要时显式传入绝对 CSV 路径。CSV 在有效实体
ARM 和 AUTO low→high、50 个连续有效计算周期后开始，起点对齐当前机体位置和航向。
KILL、失联、状态失效、输出进程故障或导航会话变化撤销参考执行，重新观察 low→high。
无输出悬停计算可以在健康证据不齐甚至授权未知时继续，不能据此判断允许飞行。

默认录制所有 topic（含隐藏 topic），输出至 `~/agi_bags/hardware_*`；使用 `bag_output`
指定位置，`record_bag:=false` 关闭。任一组件退出时整组退出。

## 导航与融合

数据流：

```text
MAVLink HIGHRES_IMU → /sensors/imu ───────────────────────┐
MAVLink SCALED_PRESSURE → /sensors/baro/sample ───────────┤
GPS_RAW_INT + GLOBAL_POSITION_INT（按设备时间配对）        │
  → /sensors/navigation                                │
  → gnss_adapter.py → /sensors/local_navigation ────────┤
                                                       ↓
                                            state_fusion_node
                                                       ↓
                                                /fused_state
                                                       ↓
                                          control_node / MPC
```

原有 GPS、速度、航向和姿态 topic 保留。`Navigation` 原子观测携带 fix 类型、设备解算时间、
高度基准、精度和时钟对齐状态，避免从 1 Hz diagnostics 拼接质量数据。
缺少有效速度时不发布有效原子观测，不能用零速度补齐；显式失效会发带 NaN 的导航撤销事件。
TIMESYNC 只代表时钟对齐，
不代表 GPS 测量 PPS 同步；GPS 时间仍是 FC 完整解算更新时间，模块/滤波/串口延迟仍然存在。

适配器在连续静止样本中建立固定原点，默认至少 3 秒、30 个独立解算、速度不超过
0.3 m/s。重复/乱序样本不累计；超过 0.3 秒间断或无效输入重置原点采集窗口。
重新同步/串口重连保持原点，但变更源会话以重置融合/控制；适配器重启建立新原点与新会话。
椭球高采用 WGS84 ECEF→ENU；MSL 路径的水平坐标以椭球表面计算，上下方向明确为相对 MSL。
原点和修正声明通过持久化、定期重发的 `/navigation/origin` 记录；`/navigation/status` 给出等待原因。

已有原点后，no-fix、无效航向/速度、源时钟/会话失效会生成 `observation_valid=false` 的本地导航事件。
融合立即发布失效状态，控制下一周期撤销参考和授权，输出在收到撤销命令时复查；证据节点继续更新 readiness 诊断。
不会保留旧好定位直到 300 ms 年龄超时；事件使用检测时间，不刷新最后有效测量时间。
完全停流仍按年龄检查，实际撤销时间包含 ROS 调度与传输延迟。

适配器可通过节点只读参数配置 `origin_duration`、`origin_samples`、`origin_max_speed`、
`horizontal_stddev`、`vertical_stddev`、`velocity_stddev`、`heading_stddev`。
默认噪声标准差下限分别为 1 m、2 m、0.3 m/s、10°；精度未知使用这些评估值并标注未知。
消息中的方差单位是平方单位。FC 航向与 FC IMU 有相关性，不按独立 RTK 航向处理。

硬件融合节点 `navigation_source=gnss` 仅订阅新观测；仿真 `rtk` 路径不变。
GNSS 初始化还要求新鲜未 ARM 授权、至少 3 秒/1000 个静止 IMU 样本，并检查gyro bias、
噪声及重力；无法在已经 ARM 的情况下跳过这次初始化。
`FusedState` 携带导航来源、会话、fix 类型、时钟对齐与观测有效性；
`navigation_sample_stamp`/`rtk_receive_time` 分别保留最新原始采样/接收时间，`rtk_stamp` 保留最后已接受观测时间。
原始采样和接收仍分别受 300 ms 限制，已接受观测使用 `300 ms + observation_delay` 的有界预算。
该窗口由融合、控制、输出和 MSP 的本地只读配置共同加载，不由命令消息提供。
控制状态期限为 15 ms，IMU 接收仍为 10 ms；health 缓存融合诊断期限为 25 ms。
health 订阅只缓存最新融合状态，正常汇总为 50 Hz，MSP 错误事件立即汇总；独立 `Health.fc_imu_ready` 保留 FC IMU 证据。
控制直接检查当前融合 readiness 和围栏，输出复查控制证据与独立 FC 证据，不再重复使用缓存融合诊断作为准入门。
新增消息字段要求重新构建并重启全部节点，shadow 默认不变；这些软件测试不构成实机接管验证。
普通 GNSS 的 `rtk_fixed` 和 `synchronized` 保持 false，即使 GPS 报 fix_type=6，
也不声称当前组合满足原双天线 RTK/PPS 契约。

## 气压高度融合

硬件配置默认启用 `fusion.baro_enabled`，选择 `fusion.height_fusion_mode=baro_gnss_weighted`，
使用 IMU 传播、气压主导高度、GNSS 高度低权重辅助及独立 GNSS 垂速更新。
初始高度来自 GNSS，参考建立后优先保持相对高度稳定。RTK 源保持原三维位置/速度更新。
单独启动融合节点和 SITL 默认关闭气压路径及上述高度策略。
`mavlink.baro_rate_hz: 40` 请求飞控的 `SCALED_PRESSURE`（29）；接收端输出
`/sensors/baro/pressure`（Pa）、`/sensors/baro/temperature`（℃）和包含会话/有效性的
`/sensors/baro/sample`。融合订阅带会话标识的原子样本，并按采样时间排队，不把压力装入 GPS 高度。
现有 `altitude_source: msl` 继续决定 GNSS 的高度基准，气压只提供相对于参考时段的高度变化。
协议和时间戳细节见 [MAVLINK_SENSORS.md](MAVLINK_SENSORS.md)。

导航原点和 EKF 初始化完成后，在连续静止且压力稳定的窗口内求参考压力 `p0`，
将窗口结束采样时刻的 EKF 本地高度作为 `z0`，再使用标准大气近似：

```text
z_baro = z0 + 44330 * (1 - (p / p0)^0.190295)
z_baro = z_imu + b_baro + noise
```

压力下降对应高度上升。`z0` 不要求等于零，重建参考不能静默改变 `odom` 坐标原点。
参考高度来自同一个 EKF，初始化保留
`P(x,b)=-P(x,z)`、`P(b,b)=P(z,z)+R_reference`，因此首次同高度气压不会凭空降低导航协方差。
`R_reference` 包括配置的对齐方差和参考压力均值传播的方差，作为跨样本共同误差，
不会在每个 40 Hz 样本中作为独立白噪声重复融合。
硬件默认 `height_fusion_mode=baro_gnss_weighted`。第一次参考对齐后，在 `u=z+b` 的相对高度坐标
中采用 Schmidt 参考约束：先用完整协方差和原始观测模型计算增益，再执行 `K_z += K_b; K_b = 0`。
均值和 Joseph 协方差都使用修改后的增益，之后应用四元数归一化的协方差变换。
该处理覆盖导航、气压和可到达的位姿更新；只清零原坐标的偏置增益不足以保持相对高度。
参考存续期间 `baro_bias_random_walk=0`，偏置均值和方差固定，交叉协方差继续传播/更新。
绝对导航高度方差仍为 `Pzz`；额外诊断 `Pzz+2Pzb+Pbb` 是相对高度方差，不能代替原有就绪门控。
气压失效时仍保留已经激活的参考约束，不通过释放自由偏置强行恢复。

兼容模式 `baro_primary` 保留旧的健康气压期间排除 GNSS z/vz 行为，也要求随机游走为零，
但不采用上述增益约束。`legacy_full3d` 保留原三维 GNSS 加可估计气压偏置行为。
未设置 `height_fusion_mode` 时，旧 `gnss_use_baro_height=false/true` 分别选择 `legacy_full3d` / `baro_primary`；
显式模式优先，模式和参数仅在启动时选择。RTK 不启用新策略。
legacy 的气压偏置随机游走按 `q * dt` 注入，与原有 IMU 过程噪声的 `dt²` 离散方式分别处理。
压力测量方差通过 `dh/dp` 传播到高度方差，再叠加快速模型干扰方差。
芯片温度不作为空气柱平均温度，不对高度差分再构造一个伪独立的垂直速度观测。

收集参考要求当前授权新鲜且未解锁、导航新鲜、速度不超过 `imu_initialization_max_speed`。
静止判断使用压力采样时刻附近的历史 IMU，扣除估计偏置后，角速度和重力残差分别沿用
`imu_max_gyro_bias`、`imu_gravity_tolerance` 门限，并检查整个窗口的压力和本地高度稳定性。
建立参考不要求已配置飞行精度门限；未配置的 `accuracy_ok`/`estimator_ready` 仍保持 false。

初始硬件参数如下，都是待实机录包验证的评估值，不能称为噪声标定或飞行验收门限：

| 参数（`fusion` 段） | 值与含义 |
|---|---|
| `height_fusion_mode` | `baro_gnss_weighted`，气压主导、GNSS 高度弱辅助、独立垂速融合 |
| `navigation_horizontal_nis_threshold` | 20.515，XY 位置、XY 速度、航向的五维创新门限 |
| `navigation_height_nis_threshold` / `navigation_vertical_velocity_nis_threshold` | 各 10.828，各自一维门限 |
| `gnss_height_variance_floor` / `gnss_height_variance_scale` | 18 m² / 4.5，气压健康时取下限与放大后输入方差的较大值 |
| `gnss_vertical_velocity_variance_floor` / `gnss_vertical_velocity_variance_scale` | 0.09 m²/s² / 2.25，独立垂速有效方差 |
| `observation_delay` | 0.20 s，GNSS/气压观测排序等待窗口 |
| `baro_max_age` | 0.25 s，进入气压融合的最大采样年龄 |
| `baro_min_pressure_pa` / `baro_max_pressure_pa` | 30000 / 120000 Pa，输入范围 |
| `baro_pressure_variance_pa2` | 4 Pa²，接收端报告未知方差时的正值回退 |
| `baro_model_variance` | 0.25 m²，快速模型干扰方差 |
| `baro_nis_threshold` | 10.828，一维创新门限；与 GNSS 门限独立 |
| `baro_reference_duration` / `baro_reference_min_samples` | 至少 2 s / 40 个独立参考样本 |
| `baro_reference_max_stddev_pa` | 15 Pa，参考压力标准差上限 |
| `baro_reference_max_vertical_stddev` | 0.3 m，参考窗口高度稳定性上限 |
| `baro_bias_random_walk` | 0 m²/s，新策略保持参考偏置；非零值在启动时拒绝 |
| `baro_reference_variance` | 4 m²，参考对齐的不确定度配置 |

接收端 `mavlink.baro_max_age_s: 0.25` 是独立的输入时效限制；
`mavlink.baro_pressure_variance_pa2: 0` 表示方差未知，由上表的融合回退值处理。
提高消息请求频率不能提高物理 MS5611 的采样频率。静态 TF 默认把 `baro_link` 与
`base_link` 重合，这只是未经测量的共点近似，当前观测模型没有杆臂修正。

GNSS 和气压都进入有界观测缓冲。每次 IMU 到来，先加入 IMU 历史，再按采样时间处理
不晚于最新 IMU 减去排序窗口的观测。同一采样时间先更新 GNSS，再更新气压。
队列最多 1024 条；满时丢弃新观测。已关闭排序窗口内后来到达的观测会被丢弃并计数，
即使上一条测量被 NIS 拒绝，也不重新打开旧窗口；不倒退后验或用接收时间替换采样时间。
气压关闭且排序窗口为 0 时，沿用既有 GNSS 后验时间界限，保留原有延迟导航更新行为。
压力流是否过期按当前 ROS 时间和单调接收时间检查，不与正在追赶积压的 IMU 时间比较。
因此正常压力先于滞后 IMU 到达只会等待排序窗口；相对当前 ROS 时间超前超过 10 ms、
超过最大采样年龄或接收超时仍按原规则拒绝/失效。
这是有界排序，不是任意延迟的历史回放；已经提交的后验之前到达的旧 GNSS 无法补融合。
输出仍从已校正后验沿 IMU 预测到当前，不能把 0.20 s 等同于输出状态落后 0.20 s；
它增加了校正等待与预测跨度，需测量 CM5 的 CPU、周期耗时和 GNSS 实际延迟再选择窗口。
0.20 s 排序窗口下，已接受导航观测预算为 0.50 s，原始采样/接收仍分别保持 0.30 s。
该预算只补偿有意等待，不会用持续接收但未接受的 GNSS 延长最后已接受观测的期限。
诊断提供队列长度/容量/估算载荷字节、
`last_processing_seconds` 和 `prediction_span_s`；队列字节不包含分配器和字符串额外开销。

参考和偏置与源时钟及导航/EKF 会话绑定。新模式的单纯断流或持续 NIS 拒绝停用气压但保留参考，
同会话重新收到有效样本后按原参考检查时间和创新，允许空中恢复原参考。
明确无效压力源、时钟 epoch 变化、导航/压力会话变化或 EKF 重初始化撤销参考并报告原因；
此时重新建立仍须满足未解锁/静止条件。ARM/DISARM 不是高度归零命令。

新模式每个 GNSS epoch 在同一个先验上分别检查 XY/航向、高度和垂速，选中的观测行一次联合更新。
各组门限是边际检验，不是一次七维联合 NIS；独立拒绝通道也不表示 GNSS 高度与速度误差物理独立。
消息没有它们的测量交叉协方差，沿用对角测量噪声近似；垂速精度来源仍是接收机速度精度，倍率不是标定。
新模式的既有 `navigation_innovation_squared`、导航接受/拒绝汇总表示水平组；详细组信息在高度诊断中。
每组分别记录最后接受采样时刻、尝试时刻、NIS、有效方差和拒绝原因。后验/协方差时间不充当 GNSS 接受时间。

气压是否健康由最近已接受样本决定，持续收到但拒绝的压力不能维持健康状态。
健康时 `R_gnss_z=max(18,4.5*R_input_z)`，垂向组拒绝不会连带丢弃水平观测；
气压不可用时 `R_gnss_z=R_input_z`，必须水平、高度、垂速均接受才解除垂向恢复阻塞。
`R_gnss_vz=max(0.09,2.25*R_input_vz)`，按组成功不能重复累计一次 GNSS epoch 的就绪计数。
水平失败立即撤销导航就绪；源策略变化及必要组失败重新累计连续成功次数。
气压更新不刷新 GNSS 时间、不增加其连续成功次数；接收机精度、时钟和绝对协方差门控继续独立检查。
失效恢复不直接赋值 GNSS 高度，长期只剩 GNSS 时可以逐渐向 GNSS 高度收敛。
旧 `baro_primary` 仍保留断流清参考、完整三维恢复失败再尝试水平更新的原有行为。

新策略针对 `hardware_20260930_171830_188540` 中 GNSS 慢漂被气压偏置吸收的问题，
保留 GNSS 垂向辅助，同时明确相对高度参考。真实气压慢变仍可变成高度慢变，
不能保证地面静止时 z 恒定，也未增加“未解锁即静止”的假设或零高度钳位。
参考本地 Betaflight 的分轴观测与气压主导思路，保留本项目 IMU/姿态/偏置耦合、独立时间戳、
NIS 和参考相关协方差。Betaflight 的三个二状态 KF、固定循环步长、重复读取气压值及
按更新次数缓慢修正气压 offset 未直接移植；具体噪声参数也不能跨模型照搬。

前一轮气压主导方案的本地数值回放使用该 bag 的 110881 个已初始化 IMU/状态时刻。旧实现回放与记录 z
最大差异小于 0.1 mm；回放从首个已初始化状态种子化，参考边界由 5 Hz 诊断反推，并非完整 ROS/DDS 重放。
相同数据下的 z 最大值减最小值如下：

| 回放策略 | z 变化范围 |
|---|---:|
| 原三维 GNSS + 可漂移气压偏置 | 5.816 m |
| 只把偏置随机游走改为零 | 3.696 m |
| 气压主高度，但保留记录中的两次参考重建 | 3.115 m |
| 气压主高度，保留连续采样对应的首次参考 | 0.891 m |

最后一组对应修复误失效后保持参考的数值情形；30 ms IMU 排队是否错误清参考另由真实 ROS 进程测试验证。
X/Y 范围仍约 1.717/1.927 m；初始化后 30 s 起的垂直速度 RMS 从 0.02570 增到 0.02758 m/s。
这些结果支持减小本段垂向慢漂，不能声称三轴绝对定位精度或所有速度指标提高。
本地回放脚本、四组参数/命令、基线源码快照与图表在 `analysis/baro_fusion_improvement_20260930/`。

本轮加权方案用同一初始化、同一首次压力参考，与原方案和前一轮方案作连续参考对照：

| 方案 | z 变化范围 | 初始化 30 s 后垂速 RMS |
|---|---:|---:|
| 原三维 GNSS + 自由气压偏置（`6e2394b`） | 5.8164 m | 0.02570 m/s |
| 前一轮气压主导（`bbae240`） | 0.8908 m | 0.02758 m/s |
| 新 `baro_gnss_weighted` | 0.9589 m | 0.02548 m/s |

新方案满足预先确定的 z 范围 ≤ 1.1 m、垂速 RMS 不超过前一轮的 110% 两项标准，
后者实测为 92.41%。相对前一轮，z 范围略增，但恢复了独立 GNSS 垂速与低权重高度观测；
并非所有指标都更好。三个连续参考方案的 X/Y 范围均约 1.7173/1.9266 m，
本段各有效 GNSS 组与气压的 NIS 拒绝率均为 0。异常拒绝与恢复由合成运动及真实节点测试覆盖。
新方案保留参考偏置方差 4.1892 m²，最终绝对 `Pzz` 约 4.1862 m²；
不能因 z 波动较小而授予绝对高度精度或降低原导航协方差门限。
完整指标、源码和输入摘要、回放耗时、测试结果及复现步骤见
[本轮验证记录](test/results/baro_weighted_20260930/README.md)。
该静止结果不认证 50 m/s 飞行；高速气流压力误差补偿仍未实现。

首次运行保持默认 shadow：

```bash
python3 agi_ros2/scripts/launch_realtime.py --normal mode:=hardware
ros2 topic hz /sensors/baro/pressure
ros2 topic echo /fusion/baro/status
```

默认全 topic 录包包含 `/sensors/baro/pressure`、`/sensors/baro/temperature`、
`/sensors/baro/sample`、`/fusion/baro/status`、`/sensors/imu`、`/sensors/navigation`、
`/sensors/local_navigation`、`/sensors/mavlink/status`、`/fused_state` 和 `/tf_static`。
对同一段静止/缓慢升降数据，分别用 `fusion.baro_enabled: false/true` 的独立 profile
运行基线与气压融合，比较高度/垂直速度变化、压力创新/NIS、拒绝数、超窗丢弃及参考重置。
需要完整时钟/会话契约的离线重放；不能一边发布真实串口、一边向相同 topic 重放 bag。
没有外部真值时只报告漂移、重复性和相对变化，不能声称绝对高度精度提高。
板上气压频率、安装位置、温升、气流/桨流干扰、物理 UART 吞吐和实机效果仍需验证。
气压计算的启用不改变输出授权或 `shadow_only` 隔离。

无物理设备的回归验证：

```bash
source /opt/ros/humble/setup.bash
source install/agi_ros2/local_setup.bash
ROS_LOCALHOST_ONLY=1 /usr/bin/python3 agi_ros2/test/test_mavlink_sensor.py
ROS_LOCALHOST_ONLY=1 /usr/bin/python3 agi_ros2/test/test_baro_fusion.py
ROS_LOCALHOST_ONLY=1 /usr/bin/python3 agi_ros2/test/test_baro_hardware_pipeline.py
agilib/build/tests --gtest_filter='EkfImuRtk.*:EkfImuBaro.*:EkfImuNavigation.*'
g++ -std=c++17 -Iagi_ros2/include agi_ros2/test/test_barometer_reference.cpp \
  -lgtest -lgtest_main -pthread -o /tmp/agi-baro-reference-test
/tmp/agi-baro-reference-test
```

## MSP 解码与证据

只支持已按本地源码核对的 **BTFL API 1.48** 布局；不支持的版本保持配置/授权无效。
MSP RC 和 STATUS_EX 每秒查询 25 次，电池 2 次，配置回读每秒一次。原始事件照常记录。
只读配置包括 API/FC 标识与版本、BOXIDS、模式范围与 EXTRA、RX map/config、rates/deadband。
Override mask、failsafe 和 timeout 通过原生 MSP v2 `0x3010` 查询；发送 API 只允许这三个名字，
请求中不包含 `=`。96 字节 NUL 填充为当前固件回复缓冲区预留空间。未支持此查询的固件
明确失败，不回退到 CLI 或写命令，也不自动修改飞控配置。

配置要求：

- `map AETR1234`，对应 MSP 内部 AERT map `[0,1,3,2,4,5,6,7]`。
- AUX1 ARM、AUX2 MSP OVERRIDE、AUX3 FAILSAFE；默认有效范围 `[1700,2100)`。
  `hardware.yaml` 的 `evidence.arm_aux/auto_aux/kill_aux` 可选择其他三条 AUX（零基 0～13，须互不相同）；
  `aux_low/aux_high` 可调整共同范围，必须与回读一致。
- 各授权模式只允许一个直接 OR 范围，不接受链接模式或 AND 逻辑。
- `msp_override_channels_mask=15`、`msp_override_failsafe=OFF`、`msp_override_timeout_ms=50`、midrc=1500。
  固件默认仍是 300 ms，必须由操作员显式设为 50；`evidence.expected_override_timeout_ms` 本轮固定 50，不能放宽。
  旧固件不支持 timeout 只读查询时拒绝就绪；升级/备份/回读流程见 [README](README.md#飞控超时与授权回读)，程序不自动刷写。
- ACTUAL rates、center/max/expo 和 deadband 与 `hardware.yaml` 的 `bridge` 一致；
  当前 PID/rate profile 与 `evidence.expected_pid_profile/expected_rate_profile` 一致。
- AUTO 时拒绝 ANGLE/HORIZON 等冲突控制模式。

`MSP_RC` 的 AETR 可能来自 Override，不能当实体原始遥控；这里只使用已验证不被覆盖的 AUX。
STATUS_EX 通过 BOXIDS 动态位置解码 ARM、MSP OVERRIDE、FAILSAFE，并读取 RX/FAILSAFE 禁止标志。
这仍是 FC 的接收机状态报告，不是独立射频链路测量。真实硬件的失联与开关行为需录包验证。

`MspEvent` 新增会话、请求 ROS/单调时间和查询名字。授权证据使用匹配请求发送时间，
RC/STATUS 分别检查 100 ms 有效期，组合取较早时间，重发不刷新采集证据。
电池单独允许 1.5 秒有效期；health 的新心跳不会延长电池寿命。
配置/遥测错误按原会话锁止；配置变化也锁止，排查后重启。串口关闭释放独占标志。

`msp_evidence.py` 发布 `/msp/decoded_state`、`/authority`、`/health` 和 `/health/status`：

- ARM 同时要求实体 AUX 请求与 FC 实际 armed；AUTO 必须与 FC 模式位一致。
- KILL、RC/STATUS 陈旧、模式矛盾或配置未知，产生撤销状态。
- 电压来自电池回传；传输健康还结合输出进程状态。
- `thrust_mapping_ready` 来自输出节点对所选模型的检查，并传递到健康和控制证据供授权使用；
  table 缺表时为 false，quadratic 参数有效时可为 true。
- `thrust_calibrated` 保留旧 table/SITL 语义，quadratic 始终为 false；输出状态同时记录
  `thrust_model=quadratic`、`thrust_model_source=manufacturer_estimate`，不能把厂家估算当实测标定。
  消息新增字段后，相关 ROS 节点和消息包必须一起重编译。
- 可通过 `geofence_min/geofence_max` 配置本地包围盒，默认未配置为 false。
- 旧 `imu_calibrated/converged` 仍为 false，保留其原有含义。新 `imu_ready` 合并 FC 状态和
  静止统计检查；`estimator_ready/navigation_ready` 来自融合质量、创新、连续更新及精度门限。
  配置中精度/协方差门限为 0 时不授予 ready；不会用 initialized 代替质量判断。
  Shadow 的有效状态可以供 MPC 计算，但不完整健康证据不能解释为允许飞行。

## 观察和验证

`/status` 报告当前状态与原因；缺失质量或配置证据时应结合 `/health/status` 和
`/fused_state.readiness_reason` 定位。普通 GPS 不再被伪装为 RTK；硬件使用独立 GNSS 就绪策略。
`/computation_status` 独立报告 state_valid、controller_type、controller_success、warm_cycles、AUTO 参考活动状态、
reference_elapsed、solve_seconds、cycle_seconds 及状态/IMU/导航年龄。`trajectory_active` 表示 AUTO 参考已激活，空 CSV 时为悬停。
`/control_command.permit_override` 和 `/output_status.override_active` 在本入口始终为 false。

```bash
source install/agi_ros2/local_setup.bash
/usr/bin/python3 agi_ros2/test/test_shadow_support.py -v
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=86 /usr/bin/python3 agi_ros2/test/test_shadow_pipeline.py -v
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=88 /usr/bin/python3 agi_ros2/test/test_mavlink_sensor.py -v
./agi_ros2/scripts/test.sh
```

进程测试仅使用合成传感器、DDS、回环 UDP 和 PTY；需要本地 socket 权限。
输出隔离测试包含伪造授权命令、运行中参数修改拒绝、AUTO/KILL、停流和输出进程重启，
检查实际捕获字节中 code 200 数量为零。硬件需要在目标机另行执行只读录包，不能用这些
软件测试代替物理 UART 吞吐、磁罗盘真北一致性、普通 GPS 漂移和时延验收。

录包完成后可生成可检查的 JSON 统计：

```bash
ros2 run agi_ros2 summarize_shadow_bag.py /absolute/path/to/shadow_bag > shadow_summary.json
```

统计包含独立采集时间频率/间隔、bag 接收年龄、控制使用的 IMU/GPS/RC 年龄、
TIMESYNC RTT、MPC 耗时/成功数/预热、MSP 错误、位置范围和航向变化，以及原点和配置快照。
仅静止实验中的位置范围可用于讨论漂移；没有独立真北参考时不能把航向变化当绝对误差。
记录间断不等于可证明的线上丢包率，DDS discovery 漏掉启动消息也不等于没有发生输出。
报告中的 code 200/授权计数必须结合录制覆盖范围和 PTY 测试解读。

## 历史自动验证记录（2026-09-21，改动前）

以下为影子入口早期版本记录，不是此次硬件悬停改动的回归结论。该版本使用本机 ROS 2 Humble、合成数据与伪串口完成：

| 检查 | 结果 |
|---|---|
| ROS 2 构建 | 通过 |
| `test_shadow_support.py` | 8 项通过：坐标、原点、配置、模式、时效与失效 |
| `test_shadow_pipeline.py` | 4 项通过：GNSS/EKF、MSP/输出隔离、影子 CSV/MPC、航向未确认阻止初始化 |
| `test_shadow_bag.py` | 1 项通过：合成 bag 写入、读取和统计 |
| `test_mavlink_sensor.py` | 9 项通过，含新增原子导航质量/会话测试 |
| `test_node_pipeline.py` | 原有 10 项通过 |
| `test_msp_node.py` | 通过：伪串口频率、topic、ACK、超时隔离和 rosbag |
| C++ 修改范围 clang-format、`git diff --check` | 通过 |

影子串口测试测量 RC/STATUS 查询约 25 Hz，影子路径实际发送的 code 200 数量为零。
独立 bench 回归在伪串口上发送测试 RC 是原测试的预期行为，不能与影子入口混淆。
本次未访问真实串口、刷写飞控或执行真实飞行；真实数据录包及误差/时延验收尚待目标硬件执行。

MPC/GEO 可通过统一入口 `controller:=GEO` 或配置 type 选择；两者的 shadow 都禁止 MSP 200。
旧 `mpc_success` 是 controller_success 的兼容别名，GEO 的 solve_seconds 指控制计算耗时。
模型要求按所选控制器区分，详见 [README 控制器选择](README.md)。
