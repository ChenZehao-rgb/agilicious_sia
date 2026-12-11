# ROS 2 Betaflight 控制入口

标准入口只维护两份完整配置：[simulation.yaml](config/simulation.yaml) 和
[hardware.yaml](config/hardware.yaml)。仿真保留已经使用的分层部署方式：开发机运行
Gazebo、Betaflight SITL 和传感器适配器，CM5、Jetson 或开发机运行融合、控制、输出三节点。
实机使用两条独立 UART：MAVLink 接收状态估计、遥控、实际解锁、系统健康和电池；MSP 仅发送四通道 AETR Override，并非阻塞排空 ACK。

```text
仿真：Gazebo → gazebo_sensors → IMU / RTK ────────────────────┐
实机：FC MAVLink → mavlink_sensor_node → IMU ─────────────────┤
                                    → GPS → gnss_adapter.py ┤
                                    → 气压（含源会话）─────┤
                                                           ↓
                                                  state_fusion_node
                                                           ↓ /fused_state
                                                control_node / MPC 或 GEO
                                                           ↓ /control_command
                                                  command_output_node
                                             仿真 UDP / 实机 UART MSP
                                                           ↓
                                                  Betaflight 角速度内环

实体接收机 → FC → MAVLink 遥测 → msp_evidence.py → /authority、/health
                             ↑ RC/实际 armed/健康/电池       ↓ 同时供控制与输出独立复查
```

本次软件适配的目标是**先人工起飞，再通过实体 AUTO 开关捕获当前位置和航向、执行 MPC 或 GEO 悬停**。
入口不自动 ARM、不自动起飞或降落。空轨迹时捕获悬停；`hardware.yaml` 默认 `shadow_only: true`，
只计算与录包、不发送控制帧，也不发送 MSP 查询。实机机体、精度门限、围栏和推力数据需要填入实测值，
仓库中的零值是未配置标记，不是飞行参数。历史 SITL/伪串口结果不代表当前固件已刷入飞控，
也不代表已经完成 CM5 时延验收或真实飞行验证。

## 编译和配置来源

在仓库根目录：

```bash
source /opt/ros/humble/setup.bash  # 目标机使用实际安装版本，例如 jazzy
./agi_ros2/scripts/build.sh
source install/agi_ros2/local_setup.bash
```

脚本只选择 `agi_ros2`，生成目录是工作区 `build/agi_ros2`，安装目录是 `install/agi_ros2`；
不执行测试、不启动或刷写飞控。C++17、Eigen/acados 和原有依赖不变。
CM5/Jetson 需使用目标架构的 acados 库，不能复制 x86 二进制：

```bash
ACADOS_ROOT=/path/to/arm64/acados ./agi_ros2/scripts/build.sh \
  -DAGI_ROS2_GAZEBO=OFF -DAGILIB_ARM_CPU=cortex-a76
```

`cortex-a76` 是 CM5 选项；Jetson 根据实际 CPU 选择或省略该选项。
ARM64 默认不构建 Gazebo 适配器，核心三节点和 MAVLink/MSP 节点仍正常构建。

- `python3 agi_ros2/scripts/launch_realtime.py --normal` 加载源码 launch 和源码 `agi_ros2/config/`。修改配置后重启即可；
  修改 C++、Python 节点或消息后仍须重新构建安装。
- `ros2 launch agi_ros2 flight.launch.py` 加载安装包内 launch 和同包 `config/`；修改源码后重新安装。
- `runtime_config:=/absolute/path/simulation.yaml` 可以选择另一份同结构配置；启动日志打印最终绝对路径。
  相对轨迹、推力 CSV 和 bag 路径都相对该配置所在目录解析。
- 配置内直接包含 Pilot、机体、MPC/GEO、桥接和融合参数，不生成拆分的 Pilot/controller/quad YAML。
  `params_dir/pilot_config/bridge_config` 保留给旧直接节点入口，统一 launch 拒绝与新配置混用。
- `flight.launch.py`、`shadow.launch.py`、`msp.launch.py`、`mavlink_sensors.launch.py` 共享同一组装代码；
  后三者是诊断/影子薄封装，不拥有第三套参数。旧 `agilib/params` 继续供 standalone/历史工具使用。

配置段对应关系：

| 段 | 内容及读取者 |
|---|---|
| `flight` | 轨迹、推力模型及参数、shadow/diagnostic 开关、SITL 延迟实验、录包；launch 和输出节点读取 |
| `pilot` | 内嵌 `quadrotor` 和 `pipeline.controller.parameter_sets`；按 type 选 MPC/GEO 参数，输出端采用相同模型校验 |
| `bridge` | ACTUAL rates/deadband/min_check；本地输出映射和 SITL EEPROM 使用，硬件不回读核验 |
| `fusion` | IMU 噪声、初始化、导航质量门限及独立气压融合；launch 传给融合节点 |
| `output` | MSP UART；硬件仅发 override，诊断节点只排空接收 |
| `mavlink`、`navigation` | 传感器 UART/消息频率、高度/航向声明、原点和精度门限 |
| `evidence` | CH5/CH8 开关有效区间、围栏和电池时效；无 RX map/profile/override 读回依赖 |

数组请写为 `[x, y, z]`；Agilib 的现有 YAML 读取器不支持 PyYAML 默认的无额外缩进多行数组。

## 选择 MPC 或 GEO，以及对应参数

两份配置各自保留两组控制参数。`pilot.pipeline.controller.type` 是默认选择，仓库默认仍为 `MPC`；
`parameter_sets.MPC` 保存 MPC 权重，`parameter_sets.GEO` 保存 GEO 增益和倾角限制。
改变 type 时自动选取同名参数组，不需要手动改文件路径、复制参数或增加第三份 YAML。

```bash
# 仿真，任选一个控制入口；模拟器仍由 run.py 单独运行。
python3 agi_ros2/scripts/launch_realtime.py --normal controller:=GEO
python3 agi_ros2/scripts/launch_realtime.py --normal controller:=MPC

# 实机 GEO 影子计算；硬件仍默认 shadow，不发送控制帧。
python3 agi_ros2/scripts/launch_realtime.py --normal mode:=hardware controller:=GEO

# 参数与台架验证完成后，选择控制器并显式允许输出。
python3 agi_ros2/scripts/launch_realtime.py --normal mode:=hardware controller:=GEO shadow_only:=false

# 安装入口使用相同选项，读取安装包内配置。
ros2 launch agi_ros2 flight.launch.py mode:=hardware controller:=GEO
```

不传 `controller` 就使用配置中的 type；启动覆盖支持 `mpc/geo` 或 `MPC/GEO`。
控制与输出节点收到同一个选择，启动日志打印最终绝对路径和所选参数组。
`controller` 是只读启动参数，运行中 `ros2 param set` 会被拒绝；更换控制器必须停止原进程后重新启动，
重新完成预热和 AUTO low→high。禁止同时运行两个 flight 控制入口。
`run.py --ros2 --controller geo` 只把所选控制器写入其打印的独立 flight 启动命令，不代替启动控制节点。

GEO 使用位置/速度反馈、参考加速度和 yaw，输出与 MPC 相同的机体角速度＋质量归一化推力。
融合、参考捕获、MSP 映射、导航准入、50 次健康计算预热、100 Hz、8 ms 计算预算及输出期限共用。
它限制期望推力方向的倾角；这个限制不代表实际机体倾角在扰动下绝不会超过该值。

| GEO 参数，位于 `pilot.pipeline.controller.parameter_sets.GEO` | 含义 |
|---|---|
| `kpacc: [x,y,z]` | 位置误差到加速度增益，s⁻² |
| `kdacc: [x,y,z]` | 速度误差到加速度增益，s⁻¹ |
| `kpatt_xy`、`kpatt_z` | 姿态误差到 roll/pitch、yaw 机体角速度的增益，s⁻¹ |
| `p_err_max`、`v_err_max` | 逐轴参与反馈的位置误差上限 m、速度误差上限 m/s；不是围栏 |
| `max_tilt_rad` | 期望推力方向相对世界竖直轴的最大倾角，rad，必须在 `(0, π/2)` |
| `drag_compensation` | 当前 ROS2 路径没有电机 RPM，必须为 false；true 拒绝启动 |
| `filter_sampling_frequency`、`filter_cutoff_frequency` | 保留滤波参数，Hz；关闭补偿的最小模型路径不运行电机/加速度滤波 |
| `kprate` | 保留旧接口兼容；当前 Betaflight rates 输出不使用该增益，也不替代飞控 PID |

当前 rates/thrust MPC 与 GEO 的机体最小数据均为 `mass`、`omega_max`、`thrust_min/max`。`omega_max` 为逐轴 rad/s；
推力字段继续沿用单电机等效 N 的单位，两种控制器的总推力被限制在 `[4*thrust_min, 4*thrust_max]` N。
实机请根据所选推力映射和允许工作范围填写，而非直接把电机规格最大值当作测试范围；
table 模式的整个总推力范围应落在计划带载电压下的标定包络内，输出端拒绝表外值、不外推。
quadratic 模式的满输入推力是曲线尺度，也不自动成为控制器允许的推力上限。
惯量、力臂、kappa、电机转速/时间常数/推力多项式在这两种 ROS2 外环模型中均不加载，可以省略；
内部将未使用项标记为未知。Gazebo 的物理机体和旧内置动力学估计器仍需要自己的完整模型。

GEO 仍要求真实质量、可用的本地 RC/推力映射、导航/融合质量、围栏及实体授权。
配置里的 GEO 增益是调试起点，未通过本机体飞行验收；当前 rates 输出没有 jerk/角速度前馈和位置积分。
零/向下推力方向、无效四元数和姿态计算奇点会拒绝本周期并撤权。
MPC 参数保留在 `parameter_sets.MPC`，具体模型与权重见下一节。
选择 GEO 不会移除现有 acados 构建依赖。消息增加了控制器诊断字段，仿真机和伴随计算机需统一重编译。

## MPC：直接优化总推力和机体角速度

当前 MPC 的状态为 `x=[p(3),q(4),v(3)]`，输入为 `u=[c,ωx,ωy,ωz]`，
其中 `c=T/m` 的单位为 m/s²，三轴角速度为机体 FLU rad/s：

```text
p_dot = v
q_dot = 0.5 * q ⊗ [0, ω]
v_dot = R(q) * [0, 0, c] + [0, 0, -9.8066] + d_ENU
```

控制周期仍为 10 ms，预测 20 个 50 ms 区间，总时域 1 s。acados 直接给出本周期的 `c` 和 `ω`；
不再优化四个电机推力，也不再取下一预测状态的角速度作为当前命令。
控制节点把 `c` 乘真实质量转成总推力 N，输出节点查电压—RC 油门表，角速度通过 ACTUAL rate 逆映射交给飞控。
`Command.thrusts` 保持未知，避免下游误认为得到了电机分配结果。自定义旧电机直出桥（例如 MSP SET_MOTOR、Laird 单电机模式）
不能直接接这个新 MPC，必须有匹配的内环分配器；本次 ROS2 Betaflight 路径使用 rates/thrust 接口。
参考轨迹仍可提供位置、姿态、速度与角速度，
CSV 原机体推力先按源质量换算为 `c_ref`；未改动原 CSV 的时间、翻转或速度。
按本次要求，三条 CSV 统一保留 14 字段短表头；每个数据行仍保留原有 30 列（包括加速度、推力、jerk、snap），
不是标准的等宽命名表，需用项目轨迹加载器读取，不能依赖普通 DictReader 推断后 16 列名称。

这是一种**理想内环模型**：假设 Betaflight 能及时跟踪角速度与推力指令。
没有加入实测内环时间常数、通信纯延迟、电机迟滞或气动阻力，也不保证独立的总推力/角速度约束联合可实现。
因此它减少了外环的机械参数需求，但不能据此认定在真实机体上已具备 50 m/s 跟踪能力。
实机至少还要测量指令与实测角速度的阶跃响应、推力映射和端到端延迟；误差显著时再辨识并加入内环动态。

| `parameter_sets.MPC` 参数 | 含义 |
|---|---|
| `Q_pos_x/y/z` | 三轴位置残差权重 |
| `Q_att_x/y/z` | 四元数姿态的三维残差权重 |
| `Q_vel` | 三轴速度残差权重，标量或三元素数组 |
| `R_collective_thrust` | 输入 `c-c_ref` 的权重；其单位基于 m/s²，不能沿用单电机 N 的旧 R |
| `R_body_rates` | 三轴 `ω-ω_ref` 权重，三元素数组 |
| `exp_decay` | 时域阶段权重衰减，末端同样应用；1 表示不衰减 |
| `disturbance_compensation` | 启用外部 KF 估计的 ENU 加速度扰动，单位 m/s²，默认关闭，此时 `d_ENU=0` |
| `disturbance_hover_equilibrium` | 补偿开启且整个预测窗口均为定点悬停时，同时修正倾角与总推力参考，保留目标航向。默认关闭 |

KF 使用融合位置和速度校正，以实测姿态及输出节点确认下发的推力命令预测。估计量同时包含持续外力、
推力映射和内环跟踪误差。在仿真配置的 `pilot.pipeline.controller.parameter_sets.MPC` 中将两个开关设为
`true` 后重新启动，即可验证完整补偿。可在 `/control_diagnostics` 查看本周期实际送入 MPC 的扰动。

旧单电机 `R`、`Q_omega_*` 和 CoG 适配参数不再静默使用，加载时提示迁移。
ROS2 两份配置和仍保留的旧入口 MPC 文件已经同步迁移；没有新增第三套运行配置。
生成器为 `agilib/externals/acados_code_generator/drone_model.py`，重新生成和验证步骤见
[rate MPC 验证记录](RATE_MPC_VALIDATION.zh-CN.md)。更改求解器后所有使用此库的主机必须重新构建并安装。

## SITL：保持分层部署

终端 1，在开发机：

```bash
python3 betaflight_sitl/run.py
# 后续可使用 --no-build；--no-gazebo 关闭 GUI；--duration 限制模拟器墙钟运行时长。
```

只启动 Gazebo、Betaflight SITL、`gazebo_sensors`，不会启动 flight 或自动 ARM。
开发机若曾使用 `-DAGI_ROS2_GAZEBO=OFF` 构建，先执行
`./agi_ros2/scripts/build.sh -DAGI_ROS2_GAZEBO=ON`；CMake 会保留旧选项，
普通增量构建可能留下与当前 ROS 消息库不匹配的旧 `gazebo_sensors`。
ROS2 分支从 `config/simulation.yaml` 的 `bridge` 段写入并回读**隔离的 SITL EEPROM**。
如使用自选配置，同时给模拟器和控制机指定同一份配置内容：

```bash
python3 betaflight_sitl/run.py --runtime-config /absolute/path/simulation.yaml
python3 agi_ros2/scripts/launch_realtime.py --normal runtime_config:=/absolute/path/simulation.yaml
```

终端 2，在运行融合/控制/输出的主机：

```bash
python3 agi_ros2/scripts/launch_realtime.py --normal
```

默认 `mode:=sitl`、正常时效检查；实际轨迹由 `simulation.yaml` 的 `flight.trajectory` 决定，
需要捕获悬停时将其设为 `''`。不同主机共享 ROS_DOMAIN_ID 和 DDS 网络设置；
控制机 `simulation.yaml` 的 `bridge.host` 指向运行 Betaflight 的开发机 IP。
不要把运行于 CM5/Jetson 的联合仿真改成 hardware 模式；真实传感器来源才决定切换。
当前默认 `state.source: fc_fused`：Gazebo 虚拟传感器 → Betaflight SITL 内部估计器 →
TCP UART2（5762）MAVLink → `mavlink_sensor_node` → `fc_state_adapter_node` → 控制/输出。
ROS 不启动 `state_fusion_node`，也不把 Gazebo 真值作为控制状态。
`run.py` 仅给隔离的 SITL EEPROM 配置 MAVLink UART2；所选 ELF 必须包含
ODOMETRY 和 BF_ESTIMATOR_HEALTH_V1 支持，当前本地 `mavlink_odometry` 固件具备该支持。
首次更新后需重新构建 Gazebo 插件（运行 `run.py` 时不要加 `--no-build`）：
现有插件补丁已将物理加速度转换为加速度计比力，并按 SITL 虚拟加速度计的符号约定发送，
避免悬停时漏掉重力项而让 FC 垂直速度持续偏离。此处只修正仿真传感器输入，不修改 FC 滤波器。

MAVLink 接收器、FC adapter、控制和输出节点使用主机时间，并须共处同一 Linux 主机；
FC boot time 通过与实机相同的 TIMESYNC 映射，状态年龄、协方差与撤权检查不放宽。
Gazebo 可在另一台机器，此时把 `mavlink.device` 的 IP 和 `bridge.host` 指向仿真机。
`/ground_truth` 和 `/clock` 保留仿真时间，仅用于独立对照，不能与主机时间的 `/fused_state` 直接按时间戳相减。
FC 数据停流和会话重置仍按现有规则撤权。
SITL 固件的状态、观测年龄和 TIMESYNC 已统一使用主机单调时间；物理仿真时钟仍用于原有仿真调度。
虚拟 UART 按已配置波特率模拟 8N1 字节发送，避免 TCP 瞬发整帧时的延迟不对称触发未来样本拒绝。
TCP stream 创建与事件处理也已互斥，修复端口已监听却无法进入 CLI 的启动竞争。
这些修复在本地 Betaflight 源码中；`run.py` 只复制所选 ELF，不编译飞控固件。
更新固件源码后需重新构建，再运行模拟器（当前配置指向下列产物）：

```bash
make -C /home/sia/betaflight TARGET=SITL EXTRA_FLAGS='-DUSE_TELEMETRY -DUSE_TELEMETRY_MAVLINK' -j4
```

CLI 失败时，错误会给出隔离目录 `build/betaflight_sitl/runtime/betaflight/configure.log`，保留实际启动日志。
时效、协方差和撤权阈值未放宽；无需改为 ROS 仿真时间或添加固定延迟。
本机验证：连续 10 次 CLI 配置启动通过；AUTO 连续授权约 67 s，未来样本计数为 0，停止 SITL 后正常撤权。
FC 的本地位置原点由固件估计器建立，不保证与 Gazebo 世界原点重合；在线目标以 `/fused_state` 的 odom 为准。

如需在 ROS 端融合，复制 `simulation.yaml` 并把 `state.source` 改为 `mocap` 或 `ros_ekf`。
`mocap` 使用 Gazebo 发布的 `/sensors/mocap/pose`（`PoseStamped`，`world` 坐标系），
`ros_ekf` 使用模拟 RTK。两者均使用主机时间和飞控 MAVLink IMU。
配套 SITL ELF 需应用 [RC MAVLink 时钟补丁](../betaflight_sitl/rc_mavlink_clock.patch) 后用上面的命令重新构建，
并在 Betaloop 的 `config.txt` 中指向新 ELF。补丁让 `RC_CHANNELS_RAW.time_boot_ms` 与
`TIMESYNC` 使用同一时钟，避免仿真时钟漂移导致 RC 证据失效。
首次验证在同一主机运行以下三个入口，等终端 1 出现 `Betaflight SITL is ready` 再启动另外两个：

```bash
# 终端 1
python3 betaflight_sitl/run.py --runtime-config /tmp/simulation.yaml
# 终端 2
python3 agi_ros2/scripts/launch_realtime.py --normal runtime_config:=/tmp/simulation.yaml
# 终端 3，已 source ROS 和 agi_ros2 安装环境
ros2 run agi_ros2 sim_rc.py --ros-args -p runtime_config:=/tmp/simulation.yaml
```

`sim_rc` 把模拟遥控交给 `command_output_node`，由后者统一通过 UDP 9004 送入飞控。
飞控通过 TCP 5762 MAVLink 回传 CH5 ARM、CH8 AUTO、实际解锁状态及传感器数据。
AUTO 授权期间，输出节点将四个杆量通道替换为控制命令。撤权时，下一帧 UDP 恢复模拟手动杆量。
先观察未解锁时的 `/fused_state.estimator_ready`，再低油门解锁并等预热完成。
需要模拟动捕停流时，可设 `ros2 param set /gazebo_sensors drop_mocap true`。
机体参数和推力映射仍应对应各自真实/仿真机体，不能用配置相同来代替物理模型一致。

默认 `fc_fused` 的终端 3 使用：

```bash
source install/agi_ros2/local_setup.bash
ros2 run agi_ros2 sim_rc.py --ros-args -p use_sim_time:=false
```

随后在已 source 的终端操作：

```bash
ros2 topic echo /status
# 在另一终端逐项执行：
ros2 param set /sim_rc kill false
# 等 Betaflight 启动校准完成，AUTO 保持 false，低油门 ARM。
ros2 param set /sim_rc armed true
# fc_fused 在 ARM 后才具备水平融合；检查 /fused_state.fc_state_valid 和控制预热。
ros2 param set /sim_rc throttle 1420  # 仅当前仿真模型示例，不是实机油门
# 到达合适高度，确认 AUTO_STANDBY 后：
ros2 param set /sim_rc auto_switch true
# 撤销时先设好人工油门，再 AUTO low；KILL：
ros2 param set /sim_rc kill true
```

显式开启 `sitl_delay_test` 的 `ros_ekf` 模式使用 `use_sim_time:=true`。默认 FC 模式的模拟接收机
携带主机单调时钟和独立会话标识，沿用实机的开关有效性检查；RC 输入与输出传输仍是模拟接口。

需要 CSV 时在 `simulation.yaml` 的 `flight.trajectory` 填路径，或传 `trajectory:=路径`。
轨迹在**授权成功的 AUTO 边沿**对齐当前时刻、位置和航向；未 ARM、启动 AUTO high 或
故障恢复时不会提前消耗轨迹时间。恢复须健康预热并重新观察 AUTO low→high。

### AUTO 悬停后在线发点

先将仿真配置中的 `flight.trajectory` 设为 `''`，按上述流程人工起飞并切入 AUTO。
可以使用配置副本，通过 `--runtime-config` 和 `runtime_config:=` 传给模拟器与 flight；
空的 `trajectory:=` 启动参数不会清空 YAML 中已有的 CSV。
待当前位置距悬停参考不超过 0.2 m、速度不超过 0.2 m/s，再执行：

```bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  ros2 topic pub --once /go_to_position geometry_msgs/msg/PointStamped "{header: {frame_id: odom}, point: {x: 5.0, y: 0.0, z: 2.0}}"
```

同机运行 SITL 时，为这个 CLI 进程限制数值库线程数：`ros2 topic pub` 会导入 NumPy，
其默认线程池启动负载可能扰动仿真与飞控调度，触发 FC 状态超时撤权。
上述环境变量只影响本次命令，不改变控制器或时效门限。发布端打印 `publishing #1`
不代表目标被接受；以控制日志的 `go_to_position accepted` 和持续有效的输出授权为准。

目标是 **odom ENU 绝对位置**（x 东、y 北、z 上，单位 m），不相对 AUTO 捕获点偏移；
例如 `z=2` 是 odom 原点以上 2 m，不是相对当前高度增加 2 m。消息时间戳不参与规划，可省略。
有水平位移时，先保持起点位置，沿最短角度平滑转向 `atan2(目标y-起点y, 目标x-起点x)`，
再沿直线移动，到点后持续保持目标位置和末端航向。水平位移不超过 1e-6 m 视为数值上的竖直段，
保持原航向；零位移同样保持。起点取当前悬停参考，用实际状态核对上述稳定条件。
仿真与实机共用 `ControlNode → HardwarePilot → CapturedReference → MPC/GEO → command_output_node`，
传感器来源、时钟及 UDP/UART 传输按模式适配；命令不会自动 ARM、起飞或获取 AUTO 授权。
转向和平移均复用 `MinSnapTrajectory` 的完整 Setpoint。转向 yaw 为起终角速度、角加速度均为零的五次多项式；
转向时长为 `max(1.875*abs(最短转角)/pilot.quadrotor.omega_max[2], 1.5 s)`，
其中 1.875 是该多项式的峰值角速度系数，无需转向则省略转向段。
平移由平滑加速、可选匀速、平滑减速三个 MinSnap 段组成，连接处 p/v/a/j 连续。
`pilot.go_to_pose_max_vel`（默认 2.0 m/s）限定峰值速度，距离足够时即巡航速度；
`pilot.go_to_pose_max_acc`（默认 1.0 m/s²）限定正常加速与减速的加速度峰值。
距离 D 下采用 `V=min(Vmax,sqrt(Amax*D/1.875))`、`Ta=1.875*V/Amax`、`Tc=max(0,D/V-Ta)`；
短距离降低峰值并省略巡航。平移总时间 `2*Ta+Tc` 不足 1.5 s 时，同倍率延长时间并反比例降低速度。
零位移生成合法定点保持。总时间另加前置转向时间，现有 yaw 上限不变。
旧通用 `Pilot::goToPose` 仍使用 `go_to_pose_mean_vel`；ROS2 在线选点不再读取该参数，也不做旧参数回退。
暂停仍使用原 `brake_deceleration` 算法，不受正常平移 `max_acc` 约束。
转向或平移尚未结束时拒绝新目标，不排队；参考段结束后仍须实际速度和位置误差满足上述条件，
才可在同一次 AUTO 中接收下一目标，不增加等待时间或新的授权门槛。
实机仍检查已配置的 odom 围栏，正常授权、时效和故障撤权检查继续生效。

控制日志的 `go_to_position accepted` 表示本周期规划与控制检查通过；
`segment ended; holding target` 仅表示参考段结束。应继续检查 `/reference` 为目标位置、
`/computation_status` 为 `online target stable hover`，并确认 `/output_status.override_active`。
SITL 可额外用 `/ground_truth` 验证真实仿真运动；撤权会清除在线目标，恢复 AUTO 后不会重放。

已构建并 source ROS/安装环境后，可运行保留的 **ROS EKF** 到点回归（占用本机 SITL 端口，输出目录须不存在）。
连续复测前确认没有其他模拟器占用 TCP 5761/5762 和 UDP 9004：

```bash
ROS_DOMAIN_ID=94 ROS_LOCALHOST_ONLY=1 GZ_PARTITION=agi_online_goal \
  python3 agi_ros2/tests/test_sitl_go_to_position.py --output /tmp/agi_online_goal_check
```

在同一测试命令加 `--state-source mocap`，可验证动捕到点、停流撤权、恢复后的新 AUTO 边沿和 KILL。

脚本使用真实 `sim_rc` 的参数服务执行上述开关顺序，实际调用本节发点命令；
配置副本选择 `ros_ekf` 并清空 CSV，保留正常时效检查，记录 rosbag、状态 CSV 和 `result.json`。
它检查目标参考、连续输出授权、末尾三秒的融合位置及 Gazebo 真值误差/速度，以及 KILL 撤权。
加 `--state-source fc_fused --yaw-chain` 可验证 FC 状态链、三个连续目标，以及先转向后移动和末端航向保持。
状态停顿的 CPU 耗时定位、共用 EKF 优化和完整到点复测结果见
[2026-10-30 验证记录](analysis/sitl_runtime_stall_20261030/README.md)。

验证默认 FC 状态源的 yaw 整条链路时，使用以下扩展回归：

```bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
ROS_DOMAIN_ID=94 ROS_LOCALHOST_ONLY=1 GZ_PARTITION=agi_yaw_check \
  python3 agi_ros2/tests/test_sitl_go_to_position.py --state-source fc_fused --yaw-chain \
  --output /tmp/agi_yaw_chain_check
```

它检查正负 yaw 杆量对应的 Gazebo/FC 角速度和实际航向变化，再切 AUTO，依次到达
`(5,0,2)`、`(5,5,2)`、`(0,0,1)`，每点持续稳定 15 秒，检查全程航向误差及授权。
脚本发点使用 `--once -w 2` 等待控制节点和录包节点建立订阅；仍以控制端接受事件为准。
FC 与真值时间戳属于不同时钟域，测试用共同接收时间配对，位置比较使用悬停时捕获的原点差。
SITL 必须配套重编译修正后的 Betaflight ELF，详见 [yaw 坐标约定](../betaflight_sitl/README.md#betaflight-内环增益)。

`flight.sitl_delay_test` 默认 false。保留的延迟实验需在共享仿真配置中同时设置
`state.source: ros_ekf` 和 `flight.sitl_delay_test: true`，并让 `sim_rc` 使用仿真时间。
该实验沿用原有仿真传感器和 UDP 控制链：
取消多项年龄/耗时/停流检查并重发旧命令，不能用该运行结果作为严格保护验收。
hardware 模式拒绝启用此开关。旧独立控制器仍可用 `run.py --no-ros2`。

### 电脑地图地面站

见 [地面站部署与使用说明](MAP_UI.zh-CN.md)：运行 `ros2 run agi_ros2 map_ui.py`，
打开 `http://127.0.0.1:8080` 即可在线查看地图，页面内选区域下载、切换离线地图。
无需注册地图 API；默认保存到 `~/.local/share/agi_ros2/maps/`，兼容已有栅格 `--mbtiles`。
控制主机显示遥测转发默认位置 5 Hz、普通状态 1 Hz，支持运行中改频率、真实目标反馈和跨机 DDS。
UI 与转发独立启动，不加入 flight launch。

### WGS84 + MSL 在线目标（FC 状态源）

新增相对 topic `go_to_geographic_position`（根命名空间为 `/go_to_geographic_position`），
类型 `agi_ros2/msg/GeographicGoal`，字段 `latitude`、`longitude`（WGS84 degree，北/东正）及
`altitude_msl`（绝对 MSL m）。不是椭球高、离地高度或相对当前位置增量。

必须使用配套新固件导出的 `/navigation/origin`，并匹配当前 FusedState 的 receiver session、
完整 FC reset 和快照时间。原点是 FC 的 armLocationGps、实际 GPS_cosLat 与独立 gpsAltOffsetCm，
不是 AUTO 捕获位置或旧 ROS EKF 的平均原点。转换后的绝对 ENU 目标共用上述全部受理和执行行为。
缺少有效原点只拒绝地理目标，本地 `/go_to_position` 和 CSV 继续按原条件工作。
协议、数值和生命周期见 [FC 地理原点说明](MAVLINK_FC_FUSED.md#fc-地理原点与在线目标2026-11-01)。

在隔离 SITL 中从真实 FC 原点生成两次地理目标并验证转向、平移和持续悬停：

```bash
source /opt/ros/humble/setup.bash
source install/agi_ros2/local_setup.bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
ROS_DOMAIN_ID=94 ROS_LOCALHOST_ONLY=1 GZ_PARTITION=agi_geographic_check \
  python3 agi_ros2/tests/test_sitl_go_to_position.py --state-source fc_fused --geographic \
  --output /tmp/agi_geographic_check
```

输出目录必须不存在；脚本会记录真实 origin、地理发布命令、预期 ENU、状态/health 频率、
转向参考、悬停误差及 rosbag。发布经纬度从本次仿真原点产生，不把任意地理地点作为实机目标。
`pending=true` 只表示已转换入槽，tick 最终接受仍记录 `go_to_position accepted`。
正常硬件启动命令保持不变：
`python3 agi_ros2/scripts/launch_realtime.py mode:=hardware shadow_only:=false bench_fixed_gps:=false`。
需要同步更新 Betaflight 固件、ROS 消息生成产物及节点；本次不执行实机启动或刷写。
MSL 对齐是 FC 坐标定义的一致性，不是对 GNSS 海拔/融合绝对精度的承诺。

## CM5 实机：诊断、影子、悬停

OptiTrack 可以作为树莓派 EKF 的导航观测源。先在树莓派上确认桥接 topic 的
消息类型和速率，再用影子模式检查融合结果：

```bash
ros2 topic info /cm5/pose -v
ros2 topic echo /cm5/pose --once
ros2 topic hz /cm5/pose
ros2 topic delay /cm5/pose
python3 agi_ros2/scripts/launch_realtime.py --normal mode:=hardware state_source:=mocap shadow_only:=true
```

用 `mocap_topic:=/实际话题` 或配置项 `state.mocap_topic` 指定其他名称。
默认输入为 `geometry_msgs/msg/PoseStamped`，`frame_id=world`，坐标单位为米，
Z 向上，机头朝 +X 对应 yaw 为零。融合节点让本地 `odom` 使用相同原点和轴向。
飞行中 EKF 用 IMU 和位置观测估计速度，初始化时用短时间内的位置变化检查机体是否静止。
位姿没有协方差字段，默认观测标准差为 0.02 m 和 0.02 rad，可用
`fusion.mocap_position_stddev_m` 和 `fusion.mocap_yaw_stddev_rad` 调整。

如果桥接端提供 `nav_msgs/msg/Odometry`，设置 `state.mocap_message_type: odometry`。
该模式默认订阅 `/sensors/mocap/odometry`，要求父坐标系 `odom`、子坐标系 `base_link`，
以及有效的位置、yaw、线速度协方差。融合节点把线速度和协方差旋转到场地坐标。

桥接端把采样时间映射到树莓派 ROS 系统时间写入 `header.stamp`，并在跟踪无效时停止送出有效帧。
动捕模式下，融合、控制和输出节点共用 `state.mocap_observation_delay`（秒，默认 0.05）。
可先从记录的采样到达延迟判断窗口是否合适。GNSS 使用 `fusion.observation_delay`。
动捕的 XY、高度与 yaw 创新门槛分别由 `fusion.mocap_position_nis_threshold`、
`fusion.mocap_height_nis_threshold` 和 `fusion.mocap_heading_nis_threshold` 设置。
硬件配置值分别为 16.0、12.5、12.5。旧配置缺少动捕专用项时沿用对应的 `navigation_*` 参数。
输出节点直接检查 `/fused_state` 的动捕就绪标志、状态采样和发布时间，并从 `/health` 获取飞控 IMU、电池和链路等证据。
在 `/fused_state` 查看 `navigation_ready` 和 `readiness_reason`。影子检查包括三轴平移、原地转向和遮挡，
以及按场地坐标设置围栏。场地原点或刚体安装定义改变后需重启估计器并静止初始化。
硬件也可用 `state_source:=gnss` 选择原有 ROS GNSS 融合，`ros_ekf` 仍是该路径的兼容写法。

硬件入口不再以 NTP 同步状态阻止启动，也不自动修改系统校时服务。
采用开机联网校时、测试期间关闭自动校时的流程，见[实机测试前校时](MAP_UI.zh-CN.md#实机测试前校时)。
运行中的时钟跳变保护、飞控 TIMESYNC 和原有控制准入检查保持不变。

最新的 16:30 校准后飞行包见
[IST8310 航向、GPS 精度与时钟跳变分析](analysis/hardware_flight_20260924_163013/README.md)。
航向已全部有效；操作者确认真北一致、飞控已补偿磁偏角，故本地配置已声明航向确认，ROS 修正量为 0。
该包的运行配置仍为未知高度基准并报告旧版解析错误，且存在约 36.149 s 的系统时钟前跳；
下一次先同步 CM5 的配置与安装代码、处理时间同步和模式/profile 匹配，再完成未解锁静止初始化。
这组数据已完成[原生 EKF 离线实验](analysis/hardware_flight_20260924_163013/offline_ekf/README.md)，
附轨迹图、CSV 与可复算 notebook；在明确高度/初态重建假设后，末段仍出现连续拒绝 GPS 更新和明显偏离，
尚不能据此确认定位正确。[时钟与 PID profile 说明](analysis/hardware_flight_20260924_163013/offline_ekf/clock_and_profiles.md)
列出了目标机排查及启动同步步骤。

2026-09-24 的手持行走诊断包已分析，见
[本机实测配置、阻塞项与下一轮录包步骤](analysis/hardware_diagnostic_20260924/README.md)。
`hardware.yaml` 已按操作者信息补入 0.734 kg 质量，按 MSP 回读补入 ACTUAL rates，
并选择配套固件的 MSL 高度。该包没有有效航向、导航原点或已初始化的融合状态；
剩余模型、导航门限及实体授权条件仍未满足，下一步继续进行拆桨地面诊断。

先在 `hardware.yaml` 填写 `output.device` 与 `mavlink.device`，使用两条独立 UART，
不能是同一设备的两个软链接。飞控连接及 MAVLink 时间/单位细节见 [MAVLINK_SENSORS.md](MAVLINK_SENSORS.md)。

1. **模型尚未准备好时读取实机数据：**

   ```bash
   python3 agi_ros2/scripts/launch_realtime.py --normal mode:=hardware diagnostic_only:=true
   ```

   启动 MAVLink、GNSS adapter、融合、MSP monitor、证据节点，不构造控制器、不启动输出节点，
   不发送任何 MSP 帧。MAVLink 状态/遥控/电池可先读；航向、高度或静止初始化条件未满足时，
   本地导航/融合会继续报告等待原因。此时没有 output_status，health 不会假装整条飞行链已就绪。

2. **所选控制器的真实模型填完后运行影子计算：**

   ```bash
   python3 agi_ros2/scripts/launch_realtime.py --normal mode:=hardware
   # 等价只读封装，仍读取同一hardware.yaml：
   # ros2 launch agi_ros2 shadow.launch.py
   ```

   hardware 默认 shadow。核心三节点与 MAVLink/GNSS/evidence 合共六个节点，另有气压静态 TF；输出节点仅排空 MSP 接收，不发送任何查询。
   `shadow.launch.py` 即使接到 `shadow_only:=false` 也拒绝，运行中不能切换只读参数。
   table 模式推力表可暂缺；quadratic 模式仍检查其参数。真实机体模型不可缺；
   详见 [SHADOW_EVALUATION.md](SHADOW_EVALUATION.md)。

3. **机体模型、所选推力映射、质量门限和遥测全部就绪后，显式启用输出入口：**

   ```bash
   python3 agi_ros2/scripts/launch_realtime.py --normal mode:=hardware shadow_only:=false
   ```

   CM5 若出现控制线程被普通系统任务抢占、引发 `IMU stale/future`，可使用可选的实时调度入口：

   ```bash
   sudo -v  # 已配置免密 sudo 时可省略
   python3 agi_ros2/scripts/launch_realtime.py mode:=hardware shadow_only:=false bench_fixed_gps:=true
   ```

   上述命令仅用于拆桨台架，`bench_fixed_gps` 使用合成静止导航。正常真实 GNSS 运行时省略此参数。
   入口只给本次启动的四个 C++ 节点设置 `SCHED_FIFO`：MAVLink 主线程 30、融合 25、输出 20、控制 15，
   四节点的辅助线程为 5；也会检查并设置后来创建的辅助线程。ROS 节点仍由当前用户运行，只有 `chrt` 使用 sudo。
   10 ms IMU 时效、8 ms 控制计算预算及其他安全门限保持不变；不修改 CPU 调频或系统永久配置。
   已有节点运行、权限不足、设置失败或节点退出时会拒绝启动或停止本次启动的节点，Ctrl-C 也会清理节点。
   此入口要求明确传入 `mode:=hardware`，其余参数直接传给源码 `flight.launch.py`。退出后进程调度设置随进程消失，
   在入口脚本后加 `--normal` 即可恢复普通调度。实时调度改善本机时延，不替代拆桨验收、负载测试及实飞前验证。

   这仅允许程序在证据满足时发送四通道 AETR，不会 ARM。静止、未解锁时先完成原点和 IMU 初始化；
   观察导航/估计/配置/推力/围栏就绪以及 50 个健康控制预热周期；人工起飞到目标高度，
   在实体 AUTO low 状态确认 AUTO_STANDBY 后切 high。空轨迹捕获当前三维位置和 yaw 悬停。
   退出 AUTO、CH5 请求降低、FC 实际解除解锁、遥测失效或导航/控制/输出故障时停止 Override；恢复需新的健康 low→high。
   实体接收机的当前 AETR、飞控模式及 failsafe 决定停止 Override 后的真实行为。

单独检查时可用 `msp.launch.py`（只读 monitor）或 `mavlink_sensors.launch.py`，均读同一 hardware 配置。
完整 flight 已独占这两条串口，不应同时再开诊断节点。原有 bench 固定 RC 能力仍在
`betaflight_msp_node` 直接入口，需要显式 `mode:=bench` 和 `props_removed:=true`；不属于飞行 launch。

## 实机配置必须填写的数据

不能把零占位替换为 Iris 参数来绕过检查。启动聚合报告不合法模型字段；真实模型缺失时请使用 diagnostic。
当前 MPC/GEO 外环的机体必填项只有质量、机体角速度限制及推力限制。
串口、飞控、导航、标定及授权数据仍然共用；未参与外环的机械参数不作为启动占位。

| 位置 | 单位/来源 |
|---|---|
| `pilot.quadrotor.mass` | 含电池/负载的起飞总质量，kg |
| `thrust_min/max` | **每电机等效**推力界限（N）；总推力范围为四倍，需落在所选映射范围和实际允许工作范围内 |
| `omega_max` | MPC 约束/GEO 输出限幅的机体角速度上限，rad/s；不能超过实际 rate/profile/机体能力 |
| `bridge.center_rate_deg_s/max_rate_deg_s/expo_percent` | FC ACTUAL rate 三轴参数，deg/s、deg/s、%；用于本地角速度→RC 转换，硬件不核验 FC profile |
| `bridge.deadband/yaw_deadband/min_check` | 本地 RC 转换参数；硬件不执行 readback 核验 |
| `flight.thrust_model` | `table` 或 `quadratic`；旧配置省略时为 `table`，当前 hardware 配置选 `quadratic` |
| `flight.thrust_table` | `table` 模式实测电压—RC 油门—**全机总推力 N** 表的路径，格式见下 |
| `flight.thrust_quadratic.thrust_factor` | `quadratic` 模式的无量纲系数 k，有限且在 `[0,1]` |
| `flight.thrust_quadratic.max_total_thrust_n` | `quadratic` 模式的满输入**全机总推力 N**，有限且大于零 |
| `mavlink.altitude_source` | 确认后填 `msl` 或 `ellipsoid`；默认 `unknown` 不提供可用三维高度 |
| `navigation.heading_confirmed/heading_correction_rad` | 确认绝对航向来源与安装方向后声明；修正量加在 ENU 航向上，rad |
| `navigation.fc_declination_applied` | 记录 FC 是否已经处理磁偏角，避免重复修正；本身不授予导航健康 |
| `navigation.max_horizontal_accuracy/max_vertical_accuracy/max_velocity_accuracy` | 允许的接收机报告精度，m/m/(m/s)；任一为 0 表示未配置，不授权 |
| `fusion.max_horizontal_position_stddev/max_vertical_position_stddev/max_velocity_stddev/max_heading_stddev` | 与当前状态同历元的预测标准差上限，m/m/(m/s)/rad；0 表示未配置，不授权 |
| `evidence.geofence_min/geofence_max` | 本地 ENU 包围盒，m；每轴 min<max，包含原点和预定悬停范围 |
| `evidence.aux_low/aux_high` | 固定 CH5 解锁请求、CH8 AUTO 的有效区间，当前 `[1875,2100)`；不读取 CH9 |

硬件 `bridge.host/port/hover_throttle/motor_idle` 仅为既有映射类型的兼容字段；
硬件油门使用所选 table 或 quadratic 模型；SITL 继续使用原有平方根/悬停油门模型。
MPC 权重只是起始调参值，未经过真实机体飞行验收。

### 二次推力近似模式

当前 `hardware.yaml` 使用以下估算，`shadow_only: true` 及尚未填写的控制上限保持不变：

```yaml
flight:
  thrust_model: quadratic
  thrust_table: ''
  thrust_quadratic:
    thrust_factor: 0.40251008516360376
    max_total_thrust_n: 87.5145446
```

公式为 `T = Tmax * ((1-k)*u + k*u*u)`，T 是控制器期望的全机总推力 N，u 是 `[0,1]` 的归一化油门。
令 `q=T/Tmax`，反解为 `u=2*q/((1-k)+sqrt((1-k)^2+4*k*q))`；零推力直接返回零，
再用 `RC=round(min_check+(2000-min_check)*u)` 转为 RC 油门。
负推力、非有限推力或超过 Tmax 时拒绝输出，不夹紧也不自动切换到另一模型。

系数来自用户提供的厂家**单电机**数据 `50%→891 gf`、`100%→2231 gf`，厂家测试电压、
桨和电调条件尚未独立核验。结合零输入零推力假设，单电机拟合为 `F=1333*u+898*u*u` gf；
假设四套动力一致，得到 `k=898/2231`、`Tmax=4*2231*0.00980665=87.5145446 N`。
暂将厂家电调归一化输入近似视为 Betaflight 归一化油门，未补偿怠速、油门曲线或限幅差异。
`min_check=1050` 时，u 的 `0/0.5/1` 对应 RC `1050/1525/2000`；734 g 水平悬停估计
`u≈0.126824`、RC≈1170，处于厂家两测点以下，依赖零点和低油门外推假设。
Tmax 是模型尺度，不自动填入 `pilot.quadrotor.thrust_max`，也不构成实际飞行推力上限。

quadratic **不做电压补偿**，不解析或读取残留 `thrust_table` 路径；输出仍要求电池电压有效、
有限且为正。证据节点在电池缺失或过期时撤销电池有效性，新 health 心跳不会刷新旧电池数据。
因此改变有效电压不会改变此模型的油门结果，电压数据失效仍会阻止输出。

只有选中的模型参与参数校验。硬件模式下，两种模型的要求分别为：

- `thrust_model: table`：真实输出（`shadow_only: false`）必须提供有效实测 CSV 表；
  影子计算（`shadow_only: true`）可以不提供表。可用 `thrust_model:=table` 启动覆盖。
- `thrust_model: quadratic`：真实输出和影子计算都不需要 CSV 表，只校验二次模型参数，
  不读取 `thrust_table`。模型参数有效时映射可就绪，真实输出仍须满足其他控制与健康条件。

quadratic 仅用于 hardware，SITL 显式选择它会拒绝启动。
直接启动输出节点时的对应只读 ROS 参数是 `thrust_model`、`thrust_quadratic.thrust_factor`、
`thrust_quadratic.max_total_thrust_n`；选择器和数值在启动后不能改变。

授权使用 `thrust_mapping_ready`，经 OutputStatus → Health → 控制证据传递；
`thrust_calibrated` 保留原 table/SITL 语义，quadratic 估算始终为 false。
OutputStatus 的 `thrust_model/thrust_model_source` 分别报告 `quadratic/manufacturer_estimate`、
`table/measured_table` 或 `sitl/simulation`，映射就绪不能解释为实测标定完成。
这些消息字段更新后，所有相关 ROS 节点及消息包须统一重编译、重新 source 后使用。

### 实测推力表模式

推力 CSV 是纯数字矩形网格，不带字符串表头：

```text
0,PWM_1,PWM_2,...,PWM_n
电压_1,总推力_11,总推力_12,...,总推力_1n
电压_2,总推力_21,总推力_22,...,总推力_2n
...
```

这里的中文/符号是格式说明，实际文件必须填写数字。至少两个正电压与两个 PWM；电压和 PWM 严格递增，
PWM 在 1000～2000；每个电压行推力非负、有限且严格随 PWM 增长。查表按电压和推力插值；
电压或指令超出测量范围就拒绝输出，不外推，不静默截断。表内必须覆盖实际电池电压和所需悬停/纠偏推力。

CSV 的 PWM 列实际是发给 Betaflight 的 **RC 油门通道值**，不是电调 PWM/DShot 输出。
单电机推力台的电调输入不能直接当作这列：必须标定同一 FC 油门曲线、限幅、怠速与混控设置下的
RC 输入到全机总推力关系。以克力记录时用 `N = gf × 0.00980665`；只有测量对象是单个电机且
已经确认四套动力一致、整机映射成立时，才可用单电机结果乘 4。整机称重/总推力测量不能再次乘 4。
在实验记录中保存电机、桨、电调/固件、电池与负载、测量电压、测量对象和夹具、FC 版本/profile、
油门曲线/限幅/怠速/混控设置及单位换算。CSV 不添加文字元数据行；配置变更后重新确认表是否仍适用。

## 硬件遥测、授权与输出故障

硬件 MAVLink 同时请求 `RC_CHANNELS_RAW`、`HEARTBEAT`、`SYS_STATUS` 各 25 Hz，
`BATTERY_STATUS` 2 Hz；`fc_fused` 和 `ros_ekf` 都处理这些消息。
`/sensors/fc/telemetry` 保存八通道 RC、实际 armed、系统传感器位和原始电池单位，
各分量独立保留 FC 时间（仅 RC）、本地接收时间及会话。此主题随全话题录包保存。

`msp_evidence.py` 保留可执行文件名，节点名为 `hardware_evidence`，仅由 MAVLink 提供硬件
`/authority` 和 `/health` 遥测来源。CH5 是解锁请求，实际 armed 由 HEARTBEAT 确认，CH8 是 AUTO；
开关高区间由 `evidence.aux_low/aux_high` 指定，当前 `[1875,2100)`，不读取 CH9。
输出同时要求 CH5 请求和实际 armed。SYS_STATUS 传感器位不证明校准完成；
HEARTBEAT 的 CRITICAL 可报告已解锁 failsafe，但现有消息不能完整判断未解锁时 RXLOSS。

RC、HEARTBEAT、SYS_STATUS 各自 500 ms 超时；电池 1.5 s。RC 使用 TIMESYNC 映射的 FC 时间，
其余消息没有 FC 发送时间，使用本地接收时间。快照发布、健康汇总和地面站转发均不刷新旧数据年龄。
故障、FC 重启或会话变化后，需要新的有效 AUTO 低→高；不能把失效消息当成物理低边沿。
主电池 BATTERY_STATUS 的有效新鲜电压优先，否则使用 SYS_STATUS 的有效电压；
默认剩余量 100% 不证明电池存在，未知电压保持 NaN 并阻止输出。

硬件不查询配置、通道映射、模式范围、profile 或 override 参数；`Health.config_verified=false`
明确表示未核验，本地硬件策略不依赖它。保留本地角速度/推力映射检查、估计器、围栏及命令时效保护。
飞控配置由操作员管理，本次修改不写 CLI、EEPROM 或固件。

MSP 硬件只发送四通道 `MSP_SET_RAW_RC`，持续非阻塞排空 ACK。AUTO 退出、CH5 降低、实际解除解锁、
遥测失效或控制故障会停止发送，飞控侧既有 override watchdog 负责回退；这里不读回确认其参数。
写入期限、部分写入、负 ACK 和串口故障诊断保留；发送故障锁存，AUTO 切换不能清除故障。
正常 ACK 不新增“必须应答”门控。`msp.launch.py` 只排空接收，不发送查询或授予控制权限。
显式 bench 工具保留独立的查询和拆桨参数要求。

## 融合、时效与故障定位

MAVLink IMU 为 `base_link` FLU specific force（m/s²，静止水平约 +g）与角速度（rad/s）；
GPS 配对观测经 GNSS adapter 转成固定本地 `odom` ENU。ENU yaw 从东轴逆时针为正。
真北/磁偏角确认、有效速度及高度基准不可用时，不伪造零速度/高度/航向。
原点默认从 3 秒、至少 30 个独立静止导航样本建立，速度上限 0.3 m/s。

本轮悬停要求已确认的磁航向。FC `trust_mag=ON` 与 `navigation.heading_confirmed=true`
都依赖操作者确认真实磁罗盘的方向、偏置、磁偏角和真北一致性；默认不会替操作者确认。
配套固件仅在 MAG 存在、trust 声明成立、不处于校准过程、磁采样和磁航向校正新鲜有效时，
才输出有效 MAVLink 航向，否则 `hdg=UINT16_MAX`。固件没有持久化的“标定质量合格”布尔证据；
“校准流程已结束”也不代表标定成功。这些运行检查不能自动证明磁标定质量，COG 也不能替代静止机头航向。

GNSS 融合在已确认、未 ARM 的实体授权下采集静止 IMU，默认至少 3 秒/1000 样本；
检查陀螺偏置/方差、加速度方差和重力模长。初始化只确定初始倾角、gyro bias 与导航状态；
不会声称完成六面加速度标定。随后 `EkfImu` 传播 p/v/q/bias，用原始测量时间进行 GPS/航向更新，
检验各分量创新和当前预测协方差。初始化要求 30 次连续接受；已经就绪后的恢复默认要求 5 次普通门控接受，
并同时满足原始/已接受导航的新鲜度、航向可信性与当前协方差上限。仅一次非航向拒绝允许有界短时预测；
连续拒绝、航向拒绝/缺失或年龄/协方差超限立即撤销就绪。恢复不重置位置、姿态或强制接受观测；
实际输出仍须重新完成新鲜实体 AUTO low→high。不能自然通过创新门控的长期失配保持无效。
当前状态和协方差共同预测，缓存与延迟后验分开，观测提交后重新计算预测；旧 state-only API 保留原查询路径。

硬件默认同时请求 40 Hz 绝对气压并启用 `fusion.baro_enabled`。气压在静止窗口与本地高度
对齐后，通过独立一维创新门限和参考偏差状态融合。硬件默认
`fusion.height_fusion_mode: baro_gnss_weighted`：IMU 预测、气压主导相对高度、GNSS 高度低权重辅助，
GNSS 垂直速度独立融合。水平位置、水平速度、航向、高度、垂直速度分别检查创新，自由度为 2/2/1/1/1；
99.9% 门限分别为 13.8155/13.8155/10.8276/10.828/10.828。全部判据使用共同先验，接受行联合提交一次 Joseph 更新。
四维水平 NIS 只用于诊断，不再用原五维门限将坏航向连带扩展为整组拒绝；慢变航向误差仍不能靠门限识别为真值。
相对高度坐标中的参考偏差保持固定，并保留参考相关协方差，避免自由偏置吸收两种高度的分歧。
GNSS 提供初始高度基准；气压不可用时恢复常规 GNSS 高度权重。RTK 保持原三维融合行为。
GNSS/气压按采样时间进入有界排序缓冲，默认等待 0.20 s 后更新，IMU 继续预测当前状态。
气压正常时，GNSS 单个垂向组拒绝不会连带丢弃水平观测；气压失效后，GNSS 水平、高度和垂直速度
均接受才解除垂向恢复阻塞，再重新积累连续就绪次数。`/fusion/baro/status` 记录各组创新、实际方差和接受时间。
新模式的普通断流保留参考，同会话恢复使用原参考重新检查；明确无效源、会话/时钟变化或 EKF 重置撤销参考，
重建仍要求未解锁且静止。导航高度方差与相对高度方差分别报告，后者不替代原就绪门控。
未配置新模式时，旧 `gnss_use_baro_height=false/true` 分别保留原三维融合/气压主导且排除 GNSS z、vz 的行为。
配置单位、参考不确定度、会话重置和 shadow 验证见
[气压高度融合](SHADOW_EVALUATION.md#气压高度融合)。初始参数与零杆臂近似尚未经过实机标定。

EKF 运行参数也只在 `fusion` 段：`ekf_process_*_variance` 对应位置、四元数姿态、速度、
陀螺与加速度偏置过程噪声；`ekf_initial_*_variance` 对应初始姿态及两类偏置协方差。
姿态数组为 4 个四元数分量，其余为 3 轴。硬件显式使用 `ekf_process_noise_model=continuous_psd`：
`imu_*_variance` 是连续白噪声谱密度，单位为加速度/角速度平方乘秒；`ekf_process_*_variance` 是状态方差率（/s），
两类偏置项为随机游走方差率。旧硬件值乘原 0.0001 s 子步仅保持原名义噪声预算，不代表完成噪声辨识。
`ekf_integration_step=0.001` 控制数值积分，不改变 PSD。未显式选模型的旧配置仍用 `legacy_dt2`，禁止直接套用未迁移参数。
`ekf_initial_*_variance` 仍是初始方差；初始位置/速度协方差采用首个导航观测，气压偏置原 m²/s 参数不作上述迁移。
不再额外加载 `agilib/params/ekf_imu.yaml`；诊断应核对当前 profile 的实际参数。

普通 GNSS 的 `rtk_fixed`、`synchronized`、旧 `imu_calibrated/converged` 不伪置为 true。
硬件通过独立的 `imu_ready/estimator_ready/navigation_ready` 和精度/配置/推力/围栏证据授权；
固定源策略由本地只读 `navigation_source=gnss` 决定，命令消息不能切换策略。
TIMESYNC 是近似时钟对齐，仍包括 FC 滤波和 GPS 串口/解算延迟，不等于 PPS 测量同步。

显式 no-fix、时钟失效或源会话重置会传播导航失效事件；原点建立后，GNSS adapter
发布 `LocalNavigation.observation_valid=false`，融合立即发布撤销 readiness 的状态，控制下一周期撤销授权，
输出收到撤销命令即复查。证据节点继续发布融合 readiness 诊断。不会继续把旧好定位保留到 300 ms 才失效。
失效事件使用本地检测时间，不刷新最后有效 GPS/IMU 的采集时间；完全停流仍由年龄检查处理。
实际撤销包含 ROS 调度、消息传递与飞控回退时间，不能解释为物理零延迟。
无效航向或部分速度分量保留可用位置/速度观测；缺失分量为 NaN，不伪造零值。缺失/拒绝的航向不授予控制就绪。
入口重排队列允许最多 10 ms 的轻微未来导航/气压历元，但须等待 IMU 覆盖才可更新；它不是控制授权证据。
硬件 IMU 输入、当前状态和最终控制证据仍按非未来历元检查。

控制定时器为 100 Hz：SITL 用 ROS 仿真时钟，hardware 用墙钟；两种控制器的计算耗时都用单调墙钟。
控制状态采样及发布年龄上限为 15 ms。硬件 IMU 回调接收与映射 FC 更新历元分别检查 50 ms，其他 FreshSamples
路径仍为 10 ms。`FusedState.imu_sample_steady_time` 在接受 IMU 时转换一次，后续重发及控制周期保留原值，
避免入口后的 ROS offset 变化刷新缓存源年龄。入口前的映射误差仍未由此消除。
FC 更新历元不等于已知物理采样时刻；尚需独立测量传感器/滤波延迟。原始导航采样与接收年龄分别保持 300 ms；
已接受观测的年龄预算为 `300 ms + fusion.observation_delay`，当前 200 ms 排序窗口对应 500 ms。
融合 readiness、控制节点、输出和 MSP 共同 SafetyGate 使用同一 profile 的本地只读排序窗口；
窗口必须有限且在 0–250 ms 内，消息不能修改预算。`FusedState.navigation_sample_stamp` 是最新原始采样时间，
`rtk_stamp` 是最后已接受观测时间，`rtk_receive_time` 是最新原始接收时间；转发到 `SafetyEvidence` 时仍保留这些时间。
SITL RC 100 ms、计算预算 8 ms 和 50 个连续健康预热周期保持不变；硬件 RC/STATUS 各自执行 100 ms 请求证据期限。
输出还检查 25 ms 命令年龄；SITL 有独立 250 ms 墙钟停流保护。消息证据时间不会在转发/看门狗时刷新。
硬件 health 只缓存最新融合样本，按 50 Hz 定时汇总，MSP 错误事件立即汇总；诊断融合缓存期限为 25 ms。
控制节点使用当前融合状态检查估计器、导航和围栏，health 提供 FC 配置、接收机、传输、电池和独立的
`fc_imu_ready`。输出复查控制证据的原始年龄及独立 FC 证据，不以 health 中缓存的融合 readiness/围栏重复否决。
本次改变了 ROS 消息定义，须重新构建并重启整套节点；默认 `shadow_only: true` 保持不变。
串口独占、进程重启、融合重置、旧导航会话/旧命令、时钟回退都会影响就绪或撤销授权。
新鲜度不满足应先检查观测和调度原因，不以放宽门限代替目标机测量。

| 定位入口 | 查看内容 |
|---|---|
| `/sensors/mavlink/status` | IMU/GPS 频率、TIMESYNC、串口/CRC/源ID错误及迟到样本 |
| `/navigation/status`、`/navigation/origin` | 原点、高度/航向声明、精度未知或超限原因 |
| `/fused_state` | readiness、恢复阶段、各组接受时刻、实际 ba/bw、同状态历元的当前协方差与独立保留的延迟后验质量 |
| `/fusion/navigation/update` | `navigation_diagnostics=true` 时输出 GNSS、动捕或气压更新的观测、协方差、分组 NIS 与逐行校正贡献。矩阵采用行优先布局 |
| `/msp/decoded_state`、`/health/status` | 配置、实体 AUX、profile、模式冲突、电压、50 ms timeout 回读 |
| `/computation_status` | controller_type/controller_success、预热、参考状态/时间、solve_seconds、cycle_seconds 和输入年龄；mpc_success 为弃用兼容别名 |
| `/output_status` | override_active、当前 reason、保留的 last_fault、write_seconds、command_age |
| `/reference`、`/state` | 实际采样参考和估计状态；`/ground_truth` 仅供仿真评估 |

`/control_diagnostics` 的 `data[0..9]` 依次为控制时间、安全时间、IMU 年龄、状态年龄、导航年龄、
RC 年龄、计算耗时、预热数、授权位和状态机枚举。`data[10]`、`data[11]` 分别为扰动补偿启用位和估计有效位
（0 或 1），`data[12..14]` 为本周期注入的东、北、上加速度（m/s²）。旧录包只包含前十项。
硬件 `ComputationStatus.cycle_seconds` 包含控制回调内的时间对齐与决策构造，
`OutputStatus.write_seconds` 用于区分串口写出开销；这些字段的统计需要目标机录包。

所有入口默认录制全部及隐藏话题到 `~/agi_bags/序号_模式_时间戳`，例如
`1_hardware_20261115_120000_123456`。序号不补零，在该目录已有编号的最大值上加一，
hardware 与 sitl 共用编号，不依赖系统时间；旧的无编号目录保持原名且不参与计数。
删除或移走已有编号目录会影响后续编号；查找先后顺序时可用 `ls -v ~/agi_bags` 按序号排序，不按修改时间排序。
可用 `record_bag:=false` 关闭录制，或用 `bag_output:=路径` 指定完整输出路径（不自动加序号）。
任一业务组件或 recorder 退出会关闭整组。

启用录包时，同时启动普通调度优先级的 Python 系统监控节点，以 1 Hz 发布
`/system/resource_usage`（`diagnostic_msgs/msg/DiagnosticArray`），由同一个 bag 自动录制。
`status[0].values` 包含 `cpu_percent`（所有核心平均，0–100%）、`cpu0_percent` 等各核占用率，
以及 `memory_total_bytes`、`memory_available_bytes`、`memory_used_bytes`、`memory_used_percent`。
CPU 为两次采样间的平均繁忙比例，idle 与 iowait 不计入繁忙时间；内存已用量为
`MemTotal - MemAvailable`，保留可回收缓存的语义，来源为 `/proc/stat` 和 `/proc/meminfo`。
消息还包含 `monotonic_ns` 和 `sample_interval_seconds`，header 使用主机 ROS 系统时间；
采样周期使用单调时钟，不随系统时间校正或仿真暂停而停止。首次采样或计数器回退时，
对应 CPU 占用率暂缺；读取失败会发布 ERROR，监控故障或退出不作为停止飞行的条件。
1 Hz 适合观察持续负载，不能反映毫秒级峰值；机载 CPU、内存和录包开销需在目标机实测。

硬件 MSP 控制帧保留严格写入截止时间；部分写入或真实串口 I/O 故障锁存为不健康并撤销接管。
`/msp/events`、`/msp/write_timing` 继续记录 code 200、ACK、错误及实际写入耗时；
`/sensors/fc/telemetry` 保留遥测分量的原始时间，摘要区分源更新次数与快照发布次数。
故障后检查链路并在手动状态重启；AUTO 切换不清除传输锁存。
节点持续运行本身不代表通信或飞行就绪。

## 室内拆桨台架：10 Hz 固定 GPS

确认已拆桨后，可用显式开关运行完整 hardware 流程并测试 MSP 输出：

```bash
./agi_ros2/scripts/build.sh
python3 agi_ros2/scripts/launch_realtime.py --normal mode:=hardware shadow_only:=false bench_fixed_gps:=true
```

`bench_fixed_gps` 默认关闭。开启后，MAVLink 节点每 100 ms 生成一次固定经纬度、固定 MSL 高度和
零 XYZ 速度；默认经纬度/高度均为 0，GNSS adapter 建立原点后对应本地位置约 `(0, 0, 0)`。
这里的 10 Hz 是主机定时调度目标，不是硬件实时保证；每条数据带新的主机生成时间，`device_time_usec=0`。
可覆盖坐标，例如 `bench_gps_latitude:=31.0 bench_gps_longitude:=121.0 bench_gps_altitude_msl:=20.0`。
坐标只是合成台架参考，不需要填入真实室内地理位置。

真实 IMU、气压计、TIMESYNC、原点初始化、EKF、控制器、推力映射、录包和 MSP 输出链继续运行。
原始 `GPS_RAW_INT`/`GLOBAL_POSITION_INT` 不参与台架定位，避免无 fix 事件覆盖合成输入。
由于飞控的 `GLOBAL_POSITION_INT` 依赖 GPS 解算更新，台架模式额外请求至少 10 Hz 的真实 `ATTITUDE`，
用其 yaw 转换为 ENU 航向；该消息没有磁罗盘健康标志，因此不能将这个模式的 `heading_valid` 解释为磁航向健康证明。
无航向、航向超过 300 ms、真实 IMU 停流、时钟未同步/失效或发布器冲突，仍阻止有效接管；
ARM/AUTO/KILL、配置回读、围栏、控制预热与命令时效检查保持原有逻辑。
仅设置 `shadow_only:=false` 不会自动启动 MSP override，仍需全部门槛满足及实体 AUTO 低到高切换。

合成输入的标称精度为水平 1 m、垂直 2 m、速度 0.1 m/s，仅用于维持原有协方差/精度检查接口，
不是接收机测量结果。`/sensors/mavlink/status` 标出 `bench_fixed_gps=true`、
`navigation_source=synthetic_stationary_bench` 和航向来源；导航、IMU 时序及气压计的 `source_session`
带有 `bench_fixed_gps:` 前缀，并在飞控重启/时间同步重置时一起更新。
`NavSatFix.altitude` 保持 NaN，避免把合成 MSL 高度冒充椭球高度。

固定 GPS 不会跟随真实运动，不能用于室内起飞或位置闭环飞行。当前加权高度融合仍接收固定 GNSS 高度和
零垂直速度，因而此模式也不用于验证真实升降响应。台架若发送起飞/轨迹命令，估计位置不会按参考移动，
控制器可能持续增加输出；应在拆桨条件下观察 `/reference`、`/fused_state` 与 `/output_status`。
软件回归使用两个 PTY 模拟串口验证 MSP 200 授权及撤销，不代表实机串口、电机或飞行验证。
恢复正常 GNSS 只需移除 `bench_fixed_gps:=true` 并重启整套流程。

## 软件检查与实际验收边界

```bash
./agi_ros2/scripts/build.sh
./agi_ros2/scripts/test.sh
source install/agi_ros2/local_setup.bash
/usr/bin/python3 agi_ros2/test/test_runtime_config.py
/usr/bin/python3 agi_ros2/test/test_runtime_profile_nodes.py
/usr/bin/python3 agi_ros2/test/test_shadow_support.py
/usr/bin/python3 agi_ros2/test/test_hardware_pipeline.py
/usr/bin/python3 agi_ros2/test/test_bench_fixed_gps_pipeline.py
/usr/bin/python3 agi_ros2/test/test_shadow_pipeline.py
/usr/bin/python3 agi_ros2/test/test_mavlink_sensor.py
/usr/bin/python3 agi_ros2/test/test_msp_node.py
/usr/bin/python3 agi_ros2/test/test_msp_poll_scheduler.py
```

测试使用合成数据、DDS、回环 UDP、PTY 伪串口及库级单元测试；需要本地 socket 权限。
这些命令是复查方法；本次实际结果、环境限制和未完成验收见
[软件验证记录](HARDWARE_ADAPTATION_VALIDATION.zh-CN.md)。
用户已经完成的 Jetson 单独串口实验与 SITL 联合仿真继续有效，但此次实现仍需在 CM5 上核对
周期/延迟、真实传感质量、飞控停流 50 ms 回退、人工接管，以及逐级悬停行为。
本次软件改动本身没有完成实机飞行，也不会自动部署或刷写实体飞控。

新增和修改的 C++ 遵循根 [AGENTS.md](../AGENTS.md)：真实 Tab、8 列缩进、140 列行宽、
lowerCamelCase 方法及下划线前缀私有成员；不格式化生成/第三方代码。原架构审阅保留为
[RUNTIME_WALKTHROUGH.zh-CN.md](RUNTIME_WALKTHROUGH.zh-CN.md)，其正文行号属于审阅时源码快照。
