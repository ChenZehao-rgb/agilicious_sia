# MPC 梳理

## 核心调用

[agilib/src/controller/mpc/controller_mpc.cpp](agilib/src/controller/mpc/controller_mpc.cpp)

### 传递变量

| 方向 | 变量 | 维度 | 内容 |
| --- | --- | --- | --- |
| 输入 | 当前状态 | `NX × 1`，10 行 × 1 列 | 位置、姿态四元数、速度 |
| 输入 | 参考轨迹 | `NX × N`，10 行 × 20 列 | 位置、姿态四元数、速度 |
| 输入 | 参考控制量 | `NU × N`，4 行 × 20 列 | 总升力和三轴角速度 |
| 输出 | 优化后的控制量 | `NU × N`，4 行 × 20 列 | 总升力和三轴角速度 |

将当前状态、参考轨迹和参考控制量交给 wrapper，通过 `_wrapper.update()` 进行求解。

### 传递参数

使用 `Q_pos`、`Q_att`、`Q_vel`、`R_collective_thrust`、`R_body_rates` 和 `exp_decay` 组装权重矩阵。

$$
W_i = {\mathrm{exp\_decay}}^i\,\operatorname{diag}(Q,R),
$$

## 与 acados 求解器之间的接口

[agilib/src/controller/mpc/wrapper.cpp](agilib/src/controller/mpc/wrapper.cpp)

### 优化问题

$$
\begin{aligned}
\min_{x_0,\ldots,x_{20},\,u_0,\ldots,u_{19}}\quad
&\sum_{i=0}^{19}\frac{\Delta t}{2}\,e_i^\top W_i e_i\\
\text{满足}\quad
&x_0=x_{\mathrm{init}},\\
&x_{i+1}=f(x_i,u_i),\\
&u_{\min}\le u_i\le u_{\max}.
\end{aligned}
$$

mpc中对预测和优化的流程是：
在某求解周期内，使用实际状态固定初始x_0,依据上一轮求解的控制量，模型积分求解预测未来20段的运动;依据参考状态与预测状态之间误差、参考控制量与优化调整的控制量之间误差，加权优化输出代价最小的控制量序列。
### 阶段误差

$$
e_i =
\left[
p_i-p_{\mathrm{ref}},\,
e_q(q_i,q_{\mathrm{ref}}),\,
v_i-v_{\mathrm{ref}},\,
u_i-u_{\mathrm{ref}}
\right].
$$

对于误差权重，增大Q，会让优化器向误差更小/控制量更激进的方向优化;增大R，优化器会让控制量更贴近对应的总升力和角速度前馈参考。
权重大小：权重参数×误差的平方

## 无人机模型文件

[agilib/externals/acados_code_generator/drone_model.py](agilib/externals/acados_code_generator/drone_model.py)

### 四旋翼连续时间动力学

$$
\begin{aligned}
\dot p &= v,\\
\dot q &= \frac{1}{2}\,q\otimes
\begin{bmatrix}
0 & \omega_x & \omega_y & \omega_z
\end{bmatrix}^{\top},\\
\dot v &= R(q)
\begin{bmatrix}
0 \\ 0 \\ T/m
\end{bmatrix}
+
\begin{bmatrix}
0 \\ 0 \\ -g
\end{bmatrix}.
\end{aligned}
$$

$p$ 和 $v$ 分别是世界 ENU 坐标系中的位置和速度，$q$ 是从机体 FLU 到世界 ENU 的姿态四元数，$R(q)$ 是对应旋转矩阵，$\otimes$ 表示四元数乘法。

$T$ 为全机总推力，$m$ 为质量，$g=9.8066\,\mathrm{m/s^2}$。模型采用理想内环假设，用指令中的三轴机体角速度 $\omega_x,\omega_y,\omega_z$ 直接推进姿态。

### 分析此前的现象
1/传感器姿态误差导致位置静差
传感器姿态向右前偏了2度，模型预测-->右前的加速度-->优化控制量朝左后修正-->左后位置反馈导致右前位置纠偏-->位置反馈与姿态反馈对角速度指令的权重抵消-->位置静差
2/悬停油门不准导致高度静差
根据重量算出悬停时的期望升力-->升力映射导致的悬停油门转换偏低-->无人机实际往下，z轴速度为负-->mpc希望消除速度偏差，计算出较大的期望升力-->重新悬停时，需要用高度的误差来维持这部分补偿
### 分析还未解决的问题
目前的模型中存在几种模型失配：
升力-油门量映射、实际角速度不进入mpc优化，也无角速度响应延迟、无气动阻力模型、无旋翼升力模型

1/mpc控制量低频振荡的原因分析
如果是飞控融合的估计数据有延迟;例如xy两轴速度有200ms左右的延迟
![alt text](image-1.png)
![alt text](image-2.png)
z轴速度的延迟没那么明显，是因为垂直的dop未知，导致gps观测方差放大，更相信imu预测;同样也导致了z轴的融合高度和gps高度差别很大。
2/圆轨迹中减速段跟踪精度差、3m/s圆轨迹跟踪精度差


### 思考的问题
#### mpc直接优化到旋翼层与优化角速度层优缺点
| 对比维度 | 角速度层 MPC（CTBR） | 旋翼层 MPC（SRT） |
|---|---|---|
| 优化变量 | 总升力、三轴角速度 | 四个旋翼的升力 |
| 输出维数 | 4 | 4 |
| 基础模型状态维数 | 10 | 13（多了三轴角速度） |
| 单旋翼饱和约束 | 无 | 直接优化 |
| 升力与力矩耦合 | 不考虑 | 直接优化 |
| 模型参数敏感性 | 较低 | 较高 |
| 求解计算量 | 较小 | 相对较大 |
| 极限机动能力利用 | 容易出现保守或不可实现指令 | 模型准确时更充分 |

总结来说，直接优化到旋翼层可以完整考虑转动动力学，并且直接对单旋翼进行约束，需要考虑旋翼升力的响应;

优化到总升力和角速度层的方法需要的参数更少，并且由于飞控角速度内环的存在，对模型误差具有更强的鲁棒性([对CTBR和SRT的对比][10])。需要考虑角速度内环的响应。

论文中关于MPC的使用，大多都是优化到旋翼层，再转换成CTBR到底层角速度环;兼顾对单执行器的约束和对现有飞控的接口。
| 年份 | 论文及发表平台 | MPC 优化层级 | 实际控制接口 | 选择原因或技术特点 |
|---|---|---|---|---|
| 2018 | *PAMPC: Perception-Aware Model Predictive Control for Quadrotors*，IROS | 角速度层 | CTBR | 简化动力学，联合优化视觉感知与飞行动作。([arXiv][1]) |
| 2021 | *Data-Driven MPC for Quadrotors*，IEEE RA-L | 旋翼升力层 | CTBR＋PID | 考虑真实执行器约束，同时通过 GP 补偿气动力。([arXiv][2]) |
| 2021 | *Time-Optimal Planning for Quadrotor Waypoint Flight*，Science Robotics | 旋翼层动力学规划 | NMPC＋PID 架构 | 充分利用旋翼能力，实现时间最优飞行；主要贡献是规划而非 MPC 本身。([PubMed][3]) |
| 2022 | *Model Predictive Contouring Control for Time-Optimal Quadrotor Flight*，IEEE T-RO | 旋翼升力层 | CTBR＋Betaflight | 在优化中预测执行器饱和，同时保留现有底层飞控。([arXiv][4]) |
| 2022 | *A Comparative Study of Nonlinear MPC and Differential-Flatness-Based Control for Quadrotor Agile Flight*，IEEE T-RO | 旋翼升力层 | INDI＋旋翼转速控制 | 兼顾执行器约束与旋转动力学扰动抑制。([arXiv][5]) |
| 2022 | *Performance, Precision, and Payloads: Adaptive Nonlinear MPC for Quadrotors*，IEEE RA-L | 旋翼升力层 | L₁ 自适应补偿＋旋翼转速闭环 | 对执行器层和整机模型误差进行在线补偿。([arXiv][6]) |
| 2024 | *MPCC++: Model Predictive Contouring Control for Time-Optimal Flight with Safety Constraints*，RSS | 全动力学 MPCC | CTBR＋Betaflight | 考虑安全约束、气动残差和极限机动能力。([arXiv][7]) |
| 2025–2026 | *Actor–Critic Model Predictive Control: Differentiable Optimization Meets Reinforcement Learning for Agile Flight*，IEEE T-RO | 考虑单旋翼升力约束 | CTBR | 兼顾模型预测的动态可行性与学习策略的实机迁移能力。([arXiv][8]) |
| 2026 | *Time Optimal Quadrotor Maneuver: From Optimality Analysis to Trajectory Planning*，IJRR | 规划至旋翼升力层 | Agilicious＋NMPC＋Betaflight 平台 | 考虑时间最优控制特性，同时为跟踪控制保留执行器裕度；具体 NMPC 到飞控接口未在已核实段落中明确。([Sage Journals][9]) |

[1]: https://arxiv.org/html/1804.04811?utm_source=chatgpt.com "PAMPC: Perception-Aware Model Predictive Control for Quadrotors"

[2]: https://arxiv.org/html/2102.05773?utm_source=chatgpt.com "Data-Driven MPC for Quadrotors"

[3]: https://pubmed.ncbi.nlm.nih.gov/34290102/?utm_source=chatgpt.com "Time-optimal planning for quadrotor waypoint flight."

[4]: https://arxiv.org/html/2108.13205?utm_source=chatgpt.com "Model Predictive Contouring Control for Time-Optimal Quadrotor Flight"

[5]: https://arxiv.org/html/2109.01365?utm_source=chatgpt.com "A Comparative Study of Nonlinear MPC and Differential-Flatness-Based Control for Quadrotor Agile Flight"

[6]: https://arxiv.org/html/2109.04210?utm_source=chatgpt.com "Performance, Precision, and Payloads: Adaptive Nonlinear MPC for Quadrotors"

[7]: https://arxiv.org/html/2403.17551?utm_source=chatgpt.com "MPCC++: Model Predictive Contouring Control for Time-Optimal Flight with Safety Constraints"

[8]: https://arxiv.org/html/2306.09852?utm_source=chatgpt.com "Actor-Critic Model Predictive Control: Differentiable Optimization meets Reinforcement Learning for Agile Flight"

[9]: https://journals.sagepub.com/doi/10.1177/02783649261480153?utm_source=chatgpt.com "Time optimal quadrotor maneuver: From optimality analysis to trajectory planning - Chao Qin, Jingxiang Chen, Yifan Lin, Abhishek Goudar, Angela P. Schoellig, Hugh H.-T. Liu, 2026"

[10]: https://arxiv.org/abs/2202.10796?utm_source=chatgpt.com "A Benchmark Comparison of Learned Control Policies for Agile Quadrotor Flight,ICRA,2022"
#### 控制周期、预测时域/步长、和分段权重选择

控制周期：越短越好;

预测时域：如果模型正确，预测时域越长越好，相当与能根据参考轨迹提前预测动作;

预测步长：越短越好;

分段权重：削弱长时段权重;如果模型不准确，相当于不相信模型预测的未来部分，可以一定程度上增加对模型误差的鲁棒性;但是如果太小就削弱了模型预测的优势。

#### 总的扰动估计的模块（升力-油门量映射、实际角速度不进入mpc优化，也无角速度响应延迟、无气动阻力模型、无旋翼升力模型等）

1/使用简单的扰动观测器（针对模型不准确导致的静差：升力油门量映射不准和持续的外力扰动）

连续时间模型：
\[
\begin{cases}
\dot{\boldsymbol p}=\boldsymbol v\\
\dot{\boldsymbol v}=\boldsymbol a_{\rm nom}
+\boldsymbol d_a\\
\dot{\boldsymbol d}_a=\boldsymbol w_d
\end{cases}
\]
离散时间模型：
\[
\boxed{
\boldsymbol \xi_{k+1}
=A_o\boldsymbol \xi_k
+B_o\boldsymbol a_{\rm nom,k}
+\boldsymbol w_k
}
\]
其中：
\[
A_o=
\begin{bmatrix}
I_3&hI_3&\frac12h^2I_3\\
0&I_3&hI_3\\
0&0&I_3
\end{bmatrix}_{9\times9}
\]
\[
B_o=
\begin{bmatrix}
\frac12h^2I_3\\
hI_3\\
0
\end{bmatrix}_{9\times3}
\]
测量模型：
\[
y_k=
\begin{bmatrix}
\boldsymbol p_{\rm meas}\\
\boldsymbol v_{\rm meas}
\end{bmatrix}
=H_o\boldsymbol \xi_k+\boldsymbol n_k
\]
\[
H_o=
\begin{bmatrix}
I_3&0&0\\
0&I_3&0
\end{bmatrix}_{6\times9}
\]
2/加入气动阻力模型（原项目中已有，但是未启用）

3/直接优化到旋翼层

首先，优化时考虑高速来流对旋翼升力造成的削减（自动化学报）;

然后底层控制有两种方案：a/转换成CTBR，继续连接到betaflight; b/加力反馈直接控制

3/如果加了力反馈，还可以直接在线做模型辨识

比如根据测量升力和实际平动/转动状态，可以辨识质量、转动惯量、重心位置;能很大程度上减轻对旋翼优化的MPC模型辨识工作。

![alt text](image-3.png)
#### betaflight EKF中gps融合是否查找最接近的估计数据;动捕中运行ros端EKF有无振荡问题
betaflight不会查找估计池中的imu预测值，当gps数据到达，直接融合此时的imu预测值;
在动捕中飞行测试：
![alt text](image.png)

### 关于
![alt text](image-4.png)

![alt text](image-6.png)

![alt text](image-7.png)

### 仿真启动命令
#### betaflight编译
直接使用gazebo真值姿态

make -j4 TARGET=SITL EXTRA_FLAGS='-DUSE_TELEMETRY -DUSE_TELEMETRY_MAVLINK -DSITL_ATTITUDE_DIRECT'

#### 虚拟遥控器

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

#### 一键启动的ui终端

ros2 run agi_ros2 ground_station_telemetry.py --ros-args -p runtime_mode:=simulation