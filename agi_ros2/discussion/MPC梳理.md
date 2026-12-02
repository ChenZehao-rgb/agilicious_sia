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
![alt text](discussion/image-1.png)
![alt text](discussion/image-2.png)
z轴速度的延迟没那么明显，是因为垂直的dop未知，导致gps观测方差放大，更相信imu预测;同样也导致了z轴的融合高度和gps高度差别很大。
2/圆轨迹中减速段跟踪精度差、3m/s圆轨迹跟踪精度差


### 思考的问题
1/mpc直接优化到旋翼层与优化角速度层优缺点

2/控制周期和优化周期有应该怎么选择

3/总的扰动估计的模块

4/betaflight EKF中gps融合是否查找最接近的估计数据;动捕中运行ros端EKF有无振荡问题