# 坐标数学附录

> 状态: 现役（通用数学参考） | 适用平台: 通用 | 依据: commit f3971e4（迁入的精简链路；实测证据注明来源快照） | 最后核对: 2026-12-29

配合[坐标约定](coordinates.md)阅读。本文不给海康相机或新云台提供实测参数，
不沿用历史文件行号或旧设备配置作为依据。

## A. 刚体、复合与求逆

$P_b=R_{a2b}P_a+t_{a2b}$ 写成齐次变换：

$$T_{a2b}=\begin{bmatrix}R_{a2b}&t_{a2b}\\0&1\end{bmatrix},\qquad
T_{a2c}=T_{b2c}T_{a2b}.$$

$$T_{a2b}^{-1}=\begin{bmatrix}R_{a2b}^T&-R_{a2b}^Tt_{a2b}\\0&1\end{bmatrix}.$$

旋转矩阵满足 $RR^T=I$、$\det R=+1$。列向量是源坐标轴在目标系中的方向。

## B. 针孔与畸变

相机点 $(X,Y,Z)$ 先归一化 $x=X/Z,y=Y/Z$，$r^2=x^2+y^2$。
OpenCV 五系数 $[k_1,k_2,p_1,p_2,k_3]$：

$$x_d=x(1+k_1r^2+k_2r^4+k_3r^6)+2p_1xy+p_2(r^2+2x^2),$$
$$y_d=y(1+k_1r^2+k_2r^4+k_3r^6)+p_1(r^2+2y^2)+2p_2xy.$$

$$u=f_xx_d+c_x,\qquad v=f_yy_d+c_y,\qquad
K=\begin{bmatrix}f_x&0&c_x\\0&f_y&c_y\\0&0&1\end{bmatrix}.$$

名义焦距 $f$ 与像元尺寸 $s$ 只给出 $f_x\approx f/s_x$ 的量纲检查，不能代替标定。
平面标定的单应 $H=K[r_1\ r_2\ t]$ 结合旋转列的正交、等长约束，
可由多视图估计内参初值，随后优化畸变与全部视图位姿。
当前内参程序固定 $k_3=0$，仍需独立图像验证。

## C. Rodrigues 与欧拉角

令 $r=\theta k$、$\|k\|=1$，$[k]_\times v=k\times v$，则

$$R=\exp(\theta[k]_\times)=I+\sin\theta[k]_\times+(1-\cos\theta)[k]_\times^2.$$

从 $[k]_\times^3=-[k]_\times$ 可将矩阵指数的奇偶幂归并成正弦与余弦项。
反解满足 $\cos\theta=(\operatorname{tr}R-1)/2$，近零与近 $\pi$ 时需数值稳定实现，
代码交给 OpenCV Rodrigues，不能直接除以极小 $\sin\theta$。

ZYX 约定为 $R=R_z(\psi)R_y(\theta)R_x(\phi)$，其非奇异反解是

$$\psi=\operatorname{atan2}(R_{21},R_{11}),\quad
\theta=\operatorname{atan2}(-R_{31},\sqrt{R_{11}^2+R_{21}^2}),\quad
\phi=\operatorname{atan2}(R_{32},R_{33}).$$

四元数记作 $(w,x,y,z)$，Eigen 的 `coeffs()` 排列却是 `[x,y,z,w]`。
插值用已归一化四元数 slerp，避免对跨 ±180° 的欧拉角做普通线性插值。

## D. 相似变换与物理复合不能混用

对同一旋转算子换基，$P_b=BP_a$ 时 $[R]_a=B^{-1}[R]_bB=B^T[R]_bB$。
当前 Solver 使用此相似变换。
若四元数明确表达物理姿态 $R_{world,body}$，且 $B$ 把云台向量映射到 body，
直接复合则是 $R_{world,gimbal}=R_{world,body}B$。
两式的参考系含义不同，通常不等价；即便矩阵可交换，也不能据此推出它们相等。
必须通过传感器约定、初始世界基和实际三轴旋转验证。

## E. 球坐标与雅可比

定义 $\rho=\sqrt{x^2+y^2}$、$d=\sqrt{x^2+y^2+z^2}$：

$$yaw=\operatorname{atan2}(y,x),\quad pitch=\operatorname{atan2}(z,\rho),\quad distance=d.$$

$$J_{xyz\to ypd}=\begin{bmatrix}
-y/\rho^2&x/\rho^2&0\\
-xz/(d^2\rho)&-yz/(d^2\rho)&\rho/d^2\\
x/d&y/d&z/d
\end{bmatrix}.$$

在原点或极轴处存在坐标奇异，使用前需检查可解性。
逆变换 $x=dc_p c_y,y=dc_p s_y,z=ds_p$ 的雅可比为：

$$J_{ypd\to xyz}=\begin{bmatrix}
-dc_p s_y&-ds_p c_y&c_p c_y\\
dc_p c_y&-ds_p s_y&c_p s_y\\
0&dc_p&s_p
\end{bmatrix}.$$

其中 $s/c$ 为对应角的正弦/余弦。角度 residual 需归一到连续邻域，
不能让 $+\pi$ 与 $-\pi$ 的等价方向造成约 $2\pi$ 的 EKF 创新。

## F. 重力弹道

不计空气阻力，设水平距离 $d$、高度差 $h$、初速 $v$、仰角 $\alpha$：

$$d=v\cos\alpha\,t,\qquad h=v\sin\alpha\,t-\tfrac12gt^2.$$

以 $u=\tan\alpha$ 消去 $t$ 得：

$$\frac{gd^2}{2v^2}u^2-du+\left(\frac{gd^2}{2v^2}+h\right)=0.$$

判别式负表示不可解；两个可行根选择飞行时间较短者。
目标运动还需按飞行时间外推，单纯弹道补偿不等于已经补偿视觉和控制延迟。
实际弹速未知时显式使用配置回退，不能称为实时弹速闭环。

## G. 固定标定板、相机随云台的手眼

设 $G_i$ 为第 i 帧云台到世界变换，$X$ 为相机到云台变换，
$C_i$ 为标定板到相机变换，固定标定板到世界为 $W$：

$$G_iXC_i=W=G_jXC_j.$$

于是 $A X=X B$，其中 $A=G_j^{-1}G_i$、$B=C_jC_i^{-1}$。
旋转子问题为 $R_A R_X=R_X R_B$；平移子问题为

$$(R_A-I)t_X=R_Xt_B-t_A.$$

单轴、角度变化太小或姿态与图像时间错配会使解退化。
当前离线求解器假定云台旋转中心不平移，真实数据必须符合该假设，
并提供已经核对参考系的四元数；算法返回有限矩阵不是安装标定正确的充分证据。

## H. 数值自检

- 理想正装相机映射：$Z_c\to+X_g$、$X_c\to-Y_g$、$Y_c\to-Z_g$。
- $xyz=(1,0,0)$ 对应 yaw/pitch 皆零，$(0,1,0)$ 对应 yaw=$\pi/2$。
- 任意合法变换往返 $T^{-1}(TP)$ 应恢复原点，误差受浮点精度控制。
- 检测、PnP、世界模型重投影必须返回同一源图口径，而非模型输入或预览口径。
