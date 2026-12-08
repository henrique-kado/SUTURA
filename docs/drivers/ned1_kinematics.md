# Ned1 forward kinematics: derivation of the equations

This document explains how `src/sutura/sutura/utils/ned1_kinematics.py` computes the pose of the tip (`tool_link`) in `base_link` from the 6 joint angles. The notation is the one of the course *Mobile robotics: Inertial* (L. Jaulin, INMOOC, ENSTA Bretagne), cited below as **[INMOOC]**. The reference numbers come from the URDF of the robot software 3.1.1 (ned_ros, tag `v3.1.1`).

Every statement marked "verified" is checked by a test in `src/sutura/test/test_ned1_kinematics.py`.

## 1. Notation

| Symbol | Meaning | Reference |
|---|---|---|
| $\mathcal{R}_0$ | frame of the base (`base_link`) | |
| $\mathcal{R}_k$ | frame of link $k$ (after joint $k$) | |
| $u\|_{\mathcal{R}_0}$ | coordinates of the vector $u$ in $\mathcal{R}_0$ | [INMOOC] 1.9 |
| $R^{\mathcal{R}_k}_{\mathcal{R}_0}$ | rotation matrix whose columns are $i_k, j_k, k_k$ written in $\mathcal{R}_0$; $u\|_{\mathcal{R}_0} = R^{\mathcal{R}_k}_{\mathcal{R}_0}\, u\|_{\mathcal{R}_k}$ | [INMOOC] eq. (1.9) |
| $\omega^\wedge$ | skew-symmetric matrix of $\omega$, such that $\omega^\wedge x = \omega \wedge x$ | [INMOOC] 1.5 |
| $\mathrm{Exp}(\alpha n) = e^{\alpha n^\wedge}$ | rotation of angle $\alpha$ about the unit axis $n$ (Rodrigues) | [INMOOC] eq. (1.5) |
| $R(\varphi,\theta,\psi)$ | roll-pitch-yaw: $e^{\psi k^\wedge}\, e^{\theta j^\wedge}\, e^{\varphi i^\wedge}$ | [INMOOC] 2.1, eq. (2.1) |
| $q_1,\dots,q_6$ | joint angles, in rad | |

With $i=(1,0,0)^T$, $j=(0,1,0)^T$, $k=(0,0,1)^T$. Lengths: the URDF uses metres; the final result of the code is in **mm**, and angles are in **rad** (project convention).

## 2. Elementary rotations and the roll-pitch-yaw matrix

A rotation of angle $\alpha$ about a unit axis $n$ is, by the Rodrigues formula ([INMOOC] 1.6),

$$
\mathrm{Exp}(\alpha n) = e^{\alpha n^\wedge} = I + \sin\alpha \; n^\wedge + (1-\cos\alpha)\,(n^\wedge)^2 .
$$

For the three canonical axes this gives the matrices of the course ([INMOOC] 1.1):

$$
R_x(\varphi)=e^{\varphi i^\wedge}=\begin{pmatrix}1&0&0\\0&\cos\varphi&-\sin\varphi\\0&\sin\varphi&\cos\varphi\end{pmatrix},\quad
R_y(\theta)=e^{\theta j^\wedge}=\begin{pmatrix}\cos\theta&0&\sin\theta\\0&1&0\\-\sin\theta&0&\cos\theta\end{pmatrix},\quad
R_z(\psi)=e^{\psi k^\wedge}=\begin{pmatrix}\cos\psi&-\sin\psi&0\\\sin\psi&\cos\psi&0\\0&0&1\end{pmatrix}.
$$

The fixed orientation of each joint in the URDF is given as `rpy = (φ, θ, ψ)` (roll, pitch, yaw). The URDF convention is the same as in [INMOOC] 2.1:

$$
R(\varphi,\theta,\psi) = R_z(\psi)\,R_y(\theta)\,R_x(\varphi)
=\begin{pmatrix}
\cos\theta\cos\psi & -\cos\varphi\sin\psi+\sin\theta\cos\psi\sin\varphi & \sin\psi\sin\varphi+\sin\theta\cos\psi\cos\varphi\\
\cos\theta\sin\psi & \cos\psi\cos\varphi+\sin\theta\sin\psi\sin\varphi & -\cos\psi\sin\varphi+\sin\theta\cos\varphi\sin\psi\\
-\sin\theta & \cos\theta\sin\varphi & \cos\theta\cos\varphi
\end{pmatrix}.
$$

In the code, `_exp_so3` implements Rodrigues and `_rpy_matrix` implements $R(\varphi,\theta,\psi)$. The test `test_rpy_matrix_matches_closed_form` compares it with the developed form above (verified).

## 3. One joint: transformation between links

All Ned1 joints are revolute about the **local $z$ axis** (`axis xyz="0 0 1"`). The URDF describes each joint $k$ by a fixed origin (position $p_k$ and orientation $R(\varphi_k,\theta_k,\psi_k)$ of the joint frame with respect to the previous link frame) followed by the rotation $q_k$ about $z$.

The rotation of link $k$ with respect to link $k-1$ is

$$
R^{\mathcal{R}_k}_{\mathcal{R}_{k-1}} = R(\varphi_k,\theta_k,\psi_k)\; e^{q_k k^\wedge} = R(\varphi_k,\theta_k,\psi_k)\; R_z(q_k).
$$

Since the joint rotation comes **after** the fixed orientation, it turns about the already oriented $z$ axis, which is what the product expresses.

A point with coordinates $u\|_{\mathcal{R}_k}$ has, in $\mathcal{R}_{k-1}$, $u\|_{\mathcal{R}_{k-1}} = R^{\mathcal{R}_k}_{\mathcal{R}_{k-1}}\,u\|_{\mathcal{R}_k} + p_k$. In homogeneous coordinates this becomes a single 4x4 matrix product:

$$
T^{k}_{k-1}(q_k)=\begin{pmatrix} R(\varphi_k,\theta_k,\psi_k)\,R_z(q_k) & p_k\\ 0\;0\;0 & 1\end{pmatrix}.
$$

Note: $p_k$ is not rotated by $q_k$, because the joint origin lies on the axis of the joint itself. That is why $p_k$ enters the translation outside the rotation block. In the code this is `pose = pose @ fixed @ _rot_z(q)`, with `fixed` = fixed URDF origin and `_rot_z(q)` = $e^{q k^\wedge}$.

## 4. The full chain

Composing the six joints and the fixed joint up to the tip ([INMOOC] 1.9, composition of frames):

$$
T^{\text{tool}}_{0}(q) = T^{1}_{0}(q_1)\;T^{2}_{1}(q_2)\;T^{3}_{2}(q_3)\;T^{4}_{3}(q_4)\;T^{5}_{4}(q_5)\;T^{6}_{5}(q_6)\;T^{\text{tool}}_{6},
$$

$$
T^{\text{tool}}_{0}=\begin{pmatrix} R^{\text{tool}}_{\mathcal{R}_0} & p_{\text{tool}}\\ 0 & 1\end{pmatrix},
\qquad p_{\text{tool}} = p_{\text{tool}}\|_{\mathcal{R}_0}.
$$

The function `forward_kinematics(q)` returns this matrix, with the translation column multiplied by 1000 (m to mm). `tool_position_mm(q)` returns only $p_{\text{tool}}$.

### 4.1 URDF parameters (ned_ros v3.1.1)

Source: `niryo_robot_description/urdf/ned/niryo_ned.urdf.xacro` and `niryo_ned_param.urdf.xacro`. Constants `JOINT_ORIGINS` and `TOOL_ORIGIN` in the code.

| Joint | Parent -> child | $p_k$ (m) | $(\varphi_k,\theta_k,\psi_k)$ (rad) |
|---|---|---|---|
| 1 | base_link -> shoulder_link | (0, 0, 0.1065) | (0, 0, 0) |
| 2 | shoulder_link -> arm_link | (0, 0, 0.065) | (π/2, -π/2, 0) |
| 3 | arm_link -> elbow_link | (0.221, -0.012, 0) | (0, 0, -π/2) |
| 4 | elbow_link -> forearm_link | (0.047, 0.0325, 0) | (0, π/2, 0) |
| 5 | forearm_link -> wrist_link | (0, 0, 0.188) | (π, -π/2, π) |
| 6 | wrist_link -> hand_link | (0.0197, 0.00925, 0) | (0, π/2, 0) |
| fixed | hand_link -> tool_link | (0, 0, 0.0215) | (-π/2, -π/2, 0) |

All angles are multiples of π/2, so $R(\varphi_k,\theta_k,\psi_k)$ is a signed permutation matrix (entries 0, ±1). Computed from (2.1):

$$
R_1^{\text{fix}}=\begin{pmatrix}1&0&0\\0&1&0\\0&0&1\end{pmatrix},\;
R_2^{\text{fix}}=\begin{pmatrix}0&-1&0\\0&0&-1\\1&0&0\end{pmatrix},\;
R_3^{\text{fix}}=\begin{pmatrix}0&1&0\\-1&0&0\\0&0&1\end{pmatrix},
$$

$$
R_4^{\text{fix}}=\begin{pmatrix}0&0&1\\0&1&0\\-1&0&0\end{pmatrix},\;
R_5^{\text{fix}}=\begin{pmatrix}0&0&-1\\0&1&0\\1&0&0\end{pmatrix},\;
R_6^{\text{fix}}=\begin{pmatrix}0&0&1\\0&1&0\\-1&0&0\end{pmatrix},\;
R_{\text{tool}}^{\text{fix}}=\begin{pmatrix}0&1&0\\0&0&1\\1&0&0\end{pmatrix}.
$$

### 4.2 Axes and positions with all joints at zero

Multiplying the matrices above, the axis of each joint (local $z$) written in $\mathcal{R}_0$ with $q=0$ is:

| Joint | Axis in $\mathcal{R}_0$ | Role |
|---|---|---|
| 1 | $(0,0,1)$ | base rotation |
| 2 | $(0,-1,0)$ | shoulder |
| 3 | $(0,-1,0)$ | elbow |
| 4 | $(1,0,0)$ | forearm rotation |
| 5 | $(0,-1,0)$ | wrist |
| 6 | $(1,0,0)$ | tip rotation |

With $q=0$ the arm lies in the $xz$ plane, upright and leaning forward. The tip is at $(288.2,\,0,\,434.25)$ mm (verified). The $x$ axis of `tool_link` coincides with the axis of joint 6: a tool point on the $x$ axis of `tool_link` does not move when joint 6 turns, and a point off that axis does.

### 4.3 Tool offset (needle)

For the future needle, `tool_offset_m` $=d$ is a fixed point in the frame of `tool_link`. The position of that point is

$$
p_{\text{pt}} = p_{\text{tool}} + R^{\text{tool}}_{\mathcal{R}_0}\,d ,
$$

which in the code is a right multiplication by $\begin{pmatrix} I & d\\ 0 & 1\end{pmatrix}$ before converting to mm. The test `test_tool_offset_is_expressed_in_the_tool_frame_and_in_metres` checks this.

## 5. Closed form in the plane (joint 4 = 0)

With $q_4=0$, joints 2, 3 and 5 turn about parallel axes ($-y$ at $q=0$), and joint 6 does not move the tip. The arm is planar, in the vertical plane that contains the axis of joint 1. Writing each vector in the plane as $(x,z)$ and the rotation in that plane as

$$
\rho(q)=\begin{pmatrix}\cos q&-\sin q\\ \sin q&\cos q\end{pmatrix}
$$

(a rotation of $q$ about $-y$ takes $x$ towards $z$, hence the sign), the offsets between joints, read from the chain with $q=0$ (section 4.2, in metres), are:

| Segment | Vector $(x,z)$ (m) | Origin |
|---|---|---|
| base to shoulder (joint 2) | $d_0=(0,\;0.1715)$ | $0.1065+0.065$ |
| shoulder to elbow (joint 3) | $a_1=(0.012,\;0.221)$ | $0.221\,x_{arm}-0.012\,y_{arm}$ |
| elbow to wrist (joint 5) | $b=(0.235,\;0.0325)$ | $0.047$ and $0.0325$ of joint 4, plus $0.188$ along the forearm |
| wrist to tip | $a_3=(0.0412,\;0.00925)$ | $0.0197+0.0215$ along $x$; $0.00925$ along $z$ |

The position of the tip in the plane is then

$$
\begin{pmatrix}r\\ h\end{pmatrix}= d_0+\rho(q_2)\Bigl(a_1+\rho(q_3)\bigl(b+\rho(q_5)\,a_3\bigr)\Bigr),
$$

and, since the plane is turned by joint 1,

$$
p_{\text{tool}}=\begin{pmatrix} r\cos q_1\\ r\sin q_1\\ h\end{pmatrix}\ (\text{in m}).
$$

This form holds for any $q_1$, $q_2$, $q_3$, $q_5$ and $q_6$, as long as $q_4=0$ (verified in `test_planar_closed_form_matches_the_chain_when_joint_4_is_zero`). With $q_4\neq0$ the plane is broken: the forearm rotation turns the wrist axis, and the full chain of section 4 applies.

### 5.1 Hand example: home pose $q=(0,\,0.3,\,-1.3,\,0,\,0,\,0)$

With $q_5=0$, $\rho(q_5)=I$:

1. $v = b + a_3 = (0.2762,\;0.04175)$.
2. $\rho(-1.3)=\begin{pmatrix}0.2675&0.9636\\-0.9636&0.2675\end{pmatrix}$, so $\rho(-1.3)\,v=(0.11411,\;-0.25498)$ and $w=a_1+\rho(-1.3)\,v=(0.12611,\;-0.03398)$.
3. $\rho(0.3)=\begin{pmatrix}0.9553&-0.2955\\0.2955&0.9553\end{pmatrix}$, so $\rho(0.3)\,w=(0.13052,\;0.00482)$.
4. $(r,h)=d_0+\rho(0.3)\,w=(0.13052,\;0.17632)$ m.

Since $q_1=0$: $p_{\text{tool}}=(130.5,\;0,\;176.3)$ mm, equal to the value of the full chain (verified).

## 6. Sensitivity: joint error vs tip error

To evaluate how much a joint error weighs on the tip (D-11), it is enough to differentiate the position. From the relation between rotation and angular velocity ([INMOOC] 1.5, eq. (1.1) and (1.2): $\dot R\,R^T=\omega^\wedge$), a revolute joint $i$ turning with speed $\dot q_i$ about the axis $z_{i-1}$ (unit vector, written in $\mathcal{R}_0$) through the point $o_{i-1}$ moves the tip point with

$$
\dot p_{\text{tool}} = \dot q_i\; z_{i-1}\wedge\bigl(p_{\text{tool}}-o_{i-1}\bigr).
$$

Hence column $i$ of the position Jacobian is $J_i = z_{i-1}\wedge(p_{\text{tool}}-o_{i-1})$, and for small errors

$$
\Delta p_{\text{tool}}\approx \sum_{i=1}^{6} J_i\,\Delta q_i ,
\qquad
\|J_i\,\Delta q_i\| = \Delta q_i\;\mathrm{dist}\bigl(p_{\text{tool}},\ \text{axis of joint } i\bigr).
$$

The norm of the derivative is the distance from the tip to the joint axis. At the home pose:

| Joint | Distance from tip to axis (mm) | Tip displacement per 0.01 rad (mm) |
|---|---|---|
| 1 | 130.52 | 1.31 |
| 2 | 130.61 | 1.31 |
| 3 | 279.34 | 2.79 |
| 4 | 9.25 | 0.09 |
| 5 | 42.23 | 0.42 |
| 6 | 0 | 0.00 |

The Jacobian column formula was compared with finite differences for the six joints (verified in `test_position_jacobian_column_is_axis_cross_lever_arm`).

In practice, the tip error of `tip_error_mm(q_target, q_read)` is the Euclidean distance between the two positions, without linearising:

$$
e_{\text{tip}} = \bigl\|\,p_{\text{tool}}(q_{\text{target}})-p_{\text{tool}}(q_{\text{read}})\,\bigr\| .
$$

## 7. Limitations

- It is the **nominal** kinematics of the URDF. It does not include assembly errors, backlash, flexion or calibration offsets of the real robot; so the tip error computed here is an **estimate** from the joint error read by the encoder, not a measurement against an external reference.
- The result only holds for `base_link`, `tool_link` and the requested `tool_offset_m`. The real needle (direction and length) is not defined yet.
- The angles are those of the robot API, referred to the Niryo calibration zero, as in the rest of the driver.

## 8. How to reproduce

```python
from sutura.utils.ned1_kinematics import forward_kinematics, tool_position_mm, tip_error_mm

home = [0.0, 0.3, -1.3, 0.0, 0.0, 0.0]
print(tool_position_mm(home))                 # [130.5, 0.0, 176.3] mm
print(forward_kinematics(home))               # 4x4, translation in mm
print(tip_error_mm(home, [0, 0.3, -1.29, 0, 0, 0]))  # ~2.8 mm
```

Reference values used in the tests (tolerance 0.5 mm):

| Pose (rad) | `tool_link` in `base_link` (mm) |
|---|---|
| $[0,\,0.3,\,-1.3,\,0,\,0,\,0]$ (home) | (130.5, 0.0, 176.3) |
| $[0,\,0.0,\,-0.9,\,0,\,-0.5,\,0]$ | (199.7, 0.0, 189.6) |
| $[0.4,\,-0.2,\,-0.6,\,0,\,-0.6,\,0]$ | (238.4, 100.8, 200.7) |
