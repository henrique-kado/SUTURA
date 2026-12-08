# Cinemática direta do Ned1: derivação das equações

Este documento explica como `src/sutura/sutura/utils/ned1_kinematics.py` calcula a posição da ponta (`tool_link`) em `base_link` a partir dos 6 ângulos de junta. A notação é a do curso *Mobile robotics: Inertial* (L. Jaulin, INMOOC, ENSTA Bretagne), citado abaixo como **[INMOOC]**. Os números de referência saem do URDF do software 3.1.1 do robô (ned_ros, tag `v3.1.1`).

Todos os valores marcados "verificado" são conferidos por testes em `src/sutura/test/test_ned1_kinematics.py`.

## 1. Notação

| Símbolo | Significado | Referência |
|---|---|---|
| $\mathcal{R}_0$ | referencial da base (`base_link`) | |
| $\mathcal{R}_k$ | referencial do elo $k$ (após a junta $k$) | |
| $u\|_{\mathcal{R}_0}$ | coordenadas do vetor $u$ em $\mathcal{R}_0$ | [INMOOC] 1.9 |
| $R^{\mathcal{R}_k}_{\mathcal{R}_0}$ | matriz de rotação cujas colunas são $i_k, j_k, k_k$ escritos em $\mathcal{R}_0$; $u\|_{\mathcal{R}_0} = R^{\mathcal{R}_k}_{\mathcal{R}_0}\, u\|_{\mathcal{R}_k}$ | [INMOOC] eq. (1.9) |
| $\omega^\wedge$ | matriz antissimétrica de $\omega$, tal que $\omega^\wedge x = \omega \wedge x$ | [INMOOC] 1.5 |
| $\mathrm{Exp}(\alpha n) = e^{\alpha n^\wedge}$ | rotação de ângulo $\alpha$ em torno do eixo unitário $n$ (Rodrigues) | [INMOOC] eq. (1.5) |
| $R(\varphi,\theta,\psi)$ | roll-pitch-yaw: $e^{\psi k^\wedge}\, e^{\theta j^\wedge}\, e^{\varphi i^\wedge}$ | [INMOOC] 2.1, eq. (2.1) |
| $q_1,\dots,q_6$ | ângulos das juntas, em rad | |

Com $i=(1,0,0)^T$, $j=(0,1,0)^T$, $k=(0,0,1)^T$. Comprimentos: o URDF usa metros; o resultado final do código é em **mm**, e os ângulos em **rad** (convenção do projeto).

## 2. Rotações elementares e a matriz roll-pitch-yaw

Uma rotação de ângulo $\alpha$ em torno de um eixo unitário $n$ é, pela fórmula de Rodrigues ([INMOOC] 1.6),

$$
\mathrm{Exp}(\alpha n) = e^{\alpha n^\wedge} = I + \sin\alpha \; n^\wedge + (1-\cos\alpha)\,(n^\wedge)^2 .
$$

Para os três eixos canônicos isso dá as matrizes do curso ([INMOOC] 1.1):

$$
R_x(\varphi)=e^{\varphi i^\wedge}=\begin{pmatrix}1&0&0\\0&\cos\varphi&-\sin\varphi\\0&\sin\varphi&\cos\varphi\end{pmatrix},\quad
R_y(\theta)=e^{\theta j^\wedge}=\begin{pmatrix}\cos\theta&0&\sin\theta\\0&1&0\\-\sin\theta&0&\cos\theta\end{pmatrix},\quad
R_z(\psi)=e^{\psi k^\wedge}=\begin{pmatrix}\cos\psi&-\sin\psi&0\\\sin\psi&\cos\psi&0\\0&0&1\end{pmatrix}.
$$

A orientação fixa de cada junta no URDF vem como `rpy = (φ, θ, ψ)` (roll, pitch, yaw). A convenção do URDF é a mesma de [INMOOC] 2.1:

$$
R(\varphi,\theta,\psi) = R_z(\psi)\,R_y(\theta)\,R_x(\varphi)
=\begin{pmatrix}
\cos\theta\cos\psi & -\cos\varphi\sin\psi+\sin\theta\cos\psi\sin\varphi & \sin\psi\sin\varphi+\sin\theta\cos\psi\cos\varphi\\
\cos\theta\sin\psi & \cos\psi\cos\varphi+\sin\theta\sin\psi\sin\varphi & -\cos\psi\sin\varphi+\sin\theta\cos\varphi\sin\psi\\
-\sin\theta & \cos\theta\sin\varphi & \cos\theta\cos\varphi
\end{pmatrix}.
$$

No código: `_exp_so3` implementa Rodrigues e `_rpy_matrix` implementa $R(\varphi,\theta,\psi)$. O teste `test_rpy_matrix_matches_closed_form` compara com a forma desenvolvida acima (verificado).

## 3. Uma junta: transformação entre elos

Todas as juntas do Ned1 são de revolução em torno do **eixo $z$ local** (`axis xyz="0 0 1"`). O URDF descreve cada junta $k$ por uma origem fixa (posição $p_k$ e orientação $R(\varphi_k,\theta_k,\psi_k)$ do referencial da junta em relação ao do elo anterior) seguida da rotação $q_k$ em torno de $z$.

A rotação do elo $k$ em relação ao elo $k-1$ é

$$
R^{\mathcal{R}_k}_{\mathcal{R}_{k-1}} = R(\varphi_k,\theta_k,\psi_k)\; e^{q_k k^\wedge} = R(\varphi_k,\theta_k,\psi_k)\; R_z(q_k).
$$

Como a rotação da junta vem **depois** da orientação fixa, ela gira em torno do $z$ já orientado, e é isso que o produto da direita para a esquerda expressa.

Um ponto com coordenadas $u\|_{\mathcal{R}_k}$ tem, em $\mathcal{R}_{k-1}$, $u\|_{\mathcal{R}_{k-1}} = R^{\mathcal{R}_k}_{\mathcal{R}_{k-1}}\,u\|_{\mathcal{R}_k} + p_k$. Em coordenadas homogêneas isso vira um único produto de matrizes 4x4:

$$
T^{k}_{k-1}(q_k)=\begin{pmatrix} R(\varphi_k,\theta_k,\psi_k)\,R_z(q_k) & p_k\\ 0\;0\;0 & 1\end{pmatrix}.
$$

Observação: $p_k$ não é girado por $q_k$, porque a origem da junta fica sobre o eixo da própria junta. Por isso $p_k$ entra na posição fora do bloco de rotação. No código, isso é `pose = pose @ fixed @ _rot_z(q)`, com `fixed` = origem fixa do URDF e `_rot_z(q)` = $e^{q k^\wedge}$.

## 4. A cadeia completa

Compondo as seis juntas e a junta fixa até a ponta ([INMOOC] 1.9, composição de referenciais):

$$
T^{\text{tool}}_{0}(q) = T^{1}_{0}(q_1)\;T^{2}_{1}(q_2)\;T^{3}_{2}(q_3)\;T^{4}_{3}(q_4)\;T^{5}_{4}(q_5)\;T^{6}_{5}(q_6)\;T^{\text{tool}}_{6},
$$

$$
T^{\text{tool}}_{0}=\begin{pmatrix} R^{\text{tool}}_{\mathcal{R}_0} & p_{\text{tool}}\\ 0 & 1\end{pmatrix},
\qquad p_{\text{tool}} = p_{\text{tool}}\|_{\mathcal{R}_0}.
$$

A função `forward_kinematics(q)` devolve esta matriz, com a coluna de translação multiplicada por 1000 (m para mm). `tool_position_mm(q)` devolve só $p_{\text{tool}}$.

### 4.1 Parâmetros do URDF (ned_ros v3.1.1)

Fonte: `niryo_robot_description/urdf/ned/niryo_ned.urdf.xacro` e `niryo_ned_param.urdf.xacro`. Constantes `JOINT_ORIGINS` e `TOOL_ORIGIN` no código.

| Junta | Pai -> filho | $p_k$ (m) | $(\varphi_k,\theta_k,\psi_k)$ (rad) |
|---|---|---|---|
| 1 | base_link -> shoulder_link | (0, 0, 0.1065) | (0, 0, 0) |
| 2 | shoulder_link -> arm_link | (0, 0, 0.065) | (π/2, -π/2, 0) |
| 3 | arm_link -> elbow_link | (0.221, -0.012, 0) | (0, 0, -π/2) |
| 4 | elbow_link -> forearm_link | (0.047, 0.0325, 0) | (0, π/2, 0) |
| 5 | forearm_link -> wrist_link | (0, 0, 0.188) | (π, -π/2, π) |
| 6 | wrist_link -> hand_link | (0.0197, 0.00925, 0) | (0, π/2, 0) |
| fixa | hand_link -> tool_link | (0, 0, 0.0215) | (-π/2, -π/2, 0) |

Todos os ângulos são múltiplos de π/2, então $R(\varphi_k,\theta_k,\psi_k)$ é uma matriz de permutação com sinais (entradas 0, ±1). Calculadas a partir de (2.1):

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

### 4.2 Eixos e posições com todas as juntas em zero

Multiplicando as matrizes acima, o eixo de cada junta ($z$ local) escrito em $\mathcal{R}_0$ com $q=0$ é:

| Junta | Eixo em $\mathcal{R}_0$ | Papel |
|---|---|---|
| 1 | $(0,0,1)$ | giro da base |
| 2 | $(0,-1,0)$ | ombro |
| 3 | $(0,-1,0)$ | cotovelo |
| 4 | $(1,0,0)$ | rotação do antebraço |
| 5 | $(0,-1,0)$ | punho |
| 6 | $(1,0,0)$ | rotação da ponta |

Com $q=0$ o braço fica no plano $xz$, em pé e inclinado para frente. A ponta está em $(288.2,\,0,\,434.25)$ mm (verificado). O eixo $x$ de `tool_link` coincide com o eixo da junta 6: por isso um ponto da ferramenta sobre o eixo $x$ do `tool_link` não se move quando a junta 6 gira, e um ponto fora dele se move.

### 4.3 Deslocamento da ferramenta (agulha)

Para a futura agulha, `tool_offset_m` $=d$ é um ponto fixo no referencial do `tool_link`. A posição desse ponto é

$$
p_{\text{pt}} = p_{\text{tool}} + R^{\text{tool}}_{\mathcal{R}_0}\,d ,
$$

que no código é multiplicar à direita por $\begin{pmatrix} I & d\\ 0 & 1\end{pmatrix}$ antes de converter para mm. O teste `test_tool_offset_is_expressed_in_the_tool_frame_and_in_metres` verifica isso.

## 5. Forma fechada no plano (junta 4 = 0)

Com $q_4=0$, as juntas 2, 3 e 5 giram em torno de eixos paralelos ($-y$ com $q=0$), e a junta 6 não move a ponta. O braço é plano, no plano vertical que contém o eixo da junta 1. Escrevendo cada vetor no plano como $(x,z)$ e a rotação nesse plano como

$$
\rho(q)=\begin{pmatrix}\cos q&-\sin q\\ \sin q&\cos q\end{pmatrix}
$$

(uma rotação de $q$ em torno de $-y$ leva $x$ para $z$, por isso o sinal), os deslocamentos entre juntas, lidos da cadeia com $q=0$ (seção 4.2, em metros), são:

| Trecho | Vetor $(x,z)$ (m) | Origem |
|---|---|---|
| base até o ombro (junta 2) | $d_0=(0,\;0.1715)$ | $0.1065+0.065$ |
| ombro até o cotovelo (junta 3) | $a_1=(0.012,\;0.221)$ | $0.221\,x_{arm}-0.012\,y_{arm}$ |
| cotovelo até o punho (junta 5) | $b=(0.235,\;0.0325)$ | $0.047$ e $0.0325$ da junta 4, mais $0.188$ ao longo do antebraço |
| punho até a ponta | $a_3=(0.0412,\;0.00925)$ | $0.0197+0.0215$ ao longo de $x$; $0.00925$ em $z$ |

A posição da ponta no plano é então

$$
\begin{pmatrix}r\\ h\end{pmatrix}= d_0+\rho(q_2)\Bigl(a_1+\rho(q_3)\bigl(b+\rho(q_5)\,a_3\bigr)\Bigr),
$$

e, como o plano é girado pela junta 1,

$$
p_{\text{tool}}=\begin{pmatrix} r\cos q_1\\ r\sin q_1\\ h\end{pmatrix}\ (\text{em m}).
$$

Esta forma vale para qualquer $q_1$, $q_2$, $q_3$, $q_5$ e $q_6$, desde que $q_4=0$ (verificado em `test_planar_closed_form_matches_the_chain_when_joint_4_is_zero`). Com $q_4\neq0$ o plano se quebra: a rotação do antebraço gira o eixo do punho, e vale a cadeia completa da seção 4.

### 5.1 Exemplo à mão: pose home $q=(0,\,0.3,\,-1.3,\,0,\,0,\,0)$

Com $q_5=0$, $\rho(q_5)=I$:

1. $v = b + a_3 = (0.2762,\;0.04175)$.
2. $\rho(-1.3)=\begin{pmatrix}0.2675&0.9636\\-0.9636&0.2675\end{pmatrix}$, logo $\rho(-1.3)\,v=(0.11411,\;-0.25498)$ e $w=a_1+\rho(-1.3)\,v=(0.12611,\;-0.03398)$.
3. $\rho(0.3)=\begin{pmatrix}0.9553&-0.2955\\0.2955&0.9553\end{pmatrix}$, logo $\rho(0.3)\,w=(0.13052,\;0.00482)$.
4. $(r,h)=d_0+\rho(0.3)\,w=(0.13052,\;0.17632)$ m.

Como $q_1=0$: $p_{\text{tool}}=(130.5,\;0,\;176.3)$ mm, igual ao valor da cadeia completa (verificado).

## 6. Sensibilidade: erro de junta vs erro na ponta

Para avaliar quanto um erro de junta pesa na ponta (D-11), basta derivar a posição. Pela relação entre rotação e velocidade angular ([INMOOC] 1.5, eq. (1.1) e (1.2): $\dot R\,R^T=\omega^\wedge$), uma junta de revolução $i$ girando com velocidade $\dot q_i$ em torno do eixo $z_{i-1}$ (unitário, escrito em $\mathcal{R}_0$) e passando pelo ponto $o_{i-1}$ move o ponto da ponta com

$$
\dot p_{\text{tool}} = \dot q_i\; z_{i-1}\wedge\bigl(p_{\text{tool}}-o_{i-1}\bigr).
$$

Logo a coluna $i$ da Jacobiana de posição é $J_i = z_{i-1}\wedge(p_{\text{tool}}-o_{i-1})$, e para erros pequenos

$$
\Delta p_{\text{tool}}\approx \sum_{i=1}^{6} J_i\,\Delta q_i ,
\qquad
\|J_i\,\Delta q_i\| = \Delta q_i\;\mathrm{dist}\bigl(p_{\text{tool}},\ \text{eixo da junta } i\bigr).
$$

O módulo da derivada é a distância da ponta ao eixo da junta. Na pose home:

| Junta | Distância da ponta ao eixo (mm) | Deslocamento da ponta por 0,01 rad (mm) |
|---|---|---|
| 1 | 130.52 | 1.31 |
| 2 | 130.61 | 1.31 |
| 3 | 279.34 | 2.79 |
| 4 | 9.25 | 0.09 |
| 5 | 42.23 | 0.42 |
| 6 | 0 | 0.00 |

A fórmula da coluna da Jacobiana foi comparada com diferenças finitas das seis juntas (verificado em `test_position_jacobian_column_is_axis_cross_lever_arm`).

Na prática, o erro na ponta de `tip_error_mm(q_target, q_read)` é a distância euclidiana entre as duas posições, sem linearizar:

$$
e_{\text{tip}} = \bigl\|\,p_{\text{tool}}(q_{\text{target}})-p_{\text{tool}}(q_{\text{read}})\,\bigr\| .
$$

## 7. Limitações

- É a cinemática **nominal** do URDF. Não inclui erros de montagem, folga, flexão nem offsets de calibração do robô real; por isso o erro na ponta calculado aqui é uma **estimativa** a partir do erro de junta lido pelo encoder, não uma medida com referência externa.
- O resultado só vale para `base_link`, `tool_link` e o deslocamento `tool_offset_m` pedido. A agulha real (direção e comprimento) ainda não está definida.
- Os ângulos são os da API do robô, referidos ao zero da calibração da Niryo, como no resto do driver.

## 8. Como reproduzir

```python
from sutura.utils.ned1_kinematics import forward_kinematics, tool_position_mm, tip_error_mm

home = [0.0, 0.3, -1.3, 0.0, 0.0, 0.0]
print(tool_position_mm(home))                 # [130.5, 0.0, 176.3] mm
print(forward_kinematics(home))               # 4x4, translação em mm
print(tip_error_mm(home, [0, 0.3, -1.29, 0, 0, 0]))  # ~2.8 mm
```

Valores de referência usados nos testes (tolerância 0,5 mm):

| Pose (rad) | `tool_link` em `base_link` (mm) |
|---|---|
| $[0,\,0.3,\,-1.3,\,0,\,0,\,0]$ (home) | (130.5, 0.0, 176.3) |
| $[0,\,0.0,\,-0.9,\,0,\,-0.5,\,0]$ | (199.7, 0.0, 189.6) |
| $[0.4,\,-0.2,\,-0.6,\,0,\,-0.6,\,0]$ | (238.4, 100.8, 200.7) |
