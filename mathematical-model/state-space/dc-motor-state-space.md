# DC motor state-space model

## State and input definitions

The state vector represents armature current, angular velocity, and angular position:

\[
x=\begin{bmatrix}i_a&\omega&\theta\end{bmatrix}^{T},\qquad u=V_a.
\]

Starting from the report’s electrical and mechanical equations,

\[
\dot i_a=-\frac{R_a}{L_a}i_a-\frac{K_b}{L_a}\omega+\frac{1}{L_a}V_a,
\]
\[
\dot\omega=\frac{K_t}{J}i_a-\frac{b}{J}\omega-\frac{1}{J}T_L,
\qquad \dot\theta=\omega.
\]

For angular-position output (y=\theta),

\[
\dot{x}=Ax+B_VV_a+B_TT_L,\qquad y=Cx+Du,
\]
\[
A=\begin{bmatrix}
-R_a/L_a&-K_b/L_a&0\\
K_t/J&-b/J&0\\
0&1&0
\end{bmatrix},\quad
B_V=\begin{bmatrix}1/L_a\\0\\0\end{bmatrix},\quad
B_T=\begin{bmatrix}0\\-1/J\\0\end{bmatrix},\quad
C=\begin{bmatrix}0&0&1\end{bmatrix},\quad D=0.
\]

(B_T) is shown separately because load torque is a disturbance input, not the commanded motor voltage.

## Numerical matrices for the report’s simulation values

Using (R_a=1.0\,\Omega), (L_a=0.5\,\mathrm H), (K_t=0.01\,\mathrm{N\,m/A}), (K_b=0.01\,\mathrm{V\,s/rad}), (J=0.01\,\mathrm{kg\,m^2}), and (b=0.10\,\mathrm{N\,m\,s/rad}):

\[
A=\begin{bmatrix}-2&-0.02&0\\1&-10&0\\0&1&0\end{bmatrix},\quad
B_V=\begin{bmatrix}2\\0\\0\end{bmatrix},\quad
B_T=\begin{bmatrix}0\\-100\\0\end{bmatrix},\quad
C=\begin{bmatrix}0&0&1\end{bmatrix},\quad D=0.
\]

These matrices are algebraically derived from the parameter values the report lists for simulation. They are not identified physical parameters. The report’s final described Arduino loop uses LDR difference as feedback and does not read encoder position, so this angle output is part of the mathematical model rather than a confirmed measured feedback channel.

## Source

Supplied ODT report, Sections 5.3–5.5 and 6.4. See the [transfer-function derivation](../transfer-function/dc-motor-transfer-function.md) and [system parameter record](../system-parameters/model-parameters.md).
