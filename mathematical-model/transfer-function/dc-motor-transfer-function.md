# DC motor transfer-function model

## Model boundary

The report derives a theoretical DC motor and equivalent rotating-load model. The input is armature voltage (V_a); the output is angular position θ. The derivation assumes zero initial conditions and neglects external load torque for the transfer function. Equivalent inertia and friction are referred to one selected shaft.

## Governing equations

\[
V_a(t)=L_a\frac{di_a}{dt}+R_ai_a+K_b\omega(t)
\]
\[
J\frac{d\omega}{dt}+b\omega(t)=K_ti_a(t)-T_L(t),\qquad \dot\theta(t)=\omega(t)
\]

With (T_L=0), Laplace transformation gives

\[
(L_as+R_a)I_a(s)+K_b\Omega(s)=V_a(s),\qquad
(Js+b)\Omega(s)=K_tI_a(s).
\]

Therefore,

\[
G_\omega(s)=\frac{\Omega(s)}{V_a(s)}=
\frac{K_t}{(L_as+R_a)(Js+b)+K_tK_b}
\]

and, because \(\Omega(s)=s\Theta(s)\),

\[
G_m(s)=\frac{\Theta(s)}{V_a(s)}=
\frac{K_t}{s[(L_as+R_a)(Js+b)+K_tK_b]}.
\]

The denominator expands to

\[
L_aJ s^3+(L_ab+R_aJ)s^2+(R_ab+K_tK_b)s.
\]

The origin pole represents integration from angular velocity to angular position. This ideal open-loop position model does not converge to a fixed position under a sustained nonzero voltage.

## Report’s numerical MATLAB model

The MATLAB/Simulink section lists the following model parameters: (R_a=1.0\,\Omega), (L_a=0.5\,\mathrm H), (K_t=0.01\,\mathrm{N\,m/A}), (K_b=0.01\,\mathrm{V\,s/rad}), (J=0.01\,\mathrm{kg\,m^2}), and (b=0.10\,\mathrm{N\,m\,s/rad}). Substitution yields

\[
G_m(s)=\frac{0.01}{0.005s^3+0.06s^2+0.1001s}
      =\frac{2}{s^3+12s^2+20.02s}.
\]

These are values reported for the simulation model. The ODT does not provide a datasheet or system-identification record establishing that they are measured parameters of the physical motor-panel assembly.

## Approximate LDR and driver plant

Near the balanced-light operating point, the report uses the local approximation

\[
\Delta d(s)\approx-K_s\Delta\Theta(s),\qquad V_a(s)=K_aU(s).
\]

With the report’s simulation values (K_s=4) and (K_a=12),

\[
G_p(s)=\frac{D(s)}{U(s)}\approx-K_sK_aG_m(s)
=\frac{-0.48}{0.005s^3+0.06s^2+0.1001s}
=\frac{-96}{s^3+12s^2+20.02s}.
\]

The minus sign depends on sensor placement and motor polarity and must be checked on the physical system. This linear plant does not model timed motor pulses, hysteresis, saturation, backlash, dead zones, or nonlinear LDR response.

## PID model used for simulation

The report gives the ideal continuous-time controller

\[
C(s)=K_p+\frac{K_i}{s}+K_ds
\]

and simulation gains (K_p=0.8870\), (K_i=0.00475\), (K_d=0.4744). It says a derivative filter was included in the practical Simulink controller but does not state its coefficient here. The physical Arduino configuration is different; see the [parameter record](../system-parameters/model-parameters.md).

## Source

Supplied ODT report, Sections 5.5–5.8, 6.1, and 7.2. The source is retained unchanged at [`../../documentation/project-report.odt`](../../documentation/project-report.odt). The MATLAB script and Simulink model are preserved under [`../../simulation/`](../../simulation/README.md); run them before claiming numerical reproduction.
