# Energy-optimal trajectory planning for a quadrotor

Minimum-energy 3D trajectory of a quadrotor between two points, with obstacles, computed by nonlinear programming (open-loop) with MATLAB `fmincon`, then validated on a higher-fidelity simulation (rotors + battery).

Inspired by [Path Planning Generation Algorithm for a Class of UAV Multirotor Based on State of Health of Lithium Polymer Battery](https://doi.org/10.1007/s10846-018-0870-0). Liberties taken: no thermal model, no battery ageing model.

> **Full derivations, code and plots: [`main.pdf`](main.pdf)** (export of the live script `main.mlx`). This README only gives the summary and the key choices.

**Scope.** Only the open-loop NLP is implemented. The closed-loop comparison (polynomial trajectory + feedback) announced in earlier versions is not implemented yet.

## Quick start

- Requirements: MATLAB (tested on R2026a), Optimization Toolbox, Symbolic Math Toolbox, Control System Toolbox (model comparison section only).
- Open `main.mlx` and run all sections. The Hessian function `hess_loc.m` is regenerated at each run in `./generated_fmincon/`.
- Solve time on the reference run: 38.6 s (127 iterations).

## 1. Models

| Model | States | Used for |
|---|---|---|
| Mechanical (`dyn`) | 12: position, velocity, Euler angles (ZYX), body rates; input: rotor speeds $\omega_i$ | NLP planning (rotor speeds promoted to states, accelerations $\dot\omega_i$ as inputs, 16 states / 4 inputs) |
| Augmented (`dyn_uav`) | 21: mechanical + 4 rotor speeds + SoC + 4 PI integrators; input: $\omega_{ref}$ | Validation of the NLP solution |

**Mechanical model.** Newton-Euler, rigid body, constant mass, diagonal inertia, quadratic thrust and reaction torque $k_T\omega_i^2$, $k_Q\omega_i^2$, no body drag. The rotor gyroscopic torque $J_r\omega_G$ is kept; the rotor-acceleration torque $J_r\dot\omega_G$ is neglected. Euler kinematics are exact, so the model is singular at $\theta=\pm90^\circ$ (the NLP bounds $|\phi|,|\theta|\le35^\circ$).

Frame: $x_b$ through rotor 1, $y_b$ through rotor 4 (rotor 2 at $-y_b$), $z_b$ upward; rotors numbered clockwise seen from above.

**Battery.** Static Thevenin model (diffusion branch neglected): $V_{oc}(\mathrm{SoC})=V_{term}+R_{int}I$, Coulomb counting $\dot{\mathrm{SoC}}=-I/C_{batt}$, $V_{oc}(s)=\sum_{i=0}^{4}\lambda_i s^i+s\ln s$ (valid for $\mathrm{SoC}>0$).

**Motors.** Equivalent DC machine, quasi-static current ($L=0$), no friction:
$\dot\omega_i=\frac1{J_r}(K_E i_i-k_Q\omega_i^2)$. The algebraic loop battery/motors is solved in closed form: $V_{term}=\dfrac{R\,V_{oc}+R_{int}b_D}{R+R_{int}a_D}$ with $a_D=\sum D_{c,k}^2$, $b_D=K_E\sum D_{c,k}\omega_k$.

**Duty cycle.** Feedforward from steady-state motor equations + PI ($K_p=9.4\times10^{-4}$, $K_i=9.42\times10^{-2}$), tuned on the motor linearized at $(D_c,\omega)=(0,0)$: crossover 58 rad/s, phase margin 60°, rise time 25 ms, overshoot 14 %.

**Hover.** $\omega_h=\sqrt{mg/4k_T}=202.2$ rad/s, hover power $P_{ref}=28.6$ W. Hover is not asymptotically stable in open loop (linearization nilpotent, controllable).

> Derivations, block diagram and linearized models: `main.pdf`, sections *UAV Dynamic model* to *Complete model*.

## 2. Parameters

| Group | Value |
|---|---|
| Drone | $m=0.5$ kg, $k_T=3\times10^{-5}$, $k_Q=7.5\times10^{-7}$, $l=0.25$ m, $J_{xx}=J_{yy}=5\times10^{-3}$, $J_{zz}=9\times10^{-3}$ kg·m² |
| Battery (3S LiPo) | $R_{int}=0.05\ \Omega$, $E_{OCV}=V_{oc}(1)=10.6$ V, $C_{batt}=468$ A·s (see note) |
| Motor | $R=0.1\ \Omega$, $K_E=0.01$ V·s/rad, $J_r=3\times10^{-5}$ kg·m², $L=0$ |
| NLP | $N=100$, $T_f\in[2,40]$ s, $|\dot\omega_i|\le500$ rad/s², $\omega_i\in[0.1,1.8]\,\omega_h$, $|\phi|,|\theta|\le35^\circ$, $c_T=1/T_{f,max}=0.025$, $n=4$, $d_{safe}=1$ m |
| Flight volume | $x,y\in[0,55]$ m, $z\in[0,30]$ m (with a $10^{-2}$ m tolerance on the bounds) |

> **Note.** The physical capacity is 4680 A·s (1300 mAh). The script divides it by 10 so that the SoC variation is visible in the plots; it only affects the 21-state simulation.

## 3. Trajectory optimization (NLP)

**Problem.** Free final time $T_f$, from $\xi_0=(0,0,0)$ to $\xi_f=(50,50,0)$, zero velocity at both ends, rotor speeds $=\omega_h$ at both ends, level attitude and zero rates at arrival, final yaw free.

**Cost.** Electrical power of the 4 motors, normalized by $P_{ref}$, integrated by Simpson's rule on each interval, plus a time penalty:

$$J=\frac{T_f}{6NP_{ref}}\sum_{k=1}^{N}\big[P_k+4P_{k+\frac12}+P_{k+1}\big]+c_T\,T_f,\qquad P_m=\sum_{k=1}^4\Big[\tfrac{R}{K_E^2}a_k^2+\omega_ka_k\Big],\ a_k=J_r\dot\omega_k+k_Q\omega_k^2 .$$

The battery internal loss is neglected (first-order error $R_{int}P_m/V_{oc}^2\approx1.3\,\%$ at hover, larger when climbing).

**Dynamics.** Trapezoidal collocation, $16N$ equality constraints.

**Obstacles.** Each building (box of half-sizes $d_x,d_y$, height $h_z$) is replaced by a super-ellipsoid imposed at every node:

$$\Big(\tfrac{x_k-x_b}{a_x}\Big)^n+\Big(\tfrac{y_k-y_b}{a_y}\Big)^n+\Big(\tfrac{z_k}{a_z}\Big)^n\ge1,\quad a=(d_x,d_y,h_z)+d_{safe}.$$

> **Limits.** (i) The constraint is imposed at the nodes only, not between them. (ii) The super-ellipsoid does not contain the box: its corners can be inside the safety zone. With the current scene the worst corner value is $s_b=1.67$ ($>1$, i.e. not protected) for $n=4$, $d_{safe}=1$ m. Corners are covered with $n=8$ ($0.96$) or $d_{safe}\ge2.25$ m at $n=4$. A larger $n$ worsens the conditioning.

**Scene.** Four buildings, `[x_c y_c d_x d_y h_z]` in m: `[20 20 5 3 7]`, `[50 25 4 4 15]`, `[30 40 6 3 9]`, `[35 10 5 5 11]`.

**Initial guess** (kinematic only): smoothstep in $(x,y)$, altitude plateau at $\max h_z+2d_{safe}=17$ m, $T_f=10$ s.

**Solver.** `fmincon`, interior-point, problem-based formulation converted by `prob2struct` (reverse AD for the cost, forward AD for the constraints), `ScaleProblem=true`, other options at default. The result is a **local** optimum: the initial guess matters.

**Exact Hessian.** Supplied through `HessianFcn`: it is the sum of one $41\times41$ block per collocation interval, generated symbolically once ($\nabla^2$ of cost + multipliers × defects, local vector $[T_f;X_k;U_k;X_{k+1};U_{k+1}]$) and assembled with `sparse` (overlaps are summed), plus a diagonal term for the obstacles. Bounds, boundary conditions and $c_TT_f$ are affine and contribute nothing.

> Details, code and the assembly: `main.pdf`, sections *Objective function* to *Solving*.

## 4. Results (reference run, `main.pdf`)

| Quantity | Value |
|---|---|
| Solver status | `exitflag = 1`, 127 iterations, 38.6 s (0.304 s/iteration), constraint violation $1.6\times10^{-7}$ |
| Final time | $T_f=6.37$ s |
| Electrical energy | 244.5 J (hovering for $T_f$: 182.0 J) |
| Obstacle check, min $s_b$ | 1.0000 (active), 76.5, 1.49, 36.8 |
| Simulation on the 21-state model: terminal errors | position 3.92 m, speed 2.58 m/s, attitude 0.070 rad |
| Final SoC (with $C_{batt}=468$ A·s) | 0.949 |

**Validation.** $\omega_{ref}$ = rotor speeds of the solution, held constant on each interval, applied to the 21-state model (`ode45`, RelTol $10^{-5}$, AbsTol $10^{-7}$).

The planning model neglects motors and battery, assuming the references are slower than the motor loop (≈ 100 rad/s according to the Bode comparison in `main.pdf`). That holds for a smooth obstacle-free path (3.3 cm of error over 70.7 m, motor alone), **not for this trajectory**: the terminal error is 3.92 m. Likely contributors, not isolated yet: aggressive references (≈ 11 m/s mean speed), PI integrators initialized at zero instead of their hover value, feedforward computed with $V_{term}\simeq E_{OCV}$.

## 5. Limits and perspectives

- Open loop: any disturbance goes undetected and propagates to the end of the trajectory.
- Local optimum only; obstacle constraints at the nodes only (see above).
- Euler angles: quaternions would remove the singularity.
- Not implemented: closed-loop (polynomial) strategy; tracking controller for the NLP trajectory.