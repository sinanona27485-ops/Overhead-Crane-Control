Observer-Based Control of a Three-Actuator Overhead Crane
Project Overview
This project presents the mathematical modelling, state-feedback control design and simulation of a three-dimensional overhead crane with three independently actuated motions. Two observer-based control strategies, Pole Placement (PP) and Linear Quadratic Regulator (LQR), are implemented and compared in MATLAB. A Unity 3D environment provides a synchronized visualization of the simulated crane trajectories.
The primary objective is to achieve accurate reference tracking while suppressing payload oscillations, rejecting external disturbances and maintaining reasonable actuator effort.
Course: EEE 4525 — Control System Design  
Institution: Muğla Sıtkı Koçman University  
Authors: Sinan ONA, Ali ÇİFT  
Lecturer: Dr. Ali Can ERÜST
1. System Modelling
The crane consists of three actuated subsystems:
Subsystem	Controlled motion	Number of states
X-axis	Trolley translation	4
Y-axis	Bridge translation	4
L-axis	Hoist cable length	2
Total		10
The horizontal subsystems describe the coupled translational and payload swing dynamics. The hoist subsystem describes cable length and cable velocity. The plant is represented by a decoupled, linearized state-space model about a nominal cable length, under the small-angle approximation.
$$
\dot{x}=Ax+Bu,\qquad y=Cx
$$
$$
x=[p_x,\dot{p}_x,\theta_x,\dot{\theta}_x,p_y,\dot{p}_y,\theta_y,\dot{\theta}_y,L,\dot{L}]^T
$$
$$
u=[u_x,u_y,u_L]^T,\qquad y=[p_x,p_y,L]^T
$$
Nominal System Parameters
Parameter	Symbol	Value
Effective trolley mass	$M_x$	12 kg
Effective bridge mass	$M_y$	12 kg
Payload mass	$m$	2.5 kg
Nominal cable length	$L_0$	2.5 m
Gravitational acceleration	$g$	9.81 m/s²
Horizontal viscous friction coefficient	$b$	0.5 N·s/m
The controllability and observability analyses reported in the project yield full rank for the ten-state plant. Three integral error states are introduced for reference tracking, resulting in a thirteen-state augmented model with full augmented controllability rank.
Analysis	Reported rank
Plant controllability	10/10
Plant observability	10/10
Augmented controllability	13/13
2. Controller Design
2.1 Integral Action
Integral error states are included to improve steady-state tracking and rejection of constant disturbances.
$$
\dot{x}_I=r-y,\qquad x_a=\begin{bmatrix}x\x_I\end{bmatrix}
$$
The observer-based control law is expressed as
$$
u=-K\hat{x}+K_Ix_I
$$
where $K$ is the state-feedback gain, $K_I$ is the integral gain under the stated sign convention, and $\hat{x}$ is the estimated plant state. The subscript $a$ denotes the augmented system, comprising the original states and the integral error states.
2.2 Pole Placement
The augmented feedback gains are calculated using MATLAB's `place` function. Dominant poles are selected according to the desired transient response, while additional poles are assigned to integral action and payload swing suppression.
2.3 Full-Order State Observer
Only the trolley position, bridge position and cable length are assumed to be measured directly. A full-order Luenberger observer reconstructs the remaining plant states, including velocities, swing angles and angular velocities.
$$
\dot{\hat{x}}=A\hat{x}+Bu+L_o(y-C\hat{x})
$$
Under nominal disturbance-free conditions, the estimation error follows
$$
\dot{e}_o=(A-L_oC)e_o
$$
Observer poles are selected to provide faster nominal estimation dynamics than the controller dynamics.
2.4 Lyapunov Stability Analysis
Nominal closed-loop stability is assessed using the augmented closed-loop matrix $F$ and the continuous-time Lyapunov equation.
$$
F^TP+PF=-I
$$
A positive-definite solution $P$ establishes asymptotic stability of the corresponding nominal linear system. The verification procedure includes checking the closed-loop eigenvalues, positive definiteness of $P$ and the numerical equation residual.
2.5 Linear Quadratic Regulator
The LQR controller is designed using the augmented state-space model. The feedback gain is obtained by minimizing a quadratic performance index that penalizes state deviations from the desired equilibrium and control effort.
$$
J=\int_0^{\infty}(\tilde{x}_a^TQ\tilde{x}_a+\tilde{u}^TR\tilde{u}),dt
$$
The continuous-time algebraic Riccati equation is
$$
A_a^TP+PA_a-PB_aR^{-1}B_a^TP+Q=0
$$
$$
K_a=R^{-1}B_a^TP
$$
The weighting matrices $Q$ and $R$ determine the trade-off between tracking accuracy, payload oscillations and actuator effort. Both controllers are evaluated under the same simulated operating conditions.
3. Simulation Conditions
Quantity	Value
Simulation duration	15 s
X reference position	2.0 m
Y reference position	1.5 m
Cable length reference	0.8 m
X-axis disturbance	10 N
Y-axis disturbance	8 N
Disturbance interval	7.0–7.3 s
4. Simulation Results
4.1 Reference Tracking
Both controllers approach the commanded positions. LQR exhibits faster initial horizontal tracking in the reported simulation.
![Reference tracking](Graphs/1.jpg)
4.2 Payload Swing and Disturbance Rejection
Both controllers suppress payload oscillations over time. LQR exhibits a larger initial swing but smoother disturbance recovery than Pole Placement in the tested scenario.
![Payload swing and disturbance recovery](Graphs/2.jpg)
4.3 Actuator Control Effort
Pole Placement produces larger corrective force peaks following the external disturbance. LQR distributes the corrective action more smoothly, although it requires higher initial effort in some channels. The hoist plot represents incremental force relative to the gravity-compensating holding force of 24.525 N.
![Actuator control effort](Graphs/3.jpg)
4.4 Observer Estimation
The observer estimates converge toward the actual states under nominal conditions. Temporary estimation deviations occur during the external force pulse because the disturbance is not directly available to the observer.
![Observer estimation](Graphs/4.jpg)
4.5 Three-Dimensional Payload Trajectory
The payload trajectories are reconstructed from the simulated positions, cable length and swing angles. Both controllers approach the desired final location.
![Three-dimensional payload trajectory](Graphs/3d.jpg)
4.6 Quadratic Cost Comparison
LQR achieves a lower accumulated weighted cost than Pole Placement for the selected weighting matrices and simulation conditions.
![Quadratic cost comparison](Graphs/cost_LQR.jpg)
5. Controller Comparison
Performance criterion	Pole Placement	LQR
Design principle	Direct eigenvalue assignment	Quadratic cost minimization
Initial horizontal tracking	Slower	Faster
Initial payload swing	Smaller	Larger
Disturbance recovery	More oscillatory	Smoother
Post-disturbance motor force peaks	Higher	Lower
Accumulated weighted cost	Higher	Lower
These comparisons apply to the selected model, controller gains and test scenario; they are not general guarantees of performance for either control method.
6. Unity 3D Visualization
The Unity project visualizes the MATLAB state histories using two crane models operating side by side:
Blue: Pole Placement controller
Orange: LQR controller
The visualization displays trolley and bridge translation, variable cable length and payload swing. The MATLAB-to-Unity export provides a common simulation timeline for direct visual comparison.
Unity demonstration video
Unity is used for trajectory playback and visual consistency checking, not as an independent nonlinear physics validation.
7. Repository Structure
```text
Overhead-Crane-Control/
├── Graphs/
│   ├── 1.jpg
│   ├── 2.jpg
│   ├── 3.jpg
│   ├── 4.jpg
│   ├── 3d.jpg
│   └── cost_LQR.jpg
├── OverHeadCraneUnity/
│   ├── Assets/
│   ├── Packages/
│   ├── ProjectSettings/
│   ├── Crane_Plots/
│   ├── crane_v2.m
│   ├── ExportToUnity.m
│   └── README.md
├── crane_v2.m
├── Crane_code.pdf
├── Crane_Results.pdf
├── Over Head Crean with three act.pdf
├── overhead crane.pptx
├── unity.mp4
└── README.md
```
Unity-generated cache directories and local user settings are excluded from the intended source repository.
8. Software Requirements and Execution
MATLAB: Control System Toolbox (for state-space analysis, pole placement, LQR and Lyapunov calculations).
Open the repository in MATLAB and set the working directory to the project location.
Open and run `crane_v2.m` to reproduce the controller design and simulation results.
For updated Unity playback data, use `OverHeadCraneUnity/ExportToUnity.m` with the corresponding MATLAB simulation output. Review the script's path and input settings before running it.
Unity: Unity 6.3 LTS, as used in the project report.
Open `OverHeadCraneUnity` as a project through Unity Hub.
Allow Unity to import the assets and restore the required packages.
Open the crane demonstration scene and enter Play mode to compare the controller trajectories.
9. Project Documentation
Technical project report
MATLAB code documentation
Simulation results
Project presentation
MATLAB source code
10. Conclusion and Future Work
The project demonstrates the application of observer-based state feedback, integral action and optimal control to a linearized three-actuator overhead crane. Both controllers achieve reference tracking and payload swing suppression. For the selected simulation scenario, LQR provides a better overall weighted performance trade-off, whereas Pole Placement provides direct control over the nominal closed-loop pole locations.
Future work includes nonlinear modelling of variable-length payload dynamics, robustness analysis under parameter variations, actuator saturation and rate limits, and experimental validation on a physical crane system.
