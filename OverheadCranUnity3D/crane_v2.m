
clear, clc, close all

%% Parameters
Mx = 12.0;  My = 12.0;
mx = 2.5;   my = 2.5;
L0 = 2.5;   L_desired =0.8;
g = 9.81;
b = 0.5;
meq = mx;
bL = b;
F_hold = meq * g;

%% Nonlinear Physical Model and Equilibrium

x_eq = zeros(10,1);
x_eq(9) = L0;

u_eq = zeros(3,1);


%% State-Space Representation

% X subsystem
Ax = [0,       1,                         0,    0;
      0,    -b/Mx,                   (mx*g)/Mx,    0;
      0,       0,                         0,    1;
      0,  b/(Mx*L0),   -((Mx + mx)*g)/(Mx*L0),    0];

Bx = [0;
      1/Mx;
      0;
     -1/(Mx*L0)];

Cx = [1, 0, 0, 0];



% Y subsystem
Ay = [0,       1,                         0,    0;
      0,    -b/My,                   (my*g)/My,    0;
      0,       0,                         0,    1;
      0,  b/(My*L0),   -((My + my)*g)/(My*L0),    0];

By = [0;
      1/My;
      0;
     -1/(My*L0)];

Cy = [1, 0, 0, 0];


% Hoist subsystem
Al = [0,       1;
      0, -bL/meq];

Bl = [0;
     -1/meq];

Cl = [1, 0];

fprintf('Static hoist holding force: %.3f N\n', F_hold);

%% Final Matrices (10x10)

A = [Ax,            zeros(4,4),       zeros(4,2);
     zeros(4,4),    Ay,               zeros(4,2);
     zeros(2,4),    zeros(2,4),       Al];

B = [Bx,            zeros(4,1),       zeros(4,1);
     zeros(4,1),    By,               zeros(4,1);
     zeros(2,1),    zeros(2,1),       Bl];

C = [Cx,            zeros(1,4),       zeros(1,2);
     zeros(1,4),    Cy,               zeros(1,2);
     zeros(1,4),    zeros(1,4),       Cl];

%% Open-Loop Eigenvalues and Stability

open_loop_poles = eig(A);

disp('Open-loop eigenvalues:');
disp(open_loop_poles);

if all(real(open_loop_poles) < -1e-8)
    disp('Open-loop system is asymptotically stable.');
elseif any(real(open_loop_poles) > 1e-8)
    disp('Open-loop system is unstable.');
else
    disp('Open-loop system is not asymptotically stable (zero/near-zero real-part poles).');
end

%% Controllability and Observability

[C_C, is_controllable] = check_controllability(A,B);

if is_controllable
    disp('The system is fully controllable.');
else
    error('The system is NOT fully controllable.');
end

[C_O, is_Observable] = check_Observability(A,C);

if is_Observable
    disp('The system is fully observable.');
else
    error('The system is NOT fully observable.');
end

%% Integral State Feedback

% augmented open-loop matrices
Aa_x = [Ax, zeros(4,1); -Cx, 0];
Ba_x = [Bx; 0];

Aa_y = [Ay, zeros(4,1); -Cy, 0];
Ba_y = [By; 0];

Aa_l = [Al, zeros(2,1); -Cl, 0];
Ba_l = [Bl; 0];

fprintf('PP augmented controllability: X %d/5, Y %d/5, L %d/3\n', ...
    rank(ctrb(Aa_x,Ba_x)), ...
    rank(ctrb(Aa_y,Ba_y)), ...
    rank(ctrb(Aa_l,Ba_l)));

if rank(ctrb(Aa_x,Ba_x)) < 5 || ...
   rank(ctrb(Aa_y,Ba_y)) < 5 || ...
   rank(ctrb(Aa_l,Ba_l)) < 3

    error('Augmented system is not fully controllable.');
end

%% Pole Placement from Time-Domain Specifications

% Selected spesification for XY and L poles
Ts_xy = 4.7;
Mp_xy = 0.05;

Ts_l = 3.3;
Mp_l = 0.025;

% Damping ratio
zeta_xy = -log(Mp_xy)/sqrt(pi^2+log(Mp_xy)^2);
zeta_l = -log(Mp_l)/sqrt(pi^2+log(Mp_l)^2);

% Real parts of the poles
sigma_xy = 4/Ts_xy;
sigma_l = 4/Ts_l;

% Damped natural frequencies
wd_xy = sigma_xy*sqrt(1-zeta_xy^2)/zeta_xy;
wd_l = sigma_l*sqrt(1-zeta_l^2)/zeta_l;

fprintf('XY specifications: Ts=%.2f s, OS=%.1f%%\n', ...
    Ts_xy,100*Mp_xy);

fprintf('Hoist specifications: Ts=%.2f s, OS=%.1f%%\n', ...
    Ts_l,100*Mp_l);

% X desired poles
p_dominant_x = [-sigma_xy+1j*wd_xy, -sigma_xy-1j*wd_xy];
p_sway_x = [-2.00+2.50j, -2.00-2.50j];
p_int_x = -1.50;

P_desired_x = [p_dominant_x,p_sway_x,p_int_x];

% Y desired poles
p_dominant_y = [-sigma_xy+1j*wd_xy, -sigma_xy-1j*wd_xy];
p_sway_y = [-2.00+2.50j, -2.00-2.50j];
p_int_y = -1.55;

P_desired_y = [p_dominant_y,p_sway_y,p_int_y];

% Hoist desired poles
p_dominant_l = [-sigma_l+1j*wd_l, -sigma_l-1j*wd_l];
p_int_l = -2.00;

P_desired_l = [p_dominant_l,p_int_l];

% Pole-placement gains
Ka_x = place(Aa_x,Ba_x,P_desired_x);
Ka_y = place(Aa_y,Ba_y,P_desired_y);
Ka_l = place(Aa_l,Ba_l,P_desired_l);

Ka = zeros(3,13);

Ka(1,[1:4,11]) = Ka_x;
Ka(2,[5:8,12]) = Ka_y;
Ka(3,[9:10,13]) = Ka_l;

K = Ka(:,1:10); %Pole Placement Feedback Gains
Ki = -Ka(:,11:13); %Pole Placement Feedback Gains


%% Observer Design

Lo_x = place(Ax',Cx',[-3.8,-4.1,-4.5,-4.9])';
Lo_y = place(Ay',Cy',[-3.9,-4.2,-4.6,-5.0])';
Lo_l = place(Al',Cl',[-4.3,-5.2])';

Lo = [Lo_x,         zeros(4,1),   zeros(4,1);  %Observer Gain
      zeros(4,1),   Lo_y,          zeros(4,1);
      zeros(2,1),   zeros(2,1),   Lo_l];


fprintf('Largest real observer pole: %.5f\n', ...
    max(real(eig(A-Lo*C))));

%% Lyapunov Analysis

% augmented closed-loop matrices
PP_cl_x = Aa_x-Ba_x*Ka_x;
PP_cl_y = Aa_y-Ba_y*Ka_y;
PP_cl_l = Aa_l-Ba_l*Ka_l;


PP_poles = [eig(PP_cl_x);eig(PP_cl_y);eig(PP_cl_l)]; 

check_lyapunov_small('PP X + integral',PP_cl_x);   % Determines the stability of the closed loop functiın wit the augmented error states (13x10)
check_lyapunov_small('PP Y + integral',PP_cl_y);   % The function will check for the largest real eigenvalue thus deterimening stability
check_lyapunov_small('PP L + integral',PP_cl_l);

check_lyapunov_small('X observer',Ax-Lo_x*Cx);    % Determines the stability of the closed loop observers
check_lyapunov_small('Y observer',Ay-Lo_y*Cy);
check_lyapunov_small('L observer',Al-Lo_l*Cl);

%% LQR Design

% State weights
Q = diag([120,12,1500,35,120,12,1500,35,200,20]);

% Input weights
R = diag([0.5,0.5,0.5]);

% Standard LQR
[K_lqr,P_lqr,poles_lqr] = lqr(A,B,Q,R);

% Algebraic Riccati equation
ARE_residual = A'*P_lqr+P_lqr*A ...
             - P_lqr*B*(R\(B'*P_lqr))+Q;


check_lyapunov_small('LQR physical states',A-B*K_lqr);

%% Closed-Loop Simulation of pole systenm

% Pole Placement reference
r = [2.0;1.5;0.8];

tspan = [0,15];

% Nominal equilibrium for PP
x_offset = zeros(10,1);
x_offset(9) = L0;

% PP initial conditions
x0_aug = zeros(23,1);

x0_aug(9) = L0;
x0_aug(14:23) = x0_aug(1:10);

% Small initial observer errors
x0_aug(14) = 0.02;
x0_aug(16) = deg2rad(0.3);
x0_aug(18) = -0.015;
x0_aug(20) = deg2rad(-0.2);

% Disturbance
t_dist = 7.0;
dist_duration = 0.3;

F_dist = [10.0;8.0;0.0];

ode_options = odeset( ...
    'RelTol',1e-8, ...
    'AbsTol',1e-10, ...
    'MaxStep',0.01);

% PP ODE
sim_ode = @(t,xa) crane_xyz_cl_ode( ...
    t,xa,A,B,C,K,Ki,Lo,r,x_offset, ...
    t_dist,dist_duration,F_dist);

[t,x_aug] = ode45(sim_ode,tspan,x0_aug,ode_options);

%% LQR

% Desired equilibrium
x_eq_lqr = zeros(10,1);

x_eq_lqr(1) = 2.0;   % X target
x_eq_lqr(5) = 1.5;   % Y target
x_eq_lqr(9) = L_desired;    % Cable length target

% Verify equilibrium
if norm(A*x_eq_lqr) > 1e-9
    error('Requested LQR point is not a zero-input equilibrium.');
end

% Initial conditions:
x0_lqr = zeros(20,1);
x0_lqr(9) = L0;

% Observer initial conditions
x0_lqr(11:20) = x0_lqr(1:10);

x0_lqr(11) = x0_lqr(11)+0.02;
x0_lqr(13) = x0_lqr(13)+deg2rad(0.3);
x0_lqr(15) = x0_lqr(15)-0.015;
x0_lqr(17) = x0_lqr(17)-deg2rad(0.2);

% LQR ODE
sim_ode_lqr = @(t,xa) crane_xyz_lqr_ode( ...
    t,xa,A,B,C,K_lqr,Lo,x_eq_lqr, ...
    t_dist,dist_duration,F_dist);

[t_lqr,x_aug_lqr] = ode45( ...
    sim_ode_lqr,tspan,x0_lqr,ode_options);

fprintf('LQR initial [X Y L] (m): ');
disp(C*x0_lqr(1:10));

fprintf('LQR desired [X Y L] (m): ');
disp(C*x_eq_lqr);

fprintf('LQR final [X Y L] (m): ');
disp(C*x_aug_lqr(end,1:10)');

%% Constant Disturbance Test

tspan_bias = [0,25];
F_bias = [2.0;1.0;0.0];

bias_duration = tspan_bias(2);

pp_bias_ode = @(t,xa) crane_xyz_cl_ode( ...
    t,xa,A,B,C,K,Ki,Lo,r,x_offset, ...
    t_dist,bias_duration,F_bias);

lqr_bias_ode = @(t,xa) crane_xyz_lqr_ode( ...
    t,xa,A,B,C,K_lqr,Lo,x_eq_lqr, ...
    t_dist,bias_duration,F_bias);

[~,pp_bias_states] = ode45( ...
    pp_bias_ode,tspan_bias,x0_aug,ode_options);

[~,lqr_bias_states] = ode45( ...
    lqr_bias_ode,tspan_bias,x0_lqr,ode_options);

pp_bias_final_error = r-C*pp_bias_states(end,1:10)';

lqr_bias_final_offset = ...
    C*(lqr_bias_states(end,1:10)'-x_eq_lqr);

fprintf('\n--- CONSTANT DISTURBANCE TEST ---\n');

fprintf('PP final errors [X Y L] (m): ');
disp(pp_bias_final_error');

fprintf('LQR final offsets [X Y L] (m): ');
disp(lqr_bias_final_offset');

%% Extract Simulation States

% Pole Placement
px = x_aug(:,1);
py = x_aug(:,5);

thx = x_aug(:,3);
thy = x_aug(:,7);

L_cable = x_aug(:,9);

x_I = x_aug(:,11:13);
xhat = x_aug(:,14:23);

% LQR
px_lqr = x_aug_lqr(:,1);
py_lqr = x_aug_lqr(:,5);

thx_lqr = x_aug_lqr(:,3);
thy_lqr = x_aug_lqr(:,7);

L_lqr = x_aug_lqr(:,9);

xhat_lqr = x_aug_lqr(:,11:20);

%% Calculate Control Forces

u = zeros(length(t),3);

for i = 1:length(t)

    x_hat_i = xhat(i,:)';
    x_I_i = x_I(i,:)';

    u_i = -K*(x_hat_i-x_offset)+Ki*x_I_i;

    u(i,:) = u_i';
end

u_lqr = zeros(length(t_lqr),3);

for i = 1:length(t_lqr)

    x_hat_i = xhat_lqr(i,:)';

    u_i = -K_lqr*(x_hat_i-x_eq_lqr);

    u_lqr(i,:) = u_i';
end

% Pole Placement motor forces for Unity export
ux = u(:,1);
uy = u(:,2);
uL = u(:,3);  % Dynamic hoist force, excluding F_hold

%% Cost Function Analysis

% State deviations from the desired equilibrium
e_pp = x_aug(:,1:10)-x_eq_lqr';
e_lqr = x_aug_lqr(:,1:10)-x_eq_lqr';

% State costs
Jx_pp = sum((e_pp*Q).*e_pp,2);
Jx_lqr = sum((e_lqr*Q).*e_lqr,2);

% Input costs
Ju_pp = sum((u*R).*u,2);
Ju_lqr = sum((u_lqr*R).*u_lqr,2);

% Accumulated costs
J_pp = cumtrapz(t,Jx_pp+Ju_pp);
J_lqr = cumtrapz(t_lqr,Jx_lqr+Ju_lqr);

% Theoretical optimal cost (no disturbance, perfect state feedback)
e0_lqr = x0_lqr(1:10)-x_eq_lqr;
J_optimal = e0_lqr'*P_lqr*e0_lqr;

fprintf('\n--- COST FUNCTION ANALYSIS ---\n');

fprintf('PP state cost: %.4f\n',trapz(t,Jx_pp));
fprintf('PP input cost: %.4f\n',trapz(t,Ju_pp));
fprintf('PP total cost: %.4f\n',J_pp(end));

fprintf('LQR state cost: %.4f\n',trapz(t_lqr,Jx_lqr));
fprintf('LQR input cost: %.4f\n',trapz(t_lqr,Ju_lqr));
fprintf('LQR total cost: %.4f\n',J_lqr(end));

%% Performance Metrics

pre_end = t_dist-0.05;

tol_x = 0.02*abs(r(1));
tol_y = 0.02*abs(r(2));
tol_L = 0.02*abs(r(3)-L0);

Ts_x = settling_time_window( ...
    t,px,r(1),0,pre_end,tol_x);

Ts_y = settling_time_window( ...
    t,py,r(2),0,pre_end,tol_y);

Ts_L = settling_time_window( ...
    t,L_cable,r(3),0,pre_end,tol_L);

rec_start = t_dist+dist_duration;

Tr_x = settling_time_window( ...
    t,px,r(1),rec_start,tspan(2),tol_x)-rec_start;

Tr_y = settling_time_window( ...
    t,py,r(2),rec_start,tspan(2),tol_y)-rec_start;

Tr_x_lqr = settling_time_window( ...
    t_lqr,px_lqr,x_eq_lqr(1),rec_start,tspan(2),tol_x)-rec_start;

Tr_y_lqr = settling_time_window( ...
    t_lqr,py_lqr,x_eq_lqr(5),rec_start,tspan(2),tol_y)-rec_start;

fprintf('\n--- PERFORMANCE RESULTS ---\n');

fprintf('PP reference [X Y L]: ');
disp(r');

fprintf('LQR equilibrium [X Y L]: ');
disp(C*x_eq_lqr);

fprintf('PP X settling: %.3f s\n',Ts_x);
fprintf('PP Y settling: %.3f s\n',Ts_y);
fprintf('PP L settling: %.3f s\n',Ts_L);

fprintf('X recovery PP/LQR: %.3f / %.3f s\n',Tr_x,Tr_x_lqr);
fprintf('Y recovery PP/LQR: %.3f / %.3f s\n',Tr_y,Tr_y_lqr);

fprintf('Max X sway PP/LQR: %.3f / %.3f deg\n', ...
    max(abs(rad2deg(thx))), ...
    max(abs(rad2deg(thx_lqr))));

fprintf('Max Y sway PP/LQR: %.3f / %.3f deg\n', ...
    max(abs(rad2deg(thy))), ...
    max(abs(rad2deg(thy_lqr))));

fprintf('Peak X force PP/LQR: %.3f / %.3f N\n', ...
    max(abs(u(:,1))),max(abs(u_lqr(:,1))));

fprintf('Peak Y force PP/LQR: %.3f / %.3f N\n', ...
    max(abs(u(:,2))),max(abs(u_lqr(:,2))));

fprintf('Peak L force PP/LQR: %.3f / %.3f N\n', ...
    max(abs(u(:,3))),max(abs(u_lqr(:,3))));


%% Plots
pp_color  = [0.07, 0.34, 0.72];
lqr_color = [0.89, 0.37, 0.16];
ref_color = [0.30, 0.30, 0.30];

% Each group opens in its own figure with three vertically stacked plots.
fig1 = figure( ...
    'Name', '01 - Position Tracking', ...
    'Color', 'w', ...
    'Position', [80 80 1050 780]);

t1 = tiledlayout(fig1, 3, 1, ...
    'TileSpacing', 'compact', ...
    'Padding', 'compact');

fig2 = figure( ...
    'Name', '02 - Anti-Sway and Disturbance', ...
    'Color', 'w', ...
    'Position', [120 110 1050 780]);

t2 = tiledlayout(fig2, 3, 1, ...
    'TileSpacing', 'compact', ...
    'Padding', 'compact');

fig3 = figure( ...
    'Name', '03 - Motor Control Forces', ...
    'Color', 'w', ...
    'Position', [160 140 1050 780]);

t3 = tiledlayout(fig3, 3, 1, ...
    'TileSpacing', 'compact', ...
    'Padding', 'compact');

fig4 = figure( ...
    'Name', '04 - Observer Accuracy', ...
    'Color', 'w', ...
    'Position', [200 170 1050 780]);

t4 = tiledlayout(fig4, 3, 1, ...
    'TileSpacing', 'compact', ...
    'Padding', 'compact');

%% PANEL 1

% X POSITION 
nexttile(t1);

plot(t, px, ...
    'Color', pp_color, 'LineWidth', 1.8);
hold on;

plot(t_lqr, px_lqr, '--', ...
    'Color', lqr_color, 'LineWidth', 1.8);

yline(r(1), ':', ...
    'Color', ref_color, 'LineWidth', 1.3);

yline(r(1)+tol_x, ':', ...
    'Color', [0.7 0.7 0.7]);

yline(r(1)-tol_x, ':', ...
    'Color', [0.7 0.7 0.7]);

xline(t_dist, 'k:', 'HandleVisibility', 'off');

ylabel('X (m)');
title('X-Trolley Position');

legend('Pole Placement', 'LQR', ...
    'PP Reference', '+2% Band', '-2% Band', ...
    'Location', 'best');

grid on;
xlim(tspan);
set(gca, 'FontSize', 9);


% Y POSITION 
nexttile(t1);

plot(t, py, ...
    'Color', pp_color, 'LineWidth', 1.8);
hold on;

plot(t_lqr, py_lqr, '--', ...
    'Color', lqr_color, 'LineWidth', 1.8);

yline(r(2), ':', ...
    'Color', ref_color, 'LineWidth', 1.3);

yline(x_eq_lqr(5), '--', ...
    'Color', lqr_color, ...
    'HandleVisibility', 'off');

yline(r(2)+tol_y, ':', ...
    'Color', [0.7 0.7 0.7]);

yline(r(2)-tol_y, ':', ...
    'Color', [0.7 0.7 0.7]);

xline(t_dist, 'k:', 'HandleVisibility', 'off');

ylabel('Y (m)');
title('Y-Bridge Position');

grid on;
xlim(tspan);
set(gca, 'FontSize', 9);


% CABLE LENGTH 
nexttile(t1);

plot(t, L_cable, ...
    'Color', pp_color, 'LineWidth', 1.8);
hold on;

plot(t_lqr, L_lqr, '--', ...
    'Color', lqr_color, 'LineWidth', 1.8);

yline(r(3), ':', ...
    'Color', ref_color, 'LineWidth', 1.3);

yline(x_eq_lqr(9), '--', ...
    'Color', lqr_color, ...
    'HandleVisibility', 'off');

yline(r(3)+tol_L, ':', ...
    'Color', [0.7 0.7 0.7]);

yline(r(3)-tol_L, ':', ...
    'Color', [0.7 0.7 0.7]);

xline(t_dist, 'k:', 'HandleVisibility', 'off');

xlabel('Time (s)');
ylabel('Length (m)');
title('Cable Length');

grid on;
xlim(tspan);
set(gca, 'FontSize', 9);



%%  PANEL 2: ANTI-SWAY AND DISTURBANCE


nexttile(t2);

plot(t, rad2deg(thx), ...
    'Color', pp_color, 'LineWidth', 1.8);
hold on;

plot(t_lqr, rad2deg(thx_lqr), '--', ...
    'Color', lqr_color, 'LineWidth', 1.8);

yline(0, 'k:', 'HandleVisibility', 'off');
xline(t_dist, 'k:', 'HandleVisibility', 'off');
xline(rec_start, 'k:', 'HandleVisibility', 'off');

ylabel('\theta_x (deg)');
title('Payload X-Sway');

legend('Pole Placement', 'LQR', 'Location', 'best');

grid on;
xlim(tspan);
set(gca, 'FontSize', 9);


% Y SWAY 
nexttile(t2);

plot(t, rad2deg(thy), ...
    'Color', pp_color, 'LineWidth', 1.8);
hold on;

plot(t_lqr, rad2deg(thy_lqr), '--', ...
    'Color', lqr_color, 'LineWidth', 1.8);

yline(0, 'k:', 'HandleVisibility', 'off');
xline(t_dist, 'k:', 'HandleVisibility', 'off');
xline(rec_start, 'k:', 'HandleVisibility', 'off');

ylabel('\theta_y (deg)');
title('Payload Y-Sway');

grid on;
xlim(tspan);
set(gca, 'FontSize', 9);


% DISTURBANCE RECOVERY
nexttile(t2);

plot(t, 100*(px-r(1)), ...
    'Color', pp_color, 'LineWidth', 1.8);
hold on;

plot(t_lqr, 100*(px_lqr-x_eq_lqr(1)), '--', ...
    'Color', lqr_color, 'LineWidth', 1.8);

yline(100*tol_x, 'k:', 'HandleVisibility', 'off');
yline(-100*tol_x, 'k:', 'HandleVisibility', 'off');

xline(t_dist, 'k:', 'HandleVisibility', 'off');
xline(rec_start, 'k:', 'HandleVisibility', 'off');

xlabel('Time (s)');
ylabel('X Error (cm)');
title('Disturbance Recovery');

grid on;
xlim([6.5 11]);
set(gca, 'FontSize', 9);



%%  PANEL 3: THREE MOTOR FORCES

motor_labels = { ...
    'X-Trolley Motor', ...
    'Y-Bridge Motor', ...
    'Hoisting Motor'};

for k = 1:3

    nexttile(t3);

    plot(t, u(:,k), ...
        'Color', pp_color, 'LineWidth', 1.8);
    hold on;

    plot(t_lqr, u_lqr(:,k), '--', ...
        'Color', lqr_color, 'LineWidth', 1.8);

    yline(0, 'k:', 'HandleVisibility', 'off');

    xline(t_dist, 'k:', ...
        'HandleVisibility', 'off');

    xline(rec_start, 'k:', ...
        'HandleVisibility', 'off');

    ylabel('Force (N)');
    title(motor_labels{k});

    if k == 1
        legend('Pole Placement', 'LQR', ...
            'Location', 'best');
    end

    if k == 3
        xlabel('Time (s)');

        title(sprintf( ...
            'Hoist Force (holding force = %.2f N)', ...
            F_hold));
    end

    grid on;
    xlim(tspan);
    set(gca, 'FontSize', 9);

end



%%  PANEL 4: OBSERVER ACCURACY


% X-SWAY OBSERVER
nexttile(t4);

plot(t, rad2deg(thx), ...
    'Color', pp_color, 'LineWidth', 1.8);
hold on;

plot(t, rad2deg(xhat(:,3)), '--', ...
    'Color', lqr_color, 'LineWidth', 1.8);

ylabel('\theta_x (deg)');
title('X-Sway: Actual vs Estimated');

legend('Actual', 'Estimated', 'Location', 'best');

grid on;
xlim(tspan);
set(gca, 'FontSize', 9);


% Y-SWAY OBSERVER
nexttile(t4);

plot(t, rad2deg(thy), ...
    'Color', pp_color, 'LineWidth', 1.8);
hold on;

plot(t, rad2deg(xhat(:,7)), '--', ...
    'Color', lqr_color, 'LineWidth', 1.8);

ylabel('\theta_y (deg)');
title('Y-Sway: Actual vs Estimated');

grid on;
xlim(tspan);
set(gca, 'FontSize', 9);


% ABLE-LENGTH OBSERVER 
nexttile(t4);

plot(t, L_cable, ...
    'Color', pp_color, 'LineWidth', 1.8);
hold on;

plot(t, xhat(:,9), '--', ...
    'Color', lqr_color, 'LineWidth', 1.8);

xlabel('Time (s)');
ylabel('Length (m)');
title('Cable Length: Actual vs Estimated');

grid on;
xlim(tspan);
set(gca, 'FontSize', 9);


%% 3D Payload Path

payload_x = px+L_cable.*sin(thx).*cos(thy);
payload_y = py+L_cable.*sin(thy);
payload_z = -L_cable.*cos(thx).*cos(thy);

payload_x_lqr = px_lqr+L_lqr.*sin(thx_lqr).*cos(thy_lqr);
payload_y_lqr = py_lqr+L_lqr.*sin(thy_lqr);
payload_z_lqr = -L_lqr.*cos(thx_lqr).*cos(thy_lqr);

fig5 = figure( ...
    'Name','05 - 3D Payload Path', ...
    'Color','w', ...
    'Position',[220 160 1050 760]);

plot3(payload_x,payload_y,payload_z, ...
      'Color',pp_color,'LineWidth',2.2);
hold on;

plot3(payload_x_lqr,payload_y_lqr,payload_z_lqr,'--', ...
      'Color',lqr_color,'LineWidth',2.2);

% PP start
plot3(payload_x(1),payload_y(1),payload_z(1), ...
      'ko','MarkerFaceColor','k','MarkerSize',8);

% LQR start
plot3(payload_x_lqr(1),payload_y_lqr(1),payload_z_lqr(1), ...
      'ks','MarkerFaceColor',lqr_color,'MarkerSize',8);

% PP target
plot3(r(1),r(2),-r(3),'kp', ...
      'MarkerFaceColor',[0.16 0.65 0.38],'MarkerSize',13);

% LQR equilibrium
plot3(x_eq_lqr(1),x_eq_lqr(5),-x_eq_lqr(9),'kd', ...
      'MarkerFaceColor',lqr_color,'MarkerSize',10);

grid on;

xlabel('Payload X (m)');
ylabel('Payload Y (m)');
zlabel('Payload Z (m)');

title('Approximate Payload Path');

legend('Pole Placement','LQR', ...
       'PP Start','LQR Start', ...
       'PP Target','LQR Equilibrium', ...
       'Location','best');

set(gca,'FontSize',11);
view(35,25);
axis tight;



%% Cost Function Comparison

fig6 = figure( ...
    'Name', '06 - Cost Function Comparison', ...
    'Color', 'w', ...
    'Position', [260 180 1050 780]);

t6 = tiledlayout(fig6, 3, 1, ...
    'TileSpacing', 'compact', ...
    'Padding', 'compact');

% STATE COST
nexttile(t6);

plot(t,Jx_pp, ...
    'Color', pp_color, 'LineWidth', 1.8);
hold on;

plot(t_lqr,Jx_lqr, '--', ...
    'Color', lqr_color, 'LineWidth', 1.8);

xline(t_dist, 'k:', 'HandleVisibility', 'off');
xline(rec_start, 'k:', 'HandleVisibility', 'off');

ylabel('State Cost');
title('State Penalty');

legend('Pole Placement', 'LQR', 'Location', 'best');

grid on;
xlim(tspan);
set(gca, 'FontSize', 9);


% INPUT COST
nexttile(t6);

plot(t,Ju_pp, ...
    'Color', pp_color, 'LineWidth', 1.8);
hold on;

plot(t_lqr,Ju_lqr, '--', ...
    'Color', lqr_color, 'LineWidth', 1.8);

xline(t_dist, 'k:', 'HandleVisibility', 'off');
xline(rec_start, 'k:', 'HandleVisibility', 'off');

ylabel('Input Cost');
title('Control Effort Penalty');

grid on;
xlim(tspan);
set(gca, 'FontSize', 9);


% ACCUMULATED COST
nexttile(t6);

plot(t,J_pp, ...
    'Color', pp_color, 'LineWidth', 1.8);
hold on;

plot(t_lqr,J_lqr, '--', ...
    'Color', lqr_color, 'LineWidth', 1.8);

xline(t_dist, 'k:', 'HandleVisibility', 'off');
xline(rec_start, 'k:', 'HandleVisibility', 'off');

xlabel('Time (s)');
ylabel('J(t)');
title('Accumulated Cost Function');

grid on;
xlim(tspan);
set(gca, 'FontSize', 9);


%% LOCAL FUNCTIONS

%% Pole Placement ODE
function dxa = crane_xyz_cl_ode(t,xa,A,B,C,K,Ki,Lo, ...
                                 r,x_offset,t_dist,dist_duration,F_dist)

    x = xa(1:10);
    x_I = xa(11:13);
    xhat = xa(14:23);

    d = [0;0;0];

    if t >= t_dist && t < t_dist+dist_duration
        d = F_dist;
    end

    u = -K*(xhat-x_offset)+Ki*x_I;

    dx = A*x+B*(u+d);
    dx_I = r-C*x;
    dxhat = A*xhat+B*u+Lo*(C*x-C*xhat);

    dxa = [dx;dx_I;dxhat];
end

%% LQR ODE 
function dxa = crane_xyz_lqr_ode(t,xa,A,B,C,K_lqr,Lo, ...
                                 x_eq_lqr,t_dist,dist_duration,F_dist)

    x = xa(1:10);
    xhat = xa(11:20);

    d = [0;0;0];

    if t >= t_dist && t < t_dist+dist_duration
        d = F_dist;
    end

    u = -K_lqr*(xhat-x_eq_lqr);

    dx = A*x+B*(u+d);
    dxhat = A*xhat+B*u+Lo*(C*x-C*xhat);

    dxa = [dx;dxhat];
end

%% Settling Time Function
function Ts = settling_time_window(t,y,target,t_start,t_end,tol)

    idx = find(t >= t_start & t <= t_end);
    Ts = NaN;

    if isempty(idx)
        return;
    end

    t_eval = t(idx);
    y_eval = y(idx);

    if abs(y_eval(end)-target) > tol
        return;
    end

    last_outside = find(abs(y_eval-target)>tol,1,'last');

    if isempty(last_outside)
        Ts = t_eval(1);
    elseif last_outside < length(t_eval)
        Ts = t_eval(last_outside+1);
    end
end

%% Controllability Function
function [C_C,is_controllable] = check_controllability(A,B)

    n = size(A,1);

    C_C = B;
    col = B;

    for k = 1:n-1
        col = A*col;
        C_C = [C_C,col];
    end

    r_c = rank(C_C);
    is_controllable = (r_c==n);
    
end

%% Observability Function
function [C_O,is_Observable] = check_Observability(A,C)

    n = size(A,1);

    C_O = C;
    row = C;

    for k = 1:n-1
        row = row*A;
        C_O = [C_O;row];
    end

    r_o = rank(C_O);
    is_Observable = (r_o==n);

   
end


%% Lyapunov Stability Check
function check_lyapunov_small(label,F)

    largest_real_pole = max(real(eig(F)));  % F is equal to the closed loop matrix of x,y, or l matrix

    P = lyap(F',eye(size(F,1)));           % P is  the laypunov matrix we whant P to be positive, we calculate the matrix P 
    P = (P+P')/2;

    min_P_eigenvalue = min(real(eig(P)));

    residual = norm(F'*P+P*F+eye(size(F,1)),'fro');

    fprintf('%s: max pole=%.5f, min eig(P)=%.3g, residual=%.3g\n', ...
        label,largest_real_pole,min_P_eigenvalue,residual);

    if largest_real_pole >= 0 || ...
       min_P_eigenvalue <= 0 || ...
       residual > 1e-5

        error('Lyapunov stability check failed for %s.',label);
    end
end
