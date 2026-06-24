%% EXP07 - ICR: Implementation of an Impedance Controller for a 2-Link Robot Arm
%  Initialization script - sets all parameters, defines controller gains,
%  gravity compensation, Jacobian, and direct kinematics.
%  Called by Simulink model via InitFcn callback.

close all; clear; clc;

%% =====================================================================
%  SYSTEM PARAMETERS (Table 1 in experiment procedure)
%  =====================================================================
m1    = 1;          % mass of link 1 [kg]
m2    = 1;          % mass of link 2 [kg]
l1    = 1;          % length of link 1 [m]
l2    = 1;          % length of link 2 [m]
lc1   = l1/2;       % center of mass of link 1 [m]
lc2   = l2/2;       % center of mass of link 2 [m]
h1    = 0.1;        % link cross-section dimension [m]
delta = 0.05;       % link cross-section width [m]
g     = 9.81;       % gravitational acceleration [m/s^2]

% Inertia tensors about center of mass (thin rectangular prism)
I_com1 = diag([1/12*m1*(h1^2 + h1^2), ...
               1/12*m1*(l1^2 + h1^2), ...
               1/12*m1*(l1^2 + h1^2)]);
I_com2 = diag([1/12*m2*(h1^2 + h1^2), ...
               1/12*m2*(l2^2 + h1^2), ...
               1/12*m2*(l2^2 + h1^2)]);

% Extract individual inertia components (used by Simulink model)
[I1xx, I1xy, I1xz, I1yy, I1yz, I1zz] = deal(...
    I_com1(1,1), I_com1(1,2), I_com1(1,3), ...
    I_com1(2,2), I_com1(2,3), I_com1(3,3));
[I2xx, I2xy, I2xz, I2yy, I2yz, I2zz] = deal(...
    I_com2(1,1), I_com2(1,2), I_com2(1,3), ...
    I_com2(2,2), I_com2(2,3), I_com2(3,3));

T_s = 0.001;  % sample time for Fixed-Step solver [s]

fprintf('========== EXP07: Impedance Controller ==========\n');
fprintf('System parameters:\n');
fprintf('  m1 = m2 = %.0f kg, l1 = l2 = %.0f m\n', m1, l1);
fprintf('  lc1 = lc2 = %.2f m\n', lc1);
fprintf('  I1zz = I2zz = %.6f kg*m^2\n', I1zz);
fprintf('  g = %.2f m/s^2, T_s = %.4f s\n\n', g, T_s);

%% =====================================================================
%  DYNAMICS: Inertia Matrix, Coriolis, Gravity (for reference)
%  =====================================================================
% Inertia matrix M(q) for 2-link planar robot:
%   alpha = m1*lc1^2 + m2*(l1^2 + lc2^2) + I1zz + I2zz
%   beta  = m2*l1*lc2
%   gamma = m2*lc2^2 + I2zz
%
%   M = [alpha + 2*beta*cos(q2),  gamma + beta*cos(q2);
%        gamma + beta*cos(q2),    gamma                ]

alpha_dyn = m1*lc1^2 + m2*(l1^2 + lc2^2) + I1zz + I2zz;
beta_dyn  = m2*l1*lc2;
gamma_dyn = m2*lc2^2 + I2zz;

fprintf('Dynamics constants:\n');
fprintf('  alpha = %.6f, beta = %.6f, gamma = %.6f\n\n', ...
    alpha_dyn, beta_dyn, gamma_dyn);

%% =====================================================================
%  FRICTION MODEL
%  =====================================================================
% Viscous friction at joints (toggle: 0 = disabled, nonzero = enabled)
d_fric = 0.5;  % viscous friction coefficient [Nm*s/rad]
enable_friction = 1;  % 1 = enabled, 0 = disabled

fprintf('Friction: d_fric = %.2f Nm*s/rad (enabled = %d)\n\n', ...
    d_fric, enable_friction);

%% =====================================================================
%  T1: GRAVITY COMPENSATION (1 point)
%  =====================================================================
fprintf('========== T1: Gravity Compensation ==========\n');

% Gravity compensation torques (derived from Lagrangian):
%   tau_G1 = (m1*lc1 + m2*l1)*g*cos(q1) + m2*lc2*g*cos(q1+q2)
%   tau_G2 = m2*lc2*g*cos(q1+q2)
%
% At q1=q2=0:
tau_G1_0 = (m1*lc1 + m2*l1)*g*cos(0) + m2*lc2*g*cos(0);
tau_G2_0 = m2*lc2*g*cos(0);
fprintf('Gravity torque at q=[0,0]: tau_G = [%.4f, %.4f] Nm\n', tau_G1_0, tau_G2_0);

% External torque parameters
tau_ext_1 = 0.5;     % external torque on joint 1 [Nm]
tau_ext_2 = 3.0;     % external torque on joint 2 [Nm]
t_start_ext = 0;     % start time of external torque [s]
t_end_ext   = 0.2;   % end time of external torque [s]

fprintf('External torque: [%.1f, %.1f] Nm from t=%.1f to t=%.1f s\n', ...
    tau_ext_1, tau_ext_2, t_start_ext, t_end_ext);

% Initial conditions
q1_0 = 0;  q2_0 = 0;
q1_dot_0 = 0;  q2_dot_0 = 0;

% Gravity compensation enabled
enable_gravity_comp = 1;

%% =====================================================================
%  T2: JOINT-SPACE IMPEDANCE CONTROL (6 points)
%  =====================================================================
fprintf('\n========== T2: Joint-Space Impedance Control ==========\n');

% Desired angles
q1_d = 0.25;  % [rad]
q2_d = 0.4;   % [rad]
q_d  = [q1_d; q2_d];
fprintf('Desired angles: q_d = [%.2f, %.2f] rad\n', q1_d, q2_d);

% Desired velocities
q1_dot_d = 0;  % [rad/s]
q2_dot_d = 0;  % [rad/s]

% T2a: Stiffness control F = K*Delta_q (friction=0, vary K)
K_values_T2a = [10, 25, 50, 100, 200];
K_T2a = 50;  % default stiffness for T2a [Nm/rad]
fprintf('T2a stiffness values: K = %s\n', mat2str(K_values_T2a));

% T2b: Stiffness control with friction (no gravity comp)
K_T2b = 50;  % stiffness for T2b [Nm/rad]
fprintf('T2b: K = %d, friction ON, gravity comp OFF\n', K_T2b);

% T2c: Impedance control F = K*Delta_q + D*Delta_q_dot (friction + gravity comp)
K_T2c = 50;   % stiffness [Nm/rad]
D_T2c = 10;   % damping [Nm*s/rad]
D_values_T2c = [1, 5, 10, 20, 30];
fprintf('T2c: K = %d, D values = %s\n', K_T2c, mat2str(D_values_T2c));
fprintf('T2c: friction ON, gravity comp ON\n');

%% =====================================================================
%  T3: CARTESIAN IMPEDANCE CONTROL (6 points)
%  =====================================================================
fprintf('\n========== T3: Cartesian Impedance Control ==========\n');

% Reference point in Cartesian space
x_ref  = 0.9;
y_ref  = 0.9;
phi_ref = pi/2;  % 1.5708 rad
x_s = [x_ref; y_ref; phi_ref];
fprintf('Reference point: x_s = [%.1f, %.1f, %.4f]^T\n', x_s);

% T3a: Direct kinematics
% x_E   = l1*cos(q1) + l2*cos(q1+q2)
% y_E   = l1*sin(q1) + l2*sin(q1+q2)
% phi_E = q1 + q2
fprintf('\nDirect kinematics:\n');
fprintf('  x_E   = l1*cos(q1) + l2*cos(q1+q2)\n');
fprintf('  y_E   = l1*sin(q1) + l2*sin(q1+q2)\n');
fprintf('  phi_E = q1 + q2\n');

% T3b: Jacobian matrix J(q)
% J = [dx/dq1,   dx/dq2  ;
%      dy/dq1,   dy/dq2  ;
%      dphi/dq1, dphi/dq2]
%
% J = [-l1*sin(q1) - l2*sin(q1+q2),  -l2*sin(q1+q2);
%       l1*cos(q1) + l2*cos(q1+q2),   l2*cos(q1+q2);
%       1,                              1            ]
fprintf('\nJacobian J(q) for tip of link 2:\n');
fprintf('  J = [-l1*sin(q1)-l2*sin(q1+q2),  -l2*sin(q1+q2);\n');
fprintf('        l1*cos(q1)+l2*cos(q1+q2),   l2*cos(q1+q2);\n');
fprintf('        1,                           1             ]\n');

% Check feasibility of reference point
fprintf('\nFeasibility check for x_s = [0.9, 0.9, pi/2]:\n');
fprintf('  With phi = q1+q2 = pi/2:\n');
fprintf('    x = cos(q1) + cos(pi/2) = cos(q1)\n');
fprintf('    For x=0.9: q1 = acos(0.9) = %.4f rad\n', acos(0.9));
fprintf('    Then y = sin(%.4f) + sin(pi/2) = %.4f + 1 = %.4f\n', ...
    acos(0.9), sin(acos(0.9)), sin(acos(0.9))+1);
fprintf('    But target y = 0.9 => NOT simultaneously achievable!\n');
fprintf('  => With 2 DOF, cannot independently control x, y, and phi.\n');

% T3c: Cartesian impedance control gains
% F_d = K_cart * Delta_x + D_cart * Delta_x_dot
% tau_d = J^T(q) * F_d

% Default gains
kx    = 100;   % x-stiffness [N/m]
ky    = 100;   % y-stiffness [N/m]
k_phi = 50;    % phi-stiffness [Nm/rad]
K_cart = diag([kx, ky, k_phi]);

dx_val  = 20;   % x-damping [Ns/m]
dy_val  = 20;   % y-damping [Ns/m]
d_phi   = 10;   % phi-damping [Nms/rad]
D_cart  = diag([dx_val, dy_val, d_phi]);

fprintf('\nCartesian gains:\n');
fprintf('  K_cart = diag([%g, %g, %g])\n', kx, ky, k_phi);
fprintf('  D_cart = diag([%g, %g, %g])\n', dx_val, dy_val, d_phi);

%% =====================================================================
%  SUMMARY
%  =====================================================================
fprintf('\n========== SUMMARY ==========\n');
fprintf('T1: Gravity compensation with step disturbance [0.5, 3.0] Nm\n');
fprintf('T2: Joint impedance control, q_d = [0.25, 0.4] rad\n');
fprintf('    T2a: F = K*Dq, no friction, K = {10,25,50,100,200}\n');
fprintf('    T2b: F = K*Dq, friction ON, no gravity comp\n');
fprintf('    T2c: F = K*Dq + D*Dq_dot, friction ON, gravity comp ON\n');
fprintf('T3: Cartesian impedance, x_s = [0.9, 0.9, pi/2]\n');
fprintf('    J^T mapping, gains K_cart, D_cart\n');
