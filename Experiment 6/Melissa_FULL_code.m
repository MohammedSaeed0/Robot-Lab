%% EXP06 - COD: Observer and Controller Design for a Robot Link
%  Initialization script - called by Simulink model via callback
%  Sets all parameters, computes observer gains, feedback gains, etc.

close all; clear; clc;

%% System Parameters (Table 1)
g  = 9.81;       % gravitational acceleration [m/s^2]
J  = 0.001;      % motor moment of inertia [kg*m^2]
d  = 0.1;        % damping constant [Nm*s]
ke = 0.1;        % electrical motor constant [Vs/rad]
km = 0.1;        % mechanical motor constant [Nm/A]
L  = 0.01;       % inductance [H]
R  = 0.1;        % resistance [Ohm]
m  = 1;          % mass of the link [kg]
l  = 0.1375;     % lever arm of the link mass [m]

%% Derived Quantities
Jt = J + m*l^2;  % total inertia [kg*m^2]
fprintf('Total inertia Jt = J + m*l^2 = %.6f kg*m^2\n', Jt);

%% Linearized State-Space Model (around phi_0 = 0)
%  States: x = [phi; phi_dot; i]
%  Input:  u (motor voltage)
%  Output: y = phi (motor position)
%  Linearization: sin(phi) ~ phi

A = [0,           1,       0;
     -m*l*g/Jt,  -d/Jt,   km/Jt;
     0,          -ke/L,   -R/L];

b = [0; 0; 1/L];

C = [1, 0, 0];

D = 0;

fprintf('\nLinearized system matrices:\n');
fprintf('A = \n'); disp(A);
fprintf('b = \n'); disp(b');
fprintf('C = \n'); disp(C);

%% State-space system object
sys = ss(A, b, C, D);

%% Verify eigenvalues of A
eigenvalues_A = eig(A);
fprintf('Eigenvalues of A:\n');
for i = 1:length(eigenvalues_A)
    fprintf('  p_%d = %.4f + %.4fi\n', i, real(eigenvalues_A(i)), imag(eigenvalues_A(i)));
end

%% Simulation parameters
Ts = 0.001;      % sample time for Fixed-Step solver
x0 = [0; 0; 0];  % initial state

%% =====================================================================
%  T1: LUENBERGER OBSERVER DESIGN (3 points)
%  =====================================================================
fprintf('\n========== T1: Luenberger Observer ==========\n');

% Check observability
Qb = obsv(A, C);
rank_Qb = rank(Qb);
fprintf('Observability matrix rank: %d (required: 3)\n', rank_Qb);
fprintf('det(Qb) = %.6f\n', det(Qb));

% Observer pole selection:
% The system poles have real parts: Re(p1,2) = -4.548, Re(p3) = -5.928
% For the observer to converge at least 2x faster, we need observer poles
% with real parts at least twice as large in magnitude.
% Minimum real parts: 2*(-4.548) = -9.096 and 2*(-5.928) = -11.856
% We choose well-separated real poles: q = [-12, -14, -16]

q = [-12, -14, -16];
fprintf('Observer poles: q = [%d, %d, %d]\n', q(1), q(2), q(3));

% Compute observer gain h using place
% Observer dynamics: x_hat_dot = A*x_hat + b*u + h*(y - C*x_hat)
% Error dynamics:   e_dot = (A - h*C)*e
% Using duality:    h = place(A', C', q).'
h = place(A', C', q).';

fprintf('Observer gain h:\n'); disp(h');

% Verify observer poles
eig_obs = eig(A - h*C);
fprintf('Eigenvalues of (A - h*C):\n');
disp(eig_obs');

% T1 simulation parameters
u_T1 = 1;        % constant voltage [V]
tau_ext_T1 = 0;   % no external torque [Nm]

%% =====================================================================
%  T2: STATE FEEDBACK CONTROLLER DESIGN (3 points)
%  =====================================================================
fprintf('\n========== T2: State Feedback Controller ==========\n');

% a) Controllability check
Qs = ctrb(A, b);
rank_Qs = rank(Qs);
fprintf('Controllability matrix rank: %d (required: 3)\n', rank_Qs);
fprintf('det(Qs) = %.6f\n', det(Qs));

% b) Characteristic polynomial
syms s;
char_poly = det(s*eye(3) - A);
char_poly = expand(char_poly);
fprintf('Characteristic polynomial det(sI - A):\n');
disp(char_poly);

% c) Extract coefficients: det(sI-A) = s^3 + a2*s^2 + a1*s + a0
a_vec = double(sym2poly(char_poly));  % [1, a2, a1, a0]
fprintf('Coefficients [1, a2, a1, a0] = [%.4f, %.4f, %.4f, %.4f]\n', ...
    a_vec(1), a_vec(2), a_vec(3), a_vec(4));

% IMPORTANT: sym2poly returns descending order [s^3, s^2, s^1, s^0]
a2 = a_vec(2);
a1 = a_vec(3);
a0 = a_vec(4);

% d) Auxiliary matrix W (Eq. 2.8 in script)
W = [a1, a2, 1;
     a2, 1,  0;
     1,  0,  0];
fprintf('Auxiliary matrix W:\n'); disp(W);

% e) Transformation matrix T = Qs * W
T = Qs * W;
fprintf('Transformation matrix T:\n'); disp(T);
fprintf('det(T) = %.6f\n', det(T));

% Verify: A_R = T^(-1)*A*T should be controllable canonical form
A_R = T \ A * T;
fprintf('A_R (controllable canonical form):\n'); disp(A_R);

% f) Desired closed-loop poles: p1,2 = -10, p3 = -20
% Desired polynomial: (s+10)^2 * (s+20) = s^3 + 40*s^2 + 500*s + 2000
p_desired = [-10, -10, -20];
P_desired = poly(p_desired);  % [1, 40, 500, 2000]
a2_star = P_desired(2);
a1_star = P_desired(3);
a0_star = P_desired(4);
fprintf('Desired polynomial: s^3 + %.0f*s^2 + %.0f*s + %.0f\n', ...
    a2_star, a1_star, a0_star);

% Feedback gain in canonical coordinates (Eq. 2.12)
k_R = [a0 - a0_star, a1 - a1_star, a2 - a2_star];
fprintf('k_R (canonical) = [%.4f, %.4f, %.4f]\n', k_R);

% Transform back to original coordinates: k^T = k_R * T^(-1)
k = (k_R / T);  % row vector k^T
fprintf('\n*** Feedback gain k^T = [%.6f, %.6f, %.6f] ***\n', k);

% Verify: eigenvalues of (A + b*k) should match desired poles
eig_cl = eig(A + b*k);
fprintf('Closed-loop eigenvalues of (A + b*k^T):\n');
disp(eig_cl');
fprintf('Desired: [%.1f, %.1f, %.1f]\n', p_desired);

% Verification method: Compare eigenvalues
if max(abs(sort(real(eig_cl)) - sort(p_desired))) < 1e-6
    fprintf('*** k verification: PASSED ***\n');
else
    fprintf('*** k verification: FAILED ***\n');
end

% Set point for T2
phi_d = 1;  % desired angle [rad]

%% =====================================================================
%  T3: INTEGRATOR COMPENSATOR (2 points)
%  =====================================================================
fprintf('\n========== T3: Integrator Compensator ==========\n');

% Add integrator to eliminate steady-state error
% Integrator state: x_I_dot = phi_d - y
% Control law: u = k^T * x_hat + kI * x_I
% Start with small gains (< 1), increase until SS error -> 0

kI = 1.0;
fprintf('Integrator gain kI = %.1f\n', kI);
fprintf('(Tuned by starting from kI < 1 and increasing until SS error -> 0)\n');

% We use the REAL angle phi for the integrator error (not estimated phi_hat)
% Reason: phi is directly measured (system output y), so using it avoids
% accumulation of observer estimation errors in the integrator.
fprintf('Integrator feedback: real angle phi (directly measured)\n');

%% =====================================================================
%  T4: DISTURBANCE OBSERVER (2 points)
%  =====================================================================
fprintf('\n========== T4: Disturbance Observer ==========\n');

% Extend the system to estimate the constant disturbance tau_ext
% New state: x_tilde = [phi; phi_dot; i; tau_ext]
% Since tau_ext is constant: d(tau_ext)/dt = 0
%
% The disturbance enters the mechanical equation:
% (J+ml^2)*phi_ddot = km*i - d*phi_dot - mlg*sin(phi) + tau_ext
% So the disturbance input vector is: b_d = [0; 1/Jt; 0]

%b_d = [0; 1/Jt; 0];

% Extended system matrices (Eq. 2.22-2.23)
A_bar = [A,          b;
         zeros(1,3), 0  ];

b_bar = [b; 0];

C_bar = [C, 0];

fprintf('Extended system matrix A_bar (4x4):\n'); disp(A_bar);
fprintf('Extended b_bar: '); disp(b_bar');
fprintf('Extended C_bar: '); disp(C_bar);

% Check observability of extended system
Qb_bar = obsv(A_bar, C_bar);
rank_Qb_bar = rank(Qb_bar);
fprintf('Extended observability rank: %d (required: 4)\n', rank_Qb_bar);

% Choose 4 observer poles (at least 2x faster than system)
q_bar = [-20, -22, -24, -26];

% Compute extended observer gain
h_bar = place(A_bar', C_bar', q_bar).';

fprintf('Extended observer gain h_bar:\n'); disp(h_bar');

% Verify
eig_obs_bar = eig(A_bar - h_bar*C_bar);
fprintf('Extended observer eigenvalues:\n'); disp(eig_obs_bar');

% External disturbance for simulation
tau_ext_T4 = 0.2;  % [Nm]

% Control law with disturbance rejection (Eq. 2.26):
% u = k^T * x_hat - x_hat_s
% where x_hat_s is the estimated disturbance
% (In T4, u = 0 for the basic simulation)

fprintf('\n========== SUMMARY ==========\n');
fprintf('System eigenvalues: p1,2 = %.3f +/- %.3fi, p3 = %.3f\n', ...
    real(eigenvalues_A(1)), abs(imag(eigenvalues_A(1))), real(eigenvalues_A(3)));
fprintf('Observer gain h      = [%.4f, %.4f, %.4f]\n', h);
fprintf('Observer poles        = [%d, %d, %d]\n', q);
fprintf('Feedback gain k^T    = [%.6f, %.6f, %.6f]\n', k);
fprintf('CL poles              = [%.1f, %.1f, %.1f]\n', p_desired);
fprintf('Integrator gain kI   = %.1f\n', kI);
fprintf('Extended obs gain     = [%.4f, %.4f, %.4f, %.4f]\n', h_bar);
fprintf('Extended obs poles    = [%d, %d, %d, %d]\n', q_bar);
