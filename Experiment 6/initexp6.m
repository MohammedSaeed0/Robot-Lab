%% Init

close all;clear;clc;

g   = 9.81;

J  = 0.001;
d  = 0.1;
ke = 0.1;
km = 0.1;
L  = 0.01;
R  = 0.1;
m  = 1;
l  = 0.1375;

%% Define linearized system 
% Define total inertia
J_tot = J + m*l^2;

% Define state-space matrices
A = [0,                1,         0;
    -m*g*l/(J_tot), -d/J_tot, km/J_tot;
     0,                -ke/L,     -R/L];

B = [0 ; 0 ; 1/L];
C = [1 0 0];
D = [0]; %#ok

% Ensure eigen values are consistent with those in the script
eig_A = eig(A)

% Define initial condition for the linear state-space model 
x_lin_init = [0;0;0];

% Create state-space model based on matrices defined above 
lin_sys = ss(A,B,C,D);

%% Task 1

% Observer initial condition
%x_hat_init_T1 = [0;0;0];
x_hat_init_T1 = [0.5;0.5;2.0];

% Design the observer gain 
% Scale only real parts, keep imaginary parts reasonable
sys_poles = eig(A);
%obs_poles = real(sys_poles)*3 + imag(sys_poles)*1i;
obs_poles = [-12, -14, -16];
h = place(A', C', obs_poles).';


%% Task 2
% Observer initial condition
x_hat_init_T2 = [0;0;0];

% Check controllability of the linearized system
Co = ctrb(A,B);
uncont = length(A) - rank(Co);

% Define symbolic and numerical characteristic polynomial
syms s;
cc_poly_sym = det(s*eye(3)-A);
a_full = sym2poly(cc_poly_sym);  % [1, a2, a1, a0] - length n+1
a = a_full(2:end);               % [a2, a1, a0] - remove leading 1, length n

% Define auxiliary matrix W
n = length(A);
W = zeros(n,n);
for i = 1:n
    W(i, :) = [a(n-i:-1:1), 1, zeros(1, i-1)];
end

% Transformation matrix T
T = Co * W;

% Verify: transform A to canonical form
AR = T\A*T;  % should give controllable canonical form

% Verify: eigen values of CCF same as original system
eig(AR)

% Desired characteristic polynomial 
des_cc_poly_sym = expand((s+10)^2 *(s+20));
a_full_des = sym2poly(des_cc_poly_sym);
a_des = a_full_des(2:end);

% Determine feedback gain matrix for CCF system 
kR = zeros(n,1);
for i = 1:n
    % order in a_full and a_full_des is [a2,a1,a0] thats why n-(i-1)
    kR(i) = a(n-i+1) - a_des(n-i+1);
end

% Determine feedback gain for normal system - its transposed to be used
% directly in control loop
k_T = kR.'/T;

% Verify: k_T correct and places poles at -10,-10,-20
eig(A + B*k_T)

% Define setpoint angle 
Angle_des = 1;

%% Task 3

% Observer initial condition
x_hat_init_T3 = [0;0;0];

% Integral initial condition
integral_init = 0;

% Define the integrator gain
% kI = 1.5;
kI = 1.0;

%% Task 4 

% Observer initial condition
x_hat_init_T4 = [0;0;0;0];

% Define new system matrices for T4
A_T4 = [A , B; zeros(1,3), 0];
B_T4 = [B ; 0];
C_T4 = [C , 0];
D_T4 = 0;
sys_poles_T4 = eig(A_T4);

% Find observer gain based on new linearized system
% obs_poles_T4 = real(sys_poles_T4)*3 + imag(sys_poles_T4)*1i;
% obs_poles_T4(obs_poles_T4 == 0) = -7;  % move zero pole to negative value - associated with xs
obs_poles_T4 = [-20, -22, -24, -26];
h_T4 = place(A_T4', C_T4', obs_poles_T4).';

% Define external torque
ext_torque_T4 = 0.2;







