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
eig(A)

% Create state-space model based on matrices defined above 
lin_sys = ss(A,B,C,D);



