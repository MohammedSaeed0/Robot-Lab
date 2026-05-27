close all
clear all
clc
clearvars

%% Assign values to variables

m1    = 10;
m2    = 7;
l1    = 1; 
lc1   = l1/2 ;
l2    = 1;
lc2   = l2/2;
h1    = 0.1;
delta = 0.05;
g     = 9.81;

I_com1 = diag([1/12*m1*(h1^2 + h1^2), 1/12*m1*(l1^2 + h1^2), 1/12*m1*(l1^2 + h1^2)]); 
I_com2 = diag([1/12*m2*(h1^2 + h1^2), 1/12*m2*(l2^2 + h1^2), 1/12*m2*(l2^2 + h1^2)]); 

[I1xx, I1xy, I1xz, I1yy, I1yz, I1zz] = deal(I_com1(1,1),I_com1(1,2),I_com1(1,3),I_com1(2,2),I_com1(2,3),I_com1(3,3));
[I2xx, I2xy, I2xz, I2yy, I2yz, I2zz] = deal(I_com2(1,1),I_com2(1,2),I_com2(1,3),I_com2(2,2),I_com2(2,3),I_com2(3,3));

T_s=0.001;

%%
tau_up = 200;
tau_down = -200;

%% My controllers
% Task 1 
Kp_t1 = diag([100,80]);
Kd_t1 = diag([25,20]);
Ki_t1 = diag([15,12]);

% Task 2 - PD gains via second order system design
wn_t2   = 13;   % natural frequency
zeta_t2 = 1;    % damping ratio (1 = critically damped)

Kp_t2 = diag([wn_t2^2,        wn_t2^2]);        
Kd_t2 = diag([2*zeta_t2*wn_t2, 2*zeta_t2*wn_t2]); 

% Task 3 
wn_t3   = 8;   % natural frequency
zeta_t3 = 1;    % damping ratio (1 = critically damped)

Kp_t3 = diag([wn_t3^2,          wn_t3^2]);          % = diag([169, 169])
Kd_t3 = diag([2*zeta_t3*wn_t3,  2*zeta_t3*wn_t3]);  % = diag([26,  26])
Ki_t3 = diag([20,20]);  % ki << kp*kd = 4394 ✅