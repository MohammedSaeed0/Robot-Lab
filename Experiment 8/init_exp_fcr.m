%% Simulation sampling time

T_s   = 0.001;

%% Planar manipulator parameters

m1    = 1;
m2    = 1;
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

%% Joint motor parameters =================================================

% Motor mechanical parameters
J_m = 0.001;
dv  = 0.1;

% Link mechanical parameters
m   = 1;
l   = 0.1375;
J_l = m*l^2;
d   = 0.1;

% Motor armature parameters
R   = 0.1;
L   = 0.001;
ku  = 0.01;
km  = 0.2;

% Elastic coupling coefficient
c_m = 1000;

%% Task 1
i_init_t1a = 0;
phi_m_init_t1a = 0;
phi_m_dot_init_t1a = 0;
V_inp_t1a = [6;1];

%% Task 2
q_l_des_t2 = 0;
F_des_t2 = 0.5;
q_A_init_t2 = 0;
a_mech_t2 = 0.5;
P_t2 = 5; 
I_t2 = 2;
D_t2 = 0.1;
N_t2 = 50;

%% Task 3
tau_m_t3 = 1;
tau_ext_t3 = 1;
tau_ext_time_t3 = 5;
var_t3 = 10^(-8);
KO_t3 = 0.05;
q_l_dot_est_init_t3 = 0;
