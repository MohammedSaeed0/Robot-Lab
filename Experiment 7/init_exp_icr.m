%% Assign values to variables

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

T_s=0.001;

%% Task 1
tau_t1 = [0.5 ; 3.0]; 

%% Task 2
% Desired angles
q1_des_t2 = 0.25;
q2_des_t2 = 0.4;

% Desired velocities
q1_dot_des_t2 = 0;
q2_dot_des_t2 = 0;

% Gains for Task 2.1
k_t2_1 = 10;
K_t2_1 = k_t2_1 * eye(2);

% Gains for Task 2.2
k_t2_2 = 25;
K_t2_2 = k_t2_2 * eye(2);

% Gains for Task 2.3
k_t2_3 = 50;
K_t2_3 = k_t2_3 * eye(2);
d_t2_3 = 5;
D_t2_3 = d_t2_3 * eye(2);
