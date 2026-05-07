% =========================================================================
% Author: Fernando Diaz Ledezma, fernando.diaz@tum.de, 2019-11            =
% (c) Lehrstuhl für Robotik und Systemintelligenz, TUM                    =
% =========================================================================

clc
close all

%% Initialization

T_smp      = 1E-3;
seed       = 0;
q_dist_var = (pi*0.005/2)^2 ;

%% Check in trajectory optimal parameters exist

if(~isfield(constPar,'a_opt'))
    warning('Trajectory parameters not available. Does <constPar.a_opt> have values?')
end

%% Open and configure model

sl_Modellname = 'RMIC_ident_experiment';
load_system(sl_Modellname)
open_system(sl_Modellname)
configSet = getActiveConfigSet(sl_Modellname);
set_param(configSet, 'Solver', 'ode4');
set_param(configSet, 'FixedStep', '1e-3');

%% << T3-A >> Run simulation
% The structure array 'sl' constains the required measurements, you can
% type the name of the variable in the command window to see its contents
% NOTE: remember to find a way to deal with the measurement noise

clc
constPar.test_trajectory = 0;

% <<YOUR CODE HERE>>
simOut      = sim(sl_Modellname, 'StopTime', '30'); 
sl          = get_simulink_outputs(simOut, sl_Modellname);



%% << T3-B >> Identification
% Set the information matrix and information vector based on the
% measurements collected above

clc
% <<YOUR CODE HERE>>

%% << T3-C >> Torque reproduction based on found minimal-parameters
% IMPORTANT: DO NOT change the code in this section!!!

clc 
figure

tau_star = reshape(F_mat*beta_b_star,constPar.noj,points); 

close all

for i=1:constPar.noj
    subplot(2,1,i)
    hold on
    title('Joint torque VS. Time')
    plot(sl.t,tau_m(:,i),'b','LineWidth',3)
    plot(sl.t(1:100:end),tau_star(i,1:100:end),'r--','LineWidth',3)
    ylabel(strcat('$\tau_',num2str(i),'(t)$ [Nm]'),'FontSize',20,'interpreter','latex')
    legend('Measured','Estimated')
    grid minor
end
xlabel('Time [s]','FontSize',20)

%% << T3-D >> Test with second trajectory

constPar.test_trajectory = 1;
lambdas = RMIC_get_fourier_lambdas(constPar.a_test, constPar.noj, constPar.nop, constPar.tend, constPar.omega, constPar.q_bound, constPar);
simOut  = sim(sl_Modellname, 'StopTime', '30'); 
sl      = get_simulink_outputs(simOut, sl_Modellname);
q       = sl.q_ref;
qD      = sl.dq_ref;
qDD     = sl.ddq_ref;
tau     = sl.tau_m;
points  = size(q_sim,1);
tau_star = reshape(RMIC_arm_inf_matrix(q, qD, qDD, points, constPar)*beta_b_star,constPar.noj,points); 

close all
figure
for i=1:constPar.noj
subplot(2,1,i)
hold on
title('Joint torque VS. Time')
plot(sl.t,tau(:,i),'b','LineWidth',3)
plot(sl.t(1:100:end),tau_star(i,1:100:end),'r--','LineWidth',3)
ylabel(strcat('$\tau_',num2str(i),'(t)$ [Nm]'),'FontSize',20,'interpreter','latex')
legend('Measured','Estimated')
grid minor
end
xlabel('Time [s]','FontSize',20)