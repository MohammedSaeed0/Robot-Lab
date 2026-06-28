%% simulink_instructions.m
% Instructions for building the Simulink models for EXP 08
%
% The MATLAB scripts (task1/2/3) compute the same results as Simulink.
% Below are step-by-step instructions for building the Simulink block
% diagrams required for the report screenshots.
%
% =========================================================================
% GENERAL SETUP (apply to all models):
%   1. Model Configuration Parameters -> Solver: Fixed-Step, ode4
%   2. Fixed-step size: T_s (= 0.001)
%   3. Model callback InitFcn: init_exp_fcr  (runs parameter script)
%   4. To Workspace blocks: format = Array
%   5. Scopes: uncheck "Limit data points to..."
% =========================================================================
%
%% T1: Elastic 2-Link Robot Arm
% --------------------------------
% Start from the existing "2-link robot arm" block in required_blocks.slx.
%
% For EACH joint (Joint 1 and Joint 2):
%
%   Electrical Circuit:
%     [Constant: u_i] --> [Sum1: +u -R*i -ku*dphi_m] --> [Gain: 1/L] --> [Integrator] --> i
%     i --> [Gain: R]  --> back to Sum1 (negative)
%     dphi_m --> [Gain: ku] --> back to Sum1 (negative)
%     i --> [Gain: km] --> tau_m
%
%   Motor-Side Dynamics:
%     [Sum: +tau_m -dv*dphi_m +c*(phi_l-phi_m)] --> [Gain: 1/J_m] --> [Integrator] --> dphi_m
%     dphi_m --> [Integrator] --> phi_m
%     dphi_m --> [Gain: dv] --> feedback to Sum (negative)
%     [Sum: phi_l - phi_m] --> [Gain: c_m] --> feedback to Sum (positive)
%
%   Connect spring torques to 2-link robot arm input (tau_j):
%     tau_spring = [c*(phi_m1-phi_l1); c*(phi_m2-phi_l2)]
%     phi_l (from robot arm output q_l) feeds back to motor dynamics
%
%   For the simplified model (no electrical):
%     Replace the electrical circuit with: [Constant: u_i] --> [Gain: km/R]
%     This gives tau_m = km/R * u directly.
%
%   To compare both: copy the entire system, modify one copy.
%   Run for c_m = 1000, 0.5, 0.1 and compare link angle outputs.
%
%% T2: Admittance Control (1-Link Elastic)
% --------------------------------
% Use the "simplified elastic link" block from required_blocks.slx.
%
%   Block Diagram:
%     [Constant: F_d=0.5] --> [Sum: F_d - F_k] --> [Gain: a_mech] --> [Integrator] --> x_EA
%     x_EA + x_Ed(=0) --> phi_ref
%     phi_ref - phi_l --> [PID Controller] --> tau_PID
%     phi_l --> [sin] --> [Gain: m*g*l] --> g_comp
%     tau_PID + g_comp --> tau_m (input to elastic link)
%     Spring torque (from elastic link output tau_msrd) --> F_k (feedback)
%
%   PID block: from Simulink library -> Continuous -> PID Controller
%   Use PID Tuner to set gains with minimal oscillation.
%   Start with: Kp=20, Ki=5, Kd=0.5
%
%   For the comparison: change a_mech from 0.1 to 0.5 and re-run.
%
%% T3: Collision Observer (1-Link Rigid)
% --------------------------------
% Use the "simplified stiff link" block from required_blocks.slx.
%
%   Plant Setup:
%     [Constant: 1] --> tau_m input
%     [Step: StepTime=5, Init=0, Final=1, SampleTime=0] --> tau_ext input
%
%   Inverse Dynamics Observer:
%     phi_meas --> [Sum: +noise] --> phi_noisy
%     phi_noisy --> [Discrete Derivative] --> dphi_dd
%     dphi_dd --> [Discrete Derivative] --> ddphi_dd
%     [Sum: tau_m - J_l*ddphi - mgl*sin(phi) - dv*dphi] --> tau_ext_hat
%
%   Noise (part d):
%     [Random Number: Mean=0, Var=1e-8, SampleTime=0] --> added to phi
%
%   Velocity Observer:
%     [Sum: tau_m - mgl*sin(phi) - dv*dphi_hat - r_hat] --> [Gain: 1/J_l]
%       --> [Integrator] --> dphi_hat
%     [Sum: dphi_hat - dphi_dd] --> [Gain: K_O] --> r_hat
%     r_hat is the estimated external torque
%
%   K_O = 0.05 (observer gain)
%
%   Connect scopes and To Workspace blocks to record:
%     - dphi_dd (estimated velocity from discrete derivative)
%     - dphi_hat (estimated velocity from observer)
%     - tau_ext_hat (inverse dynamics estimate)
%     - r_hat (observer estimate)
% =========================================================================
