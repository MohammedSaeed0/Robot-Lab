% ************************************************************************* 
% PD controller that calculates the desired torque based on a given
% motion error
% *************************************************************************

% Input:
% t [s]
%   Current time
% q [3x1]
%   Generalized coordinates (joint angles) [rad]
% q_d [3x1]
%   Desired generalized coordinates (joint angles) [rad]
% dq [3x1]
%   Generalized velocities (joint velocities) [rad/s]
% 
% Output:
% tau [3x1]
%   Desired joint torques [Nm]
%
% 
% (C) Lehrstuhl für Robotik und Systemintelligenz, TUM
function tau = ctrl_PD(t, q, q_d, dq)
    %% Exercise I
    % From the given desired and current joint angles the pd controller should
    % calculate a torque
    % <<YOUR CODE HERE>>
    tau = zeros(3,1);

    % My code starts here 
    % Define important parameters
    Kp = diag([180, 60, 30]);   % tune per-joint
    Kd = diag([18, 6, 3]);

    dq_d = zeros(3,1);
    err     = q_d - q;
    err_dot = dq_d - dq;       % use true desired velocity
    
    % Control Law
    tau = Kp*err + Kd*err_dot;

end

