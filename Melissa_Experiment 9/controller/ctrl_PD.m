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
    % calculate a torque.
    %   tau = K_p*(q_d - q) - K_d*dq
    % The desired joint velocity is zero here (only q_d is provided), so the
    % derivative action acts as pure damping on the measured joint velocity.
    K_p = diag([250; 150;  60]);   % proportional gains [Nm/rad]
    K_d = diag([ 30;  18;   8]);   % derivative (damping) gains [Nm*s/rad]

    tau = K_p*(q_d - q) - K_d*dq;
end

