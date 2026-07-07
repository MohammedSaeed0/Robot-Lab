% Impedance controller that calculates the desired torque based on 
% Cartesian motion error (translation only) and given impedance parameters
% 
% Input:
% t [s]
%   Current time
% q [3x1]
%   Generalized coordinates (joint angles) [rad]
% dq [3x1]
%   Generalized velocities (joint velocities) [rad/s]
% x_d [3x1]
%   Desired Cartesian position [m]
% dx_d [3x1]
%   Desired Cartesian velocities [m/s]
% ddx_d [3x1]
%   Desired Cartesian accelerations [m/s^2]
% params
%   Robot parameters
% 
% Output:
% tau [3x1]
%   Desired joint torques [Nm]
%
% 
% (C) Lehrstuhl für Robotik und Systemintelligenz, TUM
function tau = ctrl_imp_R(t, q, dq, x_d, dx_d, ddx_d, params)
    K_x  = diag([50;50]);
    x    = planar3R_fkin_R(q, params);
    J    = planar3R_Jac_R(q, params);
    MK   = planar3R_MK_R(q, params);
    CK   = planar3R_CK_R(t, q, dq, params);
    taug = planar3R_g_reg(q, params);
    D_x  = damping_design(K_x, MK);

    % Task-space impedance control law (translation only), eq. (3):
    %   tau = J^T * ( M_K*ddx_d + C_K*dx_d + D_x*(dx_d - dx) + K_x*(x_d - x) )
    %         + g(q)
    % Only the (x,y) part of the desired trajectory is used since this is a
    % redundant, position-only controller (orientation is left uncontrolled).
    xd       = x_d(1:2);
    dxd      = dx_d(1:2);
    ddxd     = ddx_d(1:2);

    dx       = J*dq;                 % actual Cartesian velocity [2x1]
    delta_x  = xd  - x;              % position error
    delta_dx = dxd - dx;            % velocity error

    F        = MK*ddxd + CK*dxd + D_x*delta_dx + K_x*delta_x;
    tau      = J.'*F + taug;         % map Cartesian wrench to joint torque
end

