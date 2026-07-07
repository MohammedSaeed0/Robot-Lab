function CK = planar3R_CK_R(t,q,dq,params)
    % Here you have the Jacobian and Coriolis matrix in joint space
    J  = planar3R_Jac_R(q,params);
    % dJ = planar3R_dJac_R(t,q,params);
    dJ = planar3R_dJac_R_analytic(t, q, dq, params);
    C  = planar3R_C_reg(q, dq, params);
    
    % Here is the mass matrix in task (Cartesian) space
    MK = planar3R_MK_R(q,params);
    
    % Cartesian (task-space) Coriolis/centrifugal matrix, eq. (5):
    %   C_K = ( J^{-T} * C - M_K * Jdot ) * J^{-1}
    % J is the 2x3 translational Jacobian; pinv(J) (3x2) inverts it.
    Jinv = pinv(J);
    CK   = (Jinv.' * C - MK * dJ) * Jinv;
end 
