function CK = planar3R_CK(t,q,dq,params)
    % --> Already here
    J  = planar3R_Jac(q,params);
    C  = planar3R_C_reg(q, dq, params);
    MK = planar3R_MK(q,params);
    %dJ = planar3R_dJac(t,q,params);
    dJ = planar3R_dJac_analytic(t, q, dq, params);

    % Cartesian (task-space) Coriolis/centrifugal matrix, eq. (5):
    %   C_K = ( J^{-T} * C - M_K * Jdot ) * J^{-1}
    Jinv = pinv(J);
    CK   = (Jinv.' * C - MK * dJ) * Jinv;
end 
