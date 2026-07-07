function MK = planar3R_MK_R(q,params)
    % Here you have the Jacobian and mass matrix in joint space
    J = planar3R_Jac_R(q,params);
    M = planar3R_M_reg(q,params);

    % Cartesian (task-space) inertia matrix for the redundant case, eq. (4):
    %   M_K = J^{-T} * M * J^{-1}
    % Here J is the 2x3 translational Jacobian, so its Moore-Penrose
    % pseudoinverse pinv(J) (3x2) is used, yielding a 2x2 M_K.
    Jinv = pinv(J);
    MK   = Jinv.' * M * Jinv;
end 
