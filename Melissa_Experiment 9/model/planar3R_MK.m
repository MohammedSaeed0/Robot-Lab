function MK = planar3R_MK(q,params)
    % --> Already here
    J = planar3R_Jac(q,params);
    M = planar3R_M_reg(q,params);

    % Cartesian (task-space) inertia matrix, eq. (4):
    %   M_K = J^{-T} * M * J^{-1}
    % The Moore-Penrose pseudoinverse is used to invert the Jacobian.
    Jinv = pinv(J);
    MK   = Jinv.' * M * Jinv;
end 
