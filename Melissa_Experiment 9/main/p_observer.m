function r = p_observer(q, dq, p_hat, params)
    if params.flag_obs == true
        M_reg = planar3R_M_reg(q, params);
        % Generalized momentum p = M(q)*dq and momentum-observer residual
        %   r = K_O * (p - p_hat)                              (eq. (2))
        % where p_hat is the integral of dp_hat (see calc_dp_hat).
        p     = M_reg * dq;
        r     = params.K_O * (p - p_hat);
    else
        r = zeros(3,1);
    end
end

