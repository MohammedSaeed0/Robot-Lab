function r = p_observer(q, dq, p_hat, params)
    if params.flag_obs == true
        M_reg = planar3R_M_reg(q, params);
        % <<YOUR CODE HERE>>
        r     = zeros(3,1);
    else
        r = zeros(3,1);
    end
end

