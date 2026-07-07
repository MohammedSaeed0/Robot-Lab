% Information matrix
% * NOTE: students should build the whole function having 'planar3R_Y'
function Gamma_b = calc_Gamma(Q, dQ, ddQ, params)
    % This function should calculate the information matrix Gamma_b.
    % Hint: Use the function "planar3R_Y" to calculate the minimal parameter
    % regressor of coriolis joint torque vector 
    %
    % The information matrix is obtained by stacking the minimal-parameter
    % regressor Y_m(q,dq,ddq) (3x9) evaluated at every sampled point of the
    % identification trajectory:
    %   Gamma_b = [ Y_m(t_1); Y_m(t_2); ... ; Y_m(t_N) ]   ((3N)x9)
    N       = size(Q,2);                 % number of samples (columns)
    Gamma_b = zeros(3*N, 9);

    for i = 1:N
        Y = planar3R_Y(Q(:,i), dQ(:,i), ddQ(:,i), ...
                       params.g_base, params.pkin(1:2));   % 3x9 regressor
        Gamma_b(3*(i-1)+1 : 3*i, :) = Y;
    end
end

