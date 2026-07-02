% Information matrix
% * NOTE: students should build the whole function having 'planar3R_Y'
function Gamma_b = calc_Gamma(Q, dQ, ddQ, params)
    % This function should calculate the information matrix Gamma_b.
    % Hint: Use the function "planar3R_Y" to calculate the minimal parameter
    % regressor of coriolis joint torque vector 
    %
    % <<YOUR CODE HERE>>
    Gamma_b = zeros(3*size(Q,2),9);
    no_Points = size(Q,2);
    Gamma_b = zeros(3*no_Points, 9);
    g = params.g_base;   % use the gravity vector already defined for the model, don't hardcode
    
    % Loop over no of points
    for i = 1:no_Points
        pos = Q(:,i);
        vel = dQ(:,i);
        acc = ddQ(:,i);

        Y_matrix = planar3R_Y(pos, vel, acc, g, params.pkin(1:2));
        Gamma_b(3*(i-1)+1 : 3*(i-1)+3, :) = Y_matrix;
    end

end

