%Base parameters --> Students should build the whole function <--
function beta_b =  sol_base_par( Gamma_b, Tau )
    %% Excercise 1
    % This function should solve for the base parameters
    % <<YOUR CODE HERE>>
    beta_b = [];
    beta_b = pinv(Gamma_b) * Tau;
end

