%Base parameters --> Students should build the whole function <--
function beta_b =  sol_base_par( Gamma_b, Tau )
    %% Excercise 1
    % The measured joint torques over the whole trajectory are related to the
    % unknown base parameters through the (over-determined) linear system
    %   Tau = Gamma_b * beta_b
    % which is solved in the least-squares sense.  MATLAB's backslash
    % operator returns the minimum-residual solution of this system; it is
    % equivalent to the normal equations pinv(Gamma_b)*Tau but numerically
    % more robust.
    beta_b = Gamma_b \ Tau;
end

