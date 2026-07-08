


%% Task 1: Identification experiment
RUN_IDENTIFICATION = 1;
if RUN_IDENTIFICATION == 1
    % Build information matrix
    Gamma_b = calc_Gamma(Q', dQ', ddQ', params);
    kappa = cond(Gamma_b);
    fprintf('cond(Gamma_b) = %.4e\n', kappa);

    % Stack torques
    Tau_stacked = reshape(Tau', [], 1);

    % Solve for base parameters
    beta_b = sol_base_par(Gamma_b, Tau_stacked);

    % Run act_base_par.m as a script to get the actual base parameters
    act_base_par;   % this should create/assign beta_b_act in the workspace

    % Compare
    disp(table(beta_b_act, beta_b, 'VariableNames', {'Actual','Estimated'}));
end

%% Plot robot
PLOT_RESULTS = 1;
if PLOT_RESULTS == 1
    figure;
    exc_plot(Time,Q',params,X_d');
end
