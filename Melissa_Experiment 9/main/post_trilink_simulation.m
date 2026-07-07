%% Plot robot

PLOT_RESULTS = 0;
if PLOT_RESULTS == 1
    figure;
    exc_plot(Time,Q',params,X_d');
end

RUN_IDENTIFICATION = 0;
if RUN_IDENTIFICATION == 1
    % ---- Base parameter identification ---------------------------------
    % Q, dQ, ddQ and Tau are logged by the Simulink model as 3xN arrays
    % (rows = joints, columns = time samples).

    % 1) Build the information (stacked regressor) matrix
    Gamma_b   = calc_Gamma(Q, dQ, ddQ, params);

    % 2) Stack the measured joint torques into a (3N)x1 vector.  Tau(:)
    %    stacks column-by-column -> [Tau(:,1); Tau(:,2); ...], matching the
    %    row order used inside calc_Gamma.
    tau_stack = Tau(:);

    % 3) Solve the least-squares problem for the base parameters
    beta_b_id = sol_base_par(Gamma_b, tau_stack);

    % 4) Compare against the actual base parameters
    beta_b_act = planar3R_beta(params.pkin(1:2), params.m, ...
                               params.mrSges, params.Ifges);

    fprintf('\n=== Base parameter identification ===\n');
    fprintf('%3s %14s %14s %14s\n', 'i', 'actual', 'estimated', 'abs. error');
    for i = 1:numel(beta_b_act)
        fprintf('%3d %14.6f %14.6f %14.3e\n', i, ...
            beta_b_act(i), beta_b_id(i), abs(beta_b_act(i)-beta_b_id(i)));
    end
    fprintf('Relative 2-norm error: %.3e\n', ...
        norm(beta_b_id - beta_b_act)/norm(beta_b_act));

    % Store for later use (e.g. copy into params.beta_b for Exercise II)
    assignin('base', 'beta_b_id', beta_b_id);
end
