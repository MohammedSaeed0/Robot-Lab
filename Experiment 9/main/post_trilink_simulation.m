%% Plot robot

PLOT_RESULTS = 0;
if PLOT_RESULTS == 1
    figure;
    exc_plot(Time,Q',params,X_d');
end

RUN_IDENTIFICATION = 0;
if RUN_IDENTIFICATION == 1
    % <<YOUR CODE HERE>>
end
