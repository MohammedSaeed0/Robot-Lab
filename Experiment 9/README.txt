% 1. Running Experiment 1 
1. Make EXERCISE variable = 1 in init_params_trilink.m 
2. Make RUN_IDENTIFICATION = 1 in post_trilink_simulation.m 
3. Comment these three lines of code in init_params_trilink.m to use original parameters
S = load("beta_b.mat");
beta_b = S.beta_b;
params.beta_b = beta_b; 

% 2. Running Experiment 2
1. Make EXERCISE variable = 2 in init_params_trilink.m 
2. Make RUN_IDENTIFICATION = 0 in post_trilink_simulation.m (not necessary, just do not use IDENTIFICATION RESULTS)
3. Uncomment these three lines of code in init_params_trilink.m to use estimated parameters and NOT the original ones
S = load("beta_b.mat");
beta_b = S.beta_b;
params.beta_b = beta_b;
4. Change tau_ext from 1 to 2 in switch case to see the collision observer with different types of 

% 3. Running Experiment 3
1. Make EXERCISE variable = 3 in init_params_trilink.m 
2. Make RUN_IDENTIFICATION = 0 in post_trilink_simulation.m (not necessary, just do not use IDENTIFICATION RESULTS)