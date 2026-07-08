% 1. Running Experiment 1 
1. Make EXERCISE variable = 1 in init_params_trilink.m 
2. Make RUN_IDENTIFICATION = 1 in post_trilink_simulation.m 
3. Comment these three lines of code in init_params_trilink.m to use original parameters
S = load("beta_b.mat");
beta_b = S.beta_b;
params.beta_b = beta_b; 
4. params.flag_reg = false;

% 2. Running Experiment 2
1. Make EXERCISE variable = 2 in init_params_trilink.m 
2. Make RUN_IDENTIFICATION = 0 in post_trilink_simulation.m (not necessary, just do not use IDENTIFICATION RESULTS)
3. Uncomment these three lines of code in init_params_trilink.m to use estimated parameters and NOT the original ones
S = load("beta_b.mat");
beta_b = S.beta_b;
params.beta_b = beta_b;
4. params.flag_reg = true;
5. Change tau_ext from 1 to 2 in switch case to see the collision observer with different types of external torques

% 3. Running Experiment 3
1. Make EXERCISE variable = 3 in init_params_trilink.m 
2. Make RUN_IDENTIFICATION = 0 in post_trilink_simulation.m (not necessary, just do not use IDENTIFICATION RESULTS)
3. Uncomment these three lines of code in init_params_trilink.m to use estimated parameters and NOT the original ones
S = load("beta_b.mat");
beta_b = S.beta_b;
params.beta_b = beta_b;
4. params.flag_reg = true;
5. tau_ext should be equal to 1 in case 3

% 3. Running Experiment 4
1. Make EXERCISE variable = 4 in init_params_trilink.m 
2. Make RUN_IDENTIFICATION = 0 in post_trilink_simulation.m (not necessary, just do not use IDENTIFICATION RESULTS)
3. Uncomment these three lines of code in init_params_trilink.m to use estimated parameters and NOT the original ones
S = load("beta_b.mat");
beta_b = S.beta_b;
params.beta_b = beta_b;
4. params.flag_reg = true;
3. tau_ext should be equal to 0 in case 4 - set to 1 too for comparison