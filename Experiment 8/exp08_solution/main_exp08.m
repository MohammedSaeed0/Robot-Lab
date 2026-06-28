%% main_exp08.m
% EXP 08: Force Control and Collision Observer
% Main script - runs all three tasks sequentially
%
% Usage: Run this script in MATLAB. It will produce all required plots.
% Make sure the working directory is set to the solution folder.

clear; clc; close all;

fprintf('========================================\n');
fprintf(' EXP 08: Force Control & Collision Observer\n');
fprintf('========================================\n\n');

fprintf('--- Task 1: Elastic Joint 2-Link Comparison ---\n');
task1_elastic;

fprintf('\n--- Task 2: Admittance Control ---\n');
task2_admittance;

fprintf('\n--- Task 3: Collision Observer ---\n');
task3_collision;

fprintf('\nAll tasks complete. Figures saved as .png files.\n');
