%% Step 5: Multi-Rate Simulink Model Audit & Verification (Task 1 & Task 2)
clc;
root_dir = fileparts(fileparts(mfilename('fullpath')));
addpath(root_dir); setup_paths();

fprintf('=== STEP 5: SIMULINK MODEL AUDIT & VERIFICATION ===\n');
if usejava('desktop')
    open_system(fullfile(root_dir, 'models', 'amr_ackermann_sim.slx'));
end
verify_simulink();

if usejava('desktop')
    figure('Name', 'Step 5: Simulink vs. MATLAB Trajectories', 'NumberTitle', 'off');
    image(imread(fullfile(root_dir, 'plots', 'simulink_vs_matlab.png')));
    axis image off;
end
