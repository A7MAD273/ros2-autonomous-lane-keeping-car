%% Step 2: Task 2 Baseline (Dual-Obstacle Avoidance + Worst-Case HC-SR04 Noise)
clc;
root_dir = fileparts(fileparts(mfilename('fullpath')));
addpath(root_dir); setup_paths();

fprintf('=== STEP 2: TASK 2 BASELINE (WORST-CASE ULTRASONIC + FULL NOISE) ===\n');
res = simulate_task2(false);

if usejava('desktop')
    figure('Name', 'Step 2: Task 2 Trajectory', 'NumberTitle', 'off');
    image(imread(fullfile(root_dir, 'plots', 'task2_trajectory.png')));
    axis image off;
end
