%% Step 1: Task 1 Baseline (Kinematic + Full ROS 2 Sensor Noise)
clc;
root_dir = fileparts(fileparts(mfilename('fullpath')));
addpath(root_dir); setup_paths();

fprintf('=== STEP 1: TASK 1 BASELINE (KINEMATIC + FULL SENSOR NOISE) ===\n');
res = simulate_task1(false, false);

if usejava('desktop')
    figure('Name', 'Step 1: Task 1 Trajectory', 'NumberTitle', 'off');
    image(imread(fullfile(root_dir, 'plots', 'task1_trajectory.png')));
    axis image off;
end
