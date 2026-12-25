%% Step 6: Simscape Multibody 3D Playback — Task 1
clc;
root_dir = fileparts(fileparts(mfilename('fullpath')));
addpath(root_dir); setup_paths();

fprintf('=== STEP 6: SIMSCAPE MULTIBODY 3D — TASK 1 ===\n');
run_simscape_3d(1);
