%% Step 7: Simscape Multibody 3D Playback — Task 2
clc;
root_dir = fileparts(fileparts(mfilename('fullpath')));
addpath(root_dir); setup_paths();

fprintf('=== STEP 7: SIMSCAPE MULTIBODY 3D — TASK 2 ===\n');
run_simscape_3d(2);
