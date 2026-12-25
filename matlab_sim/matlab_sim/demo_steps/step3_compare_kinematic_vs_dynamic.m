%% Step 3: Kinematic vs. Rigid-Body Dynamic Physics Comparison
clc;
root_dir = fileparts(fileparts(mfilename('fullpath')));
addpath(root_dir); setup_paths();

fprintf('=== STEP 3: KINEMATIC vs. DYNAMIC PHYSICS COMPARISON ===\n');
compare_kinematic_vs_dynamic();

if usejava('desktop')
    figure('Name', 'Step 3: Kinematic vs. Dynamic', 'NumberTitle', 'off');
    image(imread(fullfile(root_dir, 'plots', 'kinematic_vs_dynamic.png')));
    axis image off;
end
