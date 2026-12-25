%% Step 4: Synthetic 640x480 Camera Perception Pipeline Demo
clc;
root_dir = fileparts(fileparts(mfilename('fullpath')));
addpath(root_dir); setup_paths();

fprintf('=== STEP 4: SYNTHETIC 640x480 CAMERA PERCEPTION PIPELINE ===\n');
p = params();
[off_s, hdg_s] = camera_lane_detector([2.0; 2.02; deg2rad(1.5); 2.0; 0.0], 2.0, p);
fprintf('Static check (true: -3.57 cm, -1.50 deg) -> est: %.2f cm, %.2f deg\n', off_s*100, rad2deg(hdg_s));

res_img = simulate_task1(false, true);

if usejava('desktop')
    figure('Name', 'Step 4: Synthetic Camera Frame & Tape Mask', 'NumberTitle', 'off');
    image(imread(fullfile(root_dir, 'plots', 'camera_pipeline_demo.png')));
    axis image off;
end
