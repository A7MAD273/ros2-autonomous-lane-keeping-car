function build_simscape_3d()
%BUILD_SIMSCAPE_3D Programmatically builds amr_simscape_3d.slx (Simscape Multibody)
%   using exact dimensions from params.m. Driven by logged outputs from
%   amr_ackermann_sim.slx (via run_simscape_3d.m) for smooth 3D playback.

if ~license('test', 'SimMechanics')
    error('Simscape Multibody (SimMechanics) license is not available.');
end

addpath(fileparts(fileparts(mfilename('fullpath'))));
setup_paths();
p = params();
model_name = 'amr_simscape_3d';
sim_dir = fileparts(mfilename('fullpath'));
model_path = fullfile(sim_dir, [model_name '.slx']);

if bdIsLoaded(model_name), close_system(model_name, 0); end
if exist(model_path, 'file'), delete(model_path); end

new_system(model_name);
open_system(model_name);
set_param(model_name, 'SolverType', 'Variable-step', 'Solver', 'ode15s', ...
    'StopTime', '11.0');

%% 1. World Frame, Mechanism Configuration, Solver Configuration
add_block('sm_lib/Frames and Transforms/World Frame', [model_name '/World'], 'Position', [40 80 80 120]);
add_block('sm_lib/Utilities/Mechanism Configuration', [model_name '/MechConfig'], ...
    'GravityVector', '[0 0 -9.81]', 'Position', [40 160 80 200]);
add_block('nesl_utility/Solver Configuration', [model_name '/SolverConfig'], 'Position', [40 240 80 280]);

add_line(model_name, 'World/RConn1', 'MechConfig/RConn1');
add_line(model_name, 'World/RConn1', 'SolverConfig/RConn1');

%% 2. Ground Plane, Task 1 & Task 2 Tapes, and Task 2 Obstacles
env_sub = [model_name '/Track_and_Obstacles'];
add_block('simulink/Ports & Subsystems/Subsystem', env_sub, 'Position', [150 60 280 140]);
clear_sub(env_sub);
add_block('nesl_utility/Connection Port', [env_sub '/W'], 'Side', 'Left', 'Position', [20 100 50 114]);

% Floor covering both Task 1 (y=2.0) and Task 2 (y=0.0)
add_static_box(env_sub, 'Floor', [11.6 3.8 0.02], [5.0 1.0 -0.01], 0, [0.72 0.72 0.74]);

% Task 1 tapes (y = 2.0 +- 0.2095)
add_static_box(env_sub, 'T1_Tape_L', [p.tape_length p.tape_width 0.002], [p.tape_length/2, p.task1_lane_centre_y + p.lane_width/2, 0.001], 0, [0.05 0.05 0.05]);
add_static_box(env_sub, 'T1_Tape_R', [p.tape_length p.tape_width 0.002], [p.tape_length/2, p.task1_lane_centre_y - p.lane_width/2, 0.001], 0, [0.05 0.05 0.05]);

% Task 2 tapes (y = -0.419, 0, +0.419)
add_static_box(env_sub, 'T2_Tape_L', [p.tape_length p.tape_width 0.002], [p.tape_length/2,  p.lane_width, 0.001], 0, [0.05 0.05 0.05]);
add_static_box(env_sub, 'T2_Tape_C', [p.tape_length p.tape_width 0.002], [p.tape_length/2,  0.0,          0.001], 0, [0.05 0.05 0.05]);
add_static_box(env_sub, 'T2_Tape_R', [p.tape_length p.tape_width 0.002], [p.tape_length/2, -p.lane_width, 0.001], 0, [0.05 0.05 0.05]);

% Task 2 obstacles (0.30 x 0.30 x 0.30 m)
add_static_box(env_sub, 'Obstacle_1', [p.obstacle_box_size p.obstacle_box_size 0.30], ...
    [p.obstacle_1_x, p.obstacle_1_y, 0.15], p.obstacle_1_yaw_deg, [0.68 0.48 0.25]);
add_static_box(env_sub, 'Obstacle_2', [p.obstacle_box_size p.obstacle_box_size 0.30], ...
    [p.obstacle_2_x, p.obstacle_2_y, 0.15], p.obstacle_2_yaw_deg, [0.68 0.48 0.25]);

add_line(model_name, 'World/RConn1', 'Track_and_Obstacles/LConn1');

%% 3. Planar Joint (x, y, psi) + Motion Inputs
add_block('sm_lib/Joints/Planar Joint', [model_name '/Vehicle_Planar_Joint'], ...
    'Position', [170 200 260 280]);
% Configure Planar Joint primitives for motion input
pj = [model_name '/Vehicle_Planar_Joint'];
set_param(pj, 'PxMotionActuationMode', 'InputMotion', 'PyMotionActuationMode', 'InputMotion', 'RzMotionActuationMode', 'InputMotion', ...
    'PxTorqueActuationMode', 'ComputedTorque', 'PyTorqueActuationMode', 'ComputedTorque', 'RzTorqueActuationMode', 'ComputedTorque');

add_motion_input(model_name, 'sm_x',   [30 330 90 355],  'Vehicle_Planar_Joint', 1);
add_motion_input(model_name, 'sm_y',   [30 370 90 395],  'Vehicle_Planar_Joint', 2);
add_motion_input(model_name, 'sm_psi', [30 410 90 435],  'Vehicle_Planar_Joint', 3);

add_line(model_name, 'World/RConn1', 'Vehicle_Planar_Joint/LConn1');

%% 4. Vehicle Body (Chassis, Sensors, 4 Wheels, Front Steering Knuckles)
add_block('sm_lib/Frames and Transforms/Rigid Transform', [model_name '/Axle_Height'], ...
    'TranslationMethod', 'Cartesian', 'TranslationCartesianOffset', sprintf('[0 0 %.4f]', p.wheel_radius), ...
    'Position', [320 205 380 245]);
add_line(model_name, 'Vehicle_Planar_Joint/RConn1', 'Axle_Height/LConn1');

% Chassis + Sensors
c_x = (p.wheelbase + p.front_overhang - p.rear_overhang) / 2.0;
add_static_box_to_port(model_name, 'Axle_Height/RConn1', 'Chassis', ...
    [p.overall_length, p.chassis_width, p.chassis_height], [c_x, 0, 0.01], 0, [0.08 0.35 0.85], [460 150]);
add_static_box_to_port(model_name, 'Axle_Height/RConn1', 'Camera_Marker', ...
    [0.03, 0.04, 0.02], [p.camera_x, 0, p.camera_height - p.wheel_radius], 0, [1.0 0.45 0.05], [460 220]);
add_static_box_to_port(model_name, 'Axle_Height/RConn1', 'Ultrasonic_Marker', ...
    [0.01, 0.045, 0.02], [p.ultrasonic_x_urdf, 0, p.ultrasonic_height - p.wheel_radius], 0, [0.1 0.85 0.85], [460 290]);

% Rear Wheels (Revolute about Y)
add_wheel_assembly(model_name, 'Axle_Height/RConn1', 'Rear_Left',  [0,  p.track_width/2, 0], false, '', 'sm_spin_l', p, [460 360]);
add_wheel_assembly(model_name, 'Axle_Height/RConn1', 'Rear_Right', [0, -p.track_width/2, 0], false, '', 'sm_spin_r', p, [460 440]);

% Front Steered Wheels
add_wheel_assembly(model_name, 'Axle_Height/RConn1', 'Front_Left',  [p.wheelbase,  p.kingpin_spacing/2, 0], true, 'sm_dl', 'sm_spin_l', p, [460 520]);
add_wheel_assembly(model_name, 'Axle_Height/RConn1', 'Front_Right', [p.wheelbase, -p.kingpin_spacing/2, 0], true, 'sm_dr', 'sm_spin_r', p, [460 600]);

save_system(model_name, model_path);
fprintf('Saved Simscape Multibody 3D model to: %s\n', model_path);
end

%% =========================================================================
function clear_sub(sub)
blks = find_system(sub, 'SearchDepth', 1, 'LookUnderMasks', 'all');
for i = 2:numel(blks), delete_block(blks{i}); end
lines = find_system(sub, 'FindAll', 'on', 'SearchDepth', 1, 'Type', 'line');
for i = 1:numel(lines), delete_line(lines(i)); end
end

function add_static_box(sub, name, sz, pos, yaw_deg, col)
tf = [sub '/TF_' name];
bd = [sub '/Body_' name];
add_block('sm_lib/Frames and Transforms/Rigid Transform', tf, ...
    'TranslationMethod', 'Cartesian', 'TranslationCartesianOffset', mat2str(pos), ...
    'RotationMethod', 'StandardAxis', 'RotationStandardAxis', '+Z', 'RotationAngle', num2str(yaw_deg));
add_block('sm_lib/Body Elements/Brick Solid', bd, ...
    'BrickDimensions', mat2str(sz), 'GraphicDiffuseColor', mat2str(col));
add_line(sub, 'W/RConn1', ['TF_' name '/LConn1']);
add_line(sub, ['TF_' name '/RConn1'], ['Body_' name '/RConn1']);
end

function add_static_box_to_port(mdl, src_port, name, sz, pos, yaw_deg, col, xy)
tf = [mdl '/TF_' name];
bd = [mdl '/Body_' name];
add_block('sm_lib/Frames and Transforms/Rigid Transform', tf, ...
    'TranslationMethod', 'Cartesian', 'TranslationCartesianOffset', mat2str(pos), ...
    'RotationMethod', 'StandardAxis', 'RotationStandardAxis', '+Z', 'RotationAngle', num2str(yaw_deg), ...
    'Position', [xy(1) xy(2) xy(1)+50 xy(2)+35]);
add_block('sm_lib/Body Elements/Brick Solid', bd, ...
    'BrickDimensions', mat2str(sz), 'GraphicDiffuseColor', mat2str(col), ...
    'Position', [xy(1)+90 xy(2) xy(1)+140 xy(2)+35]);
add_line(mdl, src_port, ['TF_' name '/LConn1']);
add_line(mdl, ['TF_' name '/RConn1'], ['Body_' name '/RConn1']);
end

function add_motion_input(mdl, var_name, pos, joint_name, port_idx)
fw = [mdl '/FW_' var_name];
cv = [mdl '/CV_' var_name];
add_block('simulink/Sources/From Workspace', fw, 'VariableName', var_name, 'Position', pos);
add_block('nesl_utility/Simulink-PS Converter', cv, ...
    'FilteringAndDerivatives', 'filter', 'SimscapeFilterOrder', '2', 'InputFilterTimeConstant', '0.005', ...
    'Position', [pos(1)+90 pos(2) pos(1)+130 pos(4)]);
add_line(mdl, ['FW_' var_name '/1'], ['CV_' var_name '/1']);
add_line(mdl, ['CV_' var_name '/RConn1'], [joint_name '/LConn' num2str(port_idx+1)]);
end

function add_wheel_assembly(mdl, src_port, name, pos, has_steer, steer_var, spin_var, p, xy)
tf_pos = [mdl '/TF_' name];
add_block('sm_lib/Frames and Transforms/Rigid Transform', tf_pos, ...
    'TranslationMethod', 'Cartesian', 'TranslationCartesianOffset', mat2str(pos), ...
    'Position', [xy(1) xy(2) xy(1)+45 xy(2)+30]);
add_line(mdl, src_port, ['TF_' name '/LConn1']);
cur_port = ['TF_' name '/RConn1'];

if has_steer
    rj_s = [mdl '/Steer_' name];
    add_block('sm_lib/Joints/Revolute Joint', rj_s, ...
        'MotionActuationMode', 'InputMotion', 'TorqueActuationMode', 'ComputedTorque', 'Position', [xy(1)+80 xy(2) xy(1)+130 xy(2)+35]);
    add_line(mdl, cur_port, ['Steer_' name '/LConn1']);
    add_motion_input(mdl, steer_var, [xy(1)+10 xy(2)+45 xy(1)+60 xy(2)+65], ['Steer_' name], 1);
    sign_y = sign(pos(2));
    tf_sc = [mdl '/Scrub_' name];
    add_block('sm_lib/Frames and Transforms/Rigid Transform', tf_sc, ...
        'TranslationMethod', 'Cartesian', 'TranslationCartesianOffset', sprintf('[0 %.4f 0]', sign_y * p.scrub_radius), ...
        'Position', [xy(1)+160 xy(2) xy(1)+205 xy(2)+30]);
    add_line(mdl, ['Steer_' name '/RConn1'], ['Scrub_' name '/LConn1']);
    cur_port = ['Scrub_' name '/RConn1'];
end

% Rotate frame -90 deg about X so Z axis aligns with vehicle Y axis for wheel spin
tf_y = [mdl '/AxisY_' name];
add_block('sm_lib/Frames and Transforms/Rigid Transform', tf_y, ...
    'RotationMethod', 'StandardAxis', 'RotationStandardAxis', '+X', 'RotationAngle', '-90', ...
    'Position', [xy(1)+235 xy(2) xy(1)+280 xy(2)+30]);
add_line(mdl, cur_port, ['AxisY_' name '/LConn1']);

rj_w = [mdl '/Spin_' name];
add_block('sm_lib/Joints/Revolute Joint', rj_w, ...
    'MotionActuationMode', 'InputMotion', 'TorqueActuationMode', 'ComputedTorque', 'Position', [xy(1)+310 xy(2) xy(1)+360 xy(2)+35]);
add_line(mdl, ['AxisY_' name '/RConn1'], ['Spin_' name '/LConn1']);
add_motion_input(mdl, [spin_var '_' name], [xy(1)+235 xy(2)+45 xy(1)+285 xy(2)+65], ['Spin_' name], 1);
set_param([mdl '/FW_' spin_var '_' name], 'VariableName', spin_var);

cyl = [mdl '/Wheel_' name];
add_block('sm_lib/Body Elements/Cylindrical Solid', cyl, ...
    'CylinderRadius', num2str(p.wheel_radius), 'CylinderLength', num2str(p.wheel_width), ...
    'GraphicDiffuseColor', '[0.1 0.1 0.1]', 'Position', [xy(1)+390 xy(2) xy(1)+440 xy(2)+35]);
add_line(mdl, ['Spin_' name '/RConn1'], ['Wheel_' name '/RConn1']);
end
