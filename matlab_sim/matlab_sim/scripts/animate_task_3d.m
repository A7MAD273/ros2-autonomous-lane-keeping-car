function animate_task_3d(task_id, export_video)
%ANIMATE_TASK_3D 3D visualization & MP4 export using amr_ackermann_sim.slx logs.
%   animate_task_3d(task_id)               -> runs Simulink & plays 3D animation
%   animate_task_3d(task_id, true)         -> also saves plots/task<id>_3d.mp4
%
%   Uses exact geometry from params.m:
%     - 10 m track, lane_width = 0.419 m, tape_width = 0.019 m
%     - Task 2 rotated 30 cm boxes at (4.0, -0.2095, +30 deg) & (8.0, +0.2095, -30 deg)
%     - Chassis (0.34 x 0.13 x 0.04 m), 4 wheels (r_w=0.0425, w_w=0.04 m), camera & ultrasonic

if nargin < 1, task_id = 2; end
if nargin < 2, export_video = true; end

addpath(fileparts(fileparts(mfilename('fullpath'))));
root_dir = setup_paths();
p = params();
plots_dir = fullfile(root_dir, 'plots');
if ~exist(plots_dir, 'dir'), mkdir(plots_dir); end

%% 1. Run amr_ackermann_sim.slx for the requested task
model_name = 'amr_ackermann_sim';
load_system(fullfile(root_dir, 'models', [model_name '.slx']));
mws = get_param(model_name, 'ModelWorkspace');
mws.assignin('task_id', task_id);
stop_t = '6.0';
if task_id == 2, stop_t = '11.0'; end

simOut = sim(model_name, 'StopTime', stop_t, 'ReturnWorkspaceOutputs', 'on');
close_system(model_name, 0);

ts_true = simOut.get('slx_true_state');
ts_whl  = simOut.get('slx_wheel_data');
t = ts_true.Time;
true_s = squeeze(ts_true.Data); if size(true_s, 1) ~= 5, true_s = true_s'; end
whl_s  = squeeze(ts_whl.Data);  if size(whl_s, 1) ~= 5, whl_s = whl_s'; end

x0 = -(p.wheelbase + p.front_overhang + p.start_line_gap);
if task_id == 1
    y0 = p.task1_lane_centre_y;
    y_tapes = [y0 - p.lane_width/2, y0 + p.lane_width/2];
else
    y0 = -p.lane_width / 2.0;
    y_tapes = [-p.lane_width, 0.0, p.lane_width];
end
px_w = true_s(1, :) + x0;
py_w = true_s(2, :) + y0;
psi  = true_s(3, :);

% Trim shortly after stopping
moved = find(true_s(4,:) > 0.2, 1, 'first');
stopped = find(true_s(4, moved:end) < 0.02, 1, 'first') + moved - 1;
if isempty(stopped), stopped = numel(t); end
end_idx = min(numel(t), stopped + 15);

%% 2. Set up 3D scene
vis_mode = 'on';
if export_video && ~usejava('desktop'), vis_mode = 'off'; end
fig = figure('Visible', vis_mode, 'Color', [0.12 0.12 0.14], 'Position', [80 80 1100 620]);
ax = axes(fig, 'Color', [0.18 0.19 0.21], 'XColor', 'w', 'YColor', 'w', 'ZColor', 'w');
hold(ax, 'on'); grid(ax, 'on'); axis(ax, 'equal');

% Ground plane (granite floor)
y_min_g = min(y_tapes) - 0.6; y_max_g = max(y_tapes) + 0.6;
patch(ax, [-0.8 10.8 10.8 -0.8], [y_min_g y_min_g y_max_g y_max_g], [0 0 0 0], ...
    [0.72 0.72 0.74], 'EdgeColor', 'none');

% Black lane tapes
for yt = y_tapes
    hw = p.tape_width / 2;
    patch(ax, [0 p.tape_length p.tape_length 0], [yt-hw yt-hw yt+hw yt+hw], [0.001 0.001 0.001 0.001], ...
        [0.05 0.05 0.05], 'EdgeColor', 'none');
end
% Start & finish lines
patch(ax, [-0.025 0.025 0.025 -0.025], [y_min_g+0.2 y_min_g+0.2 y_max_g-0.2 y_max_g-0.2], [0.001 0.001 0.001 0.001], [0.95 0.95 0.95], 'EdgeColor', 'none');
patch(ax, [p.tape_length-0.05 p.tape_length+0.05 p.tape_length+0.05 p.tape_length-0.05], [y_min_g+0.2 y_min_g+0.2 y_max_g-0.2 y_max_g-0.2], [0.001 0.001 0.001 0.001], [0.85 0.15 0.15], 'EdgeColor', 'none');

% Task 2 obstacles (0.30 x 0.30 x 0.30 m)
if task_id == 2
    draw_3d_box(ax, p.obstacle_1_x, p.obstacle_1_y, 0.15, p.obstacle_box_size, p.obstacle_box_size, 0.30, deg2rad(p.obstacle_1_yaw_deg), [0.68 0.48 0.25]);
    draw_3d_box(ax, p.obstacle_2_x, p.obstacle_2_y, 0.15, p.obstacle_box_size, p.obstacle_box_size, 0.30, deg2rad(p.obstacle_2_yaw_deg), [0.68 0.48 0.25]);
end

% Driven path trace
path_line = plot3(ax, px_w(1), py_w(1), 0.01, 'c-', 'LineWidth', 2);

% Car dynamic patch handles (chassis + 4 wheels + camera mast)
h_car = gobjects(6, 1);
for i = 1:6, h_car(i) = patch(ax, 'Faces', [], 'Vertices', [], 'FaceColor', 'b'); end

xlabel(ax, 'x [m]'); ylabel(ax, 'y [m]'); zlabel(ax, 'z [m]');
view(ax, -35, 28);
zlim(ax, [0 0.6]);

%% 3. VideoWriter setup
vw = [];
if export_video
    mp4_path = fullfile(plots_dir, sprintf('task%d_3d.mp4', task_id));
    vw = VideoWriter(mp4_path, 'MPEG-4');
    vw.FrameRate = 25;
    open(vw);
end

%% 4. Animate at 25 Hz (every 4th 100 Hz sample)
step = 4;
for k = 1:step:end_idx
    x = px_w(k); y = py_w(k); yaw = psi(k);
    dl = whl_s(4, k); dr = whl_s(5, k);
    update_car_3d(h_car, x, y, yaw, dl, dr, p);
    set(path_line, 'XData', px_w(1:k), 'YData', py_w(1:k), 'ZData', 0.01*ones(1,k));

    % Chase camera view
    xlim(ax, [x - 1.2, x + 2.2]);
    ylim(ax, [y - 1.0, y + 1.0]);
    title(ax, sprintf('MCT443s AMR — Task %d | t = %.2f s | v = %.2f m/s', ...
        task_id, t(k), true_s(4, k)), 'Color', 'w', 'FontSize', 12);
    drawnow limitrate;
    if ~isempty(vw)
        writeVideo(vw, getframe(fig));
    end
end

if ~isempty(vw)
    close(vw);
    fprintf('Saved 3D animation video: %s\n', mp4_path);
end
if strcmp(vis_mode, 'off'), close(fig); end
end

function draw_3d_box(ax, cx, cy, cz, lx, ly, lz, yaw, col)
[V, F] = unit_box(lx, ly, lz);
R = [cos(yaw) -sin(yaw) 0; sin(yaw) cos(yaw) 0; 0 0 1];
Vt = (R * V')' + [cx, cy, cz];
patch(ax, 'Faces', F, 'Vertices', Vt, 'FaceColor', col, 'EdgeColor', 'k');
end

function update_car_3d(h, x, y, yaw, dl, dr, p)
R = [cos(yaw) -sin(yaw) 0; sin(yaw) cos(yaw) 0; 0 0 1];
% 1. Chassis
[Vc, Fc] = unit_box(p.overall_length, p.chassis_width, p.chassis_height);
c_off = [(p.wheelbase + p.front_overhang - p.rear_overhang)/2; 0; p.wheel_radius + 0.01];
set(h(1), 'Faces', Fc, 'Vertices', (R * (Vc' + c_off))' + [x, y, 0], 'FaceColor', [0.08 0.35 0.85], 'EdgeColor', 'k');

% 2-5. Four wheels (rear left, rear right, front left, front right)
w_pos = [0,  p.track_width/2, 0;
         0, -p.track_width/2, 0;
         p.wheelbase,  p.track_width/2, dl;
         p.wheelbase, -p.track_width/2, dr];
[Vw, Fw] = unit_box(2*p.wheel_radius, p.wheel_width, 2*p.wheel_radius);
for i = 1:4
    ds = w_pos(i, 3);
    Rw = [cos(ds) -sin(ds) 0; sin(ds) cos(ds) 0; 0 0 1];
    V_loc = Rw * Vw' + [w_pos(i,1); w_pos(i,2); p.wheel_radius];
    set(h(i+1), 'Faces', Fw, 'Vertices', (R * V_loc)' + [x, y, 0], 'FaceColor', [0.1 0.1 0.1], 'EdgeColor', [0.3 0.3 0.3]);
end

% 6. Camera mast/head
[Vm, Fm] = unit_box(0.03, 0.04, 0.02);
V_cam = Vm' + [p.camera_x; 0; p.camera_height];
set(h(6), 'Faces', Fm, 'Vertices', (R * V_cam)' + [x, y, 0], 'FaceColor', [1.0 0.45 0.05], 'EdgeColor', 'k');
end

function [V, F] = unit_box(lx, ly, lz)
hx = lx/2; hy = ly/2; hz = lz/2;
V = [-hx -hy -hz; hx -hy -hz; hx hy -hz; -hx hy -hz; ...
     -hx -hy  hz; hx -hy  hz; hx hy  hz; -hx hy  hz];
F = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
end
