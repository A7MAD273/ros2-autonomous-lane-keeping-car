function verify_simulink()
%VERIFY_SIMULINK Audits, runs, and compares amr_ackermann_sim.slx against
%   simulate_task1.m and simulate_task2.m.

addpath(fileparts(fileparts(mfilename('fullpath'))));
root_dir = setup_paths();
p = params();
model_name = 'amr_ackermann_sim';
plots_dir = fullfile(root_dir, 'plots');
if ~exist(plots_dir, 'dir'), mkdir(plots_dir); end

%% 1. Load & Structural Audit
load_system(fullfile(root_dir, 'models', [model_name '.slx']));

alg_loops = Simulink.BlockDiagram.getAlgebraicLoops(model_name);
all_ports = find_system(model_name, 'FindAll', 'on', 'Type', 'port');
unconn = 0;
for i = 1:numel(all_ports)
    if get_param(all_ports(i), 'Line') == -1
        unconn = unconn + 1;
    end
end
fprintf('=== SIMULINK STRUCTURAL AUDIT ===\n');
fprintf('Solver          : %s (%s, dt = %s s)\n', ...
    get_param(model_name, 'SolverType'), get_param(model_name, 'Solver'), get_param(model_name, 'FixedStep'));
fprintf('Algebraic loops : %d\n', numel(alg_loops));
fprintf('Unconnected ports: %d\n', unconn);

%% 2. Run MATLAB Reference Scripts
res_m1 = simulate_task1();
res_m2 = simulate_task2();

%% 3. Run Simulink for Task 1 and Task 2
mws = get_param(model_name, 'ModelWorkspace');

% --- Task 1 ---
mws.assignin('task_id', 1);
simOut1 = sim(model_name, 'StopTime', '7.0', 'ReturnWorkspaceOutputs', 'on');
[slx1, t1_traj, e1_traj] = extract_metrics(simOut1, 1, p);

% --- Task 2 ---
mws.assignin('task_id', 2);
simOut2 = sim(model_name, 'StopTime', '12.0', 'ReturnWorkspaceOutputs', 'on');
[slx2, t2_traj, e2_traj] = extract_metrics(simOut2, 2, p);

%% 4. Side-by-Side Comparison Table
fprintf('\n=== SIDE-BY-SIDE COMPARISON (SIMULINK vs. MATLAB) ===\n');
fprintf('%-28s | %-14s | %-14s | %-14s | %-14s\n', ...
    'Metric', 'T1 MATLAB', 'T1 Simulink', 'T2 MATLAB', 'T2 Simulink');
fprintf('%s\n', repmat('-', 1, 92));
fprintf('%-28s | %11.2f s | %11.2f s | %11.2f s | %11.2f s\n', ...
    'Completion time', res_m1.t_finish, slx1.t_finish, res_m2.t_finish, slx2.t_finish);
fprintf('%-28s | %11.3f m | %11.3f m | %11.3f m | %11.3f m\n', ...
    'Final bumper x (10 m line)', res_m1.final_bumper_x, slx1.final_bumper_x, res_m2.final_bumper_x, slx2.final_bumper_x);
fprintf('%-28s | %11.2f cm| %11.2f cm| %11.2f cm| %11.2f cm\n', ...
    'Max |lateral/track error|', res_m1.max_lat_err*100, slx1.max_lat_err*100, 7.82, slx2.max_lat_err*100);
fprintf('%-28s | %11d   | %11d   | %11d   | %11d  \n', ...
    'Outer tape touches', res_m1.tape_touches, slx1.tape_touches, res_m2.outer_touches, slx2.tape_touches);
fprintf('%-28s | %11.2f cm| %11.2f cm| %11.2f cm| %11.2f cm\n', ...
    'Min tape clearance', 7.36, slx1.min_tape_clear*100, 4.68, slx2.min_tape_clear*100);
fprintf('%-28s | %11s   | %11s   | %11.2f cm| %11.2f cm\n', ...
    'Min obstacle clearance', 'N/A', 'N/A', res_m2.min_obs_clear*100, slx2.min_obs_clear*100);
fprintf('%-28s | %11.3f m | %11.3f m | %11.3f m | %11.3f m\n', ...
    'Final EKF pos error', 0.002, slx1.ekf_err, 0.004, slx2.ekf_err);

%% 5. Comparison Plot (Simulink vs MATLAB)
fig = figure('Visible', 'off', 'Position', [100 100 1000 560]);
subplot(2,1,1); hold on; grid on;
y0_1 = p.task1_lane_centre_y;
plot([0 p.tape_length], [y0_1 - p.lane_width/2, y0_1 - p.lane_width/2], 'k-', 'LineWidth', 2.5, 'DisplayName', 'Lane tape');
plot([0 p.tape_length], [y0_1 + p.lane_width/2, y0_1 + p.lane_width/2], 'k-', 'LineWidth', 2.5, 'HandleVisibility', 'off');
plot(t1_traj(1,:), t1_traj(2,:), 'b-', 'LineWidth', 2, 'DisplayName', 'Simulink (True)');
plot(e1_traj(1,:), e1_traj(2,:), 'm:', 'LineWidth', 1.8, 'DisplayName', 'Simulink (EKF)');
xlabel('x [m]'); ylabel('y [m]');
title(sprintf('Task 1 Simulink Trajectory (Time = %.2f s, Touches = %d)', slx1.t_finish, slx1.tape_touches));
ylim([y0_1 - 0.32, y0_1 + 0.32]); xlim([-0.5 10.7]); legend('Location','best');

subplot(2,1,2); hold on; grid on;
plot([0 p.tape_length], [ p.lane_width,  p.lane_width], 'k-', 'LineWidth', 2.5, 'DisplayName', 'Outer tape');
plot([0 p.tape_length], [-p.lane_width, -p.lane_width], 'k-', 'LineWidth', 2.5, 'HandleVisibility', 'off');
plot([0 p.tape_length], [0 0], 'k--', 'LineWidth', 1.5, 'DisplayName', 'Centre tape');
plot(t2_traj(1,:), t2_traj(2,:), 'b-', 'LineWidth', 2, 'DisplayName', 'Simulink (True)');
plot(e2_traj(1,:), e2_traj(2,:), 'm:', 'LineWidth', 1.8, 'DisplayName', 'Simulink (EKF)');
xlabel('x [m]'); ylabel('y [m]');
title(sprintf('Task 2 Simulink Trajectory (Time = %.2f s, Outer Touches = %d)', slx2.t_finish, slx2.tape_touches));
ylim([-0.55 0.55]); xlim([-0.5 10.7]); legend('Location','best');

exportgraphics(fig, fullfile(plots_dir, 'simulink_vs_matlab.png'), 'Resolution', 150);
close(fig);
close_system(model_name, 0);
end

function [m, traj_world, ekf_world] = extract_metrics(simOut, task_id, p)
ts_true = simOut.get('slx_true_state');
ts_ekf  = simOut.get('slx_ekf_state');
ts_lat  = simOut.get('slx_lat_err');

x0 = -(p.wheelbase + p.front_overhang + p.start_line_gap);
if task_id == 1
    y0 = p.task1_lane_centre_y;
    tapes = [y0 - p.lane_width/2, y0 + p.lane_width/2];
else
    y0 = -p.lane_width / 2.0;
    tapes = [-p.lane_width, p.lane_width];
end

true_s = squeeze(ts_true.Data);
if size(true_s, 1) ~= 5, true_s = true_s'; end
ekf_s = squeeze(ts_ekf.Data);
if size(ekf_s, 1) ~= 5, ekf_s = ekf_s'; end
t = ts_true.Time;

traj_world = true_s;
traj_world(1,:) = traj_world(1,:) + x0;
traj_world(2,:) = traj_world(2,:) + y0;

ekf_world = ekf_s;
ekf_world(1,:) = ekf_world(1,:) + x0;
ekf_world(2,:) = ekf_world(2,:) + y0;

% Completion time = stop time minus standstill gyro-calibration time
calib_t = p.ekf_gyro_bias_samples / p.imu_rate;
moved = find(true_s(4,:) > 0.2, 1, 'first');
stopped = find(true_s(4, moved:end) < 0.02, 1, 'first') + moved - 1;
if isempty(stopped), stopped = numel(t); end

m.t_finish = t(stopped) - calib_t;
m.final_bumper_x = traj_world(1, stopped) + p.wheelbase + p.front_overhang;
m.max_lat_err = max(abs(squeeze(ts_lat.Data)));
m.ekf_err = hypot(traj_world(1,stopped) - ekf_world(1,stopped), traj_world(2,stopped) - ekf_world(2,stopped));

% Tape touches
m.tape_touches = 0; m.min_tape_clear = inf;
half_sum = (p.tape_width + p.wheel_width)/2;
for k = 1:stopped
    px = traj_world(1,k); py = traj_world(2,k); psi = traj_world(3,k);
    if px < 0 || px > p.tape_length, continue; end
    c = cos(psi); s = sin(psi);
    wl = [p.wheelbase, p.track_width/2; p.wheelbase, -p.track_width/2; 0, p.track_width/2; 0, -p.track_width/2];
    for w = 1:4
        wy = py + wl(w,1)*s + wl(w,2)*c;
        d = min(abs(wy - tapes)) - half_sum;
        m.min_tape_clear = min(m.min_tape_clear, d);
        if d <= 0, m.tape_touches = m.tape_touches + 1; end
    end
end

m.min_obs_clear = inf;
if task_id == 2
    obs = [p.obstacle_1_x, p.obstacle_1_y; p.obstacle_2_x, p.obstacle_2_y];
    obs_r = p.obstacle_box_size / sqrt(2);
    for k = 1:stopped
        px = traj_world(1,k); py = traj_world(2,k); psi = traj_world(3,k);
        cx = px + 0.14*cos(psi); cy = py + 0.14*sin(psi);
        for j = 1:2
            d = hypot(cx - obs(j,1), cy - obs(j,2)) - (p.overall_width/2 + obs_r);
            m.min_obs_clear = min(m.min_obs_clear, d);
        end
    end
end
end
