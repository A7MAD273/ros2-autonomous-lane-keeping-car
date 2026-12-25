function compare_kinematic_vs_dynamic()
%COMPARE_KINEMATIC_VS_DYNAMIC Runs Task 1 and Task 2 with p.use_dynamics = false
%   vs. true, prints a side-by-side table, and saves plots/kinematic_vs_dynamic.png.

addpath(fileparts(fileparts(mfilename('fullpath'))));
root_dir = setup_paths();
p = params();
plots_dir = fullfile(root_dir, 'plots');
if ~exist(plots_dir, 'dir'), mkdir(plots_dir); end

k1 = simulate_task1(false);
d1 = simulate_task1(true);
k2 = simulate_task2(false);
d2 = simulate_task2(true);

fprintf('\n=== KINEMATIC vs. DYNAMIC COMPARISON (WITH ROS2 SENSOR NOISE) ===\n');
fprintf('%-28s | %-14s | %-14s | %-14s | %-14s\n', ...
    'Metric', 'T1 Kinematic', 'T1 Dynamic', 'T2 Kinematic', 'T2 Dynamic');
fprintf('%s\n', repmat('-', 1, 92));
fprintf('%-28s | %11.2f s | %11.2f s | %11.2f s | %11.2f s\n', ...
    'Completion time', k1.t_finish, d1.t_finish, k2.t_finish, d2.t_finish);
fprintf('%-28s | %11.3f m | %11.3f m | %11.3f m | %11.3f m\n', ...
    'Final bumper x (10 m line)', k1.final_bumper_x, d1.final_bumper_x, k2.final_bumper_x, d2.final_bumper_x);
fprintf('%-28s | %11.2f cm| %11.2f cm| %11.2f cm| %11.2f cm\n', ...
    'Max |lateral/track error|', k1.max_lat_err*100, d1.max_lat_err*100, k2.max_lat_err*100, d2.max_lat_err*100);
fprintf('%-28s | %11d   | %11d   | %11d   | %11d  \n', ...
    'Outer tape touches', k1.tape_touches, d1.tape_touches, k2.outer_touches, d2.outer_touches);
fprintf('%-28s | %11.2f cm| %11.2f cm| %11.2f cm| %11.2f cm\n', ...
    'Min tape clearance', k1.min_tape_clear*100, d1.min_tape_clear*100, k2.min_tape_clear*100, d2.min_tape_clear*100);
fprintf('%-28s | %11s   | %11s   | %11.2f cm| %11.2f cm\n', ...
    'Min obstacle clearance', 'N/A', 'N/A', k2.min_obs_clear*100, d2.min_obs_clear*100);
fprintf('%-28s | %11.3f m | %11.3f m | %11.3f m | %11.3f m\n', ...
    'Final EKF pos error', k1.ekf_err, d1.ekf_err, k2.ekf_err, d2.ekf_err);

%% Comparison Plot for Task 2
fig = figure('Visible', 'off', 'Position', [100 100 1000 720]);

subplot(3,1,1); hold on; grid on;
plot([0 p.tape_length], [ p.lane_width,  p.lane_width], 'k-', 'LineWidth', 2.5, 'DisplayName', 'Outer tape');
plot([0 p.tape_length], [-p.lane_width, -p.lane_width], 'k-', 'LineWidth', 2.5, 'HandleVisibility', 'off');
plot([0 p.tape_length], [0 0], 'k--', 'LineWidth', 1.5, 'DisplayName', 'Centre tape');
plot(k2.true_state(1,:), k2.true_state(2,:), 'b-',  'LineWidth', 2.0, 'DisplayName', sprintf('Kinematic (%.2f s)', k2.t_finish));
plot(d2.true_state(1,:), d2.true_state(2,:), 'r--', 'LineWidth', 1.8, 'DisplayName', sprintf('Dynamic (%.2f s)', d2.t_finish));
xlabel('x [m]'); ylabel('y [m]');
title('Task 2 Trajectory: Kinematic vs. Dynamic');
ylim([-0.55 0.55]); xlim([-0.5 10.7]); legend('Location', 'best');

subplot(3,1,2); hold on; grid on;
plot(k2.t, k2.lat_err*100, 'b-',  'LineWidth', 1.8, 'DisplayName', 'Kinematic');
plot(d2.t, d2.lat_err*100, 'r--', 'LineWidth', 1.6, 'DisplayName', 'Dynamic');
xlabel('Time [s]'); ylabel('Tracking error [cm]');
title('Task 2 Lateral Tracking Error'); legend('Location', 'best');

subplot(3,1,3); hold on; grid on;
plot(k2.t, k2.true_state(4,:), 'b-',  'LineWidth', 1.8, 'DisplayName', 'Kinematic');
plot(d2.t, d2.true_state(4,:), 'r--', 'LineWidth', 1.6, 'DisplayName', 'Dynamic');
xlabel('Time [s]'); ylabel('Speed v [m/s]');
title('Task 2 Longitudinal Velocity Profile'); legend('Location', 'best');

exportgraphics(fig, fullfile(plots_dir, 'kinematic_vs_dynamic.png'), 'Resolution', 150);
close(fig);
fprintf('Saved comparison plot: %s\n', fullfile(plots_dir, 'kinematic_vs_dynamic.png'));
end
