function results = simulate_task1(use_dyn, use_img)
%SIMULATE_TASK1 Closed-loop simulation of Task 1 (10 m straight single-lane).
%   Mirrors autonomous_driver.py + ekf_localization.py + vehicle_controller.cpp.
%   Generates report-ready plots in matlab_sim/plots/.

addpath(fileparts(fileparts(mfilename('fullpath'))));
root_dir = setup_paths();
p = params();
if nargin >= 1 && ~isempty(use_dyn), p.use_dynamics = logical(use_dyn); end
if nargin >= 2 && ~isempty(use_img), p.use_image_pipeline = logical(use_img); end
rng(p.rng_seed);

plots_dir = fullfile(root_dir, 'plots');
if ~exist(plots_dir, 'dir'), mkdir(plots_dir); end

%% Initial state (start_line_gap behind x = 0, centred in Task 1 lane)
x0 = -(p.wheelbase + p.front_overhang + p.start_line_gap); % -0.34 m
y0 = p.task1_lane_centre_y;                                %  2.00 m
state = [x0; y0; 0.0; 0.0; 0.0]; % [px; py; psi; v; delta]

% EKF initialized in odom frame (relative to start pose)
ekf = ekf_estimator('init', [], p);
pi_st = struct('ref', 0.0, 'integral', 0.0);

% Lane path in odom frame (initialised at start)
path = struct('theta', 0.0, 'c', 0.0, 'width', p.lane_width);
u_start = 0.0;
finish_u = p.tape_length + p.start_line_gap + p.finish_overrun; % 10.33 m

% Encoder state (100 Hz)
enc_l = 0; enc_r = 0;
enc_win = zeros(0, 3); % [t, enc_l, enc_r]
dist_l = 0.0; dist_r = 0.0;
v_meas = 0.0;

% Gyro bias calibration at standstill (100 samples @ 100 Hz = 1.0 s)
gyro_bias_true = p.imu_gyro_bias + p.imu_gyro_bias_std * randn();
dt_imu = 1.0 / p.imu_rate; % 0.01 s
t = 0.0;
for k = 1:p.ekf_gyro_bias_samples
    w_imu = gyro_bias_true + p.imu_gyro_noise_std * randn();
    ekf = ekf_estimator('imu', ekf, t, w_imu, p);
    t = t + dt_imu;
end

%% Closed-loop driving simulation (50 Hz control, 100 Hz IMU/encoders)
dt_ctrl = p.dt; % 0.02 s
max_drive_time = 15.0;
n_steps = round(max_drive_time / dt_ctrl);

% Preallocate logs
log_t         = zeros(1, n_steps);
log_true      = zeros(5, n_steps); % px, py, psi, v, delta
log_ekf       = zeros(5, n_steps); % px_world, py_world, psi, v, omega
log_v_cmd     = zeros(1, n_steps);
log_delta_cmd = zeros(1, n_steps);
log_wl        = zeros(1, n_steps);
log_wr        = zeros(1, n_steps);

drive_state = 'FOLLOW';
t_drive_start = t;
t_finish = NaN;
step_idx = 0;
next_cam_t = t;
cam_dt = 1.0 / p.camera_rate;
saved_cam_demo = false;

for k = 1:n_steps
    step_idx = k;

    % EKF pose in odom frame
    ekf_x   = ekf.x(1);
    ekf_y   = ekf.x(2);
    ekf_psi = ekf.x(3);
    u_along = ekf_x * cos(path.theta) + ekf_y * sin(path.theta);

    % Camera lane measurement update (30 Hz)
    if t >= next_cam_t - 1e-9
        next_cam_t = next_cam_t + cam_dt;
        if p.use_image_pipeline
            [true_off, true_hdg, cam_dbg] = camera_lane_detector(state, y0, p);
            if ~saved_cam_demo && (t - t_drive_start) >= 2.0
                saved_cam_demo = true;
                save_camera_demo(cam_dbg, true_off, true_hdg, fullfile(plots_dir, 'camera_pipeline_demo.png'));
            end
        else
            true_off = (y0 - state(2)) + p.camera_lane_offset_noise_std * randn();
            true_hdg = wrap_angle(0.0 - state(3)) + deg2rad(p.camera_lane_heading_noise_deg) * randn();
        end
        % Update odom lane line gently
        px_cam = ekf_x + p.lane_lookahead * cos(ekf_psi) - true_off * sin(ekf_psi);
        py_cam = ekf_y + p.lane_lookahead * sin(ekf_psi) + true_off * cos(ekf_psi);
        theta_meas = wrap_angle(ekf_psi + true_hdg);
        if abs(wrap_angle(theta_meas - path.theta)) <= deg2rad(p.path_max_angle_deg)
            e_lat = (-px_cam * sin(path.theta) + py_cam * cos(path.theta)) - path.c;
            if abs(e_lat) <= path.width / 4.0
                path.c = path.c + p.path_offset_gain * e_lat;
                path.theta = wrap_angle(path.theta + p.path_heading_gain * wrap_angle(theta_meas - path.theta));
            end
        end
    end

    % Target speed & braking check
    target_speed = p.task1_speed;
    braking_dist = (pi_st.ref^2) / (2.0 * p.max_acceleration);
    if strcmp(drive_state, 'FOLLOW') && (u_along - u_start + braking_dist >= finish_u)
        drive_state = 'STOP';
    end
    if strcmp(drive_state, 'STOP')
        target_speed = 0.0;
        if pi_st.ref <= 0.0 && abs(v_meas) < 0.02
            drive_state = 'DONE';
            t_finish = t - t_drive_start;
            v_cmd = 0.0;
            delta_cmd = 0.0;
            log_t(k) = t - t_drive_start;
            log_true(:, k) = state;
            log_ekf(:, k)  = [x0 + ekf.x(1); y0 + ekf.x(2); ekf.x(3); ekf.x(4); ekf.x(5)];
            log_v_cmd(k) = v_cmd;
            log_delta_cmd(k) = delta_cmd;
            log_wl(k) = 0.0; log_wr(k) = 0.0;
            break;
        end
    end

    % Controllers
    [v_cmd, pi_st] = controllers('speed_pi', pi_st, target_speed, v_meas, dt_ctrl, p);
    target_fn = @(u) deal(0.0, 0.0, 0.0);
    delta_cmd = controllers('heading_hold', [ekf_x; ekf_y; ekf_psi], path, target_fn, v_meas, p);

    % Log before advancing
    log_t(k)         = t - t_drive_start;
    log_true(:, k)   = state;
    log_ekf(:, k)    = [x0 + ekf.x(1); y0 + ekf.x(2); ekf.x(3); ekf.x(4); ekf.x(5)];
    log_v_cmd(k)     = v_cmd;
    log_delta_cmd(k) = delta_cmd;

    % Advance plant & sensors at 100 Hz (2 substeps per 50 Hz control step)
    for sub = 1:2
        if p.use_dynamics
            [state, plant_out] = ackermann_dynamic_model(state, v_cmd, delta_cmd, dt_imu, p);
        else
            [state, plant_out] = ackermann_model(state, v_cmd, delta_cmd, dt_imu, p);
        end
        t = t + dt_imu;

        % Encoders
        dist_l = dist_l + plant_out.v_left * dt_imu;
        dist_r = dist_r + plant_out.v_right * dt_imu;
        new_enc_l = floor(dist_l / p.encoder_resolution);
        new_enc_r = floor(dist_r / p.encoder_resolution);
        dl = (new_enc_l - enc_l) * p.encoder_resolution;
        dr = (new_enc_r - enc_r) * p.encoder_resolution;
        enc_l = new_enc_l; enc_r = new_enc_r;

        enc_win(end + 1, :) = [t, enc_l, enc_r]; %#ok<AGROW>
        if size(enc_win, 1) > p.encoder_speed_window
            enc_win(1, :) = [];
        end
        span = enc_win(end, 1) - enc_win(1, 1);
        if span > 0
            v_odom = ((enc_win(end, 2) - enc_win(1, 2)) + (enc_win(end, 3) - enc_win(1, 3))) ...
                     * p.encoder_resolution / 2.0 / span;
            w_odom = ((enc_win(end, 3) - enc_win(1, 3)) - (enc_win(end, 2) - enc_win(1, 2))) ...
                     * p.encoder_resolution / p.track_width / span;
            v_meas = v_odom;
            ekf = ekf_estimator('odom', ekf, t, v_odom, w_odom, p);
        end

        % IMU gyro
        w_imu = plant_out.psi_dot + gyro_bias_true + p.imu_gyro_noise_std * randn();
        ekf = ekf_estimator('imu', ekf, t, w_imu, p);
    end
    log_wl(k) = plant_out.v_left;
    log_wr(k) = plant_out.v_right;
end

% Trim logs
log_t         = log_t(1:step_idx);
log_true      = log_true(:, 1:step_idx);
log_ekf       = log_ekf(:, 1:step_idx);
log_v_cmd     = log_v_cmd(1:step_idx);
log_delta_cmd = log_delta_cmd(1:step_idx);
log_wl        = log_wl(1:step_idx);
log_wr        = log_wr(1:step_idx);

%% Navigation quality & tape-touch check
y_tapes = [y0 - p.lane_width / 2, y0 + p.lane_width / 2];
[tape_touches, min_tape_clearance] = check_tape_touches(log_true, y_tapes, p);
lat_err = log_true(2, :) - y0;
max_lat_err = max(abs(lat_err));
rms_lat_err = sqrt(mean(lat_err.^2));
final_bumper_x = log_true(1, end) + p.wheelbase + p.front_overhang;

fprintf('\n=== TASK 1 SIMULATION RESULTS ===\n');
fprintf('Completion time        : %.2f s\n', t_finish);
fprintf('Final front-bumper x   : %.3f m (finish line at %.1f m, overrun %.3f m)\n', ...
    final_bumper_x, p.tape_length, final_bumper_x - p.tape_length);
fprintf('Max |lateral error|    : %.2f cm (RMS: %.2f cm)\n', max_lat_err * 100, rms_lat_err * 100);
fprintf('Tape touches (wheels)  : %d (min wheel-to-tape clearance: %.2f cm)\n', ...
    tape_touches, min_tape_clearance * 100);
fprintf('Final EKF pos error    : %.3f m\n', hypot(log_true(1,end)-log_ekf(1,end), log_true(2,end)-log_ekf(2,end)));

%% Plots
% 1. Trajectory
fig1 = figure('Visible', 'off', 'Position', [100 100 950 400]);
hold on; grid on;
plot([0, p.tape_length], [y_tapes(1), y_tapes(1)], 'k-', 'LineWidth', 3, 'DisplayName', 'Lane tape');
plot([0, p.tape_length], [y_tapes(2), y_tapes(2)], 'k-', 'LineWidth', 3, 'HandleVisibility', 'off');
plot([0, p.tape_length], [y0, y0], 'k--', 'LineWidth', 1, 'DisplayName', 'Lane centre');
xline(0, 'g--', 'LineWidth', 1.5, 'DisplayName', 'Start line');
xline(p.tape_length, 'r--', 'LineWidth', 1.5, 'DisplayName', 'Finish line');
plot(log_true(1, :), log_true(2, :), 'b-', 'LineWidth', 2, 'DisplayName', 'True trajectory');
plot(log_ekf(1, :), log_ekf(2, :), 'm:', 'LineWidth', 1.8, 'DisplayName', 'EKF estimate');
xlabel('x [m]'); ylabel('y [m]');
title(sprintf('Task 1: Lane Following (Time = %.2f s, Tape Touches = %d)', t_finish, tape_touches));
ylim([y0 - 0.35, y0 + 0.35]); xlim([-0.5, 10.7]);
legend('Location', 'best');
save_plot(fig1, fullfile(plots_dir, 'task1_trajectory.png'));

% 2. Control & Kinematics Metrics
fig2 = figure('Visible', 'off', 'Position', [100 100 950 650]);
subplot(2,2,1);
plot(log_t, lat_err * 100, 'b-', 'LineWidth', 1.5); grid on;
xlabel('Time [s]'); ylabel('Lateral error [cm]'); title('Lateral Error');

subplot(2,2,2);
plot(log_t, rad2deg(log_true(3, :)), 'b-', 'LineWidth', 1.5); grid on;
xlabel('Time [s]'); ylabel('Heading \psi [deg]'); title('Vehicle Heading');

subplot(2,2,3);
plot(log_t, rad2deg(log_true(5, :)), 'b-', 'LineWidth', 1.5, 'DisplayName', 'Actual \delta'); hold on;
plot(log_t, rad2deg(log_delta_cmd), 'r--', 'LineWidth', 1.2, 'DisplayName', 'Command \delta'); grid on;
xlabel('Time [s]'); ylabel('Steering angle [deg]'); title('Bicycle Steering Angle'); legend('Location','best');

subplot(2,2,4);
plot(log_t, log_true(4, :), 'b-', 'LineWidth', 1.8, 'DisplayName', 'True v'); hold on;
plot(log_t, log_wl, 'g--', 'LineWidth', 1.2, 'DisplayName', 'Rear Left');
plot(log_t, log_wr, 'm:', 'LineWidth', 1.2, 'DisplayName', 'Rear Right');
plot(log_t, log_v_cmd, 'k--', 'LineWidth', 1.0, 'DisplayName', 'v_{cmd}'); grid on;
xlabel('Time [s]'); ylabel('Speed [m/s]'); title('Vehicle & Wheel Speeds'); legend('Location','best');
sgtitle('Task 1: Control & Kinematic Metrics');
save_plot(fig2, fullfile(plots_dir, 'task1_metrics.png'));

% 3. EKF Error
fig3 = figure('Visible', 'off', 'Position', [100 100 950 550]);
subplot(2,2,1);
plot(log_t, (log_true(1,:) - log_ekf(1,:)) * 100, 'b-', 'LineWidth', 1.5); grid on;
xlabel('Time [s]'); ylabel('e_x [cm]'); title('EKF X Position Error');

subplot(2,2,2);
plot(log_t, (log_true(2,:) - log_ekf(2,:)) * 100, 'b-', 'LineWidth', 1.5); grid on;
xlabel('Time [s]'); ylabel('e_y [cm]'); title('EKF Y Position Error');

subplot(2,2,3);
plot(log_t, rad2deg(arrayfun(@wrap_angle, log_true(3,:) - log_ekf(3,:))), 'b-', 'LineWidth', 1.5); grid on;
xlabel('Time [s]'); ylabel('e_\psi [deg]'); title('EKF Heading Error');

subplot(2,2,4);
plot(log_t, log_true(4,:) - log_ekf(4,:), 'b-', 'LineWidth', 1.5); grid on;
xlabel('Time [s]'); ylabel('e_v [m/s]'); title('EKF Velocity Error');
sgtitle('Task 1: True vs. EKF Estimation Error');
save_plot(fig3, fullfile(plots_dir, 'task1_ekf_error.png'));

results.t_finish = t_finish;
results.tape_touches = tape_touches;
results.min_tape_clear = min_tape_clearance;
results.max_lat_err = max_lat_err;
results.final_bumper_x = final_bumper_x;
results.ekf_err = hypot(log_true(1,end)-log_ekf(1,end), log_true(2,end)-log_ekf(2,end));
results.t = log_t;
results.true_state = log_true;
results.lat_err = lat_err;
end

function [touches, min_clear] = check_tape_touches(log_true, y_tapes, p)
touches = 0;
min_clear = inf;
half_sum = (p.tape_width + p.wheel_width) / 2.0;
for k = 1:size(log_true, 2)
    px = log_true(1, k); py = log_true(2, k); psi = log_true(3, k);
    if px < 0 || px > p.tape_length
        continue;
    end
    c = cos(psi); s = sin(psi);
    wheels_local = [p.wheelbase,  p.track_width/2;
                    p.wheelbase, -p.track_width/2;
                    0.0,          p.track_width/2;
                    0.0,         -p.track_width/2];
    for w = 1:4
        wy = py + wheels_local(w,1)*s + wheels_local(w,2)*c;
        d = min(abs(wy - y_tapes)) - half_sum;
        min_clear = min(min_clear, d);
        if d <= 0
            touches = touches + 1;
        end
    end
end
end

function save_plot(fig, filepath)
try
    exportgraphics(fig, filepath, 'Resolution', 150);
catch
    print(fig, filepath, '-dpng', '-r150');
end
close(fig);
end

function a = wrap_angle(a)
a = atan2(sin(a), cos(a));
end

function save_camera_demo(dbg, lat_off, hdg_err, filepath)
fig = figure('Visible', 'off', 'Position', [100 100 1100 420]);
subplot(1,2,1);
imagesc(dbg.img, [0 1]); colormap(gray); axis image off; hold on;
if ~isempty(dbg.u_L), plot(dbg.u_L, dbg.v_L, 'g.', 'MarkerSize', 3); end
if ~isempty(dbg.u_R), plot(dbg.u_R, dbg.v_R, 'c.', 'MarkerSize', 3); end
title(sprintf('Synthetic 640x480 Frame (Noise + Barrel Distortion)\nOffset = %.2f cm, Heading = %.2f deg', ...
    lat_off*100, rad2deg(hdg_err)));

subplot(1,2,2);
imagesc(dbg.mask, [0 1]); colormap(gray); axis image off;
title('ROI + Dark-Feature Tape Mask');
save_plot(fig, filepath);
end
