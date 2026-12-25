function results = simulate_task2(use_dyn)
%SIMULATE_TASK2 Closed-loop simulation of Task 2 (10 m two-lane + 2 obstacles).
%   Mirrors autonomous_driver.py + obstacle_detector.py + ekf_localization.py.
%   Generates report-ready plots in matlab_sim/plots/.

addpath(fileparts(fileparts(mfilename('fullpath'))));
root_dir = setup_paths();
p = params();
if nargin >= 1, p.use_dynamics = logical(use_dyn); end
rng(p.rng_seed);

plots_dir = fullfile(root_dir, 'plots');
if ~exist(plots_dir, 'dir'), mkdir(plots_dir); end

%% Initial state (start in right lane, start_line_gap behind x = 0)
x0 = -(p.wheelbase + p.front_overhang + p.start_line_gap); % -0.34 m
y0 = -p.lane_width / 2.0;                                  % -0.2095 m
state = [x0; y0; 0.0; 0.0; 0.0]; % [px; py; psi; v; delta]

ekf = ekf_estimator('init', [], p);
pi_st = struct('ref', 0.0, 'integral', 0.0);
obs_st = struct('window', [], 'hits', 0);

% Lane path in odom frame
path = struct('theta', 0.0, 'c', 0.0, 'width', p.lane_width);
u_start = 0.0;
finish_u = p.tape_length + p.start_line_gap + p.finish_overrun; % 10.33 m

% Obstacles (world frame): [x, y, yaw_rad, size]
obstacles = [p.obstacle_1_x, p.obstacle_1_y, deg2rad(p.obstacle_1_yaw_deg), p.obstacle_box_size;
             p.obstacle_2_x, p.obstacle_2_y, deg2rad(p.obstacle_2_yaw_deg), p.obstacle_box_size];

[D_lc, D_start] = controllers('plan_lane_change', p.task2_speed, p);

% Encoder state (100 Hz)
enc_l = 0; enc_r = 0;
enc_win = zeros(0, 3);
dist_l = 0.0; dist_r = 0.0;
v_meas = 0.0;

% Gyro bias calibration at standstill (100 samples @ 100 Hz)
gyro_bias_true = p.imu_gyro_bias + p.imu_gyro_bias_std * randn();
dt_imu = 1.0 / p.imu_rate;
t = 0.0;
for k = 1:p.ekf_gyro_bias_samples
    w_imu = gyro_bias_true + p.imu_gyro_noise_std * randn();
    ekf = ekf_estimator('imu', ekf, t, w_imu, p);
    t = t + dt_imu;
end

%% Closed-loop simulation (50 Hz control, 100 Hz IMU/encoders, 16 Hz ultrasonic)
dt_ctrl = p.dt;
max_drive_time = 20.0;
n_steps = round(max_drive_time / dt_ctrl);

log_t         = zeros(1, n_steps);
log_true      = zeros(5, n_steps);
log_ekf       = zeros(5, n_steps);
log_v_cmd     = zeros(1, n_steps);
log_delta_cmd = zeros(1, n_steps);
log_wl        = zeros(1, n_steps);
log_wr        = zeros(1, n_steps);
log_target_y  = zeros(1, n_steps);

drive_state = 'FOLLOW';
lane = 0;          % 0 = right lane (start), 1 = left lane
changes = 0;
change_active = false;
lc_u0 = 0; lc_len = D_lc; lc_s0 = 0; lc_s1 = 0;
obstacle_u = NaN;
passed_u = -inf;

t_drive_start = t;
t_finish = NaN;
step_idx = 0;
next_cam_t = t;
next_us_t  = t;
cam_dt = 1.0 / p.camera_rate;
us_dt  = 1.0 / p.ultrasonic_rate;

for k = 1:n_steps
    step_idx = k;
    ekf_x = ekf.x(1); ekf_y = ekf.x(2); ekf_psi = ekf.x(3);
    u_along = ekf_x * cos(path.theta) + ekf_y * sin(path.theta);

    % Camera lane update (only in FOLLOW, not during lane change)
    if strcmp(drive_state, 'FOLLOW') && (t >= next_cam_t - 1e-9)
        next_cam_t = next_cam_t + cam_dt;
        true_lane_y = y0 + lane * p.lane_width;
        true_off = (true_lane_y - state(2)) + p.camera_lane_offset_noise_std * randn();
        true_hdg = wrap_angle(0.0 - state(3)) + deg2rad(p.camera_lane_heading_noise_deg) * randn();
        px_cam = ekf_x + p.lane_lookahead * cos(ekf_psi) - true_off * sin(ekf_psi);
        py_cam = ekf_y + p.lane_lookahead * sin(ekf_psi) + true_off * cos(ekf_psi);
        theta_meas = wrap_angle(ekf_psi + true_hdg);
        if abs(wrap_angle(theta_meas - path.theta)) <= deg2rad(p.path_max_angle_deg)
            e_lat = (-px_cam * sin(path.theta) + py_cam * cos(path.theta)) - path.c;
            lanes = round(e_lat / path.width);
            e_lat = e_lat - lanes * path.width;
            if abs(e_lat) <= path.width / 4.0
                path.c = path.c + p.path_offset_gain * e_lat;
                path.theta = wrap_angle(path.theta + p.path_heading_gain * wrap_angle(theta_meas - path.theta));
            end
        end
    end

    % Ultrasonic sensor + obstacle detector (16 Hz)
    if t >= next_us_t - 1e-9
        next_us_t = next_us_t + us_dt;
        raw_r = simulate_ultrasonic(state, obstacles, p);
        [det, dist_obs, obs_st] = controllers('obstacle_detect', obs_st, raw_r, p);
        if det && strcmp(drive_state, 'FOLLOW') && isfinite(dist_obs)
            u_obs = u_along + (p.sensor_x + dist_obs) * cos(wrap_angle(ekf_psi - path.theta));
            if (u_along + p.sensor_x) >= passed_u
                if isnan(obstacle_u)
                    obstacle_u = u_obs;
                else
                    obstacle_u = 0.7 * obstacle_u + 0.3 * u_obs;
                end
            end
        end
    end

    % Target speed
    target_speed = p.task2_speed;
    if changes >= p.task2_obstacles && strcmp(drive_state, 'FOLLOW')
        target_speed = p.task2_final_speed;
    end

    % Lane change state transitions
    if strcmp(drive_state, 'FOLLOW') && ~isnan(obstacle_u)
        if (obstacle_u - (u_along + p.sensor_x)) <= D_start
            shift_now = lane * path.width;
            lane = 1 - lane;
            changes = changes + 1;
            lc_u0 = u_along;
            lc_len = D_lc;
            lc_s0 = shift_now;
            lc_s1 = lane * path.width;
            change_active = true;
            passed_u = obstacle_u + p.obstacle_size;
            obstacle_u = NaN;
            drive_state = 'CHANGE';
        end
    elseif strcmp(drive_state, 'CHANGE') && (u_along >= lc_u0 + lc_len)
        change_active = false;
        drive_state = 'FOLLOW';
    end

    % Finish braking
    braking_dist = (pi_st.ref^2) / (2.0 * p.max_acceleration);
    if ismember(drive_state, {'FOLLOW', 'CHANGE'}) && (u_along - u_start + braking_dist >= finish_u)
        drive_state = 'STOP';
    end
    if strcmp(drive_state, 'STOP')
        target_speed = 0.0;
        if pi_st.ref <= 0.0 && abs(v_meas) < 0.02
            drive_state = 'DONE';
            t_finish = t - t_drive_start;
            log_t(k) = t_finish;
            log_true(:, k) = state;
            log_ekf(:, k)  = [x0 + ekf.x(1); y0 + ekf.x(2); ekf.x(3); ekf.x(4); ekf.x(5)];
            log_v_cmd(k) = 0.0; log_delta_cmd(k) = 0.0;
            log_wl(k) = 0.0; log_wr(k) = 0.0;
            log_target_y(k) = y0 + lane * path.width;
            break;
        end
    end

    % Steering & speed control
    if change_active
        target_fn = @(u) controllers('s_curve', u, lc_u0, lc_len, lc_s0, lc_s1);
        delta_cmd = controllers('pure_pursuit', [ekf_x; ekf_y; ekf_psi], path, target_fn, v_meas, p);
    else
        target_fn = @(u) deal(lane * path.width, 0.0, 0.0);
        delta_cmd = controllers('heading_hold', [ekf_x; ekf_y; ekf_psi], path, target_fn, v_meas, p);
    end
    [v_cmd, pi_st] = controllers('speed_pi', pi_st, target_speed, v_meas, dt_ctrl, p);
    [s_now, ~, ~] = target_fn(u_along);

    log_t(k)         = t - t_drive_start;
    log_true(:, k)   = state;
    log_ekf(:, k)    = [x0 + ekf.x(1); y0 + ekf.x(2); ekf.x(3); ekf.x(4); ekf.x(5)];
    log_v_cmd(k)     = v_cmd;
    log_delta_cmd(k) = delta_cmd;
    log_target_y(k)  = y0 + s_now;

    % Advance plant & 100 Hz sensors
    for sub = 1:2
        if p.use_dynamics
            [state, plant_out] = ackermann_dynamic_model(state, v_cmd, delta_cmd, dt_imu, p);
        else
            [state, plant_out] = ackermann_model(state, v_cmd, delta_cmd, dt_imu, p);
        end
        t = t + dt_imu;

        dist_l = dist_l + plant_out.v_left * dt_imu;
        dist_r = dist_r + plant_out.v_right * dt_imu;
        new_enc_l = floor(dist_l / p.encoder_resolution);
        new_enc_r = floor(dist_r / p.encoder_resolution);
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
log_target_y  = log_target_y(1:step_idx);

%% Navigation quality: outer boundary tape touches & obstacle clearance
outer_tapes = [-p.lane_width, p.lane_width]; % -0.419 m, +0.419 m
[outer_touches, min_outer_clear] = check_tape_touches(log_true, outer_tapes, p);
min_obs_clear = check_obstacle_clearance(log_true, obstacles, p);
lat_err = log_true(2, :) - log_target_y;
final_bumper_x = log_true(1, end) + p.wheelbase + p.front_overhang;

fprintf('\n=== TASK 2 SIMULATION RESULTS ===\n');
fprintf('Completion time        : %.2f s\n', t_finish);
fprintf('Lane changes completed : %d (D_lc = %.2f m, D_start = %.2f m)\n', changes, D_lc, D_start);
fprintf('Final front-bumper x   : %.3f m (finish line at %.1f m, overrun %.3f m)\n', ...
    final_bumper_x, p.tape_length, final_bumper_x - p.tape_length);
fprintf('Max |tracking error|   : %.2f cm (RMS: %.2f cm)\n', max(abs(lat_err))*100, sqrt(mean(lat_err.^2))*100);
fprintf('Outer boundary touches : %d (min clearance: %.2f cm)\n', outer_touches, min_outer_clear * 100);
fprintf('Min obstacle clearance : %.2f cm\n', min_obs_clear * 100);
fprintf('Final EKF pos error    : %.3f m\n', hypot(log_true(1,end)-log_ekf(1,end), log_true(2,end)-log_ekf(2,end)));

%% Plots
% 1. Trajectory
fig1 = figure('Visible', 'off', 'Position', [100 100 1000 420]);
hold on; grid on;
plot([0, p.tape_length], [ p.lane_width,  p.lane_width], 'k-', 'LineWidth', 3, 'DisplayName', 'Outer lane tape');
plot([0, p.tape_length], [-p.lane_width, -p.lane_width], 'k-', 'LineWidth', 3, 'HandleVisibility', 'off');
plot([0, p.tape_length], [0, 0], 'k--', 'LineWidth', 2, 'DisplayName', 'Centre divider tape');
xline(0, 'g--', 'LineWidth', 1.5, 'DisplayName', 'Start line');
xline(p.tape_length, 'r--', 'LineWidth', 1.5, 'DisplayName', 'Finish line');
draw_box(obstacles(1,1), obstacles(1,2), obstacles(1,3), obstacles(1,4), [0.85 0.45 0.1], 'Obstacles (30 cm)');
draw_box(obstacles(2,1), obstacles(2,2), obstacles(2,3), obstacles(2,4), [0.85 0.45 0.1], '');
plot(log_true(1, :), log_true(2, :), 'b-', 'LineWidth', 2, 'DisplayName', 'True trajectory');
plot(log_ekf(1, :), log_ekf(2, :), 'm:', 'LineWidth', 1.8, 'DisplayName', 'EKF estimate');
xlabel('x [m]'); ylabel('y [m]');
title(sprintf('Task 2: Obstacle Avoidance & Lane Switching (Time = %.2f s, Outer Touches = %d)', ...
    t_finish, outer_touches));
ylim([-0.6, 0.6]); xlim([-0.5, 10.7]);
legend('Location', 'best');
save_plot(fig1, fullfile(plots_dir, 'task2_trajectory.png'));

% 2. Control & Kinematics Metrics
fig2 = figure('Visible', 'off', 'Position', [100 100 950 650]);
subplot(2,2,1);
plot(log_t, lat_err * 100, 'b-', 'LineWidth', 1.5); grid on;
xlabel('Time [s]'); ylabel('Tracking error [cm]'); title('Lateral Tracking Error');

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
sgtitle('Task 2: Control & Kinematic Metrics');
save_plot(fig2, fullfile(plots_dir, 'task2_metrics.png'));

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
sgtitle('Task 2: True vs. EKF Estimation Error');
save_plot(fig3, fullfile(plots_dir, 'task2_ekf_error.png'));

results.t_finish = t_finish;
results.outer_touches = outer_touches;
results.min_tape_clear = min_outer_clear;
results.min_obs_clear = min_obs_clear;
results.max_lat_err = max(abs(lat_err));
results.final_bumper_x = final_bumper_x;
results.ekf_err = hypot(log_true(1,end)-log_ekf(1,end), log_true(2,end)-log_ekf(2,end));
results.t = log_t;
results.true_state = log_true;
results.lat_err = lat_err;
end

function r_meas = simulate_ultrasonic(state, obstacles, p)
% 9-ray HC-SR04 beam against rotated square obstacles + Gaussian/relative noise
px = state(1); py = state(2); psi = state(3);
sx = px + p.ultrasonic_x_urdf * cos(psi);
sy = py + p.ultrasonic_x_urdf * sin(psi);

fov = deg2rad(p.ultrasonic_fov_deg);
rel_angles = linspace(-fov/2, fov/2, 9);
best_d = inf;
hits_xy = zeros(0, 2);

for idx = 1:9
    a_rel = rel_angles(idx);
    a = psi + a_rel;
    dx = cos(a); dy = sin(a);
    ray_best = inf;
    for i = 1:size(obstacles, 1)
        ox = obstacles(i, 1); oy = obstacles(i, 2);
        oyaw = obstacles(i, 3); half = obstacles(i, 4) / 2.0;
        co = cos(-oyaw); so = sin(-oyaw);
        rx = co*(sx - ox) - so*(sy - oy);
        ry = so*(sx - ox) + co*(sy - oy);
        rdx = co*dx - so*dy;
        rdy = so*dx + co*dy;
        d_hit = ray_aabb(rx, ry, rdx, rdy, half);
        if d_hit >= p.ultrasonic_min_range && d_hit <= p.ultrasonic_max_range
            ray_best = min(ray_best, d_hit);
        end
    end
    if isfinite(ray_best)
        best_d = min(best_d, ray_best);
        hits_xy(end+1, :) = [ray_best * cos(a_rel), ray_best * sin(a_rel)]; %#ok<AGROW>
    end
end

if p.ultrasonic_worst_case
    if rand() < p.ultrasonic_ghost_prob
        r_meas = p.ultrasonic_min_range + (p.ultrasonic_max_range - p.ultrasonic_min_range) * rand();
        return;
    end
    if ~isfinite(best_d)
        r_meas = inf;
        return;
    end
    ang_face = 0.0;
    if size(hits_xy, 1) >= 2
        mx = mean(hits_xy(:,1)); my = mean(hits_xy(:,2));
        syy = sum((hits_xy(:,2) - my).^2);
        if syy >= 1e-9
            slope = sum((hits_xy(:,1) - mx) .* (hits_xy(:,2) - my)) / syy;
            ang_face = abs(atan(slope));
        end
    end
    p_lost = p.ultrasonic_dropout_near + ...
        (p.ultrasonic_dropout_far - p.ultrasonic_dropout_near) * (best_d / p.ultrasonic_max_range)^2 + ...
        p.ultrasonic_dropout_angle * sin(ang_face);
    if rand() < p_lost
        r_meas = inf;
        return;
    end
    sigma = p.ultrasonic_noise_std + p.ultrasonic_noise_rel * best_d;
    r_meas = max(p.ultrasonic_min_range, best_d + sigma * randn());
else
    if isfinite(best_d)
        r_meas = max(p.ultrasonic_min_range, best_d + p.ultrasonic_noise_std * randn());
    else
        r_meas = inf;
    end
end
end

function t_hit = ray_aabb(rx, ry, dx, dy, half)
tmin = -inf; tmax = inf;
if abs(dx) < 1e-9
    if abs(rx) > half, t_hit = inf; return; end
else
    tx1 = (-half - rx) / dx; tx2 = (half - rx) / dx;
    tmin = max(tmin, min(tx1, tx2));
    tmax = min(tmax, max(tx1, tx2));
end
if abs(dy) < 1e-9
    if abs(ry) > half, t_hit = inf; return; end
else
    ty1 = (-half - ry) / dy; ty2 = (half - ry) / dy;
    tmin = max(tmin, min(ty1, ty2));
    tmax = min(tmax, max(ty1, ty2));
end
if tmax >= max(0.0, tmin)
    t_hit = max(0.0, tmin);
else
    t_hit = inf;
end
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

function min_clear = check_obstacle_clearance(log_true, obstacles, p)
min_clear = inf;
car_r = hypot(p.overall_length/2, p.overall_width/2); % bounding check + exact box
for k = 1:size(log_true, 2)
    px = log_true(1, k); py = log_true(2, k); psi = log_true(3, k);
    cx = px + (p.wheelbase + p.front_overhang - p.rear_overhang)/2 * cos(psi);
    cy = py + (p.wheelbase + p.front_overhang - p.rear_overhang)/2 * sin(psi);
    for i = 1:size(obstacles, 1)
        ox = obstacles(i,1); oy = obstacles(i,2);
        if hypot(cx - ox, cy - oy) < car_r + p.obstacle_box_size
            % Approximate clearance using bounding radii minus safety
            obs_r = p.obstacle_box_size / sqrt(2);
            d = hypot(cx - ox, cy - oy) - (p.overall_width/2 + obs_r);
            min_clear = min(min_clear, d);
        end
    end
end
if ~isfinite(min_clear)
    min_clear = 0.0;
end
end

function draw_box(ox, oy, yaw, sz, col, name)
h = sz / 2.0;
corners = [-h -h; h -h; h h; -h h]';
R = [cos(yaw) -sin(yaw); sin(yaw) cos(yaw)];
pts = R * corners + [ox; oy];
if isempty(name)
    fill(pts(1,:), pts(2,:), col, 'FaceAlpha', 0.7, 'EdgeColor', 'k', 'HandleVisibility', 'off');
else
    fill(pts(1,:), pts(2,:), col, 'FaceAlpha', 0.7, 'EdgeColor', 'k', 'DisplayName', name);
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
