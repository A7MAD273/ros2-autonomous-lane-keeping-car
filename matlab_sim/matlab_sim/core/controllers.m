function varargout = controllers(mode, varargin)
%CONTROLLERS Steering, speed PI, lane-change S-curve, and obstacle detector.
%   Mirrors scripts/autonomous_driver.py and scripts/obstacle_detector.py.
%
%   Modes:
%     [cmd, pi_state]          = controllers('speed_pi', pi_state, target, meas, dt, p)
%     [D_lc, D_start]          = controllers('plan_lane_change', v, p)
%     [s, slope, curv]         = controllers('s_curve', u, u0, length, s0, s1)
%     delta                    = controllers('heading_hold', pose, path, target_fn, v_meas, p)
%     delta                    = controllers('pure_pursuit', pose, path, target_fn, v_meas, p)
%     [det, dist_out, obs_st]  = controllers('obstacle_detect', obs_st, raw_range, p)

switch mode
    case 'speed_pi'
        pi_st  = varargin{1};
        target = varargin{2};
        meas   = varargin{3};
        dt     = varargin{4};
        p      = varargin{5};

        step = p.max_acceleration * dt;
        pi_st.ref = pi_st.ref + max(-step, min(step, target - pi_st.ref));
        lead = p.max_acceleration * 0.1;
        pi_st.ref = min(pi_st.ref, max(meas, 0.0) + lead);

        if pi_st.ref <= 0.0 && target <= 0.0
            pi_st.integral = 0.0;
            varargout = {0.0, pi_st};
            return;
        end

        e = pi_st.ref - meas;
        if abs(pi_st.ref - target) < 1e-12
            pi_st.integral = max(-p.speed_integral_limit, ...
                min(p.speed_integral_limit, pi_st.integral + e * dt));
        end
        cmd = pi_st.ref + p.speed_kp * e + p.speed_ki * pi_st.integral;
        cmd = min(cmd, max(meas, 0.0) + lead);
        cmd = max(0.0, min(p.max_velocity, cmd));
        varargout = {cmd, pi_st};

    case 'plan_lane_change'
        v = varargin{1};
        p = varargin{2};
        W = p.lane_change_shift;
        no_slip  = v * sqrt(2.0 * pi * W / (p.floor_friction * 9.81));
        steering = sqrt(2.0 * pi * W * p.wheelbase / ...
            (p.lane_change_steering_use * tan(p.max_center_steering_angle)));
        D_lc    = max(no_slip, steering);
        D_start = v * p.lane_change_reaction_time + D_lc + p.lane_change_margin;
        varargout = {D_lc, D_start};

    case 's_curve'
        u      = varargin{1};
        u0     = varargin{2};
        length = varargin{3};
        s0     = varargin{4};
        s1     = varargin{5};
        t = (u - u0) / length;
        if t <= 0.0
            varargout = {s0, 0.0, 0.0};
            return;
        elseif t >= 1.0
            varargout = {s1, 0.0, 0.0};
            return;
        end
        d = s1 - s0;
        w = 2.0 * pi;
        s     = s0 + d * (t - sin(w * t) / w);
        slope = (d / length) * (1.0 - cos(w * t));
        d2s   = (d * w / (length^2)) * sin(w * t);
        curv  = d2s / (1.0 + slope^2)^1.5;
        varargout = {s, slope, curv};

    case 'heading_hold'
        pose      = varargin{1}; % [x; y; yaw]
        path      = varargin{2}; % struct: theta, c
        target_fn = varargin{3}; % @(u) -> [s, slope, curv]
        v_meas    = varargin{4};
        p         = varargin{5};

        x = pose(1); y = pose(2); yaw = pose(3);
        u = x * cos(path.theta) + y * sin(path.theta);
        [s, slope, ~] = target_fn(u);

        off = (-x * sin(path.theta) + y * cos(path.theta)) - path.c - s;
        max_corr = deg2rad(p.max_heading_correction_deg);
        corr = max(-max_corr, min(max_corr, atan(off / p.lane_return_distance)));
        heading_err = wrap_angle(path.theta + atan(slope) - corr - yaw);

        v = max(abs(v_meas), p.heading_min_speed);
        [~, ~, curv_ff] = target_fn(u + v * p.steering_delay);
        yaw_rate = curv_ff * v + heading_err / p.heading_time;
        delta = atan(p.wheelbase * yaw_rate / v);
        delta = max(-p.max_center_steering_angle, min(p.max_center_steering_angle, delta));
        varargout = {delta};

    case 'pure_pursuit'
        pose      = varargin{1}; % [x; y; yaw]
        path      = varargin{2}; % struct: theta, c
        target_fn = varargin{3}; % @(u) -> [s, slope, curv]
        v_meas    = varargin{4};
        p         = varargin{5};

        x = pose(1); y = pose(2); yaw = pose(3);
        u = x * cos(path.theta) + y * sin(path.theta);
        ld = min(p.pp_lookahead_max, max(p.pp_lookahead_min, p.pp_lookahead_gain * abs(v_meas)));

        [s, slope, ~] = target_fn(u);
        dx_d = cos(path.theta); dy_d = sin(path.theta);
        nx   = -sin(path.theta); ny  = cos(path.theta);
        px = u * dx_d + (path.c + s) * nx;
        py = u * dy_d + (path.c + s) * ny;

        [~, ~, curv_ff] = target_fn(u + abs(v_meas) * p.steering_delay);
        heading = path.theta + atan(slope);
        gx = px + ld * cos(heading);
        gy = py + ld * sin(heading);

        dx = gx - x; dy = gy - y;
        xb =  cos(yaw) * dx + sin(yaw) * dy;
        yb = -sin(yaw) * dx + cos(yaw) * dy;
        curv = curv_ff + 2.0 * yb / (xb^2 + yb^2);
        delta = atan(p.wheelbase * curv);
        delta = max(-p.max_center_steering_angle, min(p.max_center_steering_angle, delta));
        varargout = {delta};

    case 'obstacle_detect'
        obs_st    = varargin{1};
        raw_range = varargin{2};
        p         = varargin{3};

        if ~isfinite(raw_range)
            raw_range = inf;
        end
        obs_st.window(end + 1) = raw_range;
        if numel(obs_st.window) > p.obstacle_median_window
            obs_st.window(1) = [];
        end
        dist_med = median(obs_st.window);
        if dist_med < p.obstacle_detection_range
            obs_st.hits = min(obs_st.hits + 1, p.obstacle_confirm_count);
        else
            obs_st.hits = 0;
        end
        det = obs_st.hits >= p.obstacle_confirm_count;
        if det
            dist_out = dist_med;
        else
            dist_out = inf;
        end
        varargout = {det, dist_out, obs_st};

    otherwise
        error('Unknown controllers mode: %s', mode);
end
end

function a = wrap_angle(a)
a = atan2(sin(a), cos(a));
end
