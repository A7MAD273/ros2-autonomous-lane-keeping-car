function ekf = ekf_estimator(mode, ekf, varargin)
%EKF_ESTIMATOR 5-state Extended Kalman Filter [px; py; psi; v; omega].
%   Mirrors scripts/ekf_localization.py:
%     ekf = ekf_estimator('init', [], p)
%     ekf = ekf_estimator('predict', ekf, t, p)
%     ekf = ekf_estimator('odom', ekf, t, v_odom, w_odom, p)
%     ekf = ekf_estimator('imu', ekf, t, w_imu, p)

switch mode
    case 'init'
        p = varargin{1};
        ekf.x = zeros(5, 1); % [px; py; psi; v; omega]
        ekf.P = diag([1e-6, 1e-6, 1e-6, 1e-2, 1e-2]);
        ekf.t = NaN;
        ekf.gyro_bias = 0.0;
        ekf.bias_acc  = [];
        ekf.bias_samples = p.ekf_gyro_bias_samples;

    case 'predict'
        t = varargin{1};
        p = varargin{2};
        if isnan(ekf.t)
            ekf.t = t;
            return;
        end
        dt = t - ekf.t;
        if dt <= 0.0
            return;
        end
        ekf.t = t;
        px = ekf.x(1); py = ekf.x(2); yaw = ekf.x(3); v = ekf.x(4); w = ekf.x(5);
        c = cos(yaw); s = sin(yaw);
        ekf.x = [px + v * c * dt;
                 py + v * s * dt;
                 wrap_angle(yaw + w * dt);
                 v;
                 w];
        F = eye(5);
        F(1, 3) = -v * s * dt;
        F(1, 4) =  c * dt;
        F(2, 3) =  v * c * dt;
        F(2, 4) =  s * dt;
        F(3, 5) =  dt;
        Q = diag([1e-8, 1e-8, 1e-8, ...
                  p.ekf_process_accel_noise * dt, ...
                  p.ekf_process_yaw_accel_noise * dt]);
        ekf.P = F * ekf.P * F' + Q;

    case 'odom'
        t      = varargin{1};
        v_odom = varargin{2};
        w_odom = varargin{3};
        p      = varargin{4};
        ekf = ekf_estimator('predict', ekf, t, p);
        H = zeros(2, 5);
        H(1, 4) = 1.0;
        H(2, 5) = 1.0;
        z = [v_odom; w_odom];
        R = diag([p.ekf_odom_speed_variance, p.ekf_odom_yaw_rate_variance]);
        ekf = kf_update(ekf, z, H, R);

    case 'imu'
        t     = varargin{1};
        w_imu = varargin{2};
        p     = varargin{3};
        if numel(ekf.bias_acc) < ekf.bias_samples
            ekf.bias_acc(end + 1) = w_imu;
            if numel(ekf.bias_acc) == ekf.bias_samples
                ekf.gyro_bias = mean(ekf.bias_acc);
            end
            return;
        end
        ekf = ekf_estimator('predict', ekf, t, p);
        H = zeros(1, 5);
        H(1, 5) = 1.0;
        z = w_imu - ekf.gyro_bias;
        R = p.ekf_imu_yaw_rate_variance;
        ekf = kf_update(ekf, z, H, R);

    otherwise
        error('Unknown ekf_estimator mode: %s', mode);
end
end

function ekf = kf_update(ekf, z, H, R)
y = z - H * ekf.x;
S = H * ekf.P * H' + R;
K = (ekf.P * H') / S;
ekf.x = ekf.x + K * y;
ekf.x(3) = wrap_angle(ekf.x(3));
ekf.P = (eye(5) - K * H) * ekf.P;
end

function a = wrap_angle(a)
a = atan2(sin(a), cos(a));
end
