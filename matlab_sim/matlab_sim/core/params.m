function p = params()
%PARAMS Single source of truth for the MCT443s Ackermann AMR simulation.
%   Mirrors config/parameters.yaml from ref_ros2/ros2-autonomous-lane-keeping-car-main.
%   All units are SI (m, kg, rad, s, N*m) unless suffixed with _deg.

%% ---------------- Simulation Mode ----------------
p.use_dynamics       = false;    % false = kinematic baseline, true = ackermann_dynamic_model
p.use_image_pipeline = false;    % false = feature-level camera, true = synthetic 640x480 pipeline

%% ---------------- Reproducibility ----------------
p.rng_seed         = 42;

%% ---------------- Geometry (design tables) ----------------
p.wheelbase        = 0.26;     % L: front axle to rear axle [m]
p.track_width      = 0.21;     % T: centre-to-centre of left/right wheels [m]
p.kingpin_spacing  = 0.175;    % T_kp: distance between steering pivots [m]
p.front_overhang   = 0.05;     % o_f: front axle to front bumper [m]
p.rear_overhang    = 0.03;     % o_r: rear axle to rear bumper [m]
p.wheel_radius     = 0.0425;   % r_w: 85 mm wheels [m]
p.wheel_width      = 0.04;     % w_w: gives overall width T + w_w = 0.25 m [m]

p.overall_length   = p.rear_overhang + p.wheelbase + p.front_overhang; % 0.34 m
p.overall_width    = p.track_width + p.wheel_width;                    % 0.25 m
p.scrub_radius     = (p.track_width - p.kingpin_spacing) / 2.0;        % 0.0175 m

%% ---------------- Chassis & Masses ----------------
p.chassis_width    = 0.13;     % [m]
p.chassis_height   = 0.04;     % [m]
p.chassis_mass     = 1.5;      % [kg]
p.wheel_mass       = 0.06;     % each wheel [kg]
p.knuckle_mass     = 0.02;     % each front steering knuckle [kg]
p.sensor_mass      = 0.005;    % each sensor/mount (5x) [kg]
p.total_mass       = p.chassis_mass + 4*p.wheel_mass + 2*p.knuckle_mass + 5*p.sensor_mass; % 1.805 kg

% Inertial tensors (from model/vehicle.xacro)
p.chassis_izz      = p.chassis_mass * (p.overall_length^2 + p.chassis_width^2) / 12.0; % 0.0165625 kg*m^2
p.wheel_iyy        = 0.5 * p.wheel_mass * p.wheel_radius^2;                              % 5.41875e-5 kg*m^2

% Joint damping & friction (from model/vehicle.xacro)
p.steering_damping    = 0.01;   % [N*m*s/rad]
p.front_wheel_damping = 0.0005; % [N*m*s/rad]
p.rear_wheel_damping  = 0.001;  % [N*m*s/rad]
p.joint_friction      = 0.0;    % [N*m]

%% ---------------- Steering Servo & Rear Drive Motors ----------------
p.max_steering_angle            = 0.436332; % +-25 deg limit per front wheel [rad]
p.max_steering_angular_velocity = 5.0;      % [rad/s]
p.max_steering_effort           = 1.0;      % [N*m]

% Center (bicycle) angle limit when inner wheel reaches +-25 deg (~21.86 deg)
p.max_center_steering_angle = atan( ...
    p.wheelbase / (p.wheelbase / tan(p.max_steering_angle) + p.kingpin_spacing / 2.0));

p.max_velocity     = 3.0;      % max wheel ground speed [m/s]
p.max_wheel_effort = 0.4;      % max torque at each rear wheel [N*m]
p.max_acceleration = 2.0;      % no-slip accel/braking limit on granite [m/s^2]

%% ---------------- Control Loop Timing ----------------
p.publish_rate     = 50.0;     % [Hz]
p.dt               = 1.0 / p.publish_rate; % 0.02 s
p.command_timeout  = 0.5;      % [s]

%% ---------------- Sensors (relative to base_link = rear-axle centre) ----------------
% Camera (Raspberry Pi Camera v1.3, OV5647)
p.camera_ahead_of_bumper = 0.015;
p.camera_x               = p.wheelbase + p.front_overhang + p.camera_ahead_of_bumper; % 0.325 m
p.camera_height          = 0.18;    % above ground [m]
p.camera_pitch_deg       = 24.0;    % tilted down [deg]
p.camera_hfov_deg        = 54.0;    % [deg]
p.camera_image_width     = 640;     % [px]
p.camera_image_height    = 480;     % [px]
p.camera_rate            = 30.0;    % [Hz]
p.camera_noise_std       = 0.012;   % pixel noise (~3/255)
p.camera_k1              = -0.12;   % Brown barrel distortion
p.camera_k2              = 0.03;
p.camera_k3              = 0.0;
p.camera_p1              = 0.001;
p.camera_p2              = -0.0005;
p.lane_roi_top_frac      = 0.15;    % ignore top 15% of image
p.lane_lookahead         = 0.6;     % [m]
p.camera_lane_offset_noise_std  = 0.002; % [m]
p.camera_lane_heading_noise_deg = 0.15;  % [deg]

% Ultrasonic (HC-SR04)
p.ultrasonic_x_urdf      = p.wheelbase + p.front_overhang + 0.006; % 0.316 m
p.sensor_x               = p.wheelbase + p.front_overhang;         % 0.310 m (used in driver)
p.ultrasonic_height      = 0.0675;  % above ground [m]
p.ultrasonic_fov_deg     = 15.0;    % [deg]
p.ultrasonic_min_range   = 0.02;    % [m]
p.ultrasonic_max_range   = 4.0;     % [m]
p.ultrasonic_rate        = 16.0;    % [Hz]
p.ultrasonic_noise_std   = 0.003;   % [m]
p.ultrasonic_worst_case  = true;
p.ultrasonic_noise_rel   = 0.01;    % 1% of distance
p.ultrasonic_dropout_near  = 0.05;  % dropout prob close
p.ultrasonic_dropout_far   = 0.90;  % dropout prob at max range
p.ultrasonic_dropout_angle = 0.50;  % + 0.5 * sin(face angle)
p.ultrasonic_ghost_prob    = 0.02;  % false reading prob

% IMU (MPU6050)
p.imu_x                  = 0.13;    % ahead of rear axle [m]
p.imu_z_above_axle       = 0.02;    % [m]
p.imu_rate               = 100.0;   % [Hz]
p.imu_gyro_noise_std     = 0.0009;  % [rad/s]
p.imu_gyro_bias          = 0.0005;  % [rad/s]
p.imu_gyro_bias_std      = 0.0001;  % [rad/s]
p.imu_accel_noise_std    = 0.04;    % [m/s^2]
p.imu_accel_bias         = 0.02;    % [m/s^2]

% Wheel encoders (rear wheels)
p.encoder_resolution     = 0.0007;  % [m/count]
p.encoder_speed_window   = 6;       % samples (10 ms each)

%% ---------------- Obstacle Detection (ultrasonic) ----------------
p.obstacle_detection_range = 3.9;   % [m]
p.obstacle_confirm_count   = 3;     % consecutive readings needed
p.obstacle_median_window   = 3;     % median filter length

%% ---------------- Autonomous Driving & Controllers ----------------
p.task1_speed              = 3.0;   % [m/s]
p.task2_speed              = 1.1;   % [m/s]
p.task2_obstacles          = 2;
p.task2_final_speed        = 3.0;   % [m/s]

% Speed PI
p.speed_kp                 = 0.5;
p.speed_ki                 = 1.0;
p.speed_integral_limit     = 0.2;

% In-lane heading hold
p.heading_time               = 0.3;   % [s]
p.lane_return_distance       = 1.5;   % [m]
p.max_heading_correction_deg = 3.0;   % [deg]
p.heading_min_speed          = 0.3;   % [m/s]
p.steering_delay             = 0.15;  % [s]

% Pure Pursuit (lane change)
p.pp_lookahead_gain        = 0.9;   % [s]
p.pp_lookahead_min         = 0.4;   % [m]
p.pp_lookahead_max         = 1.2;   % [m]

% Camera lane path filter & task finish/lost
p.path_offset_gain         = 0.05;
p.path_heading_gain        = 0.01;
p.path_max_angle_deg       = 10.0;
p.start_frames             = 15;
p.finish_overrun           = 0.30;  % [m]
p.camera_lost_distance     = 1.5;   % [m]

% Lane change (Task 2)
p.obstacle_size            = 0.40;  % obstacle length + margin [m]
p.lane_change_steering_use = 0.75;  % max fraction of steering used for S
p.lane_change_shift        = 0.42;  % [m]
p.lane_change_reaction_time = 0.1;  % [s]
p.lane_change_margin       = 0.10;  % [m]

%% ---------------- Localization (EKF: IMU + wheel odometry) ----------------
p.ekf_process_accel_noise     = 4.0;     % (m/s^2)^2 * s
p.ekf_process_yaw_accel_noise = 20.0;    % (rad/s^2)^2 * s
p.ekf_odom_speed_variance     = 0.0004;  % (m/s)^2
p.ekf_odom_yaw_rate_variance  = 0.04;    % (rad/s)^2
p.ekf_imu_yaw_rate_variance   = 0.00001; % (rad/s)^2
p.ekf_gyro_bias_samples       = 100;

%% ---------------- Track & Obstacles (world) ----------------
p.start_line_gap       = 0.03;      % front bumper behind x = 0 [m]
p.task1_lane_centre_y  = 2.0;       % [m]
p.lane_width           = 0.419;     % tape centre-to-centre [m]
p.tape_width           = 0.019;     % [m]
p.tape_length          = 10.0;      % [m]
p.floor_friction       = 0.6;       % granite mu

p.obstacle_box_size    = 0.30;      % 30 cm cube [m]
p.obstacle_1_x         = 4.0;       % right lane [m]
p.obstacle_1_y         = -p.lane_width / 2.0; % -0.2095 m
p.obstacle_1_yaw_deg   = 30.0;      % [deg]
p.obstacle_2_x         = 8.0;       % left lane [m]
p.obstacle_2_y         = p.lane_width / 2.0;  % +0.2095 m
p.obstacle_2_yaw_deg   = -30.0;     % [deg]

end
