function [state_next, out] = ackermann_dynamic_model(state, v_cmd, delta_cmd, dt, p)
%ACKERMANN_DYNAMIC_MODEL Rigid-body longitudinal + Ackermann yaw dynamics
%   using ONLY exact physical/inertial/joint/contact parameters from ref_ros2/:
%     - total_mass = 1.805 kg, wheel_iyy = 5.41875e-5 kg*m^2
%     - max_wheel_effort = 0.4 N*m per rear wheel, rear/front wheel damping
%     - max_steering_effort = 1.0 N*m, steering_damping = 0.01 N*m*s/rad
%     - floor_friction = 0.6 (tire-granite lateral & longitudinal slip limit)

px    = state(1);
py    = state(2);
psi   = state(3);
v     = state(4);
delta = state(5);

%% 1. Steering servo dynamics (clamped + rate-limited + damping)
delta_clamped = max(-p.max_center_steering_angle, min(p.max_center_steering_angle, delta_cmd));
max_ddelta = p.max_steering_angular_velocity * dt;
delta_next = delta + max(-max_ddelta, min(max_ddelta, delta_clamped - delta));
delta_next = max(-p.max_center_steering_angle, min(p.max_center_steering_angle, delta_next));

%% 2. Longitudinal motor torque, joint damping & tire-floor friction
v_clamped = max(-p.max_velocity, min(p.max_velocity, v_cmd));
omega_cur = v / p.wheel_radius;
omega_cmd = v_clamped / p.wheel_radius;

% Effective mass including 4 wheels' rotational inertia (4 * I_yy / r_w^2)
m_eff = p.total_mass + 4.0 * p.wheel_iyy / (p.wheel_radius^2);

% Required torque to reach v_cmd in one step, saturated by 2 * max_wheel_effort
tau_req = m_eff * p.wheel_radius * (omega_cmd - omega_cur) * p.wheel_radius / dt;
tau_damp = (2.0 * p.rear_wheel_damping + 2.0 * p.front_wheel_damping) * omega_cur;
tau_drive = max(-2.0 * p.max_wheel_effort, min(2.0 * p.max_wheel_effort, tau_req + tau_damp));

% Tire-floor friction limit (mu * m * g)
F_max = p.floor_friction * p.total_mass * 9.81;
F_net = max(-F_max, min(F_max, (tau_drive - tau_damp) / p.wheel_radius));

v_next = v + (F_net / m_eff) * dt;
v_next = max(-p.max_velocity, min(p.max_velocity, v_next));

%% 3. Ideal Ackermann front wheel angles & rear electronic differential
if abs(delta_next) < 1e-4
    delta_left = 0.0; delta_right = 0.0;
    v_left = v_next;  v_right = v_next;
else
    R = p.wheelbase / tan(abs(delta_next));
    inner = atan(p.wheelbase / (R - p.kingpin_spacing / 2.0));
    outer = atan(p.wheelbase / (R + p.kingpin_spacing / 2.0));
    omega_turn = v_next / R;
    v_in  = omega_turn * (R - p.track_width / 2.0);
    v_out = omega_turn * (R + p.track_width / 2.0);
    if delta_next > 0.0
        delta_left = inner;  delta_right = outer;
        v_left = v_in;       v_right = v_out;
    else
        delta_left = -outer; delta_right = -inner;
        v_left = v_out;      v_right = v_in;
    end
    peak = max(abs(v_left), abs(v_right));
    if peak > p.max_velocity
        scale = p.max_velocity / peak;
        v_left = v_left * scale; v_right = v_right * scale;
        v_next = 0.5 * (v_left + v_right);
    end
end

%% 4. Yaw rate with tire lateral friction saturation (|v * psi_dot| <= mu * g)
psi_dot = (v_next / p.wheelbase) * tan(delta_next);
if abs(v_next) > 0.05
    max_psi_dot = (p.floor_friction * 9.81) / abs(v_next);
    psi_dot = max(-max_psi_dot, min(max_psi_dot, psi_dot));
end

psi_mid  = psi + 0.5 * psi_dot * dt;
px_next  = px + v_next * cos(psi_mid) * dt;
py_next  = py + v_next * sin(psi_mid) * dt;
psi_next = atan2(sin(psi + psi_dot * dt), cos(psi + psi_dot * dt));

state_next = [px_next; py_next; psi_next; v_next; delta_next];

out.delta_left  = delta_left;
out.delta_right = delta_right;
out.v_left      = v_left;
out.v_right     = v_right;
out.omega_left  = v_left / p.wheel_radius;
out.omega_right = v_right / p.wheel_radius;
out.psi_dot     = psi_dot;
end
