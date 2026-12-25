function [state_next, out] = ackermann_model(state, v_cmd, delta_cmd, dt, p)
%ACKERMANN_MODEL Ackermann bicycle kinematics + electronic differential.
%   state      = [px; py; psi; v; delta]
%   v_cmd      = commanded linear velocity [m/s]
%   delta_cmd  = commanded bicycle steering angle [rad]
%   dt         = time step [s]
%   p          = parameter struct from params()
%
%   Outputs:
%   state_next = updated [px; py; psi; v; delta]
%   out        = struct with delta_left, delta_right, omega_left, omega_right,
%                v_left, v_right, psi_dot

px    = state(1);
py    = state(2);
psi   = state(3);
v     = state(4);
delta = state(5);

%% 1. Clamp & rate-limit steering angle (bicycle centre angle)
delta_clamped = max(-p.max_center_steering_angle, min(p.max_center_steering_angle, delta_cmd));
max_ddelta = p.max_steering_angular_velocity * dt;
delta_next = delta + max(-max_ddelta, min(max_ddelta, delta_clamped - delta));
delta_next = max(-p.max_center_steering_angle, min(p.max_center_steering_angle, delta_next));

%% 2. Clamp & acceleration-limit longitudinal speed
v_clamped = max(-p.max_velocity, min(p.max_velocity, v_cmd));
max_dv = p.max_acceleration * dt;
v_next = v + max(-max_dv, min(max_dv, v_clamped - v));
v_next = max(-p.max_velocity, min(p.max_velocity, v_next));

%% 3. Ideal Ackermann front wheel angles (matching vehicle_controller.cpp)
if abs(delta_next) < 1e-4
    delta_left  = 0.0;
    delta_right = 0.0;
else
    R = p.wheelbase / tan(abs(delta_next));
    inner = atan(p.wheelbase / (R - p.kingpin_spacing / 2.0));
    outer = atan(p.wheelbase / (R + p.kingpin_spacing / 2.0));
    if delta_next > 0.0
        delta_left  = inner;
        delta_right = outer;
    else
        delta_left  = -outer;
        delta_right = -inner;
    end
end

%% 4. Rear electronic differential (matching vehicle_controller.cpp)
v_left  = v_next;
v_right = v_next;
if abs(delta_next) >= 1e-4
    R = p.wheelbase / tan(abs(delta_next));
    omega_turn = v_next / R;
    v_inner = omega_turn * (R - p.track_width / 2.0);
    v_outer = omega_turn * (R + p.track_width / 2.0);
    if delta_next > 0.0
        v_left  = v_inner;
        v_right = v_outer;
    else
        v_left  = v_outer;
        v_right = v_inner;
    end
    peak = max(abs(v_left), abs(v_right));
    if peak > p.max_velocity
        scale = p.max_velocity / peak;
        v_left  = v_left * scale;
        v_right = v_right * scale;
        v_next  = 0.5 * (v_left + v_right);
    end
end

omega_left  = v_left / p.wheel_radius;
omega_right = v_right / p.wheel_radius;

%% 5. Bicycle kinematic integration (midpoint / Euler)
psi_dot = (v_next / p.wheelbase) * tan(delta_next);
psi_mid = psi + 0.5 * psi_dot * dt;

px_next  = px + v_next * cos(psi_mid) * dt;
py_next  = py + v_next * sin(psi_mid) * dt;
psi_next = atan2(sin(psi + psi_dot * dt), cos(psi + psi_dot * dt));

state_next = [px_next; py_next; psi_next; v_next; delta_next];

out.delta_left  = delta_left;
out.delta_right = delta_right;
out.v_left      = v_left;
out.v_right     = v_right;
out.omega_left  = omega_left;
out.omega_right = omega_right;
out.psi_dot     = psi_dot;

end
