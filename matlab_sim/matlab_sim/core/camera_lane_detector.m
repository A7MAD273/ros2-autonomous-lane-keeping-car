function [lat_offset, hdg_err, dbg] = camera_lane_detector(state, y_lane_center, p)
%CAMERA_LANE_DETECTOR Synthetic 640x480 camera renderer + image lane detector.
%   1. Renders a 640x480 grayscale frame of the black lane tapes with
%      perspective projection, Brown barrel distortion, and Gaussian noise.
%   2. Applies ROI masking, dark-feature thresholding, undistortion,
%      pixel-to-ground projection, and linear regression to extract
%      lat_offset (lane centre left of vehicle at lane_lookahead) and hdg_err.

px = state(1); py = state(2); psi = state(3);
W = p.camera_image_width;
H = p.camera_image_height;
cx = W / 2.0; cy = H / 2.0;
fx = (W / 2.0) / tan(deg2rad(p.camera_hfov_deg) / 2.0);
fy = fx;

pitch = deg2rad(p.camera_pitch_deg);
cp = cos(pitch); sp = sin(pitch);
cpsi = cos(psi); spsi = sin(psi);

%% 1. Render synthetic 640x480 distorted frame via inverse raycasting
[U, V] = meshgrid(1:W, 1:H);
xd = (U - cx) / fx;
yd = (V - cy) / fy;

% Iterative Brown undistortion (3 fixed-point iterations)
xu = xd; yu = yd;
for it = 1:3
    r2 = xu.^2 + yu.^2;
    radial = 1.0 + p.camera_k1*r2 + p.camera_k2*(r2.^2) + p.camera_k3*(r2.^3);
    dx_t = 2.0*p.camera_p1.*xu.*yu + p.camera_p2*(r2 + 2.0*xu.^2);
    dy_t = p.camera_p1*(r2 + 2.0*yu.^2) + 2.0*p.camera_p2.*xu.*yu;
    xu = (xd - dx_t) ./ radial;
    yu = (yd - dy_t) ./ radial;
end

% Optical ray -> vehicle-level frame (x_fwd, y_left, z_up)
% Optical: X_opt = xu = -y_left, Y_opt = yu = -z_cam_up, Z_opt = 1 = x_cam_fwd
x_cam = ones(size(xu));
y_cam = -xu;
z_cam = -yu;

% Undo camera downward pitch (rotation by +pitch around Y):
% [x_v; z_v] = [cp, sp; -sp, cp] * [x_cam; z_cam]
x_ray = cp * x_cam + sp * z_cam;
y_ray = y_cam;
z_ray = -sp * x_cam + cp * z_cam;

% Intersect ground plane (z_world = 0, camera at z = p.camera_height)
valid_g = z_ray < -1e-3;
t_g = zeros(size(z_ray));
t_g(valid_g) = -p.camera_height ./ z_ray(valid_g);
valid_g = valid_g & (t_g > 0) & (t_g * 1.0 < 15.0);

xv_g = p.camera_x + t_g .* x_ray;
yv_g = t_g .* y_ray;

xw_g = px + cpsi * xv_g - spsi * yv_g;
yw_g = py + spsi * xv_g + cpsi * yv_g;

% Granite floor + black lane tapes
img = 0.72 * ones(H, W);
img(~valid_g) = 0.55; % wall/horizon background
y_tape_L = y_lane_center + p.lane_width / 2.0;
y_tape_R = y_lane_center - p.lane_width / 2.0;
hw = p.tape_width / 2.0;

on_track = valid_g & (xw_g >= 0.0) & (xw_g <= p.tape_length);
on_tape = on_track & ((abs(yw_g - y_tape_L) <= hw) | (abs(yw_g - y_tape_R) <= hw));
img(on_tape) = 0.06;

% Add OV5647 Gaussian pixel noise
img_noisy = min(1.0, max(0.0, img + p.camera_noise_std * randn(H, W)));

%% 2. Image-Processing Lane Detection Pipeline
roi_top = round(p.lane_roi_top_frac * H);
roi_mask = false(H, W);
roi_mask(roi_top:end, :) = true;

% Dark-feature threshold (black tape vs. granite floor)
dark_mask = roi_mask & (img_noisy < 0.35) & valid_g;

% Extract detected tape pixel coordinates & project to vehicle ground frame
[v_det, u_det] = find(dark_mask);
if numel(u_det) < 20
    lat_offset = y_lane_center - py;
    hdg_err = atan2(sin(-psi), cos(-psi));
    dbg = struct('img', img_noisy, 'mask', dark_mask, 'u_L', [], 'v_L', [], 'u_R', [], 'v_R', []);
    return;
end

xd_d = (u_det - cx) / fx;
yd_d = (v_det - cy) / fy;
xu_d = xd_d; yu_d = yd_d;
for it = 1:3
    r2 = xu_d.^2 + yu_d.^2;
    radial = 1.0 + p.camera_k1*r2 + p.camera_k2*(r2.^2) + p.camera_k3*(r2.^3);
    dx_t = 2.0*p.camera_p1.*xu_d.*yu_d + p.camera_p2*(r2 + 2.0*xu_d.^2);
    dy_t = p.camera_p1*(r2 + 2.0*yu_d.^2) + 2.0*p.camera_p2.*xu_d.*yu_d;
    xu_d = (xd_d - dx_t) ./ radial;
    yu_d = (yd_d - dy_t) ./ radial;
end

xr = cp * 1.0 + sp * (-yu_d);
yr = -xu_d;
zr = -sp * 1.0 + cp * (-yu_d);
tg = -p.camera_height ./ zr;
keep = (zr < -1e-3) & (tg > 0.1) & (tg < 6.0);

xv = p.camera_x + tg(keep) .* xr(keep);
yv = tg(keep) .* yr(keep);
u_k = u_det(keep);
v_k = v_det(keep);

% Separate left (yv > 0) and right (yv < 0) lane lines & fit y = m*x + b
idx_L = yv > 0;
idx_R = yv < 0;

if nnz(idx_L) >= 5 && nnz(idx_R) >= 5
    pL = polyfit(xv(idx_L), yv(idx_L), 1);
    pR = polyfit(xv(idx_R), yv(idx_R), 1);
    m_c = 0.5 * (pL(1) + pR(1));
    b_c = 0.5 * (pL(2) + pR(2));
elseif nnz(idx_L) >= 5
    pL = polyfit(xv(idx_L), yv(idx_L), 1);
    m_c = pL(1); b_c = pL(2) - p.lane_width / 2.0;
elseif nnz(idx_R) >= 5
    pR = polyfit(xv(idx_R), yv(idx_R), 1);
    m_c = pR(1); b_c = pR(2) + p.lane_width / 2.0;
else
    m_c = 0.0; b_c = 0.0;
end

lat_offset = m_c * p.lane_lookahead + b_c;
hdg_err = atan(m_c);

dbg.img  = img_noisy;
dbg.mask = dark_mask;
dbg.u_L  = u_k(idx_L); dbg.v_L = v_k(idx_L);
dbg.u_R  = u_k(idx_R); dbg.v_R = v_k(idx_R);
dbg.m_c  = m_c; dbg.b_c = b_c;
end
