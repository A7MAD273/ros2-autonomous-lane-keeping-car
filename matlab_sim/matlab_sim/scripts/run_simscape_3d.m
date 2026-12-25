function run_simscape_3d(task_id)
%RUN_SIMSCAPE_3D Runs amr_ackermann_sim.slx for Task 1 or 2, then replays
%   the exact trajectory in Simscape Multibody (amr_simscape_3d.slx).

if nargin < 1, task_id = 2; end
addpath(fileparts(fileparts(mfilename('fullpath'))));
root_dir = setup_paths();
p = params();

%% 1. Run amr_ackermann_sim.slx to generate trajectory logs
load_system(fullfile(root_dir, 'models', 'amr_ackermann_sim.slx'));
mws = get_param('amr_ackermann_sim', 'ModelWorkspace');
mws.assignin('task_id', task_id);
stop_t = '6.0';
if task_id == 2, stop_t = '11.0'; end
simOut = sim('amr_ackermann_sim', 'StopTime', stop_t, 'ReturnWorkspaceOutputs', 'on');
close_system('amr_ackermann_sim', 0);

ts_true = simOut.get('slx_true_state');
ts_whl  = simOut.get('slx_wheel_data');
t = ts_true.Time;
true_s = squeeze(ts_true.Data); if size(true_s, 1) ~= 5, true_s = true_s'; end
whl_s  = squeeze(ts_whl.Data);  if size(whl_s, 1) ~= 5, whl_s = whl_s'; end

x0 = -(p.wheelbase + p.front_overhang + p.start_line_gap);
if task_id == 1
    y0 = p.task1_lane_centre_y;
else
    y0 = -p.lane_width / 2.0;
end

%% 2. Populate base workspace timeseries for amr_simscape_3d.slx
assignin('base', 'sm_x',   timeseries(true_s(1, :)' + x0, t));
assignin('base', 'sm_y',   timeseries(true_s(2, :)' + y0, t));
assignin('base', 'sm_psi', timeseries(true_s(3, :)', t));
assignin('base', 'sm_dl',  timeseries(whl_s(4, :)', t));
assignin('base', 'sm_dr',  timeseries(whl_s(5, :)', t));

omega_l = whl_s(1, :)' / p.wheel_radius;
omega_r = whl_s(2, :)' / p.wheel_radius;
assignin('base', 'sm_spin_l', timeseries(cumtrapz(t, omega_l), t));
assignin('base', 'sm_spin_r', timeseries(cumtrapz(t, omega_r), t));

%% 3. Run Simscape Multibody 3D model
load_system(fullfile(root_dir, 'models', 'amr_simscape_3d.slx'));
sim('amr_simscape_3d', 'StopTime', stop_t);
fprintf('Simscape Multibody 3D simulation complete for Task %d.\n', task_id);
end
