function report = gtm_mpc_audit(mpcDataFile, stepKts)
%GTM_MPC_AUDIT Print consistency checks for the scheduled GTM MPC design.
%
% Usage:
%   report = gtm_mpc_audit;
%   report = gtm_mpc_audit('mpc_data.mat', 10);
%
% The most important check is the absolute-reference conversion. A command
% like "+10 kts from the 95-kts trim" must not remain a fixed perturbation
% after the scheduler switches to another trim point.

if nargin < 1 || isempty(mpcDataFile)
    mpcDataFile = 'mpc_data.mat';
end
if nargin < 2 || isempty(stepKts)
    stepKts = 10;
end

data = load(mpcDataFile);
requiredVars = {'TD', 'eas_sched', 'MPC_LON', 'MPC_LAT'};
for i = 1:numel(requiredVars)
    if ~isfield(data, requiredVars{i})
        error('Missing variable "%s" in %s.', requiredVars{i}, mpcDataFile);
    end
end

TD = data.TD;
eas_sched = data.eas_sched(:)';
if isfield(data, 'altitude_slew_schedule_ftps')
    altitude_slew_schedule_ftps = double(data.altitude_slew_schedule_ftps(:).');
else
    altitude_slew_schedule_ftps = gtm_mpc_default_altitude_slew_schedule();
end
if isfield(data, 'speed_slew_rate_ktsps')
    speed_slew_rate_ktsps = double(data.speed_slew_rate_ktsps);
else
    speed_slew_rate_ktsps = gtm_mpc_default_speed_slew_rate_ktsps();
end
if isfield(data, 'phi_slew_rate_dps')
    phi_slew_rate_dps = double(data.phi_slew_rate_dps);
else
    phi_slew_rate_dps = gtm_mpc_default_phi_slew_rate_dps();
end
if isfield(data, 'base_idx')
    base_idx = data.base_idx;
else
    base_idx = find(eas_sched == 95, 1);
    if isempty(base_idx)
        base_idx = ceil(numel(eas_sched)/2);
    end
end

fprintf('\n=== GTM MPC audit ===\n');
fprintf('Data file: %s\n', mpcDataFile);
fprintf('Schedule points [kts]:');
fprintf(' %.3g', eas_sched);
fprintf('\nBase idx: %d (EAS %.3f kts)\n\n', base_idx, TD(base_idx).eas);

report = struct();
report.base_idx = base_idx;
report.eas_sched = eas_sched;
report.altitude_slew_schedule_ftps = altitude_slew_schedule_ftps;
report.speed_slew_rate_ktsps = speed_slew_rate_ktsps;
report.phi_slew_rate_dps = phi_slew_rate_dps;

requiredFields = { ...
    'eas', 'tas', 'alpha_trim', 'beta_trim', 'theta_trim', 'phi_trim', ...
    'p_trim', 'q_trim', 'r_trim', 'altitude', ...
    'elevator', 'throttle', 'aileron', 'rudder', 'sys_lon', 'sys_lat'};
missing = {};
for k = 1:numel(TD)
    for i = 1:numel(requiredFields)
        if ~isfield(TD(k), requiredFields{i})
            missing{end+1} = sprintf('TD(%d).%s', k, requiredFields{i}); %#ok<AGROW>
        end
    end
end
report.missing = missing;

if isempty(missing)
    fprintf('TD field check: OK\n\n');
else
    fprintf('TD field check: MISSING\n');
    for i = 1:numel(missing)
        fprintf('  %s\n', missing{i});
    end
    fprintf('\n');
end

fprintf('Trim table:\n');
fprintf(' idx   EAS[kts]  TAS[kts]  alpha[deg] theta[deg] alt[ft]   elev[deg] throttle[%%]\n');
for k = 1:numel(TD)
    fprintf('%4d %9.3f %9.3f %11.3f %10.3f %8.2f %11.3f %11.3f\n', ...
        k, local_value(TD(k), 'eas', NaN), local_value(TD(k), 'tas', NaN), ...
        local_value(TD(k), 'alpha_trim', NaN), local_value(TD(k), 'theta_trim', NaN), ...
        local_value(TD(k), 'altitude', NaN), local_value(TD(k), 'elevator', NaN), ...
        local_value(TD(k), 'throttle', NaN));
end
fprintf('\n');

edges = 0.5 * (eas_sched(1:end-1) + eas_sched(2:end));
report.edges = edges;
fprintf('Nearest-neighbor switch edges without hysteresis [kts]:');
fprintf(' %.3f', edges);
fprintf('\nDefault model-safe scheduler file: gtm_mpc_scheduler_command.m\n');
fprintf('Measured scheduler file retained for comparison: gtm_mpc_scheduler_measured.m\n');
fprintf('Experimental hysteresis file: gtm_mpc_scheduler_hysteresis.m\n\n');
fprintf('Altitude command slew schedule [ft/s]:');
fprintf(' idx1=%.3g, idx2=%.3g, idx3=%.3g\n', altitude_slew_schedule_ftps);
fprintf('KTAS command slew rate [kts/s]: %.3g\n', speed_slew_rate_ktsps);
fprintf('Phi command slew rate [deg/s]: %.3g\n', phi_slew_rate_dps);
fprintf(['These prefilters are applied before the reference trim subtraction ' ...
    'and before the scheduler sees the speed command.\n\n']);

fprintf('MPC_LON coordinates:\n');
fprintf('  mo/ref = [TAS ft/s, alpha rad, q rad/s, theta rad, altitude ft]\n');
fprintf('MPC_LAT coordinates:\n');
fprintf('  mo/ref = [beta rad, p rad/s, r rad/s, phi rad]\n\n');

absTasCmd = local_value(TD(base_idx), 'tas', NaN) + stepKts;
absThetaCmd = local_value(TD(base_idx), 'theta_trim', NaN) + 2;
absAltCmd = local_value(TD(base_idx), 'altitude', NaN) + 50;

fprintf('Absolute-reference conversion examples:\n');
fprintf('  Command: KTAS_abs = TD(%d).tas + %.3f = %.3f kts\n', ...
    base_idx, stepKts, absTasCmd);
fprintf('  Command: theta_abs = TD(%d).theta_trim + 2 deg = %.3f deg\n', ...
    base_idx, absThetaCmd);
fprintf('  Command: altitude_abs = TD(%d).altitude + 50 ft = %.3f ft\n\n', ...
    base_idx, absAltCmd);

fprintf(' idx   r_TAS[ft/s]  raw_%gkts_error[ft/s]  r_theta[rad]  r_alt[ft]\n', stepKts);
rTas = zeros(numel(TD), 1);
rawTas = stepKts * 1.6878;
for k = 1:numel(TD)
    rTas(k) = (absTasCmd - local_value(TD(k), 'tas', NaN)) * 1.6878;
    rTheta = (absThetaCmd - local_value(TD(k), 'theta_trim', NaN)) * pi/180;
    rAlt = absAltCmd - local_value(TD(k), 'altitude', NaN);
    fprintf('%4d %12.4f %20.4f %13.5f %10.3f\n', ...
        k, rTas(k), rawTas - rTas(k), rTheta, rAlt);
end
fprintf('\nIf idx changes, r_TAS must change with the active trim. A fixed raw\n');
fprintf('perturbation such as %.4f ft/s is only valid at idx %d.\n\n', rawTas, base_idx);
report.rTasByIdx = rTas;

fprintf('DC-gain sanity check for longitudinal plant signs:\n');
fprintf(' idx   dTAS/dElev   dTAS/dThrottle   dTheta/dElev   dAlt/dElev\n');
report.lonDcgain = cell(numel(TD), 1);
for k = 1:numel(TD)
    try
        g = dcgain(TD(k).sys_lon);
        report.lonDcgain{k} = g;
        fprintf('%4d %11.4g %15.4g %14.4g %12.4g\n', ...
            k, g(1,1), g(1,2), g(4,1), g(5,1));
    catch ME
        report.lonDcgain{k} = [];
        fprintf('%4d  dcgain failed: %s\n', k, ME.message);
    end
end
fprintf('\n');

fprintf('Command-offset invariant:\n');
fprintf('  d_cmd = mv_delta + TD(idx).trim_command - TD(base_idx).trim_command\n');
fprintf('  Use gtm_mpc_command_adapter.m to calculate the exact offsets.\n\n');

fprintf('Measurement/reference invariant at every scheduler idx:\n');
fprintf('  y_mpc = y_abs - y_trim(idx)\n');
fprintf('  r_mpc = r_abs - y_trim(idx)\n');
fprintf('  The same idx must feed measurement, reference, command, and MPC switch.\n\n');

end

function value = local_value(s, name, default_value)
if isfield(s, name)
    value = s.(name);
else
    value = default_value;
end
end
