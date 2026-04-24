function metrics = gtm_mpc_step_case_metrics(logs, trim, commands, step_time_s)
%GTM_MPC_STEP_CASE_METRICS Compute closed-loop GTM MPC step-case metrics.
%
% The quality audit and focused engineering sweeps use this common metric
% implementation so pass/fail conclusions do not depend on duplicate logic.

if nargin < 4 || isempty(step_time_s)
    step_time_s = 5;
end

t = logs.get('<KTAS>').Values.Time;
ktas = logs.get('<KTAS>').Values.Data;
alpha = logs.get('<alpha_deg>').Values.Data;
alt = logs.get('<altitude_ft>').Values.Data;
beta = logs.get('<beta_deg>').Values.Data;
p = logs.get('<p_deg>').Values.Data;
phi = logs.get('<phi_deg>').Values.Data;
q = logs.get('<q_deg>').Values.Data;
r = logs.get('<r_deg>').Values.Data;
theta = logs.get('<theta_deg>').Values.Data;

metrics = struct();
metrics.peak_ktas_dev_kts = max(abs(ktas - ktas(1)));
metrics.peak_alpha_dev_deg = max(abs(alpha - alpha(1)));
metrics.peak_alt_dev_ft = max(abs(alt - alt(1)));
metrics.peak_beta_dev_deg = max(abs(beta - beta(1)));
metrics.peak_p_dev_deg_s = max(abs(p - p(1)));
metrics.peak_phi_dev_deg = max(abs(phi - phi(1)));
metrics.peak_q_dev_deg_s = max(abs(q - q(1)));
metrics.peak_r_dev_deg_s = max(abs(r - r(1)));
metrics.peak_theta_delta_deg = max(theta - theta(1));
metrics.min_theta_delta_deg = min(theta - theta(1));

tail_idx = local_tail_window_idx(t, step_time_s);
metrics.tail_ktas_p2p_kts = local_p2p(ktas(tail_idx));
metrics.tail_altitude_p2p_ft = local_p2p(alt(tail_idx));
metrics.tail_alpha_p2p_deg = local_p2p(alpha(tail_idx));
metrics.tail_q_p2p_deg_s = local_p2p(q(tail_idx));
metrics.tail_theta_p2p_deg = local_p2p(theta(tail_idx));
metrics.tail_phi_p2p_deg = local_p2p(phi(tail_idx));

if local_has_signal(logs, 'lon_mv(1)')
    lon_mv1_signal = logs.get('lon_mv(1)').Values;
    lon_mv1 = lon_mv1_signal.Data;
    lon_mv1_tail_idx = local_tail_window_idx(lon_mv1_signal.Time, step_time_s);
    metrics.peak_lon_mv_elevator_deg = max(abs(lon_mv1));
    metrics.tail_lon_mv_elevator_p2p_deg = local_p2p(lon_mv1(lon_mv1_tail_idx));
end
if local_has_signal(logs, 'lon_mv(2)')
    lon_mv2_signal = logs.get('lon_mv(2)').Values;
    lon_mv2 = lon_mv2_signal.Data;
    lon_mv2_tail_idx = local_tail_window_idx(lon_mv2_signal.Time, step_time_s);
    metrics.peak_lon_mv_throttle_pct = max(abs(lon_mv2));
    metrics.tail_lon_mv_throttle_p2p_pct = local_p2p(lon_mv2(lon_mv2_tail_idx));
end

if isfield(commands, 'altitude_ft')
    desired = alt(1) + commands.altitude_ft;
    metrics.final_alt_error_ft = abs(alt(end) - desired);
    metrics.tail_alt_error_ft = abs(mean(alt(tail_idx)) - desired);
    metrics.max_alt_overshoot_ft = local_signed_overshoot(alt, desired);
    metrics.alt_settling_time_s = local_settling_time(t, alt, desired, ...
        2.0, step_time_s);
end
if isfield(commands, 'tas_kts')
    desired = ktas(1) + commands.tas_kts;
    metrics.final_tas_error_kts = abs(ktas(end) - desired);
    metrics.tail_tas_error_kts = abs(mean(ktas(tail_idx)) - desired);
    metrics.max_tas_overshoot_kts = local_signed_overshoot(ktas, desired);
    metrics.tas_settling_time_s = local_settling_time(t, ktas, desired, ...
        1.0, step_time_s);
end
if isfield(commands, 'tas_abs_kts')
    desired = commands.tas_abs_kts;
    metrics.final_tas_error_kts = abs(ktas(end) - desired);
    metrics.tail_tas_error_kts = abs(mean(ktas(tail_idx)) - desired);
    metrics.max_tas_overshoot_kts = local_signed_overshoot(ktas, desired);
    metrics.tas_settling_time_s = local_settling_time(t, ktas, desired, ...
        1.0, step_time_s);
end
if isfield(commands, 'alpha_deg')
    desired = alpha(1) + commands.alpha_deg;
    metrics.final_alpha_error_deg = abs(alpha(end) - desired);
    metrics.tail_alpha_error_deg = abs(mean(alpha(tail_idx)) - desired);
    metrics.max_alpha_overshoot_deg = local_signed_overshoot(alpha, desired);
    metrics.alpha_settling_time_s = local_settling_time(t, alpha, desired, ...
        0.25, step_time_s);
end
if isfield(commands, 'alpha_abs_deg')
    desired = commands.alpha_abs_deg;
    metrics.final_alpha_error_deg = abs(alpha(end) - desired);
    metrics.tail_alpha_error_deg = abs(mean(alpha(tail_idx)) - desired);
    metrics.max_alpha_overshoot_deg = local_signed_overshoot(alpha, desired);
    metrics.alpha_settling_time_s = local_settling_time(t, alpha, desired, ...
        0.25, step_time_s);
end
if isfield(commands, 'q_deg_s')
    desired = q(1) + commands.q_deg_s;
    metrics.final_q_error_deg_s = abs(q(end) - desired);
    metrics.tail_q_error_deg_s = abs(mean(q(tail_idx)) - desired);
    metrics.max_q_overshoot_deg_s = local_signed_overshoot(q, desired);
    metrics.q_settling_time_s = local_settling_time(t, q, desired, ...
        0.5, step_time_s);
end
if isfield(commands, 'q_abs_deg_s')
    desired = commands.q_abs_deg_s;
    metrics.final_q_error_deg_s = abs(q(end) - desired);
    metrics.tail_q_error_deg_s = abs(mean(q(tail_idx)) - desired);
    metrics.max_q_overshoot_deg_s = local_signed_overshoot(q, desired);
    metrics.q_settling_time_s = local_settling_time(t, q, desired, ...
        0.5, step_time_s);
end
if isfield(commands, 'phi_deg')
    desired = phi(1) + commands.phi_deg;
    metrics.final_phi_error_deg = abs(phi(end) - desired);
    metrics.tail_phi_error_deg = abs(mean(phi(tail_idx)) - desired);
    metrics.max_phi_overshoot_deg = local_signed_overshoot(phi, desired);
    metrics.phi_settling_time_s = local_settling_time(t, phi, desired, ...
        1.0, step_time_s);
end
if isfield(commands, 'theta_deg')
    desired = theta(1) + commands.theta_deg;
    metrics.final_theta_error_deg = abs(theta(end) - desired);
    metrics.tail_theta_error_deg = abs(mean(theta(tail_idx)) - desired);
    metrics.max_theta_overshoot_deg = local_signed_overshoot(theta, desired);
    metrics.theta_settling_time_s = local_settling_time(t, theta, desired, ...
        0.5, step_time_s);
end

post_idx = t >= max(step_time_s, t(1));
metrics.rms_alt_error_ft = rms(alt(post_idx) - alt(1) - ...
    local_command_value(commands, 'altitude_ft', 0));
metrics.rms_phi_error_deg = rms(phi(post_idx) - phi(1) - ...
    local_command_value(commands, 'phi_deg', 0));
metrics.rms_beta_error_deg = rms(beta(post_idx) - beta(1));
metrics.rms_tas_error_kts = rms(ktas(post_idx) - ktas(1) - ...
    local_relative_tas_command(ktas(1), commands));
metrics.rms_alpha_error_deg = rms(alpha(post_idx) - alpha(1) - ...
    local_relative_command(alpha(1), commands, 'alpha_deg', 'alpha_abs_deg'));
metrics.rms_q_error_deg_s = rms(q(post_idx) - q(1) - ...
    local_relative_command(q(1), commands, 'q_deg_s', 'q_abs_deg_s'));

metrics.trim_eas_kts = trim.eas;
metrics.trim_tas_kts = trim.tas;
metrics.altitude_slew_schedule_ftps = local_altitude_slew_schedule();
end

function value = local_signed_overshoot(signal, target)
initial = signal(1);
if target >= initial
    value = max(signal - target);
else
    value = max(target - signal);
end
value = max(0, value);
end

function idx = local_tail_window_idx(t, step_time_s)
tail_duration_s = max(10, 0.25 * (t(end) - t(1)));
tail_start_s = max(step_time_s, t(end) - tail_duration_s);
idx = t >= tail_start_s;
if ~any(idx)
    idx = true(size(t));
end
end

function value = local_p2p(signal)
if isempty(signal)
    value = NaN;
else
    value = max(signal) - min(signal);
end
end

function settling_time_s = local_settling_time(t, signal, target, tolerance, step_time_s)
post_idx = find(t >= step_time_s, 1, 'first');
if isempty(post_idx)
    settling_time_s = NaN;
    return;
end

err = abs(signal - target);
idx = find(err(post_idx:end) <= tolerance, 1, 'first');
if isempty(idx)
    settling_time_s = inf;
    return;
end

candidate = post_idx + idx - 1;
while candidate <= numel(err) && any(err(candidate:end) > tolerance)
    next_bad = find(err(candidate:end) > tolerance, 1, 'first');
    candidate = candidate + next_bad;
    idx = find(err(candidate:end) <= tolerance, 1, 'first');
    if isempty(idx)
        settling_time_s = inf;
        return;
    end
    candidate = candidate + idx - 1;
end

settling_time_s = t(candidate) - step_time_s;
end

function tf = local_has_signal(logs, name)
names = logs.getElementNames;
tf = any(strcmp(names, name));
end

function value = local_command_value(commands, field_name, default_value)
if isfield(commands, field_name)
    value = commands.(field_name);
else
    value = default_value;
end
end

function value = local_relative_command(initial_value, commands, relative_field, absolute_field)
if isfield(commands, relative_field)
    value = commands.(relative_field);
elseif isfield(commands, absolute_field)
    value = commands.(absolute_field) - initial_value;
else
    value = 0;
end
end

function value = local_relative_tas_command(initial_ktas, commands)
if isfield(commands, 'tas_kts')
    value = commands.tas_kts;
elseif isfield(commands, 'tas_abs_kts')
    value = commands.tas_abs_kts - initial_ktas;
else
    value = 0;
end
end

function schedule = local_altitude_slew_schedule()
if evalin('base', 'exist(''altitude_slew_schedule_ftps'', ''var'')')
    schedule = evalin('base', 'altitude_slew_schedule_ftps');
else
    schedule = gtm_mpc_default_altitude_slew_schedule();
end
schedule = double(schedule(:).');
end
