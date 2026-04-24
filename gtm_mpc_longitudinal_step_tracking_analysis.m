function report = gtm_mpc_longitudinal_step_tracking_analysis(idx, makePlots, mpcDataFile)
%GTM_MPC_LONGITUDINAL_STEP_TRACKING_ANALYSIS Analyze lon MPC output tracking.
%
% Runs offline MPC-object step tracking for TAS, alpha, q, and altitude.
% The report includes output tracking metrics and elevator/throttle effort.
%
% Example:
%   report = gtm_mpc_longitudinal_step_tracking_analysis(2, true);

if nargin < 1 || isempty(idx)
    idx = 2;
end
if nargin < 2 || isempty(makePlots)
    makePlots = true;
end
if nargin < 3 || isempty(mpcDataFile)
    mpcDataFile = 'mpc_data.mat';
end

if ischar(makePlots) || isstring(makePlots)
    makePlots = ~ismember(lower(string(makePlots)), ["false", "off", "noplot"]);
end

data = load(mpcDataFile);
if idx < 1 || idx > numel(data.MPC_LON) || idx ~= round(idx)
    error('idx must be an integer in 1:%d.', numel(data.MPC_LON));
end

Ts = data.Ts_mpc;
N = round(60 / Ts);
caseDefs = local_case_definitions();
cases = repmat(local_case_template(), 1, numel(caseDefs));

fprintf('\n=== Longitudinal MPC step tracking analysis: idx %d ===\n', idx);
fprintf(['case             output      ref       final     error    settle   ' ...
    'peakElev  peakThr\n']);

for i = 1:numel(caseDefs)
    def = caseDefs(i);
    r = zeros(N, 5);
    r(:, def.channel) = def.amplitude_model;

    [y, t, u] = sim(data.MPC_LON{idx}, N, r);

    output = y(:, def.channel) * def.model_to_display;
    reference = r(:, def.channel) * def.model_to_display;
    elevator = u(:, 1);
    throttle = u(:, 2);

    metrics = struct();
    metrics.final_output = output(end);
    metrics.final_reference = reference(end);
    metrics.final_error_abs = abs(output(end) - reference(end));
    metrics.settling_time_s = local_settling_time(t, output, reference(end), ...
        def.settling_tolerance);
    metrics.max_overshoot = local_signed_overshoot(output, reference(end));
    metrics.peak_abs_output = max(abs(output));
    metrics.peak_abs_elevator_deg = max(abs(elevator));
    metrics.peak_abs_throttle_pct = max(abs(throttle));
    metrics.final_elevator_deg = elevator(end);
    metrics.final_throttle_pct = throttle(end);

    caseResult = local_case_template();
    caseResult.id = def.id;
    caseResult.output_name = def.output_name;
    caseResult.units = def.units;
    caseResult.channel = def.channel;
    caseResult.tracks_reference = def.tracks_reference;
    caseResult.reference = reference(end);
    caseResult.t = t;
    caseResult.y = y;
    caseResult.u = u;
    caseResult.metrics = metrics;
    caseResult.acceptance = struct( ...
        'final_error_abs', def.final_error_tolerance, ...
        'peak_abs_elevator_deg', 30, ...
        'peak_abs_throttle_pct', 100);
    cases(i) = caseResult;

    fprintf('%-16s %-8s %8.3f %9.3f %8.3f %8.2f %9.3f %8.3f\n', ...
        def.id, def.output_name, reference(end), output(end), ...
        metrics.final_error_abs, metrics.settling_time_s, ...
        metrics.peak_abs_elevator_deg, metrics.peak_abs_throttle_pct);

    if makePlots
        local_plot_case(def, t, output, reference, elevator, throttle);
    end
end

report = struct();
report.idx = idx;
report.trim_eas_kts = data.TD(idx).eas;
report.trim_tas_kts = data.TD(idx).tas;
report.sample_time_s = Ts;
report.stop_time_s = N * Ts;
report.cases = cases;

end

function defs = local_case_definitions()
defs = [ ...
    local_case_def('tas_plus_5', 'TAS', 'kts', 1, 5 * 1.6878, 1 / 1.6878, 0.5, 0.5, true), ...
    local_case_def('alpha_plus_1', 'alpha', 'deg', 2, pi / 180, 180 / pi, 0.2, 0.25, false), ...
    local_case_def('q_plus_2', 'q', 'deg/s', 3, 2 * pi / 180, 180 / pi, 0.3, 0.5, false), ...
    local_case_def('altitude_plus_25', 'altitude', 'ft', 5, 25, 1, 2.0, 2.0, true)];
end

function def = local_case_def(id, output_name, units, channel, amplitude_model, ...
    model_to_display, final_error_tolerance, settling_tolerance, tracks_reference)
def = struct();
def.id = id;
def.output_name = output_name;
def.units = units;
def.channel = channel;
def.amplitude_model = amplitude_model;
def.model_to_display = model_to_display;
def.final_error_tolerance = final_error_tolerance;
def.settling_tolerance = settling_tolerance;
def.tracks_reference = tracks_reference;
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

function settling_time_s = local_settling_time(t, signal, target, tolerance)
err = abs(signal - target);
idx = find(err <= tolerance, 1, 'first');
if isempty(idx)
    settling_time_s = inf;
    return;
end

candidate = idx;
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

settling_time_s = t(candidate);
end

function local_plot_case(def, t, output, reference, elevator, throttle)
figure('Name', ['Longitudinal step tracking - ' def.id], 'NumberTitle', 'off');

subplot(2, 1, 1);
plot(t, output, 'b', t, reference, 'r--', 'LineWidth', 1.2);
grid on;
ylabel([def.output_name ' [' def.units ']']);
legend('Output', 'Reference');
title(['MPC output tracking: ' def.output_name]);

subplot(2, 1, 2);
plot(t, elevator, 'b', t, throttle, 'r', 'LineWidth', 1.2);
grid on;
ylabel('Control [deg / %]');
xlabel('Time [s]');
legend('Elevator', 'Throttle');
end

function result = local_case_template()
result = struct( ...
    'id', "", ...
    'output_name', "", ...
    'units', "", ...
    'channel', NaN, ...
    'tracks_reference', false, ...
    'reference', NaN, ...
    't', [], ...
    'y', [], ...
    'u', [], ...
    'metrics', struct(), ...
    'acceptance', struct());
end
