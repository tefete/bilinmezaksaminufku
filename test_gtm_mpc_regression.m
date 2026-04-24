function tests = test_gtm_mpc_regression
tests = functiontests(localfunctions);
end

function testSchedulerIsModelSafe(testCase)
setup;

calibration = gtm_mpc_control_calibration();

rt = sfroot;
chart = rt.find('-isa', 'Stateflow.EMChart', ...
    'Path', 'gtm_design/Input Generator/Subsystem1/scheduler');

testCase.verifyNotEmpty(chart);
chart = chart(1);

testCase.verifyEqual(chart.ChartUpdate, 'INHERITED');
testCase.verifyEqual(chart.SampleTime, '-1');
testCase.verifySubstring(chart.Script, 'gtm_mpc_scheduler_command');
testCase.verifyEqual(gtm_mpc_scheduler_thresholds(), ...
    calibration.scheduler_thresholds_kts);
testCase.verifyEqual(gtm_mpc_scheduler_command( ...
    calibration.scheduler_thresholds_kts(1) + 4), 2);
testCase.verifyEqual(gtm_mpc_scheduler_command( ...
    calibration.scheduler_thresholds_kts(2) + 1), 3);
end

function testScheduledAltitudeShapingArchitecture(testCase)
setup;
data = load('mpc_data.mat');
if isfield(data, 'altitude_slew_schedule_ftps')
    expectedSchedule = double(data.altitude_slew_schedule_ftps(:).');
else
    expectedSchedule = gtm_mpc_default_altitude_slew_schedule();
end
if isfield(data, 'speed_slew_rate_ktsps')
    expectedSpeedSlew = double(data.speed_slew_rate_ktsps);
else
    expectedSpeedSlew = gtm_mpc_default_speed_slew_rate_ktsps();
end
if isfield(data, 'phi_slew_rate_dps')
    expectedPhiSlew = double(data.phi_slew_rate_dps) * pi / 180;
else
    expectedPhiSlew = gtm_mpc_default_phi_slew_rate_dps() * pi / 180;
end

testCase.verifyTrue(localBlockExists( ...
    'gtm_design/Input Generator/Subsystem1/References_lon/idx'));
testCase.verifyTrue(localBlockExists( ...
    'gtm_design/Input Generator/Subsystem1/References_lon/AltitudeRateSelector'));
testCase.verifyTrue(localBlockExists( ...
    'gtm_design/Input Generator/Subsystem1/References_lon/SpeedRateLimiter'));
testCase.verifyTrue(localBlockExists( ...
    'gtm_design/Input Generator/Subsystem1/References_lat/PhiRateLimiter'));
testCase.verifyTrue(localBlockExists( ...
    'gtm_design/Input Generator/Subsystem1/eas_unused'));
testCase.verifyEqual(evalin('base', 'altitude_slew_schedule_ftps'), expectedSchedule);
testCase.verifyEqual(evalin('base', 'speed_slew_rate_ktsps'), expectedSpeedSlew, 'AbsTol', 1e-12);
testCase.verifyEqual(evalin('base', 'phi_slew_rate_dps'), expectedPhiSlew * 180 / pi, 'AbsTol', 1e-12);
testCase.verifyEqual(evalin('base', 'gtm_mpc_ref_tas_before_kts'), ...
    data.TD(data.base_idx).tas, 'AbsTol', 1e-12);
testCase.verifyEqual(evalin('base', 'gtm_mpc_ref_alpha_before_deg'), ...
    data.TD(data.base_idx).alpha_trim, 'AbsTol', 1e-12);
testCase.verifyEqual(evalin('base', 'gtm_mpc_ref_q_before_degps'), ...
    data.TD(data.base_idx).q_trim, 'AbsTol', 1e-12);
testCase.verifyEqual(evalin('base', 'gtm_mpc_ref_alt_before_ft'), ...
    data.TD(data.base_idx).altitude, 'AbsTol', 1e-12);
testCase.verifyEqual(localLineName( ...
    'gtm_design/Input Generator/Subsystem1/MPC_LON_Block', 1), 'lon_mv');
testCase.verifyEqual(localLineName( ...
    'gtm_design/Input Generator/Subsystem1/Demux1', 1), 'lon_mv(1)');
testCase.verifyEqual(localLineName( ...
    'gtm_design/Input Generator/Subsystem1/Demux1', 2), 'lon_mv(2)');
testCase.verifyEqual(localLineName( ...
    'gtm_design/Input Generator/Subsystem1/MPC_LAT_Block', 1), 'lat_mv');
testCase.verifyEqual(localLineName( ...
    'gtm_design/Input Generator/Subsystem1/Demux2', 1), 'lat_mv(1)');
testCase.verifyEqual(localLineName( ...
    'gtm_design/Input Generator/Subsystem1/Demux2', 2), 'lat_mv(2)');
testCase.verifyEqual(localOutportDataLogging( ...
    'gtm_design/Input Generator/Subsystem1/Demux1', 1), 'on');
testCase.verifyEqual(localOutportDataLogging( ...
    'gtm_design/Input Generator/Subsystem1/Demux1', 2), 'on');
testCase.verifyEqual(localOutportDataLogging( ...
    'gtm_design/Input Generator/Subsystem1/Demux2', 1), 'on');
testCase.verifyEqual(localOutportDataLogging( ...
    'gtm_design/Input Generator/Subsystem1/Demux2', 2), 'on');
testCase.verifyEqual(localOutportLoggingName( ...
    'gtm_design/Input Generator/Subsystem1/Demux1', 1), 'lon_mv(1)');
testCase.verifyEqual(localOutportLoggingName( ...
    'gtm_design/Input Generator/Subsystem1/Demux1', 2), 'lon_mv(2)');
testCase.verifyEqual(localOutportLoggingName( ...
    'gtm_design/Input Generator/Subsystem1/Demux2', 1), 'lat_mv(1)');
testCase.verifyEqual(localOutportLoggingName( ...
    'gtm_design/Input Generator/Subsystem1/Demux2', 2), 'lat_mv(2)');

testCase.verifyEqual(localEvaluateParam(get_param( ...
    'gtm_design/Input Generator/Subsystem1/References_lon/AltitudeRateLimiter_75kts', ...
    'RisingSlewLimit')), expectedSchedule(1), 'AbsTol', 1e-12);
testCase.verifyEqual(localEvaluateParam(get_param( ...
    'gtm_design/Input Generator/Subsystem1/References_lon/AltitudeRateLimiter', ...
    'RisingSlewLimit')), expectedSchedule(2), 'AbsTol', 1e-12);
testCase.verifyEqual(localEvaluateParam(get_param( ...
    'gtm_design/Input Generator/Subsystem1/References_lon/AltitudeRateLimiter_120kts', ...
    'RisingSlewLimit')), expectedSchedule(3), 'AbsTol', 1e-12);
testCase.verifyEqual(localEvaluateParam(get_param( ...
    'gtm_design/Input Generator/Subsystem1/References_lon/SpeedRateLimiter', ...
    'RisingSlewLimit')), expectedSpeedSlew, 'AbsTol', 1e-12);
testCase.verifyEqual(get_param( ...
    'gtm_design/Input Generator/Subsystem1/References_lon/SpeedRateLimiter', ...
    'InitialCondition'), 'gtm_mpc_ref_tas_before_kts');
testCase.verifyEqual(localEvaluateParam(get_param( ...
    'gtm_design/Input Generator/Subsystem1/References_lat/PhiRateLimiter', ...
    'RisingSlewLimit')), expectedPhiSlew, 'AbsTol', 1e-12);

testCase.verifyEqual(get_param( ...
    'gtm_design/Input Generator/Subsystem1/References_lon/r_tas', ...
    'Before'), 'gtm_mpc_ref_tas_before_kts');
testCase.verifyEqual(get_param( ...
    'gtm_design/Input Generator/Subsystem1/References_lon/r_tas', ...
    'After'), 'gtm_mpc_ref_tas_after_kts');
testCase.verifyEqual(get_param( ...
    'gtm_design/Input Generator/Subsystem1/References_lon/r_alpha', ...
    'Before'), 'gtm_mpc_ref_alpha_before_deg');
testCase.verifyEqual(get_param( ...
    'gtm_design/Input Generator/Subsystem1/References_lon/r_alpha', ...
    'After'), 'gtm_mpc_ref_alpha_after_deg');
testCase.verifyEqual(get_param( ...
    'gtm_design/Input Generator/Subsystem1/References_lon/r_q', ...
    'Before'), 'gtm_mpc_ref_q_before_degps');
testCase.verifyEqual(get_param( ...
    'gtm_design/Input Generator/Subsystem1/References_lon/r_q', ...
    'After'), 'gtm_mpc_ref_q_after_degps');
testCase.verifyEqual(get_param( ...
    'gtm_design/Input Generator/Subsystem1/References_lon/r_alt', ...
    'Before'), 'gtm_mpc_ref_alt_before_ft');
testCase.verifyEqual(get_param( ...
    'gtm_design/Input Generator/Subsystem1/References_lon/r_alt', ...
    'After'), 'gtm_mpc_ref_alt_after_ft');
testCase.verifyEqual(get_param( ...
    'gtm_design/Input Generator/Subsystem1/References_lon/r_theta', ...
    'Before'), 'gtm_mpc_ref_theta_before_deg');
testCase.verifyEqual(get_param( ...
    'gtm_design/Input Generator/Subsystem1/References_lon/r_theta', ...
    'After'), 'gtm_mpc_ref_theta_after_deg');
testCase.verifyEqual(get_param( ...
    'gtm_design/Input Generator/Subsystem1/References_lat/r_beta', ...
    'Before'), 'gtm_mpc_ref_beta_before_rad');
testCase.verifyEqual(get_param( ...
    'gtm_design/Input Generator/Subsystem1/References_lat/r_p', ...
    'After'), 'gtm_mpc_ref_p_after_radps');
testCase.verifyEqual(get_param( ...
    'gtm_design/Input Generator/Subsystem1/References_lat/r_r', ...
    'After'), 'gtm_mpc_ref_r_after_radps');
testCase.verifyEqual(get_param( ...
    'gtm_design/Input Generator/Subsystem1/References_lat/r_phi', ...
    'After'), 'gtm_mpc_ref_phi_after_rad');
testCase.verifyEqual(get_param( ...
    'gtm_design/Input Generator/Subsystem1/References_claude/r_tas', ...
    'Before'), 'gtm_mpc_legacy_ref_tas_before_kts');
testCase.verifyEqual(get_param( ...
    'gtm_design/Input Generator/Subsystem1/References_claude/r_alt', ...
    'After'), 'gtm_mpc_legacy_ref_alt_after_ft');
testCase.verifyEqual(get_param( ...
    'gtm_design/Input Generator/Subsystem1/References_lon/Gain', ...
    'Gain'), 'gtm_mpc_kts_to_ftps');
testCase.verifyEqual(get_param( ...
    'gtm_design/Input Generator/Subsystem1/References_lon/Gain1', ...
    'Gain'), 'gtm_mpc_deg_to_rad');
testCase.verifyEqual(get_param( ...
    'gtm_design/Input Generator/Subsystem1/References_lon/Gain2', ...
    'Gain'), 'gtm_mpc_deg_to_rad');
testCase.verifyEqual(get_param( ...
    'gtm_design/Input Generator/Subsystem1/Sensors/Gain', ...
    'Gain'), 'gtm_mpc_kts_to_ftps');
testCase.verifyEqual(get_param( ...
    'gtm_design/Input Generator/Subsystem1/Sensors/Gain1', ...
    'Gain'), 'gtm_mpc_deg_to_rad');
end

function testNominalAltitudeTrackingOffline(testCase)
data = load('mpc_data.mat');
Ts = data.Ts_mpc;
N = round(60 / Ts);

r = zeros(N, 5);
r(:, 5) = 50;

[y, ~, u] = sim(data.MPC_LON{2}, N, r);

testCase.verifyGreaterThan(y(end, 5), 45);
testCase.verifyLessThan(max(abs(y(:, 1) / 1.6878)), 2.0);
testCase.verifyLessThan(max(abs(u(:, 1))), 5.0);
testCase.verifyLessThan(max(abs(u(:, 2))), 35.0);
end

function testLongitudinalStepTrackingOffline(testCase)
report = gtm_mpc_longitudinal_step_tracking_analysis(2, false);

testCase.verifyEqual(numel(report.cases), 4);
for i = 1:numel(report.cases)
    metrics = report.cases(i).metrics;
    acceptance = report.cases(i).acceptance;
    if report.cases(i).tracks_reference
        testCase.verifyLessThan(metrics.final_error_abs, ...
            acceptance.final_error_abs);
    else
        testCase.verifyTrue(isfinite(metrics.final_error_abs));
    end
    testCase.verifyLessThan(metrics.peak_abs_elevator_deg, ...
        acceptance.peak_abs_elevator_deg);
    testCase.verifyLessThan(metrics.peak_abs_throttle_pct, ...
        acceptance.peak_abs_throttle_pct);
end
end

function testNominalTrimHoldNonlinear(testCase)
result = gtm_mpc_trim_hold_check(2, 40);

testCase.verifyLessThan(result.peak_ktas_dev_kts, 0.20);
testCase.verifyLessThan(result.peak_alpha_dev_deg, 0.60);
testCase.verifyLessThan(result.peak_theta_dev_deg, 0.80);
testCase.verifyLessThan(result.peak_altitude_dev_ft, 0.80);
testCase.verifyLessThan(result.final_altitude_error_ft, 0.50);
end

function testNominalTrimHoldLongDurationLateralQuietness(testCase)
result = gtm_mpc_trim_hold_check(2, 60);

testCase.verifyLessThan(result.tail_ktas_p2p_kts, 0.05);
testCase.verifyLessThan(result.tail_alpha_p2p_deg, 0.30);
testCase.verifyLessThan(result.tail_phi_p2p_deg, 0.30);
testCase.verifyLessThan(result.tail_beta_p2p_deg, 0.30);
testCase.verifyLessThan(result.tail_p_p2p_deg_s, 4.0);
testCase.verifyLessThan(result.tail_q_p2p_deg_s, 4.0);
testCase.verifyLessThan(result.tail_r_p2p_deg_s, 4.0);
if ~isnan(result.tail_lat_mv1_p2p_deg)
    testCase.verifyLessThan(result.tail_lat_mv1_p2p_deg, 1.25);
end
if ~isnan(result.tail_lat_mv2_p2p_deg)
    testCase.verifyLessThan(result.tail_lat_mv2_p2p_deg, 1.50);
end
end

function testHighSpeedAltitudeStepNonlinear(testCase)
result = gtm_mpc_run_step_case(3, struct('altitude_ft', 50), 40, 5);
metrics = result.metrics;

testCase.verifyLessThan(metrics.final_alt_error_ft, 2.0);
testCase.verifyLessThan(metrics.alt_settling_time_s, 35.0);
testCase.verifyLessThan(metrics.max_alt_overshoot_ft, 6.0);
testCase.verifyLessThan(metrics.peak_theta_delta_deg, 6.0);
testCase.verifyLessThan(metrics.peak_ktas_dev_kts, 4.05);
end

function testNominalBankAngleStepNonlinear(testCase)
result = gtm_mpc_run_step_case(2, struct('phi_deg', 15), 25, 5);
metrics = result.metrics;

testCase.verifyLessThan(metrics.final_phi_error_deg, 1.0);
testCase.verifyLessThan(metrics.phi_settling_time_s, 12.0);
testCase.verifyLessThan(metrics.max_phi_overshoot_deg, 7.0);
testCase.verifyLessThan(metrics.peak_beta_dev_deg, 5.0);
end

function tf = localBlockExists(path)
try
    get_param(path, 'Handle');
    tf = true;
catch
    tf = false;
end
end

function name = localLineName(blockPath, outportIdx)
lineHandle = localLineHandle(blockPath, outportIdx);
name = get_param(lineHandle, 'Name');
end

function value = localOutportDataLogging(blockPath, outportIdx)
portHandle = localOutportHandle(blockPath, outportIdx);
value = get_param(portHandle, 'DataLogging');
end

function value = localOutportLoggingName(blockPath, outportIdx)
portHandle = localOutportHandle(blockPath, outportIdx);
value = get_param(portHandle, 'DataLoggingName');
end

function lineHandle = localLineHandle(blockPath, outportIdx)
portHandle = localOutportHandle(blockPath, outportIdx);
lineHandle = get_param(portHandle, 'Line');
if isequal(lineHandle, -1)
    error('Expected a connected outport at %s[%d].', blockPath, outportIdx);
end
end

function portHandle = localOutportHandle(blockPath, outportIdx)
ports = get_param(blockPath, 'PortHandles');
if numel(ports.Outport) < outportIdx
    error('Expected outport %d at %s.', outportIdx, blockPath);
end
portHandle = ports.Outport(outportIdx);
end

function value = localEvaluateParam(expr)
value = evalin('base', expr);
end
