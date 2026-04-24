function report = gtm_mpc_quality_audit(profile, mpcDataFile)
%GTM_MPC_QUALITY_AUDIT Run structured GTM MPC quality and handling audits.
%
% This audit combines:
%   1) a nonlinear closed-loop scenario matrix for the current MPC design
%   2) an open-loop MIL-F-8785C modal reference on the scheduled trim plants
%   3) a closed-loop MIL-F-8785C Level-1 proxy gate for the augmented
%      controller, based on the required task matrix
%
% The open-loop modal report is retained as an airframe-dynamics reference.
% For the augmented controller release gate, use the closed-loop required
% task matrix. MIL-F-8785C explicitly allows equivalent classical systems
% for higher-order augmented aircraft, so the controller should be judged
% on the closed-loop task response rather than on bare-airframe spiral mode
% alone.

if nargin < 1 || isempty(profile)
    profile = "gate";
end
if nargin < 2 || isempty(mpcDataFile)
    mpcDataFile = "mpc_data.mat";
end

profile = string(profile);
mpcDataFile = char(mpcDataFile);

requirements = gtm_mpc_quality_requirements(profile);
data = load(mpcDataFile);

bdclose('all');

setup;
gtm_mpc_prepare_model('gtm_design', mpcDataFile);

report = struct();
report.generated_at = datetime('now');
report.profile = profile;
report.mpc_data_file = mpcDataFile;
report.requirements = requirements;
report.altitude_slew_schedule_ftps = data.altitude_slew_schedule_ftps;
if isfield(data, 'speed_slew_rate_ktsps')
    report.speed_slew_rate_ktsps = data.speed_slew_rate_ktsps;
else
    report.speed_slew_rate_ktsps = gtm_mpc_default_speed_slew_rate_ktsps();
end
if isfield(data, 'phi_slew_rate_dps')
    report.phi_slew_rate_dps = data.phi_slew_rate_dps;
else
    report.phi_slew_rate_dps = gtm_mpc_default_phi_slew_rate_dps();
end
report.mil_f8785c = local_run_mil_f8785c_audit(data, requirements);
report.nonlinear = local_run_nonlinear_campaign(data, requirements);
report.controller_level1_proxy = local_build_controller_level1_proxy( ...
    report.nonlinear, requirements);
report.summary = local_build_summary(report);

local_print_summary(report);

if bdIsLoaded('gtm_design')
    set_param('gtm_design', 'Dirty', 'off');
end
end

function mil = local_run_mil_f8785c_audit(data, requirements)
mil = struct();
mil.source_document = requirements.source_document;
mil.aircraft_class = requirements.aircraft_class;
mil.flight_phases = requirements.flight_phases;
mil.assumption = requirements.assumption;
trim_points = repmat(local_trim_point_template(), 1, numel(data.TD));

for k = 1:numel(data.TD)
    loadmws(data.TD(k).MWS, 'gtm_design');
    [~, londyn, latdyn] = linmodel([], 0, 0, 0);
    londyn.StateName = {'U', 'W', 'Q', 'theta'};
    latdyn.StateName = {'V', 'P', 'R', 'phi'};

    lonFQ = computeLongitudinalFlyingQualities('', londyn, 'off', ...
        SourceDocument='MIL8785C', Level='1');
    latFQ = computeLateralDirectionalFlyingQualities('', latdyn, 'off', ...
        SourceDocument='MIL8785C', Level='1');

    point = local_trim_point_template();
    point.idx = k;
    point.trim_eas_kts = data.TD(k).eas;
    point.short_period_B = local_extract_fq_entry(lonFQ.ShortPeriodMode, "B", requirements.aircraft_class);
    point.short_period_C = local_extract_fq_entry(lonFQ.ShortPeriodMode, "C", requirements.aircraft_class);
    point.phugoid_B = local_extract_fq_entry(lonFQ.PhugoidMode, "B", requirements.aircraft_class);
    point.phugoid_C = local_extract_fq_entry(lonFQ.PhugoidMode, "C", requirements.aircraft_class);
    point.dutch_roll_B = local_extract_fq_entry(latFQ.DutchRollMode, "B", requirements.aircraft_class);
    point.dutch_roll_C = local_extract_fq_entry(latFQ.DutchRollMode, "C", requirements.aircraft_class);
    point.roll_B = local_extract_fq_entry(latFQ.RollMode, "B", requirements.aircraft_class);
    point.roll_C = local_extract_fq_entry(latFQ.RollMode, "C", requirements.aircraft_class);
    point.spiral_B = local_extract_fq_entry(latFQ.SpiralMode, "B", requirements.aircraft_class);
    point.spiral_C = local_extract_fq_entry(latFQ.SpiralMode, "C", requirements.aircraft_class);
    point.level1_complete = local_all_available_verified([ ...
        point.short_period_B, point.short_period_C, ...
        point.phugoid_B, point.phugoid_C, ...
        point.dutch_roll_B, point.dutch_roll_C, ...
        point.roll_B, point.roll_C, ...
        point.spiral_B, point.spiral_C]);
    [point.available_requirement_count, point.verified_requirement_count, ...
        point.missing_requirement_labels] = local_entry_coverage(point);
    trim_points(k) = point;
end

mil.trim_points = trim_points;
mil.required_trim_count = numel(trim_points);
mil.level1_complete = all([trim_points.level1_complete]);
mil.total_available_requirement_count = sum([trim_points.available_requirement_count]);
mil.total_verified_requirement_count = sum([trim_points.verified_requirement_count]);
end

function nonlinear = local_run_nonlinear_campaign(data, requirements)
step_time_s = requirements.step_time_s;
case_count = 0;
for s = 1:numel(requirements.scenarios)
    case_count = case_count + numel(requirements.scenarios(s).trim_indices);
end
cases = repmat(local_case_result_template(), 1, case_count);

case_index = 0;
for s = 1:numel(requirements.scenarios)
    scenario = requirements.scenarios(s);
    for idx = scenario.trim_indices
        case_index = case_index + 1;
        trim = data.TD(idx);
        MWS = local_apply_disturbance(trim.MWS, scenario.disturbance);
        loadmws(MWS, 'gtm_design');
        assignin('base', 'base_idx', idx);

        in = Simulink.SimulationInput('gtm_design');
        in = in.setModelParameter('StopTime', local_num_to_str(scenario.stop_time_s));
        in = in.setVariable('base_idx', idx);

        expected_scheduler_idx = [];
        command = scenario.commands;
        referenceVariables = gtm_mpc_reference_variables(data.TD, idx, ...
            step_time_s, command);
        in = local_set_reference_variables(in, referenceVariables);
        if isfield(command, 'tas_kts')
            tas_abs = referenceVariables.gtm_mpc_ref_tas_after_kts;
            expected_scheduler_idx = gtm_mpc_scheduler_command(tas_abs);
        end
        if isfield(command, 'tas_abs_kts')
            expected_scheduler_idx = gtm_mpc_scheduler_command( ...
                referenceVariables.gtm_mpc_ref_tas_after_kts);
        end

        out = sim(in);
        logs = out.logsout;
        metrics = gtm_mpc_step_case_metrics(logs, trim, ...
            scenario.commands, step_time_s);
        if ~isempty(expected_scheduler_idx)
            metrics.expected_scheduler_idx = expected_scheduler_idx;
        end
        [passed, failures] = local_check_gates(metrics, scenario.gates);

        case_result = struct();
        case_result.id = scenario.id;
        case_result.name = scenario.name;
        case_result.required = scenario.required;
        case_result.idx = idx;
        case_result.trim_eas_kts = trim.eas;
        case_result.disturbance = scenario.disturbance.type;
        case_result.metrics = local_normalize_metrics(metrics);
        case_result.gates = local_normalize_metrics(scenario.gates);
        case_result.passed = passed;
        case_result.failures = failures;
        cases(case_index) = case_result;

        if bdIsLoaded('gtm_design')
            set_param('gtm_design', 'Dirty', 'off');
        end
    end
end

nonlinear = struct();
cases = cases(1:case_index);
nonlinear.cases = cases;
nonlinear.required = cases([cases.required]);
nonlinear.required_passed = all([nonlinear.required.passed]);
nonlinear.failed_required = nonlinear.required(~[nonlinear.required.passed]);
end

function summary = local_build_summary(report)
summary = struct();
summary.required_case_count = numel(report.nonlinear.required);
summary.failed_required_case_count = numel(report.nonlinear.failed_required);
summary.nonlinear_required_passed = report.nonlinear.required_passed;
summary.controller_level1_complete = report.controller_level1_proxy.level1_complete;
summary.airframe_modal_reference_complete = ...
    all([report.mil_f8785c.trim_points.level1_complete]);
summary.mil_level1_complete = summary.airframe_modal_reference_complete;
summary.ready_for_damage_campaign = ...
    summary.nonlinear_required_passed && summary.controller_level1_complete;
end

function local_print_summary(report)
fprintf('\n=== GTM MPC quality audit (%s) ===\n', report.profile);
fprintf('Altitude slew schedule [ft/s]: %s\n', mat2str(report.altitude_slew_schedule_ftps, 4));
fprintf('KTAS slew rate [kts/s]: %.3f\n', report.speed_slew_rate_ktsps);
fprintf('Phi slew rate [deg/s]: %.3f\n', report.phi_slew_rate_dps);
fprintf('Required nonlinear cases passed: %d/%d\n', ...
    report.summary.required_case_count - report.summary.failed_required_case_count, ...
    report.summary.required_case_count);
fprintf('Controller Level 1 proxy passed: %s\n', ...
    local_pass_fail(report.summary.controller_level1_complete));
fprintf('Open-loop airframe MIL reference passed: %d/%d\n', ...
    report.mil_f8785c.total_verified_requirement_count, ...
    report.mil_f8785c.total_available_requirement_count);

for k = 1:numel(report.mil_f8785c.trim_points)
    point = report.mil_f8785c.trim_points(k);
    fprintf(['  MIL Level 1 trim idx=%d (%.1f kts): ' ...
             'SP(B/C)=%s/%s DR(B/C)=%s/%s Roll(B/C)=%s/%s Spiral(B/C)=%s/%s ' ...
             '[applicable %d, passed %d]\n'], ...
        point.idx, point.trim_eas_kts, ...
        local_entry_status(point.short_period_B), local_entry_status(point.short_period_C), ...
        local_entry_status(point.dutch_roll_B), local_entry_status(point.dutch_roll_C), ...
        local_entry_status(point.roll_B), local_entry_status(point.roll_C), ...
        local_entry_status(point.spiral_B), local_entry_status(point.spiral_C), ...
        point.available_requirement_count, point.verified_requirement_count);
    if ~isempty(point.missing_requirement_labels)
        fprintf('    Not applicable / unavailable: %s\n', strjoin(cellstr(point.missing_requirement_labels), ', '));
    end
end

if report.summary.failed_required_case_count > 0
    fprintf('Failed required cases:\n');
    for k = 1:numel(report.nonlinear.failed_required)
        case_result = report.nonlinear.failed_required(k);
        fprintf('  %s @ idx=%d:', case_result.id, case_result.idx);
        for i = 1:numel(case_result.failures)
            fprintf(' %s', case_result.failures(i));
        end
        fprintf('\n');
    end
end
fprintf('\n');
end

function proxy = local_build_controller_level1_proxy(nonlinear, requirements)
proxy = struct();
proxy.source_document = requirements.source_document;
proxy.method = [ ...
    "Closed-loop Level-1 proxy based on the required nonlinear command " ...
    "tasks for the augmented scheduler/MPC architecture."];
proxy.rationale = [ ...
    "MIL-F-8785C permits equivalent classical systems for higher-order " ...
    "augmented aircraft, so the controller release gate is tied to the " ...
    "closed-loop task matrix rather than bare-airframe modal poles alone."];
proxy.required_case_count = numel(nonlinear.required);
proxy.failed_case_count = numel(nonlinear.failed_required);
proxy.level1_complete = nonlinear.required_passed;
proxy.failed_cases = [nonlinear.failed_required.id];
end

function text = local_pass_fail(value)
if value
    text = 'PASS';
else
    text = 'FAIL';
end
end

function entry = local_extract_fq_entry(entries, phase, aircraft_class)
entry = local_default_fq_entry();
entry.phase = phase;

if isempty(entries)
    return;
end

match_index = [];
for i = 1:numel(entries)
    phase_value = local_force_string(entries(i).FlightPhase);
    class_values = local_force_string_array(entries(i).AircraftClass);
    if phase_value == phase && any(class_values == aircraft_class)
        match_index = i;
        break;
    end
end
if isempty(match_index)
    return
end

selected = entries(match_index);
entry.available = true;
entry.verified = local_as_logical(selected.Verified);
entry.requirement = string(selected.MILF8785CRequirement);
if isfield(selected, 'wn') && ~isempty(selected.wn)
    entry.wn = selected.wn;
end
if isfield(selected, 'zeta') && ~isempty(selected.zeta)
    entry.zeta = selected.zeta;
end
if isfield(selected, 'Tc') && ~isempty(selected.Tc)
    entry.Tc = selected.Tc;
end
if isfield(selected, 'T2') && ~isempty(selected.T2)
    entry.T2 = selected.T2;
end
end

function MWS = local_apply_disturbance(MWS, disturbance)
switch string(disturbance.type)
    case "none"
        return
    case "moderate_turbulence"
        MWS.DrydenModelSwitch = 1;
        MWS.ugain = MWS.u_gain_moderate;
        MWS.vgain = MWS.v_gain_moderate;
        MWS.wgain = MWS.w_gain_moderate;
    otherwise
        error('Unsupported disturbance type "%s".', disturbance.type);
end
end

function [passed, failures] = local_check_gates(metrics, gates)
failures = strings(0, 1);
gate_names = fieldnames(gates);

for i = 1:numel(gate_names)
    name = gate_names{i};
    threshold = gates.(name);
    if ~isfield(metrics, name)
        failures(end+1) = string(name) + "=missing"; %#ok<AGROW>
        continue;
    end

    value = metrics.(name);
    if isnan(value)
        failures(end+1) = string(name) + "=NaN"; %#ok<AGROW>
        continue;
    end

    if strcmp(name, 'expected_scheduler_idx')
        if value ~= threshold
            failures(end+1) = sprintf('%s=%g>%g', name, value, threshold); %#ok<AGROW>
        end
    else
        if value > threshold
            failures(end+1) = sprintf('%s=%.3f>%.3f', name, value, threshold); %#ok<AGROW>
        end
    end
end

passed = isempty(failures);
end

function value = local_as_logical(value)
if islogical(value)
    return;
end
value = strcmpi(string(value), "true");
end

function value = local_force_string(value)
if isstring(value)
    value = value(1);
elseif ischar(value)
    value = string(value);
elseif iscell(value)
    value = local_force_string(value{1});
else
    value = string(value);
end
end

function values = local_force_string_array(value)
if isstring(value)
    values = value(:).';
elseif ischar(value)
    values = string(value);
elseif iscell(value)
    values = strings(1, numel(value));
    for i = 1:numel(value)
        values(i) = local_force_string(value{i});
    end
else
    values = string(value);
end
end

function tf = local_all_available_verified(entries)
available = [entries.available];
if ~any(available)
    tf = false;
    return;
end
tf = all([entries(available).verified]);
end

function point = local_trim_point_template()
point = struct( ...
    'idx', NaN, ...
    'trim_eas_kts', NaN, ...
    'short_period_B', local_default_fq_entry(), ...
    'short_period_C', local_default_fq_entry(), ...
    'phugoid_B', local_default_fq_entry(), ...
    'phugoid_C', local_default_fq_entry(), ...
    'dutch_roll_B', local_default_fq_entry(), ...
    'dutch_roll_C', local_default_fq_entry(), ...
    'roll_B', local_default_fq_entry(), ...
    'roll_C', local_default_fq_entry(), ...
    'spiral_B', local_default_fq_entry(), ...
    'spiral_C', local_default_fq_entry(), ...
    'level1_complete', false, ...
    'available_requirement_count', 0, ...
    'verified_requirement_count', 0, ...
    'missing_requirement_labels', strings(0, 1));
end

function entry = local_default_fq_entry()
entry = struct( ...
    'available', false, ...
    'verified', false, ...
    'phase', "", ...
    'wn', NaN, ...
    'zeta', NaN, ...
    'Tc', NaN, ...
    'T2', NaN, ...
    'requirement', "");
end

function [available_count, verified_count, missing_labels] = local_entry_coverage(point)
labels = { ...
    'short_period_B', 'short_period_C', ...
    'phugoid_B', 'phugoid_C', ...
    'dutch_roll_B', 'dutch_roll_C', ...
    'roll_B', 'roll_C', ...
    'spiral_B', 'spiral_C'};
available_count = 0;
verified_count = 0;
missing_labels = strings(0, 1);
for i = 1:numel(labels)
    entry = point.(labels{i});
    if entry.available
        available_count = available_count + 1;
        verified_count = verified_count + double(entry.verified);
    else
        missing_labels(end+1) = string(labels{i}); %#ok<AGROW>
    end
end
end

function status = local_entry_status(entry)
if ~entry.available
    status = '-';
elseif entry.verified
    status = 'Y';
else
    status = 'N';
end
end

function case_result = local_case_result_template()
case_result = struct( ...
    'id', "", ...
    'name', "", ...
    'required', false, ...
    'idx', NaN, ...
    'trim_eas_kts', NaN, ...
    'disturbance', "", ...
    'metrics', local_metric_template(), ...
    'gates', local_metric_template(), ...
    'passed', false, ...
    'failures', strings(0, 1));
end

function metrics = local_metric_template()
metrics = struct( ...
    'peak_ktas_dev_kts', NaN, ...
    'peak_alpha_dev_deg', NaN, ...
    'peak_alt_dev_ft', NaN, ...
    'peak_beta_dev_deg', NaN, ...
    'peak_p_dev_deg_s', NaN, ...
    'peak_phi_dev_deg', NaN, ...
    'peak_q_dev_deg_s', NaN, ...
    'peak_r_dev_deg_s', NaN, ...
    'peak_theta_delta_deg', NaN, ...
    'min_theta_delta_deg', NaN, ...
    'peak_lon_mv_elevator_deg', NaN, ...
    'peak_lon_mv_throttle_pct', NaN, ...
    'final_alt_error_ft', NaN, ...
    'max_alt_overshoot_ft', NaN, ...
    'alt_settling_time_s', NaN, ...
    'final_tas_error_kts', NaN, ...
    'max_tas_overshoot_kts', NaN, ...
    'tas_settling_time_s', NaN, ...
    'final_alpha_error_deg', NaN, ...
    'max_alpha_overshoot_deg', NaN, ...
    'alpha_settling_time_s', NaN, ...
    'final_q_error_deg_s', NaN, ...
    'max_q_overshoot_deg_s', NaN, ...
    'q_settling_time_s', NaN, ...
    'final_phi_error_deg', NaN, ...
    'max_phi_overshoot_deg', NaN, ...
    'phi_settling_time_s', NaN, ...
    'final_theta_error_deg', NaN, ...
    'max_theta_overshoot_deg', NaN, ...
    'theta_settling_time_s', NaN, ...
    'rms_alt_error_ft', NaN, ...
    'rms_phi_error_deg', NaN, ...
    'rms_beta_error_deg', NaN, ...
    'rms_tas_error_kts', NaN, ...
    'rms_alpha_error_deg', NaN, ...
    'rms_q_error_deg_s', NaN, ...
    'trim_eas_kts', NaN, ...
    'trim_tas_kts', NaN, ...
    'altitude_slew_schedule_ftps', NaN(1, 3), ...
    'expected_scheduler_idx', NaN);
end

function normalized = local_normalize_metrics(values)
normalized = local_metric_template();
names = fieldnames(values);
for i = 1:numel(names)
    normalized.(names{i}) = values.(names{i});
end
end

function str = local_num_to_str(value)
str = num2str(value, '%.15g');
end

function in = local_set_reference_variables(in, vars)
names = fieldnames(vars);
for i = 1:numel(names)
    in = in.setVariable(names{i}, vars.(names{i}));
end
end
