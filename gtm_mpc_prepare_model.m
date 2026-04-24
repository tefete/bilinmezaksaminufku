function [loaded, data] = gtm_mpc_prepare_model(model, mpcDataFile)
%GTM_MPC_PREPARE_MODEL Load scheduled MPC data and patch model MPC blocks.
%
% This helper keeps the Simulink model runnable after MPC blocks are added
% to Input Generator/Subsystem1. It loads the saved controller objects into
% the base workspace, defines the sample-time variable expected by the
% Multiple MPC Controllers blocks, normalizes their x0 settings, and
% restores the scheduler chart to a stateless configuration that survives
% setup/trimming compiles.

if nargin < 1 || isempty(model)
    model = 'gtm_design';
end
if nargin < 2 || isempty(mpcDataFile)
    mpcDataFile = 'mpc_data.mat';
end

loaded = false;
data = struct();

if ~bdIsLoaded(model)
    load_system(model);
end

if exist(mpcDataFile, 'file') ~= 2
    return;
end

data = load(mpcDataFile);
required = {'MPC_LON', 'MPC_LAT', 'TD', 'eas_sched', 'base_idx', 'Ts_mpc'};
missing = required(~isfield(data, required));
if ~isempty(missing)
    error('Missing required variable(s) in %s: %s', ...
        mpcDataFile, strjoin(missing, ', '));
end

if isfield(data, 'altitude_slew_schedule_ftps')
    altitude_slew_schedule_ftps = local_validate_altitude_slew_schedule( ...
        data.altitude_slew_schedule_ftps, mpcDataFile);
else
    altitude_slew_schedule_ftps = gtm_mpc_default_altitude_slew_schedule();
    data.altitude_slew_schedule_ftps = altitude_slew_schedule_ftps;
end
if isfield(data, 'speed_slew_rate_ktsps')
    speed_slew_rate_ktsps = local_validate_positive_scalar( ...
        data.speed_slew_rate_ktsps, 'speed_slew_rate_ktsps', mpcDataFile);
else
    speed_slew_rate_ktsps = gtm_mpc_default_speed_slew_rate_ktsps();
    data.speed_slew_rate_ktsps = speed_slew_rate_ktsps;
end
if isfield(data, 'phi_slew_rate_dps')
    phi_slew_rate_dps = local_validate_positive_scalar( ...
        data.phi_slew_rate_dps, 'phi_slew_rate_dps', mpcDataFile);
else
    phi_slew_rate_dps = gtm_mpc_default_phi_slew_rate_dps();
    data.phi_slew_rate_dps = phi_slew_rate_dps;
end

for k = 1:numel(required)
    assignin('base', required{k}, data.(required{k}));
end
assignin('base', 'mmpc_ts', data.Ts_mpc);
assignin('base', 'altitude_slew_schedule_ftps', altitude_slew_schedule_ftps);
assignin('base', 'speed_slew_rate_ktsps', speed_slew_rate_ktsps);
assignin('base', 'phi_slew_rate_dps', phi_slew_rate_dps);
assignin('base', 'gtm_mpc_kts_to_ftps', 1.6878);
assignin('base', 'gtm_mpc_deg_to_rad', pi / 180);

referenceVariables = gtm_mpc_reference_variables(data.TD, data.base_idx, 5, struct());
local_assign_workspace_variables(referenceVariables);

changed = false;
changed = local_fix_mpc_block_params(model) || changed;
changed = local_fix_scheduler_block(model) || changed;
gtm_mpc_upgrade_model(model, altitude_slew_schedule_ftps, ...
    speed_slew_rate_ktsps, phi_slew_rate_dps);
changed = local_configure_reference_blocks(model) || changed;
if changed
    save_system(model);
end

loaded = true;

end

function changed = local_fix_mpc_block_params(model)
changed = false;
blocks = { ...
    [model '/Input Generator/Subsystem1/MPC_LON_Block'], ...
    [model '/Input Generator/Subsystem1/MPC_LAT_Block']};

for i = 1:numel(blocks)
    if exist_block(blocks{i})
        changed = local_set_param_if_needed(blocks{i}, ...
            'x0s', '{[],[],[]}') || changed;
    end
end
end

function changed = local_fix_scheduler_block(model)
changed = false;
blockPath = [model '/Input Generator/Subsystem1/scheduler'];
if ~exist_block(blockPath)
    return;
end

rt = sfroot;
chart = rt.find('-isa', 'Stateflow.EMChart', 'Path', blockPath);
if isempty(chart)
    return;
end

chart = chart(1);
desiredScript = strjoin({ ...
    'function idx = scheduler(eas)', ...
    '%#codegen', ...
    'idx = gtm_mpc_scheduler_command(eas);', ...
    'end'}, newline);

if ~strcmp(chart.Script, desiredScript)
    chart.Script = desiredScript;
    changed = true;
end

if ~strcmp(chart.ChartUpdate, 'INHERITED')
    chart.ChartUpdate = 'INHERITED';
    changed = true;
end
if ~strcmp(chart.SampleTime, '-1')
    chart.SampleTime = '-1';
    changed = true;
end
end

function changed = local_configure_reference_blocks(model)
changed = false;
longitudinalSteps = { ...
    'r_tas', 'gtm_mpc_ref_tas_before_kts', 'gtm_mpc_ref_tas_after_kts'; ...
    'r_alpha', 'gtm_mpc_ref_alpha_before_deg', 'gtm_mpc_ref_alpha_after_deg'; ...
    'r_q', 'gtm_mpc_ref_q_before_degps', 'gtm_mpc_ref_q_after_degps'; ...
    'r_theta', 'gtm_mpc_ref_theta_before_deg', 'gtm_mpc_ref_theta_after_deg'; ...
    'r_alt', 'gtm_mpc_ref_alt_before_ft', 'gtm_mpc_ref_alt_after_ft'};
for i = 1:size(longitudinalSteps, 1)
    blockPath = [model '/Input Generator/Subsystem1/References_lon/' longitudinalSteps{i, 1}];
    if exist_block(blockPath)
        changed = local_set_step_variables(blockPath, longitudinalSteps{i, 2}, ...
            longitudinalSteps{i, 3}, 'gtm_mpc_ref_step_time_s') || changed;
    end
end

lateralSteps = { ...
    'r_beta', 'gtm_mpc_ref_beta_before_rad', 'gtm_mpc_ref_beta_after_rad'; ...
    'r_p', 'gtm_mpc_ref_p_before_radps', 'gtm_mpc_ref_p_after_radps'; ...
    'r_r', 'gtm_mpc_ref_r_before_radps', 'gtm_mpc_ref_r_after_radps'; ...
    'r_phi', 'gtm_mpc_ref_phi_before_rad', 'gtm_mpc_ref_phi_after_rad'};
for i = 1:size(lateralSteps, 1)
    blockPath = [model '/Input Generator/Subsystem1/References_lat/' lateralSteps{i, 1}];
    if exist_block(blockPath)
        changed = local_set_step_variables(blockPath, lateralSteps{i, 2}, ...
            lateralSteps{i, 3}, 'gtm_mpc_ref_step_time_s') || changed;
    end
end

legacySteps = { ...
    'r_tas', 'gtm_mpc_legacy_ref_tas_before_kts', 'gtm_mpc_legacy_ref_tas_after_kts', 'gtm_mpc_legacy_ref_step_time_tas_s'; ...
    'r_alt', 'gtm_mpc_legacy_ref_alt_before_ft', 'gtm_mpc_legacy_ref_alt_after_ft', 'gtm_mpc_legacy_ref_step_time_alt_s'; ...
    'r_phi', 'gtm_mpc_legacy_ref_phi_before_deg', 'gtm_mpc_legacy_ref_phi_after_deg', 'gtm_mpc_legacy_ref_step_time_phi_s'; ...
    'r_psi', 'gtm_mpc_legacy_ref_psi_before_deg', 'gtm_mpc_legacy_ref_psi_after_deg', 'gtm_mpc_legacy_ref_step_time_psi_s'};
for i = 1:size(legacySteps, 1)
    blockPath = [model '/Input Generator/Subsystem1/References_claude/' legacySteps{i, 1}];
    if exist_block(blockPath)
        changed = local_set_step_variables(blockPath, legacySteps{i, 2}, ...
            legacySteps{i, 3}, legacySteps{i, 4}) || changed;
    end
end
end

function changed = local_set_step_variables(blockPath, beforeVariable, afterVariable, timeVariable)
changed = local_set_param_if_needed(blockPath, ...
    'Before', beforeVariable, 'After', afterVariable, 'Time', timeVariable);
end

function local_assign_workspace_variables(vars)
names = fieldnames(vars);
for i = 1:numel(names)
    assignin('base', names{i}, vars.(names{i}));
end
end

function tf = exist_block(blockPath)
try
    get_param(blockPath, 'Handle');
    tf = true;
catch
    tf = false;
end
end

function changed = local_set_param_if_needed(block, varargin)
changed = false;
if mod(numel(varargin), 2) ~= 0
    error('Parameters must be supplied as name-value pairs.');
end

for idx = 1:2:numel(varargin)
    name = varargin{idx};
    value = varargin{idx + 1};
    current = get_param(block, name);
    if isstring(current)
        current = char(current);
    end
    if isstring(value)
        value = char(value);
    end
    if ~isequal(current, value)
        set_param(block, name, value);
        changed = true;
    end
end
end

function schedule = local_validate_altitude_slew_schedule(schedule, source_name)
schedule = double(schedule(:).');
if numel(schedule) ~= 3 || any(~isfinite(schedule)) || any(schedule <= 0)
    error(['%s contains an invalid altitude_slew_schedule_ftps. ' ...
        'Expected 3 finite positive values.'], source_name);
end
end

function value = local_validate_positive_scalar(value, variable_name, source_name)
value = double(value);
if ~isscalar(value) || ~isfinite(value) || value <= 0
    error(['%s contains an invalid %s. ' ...
        'Expected a finite positive scalar.'], source_name, variable_name);
end
end
