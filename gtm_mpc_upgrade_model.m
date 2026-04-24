function changed = gtm_mpc_upgrade_model(model, altitude_slew_schedule_ftps, speed_slew_rate_ktsps, phi_slew_rate_dps)
%GTM_MPC_UPGRADE_MODEL Apply structural GTM MPC model upgrades.
%
% This helper keeps the Simulink model aligned with the current scheduled
% MPC architecture:
%   1) schedule-aware altitude command shaping in References_lon
%   2) global KTAS command shaping before scheduler selection
%   3) bank-angle command shaping for the lateral loop
%   4) termination of the unused measured-EAS output from Sensors
%
% The slew settings can be supplied explicitly or loaded from the base
% workspace. If neither is present, project defaults are used.

if nargin < 1 || isempty(model)
    model = 'gtm_design';
end
if nargin < 2 || isempty(altitude_slew_schedule_ftps)
    altitude_slew_schedule_ftps = local_resolve_altitude_slew_schedule();
else
    altitude_slew_schedule_ftps = local_validate_altitude_slew_schedule( ...
        altitude_slew_schedule_ftps);
end
if nargin < 3 || isempty(speed_slew_rate_ktsps)
    speed_slew_rate_ktsps = local_resolve_positive_scalar( ...
        'speed_slew_rate_ktsps', @gtm_mpc_default_speed_slew_rate_ktsps);
else
    speed_slew_rate_ktsps = local_validate_positive_scalar( ...
        speed_slew_rate_ktsps, 'speed_slew_rate_ktsps');
end
if nargin < 4 || isempty(phi_slew_rate_dps)
    phi_slew_rate_dps = local_resolve_positive_scalar( ...
        'phi_slew_rate_dps', @gtm_mpc_default_phi_slew_rate_dps);
else
    phi_slew_rate_dps = local_validate_positive_scalar( ...
        phi_slew_rate_dps, 'phi_slew_rate_dps');
end

if ~bdIsLoaded(model)
    open_system(model);
end

assignin('base', 'altitude_slew_schedule_ftps', altitude_slew_schedule_ftps);
assignin('base', 'speed_slew_rate_ktsps', speed_slew_rate_ktsps);
assignin('base', 'phi_slew_rate_dps', phi_slew_rate_dps);
assignin('base', 'gtm_mpc_kts_to_ftps', 1.6878);
assignin('base', 'gtm_mpc_deg_to_rad', pi / 180);

parent = [model '/Input Generator/Subsystem1'];
refs = [parent '/References_lon'];
refs_lat = [parent '/References_lat'];

changed = false;
changed = local_ensure_altitude_schedule(parent, refs) || changed;
changed = local_ensure_speed_rate_limiter(refs) || changed;
changed = local_ensure_phi_rate_limiter(refs_lat) || changed;
changed = local_ensure_eas_terminator(parent) || changed;
changed = local_ensure_mv_signal_logging(parent) || changed;
changed = local_ensure_unit_conversion_gains(parent, refs) || changed;

if changed
    save_system(model);
end

end

function changed = local_ensure_altitude_schedule(parent, refs)
changed = false;

idxPath = [refs '/idx'];
if ~local_block_exists(idxPath)
    add_block('simulink/Sources/In1', idxPath, ...
        'Position', [-150 423 -120 437]);
    changed = true;
end

lim75 = [refs '/AltitudeRateLimiter_75kts'];
if ~local_block_exists(lim75)
    add_block('simulink/Discontinuities/Rate Limiter', lim75, ...
        'Position', [250 105 280 135]);
    changed = true;
end

lim95 = [refs '/AltitudeRateLimiter'];
if ~local_block_exists(lim95)
    add_block('simulink/Discontinuities/Rate Limiter', lim95, ...
        'Position', [250 45 280 75]);
    changed = true;
end

lim120 = [refs '/AltitudeRateLimiter_120kts'];
if ~local_block_exists(lim120)
    add_block('simulink/Discontinuities/Rate Limiter', lim120, ...
        'Position', [250 165 280 195]);
    changed = true;
end

selector = [refs '/AltitudeRateSelector'];
if ~local_block_exists(selector)
    add_block('simulink/Signal Routing/Multiport Switch', selector, ...
        'Position', [150 85 205 205]);
    changed = true;
end

changed = local_set_param_if_needed(lim75, ...
    'RisingSlewLimit', 'altitude_slew_schedule_ftps(1)', ...
    'FallingSlewLimit', '-altitude_slew_schedule_ftps(1)', ...
    'InitialCondition', 'gtm_mpc_ref_alt_before_ft') || changed;
changed = local_set_param_if_needed(lim95, ...
    'RisingSlewLimit', 'altitude_slew_schedule_ftps(2)', ...
    'FallingSlewLimit', '-altitude_slew_schedule_ftps(2)', ...
    'InitialCondition', 'gtm_mpc_ref_alt_before_ft') || changed;
changed = local_set_param_if_needed(lim120, ...
    'RisingSlewLimit', 'altitude_slew_schedule_ftps(3)', ...
    'FallingSlewLimit', '-altitude_slew_schedule_ftps(3)', ...
    'InitialCondition', 'gtm_mpc_ref_alt_before_ft') || changed;
changed = local_set_param_if_needed(selector, ...
    'Inputs', '3', ...
    'DataPortOrder', 'One-based contiguous') || changed;

if local_delete_line(refs, 'AltitudeRateLimiter/1', 'Sum4/1')
    changed = true;
end

changed = local_add_line(refs, 'r_alt/1', 'AltitudeRateLimiter/1') || changed;
changed = local_add_line(refs, 'r_alt/1', 'AltitudeRateLimiter_75kts/1') || changed;
changed = local_add_line(refs, 'r_alt/1', 'AltitudeRateLimiter_120kts/1') || changed;
changed = local_add_line(refs, 'idx/1', 'AltitudeRateSelector/1') || changed;
changed = local_add_line(refs, 'AltitudeRateLimiter_75kts/1', 'AltitudeRateSelector/2') || changed;
changed = local_add_line(refs, 'AltitudeRateLimiter/1', 'AltitudeRateSelector/3') || changed;
changed = local_add_line(refs, 'AltitudeRateLimiter_120kts/1', 'AltitudeRateSelector/4') || changed;
changed = local_add_line(refs, 'AltitudeRateSelector/1', 'Sum4/1') || changed;
changed = local_add_line(parent, 'scheduler/1', 'References_lon/6') || changed;
end

function changed = local_ensure_speed_rate_limiter(refs)
changed = false;

limPath = [refs '/SpeedRateLimiter'];
if ~local_block_exists(limPath)
    add_block('simulink/Discontinuities/Rate Limiter', limPath, ...
        'Position', [245 -20 275 10]);
    changed = true;
end

changed = local_set_param_if_needed(limPath, ...
    'RisingSlewLimit', 'speed_slew_rate_ktsps', ...
    'FallingSlewLimit', '-speed_slew_rate_ktsps', ...
    'InitialCondition', 'gtm_mpc_ref_tas_before_kts') || changed;

if local_delete_line(refs, 'r_tas/1', 'tas_cmd_abs/1')
    changed = true;
end
if local_delete_line(refs, 'r_tas/1', 'Sum/1')
    changed = true;
end

changed = local_add_line(refs, 'r_tas/1', 'SpeedRateLimiter/1') || changed;
changed = local_add_line(refs, 'SpeedRateLimiter/1', 'tas_cmd_abs/1') || changed;
changed = local_add_line(refs, 'SpeedRateLimiter/1', 'Sum/1') || changed;
end

function changed = local_ensure_phi_rate_limiter(refs_lat)
changed = false;

limPath = [refs_lat '/PhiRateLimiter'];
if ~local_block_exists(limPath)
    add_block('simulink/Discontinuities/Rate Limiter', limPath, ...
        'Position', [145 150 175 180]);
    changed = true;
end

changed = local_set_param_if_needed(limPath, ...
    'RisingSlewLimit', 'phi_slew_rate_dps*pi/180', ...
    'FallingSlewLimit', '-phi_slew_rate_dps*pi/180', ...
    'InitialCondition', 'gtm_mpc_ref_phi_before_rad') || changed;

if local_delete_line(refs_lat, 'r_phi/1', 'Mux/4')
    changed = true;
end

changed = local_add_line(refs_lat, 'r_phi/1', 'PhiRateLimiter/1') || changed;
changed = local_add_line(refs_lat, 'PhiRateLimiter/1', 'Mux/4') || changed;
end

function changed = local_ensure_eas_terminator(parent)
changed = false;

termPath = [parent '/eas_unused'];
if ~local_block_exists(termPath)
    add_block('simulink/Sinks/Terminator', termPath, ...
        'Position', [235 370 255 390]);
    changed = true;
end

if local_delete_line(parent, 'Sensors/3', 'scheduler/1')
    changed = true;
end
changed = local_add_line(parent, 'References_lon/2', 'scheduler/1') || changed;
changed = local_add_line(parent, 'Sensors/3', 'eas_unused/1') || changed;
end

function changed = local_ensure_mv_signal_logging(parent)
changed = false;

signalSpecs = { ...
    [parent '/MPC_LON_Block'], 1, 'lon_mv'; ...
    [parent '/Demux1'], 1, 'lon_mv(1)'; ...
    [parent '/Demux1'], 2, 'lon_mv(2)'; ...
    [parent '/MPC_LAT_Block'], 1, 'lat_mv'; ...
    [parent '/Demux2'], 1, 'lat_mv(1)'; ...
    [parent '/Demux2'], 2, 'lat_mv(2)'};

for i = 1:size(signalSpecs, 1)
    changed = local_configure_logged_signal( ...
        signalSpecs{i, 1}, signalSpecs{i, 2}, signalSpecs{i, 3}) || changed;
end
end

function changed = local_ensure_unit_conversion_gains(parent, refs)
changed = false;

gainSpecs = { ...
    [refs '/Gain'], 'gtm_mpc_kts_to_ftps'; ...
    [refs '/Gain1'], 'gtm_mpc_deg_to_rad'; ...
    [refs '/Gain2'], 'gtm_mpc_deg_to_rad'; ...
    [refs '/Gain3'], 'gtm_mpc_deg_to_rad'; ...
    [parent '/Sensors/Gain'], 'gtm_mpc_kts_to_ftps'; ...
    [parent '/Sensors/Gain1'], 'gtm_mpc_deg_to_rad'; ...
    [parent '/Sensors/Gain2'], 'gtm_mpc_deg_to_rad'; ...
    [parent '/Sensors/Gain3'], 'gtm_mpc_deg_to_rad'; ...
    [parent '/Sensors/Gain4'], 'gtm_mpc_deg_to_rad'; ...
    [parent '/Sensors/Gain5'], 'gtm_mpc_deg_to_rad'; ...
    [parent '/Sensors/Gain6'], 'gtm_mpc_deg_to_rad'; ...
    [parent '/Sensors/Gain7'], 'gtm_mpc_deg_to_rad'};

for i = 1:size(gainSpecs, 1)
    if local_block_exists(gainSpecs{i, 1})
        changed = local_set_param_if_needed(gainSpecs{i, 1}, ...
            'Gain', gainSpecs{i, 2}) || changed;
    end
end
end

function changed = local_configure_logged_signal(blockPath, outportIdx, signalName)
changed = false;

if ~local_block_exists(blockPath)
    return;
end

ports = get_param(blockPath, 'PortHandles');
if numel(ports.Outport) < outportIdx
    return;
end

portHandle = ports.Outport(outportIdx);
lineHandle = get_param(portHandle, 'Line');
if isequal(lineHandle, -1)
    return;
end

changed = local_set_line_param_if_needed(lineHandle, ...
    'Name', signalName) || changed;
changed = local_set_param_if_needed(portHandle, ...
    'DataLogging', 'on', ...
    'DataLoggingNameMode', 'Custom', ...
    'DataLoggingName', signalName) || changed;
end

function tf = local_block_exists(path)
try
    get_param(path, 'Handle');
    tf = true;
catch
    tf = false;
end
end

function changed = local_add_line(sys, src, dst)
changed = false;
try
    add_line(sys, src, dst, 'autorouting', 'on');
    changed = true;
catch ME
    known = contains(ME.message, 'already exists') || ...
        contains(ME.message, 'already has a line connection');
    if ~known
        rethrow(ME);
    end
end
end

function changed = local_delete_line(sys, src, dst)
changed = false;
try
    delete_line(sys, src, dst);
    changed = true;
catch ME
    known = contains(ME.message, 'does not exist') || ...
        contains(ME.message, 'Invalid line specifier');
    if ~known
        rethrow(ME);
    end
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
    if isstring(value)
        value = char(value);
    elseif isnumeric(value)
        value = local_num_to_str(value);
    end

    current = get_param(block, name);
    if isstring(current)
        current = char(current);
    end

    if ~isequal(current, value)
        set_param(block, name, value);
        changed = true;
    end
end
end

function changed = local_set_line_param_if_needed(lineHandle, varargin)
changed = false;
if mod(numel(varargin), 2) ~= 0
    error('Parameters must be supplied as name-value pairs.');
end

for idx = 1:2:numel(varargin)
    name = varargin{idx};
    value = varargin{idx + 1};
    if isstring(value)
        value = char(value);
    elseif isnumeric(value)
        value = local_num_to_str(value);
    end

    current = get_param(lineHandle, name);
    if isstring(current)
        current = char(current);
    end

    if ~isequal(current, value)
        set_param(lineHandle, name, value);
        changed = true;
    end
end
end

function schedule = local_resolve_altitude_slew_schedule()
if evalin('base', 'exist(''altitude_slew_schedule_ftps'', ''var'')')
    schedule = evalin('base', 'altitude_slew_schedule_ftps');
else
    schedule = gtm_mpc_default_altitude_slew_schedule();
end
schedule = local_validate_altitude_slew_schedule(schedule);
end

function value = local_resolve_positive_scalar(variable_name, default_fn)
if evalin('base', sprintf('exist(''%s'', ''var'')', variable_name))
    value = evalin('base', variable_name);
else
    value = default_fn();
end
value = local_validate_positive_scalar(value, variable_name);
end

function schedule = local_validate_altitude_slew_schedule(schedule)
schedule = double(schedule(:).');
if numel(schedule) ~= 3 || any(~isfinite(schedule)) || any(schedule <= 0)
    error(['altitude_slew_schedule_ftps must contain exactly three ' ...
        'finite positive values.']);
end
end

function value = local_validate_positive_scalar(value, variable_name)
value = double(value);
if ~isscalar(value) || ~isfinite(value) || value <= 0
    error('%s must be a finite positive scalar.', variable_name);
end
end

function str = local_num_to_str(value)
str = num2str(value, '%.15g');
end
