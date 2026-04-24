function result = gtm_mpc_run_step_case(idx, commands, stop_time_s, step_time_s, mpcDataFile, disturbance)
%GTM_MPC_RUN_STEP_CASE Run one nonlinear GTM MPC step scenario.
%
% This is a focused engineering diagnostic companion to the full quality
% audit. It prepares the model exactly like the audit, applies one command
% set, and returns the same metrics used by the pass/fail gate.

if nargin < 1 || isempty(idx)
    idx = 2;
end
if nargin < 2 || isempty(commands)
    commands = struct('altitude_ft', 50);
end
if nargin < 3 || isempty(stop_time_s)
    stop_time_s = 40;
end
if nargin < 4 || isempty(step_time_s)
    step_time_s = 5;
end
if nargin < 5 || isempty(mpcDataFile)
    mpcDataFile = 'mpc_data.mat';
end
if nargin < 6 || isempty(disturbance)
    disturbance = struct('type', "none");
end

data = load(mpcDataFile);
if idx < 1 || idx > numel(data.TD) || idx ~= round(idx)
    error('idx must be an integer in 1:%d.', numel(data.TD));
end

bdclose('all');
setup;
gtm_mpc_prepare_model('gtm_design', mpcDataFile);

trim = data.TD(idx);
MWS = local_apply_disturbance(trim.MWS, disturbance);
loadmws(MWS, 'gtm_design');
assignin('base', 'base_idx', idx);

in = Simulink.SimulationInput('gtm_design');
in = in.setModelParameter('StopTime', local_num_to_str(stop_time_s));
in = in.setVariable('base_idx', idx);
referenceVariables = gtm_mpc_reference_variables(data.TD, idx, ...
    step_time_s, commands);
in = local_set_reference_variables(in, referenceVariables);

out = sim(in);
logs = out.logsout;

metrics = gtm_mpc_step_case_metrics(logs, trim, commands, step_time_s);
if isfield(commands, 'tas_kts')
    metrics.expected_scheduler_idx = gtm_mpc_scheduler_command( ...
        trim.tas + commands.tas_kts);
elseif isfield(commands, 'tas_abs_kts')
    metrics.expected_scheduler_idx = gtm_mpc_scheduler_command( ...
        commands.tas_abs_kts);
end

result = struct();
result.idx = idx;
result.trim_eas_kts = trim.eas;
result.trim_tas_kts = trim.tas;
result.commands = commands;
result.stop_time_s = stop_time_s;
result.step_time_s = step_time_s;
result.disturbance = disturbance;
result.metrics = metrics;
result.trace = local_trace(logs);

if bdIsLoaded('gtm_design')
    set_param('gtm_design', 'Dirty', 'off');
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

function in = local_set_reference_variables(in, vars)
names = fieldnames(vars);
for i = 1:numel(names)
    in = in.setVariable(names{i}, vars.(names{i}));
end
end

function trace = local_trace(logs)
trace = struct();
trace.t = logs.get('<KTAS>').Values.Time;
trace.ktas = logs.get('<KTAS>').Values.Data;
trace.altitude_ft = logs.get('<altitude_ft>').Values.Data;
trace.alpha_deg = logs.get('<alpha_deg>').Values.Data;
trace.q_deg_s = logs.get('<q_deg>').Values.Data;
trace.theta_deg = logs.get('<theta_deg>').Values.Data;
trace.phi_deg = logs.get('<phi_deg>').Values.Data;
trace.beta_deg = logs.get('<beta_deg>').Values.Data;
if local_has_signal(logs, 'lon_mv(1)')
    trace.lon_mv_elevator_deg = logs.get('lon_mv(1)').Values.Data;
end
if local_has_signal(logs, 'lon_mv(2)')
    trace.lon_mv_throttle_pct = logs.get('lon_mv(2)').Values.Data;
end
end

function tf = local_has_signal(logs, name)
names = logs.getElementNames;
tf = any(strcmp(names, name));
end

function str = local_num_to_str(value)
str = num2str(value, '%.15g');
end
