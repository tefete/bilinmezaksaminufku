function result = gtm_mpc_nonlinear_validation(idx, scenario, stopTime, mpcDataFile)
%GTM_MPC_NONLINEAR_VALIDATION Run closed-loop nonlinear GTM MPC checks.
%
% Examples:
%   result = gtm_mpc_nonlinear_validation;
%   result = gtm_mpc_nonlinear_validation(1, 'altitude_step');
%   result = gtm_mpc_nonlinear_validation(2, 'phi_step', 25);
%   result = gtm_mpc_nonlinear_validation(2, 'alpha_step', 30);

if nargin < 1 || isempty(idx)
    idx = 2;
end
if nargin < 2 || isempty(scenario)
    scenario = 'altitude_step';
end
if nargin < 4 || isempty(mpcDataFile)
    mpcDataFile = 'mpc_data.mat';
end

data = load(mpcDataFile);
if idx < 1 || idx > numel(data.TD) || idx ~= round(idx)
    error('idx must be an integer in 1:%d.', numel(data.TD));
end

trim = data.TD(idx);
if isfield(data, 'altitude_slew_schedule_ftps')
    altitude_slew_schedule_ftps = double(data.altitude_slew_schedule_ftps(:).');
else
    altitude_slew_schedule_ftps = gtm_mpc_default_altitude_slew_schedule();
end

if nargin < 3 || isempty(stopTime)
    switch scenario
        case 'altitude_step'
            stopTime = 40;
        case 'phi_step'
            stopTime = 25;
        case 'tas_step'
            stopTime = 40;
        case 'alpha_step'
            stopTime = 30;
        case 'q_step'
            stopTime = 20;
        otherwise
            error('Unknown scenario "%s".', scenario);
    end
end

setup;
gtm_mpc_prepare_model('gtm_design', mpcDataFile);
assignin('base', 'base_idx', idx);
loadmws(trim.MWS, 'gtm_design');

in = Simulink.SimulationInput('gtm_design');
in = in.setModelParameter('StopTime', num2str(stopTime));
in = in.setVariable('base_idx', idx);

switch scenario
    case 'altitude_step'
        commands = struct('altitude_ft', 50);
    case 'phi_step'
        commands = struct('phi_deg', 15);
    case 'tas_step'
        commands = struct('tas_kts', 10);
    case 'alpha_step'
        commands = struct('alpha_deg', 1);
    case 'q_step'
        commands = struct('q_deg_s', 2);
end
referenceVariables = gtm_mpc_reference_variables(data.TD, idx, 5, commands);
in = local_set_reference_variables(in, referenceVariables);

out = sim(in);
logs = out.logsout;

ktas = logs.get('<KTAS>').Values;
alpha = logs.get('<alpha_deg>').Values;
q = logs.get('<q_deg>').Values;
alt = logs.get('<altitude_ft>').Values;
phi = logs.get('<phi_deg>').Values;
theta = logs.get('<theta_deg>').Values;
beta = logs.get('<beta_deg>').Values;

result = struct();
result.idx = idx;
result.scenario = scenario;
result.stopTime = stopTime;
result.trim_eas = trim.eas;
result.trim_tas = trim.tas;
result.altitude_slew_schedule_ftps = altitude_slew_schedule_ftps;

switch scenario
    case 'altitude_step'
        baseAlt = alt.Data(1);
        baseTheta = theta.Data(1);
        baseKtas = ktas.Data(1);
        result.final_alt_delta_ft = alt.Data(end) - baseAlt;
        result.peak_theta_delta_deg = max(theta.Data - baseTheta);
        result.peak_ktas_dev_kts = max(abs(ktas.Data - baseKtas));
        result.alt_delta_10s_ft = local_sample_at_time(alt, 10) - baseAlt;
        result.alt_delta_20s_ft = local_sample_at_time(alt, 20) - baseAlt;

        fprintf('\nidx=%d eas=%.1f scenario=%s\n', idx, trim.eas, scenario);
        fprintf(['  final alt delta: %.2f ft\n' ...
                 '  alt delta @10s: %.2f ft\n' ...
                 '  alt delta @20s: %.2f ft\n' ...
                 '  peak theta delta: %.2f deg\n' ...
                 '  peak KTAS dev: %.2f kts\n'], ...
            result.final_alt_delta_ft, result.alt_delta_10s_ft, ...
            result.alt_delta_20s_ft, result.peak_theta_delta_deg, ...
            result.peak_ktas_dev_kts);

    case 'phi_step'
        basePhi = phi.Data(1);
        baseBeta = beta.Data(1);
        result.final_phi_delta_deg = phi.Data(end) - basePhi;
        result.peak_phi_delta_deg = max(phi.Data - basePhi);
        result.peak_beta_dev_deg = max(abs(beta.Data - baseBeta));
        result.phi_delta_10s_deg = local_sample_at_time(phi, 10) - basePhi;

        fprintf('\nidx=%d eas=%.1f scenario=%s\n', idx, trim.eas, scenario);
        fprintf(['  final phi delta: %.2f deg\n' ...
                 '  phi delta @10s: %.2f deg\n' ...
                 '  peak phi delta: %.2f deg\n' ...
                 '  peak beta dev: %.2f deg\n'], ...
            result.final_phi_delta_deg, result.phi_delta_10s_deg, ...
            result.peak_phi_delta_deg, result.peak_beta_dev_deg);

    case 'tas_step'
        baseKtas = ktas.Data(1);
        baseTheta = theta.Data(1);
        result.final_tas_delta_kts = ktas.Data(end) - baseKtas;
        result.peak_theta_delta_deg = max(theta.Data - baseTheta);
        result.peak_alt_dev_ft = max(abs(alt.Data - alt.Data(1)));
        result.tas_delta_10s_kts = local_sample_at_time(ktas, 10) - baseKtas;

        fprintf('\nidx=%d eas=%.1f scenario=%s\n', idx, trim.eas, scenario);
        fprintf(['  final tas delta: %.2f kts\n' ...
                 '  tas delta @10s: %.2f kts\n' ...
                 '  peak theta delta: %.2f deg\n' ...
                 '  peak altitude dev: %.2f ft\n'], ...
            result.final_tas_delta_kts, result.tas_delta_10s_kts, ...
            result.peak_theta_delta_deg, result.peak_alt_dev_ft);

    case 'alpha_step'
        baseAlpha = alpha.Data(1);
        baseTheta = theta.Data(1);
        result.final_alpha_delta_deg = alpha.Data(end) - baseAlpha;
        result.alpha_delta_10s_deg = local_sample_at_time(alpha, 10) - baseAlpha;
        result.peak_theta_delta_deg = max(theta.Data - baseTheta);
        result.peak_ktas_dev_kts = max(abs(ktas.Data - ktas.Data(1)));

        fprintf('\nidx=%d eas=%.1f scenario=%s\n', idx, trim.eas, scenario);
        fprintf(['  final alpha delta: %.2f deg\n' ...
                 '  alpha delta @10s: %.2f deg\n' ...
                 '  peak theta delta: %.2f deg\n' ...
                 '  peak KTAS dev: %.2f kts\n'], ...
            result.final_alpha_delta_deg, result.alpha_delta_10s_deg, ...
            result.peak_theta_delta_deg, result.peak_ktas_dev_kts);

    case 'q_step'
        baseQ = q.Data(1);
        baseTheta = theta.Data(1);
        result.final_q_delta_deg_s = q.Data(end) - baseQ;
        result.q_delta_10s_deg_s = local_sample_at_time(q, 10) - baseQ;
        result.peak_theta_delta_deg = max(theta.Data - baseTheta);
        result.peak_alt_dev_ft = max(abs(alt.Data - alt.Data(1)));

        fprintf('\nidx=%d eas=%.1f scenario=%s\n', idx, trim.eas, scenario);
        fprintf(['  final q delta: %.2f deg/s\n' ...
                 '  q delta @10s: %.2f deg/s\n' ...
                 '  peak theta delta: %.2f deg\n' ...
                 '  peak altitude dev: %.2f ft\n'], ...
            result.final_q_delta_deg_s, result.q_delta_10s_deg_s, ...
            result.peak_theta_delta_deg, result.peak_alt_dev_ft);
end

if bdIsLoaded('gtm_design')
    set_param('gtm_design', 'Dirty', 'off');
end
end

function value = local_sample_at_time(ts, time_s)
idx = find(ts.Time >= time_s, 1, 'first');
if isempty(idx)
    idx = numel(ts.Time);
end
value = ts.Data(idx);
end

function in = local_set_reference_variables(in, vars)
names = fieldnames(vars);
for i = 1:numel(names)
    in = in.setVariable(names{i}, vars.(names{i}));
end
end
