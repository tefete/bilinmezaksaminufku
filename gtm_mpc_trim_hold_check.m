function result = gtm_mpc_trim_hold_check(idx, stopTime, mpcDataFile)
%GTM_MPC_TRIM_HOLD_CHECK Verify nonlinear closed-loop hold at a trim point.
%
% This is the first sanity check before any reference tracking work. The
% controller must hold the nonlinear GTM near trim with all reference Step
% blocks set to their trim values.

if nargin < 1 || isempty(idx)
    idx = 2;
end
if nargin < 2 || isempty(stopTime)
    stopTime = 40;
end
if nargin < 3 || isempty(mpcDataFile)
    mpcDataFile = 'mpc_data.mat';
end

data = load(mpcDataFile);
if idx < 1 || idx > numel(data.TD) || idx ~= round(idx)
    error('idx must be an integer in 1:%d.', numel(data.TD));
end

setup;
assignin('base', 'base_idx', idx);
loadmws(data.TD(idx).MWS, 'gtm_design');
gtm_mpc_prepare_model('gtm_design', mpcDataFile);

in = Simulink.SimulationInput('gtm_design');
in = in.setVariable('base_idx', idx);
in = in.setModelParameter('StopTime', num2str(stopTime, '%.15g'));
out = sim(in);
logs = out.logsout;
S = logs.get('SimOut').Values;
t = logs.get('<KTAS>').Values.Time;
ktas = logs.get('<KTAS>').Values.Data;
alpha = logs.get('<alpha_deg>').Values.Data;
beta = logs.get('<beta_deg>').Values.Data;
p = logs.get('<p_deg>').Values.Data;
q = logs.get('<q_deg>').Values.Data;
r = logs.get('<r_deg>').Values.Data;
phi = logs.get('<phi_deg>').Values.Data;
theta = logs.get('<theta_deg>').Values.Data;
altitude = logs.get('<altitude_ft>').Values.Data;
psi = S.Sensors.MIDG.psi_deg.Data;
vn = S.Sensors.MIDG.NAV_Vn_mps.Data;
vu = S.Sensors.MIDG.NAV_Vu_mps.Data;
ve = S.Sensors.MIDG.NAV_Ve_mps.Data;
postInit = t >= 1.0;
initialNavIdx = find(postInit, 1, 'first');
if isempty(initialNavIdx)
    initialNavIdx = 1;
end
tailStart = min(t(end), max(10.0, 2.0 * stopTime / 3.0));
tailMask = t >= tailStart;

result = struct();
result.idx = idx;
result.stopTime = stopTime;
result.trim_eas_kts = data.TD(idx).eas;
result.trim_tas_kts = data.TD(idx).tas;
result.trim_alpha_deg = data.TD(idx).alpha_trim;
result.trim_theta_deg = data.TD(idx).theta_trim;
result.trim_altitude_ft = data.TD(idx).altitude;
result.peak_ktas_dev_kts = max(abs(ktas(postInit) - data.TD(idx).tas));
result.peak_alpha_dev_deg = max(abs(alpha(postInit) - data.TD(idx).alpha_trim));
result.peak_theta_dev_deg = max(abs(theta(postInit) - data.TD(idx).theta_trim));
result.peak_altitude_dev_ft = max(abs(altitude(postInit) - data.TD(idx).altitude));
result.final_ktas_error_kts = abs(ktas(end) - data.TD(idx).tas);
result.final_alpha_error_deg = abs(alpha(end) - data.TD(idx).alpha_trim);
result.final_theta_error_deg = abs(theta(end) - data.TD(idx).theta_trim);
result.final_altitude_error_ft = abs(altitude(end) - data.TD(idx).altitude);
result.tail_start_time_s = tailStart;
result.tail_ktas_p2p_kts = local_peak_to_peak(ktas(tailMask));
result.tail_alpha_p2p_deg = local_peak_to_peak(alpha(tailMask));
result.tail_beta_p2p_deg = local_peak_to_peak(beta(tailMask));
result.tail_phi_p2p_deg = local_peak_to_peak(phi(tailMask));
result.tail_theta_p2p_deg = local_peak_to_peak(theta(tailMask));
result.tail_altitude_p2p_ft = local_peak_to_peak(altitude(tailMask));
result.tail_p_p2p_deg_s = local_peak_to_peak(p(tailMask));
result.tail_q_p2p_deg_s = local_peak_to_peak(q(tailMask));
result.tail_r_p2p_deg_s = local_peak_to_peak(r(tailMask));
result.tail_psi_p2p_deg = local_peak_to_peak(psi(tailMask));
result.tail_vn_p2p_mps = local_peak_to_peak(vn(tailMask));
result.tail_vu_p2p_mps = local_peak_to_peak(vu(tailMask));
result.tail_ve_p2p_mps = local_peak_to_peak(ve(tailMask));
result.tail_ktas_mean_error_kts = mean(ktas(tailMask) - data.TD(idx).tas);
result.tail_alpha_mean_error_deg = mean(alpha(tailMask) - data.TD(idx).alpha_trim);
result.tail_beta_mean_deg = mean(beta(tailMask));
result.tail_phi_mean_deg = mean(phi(tailMask));
result.tail_theta_mean_error_deg = mean(theta(tailMask) - data.TD(idx).theta_trim);
result.tail_altitude_mean_error_ft = mean(altitude(tailMask) - data.TD(idx).altitude);
result.tail_p_mean_deg_s = mean(p(tailMask));
result.tail_q_mean_deg_s = mean(q(tailMask));
result.tail_r_mean_deg_s = mean(r(tailMask));
result.tail_psi_mean_error_deg = mean(psi(tailMask) - psi(initialNavIdx));
result.tail_vn_mean_mps = mean(vn(tailMask));
result.tail_vu_mean_mps = mean(vu(tailMask));
result.tail_ve_mean_error_mps = mean(ve(tailMask) - ve(initialNavIdx));

if local_has_signal(logs, 'lat_mv(1)')
    lat_mv1 = logs.get('lat_mv(1)').Values;
    lat_mv1Mask = lat_mv1.Time >= tailStart;
    result.tail_lat_mv1_p2p_deg = local_peak_to_peak(lat_mv1.Data(lat_mv1Mask));
    result.tail_lat_mv1_mean_deg = mean(lat_mv1.Data(lat_mv1Mask));
else
    result.tail_lat_mv1_p2p_deg = NaN;
    result.tail_lat_mv1_mean_deg = NaN;
end

if local_has_signal(logs, 'lat_mv(2)')
    lat_mv2 = logs.get('lat_mv(2)').Values;
    lat_mv2Mask = lat_mv2.Time >= tailStart;
    result.tail_lat_mv2_p2p_deg = local_peak_to_peak(lat_mv2.Data(lat_mv2Mask));
    result.tail_lat_mv2_mean_deg = mean(lat_mv2.Data(lat_mv2Mask));
else
    result.tail_lat_mv2_p2p_deg = NaN;
    result.tail_lat_mv2_mean_deg = NaN;
end

fprintf('\nGTM MPC trim-hold check idx=%d, %.1f EAS kts, %.1fs\n', ...
    idx, result.trim_eas_kts, stopTime);
fprintf('  peak deviations: KTAS %.3f kts, alpha %.3f deg, theta %.3f deg, altitude %.3f ft\n', ...
    result.peak_ktas_dev_kts, result.peak_alpha_dev_deg, ...
    result.peak_theta_dev_deg, result.peak_altitude_dev_ft);
fprintf('  final errors:    KTAS %.3f kts, alpha %.3f deg, theta %.3f deg, altitude %.3f ft\n', ...
    result.final_ktas_error_kts, result.final_alpha_error_deg, ...
    result.final_theta_error_deg, result.final_altitude_error_ft);
fprintf(['  tail p2p t>=%.1fs: KTAS %.4f kts, alpha %.4f deg, theta %.4f deg, ' ...
    'altitude %.4f ft\n'], result.tail_start_time_s, ...
    result.tail_ktas_p2p_kts, result.tail_alpha_p2p_deg, ...
    result.tail_theta_p2p_deg, result.tail_altitude_p2p_ft);
fprintf(['  lateral tail:    beta %.4f deg, phi %.4f deg, p %.4f deg/s, ' ...
    'q %.4f deg/s, r %.4f deg/s\n'], ...
    result.tail_beta_p2p_deg, result.tail_phi_p2p_deg, ...
    result.tail_p_p2p_deg_s, result.tail_q_p2p_deg_s, ...
    result.tail_r_p2p_deg_s);
if ~isnan(result.tail_lat_mv1_p2p_deg) && ~isnan(result.tail_lat_mv2_p2p_deg)
    fprintf('  tail control:    lat_mv(1) %.4f deg, lat_mv(2) %.4f deg\n', ...
        result.tail_lat_mv1_p2p_deg, result.tail_lat_mv2_p2p_deg);
end

if bdIsLoaded('gtm_design')
    set_param('gtm_design', 'Dirty', 'off');
end
end

function tf = local_has_signal(logs, name)
names = logs.getElementNames;
tf = any(strcmp(names, name));
end

function value = local_peak_to_peak(signal)
value = max(signal) - min(signal);
end
