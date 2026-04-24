function [mo_lon, mo_lat, r_lon, r_lat, trim] = gtm_mpc_adapter(TD, idx, sensor, ref)
%GTM_MPC_ADAPTER Convert absolute GTM signals to MPC perturbation signals.
%
% This function documents the exact coordinate transform that must also be
% implemented in gtm_design/Input Generator/Subsystem1.
%
% MPC_LON units:
%   [TAS ft/s, alpha rad, q rad/s, theta rad, altitude ft]
%
% MPC_LAT units:
%   [beta rad, p rad/s, r rad/s, phi rad]
%
% Required sensor fields:
%   KTAS, alpha_deg, beta_deg, p_deg_s, q_deg_s, r_deg_s,
%   theta_deg, phi_deg, altitude_ft
%
% Optional ref fields use the active trim value as default:
%   KTAS, alpha_deg, beta_deg, p_deg_s, q_deg_s, r_deg_s,
%   theta_deg, phi_deg, altitude_ft

if nargin < 4 || isempty(ref)
    ref = struct();
end

idx = local_check_idx(TD, idx);
trim = TD(idx);

tas0    = local_field(trim, 'tas');
alpha0 = local_field(trim, 'alpha_trim');
beta0  = local_default(trim, 'beta_trim', 0);
theta0 = local_field(trim, 'theta_trim');
phi0   = local_default(trim, 'phi_trim', 0);
p0     = local_default(trim, 'p_trim', 0);
q0     = local_default(trim, 'q_trim', 0);
r0     = local_default(trim, 'r_trim', 0);
alt0   = local_field(trim, 'altitude');

ktas        = local_field(sensor, 'KTAS');
alpha_deg   = local_field(sensor, 'alpha_deg');
beta_deg    = local_field(sensor, 'beta_deg');
p_deg_s     = local_field(sensor, 'p_deg_s');
q_deg_s     = local_field(sensor, 'q_deg_s');
r_deg_s     = local_field(sensor, 'r_deg_s');
theta_deg   = local_field(sensor, 'theta_deg');
phi_deg     = local_field(sensor, 'phi_deg');
altitude_ft = local_field(sensor, 'altitude_ft');

ktas_ref        = local_default(ref, 'KTAS', tas0);
alpha_ref_deg   = local_default(ref, 'alpha_deg', alpha0);
beta_ref_deg    = local_default(ref, 'beta_deg', beta0);
p_ref_deg_s     = local_default(ref, 'p_deg_s', p0);
q_ref_deg_s     = local_default(ref, 'q_deg_s', q0);
r_ref_deg_s     = local_default(ref, 'r_deg_s', r0);
theta_ref_deg   = local_default(ref, 'theta_deg', theta0);
phi_ref_deg     = local_default(ref, 'phi_deg', phi0);
altitude_ref_ft = local_default(ref, 'altitude_ft', alt0);

mo_lon = [
    (ktas - tas0) * 1.6878;
    (alpha_deg - alpha0) * pi/180;
    (q_deg_s - q0) * pi/180;
    (theta_deg - theta0) * pi/180;
    altitude_ft - alt0
];

mo_lat = [
    (beta_deg - beta0) * pi/180;
    (p_deg_s - p0) * pi/180;
    (r_deg_s - r0) * pi/180;
    (phi_deg - phi0) * pi/180
];

r_lon = [
    (ktas_ref - tas0) * 1.6878;
    (alpha_ref_deg - alpha0) * pi/180;
    (q_ref_deg_s - q0) * pi/180;
    (theta_ref_deg - theta0) * pi/180;
    altitude_ref_ft - alt0
];

r_lat = [
    (beta_ref_deg - beta0) * pi/180;
    (p_ref_deg_s - p0) * pi/180;
    (r_ref_deg_s - r0) * pi/180;
    (phi_ref_deg - phi0) * pi/180
];

end

function idx = local_check_idx(TD, idx)
if ~isscalar(idx) || idx < 1 || idx > numel(TD) || idx ~= round(idx)
    error('idx must be an integer in the range 1:numel(TD).');
end
idx = double(idx);
end

function value = local_field(s, name)
if ~isfield(s, name)
    error('Missing required field "%s".', name);
end
value = s.(name);
end

function value = local_default(s, name, default_value)
if isfield(s, name)
    value = s.(name);
else
    value = default_value;
end
end
