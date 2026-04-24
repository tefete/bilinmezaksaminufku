function vars = gtm_mpc_reference_variables(TD, idx, step_time_s, commands)
%GTM_MPC_REFERENCE_VARIABLES Build workspace variables for MPC Step blocks.
%
% The Simulink reference Step blocks intentionally point at these variables
% instead of numeric literals. Longitudinal references are absolute aircraft
% quantities before trim subtraction; lateral references are perturbation
% coordinates in radians/radians-per-second, matching the current model.

if nargin < 2 || isempty(idx)
    idx = 2;
end
if nargin < 3 || isempty(step_time_s)
    step_time_s = 5;
end
if nargin < 4 || isempty(commands)
    commands = struct();
end

idx = local_check_idx(TD, idx);
trim = TD(idx);

vars = struct();
vars.gtm_mpc_ref_step_time_s = double(step_time_s);

vars.gtm_mpc_ref_tas_before_kts = local_field(trim, 'tas');
vars.gtm_mpc_ref_tas_after_kts = vars.gtm_mpc_ref_tas_before_kts;
vars.gtm_mpc_ref_alpha_before_deg = local_field(trim, 'alpha_trim');
vars.gtm_mpc_ref_alpha_after_deg = vars.gtm_mpc_ref_alpha_before_deg;
vars.gtm_mpc_ref_q_before_degps = local_default(trim, 'q_trim', 0);
vars.gtm_mpc_ref_q_after_degps = vars.gtm_mpc_ref_q_before_degps;
vars.gtm_mpc_ref_theta_before_deg = local_field(trim, 'theta_trim');
vars.gtm_mpc_ref_theta_after_deg = vars.gtm_mpc_ref_theta_before_deg;
vars.gtm_mpc_ref_alt_before_ft = local_field(trim, 'altitude');
vars.gtm_mpc_ref_alt_after_ft = vars.gtm_mpc_ref_alt_before_ft;

vars.gtm_mpc_ref_beta_before_rad = 0;
vars.gtm_mpc_ref_beta_after_rad = 0;
vars.gtm_mpc_ref_p_before_radps = 0;
vars.gtm_mpc_ref_p_after_radps = 0;
vars.gtm_mpc_ref_r_before_radps = 0;
vars.gtm_mpc_ref_r_after_radps = 0;
vars.gtm_mpc_ref_phi_before_rad = 0;
vars.gtm_mpc_ref_phi_after_rad = 0;

vars.gtm_mpc_legacy_ref_step_time_tas_s = 5;
vars.gtm_mpc_legacy_ref_step_time_alt_s = 10;
vars.gtm_mpc_legacy_ref_step_time_phi_s = 20;
vars.gtm_mpc_legacy_ref_step_time_psi_s = 30;
vars.gtm_mpc_legacy_ref_tas_before_kts = 95;
vars.gtm_mpc_legacy_ref_tas_after_kts = 95;
vars.gtm_mpc_legacy_ref_alt_before_ft = 800;
vars.gtm_mpc_legacy_ref_alt_after_ft = 850;
vars.gtm_mpc_legacy_ref_phi_before_deg = 0;
vars.gtm_mpc_legacy_ref_phi_after_deg = 15;
vars.gtm_mpc_legacy_ref_psi_before_deg = 90;
vars.gtm_mpc_legacy_ref_psi_after_deg = 90;

vars.gtm_mpc_kts_to_ftps = 1.6878;
vars.gtm_mpc_deg_to_rad = pi / 180;

if isfield(commands, 'tas_kts')
    vars.gtm_mpc_ref_tas_after_kts = trim.tas + commands.tas_kts;
end
if isfield(commands, 'tas_abs_kts')
    vars.gtm_mpc_ref_tas_after_kts = commands.tas_abs_kts;
end
if isfield(commands, 'alpha_deg')
    vars.gtm_mpc_ref_alpha_after_deg = trim.alpha_trim + commands.alpha_deg;
end
if isfield(commands, 'alpha_abs_deg')
    vars.gtm_mpc_ref_alpha_after_deg = commands.alpha_abs_deg;
end
if isfield(commands, 'q_deg_s')
    vars.gtm_mpc_ref_q_after_degps = vars.gtm_mpc_ref_q_before_degps + commands.q_deg_s;
end
if isfield(commands, 'q_abs_deg_s')
    vars.gtm_mpc_ref_q_after_degps = commands.q_abs_deg_s;
end
if isfield(commands, 'theta_deg')
    vars.gtm_mpc_ref_theta_after_deg = trim.theta_trim + commands.theta_deg;
end
if isfield(commands, 'theta_abs_deg')
    vars.gtm_mpc_ref_theta_after_deg = commands.theta_abs_deg;
end
if isfield(commands, 'altitude_ft')
    vars.gtm_mpc_ref_alt_after_ft = trim.altitude + commands.altitude_ft;
end
if isfield(commands, 'altitude_abs_ft')
    vars.gtm_mpc_ref_alt_after_ft = commands.altitude_abs_ft;
end

if isfield(commands, 'beta_deg')
    vars.gtm_mpc_ref_beta_after_rad = commands.beta_deg * pi / 180;
end
if isfield(commands, 'p_deg_s')
    vars.gtm_mpc_ref_p_after_radps = commands.p_deg_s * pi / 180;
end
if isfield(commands, 'r_deg_s')
    vars.gtm_mpc_ref_r_after_radps = commands.r_deg_s * pi / 180;
end
if isfield(commands, 'phi_deg')
    vars.gtm_mpc_ref_phi_after_rad = commands.phi_deg * pi / 180;
end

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
