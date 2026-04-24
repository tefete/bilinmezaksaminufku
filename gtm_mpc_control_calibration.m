function calibration = gtm_mpc_control_calibration
%GTM_MPC_CONTROL_CALIBRATION Central GTM MPC controller calibration.
%
% Keep supervisory thresholds and command-shaping rates in one place so the
% Simulink model, MATLAB design scripts, and tests share the same values.
% These values are calibration parameters, not one-off fixes:
%   - scheduler thresholds retain the nominal 95-kts trim for moderate
%     speed commands and switch only when the command enters a new region
%   - speed slew limits prevent scheduler/trim-family jumps from outpacing
%     the nonlinear aircraft energy response
%   - altitude slew rates are selected by scheduled trim region from the
%     nonlinear edge-trim audit
%   - phi slew rate is the lateral command prefilter used by the gate

%#codegen

calibration.eas_schedule_kts = [75, 95, 120];
calibration.scheduler_thresholds_kts = [80, 116];
calibration.altitude_slew_schedule_ftps = [4.1, 5.0, 5.45];
calibration.speed_slew_rate_ktsps = 1.0;
calibration.phi_slew_rate_dps = 10.0;
calibration.longitudinal_mpc.output_weights = [ ...
    6.0, 2.0, 0.3, 1.0, 80.0; ...
    8.0, 2.0, 0.3, 2.0, 5.0; ...
    16.0, 2.0, 0.3, 6.0, 120.0];
calibration.longitudinal_mpc.mv_weights = [ ...
    1.0, 0.2; ...
    1.0, 0.2; ...
    1.2, 0.05];
calibration.longitudinal_mpc.mv_rate_weights = [ ...
    2.0, 0.2; ...
    2.0, 0.2; ...
    3.0, 0.05];
calibration.lateral_mpc.output_weights = [5.0, 3.0, 3.0, 3.0];
calibration.lateral_mpc.mv_weights = [0.20, 0.20];
calibration.lateral_mpc.mv_rate_weights = [0.50, 0.50];
end
