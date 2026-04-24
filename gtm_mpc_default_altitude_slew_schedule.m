function altitude_slew_schedule_ftps = gtm_mpc_default_altitude_slew_schedule
%GTM_MPC_DEFAULT_ALTITUDE_SLEW_SCHEDULE Default altitude command slew schedule.
%
% The schedule is indexed with the active MPC region. Values are maintained
% in gtm_mpc_control_calibration so design, model-prep, and tests cannot
% drift apart.

calibration = gtm_mpc_control_calibration();
altitude_slew_schedule_ftps = calibration.altitude_slew_schedule_ftps;
end
