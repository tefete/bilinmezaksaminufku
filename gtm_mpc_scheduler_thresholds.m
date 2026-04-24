function thresholds_kts = gtm_mpc_scheduler_thresholds
%GTM_MPC_SCHEDULER_THRESHOLDS Scheduled-MPC command scheduler thresholds.
%
% The two thresholds partition the three trim regions defined by
% gtm_mpc_control_calibration().eas_schedule_kts.

%#codegen

calibration = gtm_mpc_control_calibration();
thresholds_kts = calibration.scheduler_thresholds_kts;
end
