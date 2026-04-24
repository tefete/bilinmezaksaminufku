function speed_slew_rate_ktsps = gtm_mpc_default_speed_slew_rate_ktsps
%GTM_MPC_DEFAULT_SPEED_SLEW_RATE_KTSPS Default KTAS command slew rate.
%
% A global TAS command prefilter avoids abrupt controller/scheduler jumps
% without creating an algebraic loop around the active trim index. The
% value is maintained in gtm_mpc_control_calibration so the design script,
% model-prep helper, and regression tests share one source.

calibration = gtm_mpc_control_calibration();
speed_slew_rate_ktsps = calibration.speed_slew_rate_ktsps;
end
