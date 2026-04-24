function phi_slew_rate_dps = gtm_mpc_default_phi_slew_rate_dps
%GTM_MPC_DEFAULT_PHI_SLEW_RATE_DPS Default bank-angle command slew rate.
%
% This prefilter keeps roll-command aggressiveness in a Level-1-friendly
% range while preserving prompt command tracking. The value is maintained in
% gtm_mpc_control_calibration with the other supervisory calibrations.

calibration = gtm_mpc_control_calibration();
phi_slew_rate_dps = calibration.phi_slew_rate_dps;
end
