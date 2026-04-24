function idx = gtm_mpc_scheduler_measured(eas)
%GTM_MPC_SCHEDULER_MEASURED Stateless three-point EAS scheduler.
%
% The scheduler stays stateless so the MATLAB Function block inside
% gtm_design can inherit sample time during setup/trimming compiles without
% hitting persistent-variable restrictions. Thresholds come from the central
% calibration so command-based and measured-EAS scheduler variants cannot
% drift apart.

%#codegen
thresholds_kts = gtm_mpc_scheduler_thresholds();

if eas < thresholds_kts(1)
    idx = 1;
elseif eas < thresholds_kts(2)
    idx = 2;
else
    idx = 3;
end

idx = double(idx);
end
