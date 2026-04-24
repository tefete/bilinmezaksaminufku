function idx = gtm_mpc_scheduler_command(ktas_cmd_abs)
%GTM_MPC_SCHEDULER_COMMAND Stateless command-based scheduler.
%
% This scheduler is intentionally not driven by measured EAS. Measured-EAS
% scheduling closes an extra hybrid feedback loop:
%
%   control -> airspeed -> scheduler -> controller/trim coordinates
%
% Around a switching boundary that loop can create chatter or a limit
% cycle. For tracking commands, select the operating region from the
% commanded absolute speed instead.
%
% Thresholds come from gtm_mpc_control_calibration. They are deliberately
% wider than the nearest-neighbor trim midpoints so moderate commands around
% the 95-kts trim stay on idx=2. Boundary scenarios in the nonlinear audit
% verify both retention and transition behavior.

%#codegen

thresholds_kts = gtm_mpc_scheduler_thresholds();

if ktas_cmd_abs < thresholds_kts(1)
    idx = 1;
elseif ktas_cmd_abs < thresholds_kts(2)
    idx = 2;
else
    idx = 3;
end

idx = double(idx);
end
