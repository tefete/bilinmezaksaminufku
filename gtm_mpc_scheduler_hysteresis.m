function idx = gtm_mpc_scheduler_hysteresis(eas)
%GTM_MPC_SCHEDULER_HYSTERESIS Three-point EAS scheduler with hysteresis.
%
% Use the same idx for all of these paths:
%   1) Multiple MPC Controller switch input
%   2) measurement trim subtraction
%   3) reference trim subtraction
%   4) command trim-difference addition
%
% Breakpoints and thresholds are central calibrations. Hysteresis and dwell
% prevent scheduler chatter if this measured-EAS variant is enabled later.

%#codegen
persistent idx_prev pending_idx dwell_count

calibration = gtm_mpc_control_calibration();
pts = calibration.eas_schedule_kts;
thresholds = calibration.scheduler_thresholds_kts;
edge12 = thresholds(1);
edge23 = thresholds(2);
hys = 5.0;
dwell_samples = 20;

if isempty(idx_prev)
    [~, idx_prev] = min(abs(pts - eas));
    idx_prev = double(idx_prev);
    pending_idx = idx_prev;
    dwell_count = 0;
end

candidate = idx_prev;
switch idx_prev
    case 1
        if eas > edge12 + hys
            candidate = 2;
        end
    case 2
        if eas < edge12 - hys
            candidate = 1;
        elseif eas > edge23 + hys
            candidate = 3;
        end
    otherwise
        if eas < edge23 - hys
            candidate = 2;
        end
end

if candidate ~= idx_prev
    if candidate == pending_idx
        dwell_count = dwell_count + 1;
    else
        pending_idx = candidate;
        dwell_count = 1;
    end

    if dwell_count >= dwell_samples
        idx_prev = candidate;
        pending_idx = idx_prev;
        dwell_count = 0;
    end
else
    pending_idx = idx_prev;
    dwell_count = 0;
end

idx = double(idx_prev);
end
