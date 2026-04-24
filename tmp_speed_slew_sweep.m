rates = [0.5, 0.6, 0.7, 0.8, 1.0];
thresholds = gtm_mpc_scheduler_thresholds();
highCmd = thresholds(2) + 1;

fprintf('rate finalTAS tasSettle tasOver peakTheta minTheta peakAlt expectedIdx\n');
for i = 1:numel(rates)
    S = load('mpc_data.mat');
    S.speed_slew_rate_ktsps = rates(i);
    tmpFile = [tempname, '.mat'];
    save(tmpFile, '-struct', 'S');

    warning('off', 'all');
    result = gtm_mpc_run_step_case(2, struct('tas_abs_kts', highCmd), ...
        40, 5, tmpFile);
    warning('on', 'all');
    metrics = result.metrics;

    fprintf('%.2f %.3f %.3f %.3f %.3f %.3f %.3f %d\n', ...
        rates(i), metrics.final_tas_error_kts, metrics.tas_settling_time_s, ...
        metrics.max_tas_overshoot_kts, metrics.peak_theta_delta_deg, ...
        metrics.min_theta_delta_deg, metrics.peak_alt_dev_ft, ...
        metrics.expected_scheduler_idx);

    delete(tmpFile);
end
