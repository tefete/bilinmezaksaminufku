function results = gtm_mpc_local_validation(mpcDataFile, idx)
%GTM_MPC_LOCAL_VALIDATION Offline local checks for one scheduled MPC.
%
% This function tests the MPC object itself, before the nonlinear Simulink
% plant is involved. If theta does not move here, the MPC formulation is the
% problem. If theta moves here but not in gtm_design, the Simulink adapter or
% port wiring is the problem.

if nargin < 1 || isempty(mpcDataFile)
    mpcDataFile = 'mpc_data.mat';
end
if nargin < 2 || isempty(idx)
    idx = 2;
end

data = load(mpcDataFile);
MPC_LON = data.MPC_LON;
Ts = data.Ts_mpc;

N = round(60/Ts);
cases = struct( ...
    'name', {'tas_plus_5', 'tas_minus_5', 'theta_plus_1', 'theta_minus_1', 'alt_plus_25', 'alt_minus_25'}, ...
    'channel', {1, 1, 4, 4, 5, 5}, ...
    'amplitude', {5*1.6878, -5*1.6878, pi/180, -pi/180, 25, -25});

results = struct();

fprintf('\n=== Local MPC validation: idx %d ===\n', idx);
fprintf('case              channel     ref_amp       final_y       peak_abs_u1   peak_abs_u2\n');

for i = 1:numel(cases)
    r = zeros(N, 5);
    r(:, cases(i).channel) = cases(i).amplitude;
    [y, t, u] = sim(MPC_LON{idx}, N, r);

    results.(cases(i).name).t = t;
    results.(cases(i).name).y = y;
    results.(cases(i).name).u = u;
    results.(cases(i).name).ref = r;

    final_y = y(end, cases(i).channel);
    peak_u = max(abs(u), [], 1);
    fprintf('%-17s %7d %11.4g %13.4g %13.4g %13.4g\n', ...
        cases(i).name, cases(i).channel, cases(i).amplitude, ...
        final_y, peak_u(1), peak_u(2));
end

figure('Name', sprintf('Local MPC validation idx %d', idx), 'NumberTitle', 'off');

subplot(3, 1, 1);
plot(results.tas_plus_5.t, results.tas_plus_5.y(:,1)/1.6878, ...
     results.tas_plus_5.t, results.tas_plus_5.ref(:,1)/1.6878, '--', ...
     results.tas_minus_5.t, results.tas_minus_5.y(:,1)/1.6878, ...
     results.tas_minus_5.t, results.tas_minus_5.ref(:,1)/1.6878, '--');
grid on;
ylabel('TAS perturb [kts]');
legend('+5 y', '+5 ref', '-5 y', '-5 ref');

subplot(3, 1, 2);
plot(results.theta_plus_1.t, results.theta_plus_1.y(:,4)*180/pi, ...
     results.theta_plus_1.t, results.theta_plus_1.ref(:,4)*180/pi, '--', ...
     results.theta_minus_1.t, results.theta_minus_1.y(:,4)*180/pi, ...
     results.theta_minus_1.t, results.theta_minus_1.ref(:,4)*180/pi, '--');
grid on;
ylabel('theta perturb [deg]');
legend('+1 y', '+1 ref', '-1 y', '-1 ref');

subplot(3, 1, 3);
plot(results.alt_plus_25.t, results.alt_plus_25.y(:,5), ...
     results.alt_plus_25.t, results.alt_plus_25.ref(:,5), '--', ...
     results.alt_minus_25.t, results.alt_minus_25.y(:,5), ...
     results.alt_minus_25.t, results.alt_minus_25.ref(:,5), '--');
grid on;
ylabel('Alt perturb [ft]');
xlabel('Time [s]');
legend('+25 y', '+25 ref', '-25 y', '-25 ref');

end
