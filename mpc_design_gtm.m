%% mpc_design_gtm.m  (düzeltilmiş tam sürüm)
%  GTM_T2 için Gain-Scheduled Decoupled MPC
%  Çalıştırmadan önce: >> setup
clear; clc;

% Bu script plant'i trim/linearize ederek MPC nesnelerini üretir. Artık
% gtm_design içinde aktif MPC blokları olduğu için, tasarım sırasında bu
% alt sistemi geçici olarak comment'e almak gerekir; aksi halde model
% compile olurken henuz oluşturulmamış MPC_LON/MPC_LAT değişkenlerini arar.
mpc_subsystem = 'gtm_design/Input Generator/Subsystem1';
mpc_subsystem_comment_state = '';
mpc_subsystem_changed = false;
if bdIsLoaded('gtm_design')
    try
        mpc_subsystem_comment_state = get_param(mpc_subsystem, 'Commented');
        if ~strcmp(mpc_subsystem_comment_state, 'on')
            set_param(mpc_subsystem, 'Commented', 'on');
            mpc_subsystem_changed = true;
            fprintf('MPC alt sistemi tasarim icin gecici olarak comment edildi.\n');
        end
    catch ME
        warning('gtm_mpc:design:commentFailed', ...
            'MPC alt sistemi comment edilemedi: %s', ME.message);
    end
end

try

%% ─────────────────────────────────────────────
%  1) Trim Noktaları
% ──────────────────────────────────────────────
calibration = gtm_mpc_control_calibration();
eas_pts  = calibration.eas_schedule_kts;
gamma_pt = 0;

fprintf('\n=== GTM_T2 MPC Trim Hesaplama ===\n');

TD = repmat(struct( ...
    'sys_lon', [], ...
    'sys_lat', [], ...
    'eas', NaN, ...
    'tas', NaN, ...
    'alpha_trim', NaN, ...
    'beta_trim', NaN, ...
    'theta_trim', NaN, ...
    'phi_trim', NaN, ...
    'p_trim', NaN, ...
    'q_trim', NaN, ...
    'r_trim', NaN, ...
    'altitude', NaN, ...
    'elevator', NaN, ...
    'aileron', NaN, ...
    'rudder', NaN, ...
    'throttle', NaN, ...
    'MWS', []), 1, numel(eas_pts));

for k = 1:length(eas_pts)
    fprintf('\nNokta %d: EAS = %g kts\n', k, eas_pts(k));
    loadmws(init_design('GTM_T2'), 'gtm_design');

    [MWS, ~, Tc, Err] = trimgtm( ...
        struct('eas', eas_pts(k), 'gamma', gamma_pt), 'elev', 0);

    if Err > 1e-2
        warning('Nokta %d trim hatasi: %e', k, Err);
    end
    loadmws(MWS, 'gtm_design');

    warning('off', 'Simulink:tools:dlinmodIgnoreDiscreteStates');
    [sys_full, ~, ~] = linmodel(MWS, 1);
    warning('on',  'Simulink:tools:dlinmodIgnoreDiscreteStates');

    % ── Boyuna: [tas,alpha,q,theta,Alt] × [ele, thr_sym] ─────
    % vabflag=1 çıkış sırası: tas(1) alpha(2) beta(3) p(4) q(5) r(6)
    %                          Lat(7) Lon(8)   Alt(9) phi(10) theta(11) psi(12)
    sys_lon_raw = sys_full([1 2 5 11 9], [1 8 9]);

    % L+R throttle → tek simetrik kanal
    sys_lon_2u      = sys_lon_raw(:, 1:2);
    sys_lon_2u.B(:,2) = sys_lon_raw.B(:,2) + sys_lon_raw.B(:,3);
    sys_lon_2u.D(:,2) = sys_lon_raw.D(:,2) + sys_lon_raw.D(:,3);

    % ── Enine: [beta,p,r,phi] × [ail, rud] ──────────────────
    sys_lat_raw = sys_full([3 4 6 10], [2 3]);

    % ── minreal: gözlemlenemeyen/ulaşılamaz durumları temizle ─
    TD(k).sys_lon = minreal(sys_lon_2u,  1e-4, false);
    TD(k).sys_lat = minreal(sys_lat_raw, 1e-4, false);

    fprintf('  Boyuna: %d durum (minreal sonrasi)  |  Enine: %d durum\n', ...
        order(TD(k).sys_lon), order(TD(k).sys_lat));

    % Trim değerleri. Bu tablo Simulink tarafındaki üç adaptörün
    % ortak işletim noktası kaynağıdır: measurement, reference, command.
    TD(k).eas        = Tc.eas;
    TD(k).tas        = Tc.tas;
    TD(k).alpha_trim = Tc.alpha;
    TD(k).beta_trim  = Tc.beta;
    TD(k).theta_trim = Tc.pitch;
    TD(k).phi_trim   = Tc.roll;
    TD(k).p_trim     = Tc.pdeg;
    TD(k).q_trim     = Tc.qdeg;
    TD(k).r_trim     = Tc.rdeg;
    TD(k).altitude   = Tc.altitude;
    TD(k).elevator   = Tc.elevator;
    TD(k).aileron    = Tc.aileron;
    TD(k).rudder     = Tc.rudder;
    TD(k).throttle   = Tc.throttle;
    TD(k).MWS        = MWS;

    fprintf('  ele=%.2f  ail=%.2f  thr=%.1f\n', ...
        Tc.elevator, Tc.aileron, Tc.throttle);
end

%% ─────────────────────────────────────────────
%  2) MPC Hiperparametreleri
% ──────────────────────────────────────────────
Ts = 0.05;

% Longitudinal altitude dynamics change markedly across the envelope.
% A single short horizon that behaves acceptably at 95 kts largely ignores
% altitude at the edge trim points, so use schedule-aware prediction
% horizons and weights for the longitudinal channel.
Np_lon = [300, 200, 240];
Nc_lon = [20, 20, 15];
altitude_slew_schedule_ftps = calibration.altitude_slew_schedule_ftps;
speed_slew_rate_ktsps = calibration.speed_slew_rate_ktsps;
phi_slew_rate_dps = calibration.phi_slew_rate_dps;
lon_calibration = calibration.longitudinal_mpc;
lat_calibration = calibration.lateral_mpc;

% The lateral channel already behaves well with the shorter horizon.
Np_lat = 100;
Nc_lat = 15;

% MPC maliyet fonksiyonu farklı fiziksel birimleri doğrudan kareler.
% Bu yüzden ft/s, ft ve rad büyüklüklerini aynı sayısal ölçeğe taşımak
% kritik. Aksi halde 1 deg theta hatası (0.017 rad), 5 kt hız hatasına
% veya 25 ft irtifa hatasına göre neredeyse görünmez kalır.
lon_ov_scale = [5*1.6878, pi/180, 5*pi/180, pi/180, 25];
lon_mv_scale = [5, 10];
lat_ov_scale = [pi/180, 10*pi/180, 10*pi/180, 5*pi/180];
lat_mv_scale = [5, 5];

lon_ov_weights = lon_calibration.output_weights;
lon_mv_weights = lon_calibration.mv_weights;
lon_mv_rate_weights = lon_calibration.mv_rate_weights;

%% ─────────────────────────────────────────────
%  3) MPC Nesneleri — Envelope-Aware Tuning
% ──────────────────────────────────────────────
MPC_LON = cell(1, length(eas_pts));
MPC_LAT = cell(1, length(eas_pts));

for k = 1:length(eas_pts)
    % ══ BOYUNA MPC ════════════════════════════
    plant_lon_d = c2d(TD(k).sys_lon, Ts, 'zoh');
    mpc_lon = mpc(plant_lon_d, Ts, Np_lon(k), Nc_lon(k));

    for i = 1:numel(lon_ov_scale)
        mpc_lon.OV(i).ScaleFactor = lon_ov_scale(i);
    end
    for i = 1:numel(lon_mv_scale)
        mpc_lon.MV(i).ScaleFactor = lon_mv_scale(i);
    end

% 120-kts ailesi icin row-3 tune, scheduler handoff ve yuksek-hiz irtifa
% adimi ayni anda degerlendirilerek secildi. Son ayar, onceki tasarimdaki
% boundary pitch sivriligini bastirirken yuksek-hiz irtifa komutunda enerji
% dagilimini toparliyor. Bu nedenle row-3 TAS/theta/altitude cezalari ve
% edge-trim altitude shaping hizi artik merkezi kalibrasyondan geliyor.
    mpc_lon.Weights.OutputVariables = lon_ov_weights(k, :);
    mpc_lon.Weights.ManipulatedVariables = lon_mv_weights(k, :);
    mpc_lon.Weights.ManipulatedVariablesRate = lon_mv_rate_weights(k, :);

    % Kısıtlar
    mpc_lon.MV(1).Min     = -30 - TD(k).elevator;
    mpc_lon.MV(1).Max     =  30 - TD(k).elevator;
    mpc_lon.MV(1).RateMin = -20 * Ts;
    mpc_lon.MV(1).RateMax =  20 * Ts;
    mpc_lon.MV(2).Min     =   0 - TD(k).throttle;
    mpc_lon.MV(2).Max     = 100 - TD(k).throttle;
    mpc_lon.MV(2).RateMin = -30 * Ts;
    mpc_lon.MV(2).RateMax =  30 * Ts;
    
    MPC_LON{k} = mpc_lon;
    
    % ══ ENINE MPC ═════════════════════════════
    plant_lat_d = c2d(TD(k).sys_lat, Ts, 'zoh');
    mpc_lat = mpc(plant_lat_d, Ts, Np_lat, Nc_lat);

    for i = 1:numel(lat_ov_scale)
        mpc_lat.OV(i).ScaleFactor = lat_ov_scale(i);
    end
    for i = 1:numel(lat_mv_scale)
        mpc_lat.MV(i).ScaleFactor = lat_mv_scale(i);
    end
    
    % The nonlinear trim-hold audit showed the previous lateral design was
    % not unstable in the linear MPC sense, but it was driving a sustained
    % lateral-directional limit cycle in the full aircraft. Increase beta,
    % p, and r damping relative to phi and penalize control motion enough
    % to suppress the self-excited oscillation without sacrificing bank
    % command tracking.
    mpc_lat.Weights.OutputVariables          = lat_calibration.output_weights;
    mpc_lat.Weights.ManipulatedVariables     = lat_calibration.mv_weights;
    mpc_lat.Weights.ManipulatedVariablesRate = lat_calibration.mv_rate_weights;
    
    % Kısıtlar (Sabit bırakıldı)
    mpc_lat.MV(1).Min     = -20 - TD(k).aileron;
    mpc_lat.MV(1).Max     =  20 - TD(k).aileron;
    mpc_lat.MV(1).RateMin = -15 * Ts;   
    mpc_lat.MV(1).RateMax =  15 * Ts;
    mpc_lat.MV(2).Min     = -30 - TD(k).rudder;
    mpc_lat.MV(2).Max     =  30 - TD(k).rudder;
    mpc_lat.MV(2).RateMin = -15 * Ts;
    mpc_lat.MV(2).RateMax =  15 * Ts;
    
    MPC_LAT{k} = mpc_lat;
end
%% ─────────────────────────────────────────────
%  4) Doğrulama — 15 saniyelik simülasyon
% ──────────────────────────────────────────────
k_nom  = 2;
N_sim  = 300;          % 300 × 0.05s = 15 saniye
t_vec  = (0:N_sim-1)' * Ts;

r_lon        = zeros(N_sim, 5);
r_lon(:, 5)  = 50;     % +50 ft Alt

r_lat        = zeros(N_sim, 4);
r_lat(:, 4)  = 15*pi/180;     % +15 deg phi (MPC modeli rad bekliyor)

fprintf('Boyuna sim (15s)...\n');
[y_lon, t_lon, u_lon] = sim(MPC_LON{k_nom}, N_sim, r_lon);

fprintf('Enine sim (15s)...\n');
[y_lat, t_lat, u_lat] = sim(MPC_LAT{k_nom}, N_sim, r_lat);

% ── Boyuna grafikler ──────────────────────────
figure('Name','Boyuna MPC +50ft (15s)', 'NumberTitle','off');
subplot(3,1,1);
plot(t_lon, y_lon(:,5),'b', t_lon, r_lon(:,5),'r--','LineWidth',1.2);
legend('Alt sim','Ref'); grid on;
ylabel('Alt perturb. [ft]');
title('Boyuna MPC — +50 ft (95 kts)');

subplot(3,1,2);
plot(t_lon, y_lon(:,1),'b','LineWidth',1.2); grid on;
ylabel('TAS perturb. [ft/s]');

subplot(3,1,3);
plot(t_lon, u_lon(:,1),'b', t_lon, u_lon(:,2),'r','LineWidth',1.2);
legend('\delta_e','\delta_T'); grid on;
ylabel('[deg / %]'); xlabel('Zaman [s]');

% ── Enine grafikler ───────────────────────────
figure('Name','Enine MPC +15deg (15s)', 'NumberTitle','off');
subplot(3,1,1);
plot(t_lat, y_lat(:,4)*180/pi,'b', t_lat, r_lat(:,4)*180/pi,'r--','LineWidth',1.2);
legend('\phi','\phi_{ref}'); grid on;
ylabel('\phi perturb. [deg]');
title('Enine MPC — +15° roll (95 kts)');

subplot(3,1,2);
plot(t_lat, y_lat(:,1)*180/pi,'b','LineWidth',1.2); grid on;
ylabel('\beta perturb. [deg]');

subplot(3,1,3);
plot(t_lat, u_lat(:,1),'b', t_lat, u_lat(:,2),'r','LineWidth',1.2);
legend('\delta_a','\delta_r'); grid on;
ylabel('[deg]'); xlabel('Zaman [s]');

%% ─────────────────────────────────────────────
%  5) Kaydet
% ──────────────────────────────────────────────
Ts_mpc    = Ts;
eas_sched = eas_pts;
base_idx  = find(eas_sched == 95, 1);
if isempty(base_idx)
    base_idx = ceil(numel(eas_sched)/2);
end
save('mpc_data.mat', 'MPC_LON', 'MPC_LAT', 'TD', 'Ts_mpc', 'eas_sched', ...
    'base_idx', 'altitude_slew_schedule_ftps', 'speed_slew_rate_ktsps', ...
    'phi_slew_rate_dps', 'calibration');
fprintf('\nmpc_data.mat kaydedildi.\n');
gtm_mpc_prepare_model('gtm_design', 'mpc_data.mat');
fprintf('MPC verisi base workspace''e yuklendi ve blok baslangic ayarlari guncellendi.\n');

nominal_idx = base_idx;
loadmws(TD(nominal_idx).MWS, 'gtm_design');
fprintf('gtm_design model workspace nominal %g kts trim noktasina alindi.\n', ...
    TD(nominal_idx).eas);

restore_mpc_comment_state(mpc_subsystem, mpc_subsystem_comment_state, mpc_subsystem_changed);

catch ME
    restore_mpc_comment_state(mpc_subsystem, mpc_subsystem_comment_state, mpc_subsystem_changed);
    rethrow(ME);
end

function restore_mpc_comment_state(block_path, old_state, changed)
if changed && ~isempty(old_state) && bdIsLoaded('gtm_design')
    try
        set_param(block_path, 'Commented', old_state);
        fprintf('MPC alt sistemi eski comment durumuna geri alindi.\n');
    catch ME
        warning('gtm_mpc:design:restoreCommentFailed', ...
            'MPC alt sistemi eski comment durumuna alinamadi: %s', ME.message);
    end
end
end
