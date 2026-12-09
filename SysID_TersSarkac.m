clear; clc; close all;

Ts = 0.004;
g  = 9.81;

%% 1. TEST 1: GERCEK PERIYOT, L_eff VE KURU SURTUNME (COULOMB) ANALIZI
raw_free = readmatrix('sysid_free.csv', 'FileType', 'text');
raw_free = raw_free(all(~isnan(raw_free), 2), :);
t_f   = raw_free(:, 1);
phi_f = raw_free(:, 2);

if std(phi_f(end-100:end)) < 0.005
    phi_f = phi_f - mean(phi_f(end-100:end));
else
    phi_f = phi_f - mean(phi_f);
end

[~, i0] = max(abs(phi_f(1:min(600, end))));
if phi_f(i0) < 0, phi_f = -phi_f; end
t_f   = t_f(i0:end) - t_f(i0);
phi_f = phi_f(i0:end);

% Gurultuye karsi minimum 0.50 sn (125 ornek) aralikli yerel tepe bulucu
min_dist = round(0.50 / Ts);
pk_idx = 1; % t=0 birakma tepesi
k = min_dist;
while k <= length(phi_f) - 2
    if phi_f(k) > 0.03 && phi_f(k) >= phi_f(k-1) && phi_f(k) >= phi_f(k+1)
        win_end = min(length(phi_f), k + round(0.15/Ts));
        [~, rel] = max(phi_f(k:win_end));
        pk = k + rel - 1;
        pk_idx(end+1) = pk; %#ok<SAGROW>
        k = pk + min_dist;
    else
        k = k + 1;
    end
end

amp_deg = rad2deg(phi_f(pk_idx));
if numel(pk_idx) >= 2
    T_avg       = mean(diff(t_f(pk_idx)));
    wn          = 2 * pi / T_avg;
    L_real      = g / (wn^2);
    drop_per_T  = mean(-diff(amp_deg));
    theta_f_deg = drop_per_T / 4;

    fprintf('=== DUZELTILMIS TEST 1 SONUCLARI ===\n');
    fprintf('Bulunan Tepeler (sn) : %s\n', mat2str(round(t_f(pk_idx)', 3)));
    fprintf('Tepe Genlikleri (deg): %s\n', mat2str(round(amp_deg', 1)));
    fprintf('Gercek Periyot T     = %.4f sn (f_n = %.3f Hz)\n', T_avg, wn/(2*pi));
    fprintf('Gercek L_eff         = %.4f m\n', L_real);
    fprintf('Kuru Surtunme Acisi  = %.2f deg (Ideal: < 0.5 deg)\n\n', theta_f_deg);
else
    L_real      = 0.220; % 33 cm homojen cubuk teorik degeri (2/3 * 0.33)
    theta_f_deg = NaN;
    fprintf('=== TEST 1 UYARI: Yeterli tepe bulunamadi, L_real = 0.220 m alindi ===\n\n');
end

figure('Name', 'Duzeltilmis Test 1');
plot(t_f, rad2deg(phi_f), 'b', 'LineWidth', 1.2); hold on;
plot(t_f(pk_idx), amp_deg, 'ro', 'MarkerFaceColor', 'r');
grid on; xlabel('Zaman (sn)'); ylabel('Aci (derece)');
title(sprintf('Gercek L_{eff} = %.3f m | Kuru Surtunme \\theta_f = %.2f^\\circ', L_real, theta_f_deg));

%% 2. TEST 2: GECIKMESIZ vs GECIKMELI KARSILASTIRMA
raw_id = readmatrix('sysid_forced.csv', 'FileType', 'text');
raw_id = raw_id(all(~isnan(raw_id), 2), :);
a_cmd  = raw_id(:, 2);
phi_id = raw_id(:, 3) - mean(raw_id(1:25, 3));
data_id = iddata(phi_id, a_cmd, Ts);

opt = tfestOptions('Display', 'off', 'InitialCondition', 'zero');
sys_0   = tfest(data_id, 2, 0, 0, opt);     % Gecikme 0 sabitli
sys_tau = tfest(data_id, 2, 0, NaN, opt);   % Serbest gecikme

fprintf('=== TEST 2 FIT KARSILASTIRMASI ===\n');
fprintf('Gecikme=0  Fit: %.1f %% | L=%.4f m | c=%.2f\n', ...
    sys_0.Report.Fit.FitPercent, g/(sys_0.Denominator(3)/sys_0.Denominator(1)), sys_0.Denominator(2)/sys_0.Denominator(1));
fprintf('Serbest    Fit: %.1f %% | tau=%.1f ms\n\n', ...
    sys_tau.Report.Fit.FitPercent, sys_tau.IODelay*1000);

%% 3. GERCEK L_eff ILE 4 DURUMLU LQR HESABI (k_i = 0)
c_use = 0.20; % Kuru surtunme k_omega'yi yapay dusurmesin diye gercekci viskoz deger
A_real = [0, 1, 0,        0;
          0, 0, 0,        0;
          0, 0, 0,        1;
          0, 0, g/L_real, -c_use];
B_real = [0; 1; 0; -1/L_real];

sys_d = c2d(ss(A_real, B_real, eye(4), 0), Ts);
K_soft  = dlqr(sys_d.A, sys_d.B, diag([30, 12, 150, 4]), 1.0);
K_tight = dlqr(sys_d.A, sys_d.B, diag([90, 20, 220, 4]), 1.0);

fprintf('=== 4 DURUMLU DLQR KAZANCLARI (k_i = 0) ===\n');
fprintf('LQR SET A: k_theta = %.2f | k_omega = %.2f | k_x = %.2f | k_v = %.2f\n', ...
    -K_soft(3), -K_soft(4), -K_soft(1), -K_soft(2));
fprintf('LQR SET B: k_theta = %.2f | k_omega = %.2f | k_x = %.2f | k_v = %.2f\n\n', ...
    -K_tight(3), -K_tight(4), -K_tight(1), -K_tight(2));

%% 4. 5 DURUMLU LQI HESABI (Konum Integratoru z = integral(x) -> k_i)
% Genisletilmis durum vektoru: X_lqi = [x; x_dot; theta; theta_dot; z],  z_dot = x
A_lqi = [A_real, zeros(4, 1);
         1, 0, 0, 0, 0];
B_lqi = [B_real; 0];

sys_lqi_d = c2d(ss(A_lqi, B_lqi, eye(5), 0), Ts);

% Q = diag([q_x, q_v, q_theta, q_omega, q_i])  (Not: k_i yaklasik sqrt(q_i / R) cikar)
K_lqi_soft  = dlqr(sys_lqi_d.A, sys_lqi_d.B, diag([30, 12, 150, 4,  6]), 1.0);
K_lqi_tight = dlqr(sys_lqi_d.A, sys_lqi_d.B, diag([80, 18, 220, 4, 20]), 1.0);

fprintf('=== KEIL WATCH 1 ICIN 5 DURUMLU LQI KAZANCLARI (k_i DAHIL) ===\n');
fprintf('LQI SET A (Yumusak - Once bunu dene):\n');
fprintf('  k_theta = %.2f | k_omega = %.2f | k_x = %.2f | k_v = %.2f | k_i = %.2f\n', ...
    -K_lqi_soft(3), -K_lqi_soft(4), -K_lqi_soft(1), -K_lqi_soft(2), -K_lqi_soft(5));

fprintf('LQI SET B (Siki merkez tutusu):\n');
fprintf('  k_theta = %.2f | k_omega = %.2f | k_x = %.2f | k_v = %.2f | k_i = %.2f\n', ...
    -K_lqi_tight(3), -K_lqi_tight(4), -K_lqi_tight(1), -K_lqi_tight(2), -K_lqi_tight(5));