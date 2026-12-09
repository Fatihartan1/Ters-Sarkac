    clear; clc; close all;

%% 1. GERCEK DONANIM SWING-UP CSV KAYDINI OKU
M = readmatrix('hw_swingup.csv');
M = M(all(~isnan(M), 2), :);

t      = M(:,1);
x_mm   = M(:,2);
th_raw = M(:,3);   % [-180 .. +180] deg
u_ms2  = M(:,4);

dt    = median(diff(t));   % 0.008 sn (125 Hz)
g     = 9.81;
L_eff = 0.220;

%% 2. ACIYI SUREKLI HALE GETIR (UNWRAP) VE ENERJIYI HESAPLA
% +/-180 deg gecisindeki dikey cizgileri kaldir ve son denge noktasini 0 deg yap
th_rad_u = unwrap(deg2rad(th_raw));
n_tail   = min(125, floor(length(t)/4));
k_turn   = round(mean(th_rad_u(end-n_tail+1:end)) / (2*pi));
th_rad_u = th_rad_u - k_turn * 2*pi;
th_deg_u = rad2deg(th_rad_u);

% Acisal hiz (hafif 3-nokta ortalama ile kuantalama temizligi) ve normalize enerji
omega_rad = movmean(gradient(th_rad_u, dt), 3);
E_norm    = 0.5 * (L_eff / g) * (omega_rad.^2) + (cos(th_rad_u) - 1);

%% 3. KALKIS, YAKALAMA VE OTURMA METRIKLERI
i_start = find(abs(u_ms2) > 0.5, 1, 'first');
if isempty(i_start), i_start = 1; end
t_start = t(i_start);

% Son kez +/-15 deg yakalama penceresinin disinda oldugu andan bir sonraki ornek
i_last_out = find(abs(th_deg_u) > 15.0, 1, 'last');
if isempty(i_last_out) || (i_last_out >= length(t))
    i_catch = NaN;
    t_catch = NaN;
    t_swing = NaN;
    t_settle_x = NaN;
else
    i_catch = i_last_out + 1;
    t_catch = t(i_catch);
    t_swing = t_catch - t_start;

    % Yakalama sonrasi konumun +/-5 mm bandina oturma suresi
    idx_post = (i_catch:length(t))';
    i_x_out  = find(abs(x_mm(idx_post)) > 5.0, 1, 'last');
    if isempty(i_x_out)
        t_settle_x = 0;
    elseif i_x_out == length(idx_post)
        t_settle_x = NaN;
    else
        t_settle_x = t(idx_post(i_x_out)) - t_catch;
    end
end

fprintf('=== GERCEK DONANIM SWING-UP -> YAKALAMA -> DENGELEME ===\n');
fprintf('  Kalkis baslangici (t_start)    : %.2f sn\n', t_start);
fprintf('  Tepe yakalama ani (t_catch)    : %.2f sn\n', t_catch);
fprintf('  Toplam Swing-Up suresi         : %.2f sn\n', t_swing);
fprintf('  Yakalama sonrasi oturma (+/-5mm): %.2f sn\n', t_settle_x);
fprintf('  Maksimum ray kullanimi         : %.1f mm (Soft limit: 175 mm)\n', max(abs(x_mm)));
fprintf('  Maksimum tepe ivme             : %.2f m/sn^2 (Limit: 7.0 m/sn^2)\n', max(abs(u_ms2)));
fprintf('  Son 2 sn durgun hal |aci| ort. : %.2f deg\n', mean(abs(th_deg_u(t >= t(end)-2))));

%% 4. RAPOR GRAFIGI (4 ALT GRAFIK - 300 DPI)
f = figure('Name', 'Gercek Donanim: Swing-Up, Yakalama ve Dengeleme', ...
           'Color', 'w', 'Position', [80 60 950 820]);

% 1) Sarkac Acisi
subplot(4,1,1);
plot(t, th_deg_u, 'b', 'LineWidth', 1.4); hold on;
yline(0, 'k:', 'LineWidth', 1.0);
yline(15, 'g--', 'LineWidth', 0.9); yline(-15, 'g--', 'LineWidth', 0.9);
xline(t_start, 'k--', 'Kalkis', 'LabelOrientation', 'horizontal', 'LineWidth', 1.0);
if ~isnan(t_catch)
    xline(t_catch, 'r--', 'Yakalama (LQI)', 'LabelOrientation', 'horizontal', 'LineWidth', 1.2);
end
grid on; ylabel('Aci (deg)');
title('Gercek Donanim Swing-Up, Tepe Yakalama ve Dengeleme Tepkisi');

% 2) Normalize Enerji
subplot(4,1,2);
plot(t, E_norm, 'Color', [0.85 0.33 0.10], 'LineWidth', 1.4); hold on;
yline(0, 'k:', 'E = 0 (Tepe)', 'LineWidth', 1.0);
xline(t_start, 'k--', 'LineWidth', 1.0);
if ~isnan(t_catch), xline(t_catch, 'r--', 'LineWidth', 1.2); end
grid on; ylabel('E_{norm}'); ylim([-2.2 0.4]);

% 3) Araba Konumu
subplot(4,1,3);
plot(t, x_mm, 'b', 'LineWidth', 1.4); hold on;
yline(175, 'r:', 'Soft Limit', 'LineWidth', 0.9);
yline(-175, 'r:', 'LineWidth', 0.9);
xline(t_start, 'k--', 'LineWidth', 1.0);
if ~isnan(t_catch), xline(t_catch, 'r--', 'LineWidth', 1.2); end
grid on; ylabel('Konum (mm)'); ylim([-200 200]);

% 4) Ivme Komutu
subplot(4,1,4);
plot(t, u_ms2, 'Color', [0.1 0.5 0.1], 'LineWidth', 1.1); hold on;
xline(t_start, 'k--', 'LineWidth', 1.0);
if ~isnan(t_catch), xline(t_catch, 'r--', 'LineWidth', 1.2); end
grid on; xlabel('Zaman (sn)'); ylabel('Ivme (m/sn^2)');

exportgraphics(f, 'Fig3_Donanim_SwingUp.png', 'Resolution', 300);
fprintf('Grafik "Fig3_Donanim_SwingUp.png" (300 DPI) olarak kaydedildi.\n');