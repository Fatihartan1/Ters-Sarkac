clear; clc; close all;

%% ORTAK SISTEM VE KONTROLCU PARAMETRELERI (Guncel SysID + Kutup Yerlestirme)
p.g         = 9.81;
p.L_eff     = 0.220;
p.c_damp    = 0.20;
p.Ts        = 0.004;            % 250 Hz
p.d_alpha   = 0.18;             % Ts = 4 ms icin turev filtresi katsayisi
p.tau_f     = -p.Ts / log(1 - p.d_alpha); % Kesin filtre zaman sabiti (~20.16 ms)
p.d_theta   = 2*pi / 10000;     % Koyo 2500 PPR * 4x
p.a_max     = 7.0;
p.v_max     = 0.55;
p.int_lim   = 1.60;

% 5-Durumlu LQI (STM32 ctrl_mode = 0)
p.k_theta   = 42.76; p.k_omega = 6.00;
p.k_x       =  8.03; p.k_v     = 7.86; p.k_i = 2.35;

% 5-Durumlu Kaskad PID (Kutup Yerlestirme, STM32 ctrl_mode = 1)
p.pid_th_kp = 59.31; p.pid_th_kd = 6.56;
p.pid_x_kp  = 0.275; p.pid_x_kd  = 0.250; p.pid_x_ki = 0.070;
p.max_ref   = deg2rad(6.0);

% 5-Durumlu surekli durum-uzayi: x_5 = [x, v, theta, omega, z_int]'
A4 = [0 1 0 0; 0 0 0 0; 0 0 0 1; 0 0 p.g/p.L_eff -p.c_damp];
B4 = [0; 1; 0; -1/p.L_eff];
A5 = [A4, zeros(4,1); 1, 0, 0, 0, 0];
B5 = [B4; 0];

% Pozitif geri besleme kazanc vektorleri: [k_x, k_v, k_theta, k_omega, k_i]
G_lqi = [p.k_x, p.k_v, p.k_theta, p.k_omega, p.k_i];
G_pid = [p.pid_th_kp*p.pid_x_kp, p.pid_th_kp*p.pid_x_kd, ...
         p.pid_th_kp, p.pid_th_kd, p.pid_th_kp*p.pid_x_ki];

excel_file = 'Teorik_Analiz_Metrikler.xlsx';
if isfile(excel_file), delete(excel_file); end

%% ========================================================================
%  TEST 1: FILTRELI z-DUZLEMI KUTUP HARITASI VE KARARLILIK PAYLARI (250 Hz)
%  ========================================================================
[poles_lqi, L_lqi, m_lqi] = build_filtered_loop(A5, B5, G_lqi, p.Ts, p.d_alpha);
[poles_pid, L_pid, m_pid] = build_filtered_loop(A5, B5, G_pid, p.Ts, p.d_alpha);

[gmL_lqi, gmU_lqi, pm_lqi, dmS_lqi, dmMs_lqi] = extract_margins(m_lqi, poles_lqi, p.Ts);
[gmL_pid, gmU_pid, pm_pid, dmS_pid, dmMs_pid] = extract_margins(m_pid, poles_pid, p.Ts);

T1 = table({'5-Durumlu LQI (Filtreli)'; '5-Durumlu Kaskad PID (Filtreli)'}, ...
           round([max(abs(poles_lqi)); max(abs(poles_pid))], 4), ...
           round([gmL_lqi;  gmL_pid],  2), ...
           round([gmU_lqi;  gmU_pid],  2), ...
           round([pm_lqi;   pm_pid],   2), ...
           round([dmS_lqi;  dmS_pid],  2), ...
           round([dmMs_lqi; dmMs_pid], 2), ...
           'VariableNames', {'Kontrolcu', 'Maks_Kutup_Modulu', ...
           'Alt_Kazanc_Payi_dB', 'Ust_Kazanc_Payi_dB', 'Faz_Payi_deg', ...
           'Gecikme_Payi_ornek', 'Gecikme_Payi_ms'});

fprintf('\n=== TEST 1: FILTRELI AYRIK ZAMANLI KARARLILIK PAYLARI (Ts = 4 ms, tau_f = %.2f ms) ===\n', ...
        p.tau_f * 1000);
disp(T1);
writetable(T1, excel_file, 'Sheet', 'Test1_Kararlilik_Paylari');

% Figur 5: Sol ust tam birim cember, sol alt (1,0) yakinlastirma, sag Bode
f5 = figure('Name', 'Test 1: Filtreli z-Duzlemi Kutuplari ve Bode', 'Color', 'w', ...
            'Position', [70 60 1160 680]);

% Sol ust: Tum kapali cevrim kutuplari (hizli filtre kutbu dahil)
subplot(2,2,1); hold on; grid on; axis equal;
ang_full = linspace(0, 2*pi, 400);
plot(cos(ang_full), sin(ang_full), 'k--', 'LineWidth', 1.1);
plot(real(poles_lqi), imag(poles_lqi), 'bo', 'MarkerSize', 7, 'LineWidth', 1.6);
plot(real(poles_pid), imag(poles_pid), 'rx', 'MarkerSize', 8, 'LineWidth', 1.6);
xlim([0.45 1.05]); ylim([-0.30 0.30]);
xlabel('Re(z)'); ylabel('Im(z)');
title('Tum Kapali Cevrim Kutuplari (Filtre Kutbu Dahil)');
legend('Birim Cember', 'LQI', 'Kaskad PID', 'Location', 'northwest');

% Sol alt: Yavas ve baskin kutuplar yakinlastirma
subplot(2,2,3); hold on; grid on; axis equal;
ang_z = linspace(-0.25, 0.25, 300);
plot(cos(ang_z), sin(ang_z), 'k--', 'LineWidth', 1.1);
plot(real(poles_lqi), imag(poles_lqi), 'bo', 'MarkerSize', 8, 'LineWidth', 1.7);
plot(real(poles_pid), imag(poles_pid), 'rx', 'MarkerSize', 9, 'LineWidth', 1.7);
xlim([0.88 1.01]); ylim([-0.08 0.08]);
xlabel('Re(z)'); ylabel('Im(z)');
title(sprintf('Yakinlastirma (1,0) | max|z|: LQI=%.4f, PID=%.4f', ...
              max(abs(poles_lqi)), max(abs(poles_pid))));

% Sag sutun: Acik cevrim Bode (filtreli)
w = logspace(-1, log10(pi/p.Ts * 0.99), 1000);
[mag_lqi, ph_lqi] = bode(L_lqi, w); mag_lqi = 20*log10(squeeze(mag_lqi)); ph_lqi = squeeze(ph_lqi);
[mag_pid, ph_pid] = bode(L_pid, w); mag_pid = 20*log10(squeeze(mag_pid)); ph_pid = squeeze(ph_pid);

subplot(2,2,2);
semilogx(w, mag_lqi, 'b', 'LineWidth', 1.5); hold on;
semilogx(w, mag_pid, 'r', 'LineWidth', 1.5);
yline(0, 'k:', 'LineWidth', 1.0); grid on;
ylabel('Genlik (dB)');
title(sprintf('Filtreli Bode | PM: %.1f^o / %.1f^o | DM: %.1f / %.1f ms', ...
              pm_lqi, pm_pid, dmMs_lqi, dmMs_pid));
legend('LQI', 'Kaskad PID', 'Location', 'northeast');
if max(ph_lqi) > 0, ph_lqi = ph_lqi - 360; end
if max(ph_pid) > 0, ph_pid = ph_pid - 360; end
subplot(2,2,4);
semilogx(w, ph_lqi, 'b', 'LineWidth', 1.5); hold on;
semilogx(w, ph_pid, 'r', 'LineWidth', 1.5);
yline(-180, 'k:', 'LineWidth', 1.0); grid on;
xlabel('Frekans (rad/sn)'); ylabel('Faz (deg)');

exportgraphics(f5, 'Fig5_Kutup_ve_Bode.png', 'Resolution', 300);

%% ========================================================================
%  TEST 2: INTEGRAL KAPALI (k_i = 0) vs LQI vs KASKAD PID (+1.5 deg OFSET)
%  ========================================================================
th_off_deg = 1.5;
T_off      = 15.0;

sim_ki0_off = run_nl_sim('KI0', p, T_off, 0.0, th_off_deg);
sim_lqi_off = run_nl_sim('LQI', p, T_off, 0.0, th_off_deg);
sim_pid_off = run_nl_sim('PID', p, T_off, 0.0, th_off_deg);

x_ss_teorik = -(p.k_theta / p.k_x) * deg2rad(th_off_deg) * 1000;

T2 = table({'Integral Kapali (k_i = 0)'; '5-Durumlu LQI (k_i = 2.35)'; '5-Durumlu Kaskad PID (k_i = 0.070)'}, ...
           round([sim_ki0_off.x_mm(end); sim_lqi_off.x_mm(end); sim_pid_off.x_mm(end)], 2), ...
           round([max(abs(sim_ki0_off.x_mm)); max(abs(sim_lqi_off.x_mm)); max(abs(sim_pid_off.x_mm))], 2), ...
           round([sim_ki0_off.z_int(end); sim_lqi_off.z_int(end); sim_pid_off.z_int(end)], 3), ...
           'VariableNames', {'Kontrolcu', 'Kalici_Konum_Hatasi_mm', 'Maks_Konum_mm', 'Kalici_Integral_ms'});

fprintf('\n=== TEST 2: SABIT +%.1f deg ACI OFSETI (Teorik k_i=0 x_ss = %.1f mm) ===\n', ...
        th_off_deg, x_ss_teorik);
disp(T2);
writetable(T2, excel_file, 'Sheet', 'Test2_Ofset_Integral');

f6 = figure('Name', 'Test 2: Sabit Aci Ofseti (Integral Etkisi)', 'Color', 'w', ...
            'Position', [100 60 920 740]);

subplot(3,1,1); hold on; grid on;
plot(sim_ki0_off.t, sim_ki0_off.x_mm, 'k--', 'LineWidth', 1.6);
plot(sim_lqi_off.t, sim_lqi_off.x_mm, 'b',   'LineWidth', 1.6);
plot(sim_pid_off.t, sim_pid_off.x_mm, 'r',   'LineWidth', 1.5);
yline(-175, 'm:', 'Soft Limit (-175 mm)', 'LineWidth', 1.0);
ylabel('Araba Konumu (mm)');
title(sprintf('Sabit +%.1f^o Aci Ofseti Altinda Integral Etkisi (k_i = 0 vs LQI ve Kaskad PID)', th_off_deg));
legend('Integral Kapali (k_i = 0)', '5-Durumlu LQI', '5-Durumlu Kaskad PID', 'Location', 'east');

subplot(3,1,2); hold on; grid on;
plot(sim_ki0_off.t, sim_ki0_off.th_true_deg, 'k--', 'LineWidth', 1.5);
plot(sim_lqi_off.t, sim_lqi_off.th_true_deg, 'b',   'LineWidth', 1.5);
plot(sim_pid_off.t, sim_pid_off.th_true_deg, 'r',   'LineWidth', 1.4);
ylabel('Gercek Aci (deg)');

subplot(3,1,3); hold on; grid on;
plot(sim_ki0_off.t, sim_ki0_off.z_int, 'k--', 'LineWidth', 1.5);
plot(sim_lqi_off.t, sim_lqi_off.z_int, 'b',   'LineWidth', 1.5);
plot(sim_pid_off.t, sim_pid_off.z_int, 'r',   'LineWidth', 1.4);
xlabel('Zaman (sn)'); ylabel('Integral Durumu z (m\cdot sn)');

exportgraphics(f6, 'Fig6_LQI_vs_LQR_Ofset.png', 'Resolution', 300);

%% ========================================================================
%  TEST 3: ENKODER COZUNURLUGU (Ideal, 1x, 2x, 4x) - DURGUN HAL (t = 10-15 sn)
%  ========================================================================
cpr_list   = [0, 2500, 5000, 10000];   % 0 -> Kuantalamasiz ideal baz kosu
cpr_labels = {'Ideal (Kuantalamasiz)', '1x (2500)', '2x (5000)', '4x (10000)'};
T_enc      = 15.0;
t_ss_start = 10.0;
th0_deg    = rad2deg(0.1);             % 5.73 deg

res_enc_lqi = cell(1, 4);
res_enc_pid = cell(1, 4);
rms_ss_lqi  = zeros(4, 1); rms_ss_pid = zeros(4, 1);
thpp_lqi    = zeros(4, 1); thpp_pid   = zeros(4, 1);
aci_adimi   = zeros(4, 1);

for i = 1:4
    p_tmp = p;
    if cpr_list(i) == 0
        p_tmp.d_theta = 0;
        aci_adimi(i)  = 0;
    else
        p_tmp.d_theta = 2*pi / cpr_list(i);
        aci_adimi(i)  = 360 / cpr_list(i);
    end

    s_lqi = run_nl_sim('LQI', p_tmp, T_enc, th0_deg, 0.0);
    s_pid = run_nl_sim('PID', p_tmp, T_enc, th0_deg, 0.0);
    res_enc_lqi{i} = s_lqi;
    res_enc_pid{i} = s_pid;

    idx_ss = (s_lqi.t >= t_ss_start);
    rms_ss_lqi(i) = sqrt(mean(s_lqi.u_ms2(idx_ss).^2));
    rms_ss_pid(i) = sqrt(mean(s_pid.u_ms2(idx_ss).^2));
    thpp_lqi(i)   = max(s_lqi.th_true_deg(idx_ss)) - min(s_lqi.th_true_deg(idx_ss));
    thpp_pid(i)   = max(s_pid.th_true_deg(idx_ss)) - min(s_pid.th_true_deg(idx_ss));
end

T3 = table(cpr_labels', round(aci_adimi, 4), ...
           round(rms_ss_lqi, 4), round(rms_ss_pid, 4), ...
           round(thpp_lqi, 3),   round(thpp_pid, 3), ...
           'VariableNames', {'Mod', 'Aci_Adimi_deg', ...
           'LQI_DurgunHal_RMS_Ivme', 'PID_DurgunHal_RMS_Ivme', ...
           'LQI_Aci_Dalgalanma_deg', 'PID_Aci_Dalgalanma_deg'});

fprintf('\n=== TEST 3: ENKODER COZUNURLUGU (t = %.0f - %.0f sn Durgun Hal) ===\n', ...
        t_ss_start, T_enc);
disp(T3);
writetable(T3, excel_file, 'Sheet', 'Test3_Enkoder_Cozunurluk');

f7 = figure('Name', 'Test 3: Enkoder Cozunurlugu (Ideal vs 1x, 2x, 4x)', 'Color', 'w', ...
            'Position', [120 65 1100 660]);
cols_enc = {[0.2 0.2 0.2], [0.85 0.33 0.10], [0.93 0.69 0.13], [0.00 0.45 0.74]};

subplot(2,2,1); hold on; grid on;
for i = [2 3 4 1]
    s = res_enc_lqi{i}; idx = (s.t >= 12.5);
    plot(s.t(idx), s.u_ms2(idx), 'Color', cols_enc{i}, 'LineWidth', 1.1);
end
ylabel('Ivme (m/sn^2)'); title('LQI Durgun Hal Ivme Ziriltisi (t = 12.5 - 15 sn)');
legend(cpr_labels([2 3 4 1]), 'Location', 'northeast');

subplot(2,2,2); hold on; grid on;
for i = [2 3 4 1]
    s = res_enc_pid{i}; idx = (s.t >= 12.5);
    plot(s.t(idx), s.u_ms2(idx), 'Color', cols_enc{i}, 'LineWidth', 1.1);
end
ylabel('Ivme (m/sn^2)'); title('Kaskad PID Durgun Hal Ivme Ziriltisi (t = 12.5 - 15 sn)');
legend(cpr_labels([2 3 4 1]), 'Location', 'northeast');

subplot(2,2,[3 4]);
cats = reordercats(categorical(cpr_labels), cpr_labels);
b = bar(cats, [rms_ss_lqi, rms_ss_pid]);
ylim([0 0.37]);
for k = 1:2
    xtips = b(k).XEndPoints;
    ytips = b(k).YEndPoints;
    labels = arrayfun(@(v) sprintf('%.4f', v), b(k).YData, 'UniformOutput', false);
    text(xtips, ytips + 0.006, labels, 'HorizontalAlignment', 'center', ...
         'VerticalAlignment', 'bottom', 'FontSize', 8);
end
b(1).FaceColor = [0.00 0.45 0.74];
b(2).FaceColor = [0.85 0.33 0.10];
grid on; ylabel('Durgun Hal RMS Ivme (m/sn^2)');
title('Enkoder Kuantalama Moduna Gore Durgun Hal Kontrol Eforu (t = 10 - 15 sn)');
legend('5-Durumlu LQI', '5-Durumlu Kaskad PID', 'Location', 'northeast');

exportgraphics(f7, 'Fig7_Enkoder_Cozunurluk.png', 'Resolution', 300);

%% ========================================================================
%  TEST 4: SABIT KAZANCLARLA (250 Hz TASARIMI) ORNEKLEME SURESI TARAMASI
%  ========================================================================
Ts_list   = [0.002, 0.004, 0.008, 0.016];
Ts_labels = {'2 ms (500 Hz)', '4 ms (250 Hz - Secilen)', '8 ms (125 Hz)', '16 ms (62.5 Hz)'};
T_ts      = 6.0;

res_ts_lqi = cell(1, 4); res_ts_pid = cell(1, 4);
rows = 0;

for c_mode = {'LQI', 'PID'}
    mname = c_mode{1};
    G_use = G_lqi; if strcmp(mname, 'PID'), G_use = G_pid; end
    for i = 1:4
        rows = rows + 1;
        p_tmp = p;
        p_tmp.Ts      = Ts_list(i);
        p_tmp.d_alpha = 1 - exp(-p_tmp.Ts / p.tau_f);  % Kesin sabit tau_f = 20.16 ms

        s = run_nl_sim(mname, p_tmp, T_ts, th0_deg, 0.0);
        if strcmp(mname, 'LQI'), res_ts_lqi{i} = s; else, res_ts_pid{i} = s; end

        [pol_cur, ~, m_cur] = build_filtered_loop(A5, B5, G_use, p_tmp.Ts, p_tmp.d_alpha);
        [~, ~, pm_cur, ~, dmMs_cur] = extract_margins(m_cur, pol_cur, p_tmp.Ts);

        ts_col_ctrl{rows,1} = mname;
        ts_col_ms(rows,1)   = Ts_list(i) * 1000;
        ts_col_al(rows,1)   = round(p_tmp.d_alpha, 3);
        ts_col_ok{rows,1}   = ternary(s.stable, 'Evet', 'Hayir');
        ts_col_pm(rows,1)   = round(pm_cur, 2);
        ts_col_dm(rows,1)   = round(dmMs_cur, 2);
        ts_col_ov(rows,1)   = round(abs(min(0, min(s.th_true_deg))), 2);
        ts_col_mx(rows,1)   = round(max(abs(s.x_mm)), 2);
        ts_col_pu(rows,1)   = round(max(abs(s.u_ms2)), 2);
        ts_col_rmsu(rows,1) = round(sqrt(mean(s.u_ms2.^2)), 3);
    end
end

T4 = table(ts_col_ctrl, ts_col_ms, ts_col_al, ts_col_ok, ts_col_pm, ts_col_dm, ...
           ts_col_ov, ts_col_mx, ts_col_pu, ts_col_rmsu, ...
           'VariableNames', {'Kontrolcu', 'Ts_ms', 'd_alpha', 'Kararli', ...
           'Faz_Payi_deg', 'Gecikme_Payi_ms', 'Ters_Aci_Asimi_deg', ...
           'Maks_Konum_mm', 'Tepe_Ivme_ms2', 'RMS_Ivme_ms2'});

fprintf('\n=== TEST 4: SABIT KAZANCLARLA (250 Hz TASARIMI) ORNEKLEME SURESI TARAMASI ===\n');
disp(T4);
writetable(T4, excel_file, 'Sheet', 'Test4_Ornekleme_Ts');

f8 = figure('Name', 'Test 4: Sabit Kazanclarla Ornekleme Suresi Taramasi', 'Color', 'w', ...
            'Position', [90 55 1140 740]);
cols_ts = {[0.47 0.67 0.19], [0.00 0.00 0.00], [0.00 0.45 0.74], [0.85 0.33 0.10]};
lws_ts  = [1.3, 1.9, 1.3, 1.3];
sty_ts  = {'--', '-', '-.', ':'};

for col = 1:2
    if col == 1, R = res_ts_lqi; ttl = 'LQI (Sabit 250 Hz Kazanclari): Ts Taramasi';
    else,        R = res_ts_pid; ttl = 'Kaskad PID (Sabit 250 Hz Kazanclari): Ts Taramasi'; end

    subplot(3,2,col); hold on; grid on;
    for i = 1:4, plot(R{i}.t, R{i}.x_mm, sty_ts{i}, 'Color', cols_ts{i}, 'LineWidth', lws_ts(i)); end
    ylabel('Konum (mm)'); title(ttl); legend(Ts_labels, 'Location', 'northeast');

    subplot(3,2,col+2); hold on; grid on;
    for i = 1:4, plot(R{i}.t, R{i}.th_true_deg, sty_ts{i}, 'Color', cols_ts{i}, 'LineWidth', lws_ts(i)); end
    ylabel('Aci (deg)');

    subplot(3,2,col+4); hold on; grid on;
    for i = 1:4, plot(R{i}.t, R{i}.u_ms2, sty_ts{i}, 'Color', cols_ts{i}, 'LineWidth', lws_ts(i)); end
    xlabel('Zaman (sn)'); ylabel('Ivme (m/sn^2)');
end

exportgraphics(f8, 'Fig8_Ornekleme_Suresi_Ts.png', 'Resolution', 300);
fprintf('\nGuncel grafikler (Fig5 - Fig8, 300 DPI) ve "%s" kaydedildi.\n', excel_file);

%% --- YARDIMCI FONKSIYONLAR ---
function [poles, L_sys, m] = build_filtered_loop(A5, B5, G5, Ts, al)
    % 6-durumlu minimal filtreli ayrik model: x_a = [x, v, theta, omega, z, q]'
    % q[k+1] = (1-al)*q[k] - (al^2/Ts)*theta[k],  wf[k] = q[k] + (al/Ts)*theta[k]
    sys_d = c2d(ss(A5, B5, eye(5), 0), Ts);
    Aa = [sys_d.A, zeros(5,1);
          0, 0, -(al^2)/Ts, 0, 0, (1 - al)];
    Ba = [sys_d.B; 0];

    wfn = [0, 0, al/Ts, 0, 0, 1];
    Kc  = [G5(1), G5(2), G5(3), 0, G5(5), 0] + G5(4) * wfn; % u = +Kc * x_a

    poles = eig(Aa + Ba * Kc);
    L_sys = ss(Aa, Ba, -Kc, 0, Ts);  % Standart negatif geri besleme dongu kazanci
    m     = allmargin(L_sys);
end

function [gm_low_db, gm_up_db, pm_min, dm_samples, dm_ms] = extract_margins(m, poles, Ts)
    if max(abs(poles)) >= 1.0
        gm_low_db = NaN; gm_up_db = NaN; pm_min = 0; dm_samples = 0; dm_ms = 0;
        return;
    end
    gm = m.GainMargin;
    gm = gm(isfinite(gm) & gm > 0);
    lows = gm(gm < 1);
    ups  = gm(gm > 1);
    if isempty(lows), gm_low_db = NaN; else, gm_low_db = 20*log10(max(lows)); end
    if isempty(ups),  gm_up_db  = NaN; else, gm_up_db  = 20*log10(min(ups));  end

    pm = m.PhaseMargin;
    pm = pm(isfinite(pm));
    if isempty(pm), pm_min = NaN; else, pm_min = min(abs(pm)); end

    dm = m.DelayMargin;
    dm = dm(isfinite(dm) & dm > 0);
    if isempty(dm)
        dm_samples = NaN; dm_ms = NaN;
    else
        dm_samples = min(dm);          % Ayrik allmargin: ornek sayisi (Ts kati)
        dm_ms      = dm_samples * Ts * 1000;
    end
end

function s = ternary(cond, a, b)
    if cond, s = a; else, s = b; end
end

function out = run_nl_sim(mode, p, T_end, th0_deg, th_off_deg)
    t_vec  = (0:p.Ts:T_end)';
    N      = length(t_vec);
    th_off = deg2rad(th_off_deg);

    x = 0; v = 0; th = deg2rad(th0_deg); om = 0;
    if p.d_theta > 0
        prev_th_q = round((th + th_off) / p.d_theta) * p.d_theta;
    else
        prev_th_q = th + th_off;
    end
    om_filt = 0; z_int = 0;

    out.t           = t_vec;
    out.x_mm        = zeros(N,1);
    out.th_true_deg = zeros(N,1);
    out.u_ms2       = zeros(N,1);
    out.z_int       = zeros(N,1);
    out.stable      = true;

    sub  = max(10, round(p.Ts / 0.0004));
    dt_s = p.Ts / sub;

    for k = 1:N
        if p.d_theta > 0
            th_q = round((th + th_off) / p.d_theta) * p.d_theta;
        else
            th_q = th + th_off;
        end
        raw_om    = (th_q - prev_th_q) / p.Ts;
        om_filt   = om_filt + p.d_alpha * (raw_om - om_filt);
        prev_th_q = th_q;

        if strcmp(mode, 'KI0')
            u_cmd = p.k_theta*th_q + p.k_omega*om_filt + p.k_x*x + p.k_v*v;
        elseif strcmp(mode, 'LQI')
            z_int = max(-p.int_lim, min(p.int_lim, z_int + x * p.Ts));
            u_cmd = p.k_theta*th_q + p.k_omega*om_filt + p.k_x*x + p.k_v*v + p.k_i*z_int;
        else % Kaskad PID
            raw_ref = -(p.pid_x_kp*x + p.pid_x_kd*v + p.pid_x_ki*z_int);
            sat = false;
            if raw_ref >  p.max_ref, raw_ref =  p.max_ref; sat = true; end
            if raw_ref < -p.max_ref, raw_ref = -p.max_ref; sat = true; end
            if (~sat) || (raw_ref >= p.max_ref && x > 0) || (raw_ref <= -p.max_ref && x < 0)
                z_int = max(-p.int_lim, min(p.int_lim, z_int + x * p.Ts));
            end
            u_cmd = p.pid_th_kp*(th_q - raw_ref) + p.pid_th_kd*om_filt;
        end

        u_cmd  = max(-p.a_max, min(p.a_max, u_cmd));
        v_next = v + u_cmd * p.Ts;
        if v_next >  p.v_max, u_cmd = ( p.v_max - v) / p.Ts; end
        if v_next < -p.v_max, u_cmd = (-p.v_max - v) / p.Ts; end

        out.x_mm(k)        = x * 1000;
        out.th_true_deg(k) = rad2deg(th);
        out.u_ms2(k)       = u_cmd;
        out.z_int(k)       = z_int;

        if (abs(th) > deg2rad(45)) || (abs(x) > 0.30)
            out.stable = false;
            out.t           = out.t(1:k);
            out.x_mm        = out.x_mm(1:k);
            out.th_true_deg = out.th_true_deg(1:k);
            out.u_ms2       = out.u_ms2(1:k);
            out.z_int       = out.z_int(1:k);
            break;
        end

        for s = 1:sub
            ddth = (p.g/p.L_eff)*sin(th) - (u_cmd/p.L_eff)*cos(th) - p.c_damp*om;
            om   = om + ddth * dt_s;
            th   = th + om   * dt_s;
            v    = v  + u_cmd * dt_s;
            x    = x  + v     * dt_s;
        end
    end
end