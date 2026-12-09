clear; clc; close all;

%% 1. GERCEK DONANIM CSV KAYITLARINI OKU (125 Hz, 12 sn)
lqi_hw = read_keil_csv('hw_lqi.csv');
pid_hw = read_keil_csv('hw_pid.csv');

% Ilk 0.45 sn (adim oncesi) ortalama denge ofsetini olc ve bagil aci sapmasini cikar
lqi_th_off = mean(lqi_hw.th_deg(lqi_hw.t < 0.45));
pid_th_off = mean(pid_hw.th_deg(pid_hw.t < 0.45));
fprintf('Olculen durgun hal aci ofseti -> LQI: %+.2f deg | PID: %+.2f deg\n', ...
        lqi_th_off, pid_th_off);

lqi_hw.th_deg = lqi_hw.th_deg - lqi_th_off;
pid_hw.th_deg = pid_hw.th_deg - pid_th_off;

%% 2. STM32 ILE BIREBIR 250 Hz KONTROL / 125 Hz KAYIT DOGRUSAL OLMAYAN SIMULASYON
p.Ts        = 0.004;            % STM32 kontrol dongusu: 250 Hz (4 ms)
p.g         = 9.81;
p.L_eff     = 0.220;
p.c_damp    = 0.20;
p.d_alpha   = 0.18;
p.d_theta   = 2*pi / 10000;     % Koyo 4x kuantalama
p.a_max     = 7.0;
p.v_max     = 0.55;
p.int_lim   = 1.60;

% LQI kazanclari
p.k_theta   = 42.76; p.k_omega = 6.00;
p.k_x       =  8.03; p.k_v     = 7.86; p.k_i = 2.35;

% Kaskad PID kazanclari
p.pid_th_kp = 59.31; p.pid_th_kd = 6.56;
p.pid_x_kp  = 0.275; p.pid_x_kd  = 0.250; p.pid_x_ki = 0.070;
p.max_ref   = deg2rad(6.0);

lqi_sim = run_hw_matched_sim(0, lqi_hw.t, lqi_hw.ref_mm, p);
pid_sim = run_hw_matched_sim(1, pid_hw.t, pid_hw.ref_mm, p);

%% 3. FIGUR 1: GERCEK DONANIM LQI vs KASKAD PID
f1 = figure('Name', 'Gercek Donanim: LQI vs Kaskad PID', 'Color', 'w', ...
            'Position', [100 100 900 720]);

subplot(3,1,1);
plot(lqi_hw.t, lqi_hw.ref_mm, 'k:', 'LineWidth', 1.2); hold on;
plot(lqi_hw.t, lqi_hw.x_mm,   'b',  'LineWidth', 1.5);
plot(pid_hw.t, pid_hw.x_mm,   'r',  'LineWidth', 1.5);
grid on; ylabel('Araba Konumu (mm)');
legend('Hedef (+80 mm)', 'LQI (Gercek)', 'Kaskad PID (Gercek)', 'Location', 'southeast');
title('Gercek Donanim Adim Tepkisi Karsilastirmasi (0 \rightarrow +80 mm)');

subplot(3,1,2);
plot(lqi_hw.t, lqi_hw.th_deg, 'b', 'LineWidth', 1.4); hold on;
plot(pid_hw.t, pid_hw.th_deg, 'r', 'LineWidth', 1.4);
grid on; ylabel('Bagil Sarkac Acisi (deg)');
legend('LQI (Gercek)', 'Kaskad PID (Gercek)', 'Location', 'northeast');

subplot(3,1,3);
plot(lqi_hw.t, lqi_hw.u_ms2, 'b', 'LineWidth', 1.2); hold on;
plot(pid_hw.t, pid_hw.u_ms2, 'r', 'LineWidth', 1.2);
grid on; xlabel('Zaman (sn)'); ylabel('Ivme Komutu (m/sn^2)');
legend('LQI (Gercek)', 'Kaskad PID (Gercek)', 'Location', 'northeast');

exportgraphics(f1, 'Fig1_Donanim_LQI_vs_PID.png', 'Resolution', 300);

%% 4. FIGUR 2: SIMULASYON vs GERCEK DONANIM DOGRULAMASI
f2 = figure('Name', 'Simulasyon vs Gercek Donanim', 'Color', 'w', ...
            'Position', [140 100 1050 700]);

% Sol sutun: LQI
subplot(3,2,1);
plot(lqi_hw.t, lqi_hw.ref_mm, 'k:',  'LineWidth', 1.1); hold on;
plot(lqi_hw.t, lqi_sim.x_mm,  'b--', 'LineWidth', 1.5);
plot(lqi_hw.t, lqi_hw.x_mm,   'b',   'LineWidth', 1.5);
grid on; ylabel('Konum (mm)'); title('5-Durumlu LQI: Simulasyon vs Donanim');
legend('Hedef', 'Simulasyon', 'Gercek Donanim', 'Location', 'southeast');

subplot(3,2,3);
plot(lqi_hw.t, lqi_sim.th_deg, 'b--', 'LineWidth', 1.4); hold on;
plot(lqi_hw.t, lqi_hw.th_deg,  'b',   'LineWidth', 1.4);
grid on; ylabel('Bagil Aci (deg)');

subplot(3,2,5);
plot(lqi_hw.t, lqi_sim.u_ms2, 'b--', 'LineWidth', 1.2); hold on;
plot(lqi_hw.t, lqi_hw.u_ms2,  'b',   'LineWidth', 1.2);
grid on; xlabel('Zaman (sn)'); ylabel('Ivme (m/sn^2)');

% Sag sutun: Kaskad PID
subplot(3,2,2);
plot(pid_hw.t, pid_hw.ref_mm, 'k:',  'LineWidth', 1.1); hold on;
plot(pid_hw.t, pid_sim.x_mm,  'r--', 'LineWidth', 1.5);
plot(pid_hw.t, pid_hw.x_mm,   'r',   'LineWidth', 1.5);
grid on; ylabel('Konum (mm)'); title('Kaskad PID: Simulasyon vs Donanim');
legend('Hedef', 'Simulasyon', 'Gercek Donanim', 'Location', 'southeast');

subplot(3,2,4);
plot(pid_hw.t, pid_sim.th_deg, 'r--', 'LineWidth', 1.4); hold on;
plot(pid_hw.t, pid_hw.th_deg,  'r',   'LineWidth', 1.4);
grid on; ylabel('Bagil Aci (deg)');

subplot(3,2,6);
plot(pid_hw.t, pid_sim.u_ms2, 'r--', 'LineWidth', 1.2); hold on;
plot(pid_hw.t, pid_hw.u_ms2,  'r',   'LineWidth', 1.2);
grid on; xlabel('Zaman (sn)'); ylabel('Ivme (m/sn^2)');

exportgraphics(f2, 'Fig2_Sim_vs_Donanim.png', 'Resolution', 300);

%% 5. KARSILASTIRMA METRIK TABLOSU (Adim anindan itibaren)
tol_x_mm = 3.0;   % Gercek donanim icin +/- 3.0 mm oturma bandi
ref_val  = 80.0;

adlar = {'LQI (Gercek)'; 'Kaskad PID (Gercek)'; 'LQI (Simulasyon)'; 'Kaskad PID (Simulasyon)'};
sets  = {lqi_hw, pid_hw, lqi_sim, pid_sim};

for k = 1:4
    d      = sets{k};
    i_step = find(d.ref_mm >= 40, 1, 'first');
    idx    = (1:length(d.t))' >= i_step;
    ts_x(k,1)   = calc_step_settling(d.t(idx), d.x_mm(idx), ref_val, tol_x_mm);
    ov_pct(k,1) = max(0, (max(d.x_mm(idx)) - ref_val) / ref_val * 100);
    max_th(k,1) = max(abs(d.th_deg(idx)));
    peak_u(k,1) = max(abs(d.u_ms2(idx)));
    rms_u(k,1)  = sqrt(mean(d.u_ms2(idx).^2));
end

rmse_x = [sqrt(mean((lqi_hw.x_mm - lqi_sim.x_mm).^2));
          sqrt(mean((pid_hw.x_mm - pid_sim.x_mm).^2));
          0; 0];

T_rapor = table(adlar, round(ts_x,3), round(ov_pct,2), round(max_th,2), ...
                round(peak_u,2), round(rms_u,3), round(rmse_x,2), ...
                'VariableNames', {'Durum', 'Konum_Oturma_sn', 'Konum_Asim_yuzde', ...
                'Maks_Aci_deg', 'Tepe_Ivme_ms2', 'RMS_Ivme_ms2', 'Sim_Donanim_RMSE_mm'});

fprintf('\n=== GERCEK DONANIM vs SIMULASYON ADIM TEPKISI (0 -> +80 mm) ===\n');
disp(T_rapor);
writetable(T_rapor, 'Donanim_Simulasyon_Metrikler.xlsx');
fprintf('Grafikler (PNG 300 DPI) ve Excel tablosu kaydedildi.\n');

%% --- YARDIMCI FONKSIYONLAR ---
function d = read_keil_csv(fname)
    M = readmatrix(fname);
    valid = all(~isnan(M), 2);
    M = M(valid, :);
    d.t      = M(:,1);
    d.x_mm   = M(:,2);
    d.th_deg = M(:,3);
    d.u_ms2  = M(:,4);
    d.ref_mm = M(:,5);
end

function ts = calc_step_settling(t_seg, y_seg, target, tol)
    idx = find(abs(y_seg - target) > tol, 1, 'last');
    if isempty(idx)
        ts = 0;
    elseif idx == length(t_seg)
        ts = NaN;
    else
        ts = t_seg(idx) - t_seg(1);
    end
end

function out = run_hw_matched_sim(mode, t_vec, ref_mm_vec, p)
    N = length(t_vec);
    dt_log     = median(diff(t_vec));
    ctrl_ratio = max(1, round(dt_log / p.Ts));   % 8 ms / 4 ms = 2 kontrol adimi

    x = 0; v = 0; th = 0; om = 0;
    prev_th_q = 0; om_filt = 0; z_int = 0;

    out.t      = t_vec;
    out.x_mm   = zeros(N,1);
    out.th_deg = zeros(N,1);
    out.u_ms2  = zeros(N,1);
    out.ref_mm = ref_mm_vec;

    sub = 10; dt_s = p.Ts / sub;
    for k = 1:N
        for m = 1:ctrl_ratio
            th_q      = round(th / p.d_theta) * p.d_theta;
            raw_om    = (th_q - prev_th_q) / p.Ts;
            om_filt   = om_filt + p.d_alpha * (raw_om - om_filt);
            prev_th_q = th_q;

            x_err = x - ref_mm_vec(k) * 0.001;

            if mode == 0
                z_int = max(-p.int_lim, min(p.int_lim, z_int + x_err * p.Ts));
                u_cmd = p.k_theta*th_q + p.k_omega*om_filt + p.k_x*x_err + p.k_v*v + p.k_i*z_int;
            else
                raw_ref = -(p.pid_x_kp*x_err + p.pid_x_kd*v + p.pid_x_ki*z_int);
                sat = false;
                if raw_ref >  p.max_ref, raw_ref =  p.max_ref; sat = true; end
                if raw_ref < -p.max_ref, raw_ref = -p.max_ref; sat = true; end
                if (~sat) || (raw_ref >= p.max_ref && x_err > 0) || (raw_ref <= -p.max_ref && x_err < 0)
                    z_int = max(-p.int_lim, min(p.int_lim, z_int + x_err * p.Ts));
                end
                u_cmd = p.pid_th_kp*(th_q - raw_ref) + p.pid_th_kd*om_filt;
            end

            u_cmd = max(-p.a_max, min(p.a_max, u_cmd));
            v_next = v + u_cmd * p.Ts;
            if v_next >  p.v_max, u_cmd = ( p.v_max - v) / p.Ts; end
            if v_next < -p.v_max, u_cmd = (-p.v_max - v) / p.Ts; end

            % STM32 ile ayni sekilde yalnizca ilk kontrol adimini (log_div == 0) kaydet
            if m == 1
                out.x_mm(k)   = x * 1000;
                out.th_deg(k) = rad2deg(th_q);
                out.u_ms2(k)  = u_cmd;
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
end