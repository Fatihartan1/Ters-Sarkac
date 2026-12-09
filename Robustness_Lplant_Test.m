clear; clc; close all;

%% 1. NOMINAL PARAMETRELERI VE SABIT KONTROLCU KAZANCLARINI YUKLE (L = 0.220 m)
run('TersSarkacKatsayiHesaplari.m');

model_name = 'TersSarkacSistemModeli';
L_nom      = L;                             % 0.220 m (kontrolcu tasarim boyu - SABIT)
L_scales   = [0.80, 1.00, 1.20];            % -%20, Nominal, +%20
L_vals     = L_nom * L_scales;              % [0.176, 0.220, 0.264] m
L_labels   = {'-20% (0.176 m)', 'Nominal (0.220 m)', '+20% (0.264 m)'};

tol_x_mm   = 2.0;                           % Konum oturma bandi (+/- 2 mm)
res        = cell(1, length(L_vals));

%% 2. HER L_plant DEGERI ICIN SIMULINK MODELINI KOSTUR (KAZANCLAR DEGISMEZ)
for i = 1:length(L_vals)
    L_plant = L_vals(i);
    assignin('base', 'L_plant', L_plant);

    out = sim(model_name);

    if any(strcmp(out.who, 'log_x'))
        sx  = out.get('log_x');
        sth = out.get('log_th');
        su  = out.get('log_u');
    else
        sx  = evalin('base', 'log_x');
        sth = evalin('base', 'log_th');
        su  = evalin('base', 'log_u');
    end

    % Sutun 1: Kaskad PD/PID | Sutun 2: LQR
    r.t_x    = sx.time;
    r.x_mm   = sx.signals(1).values * 1000;
    r.t_th   = sth.time;
    r.th_deg = rad2deg(sth.signals(1).values);
    r.t_u    = su.time;
    r.u_ms2  = su.signals(1).values;
    res{i}   = r;
end

% Simulink plant bloklarinin gercekten L_plant okuyup okumadigini dogrula
diff_check = max(abs(interp1(res{1}.t_th, res{1}.th_deg(:,2), res{2}.t_th, 'linear', 'extrap') ...
                   - res{2}.th_deg(:,2)));
if diff_check < 1e-5
    warning(['Uc senaryo birebir ayni cikti! Simulink icindeki "Nonlineer hareket denklemleri" ' ...
             'alt bloklarinda L yerine L_plant kullanildigini kontrol et.']);
end

%% 3. METRIK TABLOSU (LQR ve KASKAD PD/PID)
ctrl_names = {'Kaskad PD/PID', 'LQR'};
rows       = 0;

for c = [2, 1]   % Once LQR, sonra Kaskad PD/PID
    for i = 1:length(L_vals)
        rows = rows + 1;
        r    = res{i};

        idx_x1  = (r.t_x  >= 0.0) & (r.t_x  < 4.95);
        idx_x2  = (r.t_x  >= 5.0) & (r.t_x  <= 10.0);
        idx_th2 = (r.t_th >= 5.0) & (r.t_th <= 10.0);

        is_ok = (max(abs(r.th_deg(:,c))) < 24.0) && (max(abs(r.x_mm(:,c))) < 175.0);

        col_ctrl{rows,1}  = ctrl_names{c};
        col_sen{rows,1}   = L_labels{i};
        col_L(rows,1)     = round(L_vals(i), 3);
        if is_ok, col_kar{rows,1} = 'Evet'; else, col_kar{rows,1} = 'Hayir'; end
        col_ts1(rows,1)   = round(calc_settling(r.t_x(idx_x1), r.x_mm(idx_x1,c), tol_x_mm), 3);
        col_mx1(rows,1)   = round(max(abs(r.x_mm(idx_x1,c))), 2);
        col_mth2(rows,1)  = round(max(abs(r.th_deg(idx_th2,c))), 2);
        col_mx2(rows,1)   = round(max(abs(r.x_mm(idx_x2,c))), 2);
        col_pu(rows,1)    = round(max(abs(r.u_ms2(:,c))), 2);
        col_rmsu(rows,1)  = round(calc_rms_time(r.t_u, r.u_ms2(:,c)), 3);
    end
end

T_rob = table(col_ctrl, col_sen, col_L, col_kar, col_ts1, col_mx1, ...
              col_mth2, col_mx2, col_pu, col_rmsu, ...
              'VariableNames', {'Kontrolcu', 'Senaryo', 'L_plant_m', 'Kararli', ...
              'Faz1_Oturma_sn', 'Faz1_Maks_x_mm', 'Darbe_Maks_Aci_deg', ...
              'Darbe_Maks_x_mm', 'Tepe_Ivme_ms2', 'RMS_Ivme_ms2'});

fprintf('\n=== PARAMETRE DAYANIKLILIK (ROBUSTNESS) TESTI: L_plant +/-20%% ===\n');
disp(T_rob);
writetable(T_rob, 'Robustness_Lplant_Metrikler.xlsx');

%% 4. RAPOR GRAFIGI (3x2: SOL LQR, SAG KASKAD PD/PID - 300 DPI)
f = figure('Name', 'L_plant Dayaniklilik Testi (+/-20%)', 'Color', 'w', ...
           'Position', [90 60 1120 760]);

colors = {[0.00 0.45 0.74], [0.10 0.10 0.10], [0.85 0.33 0.10]};
styles = {'--', '-', '-.'};
lwidths = [1.4, 1.8, 1.4];

% Sol sutun: LQR (c = 2) | Sag sutun: Kaskad PD/PID (c = 1)
plot_cols = [2, 1];
titles    = {'LQR Dayaniklilik Testi (L_{plant} \pm 20%)', ...
             'Kaskad PD/PID Dayaniklilik Testi (L_{plant} \pm 20%)'};

for col_idx = 1:2
    c = plot_cols(col_idx);

    % 1) Araba Konumu
    subplot(3, 2, col_idx); hold on; grid on;
    for i = 1:3
        plot(res{i}.t_x, res{i}.x_mm(:,c), styles{i}, ...
             'Color', colors{i}, 'LineWidth', lwidths(i));
    end
    ylabel('Konum (mm)'); title(titles{col_idx});
    legend(L_labels, 'Location', 'northeast');

    % 2) Sarkac Acisi
    subplot(3, 2, col_idx + 2); hold on; grid on;
    for i = 1:3
        plot(res{i}.t_th, res{i}.th_deg(:,c), styles{i}, ...
             'Color', colors{i}, 'LineWidth', lwidths(i));
    end
    ylabel('Aci (deg)');

    % 3) Ivme Komutu
    subplot(3, 2, col_idx + 4); hold on; grid on;
    for i = 1:3
        plot(res{i}.t_u, res{i}.u_ms2(:,c), styles{i}, ...
             'Color', colors{i}, 'LineWidth', lwidths(i));
    end
    xlabel('Zaman (sn)'); ylabel('Ivme (m/sn^2)');
end

exportgraphics(f, 'Fig4_Dayaniklilik_Lplant.png', 'Resolution', 300);
fprintf('Grafik "Fig4_Dayaniklilik_Lplant.png" (300 DPI) ve Excel tablosu kaydedildi.\n');

% Test bitince workspace'i tekrar nominal L_plant'a dondur
L_plant = L_nom;
assignin('base', 'L_plant', L_plant);

%% --- YARDIMCI FONKSIYONLAR ---
function ts = calc_settling(t_seg, y_seg, tol)
    idx = find(abs(y_seg) > tol, 1, 'last');
    if isempty(idx)
        ts = 0;
    elseif idx == length(t_seg)
        ts = NaN;
    else
        ts = t_seg(idx) - t_seg(1);
    end
end

function val = calc_rms_time(t_seg, u_seg)
    val = sqrt(trapz(t_seg, u_seg.^2) / (t_seg(end) - t_seg(1)));
end