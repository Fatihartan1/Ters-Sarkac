%% 1. PARAMETRELERI YUKLE VE SIMULINK MODELINI CALISTIR
run('TersSarkacKatsayiHesaplari.m');

model_name = 'TersSarkacSistemModeli';
out = sim(model_name);

% Scope kayitlarini cek (Single simulation output acik veya kapali uyumlu)
if any(strcmp(out.who, 'log_x'))
    sx  = out.get('log_x');
    sth = out.get('log_th');
    su  = out.get('log_u');
else
    sx  = evalin('base', 'log_x');
    sth = evalin('base', 'log_th');
    su  = evalin('base', 'log_u');
end

% Kanal sirasi: Sutun 1 = Kaskad PD/PID, Sutun 2 = LQR
t_x  = sx.time;   x_mm   = sx.signals(1).values  * 1000;          % mm
t_th = sth.time;  th_deg = rad2deg(sth.signals(1).values);        % derece
t_u  = su.time;   u_ms2  = su.signals(1).values;                  % m/sn^2

%% 2. OTURMA BANDI ESİKLERİ (Hedef = 0 oldugu icin duzenleme bandi)
tol_th_deg = 0.20;   % Aci oturma bandi: +/- 0.20 derece
tol_x_mm   = 2.00;   % Konum oturma bandi: +/- 2.0 mm

%% 3. FAZ 1: BASLANGIC SAPMASI (0 - 4.95 sn) VE FAZ 2: DARBE BOZUCU (5.0 - 10.0 sn)
idx_x1  = (t_x  >= 0.0) & (t_x  < 4.95);
idx_th1 = (t_th >= 0.0) & (t_th < 4.95);
idx_u1  = (t_u  >= 0.0) & (t_u  < 4.95);

idx_x2  = (t_x  >= 5.0) & (t_x  <= 10.0);
idx_th2 = (t_th >= 5.0) & (t_th <= 10.0);
idx_u2  = (t_u  >= 5.0) & (t_u  <= 10.0);

% Durgun hal kuantalama ziriltisi penceresi (3.5 - 4.9 sn)
idx_uss = (t_u  >= 3.5) & (t_u  <= 4.90);

adlar = {'Kaskad PD/PID'; 'LQR'};

% Metrik dizilerini hesapla (c = 1: PD/PID, c = 2: LQR)
for c = 1:2
    % --- Faz 1 (Baslangic 0.1 rad sapmasi) ---
    ts_th_1(c,1)   = calc_settling(t_th(idx_th1), th_deg(idx_th1, c), tol_th_deg);
    ts_x_1(c,1)    = calc_settling(t_x(idx_x1),   x_mm(idx_x1, c),    tol_x_mm);
    as_th_1(c,1)   = abs(min(th_deg(idx_th1, c)));        % Ters yonde maks asim (deg)
    max_x_1(c,1)   = max(abs(x_mm(idx_x1, c)));           % Maks konum sapmasi (mm)
    peak_u_1(c,1)  = max(abs(u_ms2(idx_u1, c)));          % Tepe ivme (m/sn^2)
    rms_u_1(c,1)   = calc_rms_time(t_u(idx_u1),  u_ms2(idx_u1, c));

    % --- Faz 2 (5. sn darbe bozucusu) ---
    ts_th_2(c,1)   = calc_settling(t_th(idx_th2), th_deg(idx_th2, c), tol_th_deg);
    ts_x_2(c,1)    = calc_settling(t_x(idx_x2),   x_mm(idx_x2, c),    tol_x_mm);
    max_th_2(c,1)  = max(abs(th_deg(idx_th2, c)));        % Darbede maks aci sapmasi (deg)
    max_x_2(c,1)   = max(abs(x_mm(idx_x2, c)));           % Darbede maks konum sapmasi (mm)
    peak_u_2(c,1)  = max(abs(u_ms2(idx_u2, c)));          % Darbede tepe ivme (m/sn^2)
    rms_u_2(c,1)   = calc_rms_time(t_u(idx_u2),  u_ms2(idx_u2, c));

    % --- Durgun hal RMS ivme (kuantalama gurultusu) ---
    rms_u_ss(c,1)  = calc_rms_time(t_u(idx_uss), u_ms2(idx_uss, c));
end

%% 4. TABLOLARI YAZDIR VE EXCEL'E AKTAR
T_faz1 = table(adlar, round(ts_th_1,3), round(ts_x_1,3), round(as_th_1,3), ...
               round(max_x_1,2), round(peak_u_1,2), round(rms_u_1,3), round(rms_u_ss,3), ...
               'VariableNames', {'Kontrolcu', 'Aci_Oturma_sn', 'Konum_Oturma_sn', ...
               'Ters_Aci_Asimi_deg', 'Maks_Konum_mm', 'Tepe_Ivme_ms2', ...
               'RMS_Ivme_ms2', 'DurgunHal_RMS_Ivme'});

T_faz2 = table(adlar, round(ts_th_2,3), round(ts_x_2,3), round(max_th_2,3), ...
               round(max_x_2,2), round(peak_u_2,2), round(rms_u_2,3), ...
               'VariableNames', {'Kontrolcu', 'Aci_Oturma_sn', 'Konum_Oturma_sn', ...
               'Maks_Aci_Sapma_deg', 'Maks_Konum_mm', 'Tepe_Ivme_ms2', 'RMS_Ivme_ms2'});

fprintf('\n=== FAZ 1: BASLANGIC SAPMASI (theta0 = 5.73 deg, 0 - 5 sn) ===\n');
disp(T_faz1);

fprintf('\n=== FAZ 2: DARBE BOZUCUSU (t = 5 sn, 5 - 10 sn) ===\n');
disp(T_faz2);

% Rapor icin Excel dosyasina kaydet
writetable(T_faz1, 'LQR_PID_Karsilastirma.xlsx', 'Sheet', 'Baslangic_Tepkisi');
writetable(T_faz2, 'LQR_PID_Karsilastirma.xlsx', 'Sheet', 'Darbe_Bozucusu');
fprintf('Tablolar "LQR_PID_Karsilastirma.xlsx" dosyasina kaydedildi.\n');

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
    % VariableStep (ode45) cozucude zaman adimlari esit olmadigi icin
    % dogrudan rms(u) yerine zaman-agirlikli integral (trapz) kullanilir.
    val = sqrt(trapz(t_seg, u_seg.^2) / (t_seg(end) - t_seg(1)));
end