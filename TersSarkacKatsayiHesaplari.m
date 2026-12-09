clear; clc;

%% 1. GERCEK DONANIM VE SYSID PARAMETRELERI (STM32 main.c ile birebir)
Ts      = 0.004;            % STM32 kontrol dongusu: 250 Hz (4 ms)
d_theta = 2*pi / 10000;     % Koyo TRD-35H 2500 PPR (4x mod = 10000 sayim/devir)
g       = 9.81;
L       = 0.220;            % SysID Test 1 ile olculen gercek efektif boy (m)
L_plant = L;                % Dayaniklilik testinde degistirilen plant boyu
c_damp  = 0.20;             % Temiz rulman viskoz sonumu (1/s)
a_max   = 7.0;              % STM32 MAX_ACCEL_MS2 (m/sn^2)
theta0  = 0.1;              % Baslangic acisi (rad ~ 5.73 deg)
x_ref   = 0;                % Hedef konum (m)

%% 2. KUTUP YERLESTIRME ILE KASKAD PID TASARIMI (LQI'dan bagimsiz)
% Ic dongu (Aci PD) hedefleri: hizli ve kritik sonumlu
wn_th   = 15.0;             % rad/sn
zeta_th = 1.00;             % kritik sonum
Kp      = g + L * wn_th^2;                      % 59.31
Kd      = L * (2 * zeta_th * wn_th - c_damp);   % 6.556

% Dis dongu (Konum) hedefleri: ~10 kat yavas zaman olcegi ayrimi
wn_x    = 1.40;             % rad/sn
zeta_x  = 0.75;
p_int   = 0.35;             % 5. durum integral kutbu (rad/sn, STM32 icin)

% Simulink 4-durumlu model (Dis dongu PD, I = 0)
kpx     = (wn_x^2) / g;                         % 0.1998
kdx     = (2 * zeta_x * wn_x) / g;              % 0.2141

% STM32 5-durumlu donanim (Dis dongu PID, 3 kutuplu yerlestirme)
kpx_pid = (wn_x^2 + 2 * zeta_x * wn_x * p_int) / g;  % 0.2747
kdx_pid = (2 * zeta_x * wn_x + p_int) / g;           % 0.2497
kix_pid = (wn_x^2 * p_int) / g;                      % 0.0699

theta_ref_max = deg2rad(6); % Dis dongu tavan acisi (+/- 6 deg)

%% 3. DURUM-UZAYI MODELI VE LQR / LQI KAZANCLARI (Degismedi)
A = [0 1 0 0;
     0 0 0 0;
     0 0 0 1;
     0 0 g/L -c_damp];
B = [0; 1; 0; -1/L];

% Simulink'te "-K_lqr*u" blogu kullanildigi icin elemanlar eksi isaretlidir:
K_lqr = -[8.03, 7.86, 42.76, 6.00];             % [k_x, k_v, k_theta, k_omega]
K_pid = -[Kp*kpx, Kp*kdx, Kp, Kd];              % 4-durumlu esdeger Kaskad PD

% 5-durumlu (integralli) sistem matrisleri (STM32 dogrulamasi)
A5 = [A, zeros(4,1); 1, 0, 0, 0, 0];
B5 = [B; 0];
K_lqi  = -[8.03, 7.86, 42.76, 6.00, 2.35];
K_pid5 = -[Kp*kpx_pid, Kp*kdx_pid, Kp, Kd, Kp*kix_pid];

%% 4. AYRIK ZAMANLI KARARLILIK KONTROLU (250 Hz)
sys_d4 = c2d(ss(A,  B,  eye(4), 0), Ts);
sys_d5 = c2d(ss(A5, B5, eye(5), 0), Ts);

fprintf('--- KUTUP YERLESTIRME KASKAD PID KAZANCLARI ---\n');
fprintf('Ic dongu (PD)         : Kp = %.2f | Kd = %.2f\n', Kp, Kd);
fprintf('Dis dongu (Simulink PD): kpx = %.3f | kdx = %.3f\n', kpx, kdx);
fprintf('Dis dongu (STM32 PID)  : kpx = %.3f | kdx = %.3f | kix = %.3f\n\n', ...
        kpx_pid, kdx_pid, kix_pid);

fprintf('Max |z| (4-durum LQR)       = %.4f\n', max(abs(eig(sys_d4.A - sys_d4.B * K_lqr))));
fprintf('Max |z| (4-durum Kaskad PD) = %.4f\n', max(abs(eig(sys_d4.A - sys_d4.B * K_pid))));
fprintf('Max |z| (5-durum LQI)       = %.4f\n', max(abs(eig(sys_d5.A - sys_d5.B * K_lqi))));
fprintf('Max |z| (5-durum Kaskad PID)= %.4f\n', max(abs(eig(sys_d5.A - sys_d5.B * K_pid5))));