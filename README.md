# Ters Sarkaç (Inverted Pendulum) Kontrol Sistemi

Bu proje, lineer ray üzerinde hareket eden bir **Ters Sarkaç (Inverted Pendulum)** sisteminin matematiksel modellenmesi, sistem tanımlama (System Identification), MATLAB/Simulink üzerinde **PID**, **LQR** ve **Swing-Up** kontrolcü tasarımı, gürbüzlük (robustness) analizleri ve **STM32F401CC (Black Pill)** üzerinde **Keil uVision** ile gerçek zamanlı gömülü C uygulamasını içermektedir.

## Donanım Bileşenleri

| Bileşen | Model / Özellik |
| :--- | :--- |
| **Mikrodenetleyici** | STM32F401CC (Black Pill) |
| **Motor** | NEMA 23 Step Motor |
| **Motor Sürücü** | DMA860 Step Motor Sürücü |
| **Enkoder** | Koyo TRD 2500 PPR (Artımlı Döner Enkoder) |
| **Lineer Hareket** | MGN15 Lineer Ray ve Araba |
| **Geliştirme Ortamları** | Keil uVision (MDK-ARM) & MATLAB / Simulink |

## Kontrol Mimarisi
- **Kaldırma (Swing-Up):** Sarkacı aşağı konumdan dikey denge bölgesine çıkaran swing-up kontrolü
- **Dengeleme (Stabilization):** **PID** ve **LQR** (Linear Quadratic Regulator) kontrolcü tasarımı ve performans karşılaştırması
- **Örnekleme Frekansı:** **250 Hz** (`Ts = 4 ms`)

## Dosya Yapısı

### Gömülü Yazılım (Keil uVision)
- `main.c` — STM32F401CC üzerinde 250 Hz kontrol döngüsü, Koyo TRD 2500 enkoder okuma, Swing-Up / PID / LQR kontrol algoritmaları ve DMA860 step motor sürüş kodu.
- `TersSarkac.uvprojx` — Keil uVision proje dosyası.

### MATLAB & Simulink Analizleri
- `TersSarkacSistemModeli.slx` — Ters sarkaç sisteminin doğrusal olmayan dinamik ve kontrol Simulink modeli.
- `SysID_TersSarkac.m` — Fiziksel düzenekten toplanan verilerle sistem tanımlama (System Identification).
- `TersSarkacKatsayiHesaplari.m` — PID ve LQR kontrolcü kazanç / katsayı hesaplamaları.
- `Teorik_ve_Parametrik_Analizler.m` — Teorik model ve parametrik sistem analizleri.
- `SwingUp_Grafik.m` — Swing-up aşamasına ait performans ve faz/açı grafikleri.
- `Robustness_Lplant_Test.m` — Parametre belirsizliklerine karşı gürbüzlük (robustness) testleri.
- `Metrik_Karsilastirma.m` — PID ve LQR kontrolcülerinin performans metriklerinin karşılaştırılması.
- `Donanim_Simulasyon_Karsilastirma.m` — Gerçek donanım deney verileri ile Simulink sonuçlarının karşılaştırılması.
