#include "stm32f4xx.h"
#include <stdint.h>
#include <math.h>

/*
 * Black Pill (STM32F401C) - 250 Hz Ters Sarkac Kontrol + 125 Hz (12 sn) SRAM Kaydedici
 * Ozellikler: Yonlu Duvarli Swing-Up + Auto-Recover + LQI (ctrl_mode=0)
 *             + Kaskad PID (ctrl_mode=1) + 12 sn SRAM Logger (24 KB)
 *
 * Donanim:
 *   Saat : 84 MHz (Dahili 16 MHz HSI -> PLL)
 *   PB8  : DMA860H PUL- (5V FT, Open-Drain) -> TIM2 (2 MHz 32-bit adim uretici)
 *   PB9  : DMA860H DIR- (5V FT, Open-Drain)
 *   PB6  : Koyo Faz A   (5V FT, AF2)        -> TIM4 Encoder Mode 3 (4x = 10000 sayim/devir)
 *   PB7  : Koyo Faz B   (5V FT, AF2)
 *   TIM3 : 250 Hz (4.000 ms) sabit kontrol dongusu kesmesi
 *   TIM5 : 1 MHz (1 us) 32-bit serbest zamanlayici
 *   PA0  : Black Pill KEY butonu -> Fiziksel Acil Durdurma (Aktif LOW)
 *   PC13 : Mavi LED (IDLE: Sonuk | RECOVER: 1Hz | ARMING: 2Hz | SWINGUP: 4Hz | ACTIVE: Sabit | FAULT: 8Hz)
 *
 * Aci Konvansiyonu (+/-180 deg sabitli):
 *   Asagi serbest sarkik = +180.0 / -180.0 deg
 *   Tam tepe (denge)     =    0.0 deg
 */

/* --- DONANIM, FIZIK VE GUVENLIK SABITLERI --- */
#define PI_F                3.14159265f
#define CONTROL_DT          0.004f      /* 4 ms = 250 Hz */
#define GRAVITY_G           9.81f
#define PENDULUM_L_EFF      0.220f      /* 33 cm cubuk gercek efektif boyu */

#define PULSE_PER_REV       3200.0f     /* DMA860H 1/16 mikro adim (3200 pulse/rev) */
#define MM_PER_REV          40.0f       /* 20T GT2 kasnak = 40 mm */
#define STEPS_PER_MM        (PULSE_PER_REV / MM_PER_REV)   /* 80.0 adim/mm   */
#define STEPS_PER_METER     (STEPS_PER_MM * 1000.0f)       /* 80000.0 adim/m */

#define ENC_COUNTS_REV      10000       /* Koyo 2500 PPR * 4x (TIM4) */
#define ENC_HALF_REV        5000        /* 180 deg karsiligi */

#define MAX_TRAVEL_MM       230.0f      /* Sert ray limiti -> FAULT_RAIL_LIMIT */
#define SOFT_LIMIT_MM       175.0f      /* Yumusak ray siniri -> carpmadan RECOVER'a gecer */
#define MAX_TRAVEL_STEPS    ((int32_t)(MAX_TRAVEL_MM * STEPS_PER_MM))

/* Swing-Up yonlu yumusak duvar ve yakalama sinirlari */
#define SW_WALL_START_MM    85.0f       /* Bu mesafeden sonra koseye dogru pompalama kisilir */
#define SW_WALL_END_MM      130.0f      /* Bu mesafede koseye dogru pompalama 0 olur + fren devreye girer */
#define SW_CATCH_MAX_MM     135.0f      /* Yakalamaya yalnizca merkez civarinda izin ver */

#define ARM_ANGLE_DEG       8.0f        /* Elle kaldirmada (cmd_arm) yakalama penceresi (+/- deg) */
#define SWING_CATCH_DEG     15.0f       /* Swing-Up -> ACTIVE yakalama penceresi (+/- deg) */
#define SWING_CATCH_VEL     220.0f      /* Swing-Up -> ACTIVE maks acisal hiz (deg/sn) */

/* Fiziksel hiz/ivme sinirlari */
#define MIN_VEL_MM_S        0.15f       /* Dusuk hiz olu bolgesi */
#define MAX_VEL_MM_S        550.0f      /* Maks hiz = 550 mm/sn (44 kHz @ 3200 ppr) */
#define MAX_ACCEL_MS2       7.0f        /* Maks ivme = 7.0 m/sn^2 */
#define JOG_VEL_MM_S        40.0f       /* Manuel surus hizi = 40 mm/sn */

#define MIN_VEL_STEPS_S     (MIN_VEL_MM_S  * STEPS_PER_MM)
#define MAX_VEL_STEPS_S     (MAX_VEL_MM_S  * STEPS_PER_MM)
#define MAX_ACCEL_STEPS_S2  (MAX_ACCEL_MS2 * STEPS_PER_METER)
#define JOG_VEL_STEPS_S     (JOG_VEL_MM_S  * STEPS_PER_MM)
#define PULSE_HIGH_US       4U          /* DMA860H min 2.5 us darbe genisligi */

#define CART_INT_LIMIT_MS   1.60f       /* Konum integrali anti-windup siniri (+/- 1.60 m*sn) */

/* SRAM Veri Kaydedici Sabiti */
#define LOG_LEN             1500U       /* 1500 * 8 ms (125 Hz) = 12.0 sn (24 KB SRAM) */

/* --- DURUM VE HATA KODLARI --- */
#define STATE_IDLE          0U
#define STATE_ARMING        1U
#define STATE_ACTIVE        2U
#define STATE_JOG           3U
#define STATE_FAULT         4U
#define STATE_SWINGUP       5U
#define STATE_RECOVER       6U          /* Birak -> frenle -> merkeze don -> tekrar Swing-Up */

#define FAULT_NONE          0U
#define FAULT_RAIL_LIMIT    1U
#define FAULT_ANGLE_LIMIT   2U
#define FAULT_ESTOP         3U

/* =========================================================================
 * KEIL WATCH 1 CANLI IZLEME VE KONTROL DEGISKENLERI
 * ========================================================================= */

/* 1. Canli Telemetri (Sadece Oku) */
volatile uint8_t  sys_state       = STATE_IDLE;
volatile uint8_t  fault_code      = FAULT_NONE;
volatile float    angle_deg       = 180.0f;   /* Daima (-180.0 .. +180.0] araliginda */
volatile float    angle_avg_deg   = 0.0f;     /* Aktif dengedeki ortalama aci sapmasi */
volatile float    angle_vel_degs  = 0.0f;     /* Aci hizi (deg/sn) */
volatile float    cart_mm         = 0.0f;     /* Araba konumu (mm) */
volatile float    cart_vel_mms    = 0.0f;     /* Araba hizi (mm/sn) */
volatile float    cart_int_m      = 0.0f;     /* Konum integrali (m*sn) */
volatile float    pid_ref_deg     = 0.0f;     /* Kaskad PID dis dongusunun hedef acisi (deg) */
volatile float    swing_energy    = -2.0f;    /* Normalize enerji (-2.0: asagi | 0.0: tepe) */
volatile uint32_t overrun_count   = 0U;       /* Kontrol aktifken 0 kalmalidir */

/* 2. Kontrol Modu Secimi ve Hedef Konum */
volatile uint8_t  ctrl_mode       = 1U;       /* 0: 5-Durumlu LQI | 1: Kaskad PID */
volatile float    cart_ref_mm     = 0.0f;     /* Denge sirasinda hedef konum (+/-120 mm arasi) */

/* 3. Polarite ve Ortak Ayarlar */
volatile int8_t   motor_dir_sign   =  1;
volatile int8_t   encoder_dir_sign = -1;
volatile float    angle_trim_deg   =  0.0f;   /* Sifirlandi (sabit aci kaymasini temizler) */
volatile float    d_alpha          =  0.18f;  /* Acisal hiz turev filtresi */

/* 4. 5-DURUMLU LQI KAZANCLARI (ctrl_mode = 0 iken aktif) */
volatile float    k_theta         = 42.76f;
volatile float    k_omega         =  6.00f;
volatile float    k_x             =  8.03f;
volatile float    k_v             =  7.86f;
volatile float    k_i             =  2.35f;

/* 5. KASKAD PID KAZANCLARI (ctrl_mode = 1 iken aktif) */
volatile float    pid_th_kp       =  59.31f;   /* Ic dongu aci oransal (1/sn^2)          */
volatile float    pid_th_kd       =  6.56f;   /* Ic dongu aci turev (1/sn)              */
volatile float    pid_x_kp        =  0.275f;  /* Dis dongu konum oransal (rad/m)        */
volatile float    pid_x_kd        =  0.250f;  /* Dis dongu konum turev (rad*sn/m)       */
volatile float    pid_x_ki        =  0.070f;  /* Dis dongu konum integral (rad/(m*sn))  */
volatile float    pid_max_ref_deg =  6.00f;   /* Yakalama icin hedef aci tavan (+/- deg) */

/* 6. Swing-Up ve Otomatik Toparlanma Parametreleri */
volatile float    k_swing         =  6.00f;   /* Enerji pompalama kazanci             */
volatile float    sw_max_accel    =  4.50f;   /* Swing-Up maks pompalama ivmesi       */
volatile float    sw_kx           =  13.00f;   /* Swing-Up ray merkezleme yayi         */
volatile float    sw_kv           =  2.50f;   /* Swing-Up araba hiz sonumu            */
volatile float    sw_e_target     =  0.06f;   /* Hedef enerji                         */
volatile uint8_t  auto_recover    =  1U;      /* 1: Dusunce birakip merkeze doner ve tekrar kaldirir */
volatile float    drop_angle_deg  =  24.0f;    /* Bu aciyi gecince kenara kosmadan birakir */

/* 7. Watch 1 Komutlari (1 yazip Enter'a bas -> otomatik 0'a doner; cmd_jog haric) */
volatile uint8_t  cmd_zero_enc    = 0U;       /* 1: Asagi sarkikken 180 deg sifirla   */
volatile uint8_t  cmd_zero_cart   = 0U;       /* 1: Araba merkezini 0.0 mm yap        */
volatile int8_t   cmd_jog         = 0;        /* +1: Saga | -1: Sola | 0: Dur         */
volatile uint8_t  cmd_arm         = 0U;       /* 1: Elle kaldirip yakalama modu       */
volatile uint8_t  cmd_swingup     = 0U;       /* 1: OTOMATIK SWING-UP + DENGELEME     */
volatile uint8_t  cmd_stop        = 0U;       /* 1: ACIL DURDURMA                     */
volatile uint8_t  cmd_clear       = 0U;       /* 1: Hatayi temizle -> IDLE            */

/* 8. SRAM Veri Kaydedici Degiskenleri (Watch 1'e cmd_log ve log_state ekle) */
typedef struct {
    float x_mm;
    float th_deg;
    float u_ms2;
    float ref_mm;
} LogSample_t;

volatile LogSample_t log_buf[LOG_LEN];
volatile uint16_t    log_idx       = 0U;
volatile uint8_t     log_state     = 0U;      /* 0: Bos | 1: Kaydediyor | 2: Bitti */
volatile uint8_t     cmd_log       = 0U;      /* 1: 12 sn serbest | 2: 0->80 mm otomatik adim */
static   uint8_t     log_auto_step = 0U;
static   uint8_t     log_div       = 0U;      /* 250 Hz -> 125 Hz (8 ms) kayit bolucusu */

/* --- IC DURUM VE KESME DEGISKENLERI --- */
static volatile int32_t  cart_steps       = 0;
static volatile int8_t   step_dir         = 0;
static volatile uint8_t  limit_fault_flag = 0U;
static volatile uint8_t  control_tick     = 0U;

static int32_t  enc_count        = ENC_HALF_REV;
static uint16_t prev_tim4_cnt    = 0U;
static float    cmd_vel_sps      = 0.0f;
static float    prev_angle_rad   = PI_F;
static float    angle_vel_rads   = 0.0f;
static uint16_t swing_kick_ticks = 0U;
static float    swing_kick_dir   = 1.0f;
static uint16_t recover_ticks    = 0U;
static uint16_t led_div          = 0U;

static float abs_f(float x)
{
    return (x < 0.0f) ? -x : x;
}

/* =========================================================================
 * DONANIM KURULUMU (84 MHz HSI PLL + TIM2/TIM3/TIM4/TIM5 + GPIO)
 * ========================================================================= */

static void clock_init_84mhz(void)
{
    RCC->CR |= (1U << 0U);
    while ((RCC->CR & (1U << 1U)) == 0U) {}

    FLASH->ACR = (2U << 0U) | (1U << 8U) | (1U << 9U) | (1U << 10U);

    RCC->CR &= ~(1U << 24U);
    while ((RCC->CR & (1U << 25U)) != 0U) {}

    RCC->PLLCFGR = (8U   << 0U)  | /* PLLM = 8  */
                   (168U << 6U)  | /* PLLN = 168 */
                   (1U   << 16U) | /* PLLP = 01 (/4) */
                   (0U   << 22U) | /* PLLSRC = HSI */
                   (7U   << 24U);  /* PLLQ = 7 (48 MHz) */

    RCC->CFGR &= ~((0xFU << 4U) | (7U << 10U) | (7U << 13U) | (3U << 0U));
    RCC->CFGR |=  (4U << 10U);     /* PPRE1 = 100 (/2) */

    RCC->CR |= (1U << 24U);
    while ((RCC->CR & (1U << 25U)) == 0U) {}

    RCC->CFGR |= (2U << 0U);
    while ((RCC->CFGR & (3U << 2U)) != (2U << 2U)) {}
}

static void gpio_led_key_init(void)
{
    RCC->AHB1ENR |= (1U << 0U) | (1U << 2U);
    (void)RCC->AHB1ENR;

    GPIOA->MODER &= ~(3U << 0U);
    GPIOA->PUPDR &= ~(3U << 0U);
    GPIOA->PUPDR |=  (1U << 0U);

    GPIOC->BSRR    =  (1U << 13U);
    GPIOC->OTYPER &= ~(1U << 13U);
    GPIOC->MODER  &= ~(3U << 26U);
    GPIOC->MODER  |=  (1U << 26U);
}

static void led_on(void)  { GPIOC->BSRR = (1U << (13U + 16U)); }
static void led_off(void) { GPIOC->BSRR = (1U << 13U); }

static void tim5_us_init(void)
{
    RCC->APB1ENR |= (1U << 3U);
    (void)RCC->APB1ENR;

    TIM5->CR1 = 0U;
    TIM5->PSC = 83U;
    TIM5->ARR = 0xFFFFFFFFU;
    TIM5->EGR = (1U << 0U);
    TIM5->SR  = 0U;
    TIM5->CR1 = (1U << 0U);
}

static void dma860h_tim2_init(void)
{
    RCC->AHB1ENR |= (1U << 1U);
    RCC->APB1ENR |= (1U << 0U);
    (void)RCC->AHB1ENR;
    (void)RCC->APB1ENR;

    GPIOB->BSRR     =  (1U << 8U) | (1U << 9U);
    GPIOB->OTYPER  |=  (1U << 8U) | (1U << 9U);
    GPIOB->PUPDR   &= ~((3U << 16U) | (3U << 18U));
    GPIOB->OSPEEDR &= ~((3U << 16U) | (3U << 18U));
    GPIOB->OSPEEDR |=  ((1U << 16U) | (1U << 18U));
    GPIOB->MODER   &= ~((3U << 16U) | (3U << 18U));
    GPIOB->MODER   |=  ((1U << 16U) | (1U << 18U));

    TIM2->CR1  = 0U;
    TIM2->PSC  = 41U;        /* 2 MHz (0.5 us / tick) */
    TIM2->ARR  = 65535U;
    TIM2->EGR  = (1U << 0U);
    TIM2->SR   = 0U;
    TIM2->DIER = (1U << 0U);

    NVIC_SetPriority(TIM2_IRQn, 0U);
    NVIC_EnableIRQ(TIM2_IRQn);
}

static void encoder_tim4_init(void)
{
    RCC->AHB1ENR |= (1U << 1U);
    RCC->APB1ENR |= (1U << 2U);
    (void)RCC->AHB1ENR;
    (void)RCC->APB1ENR;

    GPIOB->MODER  &= ~((3U << 12U) | (3U << 14U));
    GPIOB->MODER  |=  ((2U << 12U) | (2U << 14U));
    GPIOB->AFR[0] &= ~((0xFU << 24U) | (0xFU << 28U));
    GPIOB->AFR[0] |=  ((2U   << 24U) | (2U   << 28U));
    GPIOB->PUPDR  &= ~((3U << 12U) | (3U << 14U));

    TIM4->CR1   = 0U;
    TIM4->PSC   = 0U;
    TIM4->ARR   = 0xFFFFU;
    TIM4->CCMR1 = (1U << 0U) | (10U << 4U) | (1U << 8U) | (10U << 12U);
    TIM4->CCER  = 0U;
    TIM4->SMCR  = (3U << 0U);
    TIM4->CNT   = 0U;
    TIM4->CR1   = (1U << 0U);

    prev_tim4_cnt = (uint16_t)TIM4->CNT;
}

static void tim3_250hz_init(void)
{
    RCC->APB1ENR |= (1U << 1U);
    (void)RCC->APB1ENR;

    TIM3->CR1  = 0U;
    TIM3->PSC  = 8399U;
    TIM3->ARR  = 39U;        /* Tam 250 Hz (4.000 ms) */
    TIM3->EGR  = (1U << 0U);
    TIM3->SR   = 0U;
    TIM3->DIER = (1U << 0U);
    TIM3->CR1  = (1U << 0U);

    NVIC_SetPriority(TIM3_IRQn, 1U);
    NVIC_EnableIRQ(TIM3_IRQn);
}

/* =========================================================================
 * KESME RUTINLERI (ISR)
 * ========================================================================= */

void TIM2_IRQHandler(void)
{
    if ((TIM2->SR & (1U << 0U)) == 0U)
    {
        return;
    }
    TIM2->SR &= ~(1U << 0U);

    if (step_dir > 0)
    {
        if (cart_steps >= MAX_TRAVEL_STEPS)
        {
            TIM2->CR1 &= ~(1U << 0U);
            step_dir = 0;
            limit_fault_flag = 1U;
            return;
        }
        GPIOB->BSRR = (1U << (8U + 16U));
        cart_steps++;
    }
    else if (step_dir < 0)
    {
        if (cart_steps <= -MAX_TRAVEL_STEPS)
        {
            TIM2->CR1 &= ~(1U << 0U);
            step_dir = 0;
            limit_fault_flag = 1U;
            return;
        }
        GPIOB->BSRR = (1U << (8U + 16U));
        cart_steps--;
    }
    else
    {
        return;
    }

    uint32_t t0 = TIM5->CNT;
    while ((uint32_t)(TIM5->CNT - t0) < PULSE_HIGH_US) {}
    GPIOB->BSRR = (1U << 8U);
}

void TIM3_IRQHandler(void)
{
    if ((TIM3->SR & (1U << 0U)) != 0U)
    {
        TIM3->SR &= ~(1U << 0U);
        if (control_tick != 0U)
        {
            overrun_count++;
        }
        control_tick = 1U;
    }
}

/* =========================================================================
 * STEP SURUCU VE GUVENLIK FONKSIYONLARI
 * ========================================================================= */

static void stop_stepper_hw(void)
{
    __disable_irq();
    TIM2->CR1  &= ~(1U << 0U);
    TIM2->SR   &= ~(1U << 0U);
    step_dir    = 0;
    GPIOB->BSRR = (1U << 8U);
    __enable_irq();
}

static void stop_stepper_full(void)
{
    stop_stepper_hw();
    cmd_vel_sps      = 0.0f;
    cart_vel_mms     = 0.0f;
    cart_int_m       = 0.0f;
    pid_ref_deg      = 0.0f;
    swing_kick_ticks = 0U;
    recover_ticks    = 0U;
}

static void set_stepper_velocity(float vel_sps)
{
    if (vel_sps >  MAX_VEL_STEPS_S) { vel_sps =  MAX_VEL_STEPS_S; }
    if (vel_sps < -MAX_VEL_STEPS_S) { vel_sps = -MAX_VEL_STEPS_S; }

    float abs_vel = abs_f(vel_sps);
    if (abs_vel < MIN_VEL_STEPS_S)
    {
        stop_stepper_hw();
        return;
    }

    int8_t   new_dir = (vel_sps > 0.0f) ? 1 : -1;
    uint32_t ticks   = (uint32_t)(2000000.0f / abs_vel);
    if (ticks < 40U) { ticks = 40U; }     /* Maks 50 kHz */
    uint32_t new_arr = ticks - 1U;

    __disable_irq();
    if (new_dir != step_dir)
    {
        TIM2->CR1 &= ~(1U << 0U);
        step_dir   = new_dir;

        if (((int32_t)new_dir * (int32_t)motor_dir_sign) > 0)
        {
            GPIOB->BSRR = (1U << (9U + 16U));
        }
        else
        {
            GPIOB->BSRR = (1U << 9U);
        }

        TIM2->ARR = new_arr;
        TIM2->CNT = new_arr >> 1U;
        TIM2->SR &= ~(1U << 0U);
        TIM2->CR1 |= (1U << 0U);
    }
    else
    {
        TIM2->ARR = new_arr;
        if (TIM2->CNT >= new_arr)
        {
            TIM2->CNT = (new_arr > 2U) ? (new_arr - 2U) : 0U;
        }
    }
    __enable_irq();
}

static void trigger_fault(uint8_t code)
{
    stop_stepper_full();
    log_auto_step = 0U;
    sys_state     = STATE_FAULT;
    fault_code    = code;
    cmd_jog       = 0;
}

static void enter_recover(void)
{
    cart_int_m       = 0.0f;
    pid_ref_deg      = 0.0f;
    cart_ref_mm      = 0.0f;
    log_auto_step    = 0U;
    swing_kick_ticks = 0U;
    recover_ticks    = 0U;
    sys_state        = STATE_RECOVER;
}

/* =========================================================================
 * WATCH 1 KOMUTLARI VE 250 Hz KONTROL DONGUSU
 * ========================================================================= */

static void process_watch_commands(void)
{
    if (((GPIOA->IDR & (1U << 0U)) == 0U) || (cmd_stop != 0U))
    {
        cmd_stop = 0U;
        if (sys_state != STATE_FAULT)
        {
            trigger_fault(FAULT_ESTOP);
        }
        return;
    }

    if (cmd_clear != 0U)
    {
        cmd_clear = 0U;
        stop_stepper_full();
        __disable_irq();
        limit_fault_flag = 0U;
        __enable_irq();
        fault_code    = FAULT_NONE;
        sys_state     = STATE_IDLE;
        cmd_jog       = 0;
        angle_avg_deg = 0.0f;
    }

    if (cmd_zero_enc != 0U)
    {
        cmd_zero_enc = 0U;
        if ((sys_state == STATE_IDLE) || (sys_state == STATE_FAULT))
        {
            enc_count      = ENC_HALF_REV;
            prev_angle_rad = PI_F;
            angle_vel_rads = 0.0f;
        }
    }

    if (cmd_zero_cart != 0U)
    {
        cmd_zero_cart = 0U;
        if ((sys_state == STATE_IDLE) || (sys_state == STATE_FAULT))
        {
            stop_stepper_full();
            __disable_irq();
            cart_steps       = 0;
            limit_fault_flag = 0U;
            __enable_irq();
        }
    }

    if (cmd_arm != 0U)
    {
        cmd_arm = 0U;
        if (sys_state != STATE_FAULT)
        {
            stop_stepper_full();
            cmd_jog   = 0;
            sys_state = STATE_ARMING;
        }
    }

    if (cmd_swingup != 0U)
    {
        cmd_swingup = 0U;
        if (sys_state != STATE_FAULT)
        {
            stop_stepper_full();
            cmd_jog          = 0;
            cart_ref_mm      = 0.0f;
            swing_kick_ticks = 45U;  /* 0.18 sn baslangic itkisi */
            swing_kick_dir   = (cart_steps > 0) ? -1.0f : 1.0f;
            sys_state        = STATE_SWINGUP;
        }
    }

    if ((sys_state == STATE_IDLE) || (sys_state == STATE_JOG))
    {
        if (cmd_jog != 0)
        {
            sys_state = STATE_JOG;
        }
        else if (sys_state == STATE_JOG)
        {
            stop_stepper_full();
            sys_state = STATE_IDLE;
        }
    }

    if (cmd_log != 0U)
    {
        uint8_t mode = cmd_log;
        cmd_log = 0U;
        if ((mode == 1U) || ((mode == 2U) && (sys_state == STATE_ACTIVE)))
        {
            if (mode == 2U)
            {
                cart_ref_mm   = 0.0f;
                log_auto_step = 1U;
            }
            else
            {
                log_auto_step = 0U;
            }
            log_idx   = 0U;
            log_div   = 0U;
            log_state = 1U;
        }
    }
}

static void run_control_step(void)
{
    float last_accel_ms2 = 0.0f;

    /* 1. Enkoder okumasi ve turev filtresi */
    uint16_t now_cnt = (uint16_t)TIM4->CNT;
    int16_t  delta   = (int16_t)(now_cnt - prev_tim4_cnt);
    prev_tim4_cnt    = now_cnt;

    enc_count += (int32_t)delta * (int32_t)encoder_dir_sign;

    int32_t mod_enc = enc_count % ENC_COUNTS_REV;
    if (mod_enc >  ENC_HALF_REV)  { mod_enc -= ENC_COUNTS_REV; }
    if (mod_enc <= -ENC_HALF_REV) { mod_enc += ENC_COUNTS_REV; }

    float raw_angle_deg = (float)mod_enc * (360.0f / (float)ENC_COUNTS_REV);
    float raw_angle_rad = raw_angle_deg * (PI_F / 180.0f);

    float d_angle = raw_angle_rad - prev_angle_rad;
    if (d_angle >  PI_F) { d_angle -= 2.0f * PI_F; }
    if (d_angle < -PI_F) { d_angle += 2.0f * PI_F; }
    float raw_vel_rads = d_angle / CONTROL_DT;

    float alpha = d_alpha;
    if (alpha < 0.05f) { alpha = 0.05f; }
    if (alpha > 1.00f) { alpha = 1.00f; }
    angle_vel_rads += alpha * (raw_vel_rads - angle_vel_rads);
    prev_angle_rad  = raw_angle_rad;

    float cur_angle_deg = raw_angle_deg + angle_trim_deg;
    if (cur_angle_deg >  180.0f) { cur_angle_deg -= 360.0f; }
    if (cur_angle_deg <= -180.0f) { cur_angle_deg += 360.0f; }
    float cur_angle_rad = cur_angle_deg * (PI_F / 180.0f);

    angle_deg      = cur_angle_deg;
    angle_vel_degs = angle_vel_rads * (180.0f / PI_F);

    /* 2. Araba konumu ve donanim limit bayragi */
    __disable_irq();
    int32_t raw_steps = cart_steps;
    uint8_t hard_lim  = limit_fault_flag;
    if (hard_lim != 0U) { limit_fault_flag = 0U; }
    __enable_irq();

    float cur_cart_mm = (float)raw_steps / STEPS_PER_MM;
    float cur_cart_m  = (float)raw_steps / STEPS_PER_METER;
    float cur_vel_ms  = cmd_vel_sps / STEPS_PER_METER;

    cart_mm      = cur_cart_mm;
    cart_vel_mms = cur_vel_ms * 1000.0f;

    /* 3. Sert ray limiti guvenligi (son savunma hatti: +/-230 mm) */
    if ((hard_lim != 0U) && (sys_state != STATE_FAULT))
    {
        trigger_fault(FAULT_RAIL_LIMIT);
    }

    if (((sys_state == STATE_ACTIVE)  ||
         (sys_state == STATE_SWINGUP) ||
         (sys_state == STATE_RECOVER) ||
         (sys_state == STATE_JOG))    &&
        (abs_f(cur_cart_mm) >= MAX_TRAVEL_MM))
    {
        if (((cur_cart_mm >=  MAX_TRAVEL_MM) && (cmd_vel_sps > 0.0f)) ||
            ((cur_cart_mm <= -MAX_TRAVEL_MM) && (cmd_vel_sps < 0.0f)))
        {
            trigger_fault(FAULT_RAIL_LIMIT);
        }
    }

    /* 4. Durum makinesi */
    switch (sys_state)
    {
        case STATE_IDLE:
        case STATE_FAULT:
            if ((step_dir != 0) || (cmd_vel_sps != 0.0f))
            {
                stop_stepper_full();
            }
            break;

        case STATE_ARMING:
            if ((abs_f(cur_angle_deg) <= ARM_ANGLE_DEG) &&
                (abs_f(cur_cart_mm) < (SOFT_LIMIT_MM - 15.0f)))
            {
                sys_state      = STATE_ACTIVE;
                cmd_vel_sps    = 0.0f;
                cart_int_m     = 0.0f;
                pid_ref_deg    = 0.0f;
                angle_avg_deg  = cur_angle_deg;
                prev_angle_rad = raw_angle_rad;
                angle_vel_rads = 0.0f;
            }
            break;

        case STATE_RECOVER:
        {
            recover_ticks++;

            float accel_ms2;
            if (((cur_cart_mm >  140.0f) && (cur_vel_ms >  0.04f)) ||
                ((cur_cart_mm < -140.0f) && (cur_vel_ms < -0.04f)))
            {
                accel_ms2 = (cur_vel_ms > 0.0f) ? -MAX_ACCEL_MS2 : MAX_ACCEL_MS2;
            }
            else
            {
                accel_ms2 = -(18.0f * cur_cart_m) - (8.5f * cur_vel_ms);
                if (accel_ms2 >  3.0f) { accel_ms2 =  3.0f; }
                if (accel_ms2 < -3.0f) { accel_ms2 = -3.0f; }
            }

            float accel_sps2 = accel_ms2 * STEPS_PER_METER;
            if (accel_sps2 >  MAX_ACCEL_STEPS_S2) { accel_sps2 =  MAX_ACCEL_STEPS_S2; }
            if (accel_sps2 < -MAX_ACCEL_STEPS_S2) { accel_sps2 = -MAX_ACCEL_STEPS_S2; }
            last_accel_ms2 = accel_sps2 / STEPS_PER_METER;

            cmd_vel_sps += accel_sps2 * CONTROL_DT;
            if (cmd_vel_sps >  MAX_VEL_STEPS_S) { cmd_vel_sps =  MAX_VEL_STEPS_S; }
            if (cmd_vel_sps < -MAX_VEL_STEPS_S) { cmd_vel_sps = -MAX_VEL_STEPS_S; }

            set_stepper_velocity(cmd_vel_sps);

            if ((recover_ticks >= 150U) &&
                (abs_f(cur_cart_mm) < 20.0f) &&
                (abs_f(cur_vel_ms)  < 0.06f) &&
                (abs_f(cur_angle_deg) > 100.0f))
            {
                if ((abs_f(cur_angle_deg) > 165.0f) && (abs_f(angle_vel_degs) < 35.0f))
                {
                    swing_kick_ticks = 45U;
                    swing_kick_dir   = (cart_steps > 0) ? -1.0f : 1.0f;
                }
                else
                {
                    swing_kick_ticks = 0U;
                }
                sys_state = STATE_SWINGUP;
            }
            break;
        }

        case STATE_SWINGUP:
        {
            /* Pompalama sirasinda ray kenarina yaklasirsa carpmadan merkeze cek */
            if ((auto_recover != 0U) && (abs_f(cur_cart_mm) > (SOFT_LIMIT_MM + 10.0f)))
            {
                enter_recover();
                break;
            }

            float cos_th = cosf(cur_angle_rad);
            float e_norm = (0.5f * (PENDULUM_L_EFF / GRAVITY_G) * angle_vel_rads * angle_vel_rads)
                         + (cos_th - 1.0f);
            swing_energy = e_norm;

            /* Tepe yakalama kosulu: yalnizca merkez bolgesinde (SW_CATCH_MAX_MM icinde) gecis */
            if ((abs_f(cur_angle_deg) <= SWING_CATCH_DEG) &&
                (abs_f(angle_vel_degs) <= SWING_CATCH_VEL) &&
                (abs_f(cur_cart_mm) < SW_CATCH_MAX_MM))
            {
                sys_state     = STATE_ACTIVE;
                cart_int_m    = 0.0f;
                pid_ref_deg   = 0.0f;
                angle_avg_deg = cur_angle_deg;
                break;
            }

            float accel_ms2;
            if (swing_kick_ticks > 0U)
            {
                swing_kick_ticks--;
                accel_ms2 = swing_kick_dir * 3.0f;
            }
            else
            {
                float pump_sig = angle_vel_rads * cos_th * 1.5f;
                if (pump_sig >  1.0f) { pump_sig =  1.0f; }
                if (pump_sig < -1.0f) { pump_sig = -1.0f; }

                float a_pump = -k_swing * (sw_e_target - e_norm) * pump_sig;
                if (a_pump >  sw_max_accel) { a_pump =  sw_max_accel; }
                if (a_pump < -sw_max_accel) { a_pump = -sw_max_accel; }

                /* Yonlu yumusak duvar: 85..130 mm arasinda yalnizca koseye iten a_pump kisilir,
                 * merkeze dogru pompalamaya %100 izin verilir */
                float wall_span = SW_WALL_END_MM - SW_WALL_START_MM;
                if ((cur_cart_mm > SW_WALL_START_MM) && (a_pump > 0.0f))
                {
                    float scale = (SW_WALL_END_MM - cur_cart_mm) / wall_span;
                    if (scale < 0.0f) { scale = 0.0f; }
                    a_pump *= scale;
                }
                else if ((cur_cart_mm < -SW_WALL_START_MM) && (a_pump < 0.0f))
                {
                    float scale = (SW_WALL_END_MM + cur_cart_mm) / wall_span;
                    if (scale < 0.0f) { scale = 0.0f; }
                    a_pump *= scale;
                }

                float a_center = -(sw_kx * cur_cart_m) - (sw_kv * cur_vel_ms);

                /* 130 mm disina dogru kalan hiz varsa yalnizca disa hizi frenle */
                if (((cur_cart_mm >  SW_WALL_END_MM) && (cur_vel_ms >  0.02f)) ||
                    ((cur_cart_mm < -SW_WALL_END_MM) && (cur_vel_ms < -0.02f)))
                {
                    a_center -= 8.0f * cur_vel_ms;
                }

                accel_ms2 = a_pump + a_center;
            }

            float accel_sps2 = accel_ms2 * STEPS_PER_METER;
            if (accel_sps2 >  MAX_ACCEL_STEPS_S2) { accel_sps2 =  MAX_ACCEL_STEPS_S2; }
            if (accel_sps2 < -MAX_ACCEL_STEPS_S2) { accel_sps2 = -MAX_ACCEL_STEPS_S2; }
            last_accel_ms2 = accel_sps2 / STEPS_PER_METER;

            cmd_vel_sps += accel_sps2 * CONTROL_DT;
            if (cmd_vel_sps >  MAX_VEL_STEPS_S) { cmd_vel_sps =  MAX_VEL_STEPS_S; }
            if (cmd_vel_sps < -MAX_VEL_STEPS_S) { cmd_vel_sps = -MAX_VEL_STEPS_S; }

            set_stepper_velocity(cmd_vel_sps);
            break;
        }

        case STATE_ACTIVE:
        {
            if ((abs_f(cur_angle_deg) > drop_angle_deg) ||
                (abs_f(cur_cart_mm)   > SOFT_LIMIT_MM))
            {
                if (auto_recover != 0U)
                {
                    enter_recover();
                }
                else
                {
                    trigger_fault((abs_f(cur_cart_mm) > SOFT_LIMIT_MM)
                                  ? FAULT_RAIL_LIMIT : FAULT_ANGLE_LIMIT);
                }
                break;
            }

            angle_avg_deg += 0.002f * (cur_angle_deg - angle_avg_deg);

            if ((log_state == 1U) && (log_auto_step != 0U) &&
                (log_idx == 63U)  && (log_div == 0U))
            {
                cart_ref_mm = 80.0f; /* t = 0.504 sn'de otomatik +80 mm adim */
            }

            float ref_mm = cart_ref_mm;
            if (ref_mm >  120.0f) { ref_mm =  120.0f; }
            if (ref_mm < -120.0f) { ref_mm = -120.0f; }
            float cart_err_m = cur_cart_m - (ref_mm * 0.001f);

            float accel_ms2;
            if (ctrl_mode != 0U)
            {
                /* --- KASKAD PID MODU (ctrl_mode = 1) --- */
                float raw_ref_rad = -((pid_x_kp * cart_err_m) +
                                      (pid_x_kd * cur_vel_ms) +
                                      (pid_x_ki * cart_int_m));

                float max_ref_rad = pid_max_ref_deg * (PI_F / 180.0f);
                if (max_ref_rad < 0.0f) { max_ref_rad = 0.0f; }

                uint8_t saturated = 0U;
                if (raw_ref_rad >  max_ref_rad) { raw_ref_rad =  max_ref_rad; saturated = 1U; }
                if (raw_ref_rad < -max_ref_rad) { raw_ref_rad = -max_ref_rad; saturated = 1U; }

                if ((saturated == 0U) ||
                    ((raw_ref_rad >=  max_ref_rad) && (cart_err_m > 0.0f)) ||
                    ((raw_ref_rad <= -max_ref_rad) && (cart_err_m < 0.0f)))
                {
                    cart_int_m += cart_err_m * CONTROL_DT;
                    if (cart_int_m >  CART_INT_LIMIT_MS) { cart_int_m =  CART_INT_LIMIT_MS; }
                    if (cart_int_m < -CART_INT_LIMIT_MS) { cart_int_m = -CART_INT_LIMIT_MS; }
                }

                pid_ref_deg = raw_ref_rad * (180.0f / PI_F);

                accel_ms2 = (pid_th_kp * (cur_angle_rad - raw_ref_rad)) +
                            (pid_th_kd * angle_vel_rads);
            }
            else
            {
                /* --- 5-DURUMLU LQI MODU (ctrl_mode = 0) --- */
                pid_ref_deg = 0.0f;
                cart_int_m += cart_err_m * CONTROL_DT;
                if (cart_int_m >  CART_INT_LIMIT_MS) { cart_int_m =  CART_INT_LIMIT_MS; }
                if (cart_int_m < -CART_INT_LIMIT_MS) { cart_int_m = -CART_INT_LIMIT_MS; }

                accel_ms2 = (k_theta * cur_angle_rad)  +
                            (k_omega * angle_vel_rads) +
                            (k_x     * cart_err_m)     +
                            (k_v     * cur_vel_ms)     +
                            (k_i     * cart_int_m);
            }

            float accel_sps2 = accel_ms2 * STEPS_PER_METER;
            if (accel_sps2 >  MAX_ACCEL_STEPS_S2) { accel_sps2 =  MAX_ACCEL_STEPS_S2; }
            if (accel_sps2 < -MAX_ACCEL_STEPS_S2) { accel_sps2 = -MAX_ACCEL_STEPS_S2; }
            last_accel_ms2 = accel_sps2 / STEPS_PER_METER;

            cmd_vel_sps += accel_sps2 * CONTROL_DT;
            if (cmd_vel_sps >  MAX_VEL_STEPS_S) { cmd_vel_sps =  MAX_VEL_STEPS_S; }
            if (cmd_vel_sps < -MAX_VEL_STEPS_S) { cmd_vel_sps = -MAX_VEL_STEPS_S; }

            set_stepper_velocity(cmd_vel_sps);
            break;
        }

        case STATE_JOG:
            cmd_vel_sps = (cmd_jog > 0) ? JOG_VEL_STEPS_S : -JOG_VEL_STEPS_S;
            set_stepper_velocity(cmd_vel_sps);
            break;

        default:
            trigger_fault(FAULT_ESTOP);
            break;
    }

    /* 4b. SRAM veri kaydi (125 Hz = 8 ms, 1500 ornek = 12.0 sn, 24 KB SRAM) */
    if (log_state == 1U)
    {
        if (log_div == 0U)
        {
            if (log_idx < LOG_LEN)
            {
                log_buf[log_idx].x_mm   = cur_cart_mm;
                log_buf[log_idx].th_deg = cur_angle_deg;
                log_buf[log_idx].u_ms2  = last_accel_ms2;
                log_buf[log_idx].ref_mm = cart_ref_mm;
                log_idx++;
            }
            if (log_idx >= LOG_LEN)
            {
                log_state     = 2U;
                log_auto_step = 0U;
            }
        }
        log_div ^= 1U;
    }

    /* 5. PC13 Mavi LED durum gostergesi */
    led_div++;
    if ((sys_state == STATE_ACTIVE) || (sys_state == STATE_JOG))
    {
        led_on();
    }
    else if (sys_state == STATE_RECOVER)
    {
        if ((led_div / 125U) & 1U) { led_on(); } else { led_off(); } /* ~1 Hz */
    }
    else if (sys_state == STATE_ARMING)
    {
        if ((led_div / 62U) & 1U) { led_on(); } else { led_off(); }  /* ~2 Hz */
    }
    else if (sys_state == STATE_SWINGUP)
    {
        if ((led_div / 31U) & 1U) { led_on(); } else { led_off(); }  /* ~4 Hz */
    }
    else if (sys_state == STATE_FAULT)
    {
        if ((led_div / 15U) & 1U) { led_on(); } else { led_off(); }  /* ~8 Hz */
    }
    else
    {
        led_off();
    }
}

int main(void)
{
    SCB->CPACR |= (0xFU << 20U);
    __DSB();
    __ISB();

    clock_init_84mhz();
    gpio_led_key_init();
    tim5_us_init();
    dma860h_tim2_init();
    encoder_tim4_init();
    tim3_250hz_init();

    while (1)
    {
        process_watch_commands();

        uint8_t run_now = 0U;
        __disable_irq();
        if (control_tick != 0U)
        {
            control_tick = 0U;
            run_now = 1U;
        }
        __enable_irq();

        if (run_now != 0U)
        {
            run_control_step();
        }
    }
}