
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include "MK64F12.h"
extern uint32_t SystemCoreClock;
extern void SystemCoreClockUpdate(void);

#ifndef GPIOB
#define GPIOB PTB
#endif
#ifndef GPIOE
#define GPIOE PTE
#endif

// Configurations
#define UART_BAUD          115200u
#define I2C_BAUD           400000u
#define LOOP_HZ            100u
#define LOG_DECIM          2u            //  50 hz
#define CAL_SAMPLES        200u          // 100 Hz
#define ALPHA              0.98f         // filter gyro

#define LEVEL_REF_AT_STARTUP 1u          // 1 = hold the pose at startup
#define IMU_MOUNT          2u            // detects the IMU mount //

#define USE_ML 0                         // 1 = learned controller (MODEL.h) drives the servos, PID is the fallback
#if USE_ML
#include "MODEL.h"                       // the machine learning model file
#define ML_N_IN        9                 // pitch,roll,gyro_p,gyro_r,ax,ay,az,pc_p,pc_r
#define ML_N_OUT       2                 // wr_p, wr_r
#define ML_MAX_DEV_DEG 25.0f             // model output further than this from the PID output is ignored
//checks the compile time of the model file
typedef char ml_shape_w_out[(sizeof(W) / sizeof(W[0])    == ML_N_OUT) ? 1 : -1];
typedef char ml_shape_w_in [(sizeof(W[0]) / sizeof(float) == ML_N_IN ) ? 1 : -1];
typedef char ml_shape_b    [(sizeof(b) / sizeof(float)    == ML_N_OUT) ? 1 : -1];
#endif

// calibration
#define CAL_HOLD_MODE      0u            // hold platform for calibration
#define AUTO_CAL           1u            // probes platform calibration
#define AUTO_SCALE_GAINS   0u           // not using
#define CAL_STEP_DEG       5.0f          // nudges motors
#define CAL_SETTLE_MS      800u          // wait after each nudge
#define CAL_MIN_GAIN       0.15f         // below this the axis is treated as not responding
#define PID_WITHOUT_SERVOS 1u            // updates PID without servos for IMU data
#define HAND_POSITION      1u            // servos released to move to IMU data after hand positioning of platform
#define HAND_MIN_MS        8000u         // 8 seconds to set level position of platform
#define HAND_STILL_DPS     6.0f          // platform counts as still when every gyro axis is below this

// PID
#define KP                 0.25f
#define KI                 0.8f
#define KD                 0.004f

// Servo Geometry - limits
#define SERVO_CENTER_US    1500u
#define SERVO_P_TRIM_US    0.0f          // fine tunes the center
#define SERVO_R_TRIM_US    0.0f
#define SERVO_MIN_US       1000u         // electrical backstop
#define SERVO_MAX_US       2000u
#define SERVO_US_PER_DEG   10.0f         // nominal
#define SERVO_LIMIT_DEG    15.0f         // new limits after hand posing
#define SERVO_HARD_DEG     40.0f         // absolute servo travel each side of centre (1100..1900 us at 10 us/deg)
#define SERVO_MAX_RATE_DPS 150.0f        // slew limit
#define SERVO_P_DIR        1.0f          // pitch direction
#define SERVO_R_DIR        1.0f			// roll direction
#define GYRO_P_SIGN        1.0f          // flips to -1 because IMU is upside down
#define GYRO_R_SIGN        1.0f          // flip to -1.0f if gyro roll rate opposes accel roll rate
#define DEADBAND_DEG       0.3f          // tilt tolerance as a result of sensitive IMU readings
#define SERVO_HYST_DEG     0.25f         // servos update when moved a "this" amount of degrees
#define FAULT_DEG          40.0f         // when tilt goes beyond limit, it resets

#define CH_PITCH           1u            //  PTC2
#define CH_ROLL            2u            //  PTC3
#define SERVO_PERIOD_MS    20u

// IMU: LSM6DSOX
#define REG_WHO_AM_I       0x0Fu
#define REG_CTRL1_XL       0x10u
#define REG_CTRL2_G        0x11u
#define REG_CTRL3_C        0x12u
#define REG_OUTX_L_G       0x22u
#define WHO_AM_I_VAL       0x6Cu
#define ACC_G_PER_LSB      0.000061f
#define GYR_DPS_PER_LSB    0.0175f

#define PI_F               3.14159265f
#define RAD2DEG            57.2957795f

static uint8_t g_addr = 0x6A;
static bool    g_flip = false;           //IMU is flipped?

//  timing
static void systick_init(void)
{
    SysTick->LOAD = 0x00FFFFFFu;
    SysTick->VAL  = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;
}

static void delay_ms(uint32_t ms)
{
    uint32_t per = SystemCoreClock / 1000u;
    while (ms--) {
        uint32_t start = SysTick->VAL;
        while (((start - SysTick->VAL) & 0x00FFFFFFu) < per) { }
    }
}

static void delay_us_approx(uint32_t us)
{
    uint32_t cycles = (SystemCoreClock / 1000000u) * us;
    while (cycles--) { __NOP(); }
}

// LED
static void led_init(void)
{
    SIM->SCGC5 |= SIM_SCGC5_PORTB_MASK | SIM_SCGC5_PORTE_MASK;
    PORTB->PCR[22] = PORT_PCR_MUX(1);   // red
    PORTB->PCR[21] = PORT_PCR_MUX(1);   // blue
    PORTE->PCR[26] = PORT_PCR_MUX(1);   // green
    GPIOB->PSOR = (1u << 22) | (1u << 21);
    GPIOE->PSOR = (1u << 26);
    GPIOB->PDDR |= (1u << 22) | (1u << 21);
    GPIOE->PDDR |= (1u << 26);
}
static void led_red(bool on)   { if (on) GPIOB->PCOR = 1u << 22; else GPIOB->PSOR = 1u << 22; }
static void led_green(bool on) { if (on) GPIOE->PCOR = 1u << 26; else GPIOE->PSOR = 1u << 26; }

static void fatal_blink(void)
{
    for (;;) { led_red(true); delay_ms(150); led_red(false); delay_ms(150); }
}

//  UART
static void uart_init(void)
{
    SIM->SCGC4 |= SIM_SCGC4_UART0_MASK;
    SIM->SCGC5 |= SIM_SCGC5_PORTB_MASK;
    PORTB->PCR[16] = PORT_PCR_MUX(3);
    PORTB->PCR[17] = PORT_PCR_MUX(3);
    UART0->C2 = 0;
    UART0->C1 = 0;
    uint32_t x32  = (2u * SystemCoreClock + UART_BAUD / 2u) / UART_BAUD;
    uint32_t sbr  = x32 >> 5;
    uint32_t brfa = x32 & 0x1Fu;
    UART0->BDH = (uint8_t)((UART0->BDH & ~0x1Fu) | ((sbr >> 8) & 0x1Fu));
    UART0->BDL = (uint8_t)(sbr & 0xFFu);
    UART0->C4  = (uint8_t)((UART0->C4 & ~UART_C4_BRFA_MASK) | UART_C4_BRFA(brfa));
    UART0->C2  = UART_C2_TE_MASK;
}

static void put_c(char c)
{
    while (!(UART0->S1 & UART_S1_TDRE_MASK)) { }
    UART0->D = (uint8_t)c;
}
static void put_s(const char *s) { while (*s) put_c(*s++); }

static void put_int(int32_t v)
{
    char t[12]; int n = 0;
    uint32_t u;
    if (v < 0) { put_c('-'); u = (uint32_t)(-v); } else u = (uint32_t)v;
    do { t[n++] = (char)('0' + u % 10u); u /= 10u; } while (u);
    while (n) put_c(t[--n]);
}

static void put_fixed(float v, int dec)
{
    static const int32_t pw[5] = { 1, 10, 100, 1000, 10000 };
    int32_t scale = pw[dec];
    bool neg = (v < 0.0f);
    if (neg) v = -v;
    if (v > 100000.0f) v = 100000.0f;
    int32_t n = (int32_t)(v * (float)scale + 0.5f);
    if (neg && n != 0) put_c('-');
    put_int(n / scale);
    if (dec) {
        put_c('.');
        int32_t fp = n % scale;
        for (int32_t d = scale / 10; d > 0; d /= 10) put_c((char)('0' + (fp / d) % 10));
    }
}

// I2C
static const uint16_t icr_div[64] = {
      20,  22,  24,  26,  28,  30,  34,  40,  28,  32,  36,  40,  44,  48,  56,  68,
      48,  56,  64,  72,  80,  88, 104, 128,  80,  96, 112, 128, 144, 160, 192, 240,
     160, 192, 224, 256, 288, 320, 384, 480, 320, 384, 448, 512, 576, 640, 768, 960,
     640, 768, 896,1024,1152,1280,1536,1920,1280,1536,1792,2048,2304,2560,3072,3840
};

static uint32_t bus_clock(void)
{
    uint32_t c  = SIM->CLKDIV1;
    uint32_t d1 = ((c & SIM_CLKDIV1_OUTDIV1_MASK) >> SIM_CLKDIV1_OUTDIV1_SHIFT) + 1u;
    uint32_t d2 = ((c & SIM_CLKDIV1_OUTDIV2_MASK) >> SIM_CLKDIV1_OUTDIV2_SHIFT) + 1u;
    return SystemCoreClock * d1 / d2;
}

static void i2c_init(void)
{
    SIM->SCGC4 |= SIM_SCGC4_I2C0_MASK;
    SIM->SCGC5 |= SIM_SCGC5_PORTE_MASK;
    PORTE->PCR[24] = PORT_PCR_MUX(5) | PORT_PCR_ODE_MASK | PORT_PCR_PE_MASK | PORT_PCR_PS_MASK;
    PORTE->PCR[25] = PORT_PCR_MUX(5) | PORT_PCR_ODE_MASK | PORT_PCR_PE_MASK | PORT_PCR_PS_MASK;
    uint32_t want = bus_clock() / I2C_BAUD, best = 0, bestdiv = 0xFFFFu;
    for (uint32_t i = 0; i < 64; i++)
        if (icr_div[i] >= want && icr_div[i] < bestdiv) { bestdiv = icr_div[i]; best = i; }
    I2C0->F  = I2C_F_MULT(0) | I2C_F_ICR(best);
    I2C0->C1 = I2C_C1_IICEN_MASK;
}

static int i2c_wait_iif(void)
{
    uint32_t t = 50000u;
    while (!(I2C0->S & I2C_S_IICIF_MASK)) if (--t == 0u) return -1;
    I2C0->S = I2C_S_IICIF_MASK;
    return 0;
}
static int i2c_send(uint8_t b)
{
    I2C0->D = b;
    if (i2c_wait_iif()) return -1;
    if (I2C0->S & I2C_S_RXAK_MASK) return -2;
    return 0;
}
static void i2c_stop_bus(void)
{
    I2C0->C1 &= (uint8_t)~(I2C_C1_MST_MASK | I2C_C1_TX_MASK | I2C_C1_TXAK_MASK);
    uint32_t t = 25000u;
    while ((I2C0->S & I2C_S_BUSY_MASK) && --t) { }
}
static void i2c_reset(void)
{
    I2C0->C1 = 0;
    I2C0->S  = I2C_S_IICIF_MASK | I2C_S_ARBL_MASK;
    I2C0->C1 = I2C_C1_IICEN_MASK;
}

// Clock SCL manually if a slave holds SDA low after a bus glitch, then re initialize I2C0.
static void i2c_bus_recover(void)
{
    I2C0->C1 = 0;
    I2C0->S  = I2C_S_IICIF_MASK | I2C_S_ARBL_MASK;

    PORTE->PCR[24] = PORT_PCR_MUX(1) | PORT_PCR_ODE_MASK | PORT_PCR_PE_MASK | PORT_PCR_PS_MASK;
    PORTE->PCR[25] = PORT_PCR_MUX(1) | PORT_PCR_ODE_MASK | PORT_PCR_PE_MASK | PORT_PCR_PS_MASK;
    GPIOE->PDDR |= (1u << 24);
    GPIOE->PDDR &= ~(1u << 25);
    GPIOE->PSOR = (1u << 24);
    delay_us_approx(5);

    for (int i = 0; i < 12; i++) {
        GPIOE->PCOR = (1u << 24);
        delay_us_approx(5);
        GPIOE->PSOR = (1u << 24);
        delay_us_approx(5);
    }

    // Sends a STOP condition: SDA low then SCL high then SDA high
    GPIOE->PDDR |= (1u << 25);
    GPIOE->PCOR = (1u << 25);
    delay_us_approx(5);
    GPIOE->PSOR = (1u << 24);
    delay_us_approx(5);
    GPIOE->PSOR = (1u << 25);
    delay_us_approx(5);

    i2c_init();
}

static int i2c_begin(uint8_t a7, bool rd)
{
    I2C0->C1 |= I2C_C1_TX_MASK;
    I2C0->C1 |= I2C_C1_MST_MASK;
    return i2c_send((uint8_t)((a7 << 1) | (rd ? 1u : 0u)));
}

static int i2c_write1(uint8_t a7, uint8_t reg, uint8_t val)
{
    int rc = i2c_begin(a7, false);
    if (!rc) rc = i2c_send(reg);
    if (!rc) rc = i2c_send(val);
    i2c_stop_bus();
    if (rc) i2c_reset();
    return rc;
}

static int i2c_read(uint8_t a7, uint8_t reg, uint8_t *dst, int n)
{
    int rc = i2c_begin(a7, false);
    if (!rc) rc = i2c_send(reg);
    if (!rc) { I2C0->C1 |= I2C_C1_RSTA_MASK; rc = i2c_send((uint8_t)((a7 << 1) | 1u)); }
    if (rc) { i2c_stop_bus(); i2c_reset(); return rc; }

    I2C0->C1 &= (uint8_t)~I2C_C1_TX_MASK;
    if (n == 1) I2C0->C1 |= I2C_C1_TXAK_MASK; else I2C0->C1 &= (uint8_t)~I2C_C1_TXAK_MASK;
    (void)I2C0->D;
    for (int i = 0; i < n; i++) {
        if (i2c_wait_iif()) { rc = -3; break; }
        if (i == n - 1) { I2C0->C1 &= (uint8_t)~I2C_C1_MST_MASK; dst[i] = I2C0->D; }
        else { if (i == n - 2) I2C0->C1 |= I2C_C1_TXAK_MASK; dst[i] = I2C0->D; }
    }
    i2c_stop_bus();
    if (rc) i2c_reset();
    return rc;
}

//servos
static uint32_t g_ftm_ticks_per_ms;

static void servo_write_us(uint32_t ch, float us)
{
    if (us < (float)SERVO_MIN_US) us = (float)SERVO_MIN_US;
    if (us > (float)SERVO_MAX_US) us = (float)SERVO_MAX_US;
    FTM0->CONTROLS[ch].CnV = (uint32_t)(us * (float)g_ftm_ticks_per_ms / 1000.0f);
}

// deg is relative to servo centre (+ per-servo trim); dir flips the sense
static void servo_write_deg(uint32_t ch, float deg, float dir)
{
    float trim = (ch == CH_PITCH) ? SERVO_P_TRIM_US : SERVO_R_TRIM_US;
    servo_write_us(ch, (float)SERVO_CENTER_US + trim + dir * deg * SERVO_US_PER_DEG);
}

// 0 % duty = no pulses - checks if servos are not connected
static void servo_release(void)
{
    FTM0->CONTROLS[CH_PITCH].CnV = 0;
    FTM0->CONTROLS[CH_ROLL].CnV  = 0;
}

static void servo_init(void)
{
    SIM->SCGC5 |= SIM_SCGC5_PORTC_MASK;
    SIM->SCGC6 |= SIM_SCGC6_FTM0_MASK;
    PORTC->PCR[2] = PORT_PCR_MUX(4);                     // FTM0_CH1
    PORTC->PCR[3] = PORT_PCR_MUX(4);                     // FTM0_CH2

    uint32_t clk = bus_clock();
    uint32_t ps = 0;
    while (ps < 7u && ((clk >> ps) / 1000u) * SERVO_PERIOD_MS > 65536u) ps++;
    g_ftm_ticks_per_ms = (clk >> ps) / 1000u;

    FTM0->SC = 0;
    FTM0->CNTIN = 0;
    FTM0->MOD = g_ftm_ticks_per_ms * SERVO_PERIOD_MS - 1u;
    FTM0->CONTROLS[CH_PITCH].CnSC = FTM_CnSC_MSB_MASK | FTM_CnSC_ELSB_MASK;
    FTM0->CONTROLS[CH_ROLL].CnSC  = FTM_CnSC_MSB_MASK | FTM_CnSC_ELSB_MASK;
    servo_release();
    FTM0->CNT = 0;
    FTM0->SC = FTM_SC_CLKS(1) | FTM_SC_PS(ps);
}

//  math
static float absf(float x) { return x < 0.0f ? -x : x; }

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static float wrap180(float a)
{
    while (a >  180.0f) a -= 360.0f;
    while (a < -180.0f) a += 360.0f;
    return a;
}

static float sqrt_f(float x)
{
    if (x <= 0.0f) return 0.0f;
    uint32_t i; float y;
    memcpy(&i, &x, 4);
    i = 0x1FBD1DF5u + (i >> 1);
    memcpy(&y, &i, 4);
    y = 0.5f * (y + x / y);
    y = 0.5f * (y + x / y);
    return y;
}

static float atan_poly(float x)                 // |x| <= 1
{
    float x2 = x * x;
    return x * (0.9998660f + x2 * (-0.3302995f + x2 * (0.1801410f + x2 * (-0.0851330f + x2 * 0.0208351f))));
}

static float atan2_f(float y, float x)
{
    float ax = absf(x), ay = absf(y);
    if (ax == 0.0f && ay == 0.0f) return 0.0f;
    float r = (ay > ax) ? (PI_F / 2.0f - atan_poly(ax / ay)) : atan_poly(ay / ax);
    if (x < 0.0f) r = PI_F - r;
    if (y < 0.0f) r = -r;
    return r;
}

// IMU
typedef struct { float ax, ay, az, gx, gy, gz; } imu_t;   // g and deg/s

static bool write_verify(uint8_t reg, uint8_t val)
{
    uint8_t rb = 0;
    return (i2c_write1(g_addr, reg, val) == 0) &&
           (i2c_read(g_addr, reg, &rb, 1) == 0) && (rb == val);
}

static bool imu_init(bool announce)
{
    static const uint8_t cand[2] = { 0x6A, 0x6B };
    uint8_t id = 0;
    bool found = false;
    for (int k = 0; k < 2; k++) {
        if (i2c_read(cand[k], REG_WHO_AM_I, &id, 1) == 0 && id == WHO_AM_I_VAL) {
            g_addr = cand[k]; found = true; break;
        }
    }
    if (!found) {
        if (announce) put_s("# ERROR: LSM6DSOX not found (check wiring / address)\r\n");
        return false;
    }

    i2c_write1(g_addr, REG_CTRL3_C, 0x01);               // software reset
    delay_ms(30);
    if (!write_verify(REG_CTRL3_C, 0x44)) { if (announce) put_s("# ERROR: CTRL3_C\r\n");  return false; }  // BDU, IF_INC
    if (!write_verify(REG_CTRL1_XL, 0x50)) { if (announce) put_s("# ERROR: CTRL1_XL\r\n"); return false; } // 208 Hz, 2 g
    if (!write_verify(REG_CTRL2_G, 0x54)) { if (announce) put_s("# ERROR: CTRL2_G\r\n");  return false; }  // 208 Hz, 500 dps
    delay_ms(60);
    if (announce) put_s("# LSM6DSOX initialized\r\n");
    return true;
}

static bool imu_read(imu_t *s)
{
    uint8_t b[12];
    if (i2c_read(g_addr, REG_OUTX_L_G, b, 12) != 0) return false;
#define I16(k) ((int16_t)(((uint16_t)b[(k) + 1] << 8) | b[(k)]))
    s->gx = (float)I16(0)  * GYR_DPS_PER_LSB;
    s->gy = (float)I16(2)  * GYR_DPS_PER_LSB;
    s->gz = (float)I16(4)  * GYR_DPS_PER_LSB;
    s->ax = (float)I16(6)  * ACC_G_PER_LSB;
    s->ay = (float)I16(8)  * ACC_G_PER_LSB;
    s->az = (float)I16(10) * ACC_G_PER_LSB;
#undef I16
    if (g_flip) {
        s->ay = -s->ay; s->az = -s->az;
        s->gy = -s->gy; s->gz = -s->gz;
    }
    return true;
}

static float accel_pitch_deg(float ax, float ay, float az)
{
    return atan2_f(-ax, sqrt_f(ay * ay + az * az)) * RAD2DEG;
}
static float accel_roll_deg(float ay, float az)
{
    return atan2_f(ay, az) * RAD2DEG;
}

// accelerometer pitch/roll over `samples` x 10 ms.
static bool measure_angles(uint32_t samples, float *p, float *r)
{
    float sx = 0, sy = 0, sz = 0;
    uint32_t n = 0;
    for (uint32_t i = 0; i < samples; i++) {
        imu_t s;
        if (imu_read(&s)) { sx += s.ax; sy += s.ay; sz += s.az; n++; }
        delay_ms(10);
    }
    if (n < samples / 2u) return false;
    sx /= (float)n; sy /= (float)n; sz /= (float)n;
    *p = accel_pitch_deg(sx, sy, sz);
    *r = accel_roll_deg(sy, sz);
    return true;
}

//
//- Nudge one servo +CAL_STEP_DEG then -CAL_STEP_DEG and return how much the
//- platform pitch / roll changed per servo degree. Leaves the servo at centre.

static bool measure_response(uint32_t ch, float *d_pitch, float *d_roll)
{
    float p1, r1, p2, r2;
    servo_write_deg(ch, +CAL_STEP_DEG, 1.0f);
    delay_ms(CAL_SETTLE_MS);
    if (!measure_angles(20, &p1, &r1)) return false;
    servo_write_deg(ch, -CAL_STEP_DEG, 1.0f);
    delay_ms(CAL_SETTLE_MS);
    if (!measure_angles(20, &p2, &r2)) return false;
    servo_write_deg(ch, 0.0f, 1.0f);
    delay_ms(CAL_SETTLE_MS);
    *d_pitch = wrap180(p1 - p2) / (2.0f * CAL_STEP_DEG);
    *d_roll  = wrap180(r1 - r2) / (2.0f * CAL_STEP_DEG);
    return true;
}

//PID
typedef struct { float kp, ki, kd, lo, hi, iterm; } pid_ctl_t;

// Output is servo degrees. Derivative uses the gyro rate .
static float pid_update(pid_ctl_t *c, float sp, float meas, float rate, float dt)
{
    float err = wrap180(sp - meas);
    if      (err >  DEADBAND_DEG) err -= DEADBAND_DEG;           // platform tolerance
    else if (err < -DEADBAND_DEG) err += DEADBAND_DEG;
    else                          err  = 0.0f;
    c->iterm += c->ki * err * dt;
    c->iterm = clampf(c->iterm, c->lo, c->hi);
    float out = clampf(c->kp * err + c->iterm - c->kd * rate, c->lo, c->hi);
    return out;
}

static float slew(float cur, float target, float max_step)
{
    float d = target - cur;
    if (d >  max_step) d =  max_step;
    if (d < -max_step) d = -max_step;
    return cur + d;
}

#if USE_ML
// out[o] = b[o] + sum_i W[o][i] * f[i]   (W is [outputs][features], b is [outputs])
static void model_predict(const float f[ML_N_IN], float out[ML_N_OUT])
{
    for (int o = 0; o < ML_N_OUT; o++) {
        float acc = b[o];
        for (int i = 0; i < ML_N_IN; i++) acc += W[o][i] * f[i];
        out[o] = acc;
    }
}
#endif

//  main
int main(void)
{
    SystemCoreClockUpdate();
    systick_init();
    led_init();
    uart_init();
    i2c_init();
    servo_init();                                        // servos start RELEASED

    delay_ms(1000);
    put_s("\r\n# Self-leveling platform (FRDM-K64F + LSM6DSOX)\r\n");

    if (!imu_init(true)) fatal_blink();

    //  checks if IMU is upsidedown
#if IMU_MOUNT == 1
    g_flip = true;
#elif IMU_MOUNT == 2
    {
        float zsum = 0.0f;
        uint32_t zn = 0;
        for (uint32_t k = 0; k < 20u; k++) {
            imu_t t;
            if (imu_read(&t)) { zsum += t.az; zn++; }
            delay_ms(10);
        }
        g_flip = (zn > 0u) && (zsum < 0.0f);
    }
#endif
    put_s(g_flip ? "# IMU mounted upside down (Z down): axes flipped in software\r\n"
                 : "# IMU mounted normally (Z up)\r\n");

#if CAL_HOLD_MODE
    put_s("# CAL_HOLD_MODE: servos held at centre. Level the platform with a bubble level\r\n");
    put_s("# (horns/linkages or SERVO_x_TRIM_US), then set CAL_HOLD_MODE 0.\r\n");
    servo_write_deg(CH_PITCH, 0.0f, 1.0f);               // servos start released
    servo_write_deg(CH_ROLL,  0.0f, 1.0f);
    for (;;) {
        float p, r;
        if (measure_angles(25, &p, &r)) {
            put_s("# pitch="); put_fixed(p, 2); put_s(" roll="); put_fixed(r, 2); put_s("\r\n");
        }
    }
#endif

    float dir_p = SERVO_P_DIR, dir_r = SERVO_R_DIR;
    float gs_p = 1.0f, gs_r = 1.0f;                      // PID gain scale per axis
    bool en_p = true, en_r = true;
    bool map_p = false, map_r = false;                   // servo-degrees
    float gain_p = 1.0f, gain_r = 1.0f;                  // measured platform deg per servo deg
    float ac_p = 0.0f, ac_r = 0.0f;                      // platform pitch/roll with both servos at centre

    //  probes the servos (the platform moves briefly to do checks, then the servos are released)
#if AUTO_CAL
    put_s("# Step 1/3: servo probe. Object removed, base still. The platform moves for a few seconds...\r\n");
    float pp, pr, rp, rr;      // pitch servo -> (d_pitch, d_roll), roll servo -> (d_pitch, d_roll)
    if (!measure_response(CH_PITCH, &pp, &pr) || !measure_response(CH_ROLL, &rp, &rr)) {
        put_s("# ERROR: IMU read failed during servo probe\r\n");
        fatal_blink();
    }
    put_s("# Pitch servo: platform pitch "); put_fixed(pp, 3);
    put_s(" deg/deg, roll coupling "); put_fixed(pr, 3); put_s("\r\n");
    put_s("# Roll  servo: platform roll  "); put_fixed(rr, 3);
    put_s(" deg/deg, pitch coupling "); put_fixed(rp, 3); put_s("\r\n");

    if (absf(pp) < CAL_MIN_GAIN && absf(pr) < CAL_MIN_GAIN &&
        absf(rp) < CAL_MIN_GAIN && absf(rr) < CAL_MIN_GAIN) {
        put_s("# WARNING: no servo response on either axis. Check servo power supply,\r\n");
        put_s("#          signal wires (PTC2/PTC3) and common ground. Continuing with servos disabled.\r\n");
    }
    // swapped only if a REAL response on the wrong axis
    if ((absf(pr) >= CAL_MIN_GAIN && absf(pr) > absf(pp)) ||
        (absf(rp) >= CAL_MIN_GAIN && absf(rp) > absf(rr))) {
        put_s("# ERROR: axes look swapped (a servo moves the wrong IMU axis).\r\n");
        put_s("#        Swap CH_PITCH/CH_ROLL, or re-orient the IMU so Y=pitch, X=roll.\r\n");
        fatal_blink();
    }
    en_p = (absf(pp) >= CAL_MIN_GAIN);
    en_r = (absf(rr) >= CAL_MIN_GAIN);
    dir_p = (pp >= 0.0f) ? 1.0f : -1.0f;
    dir_r = (rr >= 0.0f) ? 1.0f : -1.0f;
#if AUTO_SCALE_GAINS
    if (en_p) gs_p = 1.0f / absf(pp);
    if (en_r) gs_r = 1.0f / absf(rr);
#endif
    put_s(en_p ? "# Pitch axis enabled, dir " : "# WARNING: pitch axis NOT responding, disabled, dir ");
    put_s(dir_p > 0.0f ? "+1\r\n" : "-1\r\n");
    put_s(en_r ? "# Roll axis enabled, dir " : "# WARNING: roll axis NOT responding, disabled, dir ");
    put_s(dir_r > 0.0f ? "+1\r\n" : "-1\r\n");

    // platform pose with both servos at centre: the anchor between servo degrees and platform angle
    delay_ms(CAL_SETTLE_MS);
    if (!measure_angles(50, &ac_p, &ac_r)) { put_s("# ERROR: centre pose read failed\r\n"); fatal_blink(); }
    gain_p = absf(pp);  gain_r = absf(rr);
    map_p = en_p;       map_r = en_r;
    put_s("# Platform pose at servo centre, pitch/roll deg: ");
    put_fixed(ac_p, 2); put_s(", "); put_fixed(ac_r, 2); put_s("\r\n");
#endif

    //  start positioning platform by hand
#if HAND_POSITION
    servo_release();                                     // no pulses: servos go limp, the platform moves freely
    put_s("# Step 2/3: servos RELEASED. Move the platform to the balanced pose by hand.\r\n");
    for (uint32_t t = HAND_MIN_MS / 1000u; t > 0u; t--) {
        put_s("#   positioning time left: "); put_int((int32_t)t); put_s(" s\r\n");
        led_green(true);  delay_ms(500);
        led_green(false); delay_ms(500);
    }
#else
    servo_write_deg(CH_PITCH, 0.0f, dir_p);
    servo_write_deg(CH_ROLL,  0.0f, dir_r);
    delay_ms(CAL_SETTLE_MS);
#endif

    // gyro bias + reference pose, captured while the platform is still
    put_s("# Step 3/3: let go and keep the platform still, capturing the reference pose...\r\n");
    float bgx, bgy, pitch, roll;
    {
        float sgx = 0, sgy = 0, sax = 0, say = 0, saz = 0;
        uint32_t cnt = 0, waits = 0, fails = 0;
        while (cnt < CAL_SAMPLES) {
            imu_t s;
            if (imu_read(&s)) {
                fails = 0;
                if (absf(s.gx) > HAND_STILL_DPS || absf(s.gy) > HAND_STILL_DPS || absf(s.gz) > HAND_STILL_DPS) {
                    sgx = 0; sgy = 0; sax = 0; say = 0; saz = 0; cnt = 0;       // moving: restart the 2 s
                    if ((waits++ % 100u) == 0u) put_s("# ... waiting for the platform to be still\r\n");
                } else {
                    sgx += s.gx; sgy += s.gy; sax += s.ax; say += s.ay; saz += s.az; cnt++;
                }
            } else if (++fails > 300u) {
                put_s("# ERROR: IMU reads failed during the reference capture\r\n");
                fatal_blink();
            }
            delay_ms(1000u / LOOP_HZ);
        }
        bgx = sgx / (float)cnt;
        bgy = sgy / (float)cnt;
        pitch = accel_pitch_deg(sax / (float)cnt, say / (float)cnt, saz / (float)cnt);
        roll  = accel_roll_deg(say / (float)cnt, saz / (float)cnt);
    }
    const float sp_p = LEVEL_REF_AT_STARTUP ? pitch : 0.0f;
    const float sp_r = LEVEL_REF_AT_STARTUP ? roll  : 0.0f;

    //  bumpless start: which servo angle holds the pose you just set? - platform angle = (angle at servo centre) + (platform deg per servo deg) * (servo deg)
    float need_p = map_p ? wrap180(sp_p - ac_p) / gain_p : 0.0f;
    float need_r = map_r ? wrap180(sp_r - ac_r) / gain_r : 0.0f;
#if HAND_POSITION
    if (!map_p || !map_r) {
        put_s("# WARNING: servo map unavailable (AUTO_CAL off, or an axis not responding):\r\n");
        put_s("#          that servo will jump to centre instead of holding your pose.\r\n");
    }
#endif
    put_s("# Servo offset needed to hold this pose (deg from centre), pitch/roll: ");
    put_fixed(need_p, 1); put_s(", "); put_fixed(need_r, 1); put_s("\r\n");
    if (absf(need_p) > SERVO_HARD_DEG || absf(need_r) > SERVO_HARD_DEG) {
        put_s("# WARNING: that pose is outside +-"); put_fixed(SERVO_HARD_DEG, 0);
        put_s(" deg of servo travel, so the platform will move to the nearest reachable pose.\r\n");
        put_s("#          Re-seat the horns so servo centre is closer to level.\r\n");
    }
    const float hold_p = clampf(need_p, -SERVO_HARD_DEG, SERVO_HARD_DEG);
    const float hold_r = clampf(need_r, -SERVO_HARD_DEG, SERVO_HARD_DEG);
    float servo_p = hold_p;                              // current servo command, deg from centre
    float servo_r = hold_r;

    // correction window: +-SERVO_LIMIT_DEG around the held pose, so both directions have equal authority
    const float lo_p = clampf(servo_p - SERVO_LIMIT_DEG, -SERVO_HARD_DEG, SERVO_HARD_DEG);
    const float hi_p = clampf(servo_p + SERVO_LIMIT_DEG, -SERVO_HARD_DEG, SERVO_HARD_DEG);
    const float lo_r = clampf(servo_r - SERVO_LIMIT_DEG, -SERVO_HARD_DEG, SERVO_HARD_DEG);
    const float hi_r = clampf(servo_r + SERVO_LIMIT_DEG, -SERVO_HARD_DEG, SERVO_HARD_DEG);
    put_s("# Servo travel window, pitch: "); put_fixed(lo_p, 1); put_s(" .. "); put_fixed(hi_p, 1);
    put_s("   roll: "); put_fixed(lo_r, 1); put_s(" .. "); put_fixed(hi_r, 1); put_s(" (deg from centre)\r\n");

    // the PID integrator starts at that servo angle, so zero error means "stay where you are"
    pid_ctl_t pid_p = { KP * gs_p, KI * gs_p, KD * gs_p, lo_p, hi_p, servo_p };
    pid_ctl_t pid_r = { KP * gs_r, KI * gs_r, KD * gs_r, lo_r, hi_r, servo_r };

    servo_write_deg(CH_PITCH, servo_p, dir_p);           // servos wake up here, at the pose you set
    servo_write_deg(CH_ROLL,  servo_r, dir_r);
    float wr_p = servo_p, wr_r = servo_r;                // what the servos were last told
    const bool run_p = en_p || PID_WITHOUT_SERVOS;       // PID runs on this axis?
    const bool run_r = en_r || PID_WITHOUT_SERVOS;
    if ((!en_p || !en_r) && PID_WITHOUT_SERVOS)
        put_s("# NOTE: a servo is not responding; PID still runs and its command is logged (no servo check)\r\n");
#if USE_ML
    put_s("# ML controller ON (PID is the fallback)\r\n");
#endif
    put_s("# Holding pitch/roll deg: "); put_fixed(sp_p, 2); put_s(", "); put_fixed(sp_r, 2);
    put_s("  (put the object on the platform now)\r\n");

    put_s("pitch,roll,gyro_p,gyro_r,ax,ay,az,pc_p,pc_r,wr_p,wr_r\r\n");
    led_green(true);

    const uint32_t period = SystemCoreClock / LOOP_HZ;
    uint32_t last = SysTick->VAL;
    uint32_t count = 0, i2c_err = 0, i2c_streak = 0;

    for (;;) {
        uint32_t now = SysTick->VAL;
        uint32_t el  = (last - now) & 0x00FFFFFFu;
        if (el < period) continue;
        last = now;

        imu_t s;
        if (!imu_read(&s)) {
            i2c_streak++;
            if ((i2c_err++ % 100u) == 0u) {
                put_s("# WARN: I2C read error #"); put_int((int32_t)i2c_err); put_s("\r\n");
            }
            if (i2c_streak >= 20u) {
                i2c_streak = 0u;
                i2c_bus_recover();
                (void)imu_init(false);
            }
            continue;                                    // servos hold last command
        }
        i2c_streak = 0u;

        const float pc_p = wr_p, pc_r = wr_r;            // previous commands, logged next to the new ones
        float dt = (el > 5u * period) ? (1.0f / (float)LOOP_HZ)
                                      : ((float)el / (float)SystemCoreClock);

        float gyro_p = GYRO_P_SIGN * (s.gy - bgy);       // deg/s about Y (pitch)
        float gyro_r = GYRO_R_SIGN * (s.gx - bgx);       // deg/s about X (roll)

        {
            float p_pred = pitch + gyro_p * dt;          // gyro prediction
            float r_pred = roll  + gyro_r * dt;
            // same as ALPHA*pred + (1-ALPHA)*accel, but wrap-safe near +-180 deg
            pitch = p_pred + (1.0f - ALPHA) * wrap180(accel_pitch_deg(s.ax, s.ay, s.az) - p_pred);
            roll  = r_pred + (1.0f - ALPHA) * wrap180(accel_roll_deg(s.ay, s.az) - r_pred);
        }

        //  control
        float tgt_p = hold_p, tgt_r = hold_r;
        if (absf(wrap180(pitch - sp_p)) > FAULT_DEG || absf(wrap180(roll - sp_r)) > FAULT_DEG) {
            pid_p.iterm = hold_p; pid_r.iterm = hold_r;  // picked up / flipped: relax to startup pose
        } else {
            if (run_p) tgt_p = pid_update(&pid_p, sp_p, pitch, gyro_p, dt);
            if (run_r) tgt_r = pid_update(&pid_r, sp_r, roll,  gyro_r, dt);
#if USE_ML
            {   // learned controller: same inputs as the CSV, output = servo command (deg from centre). The PID above keeps running and is the fallback if the model output looks wrong.
                // pc inputs = the controller's own previous command (servo_p/servo_r, before this loop's update). NOT wr_p/wr_r: those only change when the command moves >= SERVO_HYST_DEG, so the model's
                // step-by-step output could never accumulate and the command would sit still.
                const float f[ML_N_IN] = { pitch, roll, gyro_p, gyro_r, s.ax, s.ay, s.az, servo_p, servo_r };
                float m[ML_N_OUT];
                model_predict(f, m);
                const bool ok = (m[0] == m[0]) && (m[1] == m[1]) &&               // not NaN
                                absf(m[0] - tgt_p) < ML_MAX_DEV_DEG &&            // close to what the PID wants
                                absf(m[1] - tgt_r) < ML_MAX_DEV_DEG;
                if (ok) {
                    if (run_p) tgt_p = clampf(m[0], lo_p, hi_p);
                    if (run_r) tgt_r = clampf(m[1], lo_r, hi_r);
                }
            }
#endif
        }
        float step = SERVO_MAX_RATE_DPS * dt;
        servo_p = slew(servo_p, tgt_p, step);
        servo_r = slew(servo_r, tgt_r, step);
        // only touch the pulse when the command really moved: stops 1-2 us noise from buzzing the servos
        if (absf(servo_p - wr_p) >= SERVO_HYST_DEG) { wr_p = servo_p; servo_write_deg(CH_PITCH, wr_p, dir_p); }
        if (absf(servo_r - wr_r) >= SERVO_HYST_DEG) { wr_r = servo_r; servo_write_deg(CH_ROLL,  wr_r, dir_r); }

        //  CSV
        if ((count++ % LOG_DECIM) == 0u) {
            put_fixed(pitch, 2);   put_c(',');
            put_fixed(roll, 2);    put_c(',');
            put_fixed(gyro_p, 2);  put_c(',');
            put_fixed(gyro_r, 2);  put_c(',');
            put_fixed(s.ax, 4);    put_c(',');
            put_fixed(s.ay, 4);    put_c(',');
            put_fixed(s.az, 4);    put_c(',');
            put_fixed(pc_p, 2);    put_c(',');
            put_fixed(pc_r, 2);    put_c(',');
            put_fixed(wr_p, 2);    put_c(',');
            put_fixed(wr_r, 2);
            put_c('\r'); put_c('\n');
        }
    }
}
