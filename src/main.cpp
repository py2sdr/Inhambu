/*******************************************************************************
 * @file       main.cpp
 * @brief      Inhambu: RP2040 EP4 GFSK Transmitter, 200 bps 4-GFSK (Si5351), USB serial
 * @author     Edson Pereira, PY2SDR
 * @target     RP2040-Zero, PlatformIO + Arduino-Pico core (earlephilhower).
 *             Uses Pico SDK APIs directly; Arduino is used only for the
 *             USB serial port (Serial) and core1 start-up (setup1).
 *
 * =============================================================================
 * ARCHITECTURE
 * =============================================================================
 *  core0 : setup()/loop(). USB serial, command parsing, frequency planning.
 *          Never touches I2C after init.
 *  core1 : setup1() (never returns). Modulator. Owns the I2C bus and the
 *          PTT pin. A core1-local timer IRQ ticks every 250 us and only
 *          bumps a counter (+SEV); the core sleeps in WFE between ticks,
 *          then writes precomputed PLL registers.
 *          No I2C in ISRs, no busy waiting, no drift (start-to-start timing).
 *  The cores share one symbol buffer, handed over with a busy flag:
 *  core0 writes the buffer only while not busy; core1 reads it only while busy.
 *  Frequency/calibration changes are planned on core0 and applied by core1
 *  while idle (CLK0 off), before the next transmission.
 *
 *  Outputs: CLK0 = RF, CLK1 = CLK0 inverted (MultiSynth 0 with CLK1_INV) for
 *  a push-pull PA. Both are enabled/disabled in one register write and sit
 *  LOW when disabled. CLK1_INVERTED 0 leaves CLK1 powered down.
 *
 *  All frequency math is integer, in milli-Hz (mHz). No float/double anywhere.
 *
 * =============================================================================
 * HOST PROTOCOL OVER USB SERIAL (line terminated by CR or LF)
 * =============================================================================
 *  <symbols>  One complete transmission, sent once (max MAX_SYMBOLS):
 *               PTT on -> PTT_LEAD_MS -> CLK0 on -> symbols -> CLK0 off
 *               -> PTT_TAIL_MS -> PTT off
 *             'C' : carrier (center frequency)
 *             '0' : -150 Hz  '1' : -50 Hz   '2' : +50 Hz   '3' : +150 Hz
 *             Other characters are ignored.
 *             Replies: "[4GFSK] Accepted <n>", then "[4GFSK] TX end
 *             (overruns <k>)" when PTT is released. Every accepted line gets
 *             exactly one "TX end". <k> counts 250 us steps that came late
 *             during this transmission; it should be 0.
 *  A          Abort the transmission in progress: RF off, PTT_TAIL_MS, PTT
 *             off. Accepted while busy; replies "[4GFSK] Aborted", then the
 *             transmission's "TX end". When idle: "[4GFSK] Not transmitting".
 *  F          Print the center frequency.
 *  F<hz>      Set the center frequency in Hz, e.g. F14080000.
 *             Must lie inside a Brazilian HF amateur band (Anatel Res.
 *             697/2018) with BAND_EDGE_GUARD_HZ clearance to both edges.
 *             The frequency is not saved (7,044,500 Hz after a restart), so
 *             the host sends F before every transmission and sends the
 *             symbols only after a "[FREQ] <hz> Hz" reply. F with the
 *             frequency already set changes nothing on the Si5351.
 *  X          Print the crystal calibration value.
 *  X<hz>      Set Si5351 crystal frequency in Hz, e.g. X25000123.
 *             Saved to flash and restored at power-up.
 *             To calibrate: send a line of C's (1000 C's = 10 s of carrier),
 *             measure f_meas, then xtal_new = xtal_old * f_meas / f_center.
 *
 *  Any command but A sent before "TX end" is refused with "[4GFSK] Busy".
 *
 * =============================================================================
 * MODULATION
 * =============================================================================
 *  100 baud (10 ms symbols), 200 bps, 4 tones, 100 Hz spacing (h = 1),
 *  Gaussian frequency pulse BT = 1.0 (libep4 GFSK_BT).
 *  Each step's frequency is the weighted sum of the previous, current and
 *  next symbol (the BT=1.0 pulse is ~2e-14 beyond +/-1.5 T, so 3 taps are
 *  enough). Transitions are centered on symbol boundaries.
 *  An EP4 frame is 1416 symbols (14.16 s), a supervisory burst 192 (1.92 s).
 *
 * =============================================================================
 * FREQUENCY PLAN
 * =============================================================================
 *  CLK0 = PLLA / D, PLLA = 600..900 MHz.
 *  Tones are made by moving the PLLA fraction only. The Si5351 applies the
 *  feedback registers byte by byte, so if a tone step changed P1 as well as
 *  P2 the output would briefly jump ~kHz. For each center frequency the
 *  planner therefore picks a D for which P1 is identical over
 *  center +/- PLAN_P1_WINDOW_HZ; every tone step then rewrites only P2.
 *
 *  D is an even integer (MS0 integer mode, lowest jitter) wherever possible.
 *  With even D, every P1 boundary lands on f = k * xtal/256 (~97.7 kHz
 *  apart), so ~190 Hz around those points has no even-integer solution
 *  (e.g. 7.031, 14.062, 28.125 MHz). There D = n + j/157 (fractional mode)
 *  is used; 157 is a prime larger than 128*f/xtal for any HF f, so some j
 *  always moves the boundary out of the window.
 *
 * =============================================================================
 * PERSISTENT SETTINGS
 * =============================================================================
 *  The crystal calibration (X<hz>) is saved in the 4 KB sector Arduino-Pico
 *  reserves at the end of flash for EEPROM (_EEPROM_start; the EEPROM
 *  library is not used here), so firmware uploads never overwrite it. It is
 *  loaded at boot (default XTAL_NOMINAL_HZ if none). Each save programs the
 *  next free 256-byte page of the sector; the sector is erased only when all
 *  16 pages are used, so 16 saves cost one erase cycle (~1.6 M saves life).
 *  During the flash write core1 is parked in RAM (rp2040.idleOtherCore) and
 *  core0 interrupts are off for a few ms (up to ~50 ms when an erase is
 *  needed). Only allowed while idle.
 ******************************************************************************/

#include <Arduino.h>
#include <stdlib.h>
#include <string.h>
#include "pico/stdlib.h"
#include "pico/sync.h"
#include "hardware/i2c.h"
#include "hardware/flash.h"
#include "hardware/sync.h"

/* Firmware version, shown in the banner. */
#define INHAMBU_VERSION "1.00"

/* All console output goes to the USB serial port. */
#define OUT(...) Serial.printf(__VA_ARGS__)

/* ---------------------------------------------------------------- Hardware */
#define I2C_PORT       i2c0
#define PIN_SDA        0
#define PIN_SCL        1
#define I2C_BAUD       400000
#define I2C_TIMEOUT_US 2000

#define SI5351_ADDR     0x60
#define XTAL_NOMINAL_HZ 25000000u
#define XTAL_MIN_HZ     24900000u
#define XTAL_MAX_HZ     25100000u
/* Settings sector: the 4 KB EEPROM sector Arduino-Pico's linker script
   reserves at the end of flash. */
extern "C" uint8_t _EEPROM_start;
#define CFG_FLASH_OFFSET ((uint32_t)((uintptr_t) & _EEPROM_start - XIP_BASE))
#define CFG_SLOTS        (FLASH_SECTOR_SIZE / FLASH_PAGE_SIZE) /* 16 */
#define CFG_MAGIC        0x4C415458u                           /* "XTAL" */
/* Reg 183: bits 7:6 = load cap (01=6pF, 10=8pF, 11=10pF), bits 5:0 = 010010.
   Irrelevant when XA is driven by an external TCXO. */
#define SI5351_XTAL_LOAD 0xD2

/* Push-pull drive: CLK1 = MultiSynth 0 inverted (exact 180 deg, same PLL and
   divider as CLK0, follows every tone step with no extra I2C). Set to 0 for
   a single-ended PA (CLK1 powered down). */
#define CLK1_INVERTED 1
/* Reg 17 (CLK1 control): PDN=0, INV=1, SRC=10 (MS0), IDRV=11 (8 mA) */
#define CLK1_CTRL_INV 0x1B
/* Reg 3 (output enable, active low): RF on value; RF off is 0xFF */
#if CLK1_INVERTED
#define OUTPUTS_ON 0xFC /* CLK0 + CLK1 */
#else
#define OUTPUTS_ON 0xFE /* CLK0 only */
#endif

/* -------------------------------------------------------------- Frequency */
#define DEFAULT_CENTER_HZ  7044500u
#define PLL_DENOM          1048575u /* c, max 20-bit                */
#define TONE_SPACING_MHZ   100000   /* 100 Hz                       */
#define VCO_MIN_HZ         600000000ull
#define VCO_MAX_HZ         900000000ull
#define MS_DIV_MIN         8u
#define MS_DIV_MAX         2048u
/* Half the 99% occupied bandwidth: 391 Hz measured on 20 libep4 frames
   (-195/+195 Hz around the center; -40 dB at +/-251 Hz). */
#define BAND_EDGE_GUARD_HZ 200u /* center >= 200 Hz from edges  */
#define PLAN_P1_WINDOW_HZ  160  /* P1 constant over +/- this    */
/* MS_FRAC_DEN: prime > 128 * 30 MHz / xtal, see make_plan() */
#define MS_FRAC_DEN        157u

/* -------------------------------------------------------------------- PTT */
#define PIN_PTT         2  /* GPIO keying the transmitter  */
#define PTT_ACTIVE_HIGH 1  /* 0 if PTT pulls low to key    */
#define PTT_LEAD_MS     20 /* PTT on  -> RF on             */
#define PTT_TAIL_MS     10 /* RF off  -> PTT off           */

/* ------------------------------------------------------------- Modulation */
/* STEP_US must be a whole number of us and STEPS_PER_SYMBOL * STEP_US must
   equal the symbol time exactly, or the symbol rate drifts. */
#define STEPS_PER_SYMBOL 40
#define STEP_US          250  /* 40 x 250 us = 10 ms/symbol   */
#define MAX_SYMBOLS      2048 /* 20.48 s (EP4 frame = 1416 symbols) */

#define MS_TO_TICKS(ms) ((((ms) * 1000u) + STEP_US - 1) / STEP_US)
#define PTT_LEAD_TICKS  (MS_TO_TICKS(PTT_LEAD_MS) ? MS_TO_TICKS(PTT_LEAD_MS) : 1)
#define PTT_TAIL_TICKS  (MS_TO_TICKS(PTT_TAIL_MS) ? MS_TO_TICKS(PTT_TAIL_MS) : 1)

/*
 * Brazilian HF amateur bands, Anatel Resolution 697/2018.
 * (Note: the pt.wikipedia band-plan table shows wider 17/15/12 m edges;
 *  the regulation's values are used here.)
 */
typedef struct
{
    uint32_t lo_hz, hi_hz;
    const char *name;
} band_t;
// clang-format off
static const band_t HF_BANDS[] = {
    {  1800000,  2000000, "160 m" },
    {  3500000,  4000000, "80 m"  },
    {  5351500,  5366500, "60 m"  },
    {  7000000,  7300000, "40 m"  },
    { 10100000, 10150000, "30 m"  },
    { 14000000, 14350000, "20 m"  },
    { 18068000, 18168000, "17 m"  },
    { 21000000, 21450000, "15 m"  },
    { 24890000, 24990000, "12 m"  },
    { 28000000, 29700000, "10 m"  },
};
// clang-format on
#define N_BANDS (sizeof(HF_BANDS) / sizeof(HF_BANDS[0]))

/*
 * Gaussian (BT = 1.0, as libep4 GFSK_BT) frequency-pulse weights, Q15, sampled
 * at the center of each 1/40-symbol step. For step i of symbol n:
 *     f = W_PREV[i]*d[n-1] + W_CUR[i]*d[n] + W_NEXT[i]*d[n+1]
 * Each row sums to exactly 32768, so a constant symbol stream yields an
 * exact tone. Generated by tools/gen_weights.py --bt 1.0:
 *     sigma = sqrt(ln 2) / (2*pi*BT);  p(t) = Phi((t+.5)/sigma) - Phi((t-.5)/sigma)
 *     t_i = (i + 0.5)/40 - 0.5;  weights p(t_i+1), p(t_i), p(t_i-1), normalized.
 * Against libep4's 8 kHz Gaussian filter: max 0.056 Hz, rms 0.015 Hz.
 */
// clang-format off
static const uint16_t W_PREV[STEPS_PER_SYMBOL] = {
    15153, 12733, 10439,  8340,  6486,  4906,  3605,  2573,
     1782,  1197,   780,   492,   301,   178,   102,    57,
       30,    16,     8,     4,     2,     1,     0,     0,
        0,     0,     0,     0,     0,     0,     0,     0,
        0,     0,     0,     0,     0,     0,     0,     0
};
static const uint16_t W_CUR[STEPS_PER_SYMBOL] = {
    17615, 20035, 22329, 24428, 26282, 27862, 29163, 30195,
    30986, 31571, 31988, 32276, 32467, 32590, 32666, 32711,
    32738, 32752, 32759, 32762, 32762, 32759, 32752, 32738,
    32711, 32666, 32590, 32467, 32276, 31988, 31571, 30986,
    30195, 29163, 27862, 26282, 24428, 22329, 20035, 17615
};
static const uint16_t W_NEXT[STEPS_PER_SYMBOL] = {
        0,     0,     0,     0,     0,     0,     0,     0,
        0,     0,     0,     0,     0,     0,     0,     0,
        0,     0,     1,     2,     4,     8,    16,    30,
       57,   102,   178,   301,   492,   780,  1197,  1782,
     2573,  3605,  4906,  6486,  8340, 10439, 12733, 15153
};
// clang-format on

/* ========================================================= Frequency plan */
typedef struct
{
    uint32_t center_hz;
    uint32_t ms_num; /* output divider D = ms_num / ms_den           */
    uint32_t ms_den; /* 1 (even integer D) or MS_FRAC_DEN            */
    uint32_t xtal_hz;
} plan_t;

/*
 * PLLA register image (regs 26..33) for center + offset_mhz.
 * Integer only: total = round(f * D * c / xtal) = a*c + b, computed as
 *   g = f_mhz * ms_num            (<= 9e11 * 157 = 1.4e14)
 *   den = xtal * 1000 * ms_den    (<= 3.9e12)
 *   total = (g/den)*c + round((g%den)*c / den)   ((g%den)*c < 4.2e18)
 * so nothing exceeds 2^64.
 * Resolution: xtal / (c * D) at the output (0.25 Hz at 7 MHz, D=96).
 */
static void pack_params(uint32_t p1, uint32_t p2, uint32_t p3,
                        uint8_t byte2_extra, uint8_t out[8])
{
    out[0] = (p3 >> 8) & 0xFF;
    out[1] = p3 & 0xFF;
    out[2] = byte2_extra | ((p1 >> 16) & 0x03);
    out[3] = (p1 >> 8) & 0xFF;
    out[4] = p1 & 0xFF;
    out[5] = ((p3 >> 12) & 0xF0) | ((p2 >> 16) & 0x0F); /* AN619 order */
    out[6] = (p2 >> 8) & 0xFF;
    out[7] = p2 & 0xFF;
}

static bool plla_regs(const plan_t *p, int32_t offset_mhz, uint8_t out[8])
{
    uint64_t f_mhz = (uint64_t)((int64_t)p->center_hz * 1000 + offset_mhz);
    uint64_t g     = f_mhz * p->ms_num;
    uint64_t den   = (uint64_t)p->xtal_hz * 1000u * p->ms_den;
    uint64_t total =
        (g / den) * PLL_DENOM + ((g % den) * PLL_DENOM + den / 2) / den;

    uint32_t a = (uint32_t)(total / PLL_DENOM);
    uint32_t b = (uint32_t)(total % PLL_DENOM);
    if (a < 15 || a > 90)
    {
        return false;
    }

    uint32_t q  = (128u * b) / PLL_DENOM;
    uint32_t p1 = 128u * a + q - 512u;
    uint32_t p2 = 128u * b - PLL_DENOM * q;
    pack_params(p1, p2, PLL_DENOM, 0, out);
    return true;
}

static const band_t *find_band(uint32_t f_hz)
{
    for (size_t i = 0; i < N_BANDS; i++)
    {
        if (f_hz >= HF_BANDS[i].lo_hz + BAND_EDGE_GUARD_HZ &&
            f_hz <= HF_BANDS[i].hi_hz - BAND_EDGE_GUARD_HZ)
        {
            return &HF_BANDS[i];
        }
    }
    return NULL;
}

/* True if P1 is identical over center +/- PLAN_P1_WINDOW_HZ. */
static bool p1_constant(const plan_t *p)
{
    uint8_t lo[8], hi[8];
    if (!plla_regs(p, -PLAN_P1_WINDOW_HZ * 1000, lo))
    {
        return false;
    }
    if (!plla_regs(p, PLAN_P1_WINDOW_HZ * 1000, hi))
    {
        return false;
    }
    return memcmp(&lo[2], &hi[2], 3) == 0;
}

static bool vco_ok(uint32_t f_hz, uint32_t num, uint32_t den)
{
    uint64_t v = (uint64_t)f_hz * num; /* VCO * den */
    return v >= VCO_MIN_HZ * den && v <= VCO_MAX_HZ * den;
}

/*
 * Choose D with the VCO in range and P1 unchanged across the tone window.
 * 1st choice: even integer D, VCO closest to mid-range (750 MHz).
 * Fallback:   D = n + j/MS_FRAC_DEN (see FREQUENCY PLAN above).
 * Runs on core0 only, on F/X commands (fallback search takes a few ms).
 */
static bool make_plan(uint32_t center_hz, uint32_t xtal_hz, plan_t *out)
{
    const uint64_t vco_mid = (VCO_MIN_HZ + VCO_MAX_HZ) / 2;
    uint32_t d_lo = (uint32_t)((VCO_MIN_HZ + center_hz - 1) / center_hz);
    uint32_t d_hi = (uint32_t)(VCO_MAX_HZ / center_hz);
    if (d_lo < MS_DIV_MIN)
    {
        d_lo = MS_DIV_MIN;
    }
    if (d_hi > MS_DIV_MAX)
    {
        d_hi = MS_DIV_MAX;
    }

    bool found         = false;
    uint64_t best_dist = UINT64_MAX;
    for (uint32_t d = d_lo + (d_lo & 1); d <= d_hi; d += 2)
    {
        plan_t p = {center_hz, d, 1, xtal_hz};
        if (!p1_constant(&p))
        {
            continue;
        }
        uint64_t vco  = (uint64_t)center_hz * d;
        uint64_t dist = vco > vco_mid ? vco - vco_mid : vco_mid - vco;
        if (dist < best_dist)
        {
            best_dist = dist;
            *out      = p;
            found     = true;
        }
    }
    if (found)
    {
        return true;
    }

    for (uint32_t n = d_lo; n <= d_hi; n++)
    {
        for (uint32_t j = 1; j < MS_FRAC_DEN; j++)
        {
            plan_t p = {center_hz, n * MS_FRAC_DEN + j, MS_FRAC_DEN, xtal_hz};
            if (!vco_ok(center_hz, p.ms_num, p.ms_den))
            {
                continue;
            }
            if (p1_constant(&p))
            {
                *out = p;
                return true;
            }
        }
    }
    return false;
}

/* ===================================================== Shared core0/core1 */
static critical_section_t shared_lock;
static char tx_syms[MAX_SYMBOLS]; /* core0 writes only while !tx_busy */
static size_t tx_len = 0;
static volatile bool tx_busy = false; /* core0 sets on accept; core1
                                         clears when PTT is released     */
static bool abort_req        = false; /* core0 sets only while busy;
                                         core1 clears with tx_busy       */
static plan_t plan_req;       /* core0 writes, core1 applies     */
static bool plan_pending              = false;
static volatile uint32_t ev_tx_end    = 0; /* core1 bumps, core0 reports */
static volatile uint32_t tx_overruns  = 0; /* of the last TX, set before
                                              ev_tx_end is bumped        */

/* core0-only: the plan currently in force (for printing / re-planning) */
static plan_t plan_now;

/* ======================================================= Si5351 low level */
static bool si_write_block(uint8_t reg, const uint8_t *data, size_t n)
{
    uint8_t buf[1 + 8];
    if (n > 8)
    {
        return false;
    }
    buf[0] = reg;
    memcpy(&buf[1], data, n);
    int r = i2c_write_timeout_us(I2C_PORT, SI5351_ADDR, buf, n + 1, false,
                                 I2C_TIMEOUT_US);
    return r == (int)(n + 1);
}

static bool si_write(uint8_t reg, uint8_t val)
{
    return si_write_block(reg, &val, 1);
}

static bool si_read(uint8_t reg, uint8_t *val)
{
    if (i2c_write_timeout_us(I2C_PORT, SI5351_ADDR, &reg, 1, true,
                             I2C_TIMEOUT_US) != 1)
    {
        return false;
    }
    return i2c_read_timeout_us(I2C_PORT, SI5351_ADDR, val, 1, false,
                               I2C_TIMEOUT_US) == 1;
}

/* Program MS0 = D, PLLA = center, reset PLLA. CLK0 must be disabled. */
static bool si5351_apply_plan(const plan_t *p)
{
    uint8_t img[8];
    bool ok = true;
    /* MS0: D = num/den -> P1 = 128*num/den - 512 (floor), P2 = 128*num mod
       den, P3 = den. Integer D: P2 = 0, P3 = 1. R0 = 1, no DIVBY4. */
    uint32_t q  = (128u * p->ms_num) / p->ms_den;
    uint32_t p1 = q - 512u;
    uint32_t p2 = 128u * p->ms_num - p->ms_den * q;
    pack_params(p1, p2, p->ms_den, 0x00, img);
    ok &= si_write_block(42, img, 8);
    if (!plla_regs(p, 0, img))
    {
        return false;
    }
    ok &= si_write_block(26, img, 8);
    ok &= si_write(177, 0x20); /* reset PLLA */
    /* CLK0 control: powered, PLLA, MS0 source, 8 mA; MS0_INT (bit 6) only
       for even integer D. */
    ok &= si_write(16, p->ms_den == 1 ? 0x4F : 0x0F);
    return ok;
}

static bool si5351_init(const plan_t *p)
{
    uint8_t st               = 0xFF;
    absolute_time_t deadline = make_timeout_time_ms(200);
    /* wait SYS_INIT clear */
    do
    {
        if (!si_read(0, &st))
        {
            st = 0xFF;
        }
    } while ((st & 0x80) && !time_reached(deadline));
    if (st & 0x80)
    {
        return false;
    }

    bool ok = true;
    ok &= si_write(3, 0xFF); /* all outputs disabled  */
    for (uint8_t r = 16; r <= 23; r++)
    {
        ok &= si_write(r, 0x80); /* power down CLK0..7    */
    }
    ok &= si_write(183, SI5351_XTAL_LOAD);
    ok &= si_write(15, 0x00);   /* PLLA/B source = XTAL  */
    ok &= si5351_apply_plan(p); /* MS0, PLLA, CLK0 ctrl  */
    /* Disabled outputs are driven LOW (reg 24, CLK0..3), so both halves of a
       push-pull PA are off whenever RF is off. Written explicitly rather
       than relying on the reset default. */
    ok &= si_write(24, 0x00);
    /* Fanout enable (reg 187): its reset value is undefined (AN619 Rev 0.8),
       and CLK1 takes MultiSynth 0 only with MS_FANOUT_EN (bit 4) set. AN619
       says to set CLKIN_FANOUT_EN, XO_FANOUT_EN and MS_FANOUT_EN to 1b. */
    ok &= si_write(187, 0xD0);
#if CLK1_INVERTED
    ok &= si_write(17, CLK1_CTRL_INV); /* CLK1 = MS0 inverted */
#endif
    return ok; /* outputs still disabled */
}

/* ============================================================ core1: TX */
static int32_t symbol_offset_mhz(char s)
{
    switch (s)
    {
        case '0':
            return -3 * TONE_SPACING_MHZ / 2; /* -150 Hz */
        case '1':
            return -1 * TONE_SPACING_MHZ / 2; /* -50 Hz */
        case '2':
            return 1 * TONE_SPACING_MHZ / 2; /* +50 Hz */
        case '3':
            return 3 * TONE_SPACING_MHZ / 2; /* +150 Hz */
        default:
            return 0; /* 'C'    */
    }
}

/* core1-private read position in tx_syms */
static size_t rd_pos = 0, rd_len = 0;

/* Next symbol of the current transmission; false when finished. */
static bool fetch_symbol(int32_t *off)
{
    if (rd_pos >= rd_len)
    {
        return false;
    }
    *off = symbol_offset_mhz(tx_syms[rd_pos++]);
    return true;
}

static int32_t q15_round(int64_t v)
{
    return (int32_t)(v >= 0 ? (v + 16384) >> 15 : -((-v + 16384) >> 15));
}

/*
 * Step clock: a hardware alarm whose IRQ is owned by core1. The ISR does
 * nothing but bump a tick counter and SEV; core1 sleeps in WFE between ticks.
 *
 * Why WFE/SEV and not WFI: if the tick fires after the loop has checked the
 * counter but before it sleeps, WFI would sleep through it and lose a step.
 * SEV latches the event register, so the following WFE returns immediately.
 *
 * Negative interval = start-to-start scheduling: tick k is due at
 * t0 + k*STEP_US regardless of callback latency, so no drift accumulates.
 */
static volatile uint32_t step_ticks    = 0;
static volatile uint32_t step_overruns = 0; /* should stay 0 */

static bool step_timer_cb(repeating_timer_t *rt)
{
    (void)rt;
    step_ticks++;
    __sev();
    return true;
}

/* Sleep until the next tick; count any ticks we were too late for. */
static void wait_for_tick(uint32_t *seen)
{
    while (step_ticks == *seen)
    {
        __wfe();
    }
    uint32_t now = step_ticks;
    if (now - *seen > 1)
    {
        step_overruns += now - *seen - 1;
    }
    *seen = now;
}

static void ptt_set(bool on)
{
    gpio_put(PIN_PTT, PTT_ACTIVE_HIGH ? on : !on);
}

/*
 * Keying sequence (all delays counted in 250 us ticks, no busy waits):
 *
 *   IDLE --line accepted--> LEAD: PTT on, wait PTT_LEAD_MS
 *        LEAD --> TX:   CLK0 on, modulate
 *   TX --last symbol done--> TAIL: CLK0 off, wait PTT_TAIL_MS
 *        TAIL --> IDLE: PTT off, clear busy, "TX end"
 *
 * Abort (A): LEAD or TX --> TAIL at once (CLK0 off); an accepted line not
 * yet keyed is dropped (no PTT) and gets its "TX end".
 * A pending frequency plan is applied in IDLE, one tick before keying.
 */
typedef enum
{
    ST_IDLE,
    ST_LEAD,
    ST_TX,
    ST_TAIL
} tx_state_t;

static void core1_main(void)
{
    int32_t d_prev = 0, d_cur = 0, d_next = 0;
    bool next_valid = false; /* false: d_cur is the last symbol */
    unsigned step = 0, delay = 0;
    tx_state_t st = ST_IDLE;
    uint8_t img[8];
    plan_t plan;
    uint32_t ov_start = 0; /* step_overruns when PTT went on */

    critical_section_enter_blocking(&shared_lock);
    plan         = plan_req; /* plan already applied at init */
    plan_pending = false;
    critical_section_exit(&shared_lock);

    /* Alarm pool created here so its IRQ is enabled on core1, not core0. */
    alarm_pool_t *pool = alarm_pool_create_with_unused_hardware_alarm(2);
    repeating_timer_t timer;
    alarm_pool_add_repeating_timer_us(pool, -(int64_t)STEP_US, step_timer_cb,
                                      NULL, &timer);
    uint32_t seen = step_ticks;

    for (;;)
    {
        /* --- snapshot shared state --- */
        bool new_plan = false;
        critical_section_enter_blocking(&shared_lock);
        bool busy  = tx_busy;
        bool abrt  = abort_req;
        size_t len = tx_len;
        if (st == ST_IDLE && plan_pending)
        {
            plan         = plan_req;
            plan_pending = false;
            new_plan     = true;
        }
        critical_section_exit(&shared_lock);

        /* --- decide what happens at the next tick --- */
        bool do_ptt_on = false, do_ptt_off = false, do_plan = false;
        bool do_clk_on = false, do_clk_off = false, do_regs = false;
        bool start = false;

        switch (st)
        {
            case ST_IDLE:
                if (new_plan)
                {
                    do_plan = true; /* key on a later tick */
                }
                else if (busy && abrt)
                {
                    ov_start   = step_overruns;
                    do_ptt_off = true; /* never keyed: just hand back */
                }
                else if (busy)
                {
                    rd_len    = len;
                    rd_pos    = 0;
                    do_ptt_on = true;
                    delay     = PTT_LEAD_TICKS;
                    st        = ST_LEAD;
                }
                break;
            case ST_LEAD:
                if (abrt)
                {
                    do_clk_off = true; /* already off; harmless */
                    delay      = PTT_TAIL_TICKS;
                    st         = ST_TAIL;
                }
                else if (--delay == 0)
                {
                    start = true;
                    st    = ST_TX;
                }
                break;
            case ST_TX: /* end handled below */
                break;
            case ST_TAIL:
                if (--delay == 0)
                {
                    do_ptt_off = true;
                    st         = ST_IDLE;
                }
                break;
        }

        /* --- modulator: precompute the PLL step for the next tick --- */
        if (st == ST_TX)
        {
            bool end = false;
            if (abrt)
            {
                end = true; /* abort: RF off now */
            }
            /* fresh symbol window */
            else if (start)
            {
                if (fetch_symbol(&d_cur))
                {
                    d_prev     = d_cur;
                    next_valid = fetch_symbol(&d_next);
                    if (!next_valid)
                    {
                        d_next = d_cur;
                    }
                    step      = 0;
                    do_clk_on = true;
                }
                else
                {
                    end = true; /* empty (can't happen)  */
                }
            }
            else if (++step >= STEPS_PER_SYMBOL)
            {
                if (!next_valid)
                {
                    end = true; /* last symbol completed */
                }
                else
                {
                    step       = 0;
                    d_prev     = d_cur;
                    d_cur      = d_next;
                    next_valid = fetch_symbol(&d_next);
                    /* Last symbol: shape it as if it continues; it is held
                       for its full 10 ms, then RF goes off. */
                    if (!next_valid)
                    {
                        d_next = d_cur;
                    }
                }
            }

            if (end)
            {
                do_clk_off = true;
                delay      = PTT_TAIL_TICKS;
                st         = ST_TAIL;
            }
            else
            {
                int64_t acc = (int64_t)d_prev * W_PREV[step] +
                              (int64_t)d_cur * W_CUR[step] +
                              (int64_t)d_next * W_NEXT[step];
                do_regs = plla_regs(&plan, q15_round(acc), img);
            }
        }

        /* --- sleep until the tick, then do all I/O at once --- */
        wait_for_tick(&seen);
        if (do_plan)
        {
            si5351_apply_plan(&plan); /* outputs are off here */
        }
        if (do_clk_off)
        {
            si_write(3, 0xFF); /* CLK0 (and CLK1) off together */
        }
        if (do_ptt_off)
        {
            ptt_set(false);
        }
        if (do_ptt_on)
        {
            ptt_set(true);
            ov_start = step_overruns;
        }
        /* P3 never changes and the plan keeps P1 constant over the whole
           tone range (P1 was written by si5351_apply_plan), so each step
           writes only P2: regs 31..33. Reg 31 also holds P3[19:16], which
           is constant. 3 data bytes ~ 120 us at 400 kHz (47% of a step).
           The bytes land one by one (31, 32, 33), each ~22 us apart. While
           only 33 is pending the output is off by < 2 b counts (0.5 Hz at
           7 MHz). When P2[19:16] in reg 31 changes (it does inside the tone
           window), the output is off by up to 512 b counts until reg 32
           lands: ~115 Hz at 7 MHz, ~470 Hz at 28 MHz, for ~22 us, a phase
           error of 0.02-0.07 rad - harmless. */
        if (do_regs)
        {
            si_write_block(31, &img[5], 3);
        }
        if (do_clk_on)
        {
            si_write(3, OUTPUTS_ON); /* after freq is set */
        }

        /* hand buffer back */
        if (do_ptt_off)
        {
            tx_overruns = step_overruns - ov_start;
            critical_section_enter_blocking(&shared_lock);
            tx_busy   = false;
            abort_req = false;
            critical_section_exit(&shared_lock);
            ev_tx_end++;
        }
    }
}

/* ======================================================= Persistent store */
typedef struct
{
    uint32_t magic;
    uint32_t xtal_hz;
    uint32_t check;    /* ~(magic ^ xtal_hz) */
    uint32_t reserved; /* 0xFFFFFFFF, room for future fields */
} cfg_rec_t;

static const cfg_rec_t *cfg_slot(unsigned i)
{
    return (const cfg_rec_t *)(XIP_BASE + CFG_FLASH_OFFSET +
                               i * FLASH_PAGE_SIZE);
}

static bool cfg_valid(const cfg_rec_t *r)
{
    return r->magic == CFG_MAGIC && r->check == ~(CFG_MAGIC ^ r->xtal_hz) &&
           r->xtal_hz >= XTAL_MIN_HZ && r->xtal_hz <= XTAL_MAX_HZ;
}

/* Slots are filled in order. Returns the newest valid slot (-1 if none) and
   the first blank slot (CFG_SLOTS if the sector is full). A damaged slot
   (e.g. power lost mid-write) is skipped. */
static int cfg_scan(unsigned *first_blank)
{
    int newest = -1;
    unsigned i;
    for (i = 0; i < CFG_SLOTS; i++)
    {
        const cfg_rec_t *r = cfg_slot(i);
        if (r->magic == 0xFFFFFFFFu && r->xtal_hz == 0xFFFFFFFFu &&
            r->check == 0xFFFFFFFFu)
        {
            break; /* blank */
        }
        if (cfg_valid(r))
        {
            newest = (int)i;
        }
    }
    *first_blank = i;
    return newest;
}

static bool cfg_load_xtal(uint32_t *x)
{
    unsigned blank;
    int n = cfg_scan(&blank);
    if (n < 0)
    {
        return false;
    }
    *x = cfg_slot((unsigned)n)->xtal_hz;
    return true;
}

/* Wait until core1 has applied any pending plan and finished its I2C
   writes, so the lockout can't freeze it mid-transaction. Command path
   only, never during TX. */
static void wait_core1_quiet(void)
{
    for (;;)
    {
        critical_section_enter_blocking(&shared_lock);
        bool pend = plan_pending;
        critical_section_exit(&shared_lock);
        if (!pend)
        {
            break;
        }
        sleep_ms(1);
    }
    sleep_ms(3); /* > 2 ticks + one plan write (~1 ms of I2C) */
}

static bool cfg_save_xtal(uint32_t x)
{
    unsigned blank;
    int n = cfg_scan(&blank);
    if (n >= 0 && cfg_slot((unsigned)n)->xtal_hz == x)
    {
        return true; /* same */
    }

    static uint8_t page[FLASH_PAGE_SIZE]; /* source must be in RAM */
    memset(page, 0xFF, sizeof page);
    cfg_rec_t rec = {CFG_MAGIC, x, ~(CFG_MAGIC ^ x), 0xFFFFFFFFu};
    memcpy(page, &rec, sizeof rec);

    bool erase    = (blank >= CFG_SLOTS);
    unsigned slot = erase ? 0 : blank;

    wait_core1_quiet();
    rp2040.idleOtherCore(); /* park core1 in RAM */
    uint32_t irq = save_and_disable_interrupts();
    if (erase)
    {
        flash_range_erase(CFG_FLASH_OFFSET, FLASH_SECTOR_SIZE);
    }
    flash_range_program(CFG_FLASH_OFFSET + slot * FLASH_PAGE_SIZE, page,
                        FLASH_PAGE_SIZE);
    restore_interrupts(irq);
    rp2040.resumeOtherCore();

    const cfg_rec_t *r = cfg_slot(slot); /* verify read-back */
    return cfg_valid(r) && r->xtal_hz == x;
}

/* ======================================================== core0: serial */
static void submit_plan(const plan_t *p)
{
    plan_now = *p;
    critical_section_enter_blocking(&shared_lock);
    plan_req     = *p;
    plan_pending = true;
    critical_section_exit(&shared_lock);
}

static void handle_symbols(const char *line)
{
    /* Only core0 sets tx_busy, so if it is clear now it stays clear until we
       set it - and core1 does not read tx_syms meanwhile. */
    size_t n = 0;
    for (const char *p = line; *p; p++)
    {
        char c = *p;
        if (c == 'c')
        {
            c = 'C';
        }
        if (c == 'C' || (c >= '0' && c <= '3'))
        {
            if (n == MAX_SYMBOLS)
            {
                /* never send a truncated transmission */
                OUT("[4GFSK] Too long (max %u symbols)\n", MAX_SYMBOLS);
                return;
            }
            tx_syms[n++] = c;
        }
    }
    if (n == 0)
    {
        OUT("[4GFSK] No valid symbols\n");
        return;
    }

    critical_section_enter_blocking(&shared_lock); /* also a memory barrier */
    tx_len  = n;
    tx_busy = true;
    critical_section_exit(&shared_lock);

    OUT("[4GFSK] Accepted %u\n", (unsigned)n);
}

/* Parse an all-digit unsigned value; false if empty or junk. */
static bool parse_hz(const char *s, uint32_t *v)
{
    while (*s == ' ')
    {
        s++;
    }
    if (*s < '0' || *s > '9')
    {
        return false;
    }
    char *end;
    unsigned long x = strtoul(s, &end, 10);
    if (*end != '\0')
    {
        return false;
    }
    *v = (uint32_t)x;
    return true;
}

static void print_freq(void)
{
    const plan_t *p = &plan_now;
    const band_t *b = find_band(p->center_hz);
    unsigned long n = p->ms_num / p->ms_den, j = p->ms_num % p->ms_den;
    unsigned long vco_khz =
        (unsigned long)((uint64_t)p->center_hz * p->ms_num / p->ms_den / 1000);
    if (j == 0)
    {
        OUT("[FREQ] %lu Hz (%s, MS %lu, VCO %lu kHz)\n",
            (unsigned long)p->center_hz, b ? b->name : "?", n, vco_khz);
    }
    else
    {
        OUT("[FREQ] %lu Hz (%s, MS %lu+%lu/%lu, VCO %lu kHz)\n",
            (unsigned long)p->center_hz, b ? b->name : "?", n, j,
            (unsigned long)p->ms_den, vco_khz);
    }
}

static void handle_freq(const char *arg)
{
    while (*arg == ' ')
    {
        arg++;
    }
    if (*arg == '\0')
    {
        print_freq();
        return;
    }

    uint32_t f;
    if (!parse_hz(arg, &f))
    {
        OUT("[FREQ] Bad value\n");
        return;
    }
    if (f == plan_now.center_hz)
    {
        print_freq(); /* already set: no re-plan, no PLL reset */
        return;
    }
    if (!find_band(f))
    {
        OUT("[FREQ] Rejected: %lu Hz is not inside an HF amateur band "
            "(%u Hz edge guard)\n",
            (unsigned long)f, BAND_EDGE_GUARD_HZ);
        return;
    }
    plan_t p;
    if (!make_plan(f, plan_now.xtal_hz, &p))
    {
        OUT("[FREQ] Rejected: no glitch-free divider found\n");
        return;
    }
    submit_plan(&p);
    print_freq();
}

static void handle_xtal(const char *arg)
{
    while (*arg == ' ')
    {
        arg++;
    }
    if (*arg == '\0')
    {
        OUT("[XTAL] %lu Hz\n", (unsigned long)plan_now.xtal_hz);
        return;
    }
    uint32_t x;
    if (!parse_hz(arg, &x) || x < XTAL_MIN_HZ || x > XTAL_MAX_HZ)
    {
        OUT("[XTAL] Rejected (range %u..%u Hz)\n", XTAL_MIN_HZ, XTAL_MAX_HZ);
        return;
    }
    plan_t p;
    if (!make_plan(plan_now.center_hz, x, &p))
    {
        OUT("[XTAL] Rejected: no glitch-free divider found\n");
        return;
    }
    /* Save first (core1 idle, no plan pending), then hand the plan over. */
    bool saved = cfg_save_xtal(x);
    submit_plan(&p);
    OUT("[XTAL] %lu Hz (%s)\n", (unsigned long)x,
        saved ? "saved" : "NOT saved - flash write failed");
}

/* Abort, the one command accepted while busy. abort_req is set only if the
   transmission is still on, so a late A can't hit the next one. */
static void handle_abort(void)
{
    critical_section_enter_blocking(&shared_lock);
    bool busy = tx_busy;
    if (busy)
    {
        abort_req = true;
    }
    critical_section_exit(&shared_lock);
    OUT(busy ? "[4GFSK] Aborted\n" : "[4GFSK] Not transmitting\n");
}

static void process_line(const char *line)
{
    if ((line[0] == 'A' || line[0] == 'a') && line[1] == '\0')
    {
        handle_abort();
        return;
    }
    if (tx_busy)
    {
        OUT("[4GFSK] Busy\n");
        return;
    }
    switch (line[0])
    {
        case 'F':
        case 'f':
            handle_freq(line + 1);
            break;
        case 'X':
        case 'x':
            handle_xtal(line + 1);
            break;
        default:
            handle_symbols(line);
            break;
    }
}

static void poll_usb_serial(void)
{
    static char line[MAX_SYMBOLS + 16];
    static size_t idx    = 0;
    static bool overflow = false; /* line longer than the buffer */
    while (Serial.available() > 0)
    {
        int c = Serial.read();
        if (c == '\r' || c == '\n')
        {
            if (overflow)
            {
                /* drop the whole line: never act on a partial command */
                OUT("[4GFSK] Too long (max %u symbols)\n", MAX_SYMBOLS);
            }
            else if (idx > 0)
            {
                line[idx] = '\0';
                process_line(line);
            }
            idx      = 0;
            overflow = false;
        }
        else if (idx < sizeof(line) - 1)
        {
            line[idx++] = (char)c;
        }
        else
        {
            overflow = true;
        }
    }
}

/* ============================================================ start-up */
static volatile bool core0_ready = false; /* Si5351 set up, plan in place */
static uint32_t boot_xtal;
static bool boot_xtal_from_flash;

static void print_banner(void)
{
    OUT("\n=== Inhambu " INHAMBU_VERSION " (RP2040 EP4 GFSK) Transmitter Ready ===\n");
    OUT("<symbols C0123> = transmit once | A = abort | F[hz] = frequency | "
        "X[hz] = xtal cal\n");
    OUT("[XTAL] %lu Hz (%s)\n", (unsigned long)plan_now.xtal_hz,
        boot_xtal_from_flash ? "from flash" : "default, none saved");
    print_freq();
}

/* core0 */
void setup()
{
    /* PTT first: unkeyed as early as possible. The pin floats from reset
       until here (the core sets up USB before setup()), so also fit a
       hardware pull resistor to the unkeyed level. */
    gpio_init(PIN_PTT);
    gpio_set_dir(PIN_PTT, GPIO_OUT);
    ptt_set(false);

    Serial.begin(115200); /* USB CDC; baud rate is ignored */

    i2c_init(I2C_PORT, I2C_BAUD);
    gpio_set_function(PIN_SDA, GPIO_FUNC_I2C);
    gpio_set_function(PIN_SCL, GPIO_FUNC_I2C);
    gpio_pull_up(PIN_SDA);
    gpio_pull_up(PIN_SCL);

    critical_section_init(&shared_lock);

    boot_xtal            = XTAL_NOMINAL_HZ;
    boot_xtal_from_flash = cfg_load_xtal(&boot_xtal);

    plan_t p;
    if (!make_plan(DEFAULT_CENTER_HZ, boot_xtal, &p) || !si5351_init(&p))
    {
        for (;;)
        {
            OUT("[ERR] Si5351 init failed (I2C 0x%02X)\n", SI5351_ADDR);
            sleep_ms(1000);
        }
    }
    plan_now = p;
    plan_req = p;

    core0_ready = true; /* release core1 */
    __sev();
}

void loop()
{
    static bool was_connected = false;
    static uint32_t seen_end  = 0;

    /* Print the banner whenever a terminal/host opens the port. */
    bool connected = (bool)Serial;
    if (connected && !was_connected)
    {
        print_banner();
    }
    was_connected = connected;

    poll_usb_serial();

    uint32_t e = ev_tx_end;
    if (e != seen_end)
    {
        seen_end = e;
        OUT("[4GFSK] TX end (overruns %lu)\n", (unsigned long)tx_overruns);
    }
}

/* core1: started by the core at the same time as setup(); waits for core0
   to finish the Si5351 set-up, then runs the modulator forever. */
void setup1()
{
    while (!core0_ready)
    {
        __wfe();
    }
    core1_main();
}

void loop1()
{
    /* never reached: core1_main() does not return */
}
