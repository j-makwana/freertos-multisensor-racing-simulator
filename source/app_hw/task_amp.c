/**
 * @file task_amp.c
 * @author Viola Vinatzer (vinatzer@wisc.edu)
 *
 * @version 0.1
 * @date 2025-26-11
 *
 *
 */
#include "task_amp.h"
#include "cyhal.h"
#include "cyhal_timer.h"
#include <stdint.h>
#include <stdbool.h>
#include "queue.h"
#include <math.h>
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* DAC codes */
#define MID_CODE            32768u
#define AMP_DEFAULT_CODES   12000u

/* DAC and timer handles */
static cyhal_dac_t   s_dac;
static cyhal_timer_t s_tmr;

/* Amp start and queue */
QueueHandle_t q_amp_cmd = NULL;
static bool s_hw_started = false;

/* Generator mode: Idle, Square, Triangle, Sine */
static volatile amp_mode_t s_mode = AMP_MODE_IDLE;

/* Common center and amplitude (DAC codes) */
#define AMP_MID_CODE        32768u
static volatile uint16_t   s_amp_mid    = AMP_MID_CODE;   // center code
static volatile uint16_t   s_amp_codes  = 12000u;         // peak offset from mid (clamped)

/* Timer/phase timing */
static volatile uint32_t   s_tick_hz    = 0;              // ISR tick rate (Hz)
static volatile uint32_t   s_freq_hz    = 0;              // target audio freq (Hz)
static volatile bool       s_running    = false;          // quick on/off gate

/* Square wave state */
static volatile uint16_t   s_sq_hi      = AMP_MID_CODE + 100;
static volatile uint16_t   s_sq_lo      = AMP_MID_CODE - 100;
static volatile bool       s_sq_level   = false;          // toggled each ISR tick

/* Sine wave state */
#define SINE_LUT_SIZE 256u
static uint16_t            s_sine_lut[SINE_LUT_SIZE];
static volatile uint32_t   s_phase_q32  = 0;              // accumulator
static volatile uint32_t   s_step_q32   = 0;              // phase per tick

#define SAMPLE_HZ 24000u  // ISR rate for sine/triangle modes

/* Triangle wave state */
static volatile uint16_t   s_tri_val    = AMP_MID_CODE;   // current DAC code
static volatile int16_t    s_tri_step   = 200;            // step per tick (+/-)
static volatile uint16_t   s_tri_hi     = AMP_MID_CODE + 100;
static volatile uint16_t   s_tri_lo     = AMP_MID_CODE - 100;

/* Duration control */
static volatile uint32_t   s_ticks_left = 0;


/* Envelope scaler */
static volatile uint16_t s_env_q15 = 0;      // 0 = mute, 32767 = full requested amp_codes
static volatile uint16_t s_env_target_q15 = 0;
static volatile uint16_t s_env_step_q15   = 0;  // how fast to move per ISR tick


/* Tune defines */
typedef struct {
    uint16_t freq_hz;
    uint16_t amp_codes;
    uint16_t length_ms;
    uint16_t gap_ms;
} tune_note_t;

// Melody
static const tune_note_t k_tune[] = {
    { 523, 6000, 180,  0 }, // C5
    { 587, 6000, 180,  0 }, // D5
    { 659, 6500, 220, 10 }, // E5
    { 392, 5000, 200, 40 }, // G4
};
static const size_t k_tune_len = sizeof(k_tune)/sizeof(k_tune[0]);

static TaskHandle_t s_tune_task = NULL;
static volatile bool s_tune_run = false;

#ifndef TEMPO_NUM
#define TEMPO_NUM 112u   // 112% -> ~12% slower
#endif
#ifndef TEMPO_DEN
#define TEMPO_DEN 100u
#endif

static inline TickType_t delay_ms_scaled(uint32_t ms)
{
    uint64_t num = (uint64_t)ms * (uint64_t)TEMPO_NUM + (TEMPO_DEN/2);
    uint32_t ms_scaled = (uint32_t)(num / TEMPO_DEN);
    return pdMS_TO_TICKS(ms_scaled);
}

/* Envelope control */
static inline void _env_set_target_q15(uint16_t tgt_q15, uint16_t step_q15) {
    s_env_target_q15 = tgt_q15;
    s_env_step_q15   = (step_q15 == 0) ? 1 : step_q15;
}

// Convert ramp time into per-tick step
static inline uint16_t _env_step_for_ms(uint32_t ramp_ms) {
    uint32_t ticks = (ramp_ms * (s_tick_hz ? s_tick_hz : SAMPLE_HZ)) / 1000u;
    if (ticks < 1u) ticks = 1u;
    uint32_t step = 32767u / ticks;
    if (step == 0u) step = 1u;
    return (uint16_t)step;
}

static void amp_boot_task(void *p);


/* Queue helper */
static inline void amp_post_cmd(const amp_cmd_t *cmd)
{
    if (q_amp_cmd == NULL) return;
    (void)xQueueOverwrite(q_amp_cmd, cmd);
}

/* Timer ISR */
static void _timer_cb(void *arg, cyhal_timer_event_t event)
{
    (void)arg; (void)event;

    /* If not running hold mid and exit */
    if (!s_running) {
        cyhal_dac_write(&s_dac, s_amp_mid);
        return;
    }

    switch (s_mode)
    {
        case AMP_MODE_SQUARE:
        {
            /* Toggle between precomputed HI/LO */
            int32_t edge = s_sq_level ? (int32_t)s_sq_hi : (int32_t)s_sq_lo;
            int32_t centered = edge - (int32_t)s_amp_mid;                 // add subtract amplitude
            centered = (centered * (int32_t)s_env_q15) / 32767;           // apply envelope
            int32_t y = (int32_t)s_amp_mid + centered;                    // back to DAC code
            if (y < 0) y = 0; else if (y > 65535) y = 65535;
            cyhal_dac_write(&s_dac, (uint16_t)y);
            s_sq_level = !s_sq_level;
            break;
        }

        case AMP_MODE_SINE: 
        {
            uint8_t  idx  = (uint8_t)(s_phase_q32 >> 24);
            uint16_t lut  = s_sine_lut[idx];                   // 0..65535, ~32768 center
            int32_t  offset = (int32_t)lut - 32768;            // -32768..+32767
            int32_t  scaled = (offset * (int32_t)s_amp_codes) / 32767;
            scaled = (scaled * (int32_t)s_env_q15) / 32767;    // envelope
            int32_t y = (int32_t)s_amp_mid + scaled;
            if (y < 0) y = 0;
            else if (y > 65535) y = 65535;
            cyhal_dac_write(&s_dac, (uint16_t)y);
            s_phase_q32 += s_step_q32;
            break;
        }

        case AMP_MODE_TRIANGLE: {
            int32_t v = (int32_t)s_tri_val + (int32_t)s_tri_step;
            if (v >= (int32_t)s_tri_hi) { v = (int32_t)s_tri_hi; s_tri_step = (int16_t)-s_tri_step; }
            else if (v <= (int32_t)s_tri_lo) { v = (int32_t)s_tri_lo; s_tri_step = (int16_t)-s_tri_step; }
            s_tri_val = (uint16_t)v;

            int32_t base = (int32_t)s_tri_val - (int32_t)s_amp_mid; // center
            base = (base * (int32_t)s_env_q15) / 32767;             // envelope
            int32_t y = (int32_t)s_amp_mid + base;
            if (y < 0) y = 0;
            else if (y > 65535) y = 65535;
            cyhal_dac_write(&s_dac, (uint16_t)y);
            break;
        }



        case AMP_MODE_IDLE:
        default:
        {
            cyhal_dac_write(&s_dac, s_amp_mid);
            break;
        }

    }

    
    if (s_env_q15 != s_env_target_q15) {
        int32_t diff = (int32_t)s_env_target_q15 - (int32_t)s_env_q15;
        int32_t step = (int32_t)s_env_step_q15;
        if (diff > 0) s_env_q15 = (uint16_t)((diff > step) ? (s_env_q15 + step) : s_env_target_q15);
        else { diff = -diff; s_env_q15 = (uint16_t)((diff > step) ? (s_env_q15 - step) : s_env_target_q15); }
    }


    /* Duration Countdown */
    if (s_ticks_left) {
        if (--s_ticks_left == 0) {
            s_running = false;
            cyhal_dac_write(&s_dac, s_amp_mid);
        }
    }
}


/* Configure square */
static void amp_set_square(uint32_t freq_hz, uint16_t amp_codes)
{
    // Pause timer's IRQ while editing
    cyhal_timer_enable_event(&s_tmr, CYHAL_TIMER_IRQ_TERMINAL_COUNT, 7, false);
    cyhal_timer_stop(&s_tmr);

    if (freq_hz == 0 || amp_codes == 0) {
        s_running = false;
        s_mode    = AMP_MODE_IDLE;
        s_sq_hi   = s_sq_lo = MID_CODE;
        cyhal_dac_write(&s_dac, MID_CODE);
        cyhal_timer_reset(&s_tmr);
        cyhal_timer_enable_event(&s_tmr, CYHAL_TIMER_IRQ_TERMINAL_COUNT, 7, true);
        return;
    }

    if (amp_codes > 32767u) amp_codes = 32767u;

    uint32_t hi = MID_CODE + amp_codes;
    uint32_t lo = (MID_CODE > amp_codes) ? (MID_CODE - amp_codes) : 0u;
    if (hi > 65535u) hi = 65535u;

    s_sq_hi     = (uint16_t)hi;
    s_sq_lo     = (uint16_t)lo;
    s_sq_level  = false;

    // Program tick = 2 * freq_hz (toggle each tick)
    uint32_t tick_hz = 2u * freq_hz;
    uint32_t period  = (tick_hz == 0) ? 2u : (1000000u / tick_hz);
    if (period < 2u) period = 2u;
    period -= 1u;

    cyhal_timer_cfg_t cfg = {
        .compare_value = 0,
        .period        = period,
        .direction     = CYHAL_TIMER_DIR_UP,
        .is_compare    = false,
        .is_continuous = true
    };
    CY_ASSERT(cyhal_timer_configure(&s_tmr, &cfg) == CY_RSLT_SUCCESS);
    cyhal_timer_reset(&s_tmr);

    // Publish mode and enable IRQ
    s_mode    = AMP_MODE_SQUARE;
    s_running = true;

    cyhal_timer_enable_event(&s_tmr, CYHAL_TIMER_IRQ_TERMINAL_COUNT, 7, true);
    CY_ASSERT(cyhal_timer_start(&s_tmr) == CY_RSLT_SUCCESS);
    s_tick_hz  = tick_hz;
}

/* Configure sin */
static void amp_set_sin(uint32_t freq_hz, uint16_t amp_codes)
{
    // Pause timer's IRQ while editing and reset state
    if (freq_hz == 0u || amp_codes == 0u) {
        s_running   = false;
        s_mode      = AMP_MODE_IDLE;
        s_freq_hz   = 0u;
        s_amp_codes = 0u;
        cyhal_timer_stop(&s_tmr);
        cyhal_dac_write(&s_dac, s_amp_mid);
        return;
    }

    /* Clamp amplitude */
    if (amp_codes > 32767u) amp_codes = 32767u;

    /* Latch params for ISR */
    s_mode      = AMP_MODE_SINE;
    s_amp_codes = amp_codes;
    s_freq_hz   = freq_hz;
    s_phase_q32 = 0u;

    /* DDS step: f * 2^32 / Fs */
    const uint32_t Fs = SAMPLE_HZ;                       /* ISR sample rate (Hz) */
    s_step_q32 = (uint32_t)((((uint64_t)freq_hz) << 32) / Fs);

    /* Program timer to Fs (1 MHz base assumed) */
    uint32_t period_counts = 1000000u / Fs;
    if (period_counts < 2u) period_counts = 2u;
    period_counts -= 1u;

    cyhal_timer_cfg_t cfg = {
        .compare_value = 0,
        .period        = period_counts,
        .direction     = CYHAL_TIMER_DIR_UP,
        .is_compare    = false,
        .is_continuous = true
    };
    CY_ASSERT(cyhal_timer_configure(&s_tmr, &cfg) == CY_RSLT_SUCCESS);
    cyhal_timer_reset(&s_tmr);
    CY_ASSERT(cyhal_timer_start(&s_tmr) == CY_RSLT_SUCCESS);
    s_tick_hz = Fs;

    s_running = true;
}

/* Configure triangle */
static void amp_set_triangle(uint32_t freq_hz, uint16_t amp_codes)
{
    // Pause timer's IRQ while editing and reset state
    if (freq_hz == 0u || amp_codes == 0u) {
        s_running   = false;
        s_mode      = AMP_MODE_IDLE;
        s_freq_hz   = 0u;
        s_amp_codes = 0u;
        cyhal_timer_stop(&s_tmr);
        cyhal_dac_write(&s_dac, s_amp_mid);
        return;
    }

    /* Clamp amplitude */
    if (amp_codes > 32767u) amp_codes = 32767u;

    /* Latch params for ISR */
    s_mode      = AMP_MODE_TRIANGLE;
    s_amp_codes = amp_codes;
    s_freq_hz   = freq_hz;

    /* Bounds */
    uint32_t hi = (uint32_t)s_amp_mid + amp_codes;
    uint32_t lo = (s_amp_mid > amp_codes) ? (s_amp_mid - amp_codes) : 0u;
    if (hi > 65535u) hi = 65535u;

    s_tri_hi  = (uint16_t)hi;
    s_tri_lo  = (uint16_t)lo;
    s_tri_val = s_tri_lo;

    /* Choose step so one up takes half a period at Fs */
    const uint32_t Fs = SAMPLE_HZ;    /* ISR sample rate (Hz) */
    uint32_t steps_per_half = Fs / (2u * freq_hz);
    if (steps_per_half == 0u) steps_per_half = 1u;

    int32_t step = (int32_t)(amp_codes * 2u) / (int32_t)steps_per_half;
    if (step < 1) step = 1;
    s_tri_step = (int16_t)step;

    /* Program timer to Fs (1 MHz base) */
    uint32_t period_counts = 1000000u / Fs;
    if (period_counts < 2u) period_counts = 2u;
    period_counts -= 1u;

    cyhal_timer_cfg_t cfg = {
        .compare_value = 0,
        .period        = period_counts,
        .direction     = CYHAL_TIMER_DIR_UP,
        .is_compare    = false,
        .is_continuous = true
    };
    CY_ASSERT(cyhal_timer_configure(&s_tmr, &cfg) == CY_RSLT_SUCCESS);
    cyhal_timer_reset(&s_tmr);
    CY_ASSERT(cyhal_timer_start(&s_tmr) == CY_RSLT_SUCCESS);
    s_tick_hz = Fs;

    s_running = true;
}








/* Setup and consumes queue commands determined by public functions */
static void amp_boot_task(void *p)
{
    (void)p;

    /* Give the system a moment to settle, then bring HW up safely */
    vTaskDelay(pdMS_TO_TICKS(50));
    run_amp_setup();                     /* your renamed early turn-on */

    for (;;)
    {
        amp_cmd_t cmd;
        /* Block until someone posts a command */
        if (xQueueReceive(q_amp_cmd, &cmd, portMAX_DELAY) == pdTRUE)
        {
            /* Optional preemption: stop current tone immediately */
            if (cmd.preempt) {
                amp_silence();           /* stop timer output, center DAC (keeps amp ON) */
            }

            /* Route by mode */
            switch (cmd.mode) {
                case AMP_MODE_SQUARE:
                    amp_set_square(cmd.freq_hz, cmd.amp_codes);
                    break;
                case AMP_MODE_SINE:
                    amp_set_sin(cmd.freq_hz, cmd.amp_codes);
                    break;
                case AMP_MODE_TRIANGLE:
                    amp_set_triangle(cmd.freq_hz, cmd.amp_codes);
                    break;
                case AMP_MODE_IDLE:
                default:
                    amp_silence();
                    goto after_play;
            }

            // Open to 100% over 30 ms
            if (cmd.preempt) {
                _env_set_target_q15(32767u, _env_step_for_ms(30));
            }


            after_play:
            if (cmd.duration_ms > 0) {
                vTaskDelay(pdMS_TO_TICKS(cmd.duration_ms));
                _env_set_target_q15(0, _env_step_for_ms(40));
                vTaskDelay(pdMS_TO_TICKS(40));
                amp_silence();
            }

        }
    }
}

/* Sets tune in queue */
static void tune_task(void *arg)
{
    (void)arg;

    for (;;)
    {
        // Idle until started
        while (!s_tune_run) vTaskDelay(pdMS_TO_TICKS(20));

        bool first = true;

        // Loop while enabled
        for (size_t i = 0; s_tune_run; ++i)
        {
            const tune_note_t *n = &k_tune[i % k_tune_len];

            // Post an indefinite note
            amp_cmd_t cmd = {
                .mode        = AMP_MODE_SINE,
                .freq_hz     = n->freq_hz,
                .amp_codes   = n->amp_codes,
                .duration_ms = 0,
                .preempt     = first,
            };
            first = false;
            amp_post_cmd(&cmd);

            // Hold note
            vTaskDelay(delay_ms_scaled(n->length_ms));
            if (n->gap_ms) vTaskDelay(delay_ms_scaled(n->gap_ms));

        }

    }
}

static void ensure_tune_task(void)
{
    if (s_tune_task == NULL) {
        xTaskCreate(tune_task, "tune",
                    configMINIMAL_STACK_SIZE,
                    NULL, tskIDLE_PRIORITY + 1, &s_tune_task);
    }
}




/* Initialize amp (leaves disabled), DAC, and timer */
void task_amp_init(void)
{

    /* Amp shutdown */
    CY_ASSERT(cyhal_gpio_init(PIN_STDWN, CYHAL_GPIO_DIR_OUTPUT, CYHAL_GPIO_DRIVE_STRONG, false) == CY_RSLT_SUCCESS);
    cyhal_gpio_write(PIN_STDWN, false); /* SHDN low = amp off */

    /* DAC init @ PIN_DAC */
    CY_ASSERT(cyhal_dac_init(&s_dac, PIN_DAC) == CY_RSLT_SUCCESS);
    (void)cyhal_dac_set_reference(&s_dac, CYHAL_DAC_REF_VDDA);
    cyhal_dac_write(&s_dac, MID_CODE);

    // After: cyhal_dac_write(&s_dac, MID_CODE);
    for (uint32_t i = 0; i < SINE_LUT_SIZE; ++i) {
        float s = sinf(2.0f * (float)M_PI * (float)i / (float)SINE_LUT_SIZE);
        uint32_t code = (uint32_t)(32768.0f + s * 32767.0f);
        s_sine_lut[i] = (uint16_t)(code > 65535u ? 65535u : code);
    }

    // Start muted
    s_env_q15 = 0;
    s_env_target_q15 = 0;
    s_env_step_q15   = 1;

    /* Timer init: use 1 MHz base, ISR on terminal count */
    CY_ASSERT(cyhal_timer_init(&s_tmr, NC, NULL) == CY_RSLT_SUCCESS);
    CY_ASSERT(cyhal_timer_set_frequency(&s_tmr, 1000000u) == CY_RSLT_SUCCESS);
    cyhal_timer_register_callback(&s_tmr, _timer_cb, NULL);
    cyhal_timer_enable_event(&s_tmr, CYHAL_TIMER_IRQ_TERMINAL_COUNT, 7, true);

    /* Configure default period */
    cyhal_timer_cfg_t cfg = {
        .compare_value = 0,
        .period        = (1000000u / (2u * 1000u)) - 1u, /* 1 kHz square template */
        .direction     = CYHAL_TIMER_DIR_UP,
        .is_compare    = false,
        .is_continuous = true
    };
    CY_ASSERT(cyhal_timer_configure(&s_tmr, &cfg) == CY_RSLT_SUCCESS);
    cyhal_timer_reset(&s_tmr);

    /* Set queue */
    q_amp_cmd = xQueueCreate(1, sizeof(amp_cmd_t));

    /* Create queue-consuming task */
    xTaskCreate(amp_boot_task, "amp_boot", configMINIMAL_STACK_SIZE,
                NULL, tskIDLE_PRIORITY + 1, NULL);
}









/* Amp turn on */
void run_amp_setup(void)
{
    if (!s_hw_started) {
        // Lock timer base to 1 MHz
        CY_ASSERT(cyhal_timer_set_frequency(&s_tmr, 1000000u) == CY_RSLT_SUCCESS);

        // Set ISR rate
        const uint32_t Fs = SAMPLE_HZ;
        uint32_t period = (1000000u / Fs);
        if (period < 2u) period = 2u;
        period -= 1u;

        cyhal_timer_cfg_t cfg = {
            .compare_value = 0,
            .period        = period,
            .direction     = CYHAL_TIMER_DIR_UP,
            .is_compare    = false,
            .is_continuous = true
        };
        CY_ASSERT(cyhal_timer_configure(&s_tmr, &cfg) == CY_RSLT_SUCCESS);
        cyhal_timer_reset(&s_tmr);
        CY_ASSERT(cyhal_timer_start(&s_tmr) == CY_RSLT_SUCCESS);
        s_tick_hz = Fs;

        // Settle and enable rail
        cyhal_system_delay_ms(30);
        cyhal_gpio_write(PIN_STDWN, true);

        s_hw_started = true;

        // Keep muted after power up
        _env_set_target_q15(0, 1);

    }
}

/* Helper for sweeps */
static void play_sweep_retune(amp_mode_t mode,
                              uint32_t f0, uint32_t f1,
                              uint16_t amp_codes,
                              uint32_t total_ms, int steps)
{
    if (steps < 2) steps = 2;
    uint32_t step_ms = total_ms / (uint32_t)steps;

    // Opens envelope
    amp_cmd_t cmd = {
        .mode        = mode,
        .freq_hz     = f0,
        .amp_codes   = amp_codes,
        .duration_ms = 0,
        .preempt     = true,
    };
    amp_post_cmd(&cmd);

    // Give amp task turn
    vTaskDelay(pdMS_TO_TICKS(1));

    // Retune steps
    for (int i = 1; i < steps; ++i) {
        uint32_t f = f0 + (uint32_t)((int64_t)(f1 - f0) * i / (steps - 1));
        cmd.preempt     = false;
        cmd.freq_hz     = f;
        cmd.duration_ms = 0;
        amp_post_cmd(&cmd);
        vTaskDelay(pdMS_TO_TICKS(step_ms));
    }
}




/* Public functions for game sounds */
void run_amp_default(void)
{
    const amp_cmd_t cmd = {
        .mode        = AMP_MODE_SINE,
        .freq_hz     = 600u,
        .amp_codes   = 8000u,
        .duration_ms = 1000u,
        .preempt     = true,
    };
    amp_post_cmd(&cmd);
}

void run_amp_crash(void)
{
    // Downard swoop
    play_sweep_retune(AMP_MODE_SINE, 1800, 140, 8000, 420, 22);

    // Tail
    amp_cmd_t tail = {
        .mode        = AMP_MODE_TRIANGLE,
        .freq_hz     = 180,    // low = chunky
        .amp_codes   = 3800,
        .duration_ms = 120,
        .preempt     = false,
    };
    amp_post_cmd(&tail);

    // Pops
    amp_cmd_t pop = {
        .mode        = AMP_MODE_SQUARE,
        .freq_hz     = 220,
        .amp_codes   = 2600,
        .duration_ms = 30,
        .preempt     = false,
    };
    for (int i = 0; i < 3; ++i) {
        amp_post_cmd(&pop);
        vTaskDelay(pdMS_TO_TICKS(25));
    }
}

void run_amp_begin1(void)
{
    amp_cmd_t main1 = {
        .mode        = AMP_MODE_SINE,
        .freq_hz     = 1200,
        .amp_codes   = 6500,
        .duration_ms = 160,
        .preempt     = true,
    };
    amp_post_cmd(&main1);

    vTaskDelay(pdMS_TO_TICKS(10));

    amp_cmd_t sparkle = {
        .mode        = AMP_MODE_SINE,
        .freq_hz     = 1800,   // 5th
        .amp_codes   = 3500,
        .duration_ms = 60,
        .preempt     = false,
    };
    amp_post_cmd(&sparkle);

    amp_cmd_t main2 = {
        .mode        = AMP_MODE_SINE,
        .freq_hz     = 1200,
        .amp_codes   = 5000,
        .duration_ms = 70,
        .preempt     = false,
    };
    amp_post_cmd(&main2);
}

// ~2 semitones from begin1
void run_amp_begin2(void)
{
    const uint16_t root = 1348;         // 1200 * 2^(2/12) ≈ 1347.0 → 1348
    const uint16_t fifth = (uint16_t)(root * 1.5);  // ≈ 2022

    amp_cmd_t main1 = {
        .mode        = AMP_MODE_SINE,
        .freq_hz     = root,
        .amp_codes   = 6500,
        .duration_ms = 160,
        .preempt     = true,
    };
    amp_post_cmd(&main1);

    vTaskDelay(pdMS_TO_TICKS(10));

    amp_cmd_t sparkle = {
        .mode        = AMP_MODE_SINE,
        .freq_hz     = fifth,
        .amp_codes   = 3500,
        .duration_ms = 60,
        .preempt     = false,
    };
    amp_post_cmd(&sparkle);

    amp_cmd_t main2 = {
        .mode        = AMP_MODE_SINE,
        .freq_hz     = root,
        .amp_codes   = 5000,
        .duration_ms = 70,
        .preempt     = false,
    };
    amp_post_cmd(&main2);
}

// ~4 semitones from begin1
void run_amp_begin3(void)
{
    const uint16_t root = 1512;         // 1200 * 2^(4/12) ≈ 1511.9 → 1512
    const uint16_t fifth = (uint16_t)(root * 1.5);  // ≈ 2268

    amp_cmd_t main1 = {
        .mode        = AMP_MODE_SINE,
        .freq_hz     = root,
        .amp_codes   = 6500,
        .duration_ms = 160,
        .preempt     = true,
    };
    amp_post_cmd(&main1);

    vTaskDelay(pdMS_TO_TICKS(10));

    amp_cmd_t sparkle = {
        .mode        = AMP_MODE_SINE,
        .freq_hz     = fifth,
        .amp_codes   = 3500,
        .duration_ms = 60,
        .preempt     = false,
    };
    amp_post_cmd(&sparkle);

    amp_cmd_t main2 = {
        .mode        = AMP_MODE_SINE,
        .freq_hz     = root,
        .amp_codes   = 5000,
        .duration_ms = 70,
        .preempt     = false,
    };
    amp_post_cmd(&main2);
}

void run_amp_begin_go(void)
{
    // higher than begin
    const uint16_t ROOT   = 2000;                 // main pitch
    const uint16_t OVERT  = (uint16_t)(ROOT * 1.5); // fifth

    // Burst
    amp_cmd_t attack = {
        .mode        = AMP_MODE_SQUARE,
        .freq_hz     = ROOT,
        .amp_codes   = 11000,   
        .duration_ms = 28,      
        .preempt     = true,  
    };
    amp_post_cmd(&attack);

    vTaskDelay(pdMS_TO_TICKS(6));

    // body
    amp_cmd_t body = {
        .mode        = AMP_MODE_SINE,
        .freq_hz     = ROOT,
        .amp_codes   = 10000,   
        .duration_ms = 220,
        .preempt     = false,
    };
    amp_post_cmd(&body);

    vTaskDelay(pdMS_TO_TICKS(10));

    // Sparkle overtone
    amp_cmd_t sparkle = {
        .mode        = AMP_MODE_SINE,
        .freq_hz     = OVERT,    // fifth above root
        .amp_codes   = 4200,
        .duration_ms = 120,
        .preempt     = false,
    };
    amp_post_cmd(&sparkle);

    // Tail
    vTaskDelay(pdMS_TO_TICKS(10));
    amp_cmd_t tail = {
        .mode        = AMP_MODE_SINE,
        .freq_hz     = ROOT,
        .amp_codes   = 6500,
        .duration_ms = 70,
        .preempt     = false,
    };
    amp_post_cmd(&tail);
}

void run_amp_brake(void)
{
    // Quick dip
    play_sweep_retune(AMP_MODE_SINE, 900, 300, 5500, 120, 10);

    // Three bursts
    amp_cmd_t blip = {
        .mode        = AMP_MODE_SQUARE,
        .freq_hz     = 260,   
        .amp_codes   = 3000,  
        .duration_ms = 35,
        .preempt     = false,
    };
    for (int i = 0; i < 3; ++i) {
        amp_post_cmd(&blip);
        vTaskDelay(pdMS_TO_TICKS(25));
    }
}

/* Tune control */
void run_amp_tune_start(void)
{
    ensure_tune_task();
    s_tune_run = true;
}

void run_amp_tune_stop(void)
{
    s_tune_run = false;
    amp_silence();
}


/* Amp stop and silence */
void amp_silence(void) {
    _env_set_target_q15(0, _env_step_for_ms(40));
    vTaskDelay(pdMS_TO_TICKS(40));

    cyhal_timer_stop(&s_tmr);
    s_running = false;
    s_mode    = AMP_MODE_IDLE;
    s_sq_level = false;
    s_sq_hi = s_sq_lo = MID_CODE;
    cyhal_dac_write(&s_dac, MID_CODE);
    s_tick_hz = 0;
}

void amp_stop(void) {
    _env_set_target_q15(0, _env_step_for_ms(60));
    vTaskDelay(pdMS_TO_TICKS(60));
    cyhal_timer_stop(&s_tmr);

    s_running = false;
    s_mode    = AMP_MODE_IDLE;
    s_sq_level = false;
    s_sq_hi = s_sq_lo = MID_CODE;
    cyhal_dac_write(&s_dac, MID_CODE);

    cyhal_system_delay_ms(5);
    cyhal_gpio_write(PIN_STDWN, false); // rail off
    s_tick_hz = 0;
}

