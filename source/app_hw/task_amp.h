#ifndef __TASK_AMP_H__
#define __TASK_AMP_H__

#include "main.h"
#include "FreeRTOS.h"
#include "queue.h"

#define PIN_DAC   P9_6
#define PIN_STDWN P5_6

/* Wave to play */
typedef enum {
    AMP_MODE_IDLE = 0,
    AMP_MODE_SQUARE,
    AMP_MODE_SINE,
    AMP_MODE_TRIANGLE,
} amp_mode_t;

/* One command posted into the queue */
typedef struct {
    amp_mode_t mode;        // generator type
    uint32_t   freq_hz;     // tone frequency
    uint16_t   amp_codes;   // 0..32767: peak offset from mid (DAC Codes)
    uint32_t   duration_ms; // 0 infinite
    bool       preempt;     // true interrupts current sound
} amp_cmd_t;

/* Command queue handle */
extern QueueHandle_t q_amp_cmd;

/* Public functions */
void run_amp_setup(void);
void run_amp_default(void);
void run_amp_begin1(void);
void run_amp_begin2(void);
void run_amp_begin3(void);
void run_amp_begin_go(void);
void run_amp_brake(void);
void run_amp_crash(void);
void run_amp_tune_start(void);
void run_amp_tune_stop(void);

/* Init, stop, silence */
void task_amp_init(void);
void amp_stop(void);
void amp_silence(void);

#endif
