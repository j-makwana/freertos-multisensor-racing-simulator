#ifndef __TASK_LCD_H__
#define __TASK_LCD_H__
#include "main.h"
#include "spi.h"

typedef struct {
    int16_t x;
    int16_t y;
    int16_t w;
    int16_t h;
    uint8_t color;  // Changed to 8-bit for 256-color mode
    bool filled;
} lcd_rect_msg_t;

typedef struct {
    uint8_t brightness;  // 0-255
} lcd_pwm_msg_t;

extern QueueHandle_t q_lcd_rect;
extern QueueHandle_t q_lcd_pwm;

// Initialize LCD resources
bool task_lcd_resources_init(SemaphoreHandle_t *spi_semaphore, cyhal_spi_t *spi_obj, cyhal_gpio_t cs_pin);

#endif