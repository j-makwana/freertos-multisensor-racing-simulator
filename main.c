/**
 * @file main.c
 * @author Joe Krachey (jkrachey@wisc.edu)
 * @brief 
 * @version 0.1
 * @date 2024-05-14
 * 
 * @copyright Copyright (c) 2024
 * 
 */
#include "main.h"
#include "i2c.h"
#include "source/app_hw/task_console.h"
#include "source/app_hw/task_blink.h"
#include "source/app_hw/task_eeprom.h"
#include "source/app_hw/spi.h"
#include "source/app_hw/task_imu.h"
#include "source/app_hw/task_amp.h"
#include "source/app_hw/task_lcd.h"
#include "source/app_hw/task_game.h"
#include "source/app_hw/task_ultrasonic.h"
#include "source/app_hw/task_dc_motor.h"
#include "source/app_hw/ece453_pins.h"

#define RA8875_CS_PIN P9_3

// Brake pedal pin - P10.4
#define BRAKE_PEDAL_PIN P10_4

int main(void)
{
    cy_rslt_t rslt;

    /* Initialize the device and board peripherals */
    rslt = cybsp_init();
    CY_ASSERT(rslt == CY_RSLT_SUCCESS);
    
    // Initialize brake pedal pin FIRST with pull-down
    // This prevents the floating pin from causing power issues
    rslt = cyhal_gpio_init(BRAKE_PEDAL_PIN, CYHAL_GPIO_DIR_INPUT, CYHAL_GPIO_DRIVE_PULLDOWN, 0);
    CY_ASSERT(rslt == CY_RSLT_SUCCESS);
    
    __enable_irq();

    task_console_init();
    task_blink_init();

    // Initialize I2C bus for IMU (uses P10.0 SCL, P10.1 SDA)
    rslt = i2c_init(MODULE_SITE_0);
    CY_ASSERT(rslt == CY_RSLT_SUCCESS);

    // Initialize SPI bus (for LCD)
    rslt = spi_init(MODULE_SITE_1);
    CY_ASSERT(rslt == CY_RSLT_SUCCESS);

    // Initialize IMU task (uses I2C)
    task_imu_init();
    
    // Create the IMU task
    xTaskCreate(task_imu, "IMU", configMINIMAL_STACK_SIZE * 4, NULL, tskIDLE_PRIORITY + 1, NULL);

    // Initialize Amplifier task (uses DAC for audio)
    task_amp_init();

    // Initialize LCD (this does hardware reset of RA8875)
    if(!task_lcd_resources_init(&Semaphore_SPI, &mSPI, MOD_1_PIN_SPI_CS_N)){
        CY_ASSERT(0);
    };
    
    // Initialize Ultrasonic sensor (for presence detection -> LCD wake)
    task_ultrasonic_init();
    
    // Initialize DC Motor (fan speed control per round)
    task_dc_motor_init();
    
    // Initialize Game Task (will start IMU movement detection and amp setup)
    if(!task_game_init(&Semaphore_SPI)){
        CY_ASSERT(0);
    };

    /* Start the FreeRTOS scheduler */
    vTaskStartScheduler();
    
    for (;;)
    {
    }
}

/* [] END OF FILE */