#ifndef __TASK_DC_MOTOR_H__
#define __TASK_DC_MOTOR_H__

#include "main.h"
#include "task_console.h"
#include "ece453_pins.h"

// Simple message types for our motor
typedef enum
{
    MOTOR_START,
    MOTOR_STOP,
    MOTOR_REVERSE,
    MOTOR_ON,           // Manual ON
    MOTOR_OFF,          // Manual OFF
    MOTOR_AUTO_MODE,    // Automatic distance-based control
    MOTOR_SET_SPEED     // Set PWM speed (use motor_set_speed() instead)
} motor_message_t;

// Queue for sending commands to motor task
extern QueueHandle_t q_motor;

// Function to initialize the motor system
void task_dc_motor_init(void);

// Helper functions for direct motor control
void motor_start(void);
void motor_stop(void);
void motor_set_speed(uint8_t duty_percent);  // Set motor speed (0-100%)

#endif