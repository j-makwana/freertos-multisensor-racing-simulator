/**
 * @file task_ultrasonic.h
 * @brief HC-SR04 Ultrasonic distance sensor driver
 * @version 0.1
 * @date 2025-10-29
 */
#ifndef __TASK_ULTRASONIC_H__
#define __TASK_ULTRASONIC_H__

#include "main.h"
#include "task_console.h"
#include "ece453_pins.h"

// Function to initialize the ultrasonic sensor system
void task_ultrasonic_init(void);

// Function to get current distance reading in centimeters
// Returns distance in cm, or -1.0 if measurement failed
float ultrasonic_get_distance(void);

// Function to check if distance is less than threshold (1cm)
// Returns true if distance < 1cm, false otherwise
bool ultrasonic_is_close(void);

// Function to enable or disable continuous logging
// Pass true to enable logging (for auto mode), false to disable
void ultrasonic_set_logging(bool enable);

#endif
