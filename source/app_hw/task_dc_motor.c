#include "task_dc_motor.h"
#include "task_ultrasonic.h"
#include "cyhal_pwm.h"

/******************************************************************************/
/* Function Declarations                                                      */
/******************************************************************************/
static void task_dc_motor(void *param);
static BaseType_t cli_handler_motor_start(char *pcWriteBuffer, size_t xWriteBufferLen, const char *pcCommandString);
static BaseType_t cli_handler_motor_stop(char *pcWriteBuffer, size_t xWriteBufferLen, const char *pcCommandString);
static BaseType_t cli_handler_motor_reverse(char *pcWriteBuffer, size_t xWriteBufferLen, const char *pcCommandString);
static BaseType_t cli_handler_motor_on(char *pcWriteBuffer, size_t xWriteBufferLen, const char *pcCommandString);
static BaseType_t cli_handler_motor_off(char *pcWriteBuffer, size_t xWriteBufferLen, const char *pcCommandString);
static BaseType_t cli_handler_motor_response(char *pcWriteBuffer, size_t xWriteBufferLen, const char *pcCommandString);

/******************************************************************************/
/* Global Variables                                                           */
/******************************************************************************/
// Queue for motor commands
QueueHandle_t q_motor;

// Pin definitions for DC Motor (H-Bridge)
#define MOTOR_IN2     P5_4    // IN2 - controls direction (GPIO)
#define MOTOR_IN1     P5_5    // IN1 - controls speed via PWM

// PWM object for speed control
static cyhal_pwm_t motor_pwm;
static bool pwm_initialized = false;
static uint8_t current_speed = 100;  // Default to 100%

/******************************************************************************/
/* CLI Command Definitions                                                    */
/******************************************************************************/
static const CLI_Command_Definition_t xMotorStart =
    {
        "motor_start",                        /* command text */
        "\r\nmotor_start\r\n Starts the motor\r\n", /* command help text */
        cli_handler_motor_start,              /* The function to run. */
        0                                     /* The user can enter 0 parameters */
};

static const CLI_Command_Definition_t xMotorStop =
    {
        "motor_stop",                         /* command text */
        "\r\nmotor_stop\r\n Stops the motor\r\n", /* command help text */
        cli_handler_motor_stop,               /* The function to run. */
        0                                     /* The user can enter 0 parameters */
};

static const CLI_Command_Definition_t xMotorReverse =
    {
        "motor_reverse",                      /* command text */
        "\r\nmotor_reverse\r\n Reverses the motor direction\r\n", /* command help text */
        cli_handler_motor_reverse,            /* The function to run. */
        0                                     /* The user can enter 0 parameters */
};

static const CLI_Command_Definition_t xMotorOn =
    {
        "motor_on",                           /* command text */
        "\r\nmotor_on\r\n Turns motor on (manual mode)\r\n", /* command help text */
        cli_handler_motor_on,                 /* The function to run. */
        0                                     /* The user can enter 0 parameters */
};

static const CLI_Command_Definition_t xMotorOff =
    {
        "motor_off",                          /* command text */
        "\r\nmotor_off\r\n Turns motor off (manual mode)\r\n", /* command help text */
        cli_handler_motor_off,                /* The function to run. */
        0                                     /* The user can enter 0 parameters */
};

static const CLI_Command_Definition_t xMotorResponse =
    {
        "motor_response",                     /* command text */
        "\r\nmotor_response\r\n Enables automatic motor control (turns on when distance < 20cm)\r\n", /* command help text */
        cli_handler_motor_response,           /* The function to run. */
        0                                     /* The user can enter 0 parameters */
};

/******************************************************************************/
/* Static Function Definitions                                                */
/******************************************************************************/

static BaseType_t cli_handler_motor_start(
    char *pcWriteBuffer, 
    size_t xWriteBufferLen, 
    const char *pcCommandString)
{
    motor_message_t message = MOTOR_START;
    
    (void)pcCommandString;
    (void)xWriteBufferLen;
    
    // Send MOTOR_START message to the motor task
    xQueueSendToBack(q_motor, &message, portMAX_DELAY);
    
    // Clear the response buffer and send confirmation message
    memset(pcWriteBuffer, 0, xWriteBufferLen);
    sprintf(pcWriteBuffer, "Motor starting...\r\n");
    
    return pdFALSE;
}

static BaseType_t cli_handler_motor_stop(
    char *pcWriteBuffer,
    size_t xWriteBufferLen, 
    const char *pcCommandString)
{
    motor_message_t message = MOTOR_STOP;
    
    (void)pcCommandString;
    (void)xWriteBufferLen;
    
    // Send MOTOR_STOP message to the motor task
    xQueueSendToBack(q_motor, &message, portMAX_DELAY);
    
    // Clear the response buffer and send confirmation message
    memset(pcWriteBuffer, 0, xWriteBufferLen);
    sprintf(pcWriteBuffer, "Motor stopping...\r\n");
    
    return pdFALSE;
}

static BaseType_t cli_handler_motor_reverse(
    char *pcWriteBuffer,
    size_t xWriteBufferLen,
    const char *pcCommandString)
{
    motor_message_t message = MOTOR_REVERSE;

    (void)pcCommandString;
    (void)xWriteBufferLen;

    // Send MOTOR_REVERSE message to the motor task
    xQueueSendToBack(q_motor, &message, portMAX_DELAY);

    // Clear the response buffer and send confirmation message
    memset(pcWriteBuffer, 0, xWriteBufferLen);
    sprintf(pcWriteBuffer, "Motor reversing...\r\n");

    return pdFALSE;
}

static BaseType_t cli_handler_motor_on(
    char *pcWriteBuffer,
    size_t xWriteBufferLen,
    const char *pcCommandString)
{
    motor_message_t message = MOTOR_ON;

    (void)pcCommandString;
    (void)xWriteBufferLen;

    // Send MOTOR_ON message to the motor task
    xQueueSendToBack(q_motor, &message, portMAX_DELAY);

    // Clear the response buffer and send confirmation message
    memset(pcWriteBuffer, 0, xWriteBufferLen);
    sprintf(pcWriteBuffer, "Motor turned ON (manual mode)\r\n");

    return pdFALSE;
}

static BaseType_t cli_handler_motor_off(
    char *pcWriteBuffer,
    size_t xWriteBufferLen,
    const char *pcCommandString)
{
    motor_message_t message = MOTOR_OFF;

    (void)pcCommandString;
    (void)xWriteBufferLen;

    // Send MOTOR_OFF message to the motor task
    xQueueSendToBack(q_motor, &message, portMAX_DELAY);

    // Clear the response buffer and send confirmation message
    memset(pcWriteBuffer, 0, xWriteBufferLen);
    sprintf(pcWriteBuffer, "Motor turned OFF (manual mode)\r\n");

    return pdFALSE;
}

static BaseType_t cli_handler_motor_response(
    char *pcWriteBuffer,
    size_t xWriteBufferLen,
    const char *pcCommandString)
{
    motor_message_t message = MOTOR_AUTO_MODE;

    (void)pcCommandString;
    (void)xWriteBufferLen;

    // Send MOTOR_AUTO_MODE message to the motor task
    xQueueSendToBack(q_motor, &message, portMAX_DELAY);

    // Clear the response buffer and send confirmation message
    memset(pcWriteBuffer, 0, xWriteBufferLen);
    sprintf(pcWriteBuffer, "Motor in AUTOMATIC mode (will turn on when distance < 20cm)\r\n");

    return pdFALSE;
}

// This is the main motor task that actually controls the hardware
static void task_dc_motor(void *param)
{
    motor_message_t message;
    motor_message_t current_mode = MOTOR_OFF;  // Start in manual OFF mode (no logging)
    bool motor_running = false;

    (void)param;

    // Main task loop - runs forever
    for (;;)
    {
        // Check if there's a new command (non-blocking check with 2100ms timeout)
        // This aligns with 2-second ultrasonic measurements
        if (xQueueReceive(q_motor, &message, pdMS_TO_TICKS(2100)) == pdTRUE)
        {
            // Handle the command
            switch (message)
            {
                case MOTOR_ON:
                    // Manual mode: turn motor on at current speed
                    current_mode = MOTOR_ON;
                    cyhal_gpio_write(MOTOR_IN2, true);   // Set P5.4 HIGH (direction)
                    if (pwm_initialized)
                    {
                        // Use PWM for speed control
                        cyhal_pwm_set_duty_cycle(&motor_pwm, (float)current_speed, 10000);
                    }
                    else
                    {
                        cyhal_gpio_write(MOTOR_IN1, true);  // GPIO fallback: full speed
                    }
                    motor_running = true;
                    ultrasonic_set_logging(false);  // Disable continuous logging in manual mode
                    break;

                case MOTOR_OFF:
                    // Manual mode: turn motor off
                    current_mode = MOTOR_OFF;
                    cyhal_gpio_write(MOTOR_IN2, false);  // Set P5.4 LOW
                    if (pwm_initialized)
                    {
                        cyhal_pwm_set_duty_cycle(&motor_pwm, 0.0f, 10000);  // PWM to 0%
                    }
                    else
                    {
                        cyhal_gpio_write(MOTOR_IN1, false);  // GPIO fallback
                    }
                    motor_running = false;
                    ultrasonic_set_logging(false);  // Disable continuous logging in manual mode
                    break;

                case MOTOR_AUTO_MODE:
                    // Switch to automatic mode
                    current_mode = MOTOR_AUTO_MODE;
                    ultrasonic_set_logging(true);  // Enable continuous logging in auto mode
                    break;

                case MOTOR_SET_SPEED:
                    // Speed is set directly via motor_set_speed() function
                    // If motor is running, update PWM immediately
                    if (motor_running && pwm_initialized)
                    {
                        cyhal_pwm_set_duty_cycle(&motor_pwm, (float)current_speed, 10000);
                    }
                    break;

                case MOTOR_START:
                case MOTOR_STOP:
                case MOTOR_REVERSE:
                    // Legacy commands (can be extended if needed)
                    break;
            }
        }

        // If in automatic mode, control motor based on distance
        if (current_mode == MOTOR_AUTO_MODE)
        {
            // Check ultrasonic distance sensor
            float distance = ultrasonic_get_distance();
            bool is_close = (distance >= 0 && distance < 20.0f);

            // Motor control logic: Automatically run motor if distance < 20cm
            if (is_close)
            {
                // Start motor forward (automatic control based on distance)
                if (!motor_running)
                {
                    cyhal_gpio_write(MOTOR_IN2, true);   // Set P5.4 HIGH
                    if (pwm_initialized)
                    {
                        cyhal_pwm_set_duty_cycle(&motor_pwm, (float)current_speed, 10000);
                    }
                    else
                    {
                        cyhal_gpio_write(MOTOR_IN1, true);
                    }
                    motor_running = true;
                }
            }
            else
            {
                // Stop motor (distance >= 20cm)
                if (motor_running)
                {
                    cyhal_gpio_write(MOTOR_IN2, false);  // Set P5.4 LOW
                    if (pwm_initialized)
                    {
                        cyhal_pwm_set_duty_cycle(&motor_pwm, 0.0f, 10000);
                    }
                    else
                    {
                        cyhal_gpio_write(MOTOR_IN1, false);
                    }
                    motor_running = false;
                }
            }
        }
    }
}

/******************************************************************************/
/* Public Function Definitions                                                */
/******************************************************************************/

void task_dc_motor_init(void)
{
    cy_rslt_t rslt;
    
    task_print_info("Motor init starting...");
    
    // Create the queue for motor commands
    q_motor = xQueueCreate(1, sizeof(motor_message_t));
    
    // Initialize MOTOR_IN2 (P5.4) as GPIO for direction control
    rslt = cyhal_gpio_init(MOTOR_IN2, CYHAL_GPIO_DIR_OUTPUT, CYHAL_GPIO_DRIVE_STRONG, false);
    CY_ASSERT(CY_RSLT_SUCCESS == rslt);
    
    // Initialize MOTOR_IN1 (P5.5) as PWM for speed control
    // PWM frequency of 10kHz is typical for DC motor control
    rslt = cyhal_pwm_init(&motor_pwm, MOTOR_IN1, NULL);
    if (rslt == CY_RSLT_SUCCESS)
    {
        pwm_initialized = true;
        // Set initial duty cycle to 0% (motor off)
        cyhal_pwm_set_duty_cycle(&motor_pwm, 0.0f, 10000);
        cyhal_pwm_start(&motor_pwm);
        task_print_info("Motor PWM initialized on P5.5");
    }
    else
    {
        // Fallback to GPIO if PWM fails
        pwm_initialized = false;
        rslt = cyhal_gpio_init(MOTOR_IN1, CYHAL_GPIO_DIR_OUTPUT, CYHAL_GPIO_DRIVE_STRONG, false);
        CY_ASSERT(CY_RSLT_SUCCESS == rslt);
        task_print_info("Motor PWM failed, using GPIO fallback");
    }
    
    // Register the CLI commands
    FreeRTOS_CLIRegisterCommand(&xMotorStart);
    FreeRTOS_CLIRegisterCommand(&xMotorStop);
    FreeRTOS_CLIRegisterCommand(&xMotorReverse);
    FreeRTOS_CLIRegisterCommand(&xMotorOn);
    FreeRTOS_CLIRegisterCommand(&xMotorOff);
    FreeRTOS_CLIRegisterCommand(&xMotorResponse);
    
    // Create the motor control task
    xTaskCreate(
        task_dc_motor,
        "Motor Task",
        configMINIMAL_STACK_SIZE,
        NULL,
        configMAX_PRIORITIES - 6,
        NULL
    );
    
    task_print_info("Motor init complete");
}

/******************************************************************************/
/* Helper Functions for Direct Motor Control                                  */
/******************************************************************************/

void motor_start(void)
{
    // Directly control hardware for immediate effect
    cyhal_gpio_write(MOTOR_IN2, true);  // Direction pin HIGH
    
    if (pwm_initialized)
    {
        cyhal_pwm_set_duty_cycle(&motor_pwm, (float)current_speed, 10000);
    }
    else
    {
        cyhal_gpio_write(MOTOR_IN1, true);
    }
    
    // Also notify task
    motor_message_t message = MOTOR_ON;
    if (q_motor != NULL)
    {
        xQueueSendToBack(q_motor, &message, 0);
    }
}

void motor_stop(void)
{
    // Directly control hardware for immediate effect
    cyhal_gpio_write(MOTOR_IN2, false);  // Direction pin LOW
    if (pwm_initialized)
    {
        cyhal_pwm_set_duty_cycle(&motor_pwm, 0.0f, 10000);
    }
    else
    {
        cyhal_gpio_write(MOTOR_IN1, false);
    }
    
    // Also notify task
    motor_message_t message = MOTOR_OFF;
    if (q_motor != NULL)
    {
        xQueueSendToBack(q_motor, &message, 0);
    }
}

void motor_set_speed(uint8_t duty_percent)
{
    // Clamp duty cycle to 0-100%
    if (duty_percent > 100)
    {
        duty_percent = 100;
    }
    current_speed = duty_percent;
    
    // Directly control hardware
    cyhal_gpio_write(MOTOR_IN2, true);  // Ensure direction is set
    
    if (pwm_initialized)
    {
        cyhal_pwm_set_duty_cycle(&motor_pwm, (float)duty_percent, 10000);
    }
    else
    {
        cyhal_gpio_write(MOTOR_IN1, duty_percent > 50);
    }
}