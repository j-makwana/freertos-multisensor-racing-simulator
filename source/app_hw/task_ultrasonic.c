#include "task_ultrasonic.h"
#include "cy_pdl.h"

/******************************************************************************/
/* Function Declarations                                                      */
/******************************************************************************/
static void task_ultrasonic(void *param);
static float ultrasonic_measure_distance(void);
static BaseType_t cli_handler_ultrasonic_read(char *pcWriteBuffer, size_t xWriteBufferLen, const char *pcCommandString);
static BaseType_t cli_handler_ultrasonic_test(char *pcWriteBuffer, size_t xWriteBufferLen, const char *pcCommandString);
static BaseType_t cli_handler_distance(char *pcWriteBuffer, size_t xWriteBufferLen, const char *pcCommandString);
static void ultrasonic_delay_us(uint32_t us);
static uint32_t ultrasonic_get_us_tick(void);

/******************************************************************************/
/* Global Variables                                                           */
/******************************************************************************/
// Pin definitions for ultrasonic sensor
#define ULTRASONIC_TRIG_PIN    P10_3    // Trigger output
#define ULTRASONIC_ECHO_PIN    P10_2    // Echo input

// Distance threshold in cm
#define DISTANCE_THRESHOLD_CM  20.0f

// Shared distance variable (protected by mutex)
static float g_current_distance = -1.0f;
static SemaphoreHandle_t distance_mutex;

// Flag to control logging (only log in auto mode)
static bool g_enable_logging = false;

/******************************************************************************/
/* CLI Command Definitions                                                    */
/******************************************************************************/
static const CLI_Command_Definition_t xUltrasonicRead =
    {
        "ultrasonic_read",                        /* command text */
        "\r\nultrasonic_read\r\n Reads and displays current distance from ultrasonic sensor\r\n", /* command help text */
        cli_handler_ultrasonic_read,              /* The function to run. */
        0                                         /* The user can enter 0 parameters */
};

static const CLI_Command_Definition_t xUltrasonicTest =
    {
        "ultrasonic_test",                        /* command text */
        "\r\nultrasonic_test\r\n Tests ultrasonic sensor pins (TRIG and ECHO)\r\n", /* command help text */
        cli_handler_ultrasonic_test,              /* The function to run. */
        0                                         /* The user can enter 0 parameters */
};

static const CLI_Command_Definition_t xDistance =
    {
        "distance",                               /* command text */
        "\r\ndistance\r\n Displays the current distance from ultrasonic sensor\r\n", /* command help text */
        cli_handler_distance,                     /* The function to run. */
        0                                         /* The user can enter 0 parameters */
};

/******************************************************************************/
/* Static Function Definitions                                                */
/******************************************************************************/

/**
 * @brief Delay for specified microseconds (simple busy wait)
 * @param us Microseconds to delay
 */
static void ultrasonic_delay_us(uint32_t us)
{
    // Assuming 100MHz CPU clock, 100 cycles per microsecond
    // Adjust this value based on actual CPU frequency
    uint32_t cycles = us * 100;

    // Simple delay loop (approximately 1 cycle per iteration)
    for (volatile uint32_t i = 0; i < cycles / 4; i++)
    {
        __NOP();
    }
}

/**
 * @brief Get current microsecond tick count using SysTick
 * @return Current microsecond count
 */
static uint32_t ultrasonic_get_us_tick(void)
{
    // Use FreeRTOS tick count and SysTick for microsecond resolution
    // This provides a simple microsecond counter
    static uint32_t last_tick = 0;
    static uint32_t us_count = 0;

    uint32_t current_tick = xTaskGetTickCount();

    if (current_tick != last_tick)
    {
        us_count += (current_tick - last_tick) * 1000; // 1ms per tick
        last_tick = current_tick;
    }

    return us_count;
}

/**
 * @brief Measure distance using HC-SR04 ultrasonic sensor
 * @return Distance in centimeters, or -1.0 if measurement failed
 */
static float ultrasonic_measure_distance(void)
{
    uint32_t pulse_width_counter = 0;
    uint32_t timeout_counter = 0;
    const uint32_t TIMEOUT_COUNT = 100000; // Increased timeout

    // Send 10us trigger pulse
    cyhal_gpio_write(ULTRASONIC_TRIG_PIN, false);
    cyhal_system_delay_us(5);
    cyhal_gpio_write(ULTRASONIC_TRIG_PIN, true);
    cyhal_system_delay_us(10);
    cyhal_gpio_write(ULTRASONIC_TRIG_PIN, false);

    // Wait for echo pin to go HIGH (start of pulse)
    timeout_counter = 0;
    while (cyhal_gpio_read(ULTRASONIC_ECHO_PIN) == false)
    {
        timeout_counter++;
        if (timeout_counter > TIMEOUT_COUNT)
        {
            // Debug: Echo never went HIGH
            task_print_info("DEBUG: Echo timeout - never went HIGH");
            return -1.0f; // Timeout waiting for echo start
        }
    }

    // Measure pulse width by counting while echo is HIGH
    pulse_width_counter = 0;
    while (cyhal_gpio_read(ULTRASONIC_ECHO_PIN) == true)
    {
        pulse_width_counter++;

        if (pulse_width_counter > TIMEOUT_COUNT)
        {
            // Debug: Echo stuck HIGH
            char msg[80];
            sprintf(msg, "DEBUG: Echo stuck HIGH, counter=%lu", pulse_width_counter);
            task_print_info(msg);
            return -1.0f; // Timeout - pulse too long
        }
    }

    // Convert counter to distance in cm
    // HC-SR04: distance_cm = pulse_width_us / 58
    // Calibration: Adjust the divisor to match actual measurements
    // Higher divisor = shorter distance reading
    // Lower divisor = longer distance reading
    float distance_cm = (float)pulse_width_counter / 290.0f;  // Calibration factor

    return distance_cm;
}

/**
 * @brief Main ultrasonic sensor task - continuously polls distance
 */
static void task_ultrasonic(void *param)
{
    float measured_distance;

    (void)param;

    task_print_info("Ultrasonic task started - measuring every 2 seconds, threshold=20cm");

    // Main task loop - runs forever
    for (;;)
    {
        // Measure distance
        measured_distance = ultrasonic_measure_distance();

        // Update shared distance variable (thread-safe)
        if (xSemaphoreTake(distance_mutex, portMAX_DELAY) == pdTRUE)
        {
            g_current_distance = measured_distance;
            xSemaphoreGive(distance_mutex);
        }

        // Log distance and motor status (only if logging enabled - i.e., in auto mode)
        if (g_enable_logging && measured_distance >= 0)
        {
            uint32_t distance_cm_x100 = (uint32_t)(measured_distance * 100.0f);
            bool motor_should_run = (measured_distance < DISTANCE_THRESHOLD_CM);

            char log_msg[80];
            sprintf(log_msg, "Dist: %lu.%02lu cm, Motor: %s",
                    distance_cm_x100 / 100,
                    distance_cm_x100 % 100,
                    motor_should_run ? "ON" : "OFF");
            task_print_info(log_msg);
        }

        // Delay between measurements (2000ms = 2 seconds = 0.5 Hz sampling rate)
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}

/**
 * @brief CLI handler for ultrasonic_test command - tests pins directly
 */
static BaseType_t cli_handler_ultrasonic_test(
    char *pcWriteBuffer,
    size_t xWriteBufferLen,
    const char *pcCommandString)
{
    (void)pcCommandString;
    (void)xWriteBufferLen;

    memset(pcWriteBuffer, 0, xWriteBufferLen);

    // Read initial echo state
    bool echo_initial = cyhal_gpio_read(ULTRASONIC_ECHO_PIN);

    // Send trigger pulse and check echo response
    cyhal_gpio_write(ULTRASONIC_TRIG_PIN, false);
    cyhal_system_delay_us(10);
    cyhal_gpio_write(ULTRASONIC_TRIG_PIN, true);
    cyhal_system_delay_us(10);
    cyhal_gpio_write(ULTRASONIC_TRIG_PIN, false);

    // Wait a bit and check if echo went HIGH
    cyhal_system_delay_us(100);
    bool echo_after_trigger = cyhal_gpio_read(ULTRASONIC_ECHO_PIN);

    // Wait for echo to return LOW
    cyhal_system_delay_us(50000);  // 50ms delay
    bool echo_final = cyhal_gpio_read(ULTRASONIC_ECHO_PIN);

    sprintf(pcWriteBuffer,
            "Pin Test:\r\n"
            "  TRIG pin: P9.5\r\n"
            "  ECHO pin: P9.4\r\n"
            "  ECHO initial state: %s\r\n"
            "  ECHO after trigger: %s\r\n"
            "  ECHO final state: %s\r\n"
            "Expected: initial=LOW, after=HIGH, final=LOW\r\n",
            echo_initial ? "HIGH" : "LOW",
            echo_after_trigger ? "HIGH" : "LOW",
            echo_final ? "HIGH" : "LOW");

    return pdFALSE;
}

/**
 * @brief CLI handler for ultrasonic_read command
 */
static BaseType_t cli_handler_ultrasonic_read(
    char *pcWriteBuffer,
    size_t xWriteBufferLen,
    const char *pcCommandString)
{
    float distance;

    (void)pcCommandString;
    (void)xWriteBufferLen;

    // Get current distance (thread-safe)
    if (xSemaphoreTake(distance_mutex, portMAX_DELAY) == pdTRUE)
    {
        distance = g_current_distance;
        xSemaphoreGive(distance_mutex);
    }
    else
    {
        memset(pcWriteBuffer, 0, xWriteBufferLen);
        sprintf(pcWriteBuffer, "Error: Could not read distance\r\n");
        return pdFALSE;
    }

    // Format response
    memset(pcWriteBuffer, 0, xWriteBufferLen);

    if (distance < 0)
    {
        sprintf(pcWriteBuffer, "Ultrasonic: Measurement failed (out of range or timeout)\r\n");
    }
    else
    {
        // Use integer math for display
        uint32_t distance_cm_x100 = (uint32_t)(distance * 100.0f);
        sprintf(pcWriteBuffer, "Ultrasonic: Distance = %lu.%02lu cm %s\r\n",
                distance_cm_x100 / 100,
                distance_cm_x100 % 100,
                (distance < DISTANCE_THRESHOLD_CM) ? "[<20cm - Motor ON]" : "[>=20cm - Motor OFF]");
    }

    return pdFALSE;
}

/**
 * @brief CLI handler for distance command (simpler version of ultrasonic_read)
 */
static BaseType_t cli_handler_distance(
    char *pcWriteBuffer,
    size_t xWriteBufferLen,
    const char *pcCommandString)
{
    float distance;

    (void)pcCommandString;
    (void)xWriteBufferLen;

    // Get current distance (thread-safe)
    if (xSemaphoreTake(distance_mutex, portMAX_DELAY) == pdTRUE)
    {
        distance = g_current_distance;
        xSemaphoreGive(distance_mutex);
    }
    else
    {
        memset(pcWriteBuffer, 0, xWriteBufferLen);
        sprintf(pcWriteBuffer, "Error: Could not read distance\r\n");
        return pdFALSE;
    }

    // Format response
    memset(pcWriteBuffer, 0, xWriteBufferLen);

    if (distance < 0)
    {
        sprintf(pcWriteBuffer, "Distance: Measurement failed\r\n");
    }
    else
    {
        // Use integer math for display
        uint32_t distance_cm_x100 = (uint32_t)(distance * 100.0f);
        sprintf(pcWriteBuffer, "Distance: %lu.%02lu cm\r\n",
                distance_cm_x100 / 100,
                distance_cm_x100 % 100);
    }

    return pdFALSE;
}

/******************************************************************************/
/* Public Function Definitions                                                */
/******************************************************************************/

/**
 * @brief Get current distance reading
 * @return Distance in cm, or -1.0 if measurement failed
 */
float ultrasonic_get_distance(void)
{
    float distance = -1.0f;

    if (xSemaphoreTake(distance_mutex, pdMS_TO_TICKS(100)) == pdTRUE)
    {
        distance = g_current_distance;
        xSemaphoreGive(distance_mutex);
    }

    return distance;
}

/**
 * @brief Check if distance is less than threshold (1cm)
 * @return true if distance < 1cm, false otherwise
 */
bool ultrasonic_is_close(void)
{
    float distance = ultrasonic_get_distance();

    // If measurement failed, assume not close (safety default)
    if (distance < 0)
    {
        return false;
    }

    return (distance < DISTANCE_THRESHOLD_CM);
}

/**
 * @brief Enable or disable continuous logging
 * @param enable true to enable logging, false to disable
 */
void ultrasonic_set_logging(bool enable)
{
    g_enable_logging = enable;
}

/**
 * @brief Initialize ultrasonic sensor system
 */
void task_ultrasonic_init(void)
{
    cy_rslt_t rslt;

    task_print_info("Ultrasonic init starting...");

    // Create mutex for protecting distance variable
    distance_mutex = xSemaphoreCreateMutex();

    // Initialize TRIG pin as output (starts LOW)
    rslt = cyhal_gpio_init(ULTRASONIC_TRIG_PIN, CYHAL_GPIO_DIR_OUTPUT, CYHAL_GPIO_DRIVE_STRONG, false);
    CY_ASSERT(CY_RSLT_SUCCESS == rslt);

    // Initialize ECHO pin as input (no pull resistor - external voltage divider provides this)
    rslt = cyhal_gpio_init(ULTRASONIC_ECHO_PIN, CYHAL_GPIO_DIR_INPUT, CYHAL_GPIO_DRIVE_NONE, false);
    CY_ASSERT(CY_RSLT_SUCCESS == rslt);

    // Register CLI commands
    FreeRTOS_CLIRegisterCommand(&xUltrasonicRead);
    FreeRTOS_CLIRegisterCommand(&xUltrasonicTest);
    FreeRTOS_CLIRegisterCommand(&xDistance);

    // Create the ultrasonic polling task
    xTaskCreate(
        task_ultrasonic,
        "Ultrasonic Task",
        configMINIMAL_STACK_SIZE * 2,  // Slightly larger stack for floating point
        NULL,
        configMAX_PRIORITIES - 5,       // Higher priority than motor task
        NULL
    );

    task_print_info("Ultrasonic init complete - TRIG=P9.5, ECHO=P9.4");
}
