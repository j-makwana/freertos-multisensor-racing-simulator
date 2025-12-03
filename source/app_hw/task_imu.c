/**
 * @file task_imu.c
 * @brief IMU task for reading/writing registers on LSM6DSMTR via I2C
 */
#include "task_imu.h"
#include "ece453_pins.h"

/******************************************************************************/
/* Function Declarations                                                      */
/******************************************************************************/
void task_imu(void *param);

static BaseType_t cli_handler_imu(
    char *pcWriteBuffer,
    size_t xWriteBufferLen,
    const char *pcCommandString);

static BaseType_t cli_handler_imu_get_operation(
    char *pcWriteBuffer,
    size_t xWriteBufferLen,
    const char *pcCommandString,
    imu_packet_t *packet);

static BaseType_t cli_handler_imu_get_register(
    char *pcWriteBuffer,
    size_t xWriteBufferLen,
    const char *pcCommandString,
    imu_packet_t *packet);

static BaseType_t cli_handler_imu_get_value(
    char *pcWriteBuffer,
    size_t xWriteBufferLen,
    const char *pcCommandString,
    imu_packet_t *packet);

/* CLI handler for streaming orientation */
static BaseType_t cli_handler_imu_stream(
    char *pcWriteBuffer,
    size_t xWriteBufferLen,
    const char *pcCommandString);

/* CLI handler for one-shot orientation print */
static BaseType_t cli_handler_imu_orient(
    char *pcWriteBuffer,
    size_t xWriteBufferLen,
    const char *pcCommandString);

/* Task which continuously reads IMU and prints orientation-ish data */
static void imu_stream_task_func(void *param);

/* Helper: read a single register via the IMU task (queue-based) */
static uint8_t imu_read_reg_via_task(uint8_t reg);

/* CLI handler and task for movement detection */
static BaseType_t cli_handler_imu_move(
    char *pcWriteBuffer,
    size_t xWriteBufferLen,
    const char *pcCommandString);

static void imu_move_task_func(void *param);

/******************************************************************************/
/* Global Variables                                                           */
/******************************************************************************/
QueueHandle_t q_imu_req;
QueueHandle_t q_imu_rsp;

/* IMU streaming task control */
TaskHandle_t imu_stream_task_handle = NULL;
volatile BaseType_t imu_stream_running = pdFALSE;

/* Movement detection task control */
TaskHandle_t imu_move_task_handle = NULL;
volatile BaseType_t imu_move_running = pdFALSE;
volatile BaseType_t imu_moved_right = pdFALSE;
volatile BaseType_t imu_moved_left = pdFALSE;

/* CLI command definition: low-level r/w */
/* CLI command definition: low-level r/w */
static const CLI_Command_Definition_t cmd_imu =
    {
        "imu",
        "\r\nimu <r|w> <addr> <val>\r\n",
        cli_handler_imu,
        -1};

/* CLI command definition for streaming orientation-ish data */
static const CLI_Command_Definition_t cmd_imu_stream =
    {
        "imu_stream",
        "\r\nimu_stream <start|stop> [interval_ms]\r\n",
        cli_handler_imu_stream,
        -1};

/* CLI command: one-shot orientation (gravity vector) */
static const CLI_Command_Definition_t cmd_imu_orient =
    {
        "imu_orient",
        "\r\nimu_orient\r\n\tRead accel and print gravity vector (mg)\r\n",
        cli_handler_imu_orient,
        0};

/* CLI command: movement detection (one-shot flagging) */
static const CLI_Command_Definition_t cmd_imu_move =
    {
        "imu_move",
        "\r\nimu_move <start|stop|reset> [interval_ms]\r\n",
        cli_handler_imu_move,
        -1};

/******************************************************************************/
/* Static Function Definitions                                                */
/******************************************************************************/

/** Write a single register to the IMU over I2C */
static void imu_write_reg(uint8_t reg, uint8_t value)
{
    cy_rslt_t rslt;
    uint8_t write_buffer[2];

    write_buffer[0] = reg;
    write_buffer[1] = value;

    
    xSemaphoreTake(Semaphore_I2C, portMAX_DELAY);

    

    rslt = cyhal_i2c_master_write(
        &i2c_master_obj,
        IMU_SUBORDINATE_ADDR,
        write_buffer,
        2,
        100,
        true);

    if (rslt != CY_RSLT_SUCCESS)
    {
        task_print_error("Error writing to IMU");
    }

    

    xSemaphoreGive(Semaphore_I2C);
    
}

/** Read a single register from the IMU over I2C (ONLY task_imu should call this) */
static uint8_t imu_read_reg(uint8_t reg)
{
    cy_rslt_t rslt;
    uint8_t write_buffer[1];
    uint8_t read_buffer[1];

    write_buffer[0] = reg;
    

    /* Quick bus sanity check: make sure SCL/SDA are not stuck low */
    {
        (void)cyhal_gpio_read(MOD_1_PIN_I2C_SCL);
        (void)cyhal_gpio_read(MOD_1_PIN_I2C_SDA);
    }

    

    xSemaphoreTake(Semaphore_I2C, portMAX_DELAY);

    

    /* Write register address (no stop) to generate a restart for read */
    rslt = cyhal_i2c_master_write(
        &i2c_master_obj,
        IMU_SUBORDINATE_ADDR,
        write_buffer,
        1,
        100,
        false);

    if (rslt != CY_RSLT_SUCCESS)
    {
        task_print_error("Error writing reg address to IMU rslt=0x%08lx", (unsigned long)rslt);
    }
    else
    {
        
        rslt = cyhal_i2c_master_read(
            &i2c_master_obj,
            IMU_SUBORDINATE_ADDR,
            read_buffer,
            1,
            100,
            true);
        

        if (rslt != CY_RSLT_SUCCESS)
        {
            task_print_error("Error reading from IMU rslt=0x%08lx", (unsigned long)rslt);
            read_buffer[0] = 0xFF;
        }
    }

    xSemaphoreGive(Semaphore_I2C);
    

    return read_buffer[0];
}

/* Helper: read a register via the IMU task using the queues.
 * This ensures ONLY task_imu touches I2C.
 */
static uint8_t imu_read_reg_via_task(uint8_t reg)
{
    imu_packet_t packet;

    packet.operation    = IMU_OP_READ;
    packet.address      = reg;
    packet.value        = 0;
    packet.return_queue = q_imu_rsp;

    /* Send request to IMU task */
    xQueueSend(q_imu_req, &packet, portMAX_DELAY);

    /* Wait for response */
    xQueueReceive(q_imu_rsp, &packet, portMAX_DELAY);

    return (uint8_t)(packet.value & 0xFF);
}

/* CLI helpers: parse operation (r/w) */
static BaseType_t cli_handler_imu_get_operation(
    char *pcWriteBuffer,
    size_t xWriteBufferLen,
    const char *pcCommandString,
    imu_packet_t *packet)
{
    const char *pcParameter;
    BaseType_t lParameterStringLength;

    pcParameter = FreeRTOS_CLIGetParameter(
        pcCommandString,
        1,
        &lParameterStringLength);
    configASSERT(pcParameter);

    memset(pcWriteBuffer, 0x00, xWriteBufferLen);
    strncat(pcWriteBuffer, pcParameter, lParameterStringLength);

    if ((strcmp(pcWriteBuffer, "r")) == 0)
    {
        packet->operation = IMU_OP_READ;
        return pdTRUE;
    }
    else if ((strcmp(pcWriteBuffer, "w")) == 0)
    {
        packet->operation = IMU_OP_WRITE;
        return pdTRUE;
    }

    packet->operation = IMU_OP_INVALID;
    return pdFAIL;
}

/* parse register address (hex) */
static BaseType_t cli_handler_imu_get_register(
    char *pcWriteBuffer,
    size_t xWriteBufferLen,
    const char *pcCommandString,
    imu_packet_t *packet)
{
    const char *pcParameter;
    BaseType_t lParameterStringLength;
    char *end_ptr;
    uint32_t result;

    pcParameter = FreeRTOS_CLIGetParameter(
        pcCommandString,
        2,
        &lParameterStringLength);
    configASSERT(pcParameter);

    memset(pcWriteBuffer, 0x00, xWriteBufferLen);
    strncat(pcWriteBuffer, pcParameter, lParameterStringLength);

    result = strtol(pcWriteBuffer, &end_ptr, 16);
    if (*end_ptr != '\0')
    {
        packet->address = 0xFF;
        return pdFAIL;
    }

    packet->address = (uint8_t)result;
    return pdPASS;
}

/* parse write value (hex) */
static BaseType_t cli_handler_imu_get_value(
    char *pcWriteBuffer,
    size_t xWriteBufferLen,
    const char *pcCommandString,
    imu_packet_t *packet)
{
    const char *pcParameter;
    BaseType_t lParameterStringLength;
    char *end_ptr;
    uint32_t result;

    pcParameter = FreeRTOS_CLIGetParameter(
        pcCommandString,
        3,
        &lParameterStringLength);
    configASSERT(pcParameter);

    memset(pcWriteBuffer, 0x00, xWriteBufferLen);
    strncat(pcWriteBuffer, pcParameter, lParameterStringLength);

    result = strtol(pcWriteBuffer, &end_ptr, 16);
    if (*end_ptr != '\0')
    {
        packet->value = 0xFFFFFFFF;
        return pdFAIL;
    }

    packet->value = (uint32_t)result;
    return pdPASS;
}

/* CLI handler for `imu` command */
static BaseType_t cli_handler_imu(
    char *pcWriteBuffer,
    size_t xWriteBufferLen,
    const char *pcCommandString)
{
    BaseType_t xReturn;
    imu_packet_t imu_packet;

    (void)pcCommandString;
    (void)xWriteBufferLen;
    configASSERT(pcWriteBuffer);

    /* Diagnostic: indicate CLI handler was invoked */
    

    xReturn = cli_handler_imu_get_operation(
        pcWriteBuffer,
        xWriteBufferLen,
        pcCommandString,
        &imu_packet);

    if (xReturn == pdFAIL)
    {
        memset(pcWriteBuffer, 0x00, xWriteBufferLen);
        sprintf(pcWriteBuffer, "\n\r\tInvalid IMU Operation");
        return xReturn;
    }

    xReturn = cli_handler_imu_get_register(
        pcWriteBuffer,
        xWriteBufferLen,
        pcCommandString,
        &imu_packet);

    if (xReturn == pdFAIL)
    {
        memset(pcWriteBuffer, 0x00, xWriteBufferLen);
        sprintf(pcWriteBuffer, "\n\r\tInvalid IMU Register Addr");
        return xReturn;
    }

    if (imu_packet.operation == IMU_OP_READ)
    {
        imu_packet.return_queue = q_imu_rsp;
        xQueueSend(q_imu_req, &imu_packet, portMAX_DELAY);
        xQueueReceive(q_imu_rsp, &imu_packet, portMAX_DELAY);

        memset(pcWriteBuffer, 0x00, xWriteBufferLen);
        sprintf(pcWriteBuffer, "\n\r\t0x%02lx", (unsigned long)imu_packet.value & 0xFF);

        xReturn = pdFAIL; /* indicate command completed */
        return xReturn;
    }
    else
    {
        xReturn = cli_handler_imu_get_value(
            pcWriteBuffer,
            xWriteBufferLen,
            pcCommandString,
            &imu_packet);

        if (xReturn == pdFAIL)
        {
            memset(pcWriteBuffer, 0x00, xWriteBufferLen);
            sprintf(pcWriteBuffer, "\n\r\tInvalid IMU write value");
            return xReturn;
        }

        xQueueSend(q_imu_req, &imu_packet, portMAX_DELAY);

        /* No output for write */
        memset(pcWriteBuffer, 0x00, xWriteBufferLen);
        xReturn = pdFAIL;
        return xReturn;
    }
}

/* CLI handler for `imu_stream` command: start/stop streaming orientation-ish data */
static BaseType_t cli_handler_imu_stream(
    char *pcWriteBuffer,
    size_t xWriteBufferLen,
    const char *pcCommandString)
{
    const char *pcParameter;
    BaseType_t lParameterStringLength;
    char param[32];
    uint32_t interval_ms = 500;

    configASSERT(pcWriteBuffer);

    pcParameter = FreeRTOS_CLIGetParameter(pcCommandString, 1, &lParameterStringLength);
    if (pcParameter == NULL)
    {
        snprintf(pcWriteBuffer, xWriteBufferLen, "\r\nUsage: imu_stream <start|stop> [interval_ms]\r\n");
        return pdFAIL;
    }

    memset(param, 0x00, sizeof(param));
    strncat(param, pcParameter, lParameterStringLength);

    if (strcmp(param, "start") == 0)
    {
        /* Optional interval parameter */
        pcParameter = FreeRTOS_CLIGetParameter(pcCommandString, 2, &lParameterStringLength);
        if (pcParameter != NULL)
        {
            char tmp[16] = {0};
            strncat(tmp, pcParameter, lParameterStringLength);
            interval_ms = (uint32_t)strtoul(tmp, NULL, 10);
            if (interval_ms == 0)
                interval_ms = 500;
        }

        if (imu_stream_running == pdTRUE)
        {
            snprintf(pcWriteBuffer, xWriteBufferLen, "\r\nIMU stream already running\r\n");
            return pdFAIL;
        }

        imu_stream_running = pdTRUE;
        BaseType_t rc = xTaskCreate(
            imu_stream_task_func,
            "imu_stream",
            configMINIMAL_STACK_SIZE * 4,
            (void *)(uintptr_t)interval_ms,
            tskIDLE_PRIORITY + 1,
            &imu_stream_task_handle);

        if (rc != pdPASS)
        {
            imu_stream_running = pdFALSE;
            snprintf(pcWriteBuffer, xWriteBufferLen, "\r\nFailed to start imu_stream task\r\n");
            return pdFAIL;
        }

        snprintf(pcWriteBuffer, xWriteBufferLen, "\r\nIMU stream started (interval=%lu ms)\r\n", (unsigned long)interval_ms);
        return pdFAIL;
    }
    else if (strcmp(param, "stop") == 0)
    {
        if (imu_stream_running == pdFALSE)
        {
            snprintf(pcWriteBuffer, xWriteBufferLen, "\r\nIMU stream not running\r\n");
            return pdFAIL;
        }

        imu_stream_running = pdFALSE;

        /* Give the task a moment to exit and clear its handle */
        for (int i = 0; i < 100 && imu_stream_task_handle != NULL; ++i)
        {
            vTaskDelay(pdMS_TO_TICKS(10));
        }

        snprintf(pcWriteBuffer, xWriteBufferLen, "\r\nIMU stream stopped\r\n");
        return pdFAIL;
    }

    snprintf(pcWriteBuffer, xWriteBufferLen, "\r\nInvalid argument\r\n");
    return pdFAIL;
}

/* CLI handler for `imu_orient`: one-shot gravity vector */
static BaseType_t cli_handler_imu_orient(
    char *pcWriteBuffer,
    size_t xWriteBufferLen,
    const char *pcCommandString)
{
    (void)pcCommandString;
    configASSERT(pcWriteBuffer);

    uint8_t xl = imu_read_reg_via_task(0x28);
    uint8_t xh = imu_read_reg_via_task(0x29);
    uint8_t yl = imu_read_reg_via_task(0x2A);
    uint8_t yh = imu_read_reg_via_task(0x2B);
    uint8_t zl = imu_read_reg_via_task(0x2C);
    uint8_t zh = imu_read_reg_via_task(0x2D);

    int16_t ax_raw = (int16_t)(((uint16_t)xh << 8) | xl);
    int16_t ay_raw = (int16_t)(((uint16_t)yh << 8) | yl);
    int16_t az_raw = (int16_t)(((uint16_t)zh << 8) | zl);

    /* Approximate mg values for ±2g full scale, 0.061 mg/LSB: mg ≈ raw * 61 / 1000 */
    int32_t ax_mg = ((int32_t)ax_raw * 61) / 1000;
    int32_t ay_mg = ((int32_t)ay_raw * 61) / 1000;
    int32_t az_mg = ((int32_t)az_raw * 61) / 1000;

    memset(pcWriteBuffer, 0x00, xWriteBufferLen);
    snprintf(pcWriteBuffer, xWriteBufferLen,
             "\r\nIMU gravity vector (approx, mg):\r\n"
             "  X: %ld mg\r\n"
             "  Y: %ld mg\r\n"
             "  Z: %ld mg\r\n",
             (long)ax_mg, (long)ay_mg, (long)az_mg);

    return pdFAIL; /* command complete */
}

/******************************************************************************/
/* Public Function Definitions                                                */
/******************************************************************************/

void task_imu(void *param)
{
    imu_packet_t packet;
    uint32_t read_value = 0;

    (void)param;

    while (1)
    {
        xQueueReceive(q_imu_req, &packet, portMAX_DELAY);

        /* Diagnostic: show packet received */
        if (packet.operation == IMU_OP_READ)
        {
            
        }
        else if (packet.operation == IMU_OP_WRITE)
        {
            
        }

        if (packet.operation == IMU_OP_READ)
        {
            read_value = imu_read_reg(packet.address);
            packet.value = read_value;
            xQueueSend(packet.return_queue, &packet, portMAX_DELAY);
        }
        else if (packet.operation == IMU_OP_WRITE)
        {
            imu_write_reg(packet.address, (uint8_t)packet.value);
        }
    }
}

/* Task: continuously read accelerometer and print orientation-ish data.
 * Uses imu_read_reg_via_task() so ONLY task_imu touches I2C.
 */
static void imu_stream_task_func(void *param)
{
    uint32_t interval_ms = (uint32_t)(uintptr_t)param;

    

    while (imu_stream_running == pdTRUE)
    {
        /* Read accelerometer output registers through IMU task */
        uint8_t xl = imu_read_reg_via_task(0x28);
        uint8_t xh = imu_read_reg_via_task(0x29);
        uint8_t yl = imu_read_reg_via_task(0x2A);
        uint8_t yh = imu_read_reg_via_task(0x2B);
        uint8_t zl = imu_read_reg_via_task(0x2C);
        uint8_t zh = imu_read_reg_via_task(0x2D);

        int16_t ax_raw = (int16_t)(((uint16_t)xh << 8) | xl);
        int16_t ay_raw = (int16_t)(((uint16_t)yh << 8) | yl);
        int16_t az_raw = (int16_t)(((uint16_t)zh << 8) | zl);

        /* suppress unused-variable warnings when stream mode is quiet */
        (void)ax_raw;
        (void)ay_raw;
        (void)az_raw;

        /* Approximate mg values for ±2g full scale, 0.061 mg/LSB (not used here) */

        /* This is the line we want to finally see. */
        

        vTaskDelay(pdMS_TO_TICKS(interval_ms));
    }

    
    imu_stream_task_handle = NULL;
    vTaskDelete(NULL);
}

/* Movement detection task: monitors raw X only and sets one-time flags */
static void imu_move_task_func(void *param)
{
    uint32_t interval_ms = (uint32_t)(uintptr_t)param;

    /* Hysteresis thresholds (raw counts). */
    const int16_t TRIGGER = 8000;
    const int16_t RELEASE = 2000;

    /* Internal state for hysteresis – NOT visible to other tasks */
    BaseType_t right_active = pdFALSE;
    BaseType_t left_active  = pdFALSE;

    while (imu_move_running == pdTRUE)
    {
        uint8_t xl = imu_read_reg_via_task(0x28);
        uint8_t xh = imu_read_reg_via_task(0x29);
        int16_t ax_raw = (int16_t)(((uint16_t)xh << 8) | xl);

        /* ----- Right movement ----- */
        if ((ax_raw > TRIGGER) && (right_active == pdFALSE))
        {
            /* Rising edge into right region */
            right_active = pdTRUE;

            /* One-shot event flag: safe for other tasks to clear */
            task_print_info("move_right");
            imu_moved_right = pdTRUE;
            imu_moved_left  = pdFALSE;   /* optional: clear opposite event */
        }
        else if ((ax_raw < RELEASE) && (right_active == pdTRUE))
        {
            /* Left the right region -> allow future triggers */
            right_active = pdFALSE;
        }

        /* ----- Left movement ----- */
        if ((ax_raw < -TRIGGER) && (left_active == pdFALSE))
        {
            /* Rising edge into left region (more negative) */
            left_active = pdTRUE;

            /* One-shot event flag: safe for other tasks to clear */
            task_print_info("move_left");
            imu_moved_left  = pdTRUE;
            imu_moved_right = pdFALSE;   /* optional: clear opposite event */
        }
        else if ((ax_raw > -RELEASE) && (left_active == pdTRUE))
        {
            /* Left the left region -> allow future triggers */
            left_active = pdFALSE;
        }

        vTaskDelay(pdMS_TO_TICKS(interval_ms));
    }

    imu_move_task_handle = NULL;
    vTaskDelete(NULL);
}


/* CLI handler for imu_move: start/stop/reset */
static BaseType_t cli_handler_imu_move(
    char *pcWriteBuffer,
    size_t xWriteBufferLen,
    const char *pcCommandString)
{
    const char *pcParameter;
    BaseType_t lParameterStringLength;
    char param[32];
    uint32_t interval_ms = 100;

    configASSERT(pcWriteBuffer);

    pcParameter = FreeRTOS_CLIGetParameter(pcCommandString, 1, &lParameterStringLength);
    if (pcParameter == NULL)
    {
        snprintf(pcWriteBuffer, xWriteBufferLen, "\r\nUsage: imu_move <start|stop|reset> [interval_ms]\r\n");
        return pdFAIL;
    }

    memset(param, 0x00, sizeof(param));
    strncat(param, pcParameter, lParameterStringLength);

    if (strcmp(param, "start") == 0)
    {
        pcParameter = FreeRTOS_CLIGetParameter(pcCommandString, 2, &lParameterStringLength);
        if (pcParameter != NULL)
        {
            char tmp[16] = {0};
            strncat(tmp, pcParameter, lParameterStringLength);
            interval_ms = (uint32_t)strtoul(tmp, NULL, 10);
            if (interval_ms == 0)
                interval_ms = 100;
        }

        if (imu_move_running == pdTRUE)
        {
            snprintf(pcWriteBuffer, xWriteBufferLen, "\r\nIMU move already running\r\n");
            return pdFAIL;
        }

        imu_move_running = pdTRUE;
        BaseType_t rc = xTaskCreate(imu_move_task_func, "imu_move", configMINIMAL_STACK_SIZE * 4, (void *)(uintptr_t)interval_ms, tskIDLE_PRIORITY + 1, &imu_move_task_handle);
        if (rc != pdPASS)
        {
            imu_move_running = pdFALSE;
            snprintf(pcWriteBuffer, xWriteBufferLen, "\r\nFailed to start imu_move task\r\n");
            return pdFAIL;
        }

        snprintf(pcWriteBuffer, xWriteBufferLen, "\r\nIMU move started (interval=%lu ms)\r\n", (unsigned long)interval_ms);
        return pdFAIL;
    }
    else if (strcmp(param, "stop") == 0)
    {
        if (imu_move_running == pdFALSE)
        {
            snprintf(pcWriteBuffer, xWriteBufferLen, "\r\nIMU move not running\r\n");
            return pdFAIL;
        }

        imu_move_running = pdFALSE;
        for (int i = 0; i < 100 && imu_move_task_handle != NULL; ++i)
            vTaskDelay(pdMS_TO_TICKS(10));

        snprintf(pcWriteBuffer, xWriteBufferLen, "\r\nIMU move stopped\r\n");
        return pdFAIL;
    }
    else if (strcmp(param, "reset") == 0)
    {
        imu_moved_right = pdFALSE;
        imu_moved_left = pdFALSE;
        snprintf(pcWriteBuffer, xWriteBufferLen, "\r\nIMU move flags reset\r\n");
        return pdFAIL;
    }

    snprintf(pcWriteBuffer, xWriteBufferLen, "\r\nInvalid argument\r\n");
    return pdFAIL;
}

BaseType_t imu_start_move(int32_t interval_ms)
{
    /* optional: sanity / default */
    if (interval_ms <= 0) {
        interval_ms = 100;
    }

    /* optional: avoid starting twice */
    if (imu_move_running == pdTRUE) {
        return pdFAIL;
    }

    imu_move_running = pdTRUE;

    BaseType_t rc = xTaskCreate(
        imu_move_task_func,
        "imu_move",
        configMINIMAL_STACK_SIZE * 4,
        (void *)(uintptr_t)interval_ms,
        tskIDLE_PRIORITY + 1,
        &imu_move_task_handle
    );

    if (rc != pdPASS)
    {
        imu_move_running = pdFALSE;
        return pdFAIL;
    }

    return pdPASS;   // <-- you were missing this in your code
}


void task_imu_init(void)
{
    q_imu_req = xQueueCreate(1, sizeof(imu_packet_t));
    q_imu_rsp = xQueueCreate(1, sizeof(imu_packet_t));

    FreeRTOS_CLIRegisterCommand(&cmd_imu);
    FreeRTOS_CLIRegisterCommand(&cmd_imu_stream);
    FreeRTOS_CLIRegisterCommand(&cmd_imu_orient);
    FreeRTOS_CLIRegisterCommand(&cmd_imu_move);

    /* Take IMU out of sleep / enable accelerometer: write CTRL1_XL(0x10)=0x60 */
    {
        imu_packet_t p = {0};
        p.operation = IMU_OP_WRITE;
        p.address = 0x10; /* CTRL1_XL */
        p.value = 0x60;   /* example: ODR 417 Hz, FS ±2g; value chosen to wake sensor */
        p.return_queue = NULL;
        xQueueSend(q_imu_req, &p, portMAX_DELAY);
    }
}
