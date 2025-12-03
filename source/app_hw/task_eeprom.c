/**
 * @file task_eeprom.c
 * @author Joe Krachey (jkrachey@wisc.edu)
 * @brief 
 * @version 0.1
 * @date 2025-09-17
 * 
 * @copyright Copyright (c) 2025
 * 
 */
#include "task_eeprom.h"
#include "main.h"
#include "eeprom.h"

static cyhal_spi_t *eeprom_spi_obj = NULL;
static cyhal_gpio_t eeprom_cs_pin = NC;

static BaseType_t cli_handler_eeprom_read(char *pcWriteBuffer, size_t xWriteBufferLen, const char *pcCommandString);
static BaseType_t cli_handler_eeprom_write(char *pcWriteBuffer, size_t xWriteBufferLen, const char *pcCommandString);

// CLI command definitions
static const CLI_Command_Definition_t xEepromRead = {
    "eeprom_read",
    "\r\neeprom_read <4-digit hex addr>\r\n",
    cli_handler_eeprom_read,
    1
};

static const CLI_Command_Definition_t xEepromWrite = {
    "eeprom_write", 
    "\r\neeprom_write <4-digit hex addr> <2-digit hex value>\r\n",
    cli_handler_eeprom_write,
    2
};
QueueHandle_t Queue_EEPROM_Requests;
QueueHandle_t q_eeprom_response;

// CLI handler for eeprom_read
// CLI handler for eeprom_read
static BaseType_t cli_handler_eeprom_read(char *pcWriteBuffer, size_t xWriteBufferLen, const char *pcCommandString) {
    const char *pcParameter;
    BaseType_t xParameterStringLength;
    uint16_t address;
    
    pcParameter = FreeRTOS_CLIGetParameter(pcCommandString, 1, &xParameterStringLength);
    
    if (xParameterStringLength != 4 || !pcParameter) {
        snprintf(pcWriteBuffer, xWriteBufferLen, "Error: Address must be exactly 4 hex digits\r\n");
        return pdFALSE;
    }
    
    for (int i = 0; i < 4; i++) {
        if (!isxdigit(pcParameter[i])) {
            snprintf(pcWriteBuffer, xWriteBufferLen, "Error: Address must be hex digits (0-9, A-F)\r\n");
            return pdFALSE;
        }
    }
    
    address = (uint16_t)strtoul(pcParameter, NULL, 16);
    

    // Real EEPROM operations
    eeprom_message_t eeprom_msg;
    eeprom_message_t response;
    
    eeprom_msg.command = EEPROM_CMD_READ_DATA;
    eeprom_msg.address = address;
    eeprom_msg.length = 1;
    eeprom_msg.data = NULL;
    eeprom_msg.response_queue = q_eeprom_response;
    
    xQueueSendToBack(Queue_EEPROM_Requests, &eeprom_msg, portMAX_DELAY);
    xQueueReceive(q_eeprom_response, &response, portMAX_DELAY);
    
    snprintf(pcWriteBuffer, xWriteBufferLen, " EEPROM[0x%04X] = 0x%02X\r\n", response.address, response.data[0]);
    // printf("Successfully read 0x%02X from address 0x%04X\r\n", response.data[0], response.address);
    
    vPortFree(response.data);
    
    return pdFALSE;
}

// CLI handler for eeprom_write
static BaseType_t cli_handler_eeprom_write(char *pcWriteBuffer, size_t xWriteBufferLen, const char *pcCommandString) {
    const char *pcAddress, *pcValue;
    BaseType_t xAddressLength, xValueLength;
    uint16_t address;
    uint8_t value;
    
    pcAddress = FreeRTOS_CLIGetParameter(pcCommandString, 1, &xAddressLength);
    pcValue = FreeRTOS_CLIGetParameter(pcCommandString, 2, &xValueLength);
    
    if (xAddressLength != 4 || xValueLength != 2 || !pcAddress || !pcValue) {
        snprintf(pcWriteBuffer, xWriteBufferLen, "Error: Need 4-digit hex address and 2-digit hex value\r\n");
        return pdFALSE;
    }
    
    for (int i = 0; i < 4; i++) {
        if (!isxdigit(pcAddress[i])) {
            snprintf(pcWriteBuffer, xWriteBufferLen, "Error: Address must be hex digits\r\n");
            return pdFALSE;
        }
    }
    
    for (int i = 0; i < 2; i++) {
        if (!isxdigit(pcValue[i])) {
            snprintf(pcWriteBuffer, xWriteBufferLen, "Error: Value must be hex digits\r\n");
            return pdFALSE;
        }
    }
    
    address = (uint16_t)strtoul(pcAddress, NULL, 16);
    value = (uint8_t)strtoul(pcValue, NULL, 16);
    
    // Real EEPROM operations
    eeprom_message_t eeprom_msg;
    
    eeprom_msg.command = EEPROM_CMD_WRITE_DATA;
    eeprom_msg.address = address;
    eeprom_msg.length = 1;
    eeprom_msg.data = pvPortMalloc(1);
    eeprom_msg.data[0] = value;
    eeprom_msg.response_queue = NULL;
    
    xQueueSendToBack(Queue_EEPROM_Requests, &eeprom_msg, portMAX_DELAY);
    
    snprintf(pcWriteBuffer, xWriteBufferLen, "Wrote 0x%02X to EEPROM[0x%04X]\r\n", value, address);

    
    return pdFALSE;
}
/**
 * @brief 
 * This function will create the EEPROM task for handling read and write requests to the EEPROM.
 * It assumes that you have already created a semaphore for SPI access and initialized
 * the SPI peripheral.  This function does NOT initialize the SPI peripheral OR CS Pin
 * because the SPI peripheral is shared between multiple tasks (e.g. IMU, EEPROM, etc.).
 * @param spi_semaphore 
 * @param spi_obj 
 * @param cs_pin 
 * @return true 
 * @return false 
 */
 bool task_eeprom_resources_init(SemaphoreHandle_t *spi_semaphore, cyhal_spi_t *spi_obj, cyhal_gpio_t cs_pin)
 {
         if(spi_semaphore == NULL || spi_obj == NULL)
         {
             return false;
         }

        eeprom_spi_obj = spi_obj;
        eeprom_cs_pin = cs_pin;

        /* Initialize the eeprom driver with the correct spi handle and cs pin */
        eeprom_init(eeprom_spi_obj, eeprom_cs_pin);

        /*Create the EEPROM Requests Queue */
        Queue_EEPROM_Requests = xQueueCreate(5, sizeof(eeprom_message_t));

         q_eeprom_response = xQueueCreate(1, sizeof(eeprom_message_t));

    /* Register CLI commands */
    FreeRTOS_CLIRegisterCommand(&xEepromRead);
    FreeRTOS_CLIRegisterCommand(&xEepromWrite);

        /* Create the FreeRTOS task for the EEPROM */
        if (xTaskCreate(
            task_eeprom, 
            "EEPROM", 
            5*configMINIMAL_STACK_SIZE, 
            spi_semaphore, 
            tskIDLE_PRIORITY + 1, 
            NULL) != pdPASS)
        {
            return false;
        }
        return true;
 }

 void task_eeprom(void *arg)
 {
    SemaphoreHandle_t *Semaphore_EEPROM = NULL;
    eeprom_message_t request;

    if(arg != NULL)
    {
        Semaphore_EEPROM = (SemaphoreHandle_t *)arg;
    }
    else
    {
        CY_ASSERT(0);
    }

    while(1)
    {
        // Wait for a request to arrive
        xQueueReceive(
            Queue_EEPROM_Requests, 
            &request, 
            portMAX_DELAY);

        // Take the SPI semaphore
        xSemaphoreTake(*Semaphore_EEPROM, portMAX_DELAY);

        // Process the request
        switch(request.command)
        {
            case EEPROM_CMD_WRITE_DATA:
                for(uint8_t i = 0; i < request.length; i++)
                {
                    eeprom_write_byte(request.address + i, request.data[i]);

                    // Need to return the data that was written to the FreeRTOS heap
                    vPortFree(request.data);
    
                }
                break;

            case EEPROM_CMD_READ_DATA:
                /* Return the data to the user.  */

                /* If the data pointer is NULL, allocate space to hold the data on the FreeRTOS heap */
                if(request.data == NULL)
                {
                    request.data = pvPortMalloc(request.length);
                    if(request.data == NULL)
                    {
                        CY_ASSERT(0);
                    }
                }

                for(uint8_t i = 0; i < request.length; i++)
                {
                    request.data[i] = eeprom_read_byte(request.address + i);
                }
                break;

            default:
                // Invalid command
                break;
        }

        // Give the SPI semaphore
        xSemaphoreGive(*Semaphore_EEPROM);

        // If a response queue was provided, send the request back as a response
        if(request.command == EEPROM_CMD_READ_DATA && request.response_queue != NULL)
        {
            xQueueSend(
                request.response_queue,
                &request,
                portMAX_DELAY);
        }
    }
}

