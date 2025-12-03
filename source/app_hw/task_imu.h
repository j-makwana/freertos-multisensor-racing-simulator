
/*
 * task_imu.h
 *
 * Minimal IMU task interface modeled after task_io_expander.
 */

#ifndef __TASK_IMU_H__
#define __TASK_IMU_H__

#include "main.h"
#include "task_console.h"
#include "i2c.h"

/* Default IMU I2C address */
#define IMU_SUBORDINATE_ADDR 0x6A

typedef enum
{
	IMU_OP_READ,
	IMU_OP_WRITE,
	IMU_OP_INVALID,
} imu_operation_t;

typedef struct
{
	imu_operation_t operation;
	uint8_t address; /* register address */
	uint32_t value;  /* used for write or returned on read */
	QueueHandle_t return_queue;
} imu_packet_t;

extern QueueHandle_t q_imu_req;
extern QueueHandle_t q_imu_rsp;

void task_imu_init(void);
void task_imu(void *param);

extern volatile BaseType_t imu_moved_right;
extern volatile BaseType_t imu_moved_left;

BaseType_t imu_start_move(int32_t interval_ms);

#endif /* __TASK_IMU_H__ */

