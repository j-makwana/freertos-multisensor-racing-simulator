#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "source/app_hw/task_amp.h"
#include "source/app_hw/task_imu.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>

/* Simple lane-dodge game parameters */
#define NUM_LANES       3
#define TRACK_LENGTH    12      /* Number of rows (vertical) */
#define PLAYER_ROW      (TRACK_LENGTH - 1)

/* Obstacle representation: one per lane for simplicity */
typedef struct
{
    bool active;    /* Is there an obstacle in this lane? */
    int  row;       /* 0 = top, TRACK_LENGTH-1 = player row */
} obstacle_t;

static obstacle_t obstacles[NUM_LANES];;

/* ========= UART helpers ========= */

/* Implement this for your platform (PSoC6): e.g. using cyhal_uart_write()
 * or retarget-io. Right now it's just a thin wrapper around printf.
 */
static void uart_send_string(const char *s)
{
    /* If printf is retargeted to UART, this is enough */
    task_print("%s", s);
}

/* ========= Game helpers ========= */

static void game_reset(void)
{
    for (int i = 0; i < NUM_LANES; i++)
    {
        obstacles[i].active = false;
        obstacles[i].row    = 0;
    }
}

/* Random chance to spawn new obstacles at the top row.
 * You can tune the spawn rate based on curr_speed.
 */
static void spawn_obstacles(float curr_speed)
{
    /* Higher speed => slightly more frequent spawns */
    int spawn_divisor = (curr_speed > 8.0f) ? 6 :
                        (curr_speed > 5.0f) ? 8 : 10;

    for (int lane = 0; lane < NUM_LANES; lane++)
    {
        if (!obstacles[lane].active)
        {
            if ((rand() % spawn_divisor) == 0)
            {
                obstacles[lane].active = true;
                obstacles[lane].row    = 0;    /* top row */
            }
        }
    }
}

/* Render the whole "screen" over UART as ASCII:
 * . = empty
 * X = obstacle
 * P = player
 */
static void render_game_uart(int player_lane)
{
    char line[32];

    uart_send_string("\r\n\r\n----- LANE DODGER -----\r\n");

    for (int row = 0; row < TRACK_LENGTH; row++)
    {
        /* Build a line like: |.X.| or |P..| */
        int idx = 0;
        line[idx++] = '|';

        for (int lane = 0; lane < NUM_LANES; lane++)
        {
            char ch = '.';

            /* Obstacle here? */
            if (obstacles[lane].active && obstacles[lane].row == row)
            {
                ch = 'X';
            }

            /* Player at bottom row overrides obstacle char visually */
            if ((row == PLAYER_ROW) && (lane == player_lane))
            {
                ch = 'P';
            }

            line[idx++] = ch;
        }

        line[idx++] = '|';
        line[idx++] = '\r';
        line[idx++] = '\n';
        line[idx]   = '\0';

        uart_send_string(line);
    }

    uart_send_string("------------------------\r\n");
}

/* Move obstacles down one step, spawn new ones, render frame.
 * Returns true if a collision occurred (game over).
 */
static bool move_obstacles_in_each_lane(float curr_speed, int player_lane)
{
    bool game_over = false;

    /* Move existing obstacles down */
    for (int lane = 0; lane < NUM_LANES; lane++)
    {
        if (obstacles[lane].active)
        {
            obstacles[lane].row++;

            /* If they moved past the bottom, remove them */
            if (obstacles[lane].row >= TRACK_LENGTH)
            {
                obstacles[lane].active = false;
                obstacles[lane].row    = 0;
            }
        }
    }

    /* Check for collisions at the player's row */
    for (int lane = 0; lane < NUM_LANES; lane++)
    {
        if (obstacles[lane].active &&
            obstacles[lane].row == PLAYER_ROW &&
            lane == player_lane)
        {
            game_over = true;
        }
    }

    /* Spawn new obstacles at top, based on speed */
    spawn_obstacles(curr_speed);

    /* Draw the frame on UART */
    render_game_uart(player_lane);

    return game_over;
}


static void sfx_demo_task(void *arg)
{
    int lane = 1;                 /* 0,1,2 (middle to start) */
    float curr_speed = 5.0f;      /* could change over time */
    bool game_over = false;

    (void)arg;

    run_amp_setup();
    vTaskDelay(pdMS_TO_TICKS(30));

    /* Start IMU and engine sound */
    imu_start_move(50);
    run_amp_tune_start();

    /* Reset game state and render initial frame */
    game_reset();
    uart_send_string("\r\nStarting lane-dodge game!\r\n");
    render_game_uart(lane);

    for (;;)
    {
        if (!game_over)
        {
            /* Handle left/right movement from IMU */
            if (imu_moved_left == 1)
            {
                imu_moved_left = 0;
                run_amp_tune_stop();
                run_amp_brake();
                run_amp_tune_start();

                lane--;
                if (lane < 0)
                    lane = 0;
            }

            if (imu_moved_right == 1)
            {
                imu_moved_right = 0;
                run_amp_tune_stop();
                run_amp_brake();
                run_amp_tune_start();

                lane++;
                if (lane > 2)
                    lane = 2;
            }

            /* Move obstacles + render; check for collision */
            if (move_obstacles_in_each_lane(curr_speed, lane))
            {
                game_over = true;

                /* Game over SFX + message */
                run_amp_tune_stop();
                run_amp_crash();

                uart_send_string("\r\n*** GAME OVER! ***\r\n");
                uart_send_string("You hit an obstacle.\r\n");
                uart_send_string("Reset the board or restart the task to play again.\r\n");
            }
        }

        /* After game over, we just sit and do nothing
           (except yield CPU). You could also break and
           vTaskDelete(NULL) if you prefer. */

        vTaskDelay(pdMS_TO_TICKS(150));
    }
}


void sfx_demo_init(void)
{
    xTaskCreate(sfx_demo_task, "SFX_DEMO",
                configMINIMAL_STACK_SIZE * 8,
                NULL, tskIDLE_PRIORITY + 1, NULL);
}
