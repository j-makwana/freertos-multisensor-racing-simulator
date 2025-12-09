#include "task_game.h"
#include "task_lcd.h"
#include "task_imu.h"
#include "task_amp.h"
#include "task_ultrasonic.h"
#include "task_dc_motor.h"
#include "RA8875.h"
#include "ece453_pins.h"
#include "eeprom.h"
#include "spi.h"
#include <string.h>
#include <stdlib.h>

// EEPROM addresses for high score storage
#define EEPROM_HIGH_SCORE_ADDR_LOW   0x0000
#define EEPROM_HIGH_SCORE_ADDR_HIGH  0x0001
#define EEPROM_HIGH_SCORE_MAGIC_ADDR 0x0002
#define EEPROM_MAGIC_VALUE           0xA5  // Magic byte to verify valid data

// High score (loaded from EEPROM at init, saved when beaten)
static uint16_t high_score = 0;
static bool new_high_score_flag = false;  // Set when player beats high score

// Fan speed control - increases each round
static bool fan_running = false;

// Queue handles
QueueHandle_t q_game_input = NULL;
QueueHandle_t q_lcd_game = NULL;

// Global game state
static game_data_t game;
static SemaphoreHandle_t *game_spi_semaphore = NULL;

// Previous frame state for incremental updates
static int16_t prev_car_x = -1;
static obstacle_t prev_obstacle;
static int16_t prev_brake_y = -1;
static game_state_t prev_state = GAME_STATE_STANDBY;

// Game speed (pixels per frame) - increased for faster gameplay
static uint8_t game_speed = 15;

// Obstacle spawn control
#define OBSTACLE_LOCKOUT_FRAMES  8   // Minimum frames between obstacles (very fast spawns)
#define REGULAR_OBSTACLE_COUNT   3   // Number of regular obstacles before brake zone
#define MAX_COLLISIONS           5   // Game ends after this many collisions (from ref: collision.reset)

// Brake warning bell curve parameters (in pixels from car)
// Scaled from reference (80 rows -> 800 pixels): mean=30->300, min=20->200, max=40->400
#define BRAKE_WARNING_MEAN      300  // Mean distance when brake enables
#define BRAKE_WARNING_MIN       200  // Minimum distance  
#define BRAKE_WARNING_MAX       400  // Maximum distance
#define BRAKE_WARNING_SIGMA     100  // Standard deviation (scaled from ~10)

// Current round's brake warning distance (calculated with bell curve)
static int16_t brake_warning_distance = BRAKE_WARNING_MEAN;

// RGB565 color definitions
#define RGB565_BLACK   0x0000
#define RGB565_WHITE   0xFFFF
#define RGB565_RED     0xF800
#define RGB565_GREEN   0x07E0
#define RGB565_YELLOW  0xFFE0
#define RGB565_CYAN    0x07FF

/**************************************************************************/
/*!
    Simple Box-Muller approximation for Gaussian random number
    Returns a value centered around mean with given sigma
*/
/**************************************************************************/
static int16_t gaussian_random(int16_t mean, int16_t sigma, int16_t min_val, int16_t max_val) {
    // Simple approximation: sum of 3 uniform randoms approaches Gaussian
    int32_t sum = 0;
    for (int i = 0; i < 6; i++) {
        sum += rand() % 100;
    }
    // Normalize: sum is 0-600, center around 300, scale by sigma
    int16_t result = mean + ((sum - 300) * sigma) / 150;
    
    // Clamp to min/max
    if (result < min_val) result = min_val;
    if (result > max_val) result = max_val;
    
    return result;
}

// Forward declarations
static void game_reset_round(void);
static void game_start_round(void);
static void game_stop_round(bool success);
static void game_update_playing(void);
static void game_update_countdown(void);
static void game_update_skidding(void);
static void game_render(void);
static void handle_input(game_input_t input);
static int16_t lane_to_x(uint8_t lane);
static void spawn_obstacle(void);
static void spawn_brake_zone(void);

/**************************************************************************/
/*!
    Convert lane number to X coordinate (accounting for tree margins)
*/
/**************************************************************************/
static int16_t lane_to_x(uint8_t lane) {
    if (lane >= GAME_NUM_LANES) {
        lane = GAME_NUM_LANES - 1;
    }
    // Road starts after left tree margin
    return TREE_MARGIN + lane * GAME_LANE_WIDTH + (GAME_LANE_WIDTH - CAR_WIDTH) / 2;
}

// CLI command handlers
static BaseType_t cli_handler_steer_left(char *pcWriteBuffer, size_t xWriteBufferLen, const char *pcCommandString);
static BaseType_t cli_handler_steer_right(char *pcWriteBuffer, size_t xWriteBufferLen, const char *pcCommandString);
static BaseType_t cli_handler_brake(char *pcWriteBuffer, size_t xWriteBufferLen, const char *pcCommandString);
static BaseType_t cli_handler_game_start(char *pcWriteBuffer, size_t xWriteBufferLen, const char *pcCommandString);
static BaseType_t cli_handler_game_reset(char *pcWriteBuffer, size_t xWriteBufferLen, const char *pcCommandString);

// CLI command definitions
static const CLI_Command_Definition_t xSteerLeft = {
    "l",
    "\r\nl (or L): Steer car to the left\r\n",
    cli_handler_steer_left,
    0
};

static const CLI_Command_Definition_t xSteerRight = {
    "r",
    "\r\nr (or R): Steer car to the right\r\n",
    cli_handler_steer_right,
    0
};

static const CLI_Command_Definition_t xBrake = {
    "b",
    "\r\nb (or B): Apply brake\r\n",
    cli_handler_brake,
    0
};

static const CLI_Command_Definition_t xGameStart = {
    "game_start",
    "\r\ngame_start: Start the game\r\n",
    cli_handler_game_start,
    0
};

static const CLI_Command_Definition_t xGameReset = {
    "game_reset",
    "\r\ngame_reset: Reset the game\r\n",
    cli_handler_game_reset,
    0
};

/**************************************************************************/
/*!
    CLI command handlers
*/
/**************************************************************************/
static BaseType_t cli_handler_steer_left(char *pcWriteBuffer, size_t xWriteBufferLen, const char *pcCommandString) {
    game_input_msg_t msg = {.input = GAME_INPUT_STEER_LEFT};
    xQueueSendToBack(q_game_input, &msg, 0);
    snprintf(pcWriteBuffer, xWriteBufferLen, "Steering LEFT\r\n");
    return pdFALSE;
}

static BaseType_t cli_handler_steer_right(char *pcWriteBuffer, size_t xWriteBufferLen, const char *pcCommandString) {
    game_input_msg_t msg = {.input = GAME_INPUT_STEER_RIGHT};
    xQueueSendToBack(q_game_input, &msg, 0);
    snprintf(pcWriteBuffer, xWriteBufferLen, "Steering RIGHT\r\n");
    return pdFALSE;
}

static BaseType_t cli_handler_brake(char *pcWriteBuffer, size_t xWriteBufferLen, const char *pcCommandString) {
    game_input_msg_t msg = {.input = GAME_INPUT_BRAKE};
    xQueueSendToBack(q_game_input, &msg, 0);
    snprintf(pcWriteBuffer, xWriteBufferLen, "BRAKE!\r\n");
    return pdFALSE;
}

static BaseType_t cli_handler_game_start(char *pcWriteBuffer, size_t xWriteBufferLen, const char *pcCommandString) {
    game_input_msg_t msg = {.input = GAME_INPUT_START};
    xQueueSendToBack(q_game_input, &msg, 0);
    snprintf(pcWriteBuffer, xWriteBufferLen, "Starting game...\r\n");
    return pdFALSE;
}

static BaseType_t cli_handler_game_reset(char *pcWriteBuffer, size_t xWriteBufferLen, const char *pcCommandString) {
    game_input_msg_t msg = {.input = GAME_INPUT_RESET};
    xQueueSendToBack(q_game_input, &msg, 0);
    snprintf(pcWriteBuffer, xWriteBufferLen, "Resetting game...\r\n");
    return pdFALSE;
}

/**************************************************************************/
/*!
    Load high score from EEPROM
*/
/**************************************************************************/
static void load_high_score(void) {
    // Check magic byte to verify valid data
    uint8_t magic = eeprom_read_byte(EEPROM_HIGH_SCORE_MAGIC_ADDR);
    if (magic == EEPROM_MAGIC_VALUE) {
        // Valid data - read high score
        uint8_t low = eeprom_read_byte(EEPROM_HIGH_SCORE_ADDR_LOW);
        uint8_t high = eeprom_read_byte(EEPROM_HIGH_SCORE_ADDR_HIGH);
        high_score = (uint16_t)low | ((uint16_t)high << 8);
        char msg[40];
        sprintf(msg, "GAME: Loaded high score: %d", high_score);
        task_print_info(msg);
    } else {
        // No valid data - initialize to 0
        high_score = 0;
        task_print_info("GAME: No saved high score, starting fresh");
    }
}

/**************************************************************************/
/*!
    Save high score to EEPROM
*/
/**************************************************************************/
static void save_high_score(uint16_t score) {
    high_score = score;
    eeprom_write_byte(EEPROM_HIGH_SCORE_ADDR_LOW, (uint8_t)(score & 0xFF));
    eeprom_write_byte(EEPROM_HIGH_SCORE_ADDR_HIGH, (uint8_t)((score >> 8) & 0xFF));
    eeprom_write_byte(EEPROM_HIGH_SCORE_MAGIC_ADDR, EEPROM_MAGIC_VALUE);
    char msg[40];
    sprintf(msg, "GAME: New high score saved: %d", score);
    task_print_info(msg);
}

/**************************************************************************/
/*!
    Initialize game task and resources
*/
/**************************************************************************/
bool task_game_init(SemaphoreHandle_t *spi_semaphore) {
    if (spi_semaphore == NULL) {
        return false;
    }
    
    game_spi_semaphore = spi_semaphore;
    
    // Create queues
    q_game_input = xQueueCreate(10, sizeof(game_input_msg_t));
    q_lcd_game = xQueueCreate(20, sizeof(lcd_game_msg_t));
    
    if (q_game_input == NULL || q_lcd_game == NULL) {
        return false;
    }
    
    // Initialize amplifier for sound effects
    run_amp_setup();
    
    // Start IMU movement detection for steering wheel
    imu_start_move(20);  // Poll every 20ms for snappy steering response
    
    // Register CLI commands
    FreeRTOS_CLIRegisterCommand(&xSteerLeft);
    FreeRTOS_CLIRegisterCommand(&xSteerRight);
    FreeRTOS_CLIRegisterCommand(&xBrake);
    FreeRTOS_CLIRegisterCommand(&xGameStart);
    FreeRTOS_CLIRegisterCommand(&xGameReset);
    
    // Initialize game state
    memset(&game, 0, sizeof(game_data_t));
    game.state = GAME_STATE_READY;
    game.car_lane = CAR_LANE_LEFT;  // Start in left lane (2 lanes only)
    game.car_x = lane_to_x(game.car_lane);
    game.total_rounds = 4;  // 2 slow + 2 fast rounds
    game.round_number = 0;
    
    // Brake pedal GPIO (P10.4) is initialized in main.c with pull-down
    task_print_info("GAME: Brake pedal on P10.4 (initialized in main.c)");
    
    // EEPROM init moved to task_game() - must init after SPI is ready
    high_score = 0;  // Will be loaded from EEPROM inside task
    
    // Initialize previous state
    memset(&prev_obstacle, 0, sizeof(prev_obstacle));
    prev_car_x = -1;
    prev_brake_y = -1;
    prev_state = GAME_STATE_STANDBY;
    
    // Create game task
    if (xTaskCreate(task_game, "Game", 
        10*configMINIMAL_STACK_SIZE,
        NULL,
        tskIDLE_PRIORITY + 2, NULL) != pdPASS) {
        return false;
    }
    
    return true;
}

/**************************************************************************/
/*!
    Reset game state for a new round
*/
/**************************************************************************/
static void game_reset_round(void) {
    game.car_lane = CAR_LANE_LEFT;  // Start in left lane
    game.car_x = lane_to_x(game.car_lane);
    game.scroll_offset = 0;
    game.game_time_ms = 0;
    game.collision_count = 0;  // Reset collision count
    game.collision_blink = 0;  // Reset blink effect
    
    // Clear all obstacles
    memset(&game.obstacle, 0, sizeof(obstacle_t));
    memset(game.obstacles, 0, sizeof(game.obstacles));
    game.active_obstacles = 0;
    
    // Clear brake zone
    memset(&game.brake_zone, 0, sizeof(brake_zone_t));
    
    // Clear skid state
    memset(&game.skid, 0, sizeof(skid_t));
    
    game.obstacle_lockout = 0;
    game.obstacles_passed = 0;
    game.brake_zone_pending = false;
}

/**************************************************************************/
/*!
    Start a new round - begin countdown
*/
/**************************************************************************/
static void game_start_round(void) {
    game_reset_round();
    game.countdown = 3;
    game.countdown_timer = 0;
    game.state = GAME_STATE_COUNTDOWN;
    
    // Exponential speed increase: faster base + steeper curve
    // Round 0: 15, Round 1: 24, Round 2: 36, Round 3: 50
    static const uint8_t speeds[] = {15, 24, 36, 50};
    uint8_t round = game.round_number;
    if (round >= 4) round = 3;  // Cap at max speed
    game_speed = speeds[round];
    
    // Start fan when round begins - speed increases each round!
    // The fan blows harder as the game gets more intense
    // Due to H-bridge inversion: lower PWM = faster motor
    // Round 0: 60% PWM (noticeable), Round 3: 25% PWM (strong wind)
    static const uint8_t fan_speeds[] = {60, 50, 38, 25};
    uint8_t fan_speed = fan_speeds[round];
    
    // Start motor first, then set speed
    if (!fan_running) {
        motor_start();
        fan_running = true;
    }
    motor_set_speed(fan_speed);  // Set PWM duty cycle after motor is on
}

/**************************************************************************/
/*!
    Stop the current round
*/
/**************************************************************************/
static void game_stop_round(bool success) {
    if (success) {
        game.score += 100;
    }
    
    // Stop the fan when round ends
    if (fan_running) {
        motor_stop();
        fan_running = false;
    }
    
    game.round_number++;
    
    if (game.round_number >= game.total_rounds) {
        // All rounds completed - show results
        // Check if player beat the high score - set flag BEFORE saving
        if (game.score > high_score) {
            new_high_score_flag = true;
            save_high_score(game.score);
        } else {
            new_high_score_flag = false;
        }
        game.state = GAME_STATE_RESULTS;
    } else {
        // Go back to ready state for next round
        game.state = GAME_STATE_READY;
    }
}

/**************************************************************************/
/*!
    Spawn a regular obstacle in a random lane
    After REGULAR_OBSTACLE_COUNT obstacles, set brake_zone_pending
    Ensures new obstacle doesn't block the only escape route!
*/
/**************************************************************************/
static void spawn_obstacle(void) {
    // Don't spawn if brake zone is active or pending
    if (game.brake_zone.active || game.brake_zone_pending) {
        return;
    }
    
    if (game.obstacle_lockout > 0) {
        return;  // Still in lockout period
    }
    
    // Find an empty obstacle slot
    int slot = -1;
    for (int i = 0; i < MAX_OBSTACLES; i++) {
        if (!game.obstacles[i].active) {
            slot = i;
            break;
        }
    }
    
    if (slot < 0) {
        return;  // All slots full
    }
    
    // Check which lanes are blocked by recent obstacles (near top of screen)
    // Don't spawn in a lane if another obstacle is still in the danger zone
    bool lane_blocked[GAME_NUM_LANES] = {false};
    for (int i = 0; i < MAX_OBSTACLES; i++) {
        if (game.obstacles[i].active && game.obstacles[i].y < 300) {
            // This obstacle is in the upper portion - blocks its lane
            lane_blocked[game.obstacles[i].lane] = true;
        }
    }
    
    // Count available lanes
    int available_lanes = 0;
    for (int i = 0; i < GAME_NUM_LANES; i++) {
        if (!lane_blocked[i]) available_lanes++;
    }
    
    // Must have at least one free lane for player to escape!
    if (available_lanes <= 1) {
        return;  // Don't spawn - would block all escape routes
    }
    
    // Pick a random lane from available ones
    uint8_t new_lane;
    do {
        new_lane = rand() % GAME_NUM_LANES;
    } while (lane_blocked[new_lane]);
    
    game.obstacles[slot].lane = new_lane;
    game.obstacles[slot].x = lane_to_x(game.obstacles[slot].lane);
    game.obstacles[slot].y = -OBSTACLE_HEIGHT;
    game.obstacles[slot].active = true;
    game.obstacles[slot].color = RGB565_RED;
    game.active_obstacles++;
    
    game.obstacle_lockout = OBSTACLE_LOCKOUT_FRAMES;
}

/**************************************************************************/
/*!
    Spawn the brake zone - blocks ALL lanes!
    Player MUST brake - cannot dodge!
    Uses bell curve to determine when brake becomes effective
*/
/**************************************************************************/
static void spawn_brake_zone(void) {
    if (game.brake_zone.active || game.obstacle.active) {
        return;  // Wait for current obstacle to clear
    }
    
    // Calculate brake warning distance using bell curve (Gaussian distribution)
    // This determines at what distance from the car the brake becomes enabled
    brake_warning_distance = gaussian_random(
        BRAKE_WARNING_MEAN,
        BRAKE_WARNING_SIGMA,
        BRAKE_WARNING_MIN,
        BRAKE_WARNING_MAX
    );
    
    // Brake zone blocks the ENTIRE road - must brake!
    game.brake_zone.y_position = -OBSTACLE_HEIGHT;
    game.brake_zone.active = true;
    game.brake_zone.enabled = false;
    game.brake_zone.success = false;
    
    game.brake_zone_pending = false;  // Clear the pending flag
}

/**************************************************************************/
/*!
    Handle input from CLI or GPIO
*/
/**************************************************************************/
static void handle_input(game_input_t input) {
    switch (input) {
        case GAME_INPUT_STEER_LEFT:
            if (game.state == GAME_STATE_PLAYING) {
                // Higher lane = higher X = more LEFT on screen (inverted coords)
                if (game.car_lane < CAR_LANE_RIGHT) {
                    game.car_lane++;
                    game.car_x = lane_to_x(game.car_lane);
                }
            }
            break;
            
        case GAME_INPUT_STEER_RIGHT:
            if (game.state == GAME_STATE_PLAYING) {
                // Lower lane = lower X = more RIGHT on screen (inverted coords)
                if (game.car_lane > CAR_LANE_LEFT) {
                    game.car_lane--;
                    game.car_x = lane_to_x(game.car_lane);
                }
            }
            break;
            
        case GAME_INPUT_BRAKE:
            if (game.state == GAME_STATE_READY) {
                // Press B to start round
                game_start_round();
            } else if (game.state == GAME_STATE_PLAYING) {
                // Press B to brake - only works when brake zone is enabled
                if (game.brake_zone.active && game.brake_zone.enabled) {
                    // Successful brake! Start skidding
                    game.brake_zone.success = true;
                    game.skid.active = true;
                    game.skid.current_frame = 0;
                    game.skid.total_frames = SKID_TOTAL_FRAMES;
                    game.state = GAME_STATE_SKIDDING;
                    run_amp_brake();  // Play brake sound when brake is pressed
                }
            } else if (game.state == GAME_STATE_RESULTS) {
                // Press B to restart
                game.round_number = 0;
                game.score = 0;
                game.state = GAME_STATE_READY;
            }
            break;
            
        case GAME_INPUT_START:
            if (game.state == GAME_STATE_READY) {
                game_start_round();
            }
            break;
            
        case GAME_INPUT_RESET:
            game.state = GAME_STATE_READY;
            game.round_number = 0;
            game.score = 0;
            game_reset_round();
            break;
            
        default:
            break;
    }
}

/**************************************************************************/
/*!
    Update countdown state (3, 2, 1...)
*/
/**************************************************************************/
static void game_update_countdown(void) {
    game.countdown_timer += 50;  // 50ms per frame
    
    if (game.countdown_timer >= 1000) {  // 1 second per number
        game.countdown_timer = 0;
        game.countdown--;
        
        // Play audio for countdown transitions
        switch (game.countdown) {
            case 2:
                run_amp_begin1();  // "3" just finished, play first beep
                break;
            case 1:
                run_amp_begin2();  // "2" just finished, play second beep
                break;
            case 0:
                run_amp_begin3();  // "1" just finished, play third beep
                // Play GO sound after beep3 finishes
                vTaskDelay(pdMS_TO_TICKS(150));
                run_amp_begin_go(); // Play "GO" sound
                vTaskDelay(pdMS_TO_TICKS(300));  // Let GO sound play
                game.state = GAME_STATE_PLAYING;
                break;
        }
    }
}

/**************************************************************************/
/*!
    Update skidding animation state
*/
/**************************************************************************/
static void game_update_skidding(void) {
    game.skid.current_frame++;
    
    if (game.skid.current_frame >= game.skid.total_frames) {
        // Skid animation complete - round over
        game.skid.active = false;
        game_stop_round(true);  // Successful brake
    }
}

/**************************************************************************/
/*!
    Update gameplay physics
*/
/**************************************************************************/
static void game_update_playing(void) {
    // Update scroll offset for road animation
    game.scroll_offset += game_speed;
    if (game.scroll_offset >= 60) {
        game.scroll_offset = 0;
    }
    
    // Decrease obstacle lockout
    if (game.obstacle_lockout > 0) {
        game.obstacle_lockout--;
    }
    
    // ========== REGULAR OBSTACLE LOGIC (MULTIPLE OBSTACLES) ==========
    int16_t car_x = game.car_x;
    int16_t car_y = CAR_Y_POSITION;
    
    for (int i = 0; i < MAX_OBSTACLES; i++) {
        if (!game.obstacles[i].active) continue;
        
        game.obstacles[i].y += game_speed;
        
        // Check collision with car
        if (car_x < game.obstacles[i].x + OBSTACLE_WIDTH &&
            car_x + CAR_WIDTH > game.obstacles[i].x &&
            car_y < game.obstacles[i].y + OBSTACLE_HEIGHT &&
            car_y + CAR_HEIGHT > game.obstacles[i].y) {
            // Collision! Increment collision count and start blink
            game.obstacles[i].active = false;
            game.active_obstacles--;
            game.collision_count++;
            game.collision_blink = 10;  // Blink for 10 frames (~500ms)
            
            // Play crash sound
            run_amp_crash();
            
            // Check if too many collisions - game over
            if (game.collision_count >= MAX_COLLISIONS) {
                game_stop_round(false);
                return;
            }
            continue;
        }
        
        // Obstacle passed the car successfully
        if (game.obstacles[i].y > GAME_SCREEN_HEIGHT) {
            game.obstacles[i].active = false;
            game.active_obstacles--;
            game.obstacles_passed++;
            game.score += 10;  // Points for dodging
            
            // After enough obstacles, trigger brake zone
            if (game.obstacles_passed >= REGULAR_OBSTACLE_COUNT) {
                game.brake_zone_pending = true;
            }
        }
    }
    
    // Keep legacy single obstacle in sync (for rendering compatibility)
    //game.obstacle = game.obstacles[0];
    
    // ========== BRAKE ZONE LOGIC ==========
    // Brake zone blocks ENTIRE road - cannot dodge, must brake!
    if (game.brake_zone.active) {
        game.brake_zone.y_position += game_speed;
        
        int16_t car_y = CAR_Y_POSITION;
        int16_t zone_y = game.brake_zone.y_position;
        
        // Check if brake should become enabled (close enough to car)
        // Uses Gaussian-sampled warning distance for variability
        if (!game.brake_zone.enabled && 
            zone_y + OBSTACLE_HEIGHT >= car_y - brake_warning_distance) {
            game.brake_zone.enabled = true;
        }
        
        // Check collision - brake zone spans entire road width
        // If brake zone reaches car without braking, it's a crash
        if (zone_y + OBSTACLE_HEIGHT >= car_y && zone_y <= car_y + CAR_HEIGHT) {
            // Crashed into brake zone! Round ends badly
            game.brake_zone.active = false;
            run_amp_crash();  // Play crash sound
            game_stop_round(false);
            return;
        }
        
        // If brake zone somehow passed (shouldn't happen), end round
        if (game.brake_zone.y_position > GAME_SCREEN_HEIGHT + OBSTACLE_HEIGHT) {
            game.brake_zone.active = false;
            game_stop_round(false);
            return;
        }
    }
    
    // ========== SPAWN LOGIC ==========
    // Spawn brake zone if pending and no obstacles active
    if (game.brake_zone_pending && game.active_obstacles == 0 && !game.brake_zone.active) {
        spawn_brake_zone();
    }
    // Otherwise spawn regular obstacles periodically
    else if (!game.brake_zone_pending && !game.brake_zone.active) {
        if ((rand() % 100) < 15) {  // 15% chance per frame - lots of obstacles!
            spawn_obstacle();
        }
    }
    
    game.game_time_ms += 50;
}

/**************************************************************************/
/*!
    Render game - send LCD commands
*/
/**************************************************************************/
static void game_render(void) {
    lcd_game_msg_t msg;
    
    switch (game.state) {
        case GAME_STATE_READY:
            // Only clear screen when state changes
            if (prev_state != GAME_STATE_READY) {
                msg.cmd = LCD_CMD_CLEAR_SCREEN;
                msg.data.clear.color = RGB565_BLACK;
                xQueueSendToBack(q_lcd_game, &msg, 0);
            }
            
            // Portrait screen: 480 wide x 800 tall, center = (240, 400)
            
            // Show high score at top
            msg.cmd = LCD_CMD_DRAW_TEXT;
            snprintf(msg.data.text.text, 63, "HIGH SCORE: %d", high_score);
            msg.data.text.x = 20;  // Left side to avoid wrapping
            msg.data.text.y = 150;  // Near top
            msg.data.text.color = RGB565_CYAN;
            xQueueSendToBack(q_lcd_game, &msg, 0);
            
            msg.cmd = LCD_CMD_DRAW_TEXT;
            snprintf(msg.data.text.text, 63, "READY?");
            msg.data.text.x = 240;  // Center X
            msg.data.text.y = 400;  // Center Y
            msg.data.text.color = RGB565_WHITE;
            xQueueSendToBack(q_lcd_game, &msg, 0);
            
            msg.cmd = LCD_CMD_DRAW_TEXT;
            snprintf(msg.data.text.text, 63, "Round %d/%d", game.round_number + 1, game.total_rounds);
            msg.data.text.x = 240;  // Center X
            msg.data.text.y = 300;  // Above center
            msg.data.text.color = RGB565_YELLOW;
            xQueueSendToBack(q_lcd_game, &msg, 0);
            
            msg.cmd = LCD_CMD_DRAW_TEXT;
            snprintf(msg.data.text.text, 63, "Press B");
            msg.data.text.x = 240;  // Center X
            msg.data.text.y = 500;  // Below center
            msg.data.text.color = RGB565_GREEN;
            xQueueSendToBack(q_lcd_game, &msg, 0);
            break;
            
        case GAME_STATE_COUNTDOWN:
            // Clear screen for countdown
            if (prev_state != GAME_STATE_COUNTDOWN || game.countdown_timer < 50) {
                msg.cmd = LCD_CMD_CLEAR_SCREEN;
                msg.data.clear.color = RGB565_BLACK;
                xQueueSendToBack(q_lcd_game, &msg, 0);
            }
            
            // Draw countdown number
            msg.cmd = LCD_CMD_DRAW_COUNTDOWN;
            msg.data.countdown.number = game.countdown;
            xQueueSendToBack(q_lcd_game, &msg, 0);
            break;
            
        case GAME_STATE_PLAYING:
        case GAME_STATE_SKIDDING:
            // Send complete frame data
            msg.cmd = LCD_CMD_DRAW_FRAME;
            msg.data.frame.scroll_offset = game.scroll_offset;
            msg.data.frame.car_lane = game.car_lane;
            msg.data.frame.obstacle = game.obstacle;
            // Copy all obstacles
            memcpy(msg.data.frame.obstacles, game.obstacles, sizeof(game.obstacles));
            msg.data.frame.active_obstacles = game.active_obstacles;
            msg.data.frame.brake_zone = game.brake_zone;
            msg.data.frame.skid = game.skid;
            msg.data.frame.collision_blink = game.collision_blink;
            
            // Decrement blink counter if active
            if (game.collision_blink > 0) {
                game.collision_blink--;
            }
            
            xQueueSendToBack(q_lcd_game, &msg, 0);
            break;
            
        case GAME_STATE_RESULTS:
            // Only clear screen when state changes
            if (prev_state != GAME_STATE_RESULTS) {
                msg.cmd = LCD_CMD_CLEAR_SCREEN;
                msg.data.clear.color = RGB565_BLACK;
                xQueueSendToBack(q_lcd_game, &msg, 0);
            }
            
            msg.cmd = LCD_CMD_DRAW_TEXT;
            snprintf(msg.data.text.text, 63, "GAME OVER");
            msg.data.text.x = 240;  // Center X
            msg.data.text.y = 250;  // Higher up
            msg.data.text.color = RGB565_RED;
            xQueueSendToBack(q_lcd_game, &msg, 0);
            
            msg.cmd = LCD_CMD_DRAW_TEXT;
            snprintf(msg.data.text.text, 63, "SCORE: %d", game.score);
            msg.data.text.x = 240;  // Center X
            msg.data.text.y = 350;  // Center
            msg.data.text.color = RGB565_WHITE;
            xQueueSendToBack(q_lcd_game, &msg, 0);
            
            // Show if new high score (use flag set before save)
            if (new_high_score_flag) {
                msg.cmd = LCD_CMD_DRAW_TEXT;
                snprintf(msg.data.text.text, 63, "NEW HIGH SCORE!");
                msg.data.text.x = 40;  // Left side to avoid wrapping
                msg.data.text.y = 450;
                msg.data.text.color = RGB565_YELLOW;
                xQueueSendToBack(q_lcd_game, &msg, 0);
            } else {
                msg.cmd = LCD_CMD_DRAW_TEXT;
                snprintf(msg.data.text.text, 63, "HIGH SCORE: %d", high_score);
                msg.data.text.x = 20;  // Left side to avoid wrapping
                msg.data.text.y = 450;
                msg.data.text.color = RGB565_CYAN;
                xQueueSendToBack(q_lcd_game, &msg, 0);
            }
            
            msg.cmd = LCD_CMD_DRAW_TEXT;
            snprintf(msg.data.text.text, 63, "Press B");
            msg.data.text.x = 240;  // Center X
            msg.data.text.y = 550;  // Below
            msg.data.text.color = RGB565_GREEN;
            xQueueSendToBack(q_lcd_game, &msg, 0);
            break;
            
        default:
            break;
    }
    
    prev_state = game.state;
}

/**************************************************************************/
/*!
    Main game task
*/
/**************************************************************************/
void task_game(void *arg) {
    game_input_msg_t input_msg;
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(50);  // 20 FPS
    
    // Track LCD state for presence detection - starts OFF until someone approaches
    static bool lcd_backlight_on = false;
    static uint32_t no_presence_counter = 0;
    const uint32_t PRESENCE_TIMEOUT_FRAMES = 2400;  // 2 minutes at 20 FPS
    
    // Initialize EEPROM and load high score - must be done inside task after SPI is ready
    // EEPROM uses same SPI bus as LCD, with CS on P9_4
    eeprom_init(&mSPI, EEPROM_CS_PIN);
    load_high_score();
    
    // Initialize LCD to OFF state
    RA8875_set_backlight_pwm(0);
    RA8875_displayOn(false);
    
    while (1) {
        // ===== ULTRASONIC PRESENCE DETECTION FOR LCD WAKE =====
        // Turn on LCD when someone is detected nearby (seated person ~1m away)
        float distance = ultrasonic_get_distance();
        
        if (distance >= 0 && distance < 150.0f) {  // Someone within 1.5 meters
            if (!lcd_backlight_on) {
                RA8875_displayOn(true);           // Turn on display
                RA8875_set_backlight_pwm(255);    // Turn on backlight at full brightness
                lcd_backlight_on = true;
            }
            no_presence_counter = 0;
        } else {
            // No one detected - start timeout counter
            no_presence_counter++;
            if (no_presence_counter >= PRESENCE_TIMEOUT_FRAMES && lcd_backlight_on) {
                RA8875_set_backlight_pwm(0);      // Turn off backlight
                RA8875_displayOn(false);          // Turn off display to save power
                lcd_backlight_on = false;
            }
        }
        
        // Check IMU movement flags and send steering commands
        // Only process inputs if someone is present (LCD is on)
        if (lcd_backlight_on) {
            if (imu_moved_left == pdTRUE) {
                imu_moved_left = pdFALSE;
                game_input_msg_t imu_msg = {.input = GAME_INPUT_STEER_LEFT};
                xQueueSendToBack(q_game_input, &imu_msg, 0);
            }
            if (imu_moved_right == pdTRUE) {
                imu_moved_right = pdFALSE;
                game_input_msg_t imu_msg = {.input = GAME_INPUT_STEER_RIGHT};
                xQueueSendToBack(q_game_input, &imu_msg, 0);
            }
            
            // Check brake pedal (P10.4) - active HIGH when pressed
            static bool brake_was_pressed = false;
            bool brake_pressed = cyhal_gpio_read(BRAKE_PEDAL_PIN);  // HIGH = pressed
            if (brake_pressed && !brake_was_pressed) {
                // Brake pedal just pressed - send brake input
                game_input_msg_t brake_msg = {.input = GAME_INPUT_BRAKE};
                xQueueSendToBack(q_game_input, &brake_msg, 0);
            }
            brake_was_pressed = brake_pressed;
            
            // Process all pending input
            while (xQueueReceive(q_game_input, &input_msg, 0) == pdTRUE) {
                handle_input(input_msg.input);
            }
            
            // Update game state
            switch (game.state) {
                case GAME_STATE_COUNTDOWN:
                    game_update_countdown();
                    break;
                    
                case GAME_STATE_PLAYING:
                    game_update_playing();
                    break;
                    
                case GAME_STATE_SKIDDING:
                    game_update_skidding();
                    break;
                    
                default:
                    break;
            }
            
            // Render
            game_render();
        } else {
            // No one present - clear IMU flags and discard any queued input
            imu_moved_left = pdFALSE;
            imu_moved_right = pdFALSE;
            while (xQueueReceive(q_game_input, &input_msg, 0) == pdTRUE) {
                // Discard
            }
        }
        
        vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
}
