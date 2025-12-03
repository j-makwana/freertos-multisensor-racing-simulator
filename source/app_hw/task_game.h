#ifndef __TASK_GAME_H__
#define __TASK_GAME_H__

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

// Game display configuration (portrait mode with VERTICAL scrolling)
// Lanes run HORIZONTALLY (across the 480 width)
// Obstacles scroll VERTICALLY (top to bottom)
#define GAME_SCREEN_WIDTH   480
#define GAME_SCREEN_HEIGHT  800

// Game lanes (2 columns across the width, with tree margins on sides)
#define GAME_NUM_LANES      2
#define TREE_MARGIN         60   // Width of tree area on each side
#define ROAD_WIDTH          (GAME_SCREEN_WIDTH - 2 * TREE_MARGIN)
#define GAME_LANE_WIDTH     (ROAD_WIDTH / GAME_NUM_LANES)

// Car configuration (car is near the bottom, moves left/right between lanes)
#define CAR_WIDTH           80
#define CAR_HEIGHT          110
#define CAR_Y_POSITION      (GAME_SCREEN_HEIGHT - CAR_HEIGHT - 40)

// Obstacle configuration (scroll from top to bottom)
#define OBSTACLE_WIDTH      70
#define OBSTACLE_HEIGHT     100
#define MAX_OBSTACLES       3   // Support 3 obstacles on screen at once

// Brake zone configuration
#define BRAKE_WARNING_DISTANCE  300  // When brake becomes enabled
#define SKID_TOTAL_FRAMES       20   // How many frames the skid animation lasts

// Game states
typedef enum {
    GAME_STATE_STANDBY,     // Screen off, waiting
    GAME_STATE_READY,       // Show "READY?" message, waiting for B press
    GAME_STATE_COUNTDOWN,   // Show 3, 2, 1 countdown
    GAME_STATE_PLAYING,     // Active gameplay
    GAME_STATE_SKIDDING,    // Car is skidding after successful brake
    GAME_STATE_RESULTS      // Show score/collisions
} game_state_t;

// Car position (2 lanes only)
typedef enum {
    CAR_LANE_LEFT = 0,
    CAR_LANE_RIGHT = 1
} car_lane_t;

// Game input commands (for CLI or GPIO)
typedef enum {
    GAME_INPUT_STEER_LEFT,
    GAME_INPUT_STEER_RIGHT,
    GAME_INPUT_BRAKE,
    GAME_INPUT_RESET,
    GAME_INPUT_START
} game_input_t;

// Obstacle data (scrolls vertically from top to bottom)
typedef struct {
    int16_t x;      // X position (lane center)
    int16_t y;      // Y position (scrolling position)
    uint8_t lane;
    bool active;
    uint16_t color;  // RGB565 format
} obstacle_t;

// Brake zone data - blocks ALL lanes, must brake!
typedef struct {
    int16_t y_position;     // Y position of brake obstacles
    bool active;            // Brake zone is spawned
    bool enabled;           // Brake button is now effective
    bool success;           // Player braked successfully
} brake_zone_t;

// Skid animation data
typedef struct {
    bool active;
    uint8_t current_frame;
    uint8_t total_frames;
} skid_t;

// Game state data
typedef struct {
    game_state_t state;
    car_lane_t car_lane;
    int16_t car_x;  // Actual X position for smooth movement
    
    uint16_t scroll_offset;     // For scrolling road effect
    uint16_t score;
    uint8_t round_number;       // Current round (0-based)
    uint8_t total_rounds;       // Total rounds to play
    uint8_t collision_count;    // Number of collisions this round
    uint8_t collision_blink;    // Frames remaining for collision blink effect
    
    obstacle_t obstacle;        // Regular obstacle (one at a time)
    obstacle_t obstacles[MAX_OBSTACLES];  // Multiple obstacles array
    uint8_t active_obstacles;   // Count of active obstacles
    brake_zone_t brake_zone;    // Brake zone (spawns AFTER regular obstacle)
    skid_t skid;                // Skid animation state
    
    uint8_t countdown;          // Countdown value (3, 2, 1)
    uint32_t countdown_timer;   // Timer for countdown
    
    uint8_t obstacle_lockout;   // Prevent spawning obstacles too close
    uint8_t obstacles_passed;   // Count of obstacles dodged this round
    bool brake_zone_pending;    // True when we should spawn brake zone next
    uint32_t game_time_ms;      // Game timer
    
} game_data_t;

// Message for input queue
typedef struct {
    game_input_t input;
} game_input_msg_t;

// Message for LCD rendering commands
typedef enum {
    LCD_CMD_CLEAR_SCREEN,
    LCD_CMD_DRAW_TEXT,
    LCD_CMD_DRAW_RECT,
    LCD_CMD_DRAW_FRAME,      // Draw complete frame (road + all objects)
    LCD_CMD_DRAW_COUNTDOWN,  // Draw countdown number
    LCD_CMD_DRAW_CAR,
    LCD_CMD_DRAW_OBSTACLE,
    LCD_CMD_DRAW_ROAD,
    LCD_CMD_DRAW_BRAKE_ZONE
} lcd_command_type_t;

typedef struct {
    lcd_command_type_t cmd;
    union {
        struct {
            uint16_t color;  // RGB565 format
        } clear;
        
        struct {
            char text[64];
            int16_t x;
            int16_t y;
            uint16_t color;  // RGB565 format
        } text;
        
        struct {
            int16_t x;
            int16_t y;
            int16_t w;
            int16_t h;
            uint16_t color;  // RGB565 format
            bool filled;
        } rect;
        
        struct {
            car_lane_t lane;
        } car;
        
        struct {
            obstacle_t obstacle;
        } obstacle;
        
        struct {
            uint16_t offset;
        } road;
        
        struct {
            brake_zone_t zone;
        } brake_zone;
        
        struct {
            uint8_t number;  // 3, 2, or 1
        } countdown;
        
        struct {
            uint16_t scroll_offset;
            car_lane_t car_lane;
            obstacle_t obstacle;        // Legacy single obstacle (for compatibility)
            obstacle_t obstacles[MAX_OBSTACLES];  // Multiple obstacles array
            uint8_t active_obstacles;   // Count of active obstacles
            brake_zone_t brake_zone;
            skid_t skid;
            uint8_t collision_blink;    // >0 means car should blink (frames remaining)
        } frame;
    } data;
} lcd_game_msg_t;

// Queue handles
extern QueueHandle_t q_game_input;
extern QueueHandle_t q_lcd_game;

// Public functions
bool task_game_init(SemaphoreHandle_t *spi_semaphore);
void task_game(void *arg);

#endif // __TASK_GAME_H__
