#include "task_lcd.h"
#include "task_game.h"
#include "RA8875.h"
#include <stdlib.h>
#include <string.h>

QueueHandle_t q_lcd_rect;
QueueHandle_t q_lcd_pwm;

static cyhal_gpio_t lcd_cs_pin = NC;
static cyhal_spi_t *lcd_spi = NULL;
void task_lcd(void *arg);
static BaseType_t cli_handler_lcd_draw_rect(char *pcWriteBuffer, size_t xWriteBufferLen, const char *pcCommandString);
static BaseType_t cli_handler_lcd_pwm(char *pcWriteBuffer, size_t xWriteBufferLen, const char *pcCommandString);

// Hardware display is 800x480 landscape
// We want to use it as 480x800 portrait (rotate 90 degrees clockwise)
#define HW_WIDTH  800
#define HW_HEIGHT 480

// Previous frame state for differential updates
static car_lane_t prev_car_lane = CAR_LANE_LEFT;
static obstacle_t prev_obstacle;
static brake_zone_t prev_brake_zone;
static bool game_screen_initialized = false;
static bool first_frame = true;  // Force draw everything on first frame
static uint16_t prev_scroll_offset = 0;
static uint8_t prev_collision_blink = 0;
static int16_t prev_obstacle_y = -100;  // Track obstacle Y for minimal redraws
static int16_t prev_brake_y = -100;     // Track brake zone Y for minimal redraws
static bool prev_skid_active = false;   // Track skid state

// Double buffering - which layer we're drawing to (0 or 1)
static uint8_t draw_layer = 0;
static uint8_t display_layer = 0;

// RGB565 Color definitions (16-bit: RRRRR GGGGGG BBBBB)
#define COLOR_BLACK     0x0000
#define COLOR_WHITE     0xFFFF
#define COLOR_RED       0xF800   // Pure red
#define COLOR_GREEN     0x07E0   // Pure green  
#define COLOR_BLUE      0x001F   // Pure blue
#define COLOR_YELLOW    0xFFE0   // Yellow (red + green)
#define COLOR_DARK_GRAY 0x2104   // Very dark gray for road (RGB: 32,32,32)
#define COLOR_ROAD_GRAY 0x0000   // Black for road surface (was gray)
#define COLOR_TREE_GREEN 0x07E0  // Pure bright green for tree foliage
#define COLOR_TREE_DARK  0x0000  // Black background for tree margins
#define COLOR_TREE_TRUNK 0x4A00  // Brown for tree trunks
#define COLOR_CAR_BLUE  0x001F   // Bright blue for car
#define COLOR_ORANGE    0xFD20   // Orange for brake zone warning

static void lcd_fill_portrait(int16_t px, int16_t py, int16_t pw, int16_t ph, uint16_t color) {
    // Clip to portrait bounds
    if (px < 0) { pw += px; px = 0; }
    if (py < 0) { ph += py; py = 0; }
    if (px + pw > GAME_SCREEN_WIDTH) pw = GAME_SCREEN_WIDTH - px;
    if (py + ph > GAME_SCREEN_HEIGHT) ph = GAME_SCREEN_HEIGHT - py;
    if (pw <= 0 || ph <= 0) return;
    
    // Convert portrait to hardware landscape (90 degree CW rotation)
    // Portrait top-left (px, py) -> hardware (py, 479-px)
    // Portrait bottom-right (px+pw-1, py+ph-1) -> hardware (py+ph-1, 479-(px+pw-1))
    int16_t hx = py;
    int16_t hy = (HW_HEIGHT - 1) - (px + pw - 1);
    int16_t hw = ph;  // portrait height becomes hardware width
    int16_t hh = pw;  // portrait width becomes hardware height
    
    if (hx < 0) { hw += hx; hx = 0; }
    if (hy < 0) { hh += hy; hy = 0; }
    if (hx + hw > HW_WIDTH) hw = HW_WIDTH - hx;
    if (hy + hh > HW_HEIGHT) hh = HW_HEIGHT - hy;
    if (hw <= 0 || hh <= 0) return;
    
    fillRect(hx, hy, hw, hh, color);
}

// Helper to clamp a value between min and max
static inline int16_t clamp16(int16_t val, int16_t min, int16_t max) {
    if (val < min) return min;
    if (val > max) return max;
    return val;
}

// Draw a hardware-accelerated triangle in portrait coordinates
// Convert portrait (px, py) to hardware (py, 479-px)
static void lcd_fill_triangle_portrait(int16_t px0, int16_t py0, 
                                        int16_t px1, int16_t py1,
                                        int16_t px2, int16_t py2,
                                        uint16_t color) {
    // Clamp portrait coordinates to valid screen bounds
    px0 = clamp16(px0, 0, GAME_SCREEN_WIDTH - 1);
    px1 = clamp16(px1, 0, GAME_SCREEN_WIDTH - 1);
    px2 = clamp16(px2, 0, GAME_SCREEN_WIDTH - 1);
    py0 = clamp16(py0, 0, GAME_SCREEN_HEIGHT - 1);
    py1 = clamp16(py1, 0, GAME_SCREEN_HEIGHT - 1);
    py2 = clamp16(py2, 0, GAME_SCREEN_HEIGHT - 1);
    
    // Convert all 3 points from portrait to hardware coordinates
    int16_t hx0 = py0;
    int16_t hy0 = (HW_HEIGHT - 1) - px0;
    int16_t hx1 = py1;
    int16_t hy1 = (HW_HEIGHT - 1) - px1;
    int16_t hx2 = py2;
    int16_t hy2 = (HW_HEIGHT - 1) - px2;
    
    fillTriangle(hx0, hy0, hx1, hy1, hx2, hy2, color);
}

static void lcd_draw_triangle_portrait(int16_t px0, int16_t py0, 
                                        int16_t px1, int16_t py1,
                                        int16_t px2, int16_t py2,
                                        uint16_t color) {
    // Convert all 3 points from portrait to hardware coordinates
    int16_t hx0 = py0;
    int16_t hy0 = (HW_HEIGHT - 1) - px0;
    int16_t hx1 = py1;
    int16_t hy1 = (HW_HEIGHT - 1) - px1;
    int16_t hx2 = py2;
    int16_t hy2 = (HW_HEIGHT - 1) - px2;
    
    drawTriangle(hx0, hy0, hx1, hy1, hx2, hy2, color);
}

// Draw a multi-layered pine tree at position (center_x, top_y)
// Uses hardware-accelerated triangles for speed
// Creates a realistic 3-layer pine tree design
static void draw_tree(int16_t center_x, int16_t top_y) {
    // Tree dimensions
    const int16_t LAYER1_WIDTH = 35;     // Top layer (smallest)
    const int16_t LAYER2_WIDTH = 48;     // Middle layer
    const int16_t LAYER3_WIDTH = 60;     // Bottom layer (widest)
    const int16_t LAYER_HEIGHT = 25;     // Height of each triangle layer
    const int16_t TRUNK_WIDTH = 14;
    const int16_t TRUNK_HEIGHT = 20;

    // Define green shades for depth (darker to lighter from back to front)
    #define COLOR_PINE_DARK   0x0320   // Dark green (background layer)
    #define COLOR_PINE_MID    0x04E0   // Medium green (middle layer)
    #define COLOR_PINE_LIGHT  0x07E0   // Bright green (front layer)

    int16_t current_y = top_y;

    // Layer 1 (top - smallest, brightest)
    int16_t tip1_x = center_x;
    int16_t tip1_y = current_y;
    int16_t left1_x = center_x - LAYER1_WIDTH / 2;
    int16_t right1_x = center_x + LAYER1_WIDTH / 2;
    int16_t base1_y = current_y + LAYER_HEIGHT;
    lcd_fill_triangle_portrait(tip1_x, tip1_y, left1_x, base1_y, right1_x, base1_y, COLOR_PINE_LIGHT);

    // Layer 2 (middle - medium width, medium shade)
    current_y += LAYER_HEIGHT - 8;  // Overlap slightly for connected look
    int16_t tip2_x = center_x;
    int16_t tip2_y = current_y;
    int16_t left2_x = center_x - LAYER2_WIDTH / 2;
    int16_t right2_x = center_x + LAYER2_WIDTH / 2;
    int16_t base2_y = current_y + LAYER_HEIGHT;
    lcd_fill_triangle_portrait(tip2_x, tip2_y, left2_x, base2_y, right2_x, base2_y, COLOR_PINE_MID);

    // Layer 3 (bottom - widest, darkest for depth)
    current_y += LAYER_HEIGHT - 8;  // Overlap slightly
    int16_t tip3_x = center_x;
    int16_t tip3_y = current_y;
    int16_t left3_x = center_x - LAYER3_WIDTH / 2;
    int16_t right3_x = center_x + LAYER3_WIDTH / 2;
    int16_t base3_y = current_y + LAYER_HEIGHT;
    lcd_fill_triangle_portrait(tip3_x, tip3_y, left3_x, base3_y, right3_x, base3_y, COLOR_PINE_DARK);

    // Draw trunk (brown rectangle below bottom layer)
    int16_t trunk_x = center_x - TRUNK_WIDTH / 2;
    int16_t trunk_y = base3_y;
    lcd_fill_portrait(trunk_x, trunk_y, TRUNK_WIDTH, TRUNK_HEIGHT, COLOR_TREE_TRUNK);
}

// Draw static trees on both margins (called once on init)
static void draw_static_trees(void) {
    // Tree spacing and dimensions
    const int16_t TREE_SPACING = 140;  // Distance between trees

    // Draw dark green background for tree margins
    lcd_fill_portrait(0, 0, TREE_MARGIN, GAME_SCREEN_HEIGHT, COLOR_TREE_DARK);
    lcd_fill_portrait(GAME_SCREEN_WIDTH - TREE_MARGIN, 0, TREE_MARGIN, GAME_SCREEN_HEIGHT, COLOR_TREE_DARK);

    // Draw trees on left side (centered in left margin)
    int16_t left_tree_center = TREE_MARGIN / 2;
    for (int16_t y = 20; y < GAME_SCREEN_HEIGHT; y += TREE_SPACING) {
        draw_tree(left_tree_center, y);
    }

    // Draw trees on right side (centered in right margin)
    // Right margin starts at (GAME_SCREEN_WIDTH - TREE_MARGIN) = 420
    // Center of right margin = 420 + TREE_MARGIN/2 = 420 + 30 = 450
    // But we need to shift left by a few pixels to avoid edge clipping
    // Tree widest layer is 60px, so half is 30px. 450 + 30 = 480 (edge!)
    // Shift center to 447 so right edge is 447 + 30 = 477 (safe)
    int16_t right_tree_center = GAME_SCREEN_WIDTH - TREE_MARGIN + (TREE_MARGIN / 2) - 3;
    for (int16_t y = 20; y < GAME_SCREEN_HEIGHT; y += TREE_SPACING) {
        draw_tree(right_tree_center, y);
    }
}



// Helper to draw text in portrait mode
// With VDIR set, the coordinate system is adjusted
static void lcd_draw_text_portrait(const char* text, int16_t px, int16_t py, uint16_t color, uint8_t scale) {
    int str_len = strlen(text);
    if (str_len == 0) return;
    
    // With 90° rotation + VDIR:
    // The RA8875 draws text starting at cursor and flowing in a direction
    // We need to set the cursor so text appears at our desired portrait position
    
    // For portrait mode:
    // px (0-479) = horizontal position from left edge
    // py (0-799) = vertical position from top
    
    // Hardware coordinates after VDIR:
    // hx controls vertical position on screen (portrait Y)
    // hy controls horizontal position on screen (portrait X), but inverted
    int16_t hx = py;
    int16_t hy = (HW_HEIGHT - 1) - px;  // Invert X for proper left-to-right
    
    // Set up rotated text mode (with VDIR fix for mirroring)
    RA8875_textModeRotated();
    RA8875_textEnlarge(scale);
    RA8875_textTransparent(color);
    
    // Set cursor and write text
    RA8875_textSetCursor(hx, hy);
    RA8875_textWrite(text, str_len);
}

static const CLI_Command_Definition_t xLcdDrawRect = {
    "lcd_rect",
    "\r\nlcd_rect <x> <y> <w> <h> <color> <filled>\r\n",
    cli_handler_lcd_draw_rect,
    6
};

static const CLI_Command_Definition_t xLcdPwm = {
    "lcd_pwm",
    "\r\nlcd_pwm <brightness>\r\n  0=off, 255=full brightness\r\n",
    cli_handler_lcd_pwm,
    1
};

static BaseType_t cli_handler_lcd_draw_rect(char *pcWriteBuffer, size_t xWriteBufferLen, const char *pcCommandString){
    const char *pcx, *pcy, *pcw, *pch, *pccolor,*pcfilled;
    BaseType_t xX, xY, xw, xH, xcolor, xfilled;

    pcx  = FreeRTOS_CLIGetParameter(pcCommandString, 1, &xX);
    pcy  = FreeRTOS_CLIGetParameter(pcCommandString, 2, &xY);
    pcw  = FreeRTOS_CLIGetParameter(pcCommandString, 3, &xw);
    pch  = FreeRTOS_CLIGetParameter(pcCommandString, 4, &xH);
    pccolor  = FreeRTOS_CLIGetParameter(pcCommandString, 5, &xcolor);
    pcfilled  = FreeRTOS_CLIGetParameter(pcCommandString, 6, &xfilled);

    if (!pcx || !pcy || !pcw || !pch || !pccolor || !pcfilled) {
        snprintf(pcWriteBuffer, xWriteBufferLen, "Error: Missing arguments.\r\n");
        return pdFALSE;
    }

    lcd_rect_msg_t msg;
    msg.x = (int16_t)strtoul(pcx, NULL, 10);
    msg.y = (int16_t)strtoul(pcy, NULL, 10);
    msg.w = (int16_t)strtoul(pcw, NULL, 10);
    msg.h = (int16_t)strtoul(pch, NULL, 10);
    msg.color = (uint8_t)strtoul(pccolor, NULL, 0);
    msg.filled = (bool)strtoul(pcfilled, NULL, 10);
    
    xQueueSendToBack(q_lcd_rect, &msg, portMAX_DELAY);
    snprintf(pcWriteBuffer, xWriteBufferLen,
        "Drawing rectangle: x=%d y=%d w=%d h=%d color=0x%02X filled=%d\r\n",
        msg.x, msg.y, msg.w, msg.h, msg.color, msg.filled);

    return pdFALSE;
}

static BaseType_t cli_handler_lcd_pwm(char *pcWriteBuffer, size_t xWriteBufferLen, const char *pcCommandString){
    const char *pcbrightness;
    BaseType_t xbrightness;

    pcbrightness = FreeRTOS_CLIGetParameter(pcCommandString, 1, &xbrightness);

    if (!pcbrightness) {
        snprintf(pcWriteBuffer, xWriteBufferLen, "Error: Missing brightness argument.\r\n");
        return pdFALSE;
    }

    lcd_pwm_msg_t msg;
    msg.brightness = (uint8_t)strtoul(pcbrightness, NULL, 10);
    
    xQueueSendToBack(q_lcd_pwm, &msg, portMAX_DELAY);
    snprintf(pcWriteBuffer, xWriteBufferLen,
        "Setting backlight brightness: %d\r\n",
        msg.brightness);

    return pdFALSE;
}

bool task_lcd_resources_init(SemaphoreHandle_t *spi_semaphore, cyhal_spi_t *spi_obj, cyhal_gpio_t cs_pin){
    if (spi_semaphore == NULL || spi_obj == NULL || cs_pin == NC){
        return false;
    }
    lcd_spi = spi_obj;
    lcd_cs_pin = cs_pin;
    
    RA8875_init(lcd_spi, cs_pin);
    q_lcd_rect = xQueueCreate(5, sizeof(lcd_rect_msg_t));
    q_lcd_pwm = xQueueCreate(5, sizeof(lcd_pwm_msg_t));
   
    FreeRTOS_CLIRegisterCommand(&xLcdDrawRect);
    FreeRTOS_CLIRegisterCommand(&xLcdPwm);

    if(xTaskCreate(task_lcd, "LCD", 
        10*configMINIMAL_STACK_SIZE,
        spi_semaphore,
        tskIDLE_PRIORITY +1, NULL) != pdPASS){
            return false;
        }

    return true;
}

void task_lcd(void *arg){
    SemaphoreHandle_t *semaphore_lcd = NULL;
    lcd_rect_msg_t rect_msg;
    lcd_pwm_msg_t pwm_msg;
    static bool lcd_initialized = false;
    
    if(arg != NULL){
        semaphore_lcd = (SemaphoreHandle_t *)arg;
    } else {
        CY_ASSERT(0);
    }
    
    if (!lcd_initialized) {
        // Wait for RA8875 to be fully ready after power-on
        // This delay is critical for standalone boot (without debugger)
        // Extended to 2 seconds to ensure power rails are stable
        vTaskDelay(pdMS_TO_TICKS(2000));
        
        xSemaphoreTake(*semaphore_lcd, portMAX_DELAY);
        
        // Retry initialization up to 5 times
        bool init_success = false;
        for (int retry = 0; retry < 5 && !init_success; retry++) {
            if (retry > 0) {
                xSemaphoreGive(*semaphore_lcd);
                vTaskDelay(pdMS_TO_TICKS(1000));  // Wait longer between retries
                xSemaphoreTake(*semaphore_lcd, portMAX_DELAY);
            }
            init_success = RA8875_initialize();
        }
        
        if (init_success) {
            // Enable 2-layer mode for double buffering (only works in 8bpp)
            RA8875_enableLayers();
            
            // Initialize both layers to black
            RA8875_writeTo(0);
            fillScreen(0x00);
            RA8875_writeTo(1);
            fillScreen(0x00);
            
            // Start drawing to layer 0, displaying layer 0
            draw_layer = 0;
            display_layer = 0;
            RA8875_writeTo(draw_layer);
            RA8875_display(display_layer);
        }
        lcd_initialized = true;
        xSemaphoreGive(*semaphore_lcd);
    }
    
    while(1){
        lcd_game_msg_t game_msg;
        if (xQueueReceive(q_lcd_game, &game_msg, 0) == pdTRUE) {
            xSemaphoreTake(*semaphore_lcd, portMAX_DELAY);
            
            switch (game_msg.cmd) {
                case LCD_CMD_CLEAR_SCREEN:
                    fillScreen(game_msg.data.clear.color);
                    game_screen_initialized = false;  // Reset for next game
                    break;
                    
                case LCD_CMD_DRAW_TEXT:
                    lcd_draw_text_portrait(game_msg.data.text.text,
                                          game_msg.data.text.x,
                                          game_msg.data.text.y,
                                          game_msg.data.text.color,
                                          2);  // Scale 2x
                    break;
                    
                case LCD_CMD_DRAW_RECT:
                    if (game_msg.data.rect.filled) {
                        lcd_fill_portrait(game_msg.data.rect.x, game_msg.data.rect.y,
                                         game_msg.data.rect.w, game_msg.data.rect.h,
                                         game_msg.data.rect.color);
                    }
                    break;
                    
                case LCD_CMD_DRAW_CAR:
                    {
                        // Car position in portrait coords
                        int16_t car_x = game_msg.data.car.lane * GAME_LANE_WIDTH + 
                                       (GAME_LANE_WIDTH - CAR_WIDTH) / 2;
                        int16_t car_y = CAR_Y_POSITION;
                        
                        // Draw car as bright blue rectangle
                        lcd_fill_portrait(car_x, car_y, CAR_WIDTH, CAR_HEIGHT, COLOR_CAR_BLUE);
                        
                        // Add a white outline to make it visible
                        lcd_fill_portrait(car_x + 5, car_y + 5, CAR_WIDTH - 10, 10, COLOR_WHITE);
                        lcd_fill_portrait(car_x + 5, car_y + CAR_HEIGHT - 15, CAR_WIDTH - 10, 10, COLOR_WHITE);
                    }
                    break;
                    
                case LCD_CMD_DRAW_OBSTACLE:
                    if (game_msg.data.obstacle.obstacle.active) {
                        lcd_fill_portrait(game_msg.data.obstacle.obstacle.x,
                                         game_msg.data.obstacle.obstacle.y,
                                         OBSTACLE_WIDTH, OBSTACLE_HEIGHT,
                                         COLOR_RED);
                    }
                    break;
                    
                case LCD_CMD_DRAW_ROAD:
                    {
                        // This shouldn't be called anymore - use LCD_CMD_DRAW_FRAME
                        fillScreen(COLOR_BLACK);
                    }
                    break;
                    
                case LCD_CMD_DRAW_BRAKE_ZONE:
                    // Handled in LCD_CMD_DRAW_FRAME
                    break;
                
                case LCD_CMD_DRAW_FRAME:
                    {
                        // DOUBLE BUFFERING: Switch to back buffer for drawing
                        uint8_t back_buffer = 1 - display_layer;
                        RA8875_writeTo(back_buffer);
                        
                        // First frame: initialize both layers
                        if (!game_screen_initialized) {
                            // Initialize back buffer
                            fillScreen(COLOR_BLACK);
                            draw_static_trees();
                            lcd_fill_portrait(TREE_MARGIN, 0, ROAD_WIDTH, GAME_SCREEN_HEIGHT, COLOR_ROAD_GRAY);
                            
                            // Also initialize front buffer
                            RA8875_writeTo(display_layer);
                            fillScreen(COLOR_BLACK);
                            draw_static_trees();
                            lcd_fill_portrait(TREE_MARGIN, 0, ROAD_WIDTH, GAME_SCREEN_HEIGHT, COLOR_ROAD_GRAY);
                            
                            // Switch back to back buffer for this frame
                            RA8875_writeTo(back_buffer);
                            
                            game_screen_initialized = true;
                            first_frame = true;
                            memset(&prev_obstacle, 0, sizeof(prev_obstacle));
                            prev_car_lane = game_msg.data.frame.car_lane;
                            prev_brake_zone.active = false;
                            prev_skid_active = false;
                            prev_scroll_offset = 0;
                            prev_collision_blink = 0;
                            prev_obstacle_y = -100;
                            prev_brake_y = -100;
                        }
                        
                        // === REDRAW EVERYTHING ON BACK BUFFER ===
                        // Clear just the road area (trees are static)
                        lcd_fill_portrait(TREE_MARGIN, 0, ROAD_WIDTH, GAME_SCREEN_HEIGHT, COLOR_ROAD_GRAY);
                        
                        int offset = game_msg.data.frame.scroll_offset % 60;
                        int center_x = TREE_MARGIN + ROAD_WIDTH / 2;

                        // Draw center lane divider with scrolling offset (WHITE dashed line)
                        for (int y = -60 + offset; y < GAME_SCREEN_HEIGHT; y += 60) {
                            if (y >= 0 && y < GAME_SCREEN_HEIGHT - 30) {
                                lcd_fill_portrait(center_x - 3, y, 6, 30, COLOR_WHITE);
                            }
                        }
                        
                        // Draw brake zone if active
                        if (game_msg.data.frame.brake_zone.active) {
                            int16_t zone_y = game_msg.data.frame.brake_zone.y_position;
                            if (zone_y >= -OBSTACLE_HEIGHT && zone_y < GAME_SCREEN_HEIGHT) {
                                uint16_t brake_color = game_msg.data.frame.brake_zone.enabled ? COLOR_ORANGE : COLOR_RED;
                                lcd_fill_portrait(TREE_MARGIN, zone_y, ROAD_WIDTH, OBSTACLE_HEIGHT, brake_color);
                            }
                        }
                        
                        // Draw all obstacles
                        for (int i = 0; i < MAX_OBSTACLES; i++) {
                            if (game_msg.data.frame.obstacles[i].active) {
                                int16_t obs_y = game_msg.data.frame.obstacles[i].y;
                                if (obs_y >= -OBSTACLE_HEIGHT && obs_y < GAME_SCREEN_HEIGHT) {
                                    lcd_fill_portrait(game_msg.data.frame.obstacles[i].x, obs_y,
                                                     OBSTACLE_WIDTH, OBSTACLE_HEIGHT, COLOR_RED);
                                }
                            }
                        }
                        
                        // Draw skid effect if actively skidding - use visible gray on black road
                        int16_t car_x = TREE_MARGIN + game_msg.data.frame.car_lane * GAME_LANE_WIDTH + 
                                       (GAME_LANE_WIDTH - CAR_WIDTH) / 2;
                        int16_t car_y = CAR_Y_POSITION;
                        
                        if (game_msg.data.frame.skid.active) {
                            // Skid marks behind the car - bright gray to be visible on black road
                            uint16_t skid_color = 0x6B6D;  // Medium gray, visible on black
                            lcd_fill_portrait(car_x + 10, car_y + CAR_HEIGHT, 15, 50, skid_color);
                            lcd_fill_portrait(car_x + CAR_WIDTH - 25, car_y + CAR_HEIGHT, 15, 50, skid_color);
                        }
                        
                        // Draw car - collision blink effect
                        bool show_car = true;
                        if (game_msg.data.frame.collision_blink > 0) {
                            show_car = (game_msg.data.frame.collision_blink % 2) == 0;
                        }
                        
                        if (show_car) {
                            // Main car body - blue
                            lcd_fill_portrait(car_x, car_y, CAR_WIDTH, CAR_HEIGHT, COLOR_CAR_BLUE);
                            // White headlights/details
                            lcd_fill_portrait(car_x + 10, car_y + 8, CAR_WIDTH - 20, 12, COLOR_WHITE);
                            lcd_fill_portrait(car_x + 10, car_y + CAR_HEIGHT - 20, CAR_WIDTH - 20, 12, COLOR_WHITE);
                        }
                        // If car is hidden (blink), road is already drawn black
                        
                        // === SWAP BUFFERS ===
                        // Now show the back buffer we just drew to
                        display_layer = back_buffer;
                        RA8875_display(display_layer);
                        
                        first_frame = false;
                    }
                    break;
                
                case LCD_CMD_DRAW_COUNTDOWN:
                    {
                        // Draw large countdown number in center of screen
                        char num_str[2];
                        snprintf(num_str, 2, "%d", game_msg.data.countdown.number);

                        // Clear previous number area - centered on 480x800 screen
                        lcd_fill_portrait(200, 360, 80, 80, COLOR_BLACK);

                        // Draw the number centered (480x800 portrait: center = 240, 400)
                        lcd_draw_text_portrait(num_str, 240, 400, COLOR_WHITE, 3);
                    }
                    break;
                    
                default:
                    break;
            }
            
            xSemaphoreGive(*semaphore_lcd);
        }
        
        // Check for PWM commands
        if (xQueueReceive(q_lcd_pwm, &pwm_msg, 0) == pdTRUE) {
            xSemaphoreTake(*semaphore_lcd, portMAX_DELAY);
            uint8_t duty_percent = (pwm_msg.brightness * 100) / 255;
            RA8875_set_backlight_pwm(duty_percent);
            xSemaphoreGive(*semaphore_lcd);
        }
        
        // Check for CLI rect commands
        if (xQueueReceive(q_lcd_rect, &rect_msg, pdMS_TO_TICKS(10)) == pdTRUE) {
            xSemaphoreTake(*semaphore_lcd, portMAX_DELAY);
            if (rect_msg.filled) {
                fillRect(rect_msg.x, rect_msg.y, rect_msg.w, rect_msg.h, rect_msg.color);
            } else {
                drawRect(rect_msg.x, rect_msg.y, rect_msg.w, rect_msg.h, rect_msg.color);
            }
            xSemaphoreGive(*semaphore_lcd);
        }
    }
}
