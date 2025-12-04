#include "RA8875.h"
#include "cy_result.h"
#include "cyhal_gpio.h"
#include <stdbool.h>
#include "FreeRTOS.h"
#include "task.h"

uint8_t _rotation = 0;
uint8_t _voffset = 0;
uint8_t _textScale = 0;

cyhal_spi_t *RA8875_spi_obj = NULL;
cyhal_gpio_t RA8875_cs_pin = NC;

void rectHelper(int16_t x, int16_t y, int16_t w, int16_t h,
                                 uint16_t color, bool filled);
//system clock set to 60 Mhz
bool waitPoll(uint8_t regname, uint8_t waitflag) {
  /* Wait for the command to finish */
  while (1) {
    uint8_t temp = RA8875_read_reg(regname);
    if (!(temp & waitflag))
      return true;
  }
  return false; 
}


void PLL_init(){
    ///screen size is 800 * 480
    RA8875_write_reg(PLLC1, PLLC_DIV_1 + 11);
    vTaskDelay(pdMS_TO_TICKS(10));  // Wait for PLL1 to stabilize
    RA8875_write_reg(PLLC2, PLLC2_DIV4);
    vTaskDelay(pdMS_TO_TICKS(10));  // Wait for PLL2 to stabilize
}

bool RA8875_init(cyhal_spi_t *spi_obj, cyhal_gpio_t cs_pin){
   cy_rslt_t rslt;
    if(spi_obj == NULL || cs_pin == NC ){
        return false;
    }
    RA8875_spi_obj = spi_obj;
    RA8875_cs_pin = cs_pin;
    
    //init cs_pin
    rslt = cyhal_gpio_init(cs_pin, CYHAL_GPIO_DIR_OUTPUT, CYHAL_GPIO_DRIVE_STRONG, 1);
    CY_ASSERT(rslt == CY_RSLT_SUCCESS);
    cyhal_system_delay_ms(10);  // CS pin settle
    
    //wait pin - input and reset pin - output, both are active low
    rslt = cyhal_gpio_init(PIN_RA8875_WAIT, CYHAL_GPIO_DIR_INPUT, CYHAL_GPIO_DRIVE_NONE, 1);
    CY_ASSERT(rslt == CY_RSLT_SUCCESS);
    cyhal_system_delay_ms(10);  // Wait pin settle
    
    rslt = cyhal_gpio_init(PIN_RA8875_RESET, CYHAL_GPIO_DIR_OUTPUT, CYHAL_GPIO_DRIVE_STRONG, 1);
    CY_ASSERT(rslt == CY_RSLT_SUCCESS);
    cyhal_system_delay_ms(10);  // Reset pin settle

    // Hardware reset sequence - extended timing for reliable startup
    cyhal_gpio_write(PIN_RA8875_RESET, 1);
    cyhal_system_delay_ms(50);   // Ensure HIGH before reset
    cyhal_gpio_write(PIN_RA8875_RESET, 0);
    cyhal_system_delay_ms(200);  // Hold reset LOW longer
    cyhal_gpio_write(PIN_RA8875_RESET, 1);
    cyhal_system_delay_ms(500);  // Wait much longer after reset for RA8875 to boot
    _rotation = 0;

    // Configure backlight pin as simple GPIO output HIGH
    // The actual backlight is controlled by RA8875's PWM1 output to FAN5333B

    cyhal_system_delay_ms(10);  // Backlight pin settle

    return true;


}
bool RA8875_initialize(){
    
    uint8_t x = RA8875_read_reg(0);
    if (x != 0x75){
        return false;
    }

    PLL_init();
    vTaskDelay(pdMS_TO_TICKS(50));  // Wait after PLL init
    
    //8-bit color (256 colors), 8-bit MCU interface
    RA8875_write_reg(SYSR, 0x00);
    vTaskDelay(pdMS_TO_TICKS(5));  // Wait after SYSR


     /* Timing values */
    uint8_t pixclk;
    uint8_t hsync_start;
    uint8_t hsync_pw;
    uint8_t hsync_finetune;
    uint8_t hsync_nondisp;
    uint8_t vsync_pw;
    uint16_t vsync_nondisp;
    uint16_t vsync_start;

    pixclk = (PCSR_PDATL | PCSR_DIV2); //30mhz pixel clk
    hsync_nondisp = 26;
    hsync_start = 32;
    hsync_pw = 96;
    hsync_finetune = 0;
    vsync_nondisp = 32;
    vsync_start = 23;
    vsync_pw = 2;
    _voffset = 0;

    RA8875_write_reg(PCSR, pixclk);
    vTaskDelay(pdMS_TO_TICKS(5));  // Wait after pixel clock set

    RA8875_write_reg(HWDR, (WIDTH/8) -1);
    vTaskDelay(pdMS_TO_TICKS(2));
    RA8875_write_reg(HNDFTR, hsync_finetune);
    vTaskDelay(pdMS_TO_TICKS(2));
    RA8875_write_reg(HNDR, (hsync_nondisp - hsync_finetune - 2) /
                            8);
    vTaskDelay(pdMS_TO_TICKS(2));
    RA8875_write_reg(HSTR, (hsync_start/8)-1);
    vTaskDelay(pdMS_TO_TICKS(2));
    RA8875_write_reg(HPWR, (hsync_pw/8) -1);
    vTaskDelay(pdMS_TO_TICKS(2));

    RA8875_write_reg(VDHR0, (uint16_t)(HEIGHT - 1 + _voffset) & 0xFF);
    vTaskDelay(pdMS_TO_TICKS(2));
    RA8875_write_reg(VDHR1, (uint16_t)(HEIGHT - 1 + _voffset) >> 8);
    vTaskDelay(pdMS_TO_TICKS(2));

    RA8875_write_reg(VNDR0, vsync_nondisp -1 );
    vTaskDelay(pdMS_TO_TICKS(2));
    RA8875_write_reg(VNDR1, vsync_nondisp >> 8);
    vTaskDelay(pdMS_TO_TICKS(2));
    RA8875_write_reg(VSTR0, vsync_start - 1);
    vTaskDelay(pdMS_TO_TICKS(2));
    RA8875_write_reg(VSTR1, vsync_start >> 8);
    vTaskDelay(pdMS_TO_TICKS(2));

    RA8875_write_reg(VPWR, vsync_pw -1);
    vTaskDelay(pdMS_TO_TICKS(2));
    
    /* Set active window X */
    RA8875_write_reg(HSAW0, 0);
    vTaskDelay(pdMS_TO_TICKS(2));
    RA8875_write_reg(HSAW1, 0);
    vTaskDelay(pdMS_TO_TICKS(2));

    RA8875_write_reg(HEAW0, (uint16_t)(WIDTH - 1) & 0xFF);
    vTaskDelay(pdMS_TO_TICKS(2));
    RA8875_write_reg(HEAW1, (uint16_t)(WIDTH - 1) >> 8);
    vTaskDelay(pdMS_TO_TICKS(2));


    /* Set active window Y */
    RA8875_write_reg(VSAW0, 0 + _voffset); // vertical start point
    vTaskDelay(pdMS_TO_TICKS(2));
    RA8875_write_reg(VSAW1, (0 + _voffset) >> 8);
    vTaskDelay(pdMS_TO_TICKS(2));

    RA8875_write_reg(VEAW0, (uint16_t)(HEIGHT - 1 + _voffset) & 0xFF); // vertical end point
    vTaskDelay(pdMS_TO_TICKS(2));
    RA8875_write_reg(VEAW1, (uint16_t)(HEIGHT - 1 + _voffset) >> 8);
    vTaskDelay(pdMS_TO_TICKS(2));

    //clear the entire window
    RA8875_write_reg(MCLR, MCLR_START | MCLR_FULL);
    vTaskDelay(pdMS_TO_TICKS(500));  // Wait for memory clear
    
    /* Set graphics mode (clear text mode bit) */
    RA8875_write_reg(MWCR0, MWCR0_GFXMODE);
    vTaskDelay(pdMS_TO_TICKS(5));  // Wait after mode set
    
    /* Enable GPIOX - needed for display enable */
    RA8875_GPIOX(true);
    vTaskDelay(pdMS_TO_TICKS(10));  // Wait after GPIOX enable
    
    /* Disable backlight - set PWM outputs to 0 */
    /* PWM1 = BACKLITE signal, PWM2 = PWM0 signal on schematic */
    RA8875_PWM1config(true, P1CR_CLK_DIV8);  // Enable PWM1 (BACKLITE)
    vTaskDelay(pdMS_TO_TICKS(5));  // Wait after PWM1 config
    RA8875_PWM1out(255);  // Backlight OFF
    vTaskDelay(pdMS_TO_TICKS(5));  // Wait after PWM1 output set
    RA8875_PWM2config(true, P1CR_CLK_DIV8);  // Enable PWM2 (PWM0)
    vTaskDelay(pdMS_TO_TICKS(5));  // Wait after PWM2 config
    RA8875_PWM2out(255);  // Backlight OFF
    vTaskDelay(pdMS_TO_TICKS(5));  // Wait after PWM2 output set
    
    vTaskDelay(pdMS_TO_TICKS(50));  // Let PWM stabilize longer
    
    /* Display will be turned on by ultrasonic presence detection */
    /* Do NOT call RA8875_displayOn(true) here */
    
    return true;


}

/**************************************************************************/
/*!
      Turns the display on or off

      @param on Whether to turn the display on or not
*/
/**************************************************************************/
void RA8875_displayOn(bool on) {
  if (on)
    RA8875_write_reg(PWRR, PWRR_NORMAL | PWRR_DISPON);
  else
    RA8875_write_reg(PWRR, PWRR_NORMAL | PWRR_DISPOFF);
}

/**************************************************************************/
/*!
    Set which layer to write graphics to (for double buffering)
    
    @param layer Which layer to write to (1 or 2)
*/
/**************************************************************************/
static uint8_t current_write_layer = 1;
static uint8_t current_display_layer = 1;

void RA8875_setWriteLayer(uint8_t layer) {
  if (layer == 2) {
    RA8875_write_reg(MWCR1, MWCR1_LAYER2);
    current_write_layer = 2;
  } else {
    RA8875_write_reg(MWCR1, MWCR1_LAYER1);
    current_write_layer = 1;
  }
}

/**************************************************************************/
/*!
    Set which layer to display (for double buffering)
    
    @param layer Which layer to display (1 or 2)
*/
/**************************************************************************/
void RA8875_setDisplayLayer(uint8_t layer) {
  if (layer == 2) {
    RA8875_write_reg(LTPR0, LTPR0_MODE_LAYER2);
    current_display_layer = 2;
  } else {
    RA8875_write_reg(LTPR0, LTPR0_MODE_LAYER1);
    current_display_layer = 1;
  }
}

/**************************************************************************/
/*!
    Swap display and write layers for tear-free rendering
*/
/**************************************************************************/
void RA8875_swapLayers(void) {
  // Display what we just wrote to, write to what was being displayed
  if (current_write_layer == 1) {
    RA8875_setDisplayLayer(1);
    RA8875_setWriteLayer(2);
  } else {
    RA8875_setDisplayLayer(2);
    RA8875_setWriteLayer(1);
  }
}

/**************************************************************************/
/*!
    Set the Extra General Purpose IO Register

    @param on Whether to turn Extra General Purpose IO on or not
 */
/**************************************************************************/
void RA8875_GPIOX(bool on) {
  if (on)
    RA8875_write_reg(GPIOX, 0xFF);  // Set all GPIOX bits high
  else
    RA8875_write_reg(GPIOX, 0);
}

/**************************************************************************/
/*!
    Set the duty cycle of the PWM 1 Clock

    @param p The duty Cycle (0-255)
*/
/**************************************************************************/
void RA8875_PWM1out(uint8_t p) { 
  RA8875_write_reg(P1DCR, p); 
}

/**************************************************************************/
/*!
    Set backlight brightness using RA8875's internal PWM1

    @param brightness The duty cycle (0-255)
*/
/**************************************************************************/
void RA8875_set_backlight_pwm(uint8_t brightness) {
  // Use RA8875's PWM1 and PWM2 to control backlight
  RA8875_write_reg(P1DCR, brightness);  // PWM1 = BACKLITE
  RA8875_write_reg(P2DCR, brightness);  // PWM2 = PWM0 (also backlight)
}

/**************************************************************************/
/*!
    Configure the PWM 1 Clock

    @param on Whether to enable the clock
    @param clock The Clock Divider
*/
/**************************************************************************/
void RA8875_PWM1config(bool on, uint8_t clock) {
  if (on) {
    RA8875_write_reg(P1CR, P1CR_ENABLE | (clock & 0xF));
  } else {
    RA8875_write_reg(P1CR, P1CR_DISABLE | (clock & 0xF));
  }
}

/**************************************************************************/
/*!
    Configure the PWM 2 Clock (PWM0 on schematic - controls backlight)

    @param on Whether to enable the clock
    @param clock The Clock Divider
*/
/**************************************************************************/
void RA8875_PWM2config(bool on, uint8_t clock) {
  if (on) {
    RA8875_write_reg(P2CR, P2CR_ENABLE | (clock & 0xF));
  } else {
    RA8875_write_reg(P2CR, P2CR_DISABLE | (clock & 0xF));
  }
}

/**************************************************************************/
/*!
    Set the PWM 2 output duty cycle (controls backlight brightness)

    @param p The duty cycle (0-255)
*/
/**************************************************************************/
void RA8875_PWM2out(uint8_t p) {
  RA8875_write_reg(P2DCR, p);
}

uint8_t RA8875_getRotation(int8_t rotation) {
  return _rotation;
  }

void RA8875_setRotation(int8_t rotation) {
  switch (rotation) {
  case 2:
    _rotation = rotation;
    break;
  default:
    _rotation = 0;
    break;
  }
}


/**************************************************************************/
/*!
      Sets the display in text mode (as opposed to graphics mode)
*/
/**************************************************************************/
void RA8875_textMode(void) {
  /* Set text mode */
  uint8_t temp = RA8875_read_reg(MWCR0);
  temp |= MWCR0_TXTMODE; // Set bit 7
  RA8875_write_reg(MWCR0, temp);

  /* Select the internal (ROM) font */
  temp = RA8875_read_reg(FNCR0);
  temp &= ~((1 << 7) | (1<<5));
  RA8875_write_reg(FNCR0, temp);
  
  /* Clear rotation - normal horizontal text */
  temp = RA8875_read_reg(FNCR1);
  temp &= ~FNCR1_ROTATE_90;  // Clear bit 4
  RA8875_write_reg(FNCR1, temp);
}

/**************************************************************************/
/*!
      Sets the display in text mode with 90 degree rotation for portrait mode
      Also sets cursor direction to Top->Down for vertical text flow
*/
/**************************************************************************/
void RA8875_textModeRotated(void) {
  /* 
   * Per RAIO manual page 115:
   * The RA8875 supports 90 degree font write by setting REG[22h] Bit4 = 1
   * AND collocating VDIR (REG[20h] Bit2) to show proper 90 degree font
   */
  
  /* Set VDIR bit in DPCR (0x20) - this prevents the mirror effect */
  uint8_t temp = RA8875_read_reg(DPCR);
  temp |= (1 << 2);  // Set bit 2 = VDIR
  RA8875_write_reg(DPCR, temp);
  
  /* Set text mode */
  temp = RA8875_read_reg(MWCR0);
  temp |= MWCR0_TXTMODE;  // Set bit 7 for text mode
  RA8875_write_reg(MWCR0, temp);

  /* Select the internal (ROM) font */
  temp = RA8875_read_reg(FNCR0);
  temp &= ~((1 << 7) | (1<<5));
  RA8875_write_reg(FNCR0, temp);
  
  /* Enable 90 degree font rotation */
  temp = RA8875_read_reg(FNCR1);
  temp |= FNCR1_ROTATE_90;  // Set bit 4 for 90 degree rotation
  RA8875_write_reg(FNCR1, temp);
}

/**************************************************************************/
/*!
      Sets the display in text mode (as opposed to graphics mode)

      @param x The x position of the cursor (in pixels, 0..1023)
      @param y The y position of the cursor (in pixels, 0..511)
*/
/**************************************************************************/
void RA8875_textSetCursor(uint16_t x, uint16_t y) {
  x = applyRotationX(x);
  y = applyRotationY(y);

  /* Set cursor location */
  cmd_write(0x2A);
  data_write(x & 0xFF);
  cmd_write(0x2B);
  data_write(x >> 8);
  cmd_write(0x2C);
  data_write(y & 0xFF);
  cmd_write(0x2D);
  data_write(y >> 8);

}

/**************************************************************************/
/*!
      Sets the fore and background color when rendering text

      @param foreColor The RGB565 color to use when rendering the text
      @param bgColor   The RGB565 colot to use for the background
*/
/**************************************************************************/
void RA8875_textColor(uint16_t foreColor, uint16_t bgColor) {
  /* Set Fore Color */
  cmd_write(0x63);
  data_write((foreColor & 0xf800) >> 11);
  cmd_write(0x64);
  data_write((foreColor & 0x07e0) >> 5);
  cmd_write(0x65);
  data_write((foreColor & 0x001f));

  /* Set Background Color */
  cmd_write(0x60);
  data_write((bgColor & 0xf800) >> 11);
  cmd_write(0x61);
  data_write((bgColor & 0x07e0) >> 5);
  cmd_write(0x62);
  data_write((bgColor & 0x001f));

  /* Clear transparency flag */
  cmd_write(0x22);
  uint8_t temp = data_read();
  temp &= ~(1 << 6); // Clear bit 6
  data_write(temp);
}

/**************************************************************************/
/*!
      Sets the fore color when rendering text with a transparent bg

      @param foreColor The RGB565 color to use when rendering the text
*/
/**************************************************************************/
void RA8875_textTransparent(uint16_t foreColor) {
  /* Set Fore Color */
  cmd_write(0x63);
  data_write((foreColor & 0xf800) >> 11);
  cmd_write(0x64);
  data_write((foreColor & 0x07e0) >> 5);
  cmd_write(0x65);
  data_write((foreColor & 0x001f));

  /* Set transparency flag */
  cmd_write(0x22);
  uint8_t temp = data_read();
  temp |= (1 << 6); // Set bit 6
  data_write(temp);
}

/**************************************************************************/
/*!
      Sets the text enlarge settings, using one of the following values:

      0 = 1x zoom
      1 = 2x zoom
      2 = 3x zoom
      3 = 4x zoom

      @param scale   The zoom factor (0..3 for 1-4x zoom)
*/
/**************************************************************************/
void RA8875_textEnlarge(uint8_t scale) {
  if (scale > 3)
    scale = 3; // highest setting is 3

  /* Set font size flags */
  cmd_write(0x22);
  uint8_t temp = data_read();
  temp &= ~(0xF); // Clears bits 0..3
  temp |= scale << 2;
  temp |= scale;

  data_write(temp);

  _textScale = scale;
}

/**************************************************************************/
/*!
     Enable Cursor Visibility and Blink
     Here we set bits 6 and 5 in 40h
     As well as the set the blink rate in 44h
     The rate is 0 through max 255
     the lower the number the faster it blinks (00h is 1 frame time,
     FFh is 256 Frames time.
     Blink Time (sec) = BTCR[44h]x(1/Frame_rate)

     @param rate The frame rate to blink
 */
/**************************************************************************/

// void RA8875_cursorBlink(uint8_t rate) {

//   cmd_write(MWCR0);
//   uint8_t temp = data_read();
//   temp |= MWCR0_CURSOR;
//   data_write(temp);

//   cmd_write(MWCR0);
//   temp = data_read();
//   temp |= MWCR0_BLINK;
//   data_write(temp);

//   if (rate > 255)
//     rate = 255;
//   cmd_write(BTCR);
//   data_write(rate);
// }

/**************************************************************************/
/*!
      Renders some text on the screen when in text mode

      @param buffer    The buffer containing the characters to render
      @param len       The size of the buffer in bytes
*/
/**************************************************************************/
void RA8875_textWrite(const char *buffer, uint16_t len) {
  if (len == 0)
    len = strlen(buffer);
  cmd_write(MRWC);
  for (uint16_t i = 0; i < len; i++) {
    data_write(buffer[i]);
    // Delay needed for PSoC6 (ARM) with text enlargement
    // to give RA8875 time to process each character
    if (_textScale > 0)
      vTaskDelay(pdMS_TO_TICKS(1));
  }
}

/**************************************************************************/
/*!
      Draws a HW accelerated rectangle on the display

      @param x     The 0-based x location of the top-right corner
      @param y     The 0-based y location of the top-right corner
      @param w     The rectangle width
      @param h     The rectangle height
      @param color The RGB565 color to use when drawing the pixel
*/
/**************************************************************************/
void drawRect(int16_t x, int16_t y, int16_t w, int16_t h,
                               uint16_t color) {
  rectHelper(x, y, x + w - 1, y + h - 1, color, false);
}

/**************************************************************************/
/*!
      Draws a HW accelerated filled rectangle on the display

      @param x     The 0-based x location of the top-right corner
      @param y     The 0-based y location of the top-right corner
      @param w     The rectangle width
      @param h     The rectangle height
      @param color The RGB565 color to use when drawing the pixel
*/
/**************************************************************************/
void fillRect(int16_t x, int16_t y, int16_t w, int16_t h,
                               uint16_t color) {
  rectHelper(x, y, x + w - 1, y + h - 1, color, true);
}

/**************************************************************************/
/*!
      Fills the screen with the spefied RGB565 color

      @param color The RGB565 color to use when drawing the pixel
*/
/**************************************************************************/
void fillScreen(uint16_t color) {
  rectHelper(0, 0, WIDTH - 1, HEIGHT - 1, color, true);
}

/**************************************************************************/
/*!
      Helper function for hardware accelerated triangles

      @param x0    First point X
      @param y0    First point Y
      @param x1    Second point X
      @param y1    Second point Y
      @param x2    Third point X
      @param y2    Third point Y
      @param color The RGB565 color
      @param filled Whether to fill the triangle
*/
/**************************************************************************/
void triangleHelper(int16_t x0, int16_t y0, int16_t x1, int16_t y1,
                    int16_t x2, int16_t y2, uint16_t color, bool filled) {
  // Set point 0 (start point)
  RA8875_write_reg(DLHSR0, x0 & 0xFF);
  RA8875_write_reg(DLHSR1, x0 >> 8);
  RA8875_write_reg(DLVSR0, y0 & 0xFF);
  RA8875_write_reg(DLVSR1, y0 >> 8);
  
  // Set point 1
  RA8875_write_reg(DLHER0, x1 & 0xFF);
  RA8875_write_reg(DLHER1, x1 >> 8);
  RA8875_write_reg(DLVER0, y1 & 0xFF);
  RA8875_write_reg(DLVER1, y1 >> 8);
  
  // Set point 2
  RA8875_write_reg(DTPH0, x2 & 0xFF);
  RA8875_write_reg(DTPH1, x2 >> 8);
  RA8875_write_reg(DTPV0, y2 & 0xFF);
  RA8875_write_reg(DTPV1, y2 >> 8);
  
  // Set foreground color (RGB565 to RGB components)
  RA8875_write_reg(FGCR0, (color >> 11) << 3);       // Red (5 bits -> 8 bits)
  RA8875_write_reg(FGCR1, ((color >> 5) & 0x3F) << 2); // Green (6 bits -> 8 bits)
  RA8875_write_reg(FGCR2, (color & 0x1F) << 3);      // Blue (5 bits -> 8 bits)
  
  // Start drawing
  if (filled) {
    RA8875_write_reg(DCR, DCR_LINESQUTRI_START | DCR_FILL | DCR_DRAWTRIANGLE);
  } else {
    RA8875_write_reg(DCR, DCR_LINESQUTRI_START | DCR_DRAWTRIANGLE);
  }
  
  // Wait for completion
  waitPoll(DCR, DCR_LINESQUTRI_START);
}

/**************************************************************************/
/*!
      Draws a HW accelerated triangle outline

      @param x0    First point X
      @param y0    First point Y
      @param x1    Second point X
      @param y1    Second point Y
      @param x2    Third point X
      @param y2    Third point Y
      @param color The RGB565 color
*/
/**************************************************************************/
void drawTriangle(int16_t x0, int16_t y0, int16_t x1, int16_t y1,
                  int16_t x2, int16_t y2, uint16_t color) {
  triangleHelper(x0, y0, x1, y1, x2, y2, color, false);
}

/**************************************************************************/
/*!
      Draws a HW accelerated filled triangle

      @param x0    First point X
      @param y0    First point Y
      @param x1    Second point X
      @param y1    Second point Y
      @param x2    Third point X
      @param y2    Third point Y
      @param color The RGB565 color
*/
/**************************************************************************/
void fillTriangle(int16_t x0, int16_t y0, int16_t x1, int16_t y1,
                  int16_t x2, int16_t y2, uint16_t color) {
  triangleHelper(x0, y0, x1, y1, x2, y2, color, true);
}

/**************************************************************************/
/*!
    Apply current rotation in the X direction

    @return the X value with current rotation applied
 */
/**************************************************************************/
int16_t applyRotationX(int16_t x) {
  switch (_rotation) {
  case 2:
    x = WIDTH - 1 - x;
    break;
  }

  return x;
}

/**************************************************************************/
/*!
    Apply current rotation in the Y direction

    @return the Y value with current rotation applied
 */
/**************************************************************************/
int16_t applyRotationY(int16_t y) {
  switch (_rotation) {
  case 2:
    y = HEIGHT - 1 - y;
    break;
  }

  return y + _voffset;
}

void rectHelper(int16_t x, int16_t y, int16_t w, int16_t h,
                                 uint16_t color, bool filled) {
  x = applyRotationX(x);
  y = applyRotationY(y);
  w = applyRotationX(w);
  h = applyRotationY(h);

  /* Set X */
  RA8875_write_reg(0x91, x);
  RA8875_write_reg(0x92, (x>>8));


  /* Set Y */
  cmd_write(0x93);
  data_write(y);
  cmd_write(0x94);
  data_write(y >> 8);

  /* Set X1 */
  cmd_write(0x95);
  data_write(w);
  cmd_write(0x96);
  data_write((w) >> 8);

  /* Set Y1 */
  cmd_write(0x97);
  data_write(h);
  cmd_write(0x98);
  data_write((h) >> 8);

  /* Set Color */
  cmd_write(0x63);
  data_write((color & 0xf800) >> 11);
  cmd_write(0x64);
  data_write((color & 0x07e0) >> 5);
  cmd_write(0x65);
  data_write((color & 0x001f));

  /* Draw! */
  cmd_write(0x90);
  if (filled) {
    data_write(0xB0);
  } else {
    data_write(0x90);
  }

  /* Wait for the command to finish */
  waitPoll(0x90, 0x80);

}



void cmd_write(uint8_t reg_no){

    
    uint8_t transmit_data[2] = {RA8875_CMDWRITE, reg_no};
    uint8_t receive_data[2] = {0x00, 0x00};
    cy_rslt_t rslt;

    //chip select low
    cyhal_gpio_write(RA8875_cs_pin, 0);
    //send cmd write- need reg number and  and command
    rslt = cyhal_spi_transfer(
        RA8875_spi_obj,
        transmit_data,
        2u,
        receive_data,
        2u,
        0xFF
    );
    CY_ASSERT(rslt == CY_RSLT_SUCCESS);
    cyhal_gpio_write(RA8875_cs_pin,1);
    
}

void data_write(uint8_t d){
    uint8_t transmit_data[2] = {RA8875_DATAWRITE, d};
    uint8_t receive_data[2] = {0x00, 0x00};
    cy_rslt_t rslt;

    cyhal_gpio_write(RA8875_cs_pin, 0);
    rslt = cyhal_spi_transfer(
        RA8875_spi_obj, 
        transmit_data, 
        2u, 
        receive_data, 
        2u, 
        0xFF);
    CY_ASSERT(rslt== CY_RSLT_SUCCESS);
    cyhal_gpio_write(RA8875_cs_pin,1);
   

}

uint8_t data_read(void){
    //you are essentially reading a register,or memory location data
    uint8_t transmit_data[2] = {RA8875_DATAREAD, 0x00};
    uint8_t receive_data[2];
    cy_rslt_t rslt;
    cyhal_gpio_write(RA8875_cs_pin, 0);
    rslt = cyhal_spi_transfer(
        RA8875_spi_obj,
        transmit_data,
        2u,
        receive_data,
        2u,
        0xFF
    );
    CY_ASSERT(rslt == CY_RSLT_SUCCESS);
    cyhal_gpio_write(RA8875_cs_pin, 1);
    return receive_data[1];

}


uint8_t RA8875_status_read(void){
    uint8_t transmit_data[2] = {RA8875_CMDREAD, 0x00};
    uint8_t receive_data[2];
    cy_rslt_t rslt;
    cyhal_gpio_write(RA8875_cs_pin, 0);
    rslt = cyhal_spi_transfer(
        RA8875_spi_obj,
        transmit_data,
        2u,
        receive_data,
        2u,
        0xFF
    );
    CY_ASSERT(rslt == CY_RSLT_SUCCESS);
    cyhal_gpio_write(RA8875_cs_pin,1);
    return receive_data[1];

}



void RA8875_write_reg(uint8_t reg, uint8_t data){
    cmd_write(reg);
    data_write(data);
}
uint8_t RA8875_read_reg(uint8_t reg){
    cmd_write(reg);
    return data_read();
}

// Enable 2-layer mode (only works in 8bpp color mode)
void RA8875_enableLayers(void) {
    // Set DPCR bit 7 to enable 2-layer mode
    RA8875_write_reg(DPCR, DPCR_2_LAYER);
}

// Select which layer to write to (0 = layer 1, 1 = layer 2)
void RA8875_writeTo(uint8_t layer) {
    uint8_t val = RA8875_read_reg(MWCR1);
    if (layer == 0) {
        val &= ~0x01;  // Clear bit 0 for layer 1
    } else {
        val |= 0x01;   // Set bit 0 for layer 2
    }
    RA8875_write_reg(MWCR1, val);
}

// Select which layer to display (0 = layer 1, 1 = layer 2)
void RA8875_display(uint8_t layer) {
    if (layer == 0) {
        RA8875_write_reg(LTPR0, LTPR0_MODE_LAYER1);
    } else {
        RA8875_write_reg(LTPR0, LTPR0_MODE_LAYER2);
    }
}
