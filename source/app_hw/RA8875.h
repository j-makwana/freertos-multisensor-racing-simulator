
#ifndef RA8875_H_
#define RA8875_H_

#include "cy_pdl.h"
#include "cyhal.h"
#include "cybsp.h"
#include "spi.h"

extern cyhal_spi_t *RA8875_spi_obj;
extern cyhal_gpio_t RA8875_cs_pin;

extern uint8_t _rotation;
extern uint8_t _voffset;
extern uint8_t _textScale;

///IO PINS TO CONFIGURE
//RA8875 LCD Control Pins
#define PIN_RA8875_BACKLIGHT P5_0   // PWM backlight control
#define PIN_RA8875_RESET     P5_2   // Reset (active low)
#define PIN_RA8875_WAIT      P5_3   // Wait/Busy (active low)

// Control Bits
#define RA8875_DATAWRITE 0x00
#define RA8875_DATAREAD 0x40
#define RA8875_CMDWRITE 0x80
#define RA8875_CMDREAD 0xC0




void RA8875_wait_for_ready(void);


bool RA8875_init(cyhal_spi_t *spi_obj, cyhal_gpio_t cs_pin);
void RA8875_soft_reset(void);

//you have 4 operations: data write, data read, cmd write, status read
void cmd_write(uint8_t d);
void data_write(uint8_t d);
uint8_t data_read(void);
uint8_t RA8875_status_read(void);
void RA8875_write_reg(uint8_t reg, uint8_t data);
uint8_t RA8875_read_reg(uint8_t reg);

// first byte is just the command write, net is the register data/memory data

void PLL_init(void);
bool RA8875_initialize(void);

/* Rotation functions */
int16_t applyRotationX(int16_t x);
int16_t applyRotationY(int16_t y);
uint8_t RA8875_getRotation(int8_t rotation);
void RA8875_setRotation(int8_t rotation);

/* Graphics functions */
void drawRect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color);
void fillRect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color);
void fillScreen(uint16_t color);
void drawTriangle(int16_t x0, int16_t y0, int16_t x1, int16_t y1, int16_t x2, int16_t y2, uint16_t color);
void fillTriangle(int16_t x0, int16_t y0, int16_t x1, int16_t y1, int16_t x2, int16_t y2, uint16_t color);

/* Text functions */
void RA8875_textMode(void);
void RA8875_textModeRotated(void);  // Text mode with 90 degree rotation
void RA8875_textSetCursor(uint16_t x, uint16_t y);
void RA8875_textColor(uint16_t foreColor, uint16_t bgColor);
void RA8875_textTransparent(uint16_t foreColor);
void RA8875_textEnlarge(uint8_t scale);
void RA8875_textWrite(const char *buffer, uint16_t len);
void RA8875_cursorBlink(uint8_t rate);

/* Display control */
void RA8875_displayOn(bool on);

/* Layer control for double buffering */
void RA8875_setWriteLayer(uint8_t layer);  // 1 or 2
void RA8875_setDisplayLayer(uint8_t layer);  // 1 or 2
void RA8875_swapLayers(void);  // Swap display and write layers

/* PWM and GPIO control */
void RA8875_GPIOX(bool on);
void RA8875_PWM1config(bool on, uint8_t clock);
void RA8875_PWM1out(uint8_t p);
void RA8875_PWM2config(bool on, uint8_t clock);  // PWM0 on schematic - backlight
void RA8875_PWM2out(uint8_t p);
void RA8875_set_backlight_pwm(uint8_t brightness);

/////REGISTERS////////////////

//System & config Registers
///power and diplay control register

#define MRWC 0x02 // memory read/write command
#define SROC 0x05
#define SYSR 0x10 //system Configuration Register 

// Display Configuration Register - controls layer mode
#define DPCR 0x20
#define DPCR_1_LAYER 0x00  // 1 layer mode
#define DPCR_2_LAYER 0x80  // 2 layer mode (8bpp only)

//width & height
#define WIDTH 800
#define HEIGHT 480
/// 60 hz system clock
#define PLLC1 0x88
#define PLLC_DIV_1 0x00
#define PLLC2 0x89
#define PLLC2_DIV4 0x02

#define PCSR 0x04 // pixel clock setting register
#define PCSR_PDATL 0x80
#define PCSR_DIV2 0x01

//LCD Horizontal Display Width Register
#define HWDR 0x14
#define HNDFTR 0x15 // Horizontal Non-Display Period Fine Tuning Option Register
#define HNDR 0x16
#define HSTR 0x17
#define HPWR 0x18

//vertical setting registers
#define VDHR0 0x19
#define VDHR1 0x1A
#define VNDR0 0x1B
#define VNDR1 0x1C
#define VSTR0 0x1D
#define VSTR1 0x1E
#define VPWR 0x1F

//Active Window & Scroll Window Setting Registers
#define HSAW0 0x30
#define HSAW1 0x31
#define VSAW0 0x32 
#define VSAW1 0x33
#define HEAW0 0x34
#define HEAW1 0x35
#define VEAW0 0x36
#define VEAW1 0x37

#define MCLR 0x8E
#define MCLR_START 0x80      ///< See datasheet
#define MCLR_STOP 0x00       ///< See datasheet
#define MCLR_READSTATUS 0x80 ///< See datasheet
#define MCLR_FULL 0x00       ///< See datasheet
#define MCLR_ACTIVE 0x40     ///< See datasheet


//text mode
#define MWCR0 0x40
#define MWCR0_TXTMODE 0x80
#define MWCR0_GFXMODE 0x00 ///< See datasheet
#define MWCR0_CURSOR 0x40  ///< See datasheet
#define MWCR0_BLINK 0x20   ///< See datasheet

// Memory write control register 1 - for layer selection
#define MWCR1 0x41
#define MWCR1_LAYER1 0x00  // Write to layer 1
#define MWCR1_LAYER2 0x01  // Write to layer 2

// Layer transparency registers
#define LTPR0 0x52  // Layer Transparency Register 0
#define LTPR0_MODE_LAYER1 0x00  // Display layer 1 only
#define LTPR0_MODE_LAYER2 0x01  // Display layer 2 only
#define LTPR0_MODE_LIGHTEN 0x02
#define LTPR0_MODE_TRANSPARENT 0x03
#define LTPR0_MODE_OR 0x04
#define LTPR0_MODE_AND 0x05
#define LTPR0_MODE_FLOAT 0x06
#define LTPR1 0x53  // Layer Transparency Register 1

//font set
#define FNCR0 0x21
#define FNCR1 0x22  // Font control register 1 - for rotation/writing direction
// FNCR1 bits for text direction:
// Bit 4 = Font Rotation (0=normal, 1=90 degree)
// Bit 3:2 = Font Write Direction for Line (00=L-R, 01=R-L, 10=T-B, 11=B-T)
// Bit 1:0 = Font Write Direction for Character (same encoding)
#define FNCR1_ROTATE_90 0x10  // Bit 4: 90 degree rotation
#define FNCR1_WRITE_LRTB 0x00 // Left-to-right, top-to-bottom (normal)

// Text cursor registers
#define F_CURXL 0x2A  // Font Write Cursor X Low
#define F_CURXH 0x2B  // Font Write Cursor X High
#define F_CURYL 0x2C  // Font Write Cursor Y Low
#define F_CURYH 0x2D  // Font Write Cursor Y High
#define CURHS 0x4E    // Font Write Cursor Horizontal Size (for LRTD/RLTD)
#define CURVS 0x4F    // Font Write Cursor Vertical Size (for TDLR/DTLR)

// Registers & bits
#define PWRR 0x01           ///< See datasheet
#define PWRR_DISPON 0x80    ///< See datasheet
#define PWRR_DISPOFF 0x00   ///< See datasheet
#define PWRR_SLEEP 0x02     ///< See datasheet
#define PWRR_NORMAL 0x00    ///< See datasheet
#define PWRR_SOFTRESET 0x01 ///< See datasheet

// PWM Control Registers
#define P1CR 0x8A   ///< PWM1 Control Register
#define P1DCR 0x8B  ///< PWM1 Duty Cycle Register
#define P2CR 0x8C   ///< PWM2 Control Register (PWM0 on schematic)
#define P2DCR 0x8D  ///< PWM2 Duty Cycle Register
#define P1CR_ENABLE 0x80
#define P1CR_DISABLE 0x00
#define P2CR_ENABLE 0x80
#define P2CR_DISABLE 0x00
#define P1CR_CLK_DIV1 0x00
#define P1CR_CLK_DIV2 0x01
#define P1CR_CLK_DIV4 0x02
#define P1CR_CLK_DIV8 0x03
#define P1CR_CLK_DIV16 0x04
#define P1CR_CLK_DIV32 0x05
#define P1CR_CLK_DIV64 0x06
#define P1CR_CLK_DIV128 0x07
#define P1CR_CLK_DIV256 0x08
#define P1CR_CLK_DIV512 0x09
#define P1CR_CLK_DIV1024 0x0A
#define P1CR_CLK_DIV2048 0x0B
#define P1CR_CLK_DIV4096 0x0C
#define P1CR_CLK_DIV8192 0x0D
#define P1CR_CLK_DIV16384 0x0E
#define P1CR_CLK_DIV32768 0x0F

// GPIOX Register
#define GPIOX 0xC7  ///< Extra General Purpose IO Register

// Drawing Control Register (for shapes)
#define DCR 0x90
#define DCR_LINESQUTRI_START 0x80
#define DCR_LINESQUTRI_STOP 0x00
#define DCR_DRAWLINE 0x00
#define DCR_DRAWTRIANGLE 0x01
#define DCR_FILL 0x20

// Triangle point registers
#define DLHSR0 0x91  // Line/Triangle Start X
#define DLHSR1 0x92
#define DLVSR0 0x93  // Line/Triangle Start Y
#define DLVSR1 0x94
#define DLHER0 0x95  // Line End / Triangle Point 1 X
#define DLHER1 0x96
#define DLVER0 0x97  // Line End / Triangle Point 1 Y
#define DLVER1 0x98
#define DTPH0 0xA9   // Triangle Point 2 X
#define DTPH1 0xAA
#define DTPV0 0xAB   // Triangle Point 2 Y
#define DTPV1 0xAC

// Foreground color registers
#define FGCR0 0x63
#define FGCR1 0x64
#define FGCR2 0x65

// Layer control functions for double buffering
void RA8875_enableLayers(void);       // Enable 2-layer mode
void RA8875_writeTo(uint8_t layer);   // Select which layer to write to (0 or 1)
void RA8875_display(uint8_t layer);   // Select which layer to display (0 or 1)

#endif

