# VL53L0X ToF Sensor - Testing Guide

## What We Built

✅ **VL53L0X Driver** (`vl53l0x.c` / `vl53l0x.h`)
- I2C read/write functions for 8-bit, 16-bit, 32-bit registers
- Minimal initialization function
- Simple single-shot range reading function
- Model ID verification (should read 0xEE)

✅ **Task ToF** (`task_tof.c` / `task_tof.h`)
- CLI command: `tof_test`
- DEMO mode enabled (change `#define DEMO 1` to `#define DEMO 0` for hardware)
- Automatically initializes sensor on startup

## Hardware Connections

**VL53L0X Sensor → PSoC6:**
- VCC → 3.3V (or 2.8V depending on your sensor)
- GND → GND
- SCL → MODULE_SITE_2 SCL (check your pin assignments)
- SDA → MODULE_SITE_2 SDA (check your pin assignments)
- XSHUT → P5.2 (optional - can leave floating or tie to VCC)

**I2C Address:** 0x29 (7-bit)

## How to Test

### 1. DEMO Mode (No Hardware)
Currently set to `DEMO 1` - run this first to verify build works:

```
> tof_test
=== DEMO MODE ===
VL53L0X Model ID: 0xEE (simulated)
Distance: 250 mm (simulated)
Status: OK (no hardware connected)
```

### 2. Hardware Mode
Once you connect the sensor:

**Step 1:** Edit `task_tof.c` line 16:
```c
#define DEMO 0  // Change from 1 to 0
```

**Step 2:** Rebuild and program:
```bash
make -j build
make program
```

**Step 3:** Run CLI test:
```
> tof_test
VL53L0X Model ID: 0xEE (OK)
Distance: 123 mm
Status: OK
```

## Expected Results

### Success (Good Connection):
```
VL53L0X Model ID: 0xEE (OK)
Distance: 250 mm
Status: OK
```

### No Connection:
```
ERROR: Model ID read failed or incorrect
Expected: 0xEE, Got: 0x00
Check I2C wiring (SCL, SDA, GND, VCC)
```

### Sensor OK but No Object in Range:
```
VL53L0X Model ID: 0xEE (OK)
Distance: TIMEOUT or OUT OF RANGE
Status: Sensor responding but no valid reading
```

## Troubleshooting

### Problem: Model ID reads 0x00 or 0xFF
**Cause:** I2C communication failure
**Fix:**
- Check VCC is connected (3.3V)
- Check GND is connected
- Verify SCL/SDA are on correct MODULE_SITE_2 pins
- Check I2C pull-up resistors (usually built-in on sensor breakout)
- Try adding delays: `cyhal_system_delay_ms(100)` after init

### Problem: Model ID is correct but distance always 65535
**Cause:** Ranging timeout
**Fix:**
- Sensor needs time to stabilize after power-on (wait 100ms)
- Need to point sensor at an object within range (up to ~2 meters)
- May need more complete initialization (port full init sequence)

### Problem: Build errors
**Fix:**
- Make sure `i2c.c` and `i2c.h` exist with I2C initialization
- Verify `Semaphore_I2C` is created in your I2C init
- Check that `MODULE_SITE_2` is defined and I2C is initialized in main.c

## Next Steps (After Basic Test Works)

1. **Port Full Initialization**
   - Copy all 100+ register writes from Pololu reference code
   - This enables SPAD calibration, timing budget, etc.
   - Should improve measurement accuracy and range

2. **Add More CLI Commands**
   ```
   tof_read         - Single distance reading
   tof_continuous   - Start continuous readings
   tof_stop         - Stop continuous mode
   ```

3. **Integrate with Your Application**
   - Create FreeRTOS task for background monitoring
   - Use distance readings for control logic
   - Add interrupt-driven readings (GPIO pin)

## Files Modified

- ✅ `source/app_hw/vl53l0x.h` - Driver header
- ✅ `source/app_hw/vl53l0x.c` - Driver implementation  
- ✅ `source/app_task/task_tof.h` - Task header
- ✅ `source/app_task/task_tof.c` - Task implementation
- ✅ `main.c` - Added `task_tof_resources_init()`

## CLI Commands Available

```
help              - List all commands
blink <on|off>    - Control LED
tof_test          - Test VL53L0X ToF sensor
```

## What's NOT Implemented (Minimal Version)

- Full SPAD calibration
- Reference calibration
- Advanced timing budget configuration
- Continuous ranging mode
- Interrupt support
- Multiple sensor support (address change)
- Temperature compensation
- Offset calibration

**These can be added by porting more functions from the Pololu reference code.**
