# Embedded Racing Simulator - Technical Documentation

## Overview
This project serves as a real-time, multitasking embedded system demonstration using FreeRTOS. It features a vertical scrolling racing game ("Lane Dodge") controlled by physical tilting (IMU) and pedals (Buttons), with real-time feedback via an LCD display, audio amplifier, and haptic fan response.

The system is architected around independent FreeRTOS tasks communicating via Queues and Semaphores, ensuring thread-safe access to shared peripherals (I2C, SPI).

## System Architecture
The application is divided into several modular tasks:
*   **Game Task (`task_game`)**: Central logic engine, state machine, and physics.
*   **LCD Task (`task_lcd`)**: Graphics rendering pipeline optimized for the RA8875 controller.
*   **IMU Task (`task_imu`)**: Sensor data acquisition and gesture recognition.
*   **Input/Output Tasks**: Handling Console/CLI, Motor control, and Audio.

---

## Technical Implementation Details

### 1. Game Logic Engine (`task_game.c`)
The game logic operates as a finite state machine (FSM) managing the gameplay lifecycle.

**State Machine:**
*   `GAME_STATE_READY`: Idle state, waiting for user input. Displays high score loaded from EEPROM.
*   `GAME_STATE_COUNTDOWN`: 3-second animated countdown with synchronized audio beeps.
*   `GAME_STATE_PLAYING`: Active gameplay loop (Physics update @ 20Hz).
*   `GAME_STATE_SKIDDING`: Special animation state triggering when a brake is successfully applied.
*   `GAME_STATE_RESULTS`: End-of-round summary and high score processing.

**Physics & Mechanics:**
*   **Lane System**: The road is divided into discrete lanes. The car's X-coordinate is calculated dynamically based on the current lane index (`lane_to_x()`), allowing for smooth integration of visual assets.
*   **Procedural Obstacle Spawning**: Obstacles are spawned using a pseudo-random algorithm that ensures "solvability". It checks for blocked lanes and guarantees at least one viable path exists before spawning new objects.
*   **Brake Zone Logic**: A unique mechanic where a "Brake Wall" spans all lanes. The player *must* brake instead of dodging.
    *   **Gaussian Warning System**: The distance at which the brake warning appears is randomized using a Box-Muller Gaussian approximation (`gaussian_random`). This creates variable reaction time requirements, increasing difficulty realistically.
    *   **Logic**: `mean=300px`, `sigma=100px`.

**Difficulty Scaling:**
*   **Dynamic Speed**: Game speed (pixels/frame) increases exponentially across 4 rounds (15 -> 50 px/frame).
*   **Fan Feedback**: A DC motor (fan) is PWM-controlled to match game intensity. As the virtual car speeds up, the fan blows harder (PWM duty cycle adjusted from 60% down to 25% for inverted H-bridge control), providing physical wind feedback.

### 2. Graphics Rendering Pipeline (`task_lcd.c`)
The graphics system is built on the RA8875 controller, heavily customized for a high-performance vertical scrolling experience.

**Portrait Mode Transformation:**
The physical display is 800x480 (Landscape), but the game requires a 480x800 (Portrait) aspect ratio.
*   **Coordinate Remapping**: A custom abstraction layer (`lcd_fill_portrait`, `lcd_draw_text_portrait`) intercepts all draw calls.
*   **Transformation Logic**:
    *   `Physical_X = Logical_Y`
    *   `Physical_Y = (HW_HEIGHT - 1) - Logical_X`
    *   This effectively rotates the coordinate system 90 degrees clockwise in software.

**Double Buffering:**
To eliminate screen tearing and flickering during the fast scroll:
*   **Layer 0 & Layer 1**: The RA8875's hardware layers are utilized.
*   **Render-to-Back**: All drawing commands (clearing road, moving cars, updates) happen on the hidden layer.
*   **Atomic Swap**: Once the frame is complete, the `RA8875_display()` function instantly flips the visible layer.

**Optimization Techniques:**
*   **Differential Updates**: The code tracks `prev_obstacle_y`, `prev_lane`, etc., to minimize redundant SPI traffic, although full-frame redraws are used during active scrolling for visual consistency.
*   **Hardware Acceleration**: Uses RA8875 internal geometric engines for drawing triangles (trees) and rectangles to offload the MCU.

### 3. Sensor Integration

**Inertial Measurement Unit (LSM6DSMTR):**
*   **Bus**: I2C.
*   **Gesture Recognition**: Raw accelerometer X-axis data is monitored for "Tilt" gestures.
*   **Hysteresis Algorithm**: To prevent jitter and false positives:
    *   `TRIGGER` threshold (8000): Enters "Steer" state.
    *   `RELEASE` threshold (2000): Returns to neutral.
    *   This debouncing ensures deliberate steering actions are required.
*   **Task Separation**: `task_imu` handles I2C communication, while a dedicated helper task (`imu_move_task_func`) processes the data stream, signaling the game via queues.

**EEPROM Storage:**
*   **Bus**: SPI.
*   **Protocol**: Standard SPI EEPROM commands (WREN, WRITE, READ, RDSR).
*   **Persistence Strategy**:
    *   **Page Writes**: Data is written in byte mode with explicit `WREN` (Write Enable) latching.
    *   **Polling**: The system polls the Status Register (RDSR) to ensure the write cycle is complete before proceeding (`eeprom_wait_for_write`).
    *   **Data Integrity**: A "Magic Byte" (0xA5) is stored alongside the high score. On boot, this byte is checked; if it doesn't match, the EEPROM is considered uninitialized, preventing reading of garbage data.

### 4. Hardware Abstraction
*   **GPIO**: Direct hardware control for Chip Selects and Brake interaction.
*   **PWM**: Used for the LCD Backlight brightness and DC Motor (Fan) speed control.
*   **Input Queue**: All asynchronous inputs (CLI, Buttons, IMU) are normalized into `game_input_msg_t` and sent to `q_game_input`, ensuring the Game Loop processes inputs sequentially and deterministically.

### 5. Hardware Pinout

The system utilizes the PSOC 6 connection map as follows:

| Component | Pin | Function | Notes |
| :--- | :--- | :--- | :--- |
| **IMU (LSM6DSMTR)** | P10.0 | I2C SCL | Module 0 |
| | P10.1 | I2C SDA | Module 0 |
| **LCD (RA8875)** | P9.0 | SPI MOSI | Module 1 |
| | P9.1 | SPI MISO | Module 1 |
| | P9.2 | SPI CLK | Module 1 |
| | P9.3 | CS (Chip Select) | Active Low |
| | P5.0 | Backlight PWM | Timer-based brightness |
| | P5.1 | Reset | Hardware Reset |
| | P5.3 | Wait | Busy signal |
| **EEPROM** | P9.4 | CS (Chip Select) | Shared SPI Bus (Module 1) |
| **Brake Pedal** | P10.4 | Digital Input | Pulled Down Internal |
| **Audio Amp** | P9.6 | Analog DAC | Audio Output |
| | P5.6 | Shutdown | Active Low |
| **DC Motor (Fan)** | P5.5 | IN1 (PWM) | Speed Control |
| | P5.4 | IN2 (Direction) | H-Bridge Control |
| **Ultrasonic** | P10.3 | Trigger | Output (10us pulse) |
| | P10.2 | Echo | Input (Pulse width = Dist) |
