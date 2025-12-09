# ECE453 Team 08 - Interactive Driving Game

## Project Overview
An embedded driving game running on PSoC6 (CYBLE-416045-02) with FreeRTOS. The player controls a car using an IMU-based steering wheel, avoiding obstacles and braking at designated zones.

## Hardware Components

| Component | Interface | Pins |
|-----------|-----------|------|
| RA8875 LCD (480x800 portrait) | SPI | P9.3 (CS), P5.0 (Backlight), P5.1 (Reset), P5.3 (Wait) |
| LSM6DSMTR IMU | I2C | P10.0 (SCL), P10.1 (SDA) |
| Audio Amplifier | DAC | P9.6 (DAC), P5.6 (Shutdown) |
| Ultrasonic Sensor (HC-SR04) | GPIO | P10.2 (Echo), P10.3 (Trig) |
| DC Motor (Fan) | PWM/GPIO | P5.4 (IN2), P5.5 (IN1/PWM) |

## Game Features

### Gameplay
- **3 lanes** with obstacles scrolling from top to bottom
- **IMU steering**: Tilt the steering wheel left/right to change lanes
- **Brake zones**: Stop in the yellow zone to score points
- **Progressive difficulty**: Speed increases each round

### Immersive Features
- **Audio feedback**: Countdown beeps, crash sounds, brake warnings
- **Fan (wind effect)**: PWM-controlled speed increases each round
  - Round 1: 40% → Round 2: 60% → Round 3: 80% → Round 4: 100%
- **Proximity LCD wake**: Display stays off until someone approaches (<1m)

## Building

### Prerequisites
- ModusToolbox 3.x
- PSoC6 SDK

### Build Commands
```bash
# Build the project
make build

# Clean and rebuild
make clean && make build

# Program the device
make program
```

## Project Structure
```
source/app_hw/
├── task_game.c      # Main game logic
├── task_lcd.c       # LCD driver (RA8875)
├── task_imu.c       # IMU steering input
├── task_amp.c       # Audio playback
├── task_ultrasonic.c # Proximity sensor
├── task_dc_motor.c  # Fan PWM control
└── RA8875.h         # LCD pin definitions
```

## Authors
ECE453 Fall 2025 - Team 08
