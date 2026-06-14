# Ready-To-Race 🤖

A line-following robot built on Raspberry Pi Pico, featuring PID control, multi-sensor IR array, and autonomous mission navigation for robotics competitions.

---

## 📋 Hardware Overview

| Component | Details |
|-----------|---------|
| **Microcontroller** | Raspberry Pi Pico |
| **Motor Driver** | TB6612FNG Dual DC Motor Driver |
| **IR Sensor Array** | 8-Channel QTR / IR Reflectance via CD74HC4067 Multiplexer |
| **Motors** | 2x DC Geared Motors with Encoders (optional) |
| **Power** | 7.4V LiPo / 9V Battery with 5V/3.3V Regulation |

---

## 🔌 Pin Connections

### CD74HC4067 16-Channel Multiplexer (IR Sensors)

| MUX Pin | Pico Pin | Function |
|---------|----------|----------|
| S0 | **GPIO 2** | Channel Select Bit 0 |
| S1 | **GPIO 3** | Channel Select Bit 1 |
| S2 | **GPIO 4** | Channel Select Bit 2 |
| S3 | **GPIO 5** | Channel Select Bit 3 |
| SIG (OUT) | **GPIO 26 (ADC0)** | Analog Signal Output |
| VCC | 3.3V | Power Supply |
| GND | GND | Ground |
| EN | GND | Enable (Active Low) |

&gt; **Sensor Mapping:** The 8 IR sensors are mapped to MUX channels `[3, 1, 5, 6, 7, 8, 9, 10]` from left to right.

### TB6612FNG Motor Driver

| Motor Driver Pin | Pico Pin | Function |
|------------------|----------|----------|
| PWMA | **GPIO 16** | Left Motor PWM Speed |
| AIN1 | **GPIO 14** | Left Motor Direction A |
| AIN2 | **GPIO 15** | Left Motor Direction B |
| PWMB | **GPIO 10** | Right Motor PWM Speed |
| BIN1 | **GPIO 12** | Right Motor Direction A |
| BIN2 | **GPIO 11** | Right Motor Direction B |
| STBY | **GPIO 13** | Standby (Active High) |
| VM | 7.4V / 9V | Motor Power Supply |
| VCC | 3.3V / 5V | Logic Power Supply |
| GND | GND | Common Ground |

### Sensor Array Layout (Top View)
        [Robot Front]
            ↑
    ┌─────────────────────┐
    │  S0 S1 S2 S3 S4 S5 S6 S7  │  ← 8 IR Sensors
    │   ↑             ↑    │
    │  Left         Right  │
    │  (-3.5)      (+3.5)  │  ← Weighted Position
    └─────────────────────┘
            [Motors]

| Position | Sensor | MUX Channel | Weight | Role |
|----------|--------|-------------|--------|------|
| Far Left | S0     |   3 | -3.5 | Edge Detection |
| Left | S1 | 1 | -2.5 | Line Tracking |
| Mid-Left | S2 | 5 | -1.5 | Line Tracking |
| Center-Left | S3 | 6 | -0.5 | Centering |
| Center-Right | S4 | 7 | +0.5 | Centering |
| Mid-Right | S5 | 8 | +1.5 | Line Tracking |
| Right | S6 | 9 | +2.5 | Line Tracking |
| Far Right | S7 | 10 | +3.5 | Edge Detection |

## ⚙️ Configuration Parameters

`IR_THRESHOLD` = `3100`
: ADC threshold for black/white detection (12-bit: 0-4095)

`Kp` = `33.0`
: Proportional gain for PID controller

`Kd` = `11.0`
: Derivative gain for PID controller

`BASE_SPEED` = `100`
: Normal cruising speed (PWM: 0-255)

`MAX_SPEED` = `200`
: Maximum allowed motor speed (PWM: 0-255)

> **Note:** ADC resolution is set to 12-bit (`analogReadResolution(12)`), giving values from 0 to 4095.

<img width="612" height="402" alt="Image" src="https://github.com/user-attachments/assets/a5bf7c57-99ba-49b9-9e79-134fa00eadd2" />

## 🗺️ Mission Sequence (BLUE) 
opposite for red side

| Step | Action              | Details                            |
|------|---------------------|------------------------------------|
| 1    | Drive to Junction 4 | Follow line, count 4 intersections |
| 2    | **Turn RIGHT**      | 90° pivot turn                     |
| 3    | Drive to Junction 3 | Pass **Checkpoint A**              |
| 4    | **Turn RIGHT**      | 90° pivot turn                     |
| 5    | Drive to Junction 1 | 2-second confirmation stop         |
| 6    | **Turn LEFT**       | Head toward **Checkpoint B**       |
| 7    | Drive to Junction 2 | Pass **Checkpoint B**              |
| 8    | **Turn LEFT**       | Navigate toward **Checkpoint C**   |
| 9    | Final Approach      | Alignment and finish sequence      |

<p align="center">
  <b>⭐ Star this repo if it helped your robot cross the finish line!</b>
</p>
