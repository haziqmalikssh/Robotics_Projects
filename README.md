# EEbot Maze Runner – Final Project

A line-following and obstacle-reactive robot built on the **HCS12** microcontroller with the **EEBOT** chassis. The robot uses guider sensors, bumpers, ADC inputs, motor control lines, and an LCD display to navigate a maze and report its state.

---

## Demo Video

https://www.youtube.com/shorts/l_xbtSeKybk

[![EEBot Maze Runner Demo](https://img.youtube.com/vi/l_xbtSeKybk/hqdefault.jpg)](https://www.youtube.com/shorts/l_xbtSeKybk)

---

## Features

###  Motion & Control
- Forward, reverse, left/right turns, and timed alignment corrections.
- Motor control via:
  - **PORTA** – direction bits  
  - **PTT[5:4]** – motor enable/speed
- Built-in **state machine**:
  - `START`, `FWD`, `ALL_STOP`, `LEFT_TRN`, `RIGHT_TRN`,  
    `REV_TRN`, `LEFT_ALIGN`, `RIGHT_ALIGN`

### Sensors
- **Guider sensors** (Line, Bow, Port, Mid, Starboard) read using ADC **AN1**.
- **Battery voltage monitoring** via ADC **AN0**.
- **Bumpers** via `PORTAD0` to trigger state transitions.
- LED illumination control for guider sensors.

###  LCD Display
- Shows:
  - **Battery voltage** (scaled and formatted)
  - **Current robot state**
- Internal shadow buffers for clean updates.

###  Timing
- Uses **Timer Overflow interrupt (TOF)** as a ~23 Hz timebase.
- TOF used for timed turns (`LEFT_TRN`, `RIGHT_TRN`).

---

## File Overview
- **Main loop**: reads sensors, updates LCD, and dispatches state logic.
- **Dispatcher**: routes execution based on the current state.
- **State routines**: handle movement and transitions.
- **ADC/LCD initialization** and low-level drivers included.
- **Utility functions**: delays, hex/binary conversions, cursor control, etc.

---

## How It Works (Brief)

1. **Startup**  
   Initialize ports, LCD, ADC, and motor outputs.

2. **Main Loop**  
   - Turn on guider LEDs → read all sensors → turn LEDs off.  
   - Update battery voltage and state on the LCD.  
   - Execute the active state handler (`FWD_ST`, `LEFT_TRN_ST`, etc.).

3. **Line Following**  
   - Compare guider readings to baseline + variance.  
   - Trigger partial turns or alignment states if line is lost.

4. **Obstacle Handling**  
   - Bumpers trigger reverse → turn → resume behavior.  

5. **Timed Turning**  
   - Uses `TOF_COUNTER` vs `T_TURN` to control turn duration.

---

## Requirements
- HCS12 microcontroller (e.g., 9S12DP256)
- EEBOT robot chassis with guider sensors & bumpers
- LCD connected via PORTB/PTJ
- Compatible assembly toolchain (ASM12 / CodeWarrior)

---

## Notes
- Sensor baseline values may need tuning depending on lighting conditions.
- Debugging utilities (binary & hex display) included but not used by default.

---

## Author
Final Project – EEbot Maze Runner  
HCS12 Embedded Systems Lab
