# hexapod_trail

Unified git repo for both **Drake simulation** (`hexapod_drake.py`) and **ESP32 + PCA9685 firmware** (`hexapod_trail.ino`).

## Run Drake Simulation
```bash
source ~/drake-env/bin/activate
python hexapod_drake.py
```

## Run Arduino / ESP32 Firmware
Open `hexapod_trail.ino` in the Arduino IDE (115200 baud Serial Monitor).
- Boots in safe centered `IDLE` (`AUTO_START_SWEEP = false`). Send `HELP` for commands, `!` or `STOP` for immediate E-stop.
- **Note:** `Config.h` currently holds placeholder rectangular leg geometry (`L_COXA=35 mm`, `L_FEMUR=65 mm`, `L_TIBIA=100 mm`, angles `±45/±90/±135°`). Before running assembled hardware matching `hexapod_drake.py`, update `Config.h` to the 6-way radial star layout (`0/60/120/180/240/300°`, `HIP_RADIUS=125 mm`, `BODY_MOUNT_DROP=8 mm`, `COXA=56 mm`, `UPPER=128 mm`, `LOWER=185 mm`), calibrate servo directions/limits, and set `ENABLE_SECOND_PCA9685 = true` for the second PCA9685 (`0x41`).

## Run C++ Unit Tests
```bash
g++ -std=c++17 -Wall -Wextra -Werror -I. tests/hexapod_test.cpp -lm -o /tmp/hexapod_test && /tmp/hexapod_test
```
