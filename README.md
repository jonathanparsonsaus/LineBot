# LineBot 1m Square (Arduino Nano)

This project drives a 2-wheel differential robot using encoder-based velocity control.  
The current sketch (`LineBot_1m_Straight.ino`) runs a repeating pattern:
- Drive forward for about 1 meter
- Turn left about 90 degrees
- Repeat continuously

## Pin Setup

### Motor Driver Pins
- `AN1` (D9): Motor A PWM
- `AN2` (D8): Motor A direction
- `BN1` (D11): Motor B PWM
- `BN2` (D12): Motor B direction
- `STBY` (D10): Driver standby/enable (set HIGH in setup)
- `LED1` (D6): Status LED pin (declared, currently unused by logic)

### Encoder Pins
- `ENC_A_A` (D2 / INT0): Encoder A channel A interrupt input
- `ENC_A_B` (D4): Encoder A channel B direction sense
- `ENC_B_A` (D3 / INT1): Encoder B channel A interrupt input
- `ENC_B_B` (D5): Encoder B channel B direction sense

## How the Project Works

## 1) Motion State Machine
The loop has two states:
- `SQ_FORWARD`: both wheels target positive speed (`+200 ticks/s`)
- `SQ_TURN`: left/right wheels target opposite speeds (`+200 / -200 ticks/s`) for in-place left turn

Timing constants:
- `FORWARD_MS = 17300` (approx. 1 meter for this robot calibration)
- `TURN_MS = 2200` (approx. 90 degrees)

## 2) Encoder Measurement
Encoder counts are updated in interrupt service routines (ISRs) on D2 and D3 rising edges.  
Each control cycle reads count deltas to estimate wheel velocity in ticks/second.

## 3) 100 Hz Velocity Control
The control loop runs every `CONTROL_MS = 10` ms (100 Hz):
- Requested state-machine target (`target*_tps`) is ramped into `set*_tps` to avoid jerk
- Measured speed is smoothed (moving window + low-pass filter)
- PI controller corrects error (`setpoint - measured`)
- Feedforward adds baseline PWM (`KV_FF * speed + KS_FF * sign`)
- Output is clamped and slew-limited before motor command

This architecture reduces chatter/noise and makes motion smoother on resource-limited boards like the Arduino Nano.

## 4) Serial Debug Output
Every `LOG_MS = 200` ms, serial output prints:
- `SET` (ramped target speed)
- `TPS` (measured speed)
- `PWM` (applied motor command)

Baud rate: `38400`.

## Key Tunables

In `LineBot_1m_Straight.ino`, these are the main tuning knobs:
- PI gains: `kp`, `ki`
- Target ramp: `MAX_TPS_ACCEL`
- Speed filter: `SPEED_LPF_ALPHA`
- Feedforward: `KV_FF`, `KS_FF`
- Minimum drive PWM: `PWM_MIN_DRIVE`
- PWM slew limit: `PWM_SLEW_STEP`

Suggested practical tuning order:
1. `KS_FF` (ensure reliable motor start)
2. `PWM_SLEW_STEP` (reduce jerk/chatter)
3. `kp`, then `ki` (stability and tracking)
4. `MAX_TPS_ACCEL` (transition aggressiveness)

## Build/Upload

Open `LineBot_1m_Straight.ino` in Arduino IDE and upload to an Arduino Nano.

Typical Arduino IDE settings:
- Board: `Arduino Nano`
- Processor: choose the correct bootloader variant for your Nano
- Port: your connected COM port

## Notes

- The distance and turn timing constants are calibrated estimates and may need adjustment for wheel diameter, battery voltage, and floor friction.
- The code assumes encoder polarity/direction sense as currently wired; if a wheel runs opposite, adjust encoder or motor direction logic accordingly.
