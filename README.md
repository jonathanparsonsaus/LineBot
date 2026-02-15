# LineBot 1m Straight (Arduino Nano)

This project controls a 2-wheel differential robot with encoder feedback to run a straight-line cycle:
- Forward ~1 meter
- Short pause
- Reverse ~1 meter
- Stop

Main sketch: `LineBot_1m_Straight/LineBot_1m_Straight.ino`

## Current Status

- Endpoint stall behavior is largely fixed.
- Straightness is improved but still has residual curve drift (small persistent A/B mismatch).
- Static trim sweeps were not robust by themselves.
- Next planned improvement is structural: add integral bias rejection to sync control.

See `PROJECT SUMMARY.MD` for full tuning history and next-session plan.

## Hardware Pins

### Motor driver
- `AN1` (D9): Motor A PWM
- `AN2` (D8): Motor A direction
- `BN1` (D11): Motor B PWM
- `BN2` (D12): Motor B direction
- `STBY` (D10): Driver enable (HIGH)

### Encoders
- `ENC_A_A` (D2 / INT0): Encoder A channel A
- `ENC_A_B` (D4): Encoder A channel B
- `ENC_B_A` (D3 / INT1): Encoder B channel A
- `ENC_B_B` (D5): Encoder B channel B

## Control Overview

Loop timing:
- `CONTROL_MS = 10` (100 Hz control)
- `LOG_MS = 50` (CSV telemetry)

Controller layers:
- Trapezoidal speed profile (`V_MAX_TPS`, `A_MAX_TPS2`)
- Wheel-speed PI + feedforward
- Cross-coupled straightness sync (`mismatchDist`, `mismatchRate`)
- Near-end creep + stall guard logic
- PWM slew limiting and launch-region feedforward adjustment

## Important Tunables (Current)

- Motion profile:
  - `V_MAX_TPS = 460`
  - `A_MAX_TPS2 = 1000`
- Feedforward:
  - `KV_Q10_FWD = 389`, `KV_Q10_REV = 481`
  - `KV_Q10_FWD_LAUNCH = 320`
  - `KS_FF_FWD = 24`, `KS_FF_REV = 30`
  - `KS_FF_FWD_LAUNCH = 16`
- Sync:
  - `K_SYNC_NUM_P = 9`
  - `K_SYNC_NUM_D = 7`
  - `SYNC_LIMIT_TPS = 50`
  - `HEADING_ACTIVE_TPS = 100`
  - `STRAIGHT_TRIM_TPS = 1`
- Endpoint handling:
  - `CREEP_BAND_TICKS = 60`, `CREEP_TPS = 60`
  - `STALL_GUARD_MAX_REMAIN = 80`
  - `STALL_GUARD_MAX_CMD_TPS = 120`
  - `STALL_GUARD_CYCLES = 120`

## Build and Upload

Open `LineBot_1m_Straight/LineBot_1m_Straight.ino` in Arduino IDE.

Typical IDE settings:
- Board: `Arduino Nano`
- Processor: correct Nano bootloader variant
- Port: correct COM port
- Baud (for logs): `38400`

## Logging

You can capture serial CSV logs with:

```powershell
powershell -ExecutionPolicy Bypass -File scripts/capture_log.ps1 -Port COM5 -Baud 38400 -OutDir logs
```

Change `COM5` to your actual port.

## Next Technical Direction

To improve straightness reliably:
- Stop relying on larger static trim sweeps.
- Add a small integral term to straightness sync (with clamp and anti-windup) to reject persistent bias.
- Re-test repeatability across multiple back-to-back runs.
