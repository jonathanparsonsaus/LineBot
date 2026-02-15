#include <Arduino.h>

// ---------------- Pins ----------------
const uint8_t AN1  = 9;    // PWM
const uint8_t AN2  = 8;    // DIR
const uint8_t BN1  = 11;   // PWM
const uint8_t BN2  = 12;   // DIR
const uint8_t STBY = 10;
const uint8_t LED1 = 6;

const uint8_t ENC_A_A = 2; // INT0
const uint8_t ENC_A_B = 4;
const uint8_t ENC_B_A = 3; // INT1
const uint8_t ENC_B_B = 5;

// ---------------- Encoder counts ----------------
volatile long encA = 0;
volatile long encB = 0;

// Direction sense (verified)
void isrEncA() { if (digitalRead(ENC_A_B)) encA--; else encA++; }
void isrEncB() { if (digitalRead(ENC_B_B)) encB++; else encB--; }

// ---------------- Kinematics / mission ----------------
const long MOVE_TICKS = 3472L;              // ~1m with 33mm wheel and 360 ticks/rev

// ---------------- Control ----------------
const unsigned long CONTROL_MS = 10;        // 100 Hz
const unsigned long LOG_MS = 50;            // 20 Hz CSV logs for analysis
const unsigned long PAUSE_MS = 350;
const uint16_t DT_MAX_MS = 25;              // clamp long-loop stalls to avoid command spikes

const int V_MAX_TPS = 460;                  // peak wheel speed target (ticks/s)
const int A_MAX_TPS2 = 1000;                // accel/decel limit (ticks/s^2), softened launch
const int DONE_BAND_TICKS = 10;             // tighter finish window
const int CREEP_BAND_TICKS = 60;            // near goal, hold a small crawl until done band
const int CREEP_TPS = 60;
const int STALL_GUARD_MAX_REMAIN = 80;      // only arm stall guard near endpoint
const int STALL_GUARD_MAX_CMD_TPS = 120;    // only arm when command is already low
const uint16_t STALL_GUARD_CYCLES = 120;    // ~1.2s at 10ms loop
const int LAUNCH_FF_TICKS = 520;            // launch zone for reduced feedforward (no speed cap)

// Wheel speed PI + feedforward (Q10 fixed point)
const int32_t Q10 = 1024;
const int32_t KP_Q10 = 297;                 // 0.29 * 1024
const int32_t KI_Q10 = 154;                 // 0.15 * 1024
const int32_t I_LIMIT_Q10 = 180 * Q10;
const int32_t KV_Q10_FWD = 389;             // 0.38 * 1024
const int32_t KV_Q10_REV = 481;             // 0.47 * 1024
const int KS_FF_FWD = 24;
const int KS_FF_REV = 30;
const int32_t KV_Q10_FWD_LAUNCH = 320;      // 0.31 * 1024
const int KS_FF_FWD_LAUNCH = 16;
const int PWM_MIN_DRIVE = 36;               // softened low-end floor for smoother control
const int PWM_START_KICK = 40;              // gentler breakaway help from standstill
const int START_KICK_TPS = 120;
const int START_STILL_TPS = 12;
const int PWM_SLEW_STEP = 18;
const int PWM_SLEW_STEP_REV = 40;
const int PWM_SLEW_STEP_START = 34;

// Straight-line sync (cross-coupling)
const int K_SYNC_NUM_P = 9;                 // 0.09
const int K_SYNC_NUM_D = 7;                 // 0.07
const int K_SYNC_DEN = 100;
const int SYNC_LIMIT_TPS = 50;
const int HEADING_ACTIVE_TPS = 100;
const int STRAIGHT_TRIM_TPS = 1;            // tiny static bias to counter persistent A-leading drift

enum RunPhase : uint8_t {
  PHASE_FWD = 0,
  PHASE_PAUSE,
  PHASE_REV,
  PHASE_DONE
};

RunPhase phase = PHASE_FWD;

unsigned long lastControlMs = 0;
unsigned long lastLogMs = 0;
unsigned long pauseUntilMs = 0;

long startA = 0;
long startB = 0;
long prevA = 0;
long prevB = 0;

int32_t vCmd_tps = 0;
int32_t vA_filt_tps = 0;
int32_t vB_filt_tps = 0;
int32_t iA_q10 = 0;
int32_t iB_q10 = 0;

int pwmA_cmd = 0;
int pwmB_cmd = 0;
int pwmA_target_dbg = 0;
int pwmB_target_dbg = 0;
int32_t vTargetA_dbg = 0;
int32_t vTargetB_dbg = 0;
int32_t errA_dbg = 0;
int32_t errB_dbg = 0;
int32_t remaining_dbg = 0;
int32_t bestRemaining_t = 0x7FFFFFFF;
uint16_t stallCycles = 0;
uint32_t ctrlExecUsLast = 0;
uint32_t ctrlExecUsMax = 0;
uint32_t ctrlExecUsSum = 0;
uint32_t ctrlExecSamples = 0;

static inline int32_t clampi32(int32_t x, int32_t lo, int32_t hi) {
  if (x < lo) return lo;
  if (x > hi) return hi;
  return x;
}

static inline int32_t signi32(int32_t x) {
  if (x > 0) return 1;
  if (x < 0) return -1;
  return 0;
}

static inline int32_t abs32(int32_t x) {
  return (x < 0) ? -x : x;
}

static inline int slewInt(int current, int target, int maxStep) {
  if (target > current + maxStep) return current + maxStep;
  if (target < current - maxStep) return current - maxStep;
  return target;
}

static uint32_t isqrt_u64(uint64_t n) {
  uint64_t x = n;
  uint64_t y = (x + 1ULL) >> 1;
  while (y < x) {
    x = y;
    y = (x + n / x) >> 1;
  }
  return (uint32_t)x;
}

void driveMotor(uint8_t pwmPin, uint8_t dirPin, int pwmSigned) {
  pwmSigned = constrain(pwmSigned, -255, 255);

  if (pwmSigned == 0) {
    analogWrite(pwmPin, 0);
    digitalWrite(dirPin, LOW);
    return;
  }

  int p = abs(pwmSigned);

  if (pwmSigned > 0) {
    digitalWrite(dirPin, LOW);
    analogWrite(pwmPin, p);
  } else {
    digitalWrite(dirPin, HIGH);
    // This driver mode needs inverted duty in reverse.
    analogWrite(pwmPin, 255 - p);
  }
}

void resetSegment() {
  noInterrupts();
  startA = encA;
  startB = encB;
  prevA = encA;
  prevB = encB;
  interrupts();

  vCmd_tps = 0;
  vA_filt_tps = 0;
  vB_filt_tps = 0;
  iA_q10 = 0;
  iB_q10 = 0;
  pwmA_cmd = 0;
  pwmB_cmd = 0;
  bestRemaining_t = 0x7FFFFFFF;
  stallCycles = 0;
}

void stopAll() {
  pwmA_cmd = 0;
  pwmB_cmd = 0;
  driveMotor(AN1, AN2, 0);
  driveMotor(BN1, BN2, 0);
}

void controlStep(uint16_t dtMs) {
  long aNow, bNow;
  noInterrupts();
  aNow = encA;
  bNow = encB;
  interrupts();

  long dA = aNow - prevA;
  long dB = bNow - prevB;
  prevA = aNow;
  prevB = bNow;

  int32_t vA_tps = (int32_t)(((int64_t)dA * 1000LL) / dtMs);
  int32_t vB_tps = (int32_t)(((int64_t)dB * 1000LL) / dtMs);

  vA_filt_tps += (vA_tps - vA_filt_tps) / 4;   // alpha=0.25
  vB_filt_tps += (vB_tps - vB_filt_tps) / 4;

  const int dir = (phase == PHASE_FWD) ? +1 : -1;

  int32_t distA = (aNow - startA) * dir;
  int32_t distB = (bNow - startB) * dir;
  int32_t progress = (abs32(distA) + abs32(distB)) / 2;
  int32_t remaining = MOVE_TICKS - progress;
  if (remaining < 0) remaining = 0;
  if (remaining < bestRemaining_t) {
    bestRemaining_t = remaining;
    stallCycles = 0;
  } else if (remaining <= STALL_GUARD_MAX_REMAIN && abs32(vCmd_tps) <= STALL_GUARD_MAX_CMD_TPS) {
    if (stallCycles < 0xFFFF) stallCycles++;
  } else {
    stallCycles = 0;
  }

  int32_t vStop = (int32_t)isqrt_u64((uint64_t)2 * (uint64_t)A_MAX_TPS2 * (uint64_t)remaining);
  int32_t vGoalMag = min((int32_t)V_MAX_TPS, vStop);
  // Avoid stalling before finish: keep a small crawl until done band.
  if (remaining > DONE_BAND_TICKS && remaining <= CREEP_BAND_TICKS && vGoalMag < CREEP_TPS) vGoalMag = CREEP_TPS;
  if (remaining <= DONE_BAND_TICKS) vGoalMag = 0;
  int32_t vGoal = vGoalMag * dir;

  int32_t dvMax = (int32_t)(((int64_t)A_MAX_TPS2 * dtMs) / 1000LL);
  if (dvMax < 1) dvMax = 1;
  int32_t dv = clampi32(vGoal - vCmd_tps, -dvMax, dvMax);
  vCmd_tps += dv;

  int32_t mismatchDist = distA - distB;
  int32_t mismatchRate = vA_filt_tps - vB_filt_tps;
  int32_t vSync = ((K_SYNC_NUM_P * mismatchDist) + (K_SYNC_NUM_D * mismatchRate)) / K_SYNC_DEN;
  vSync = clampi32(vSync, -SYNC_LIMIT_TPS, SYNC_LIMIT_TPS);

  int32_t absCmd = abs32(vCmd_tps);
  if (absCmd < HEADING_ACTIVE_TPS) {
    vSync = (int32_t)(((int64_t)vSync * absCmd) / HEADING_ACTIVE_TPS);
  }

  int32_t vTargetA = vCmd_tps - vSync;
  int32_t vTargetB = vCmd_tps + vSync;
  if (absCmd > 40) {
    // Static trim for hardware asymmetry: keep B slightly slower than A.
    vTargetA -= (int32_t)dir * STRAIGHT_TRIM_TPS;
    vTargetB += (int32_t)dir * STRAIGHT_TRIM_TPS;
  }
  vTargetA_dbg = vTargetA;
  vTargetB_dbg = vTargetB;

  int32_t errA = vTargetA - vA_filt_tps;
  int32_t errB = vTargetB - vB_filt_tps;
  errA_dbg = errA;
  errB_dbg = errB;

  const bool launchZone = (phase == PHASE_FWD && progress < LAUNCH_FF_TICKS);
  const int32_t kvFwd = launchZone ? KV_Q10_FWD_LAUNCH : KV_Q10_FWD;
  const int ksFwd = launchZone ? KS_FF_FWD_LAUNCH : KS_FF_FWD;

  int64_t uA_noI_q10 = ((int64_t)KP_Q10 * errA);
  int64_t uB_noI_q10 = ((int64_t)KP_Q10 * errB);

  if (abs32(vTargetA) > 1) {
    const int32_t kvA = (vTargetA >= 0) ? kvFwd : KV_Q10_REV;
    int32_t ksA = (vTargetA >= 0) ? ksFwd : KS_FF_REV;
    uA_noI_q10 += ((int64_t)kvA * vTargetA) + ((int64_t)ksA * Q10 * signi32(vTargetA));
  }
  if (abs32(vTargetB) > 1) {
    const int32_t kvB = (vTargetB >= 0) ? kvFwd : KV_Q10_REV;
    int32_t ksB = (vTargetB >= 0) ? ksFwd : KS_FF_REV;
    uB_noI_q10 += ((int64_t)kvB * vTargetB) + ((int64_t)ksB * Q10 * signi32(vTargetB));
  }

  int64_t uA_q10 = uA_noI_q10 + iA_q10;
  int64_t uB_q10 = uB_noI_q10 + iB_q10;
  int pwmA_target = (int)clampi32((int32_t)(uA_q10 / Q10), -255, 255);
  int pwmB_target = (int)clampi32((int32_t)(uB_q10 / Q10), -255, 255);

  // Disable active reverse braking: each phase may only drive in its own direction.
  if (dir > 0) {
    if (pwmA_target < 0) pwmA_target = 0;
    if (pwmB_target < 0) pwmB_target = 0;
  } else {
    if (pwmA_target > 0) pwmA_target = 0;
    if (pwmB_target > 0) pwmB_target = 0;
  }

  // Anti-windup: integrate only if not pushing farther into output limits.
  bool blockIA = false;
  bool blockIB = false;
  if (dir > 0) {
    if (pwmA_target >= 255 && errA > 0) blockIA = true;
    if (pwmA_target <= 0 && errA < 0) blockIA = true;
    if (pwmB_target >= 255 && errB > 0) blockIB = true;
    if (pwmB_target <= 0 && errB < 0) blockIB = true;
  } else {
    if (pwmA_target <= -255 && errA < 0) blockIA = true;
    if (pwmA_target >= 0 && errA > 0) blockIA = true;
    if (pwmB_target <= -255 && errB < 0) blockIB = true;
    if (pwmB_target >= 0 && errB > 0) blockIB = true;
  }

  if (!blockIA) iA_q10 += (int32_t)(((int64_t)errA * KI_Q10 * dtMs) / 1000LL);
  if (!blockIB) iB_q10 += (int32_t)(((int64_t)errB * KI_Q10 * dtMs) / 1000LL);
  iA_q10 = clampi32(iA_q10, -I_LIMIT_Q10, I_LIMIT_Q10);
  iB_q10 = clampi32(iB_q10, -I_LIMIT_Q10, I_LIMIT_Q10);

  // Recompute final command with updated integrator.
  uA_q10 = uA_noI_q10 + iA_q10;
  uB_q10 = uB_noI_q10 + iB_q10;
  pwmA_target = (int)clampi32((int32_t)(uA_q10 / Q10), -255, 255);
  pwmB_target = (int)clampi32((int32_t)(uB_q10 / Q10), -255, 255);
  if (dir > 0) {
    if (pwmA_target < 0) pwmA_target = 0;
    if (pwmB_target < 0) pwmB_target = 0;
  } else {
    if (pwmA_target > 0) pwmA_target = 0;
    if (pwmB_target > 0) pwmB_target = 0;
  }

  if (abs32(vTargetA) < 1) pwmA_target = 0;
  if (abs32(vTargetB) < 1) pwmB_target = 0;

  const bool nearEndNoFloor = (remaining < 80);
  if (!nearEndNoFloor) {
    if (pwmA_target != 0 && abs(pwmA_target) < PWM_MIN_DRIVE) {
      pwmA_target = (pwmA_target > 0) ? PWM_MIN_DRIVE : -PWM_MIN_DRIVE;
    }
    if (pwmB_target != 0 && abs(pwmB_target) < PWM_MIN_DRIVE) {
      pwmB_target = (pwmB_target > 0) ? PWM_MIN_DRIVE : -PWM_MIN_DRIVE;
    }
  }

  const bool allowStartKick = (remaining >= 200);
  if (allowStartKick && abs32(vTargetA) > START_KICK_TPS && abs32(vA_filt_tps) < START_STILL_TPS && abs(pwmA_target) < PWM_START_KICK) {
    pwmA_target = (vTargetA > 0) ? PWM_START_KICK : -PWM_START_KICK;
  }
  if (allowStartKick && abs32(vTargetB) > START_KICK_TPS && abs32(vB_filt_tps) < START_STILL_TPS && abs(pwmB_target) < PWM_START_KICK) {
    pwmB_target = (vTargetB > 0) ? PWM_START_KICK : -PWM_START_KICK;
  }

  if (remaining <= DONE_BAND_TICKS) {
    // Final settle zone: coast and clear integrators to prevent sign chatter.
    pwmA_target = 0;
    pwmB_target = 0;
    iA_q10 = 0;
    iB_q10 = 0;
    vCmd_tps = 0;
  }

  remaining_dbg = remaining;
  pwmA_target_dbg = pwmA_target;
  pwmB_target_dbg = pwmB_target;

  bool flipA = ((pwmA_cmd > 0 && pwmA_target < 0) || (pwmA_cmd < 0 && pwmA_target > 0));
  bool flipB = ((pwmB_cmd > 0 && pwmB_target < 0) || (pwmB_cmd < 0 && pwmB_target > 0));
  bool startPulseA = (pwmA_cmd == 0 && pwmA_target != 0);
  bool startPulseB = (pwmB_cmd == 0 && pwmB_target != 0);

  int slewA = flipA ? PWM_SLEW_STEP_REV : (startPulseA ? PWM_SLEW_STEP_START : PWM_SLEW_STEP);
  int slewB = flipB ? PWM_SLEW_STEP_REV : (startPulseB ? PWM_SLEW_STEP_START : PWM_SLEW_STEP);
  pwmA_cmd = slewInt(pwmA_cmd, pwmA_target, slewA);
  pwmB_cmd = slewInt(pwmB_cmd, pwmB_target, slewB);

  driveMotor(AN1, AN2, pwmA_cmd);
  driveMotor(BN1, BN2, pwmB_cmd);

  bool doneDist = remaining <= DONE_BAND_TICKS;
  bool doneSpeed = abs32(vA_filt_tps) < 10 && abs32(vB_filt_tps) < 10 && abs32(vCmd_tps) < 10;
  bool doneStall = (stallCycles >= STALL_GUARD_CYCLES);

  if ((doneDist && doneSpeed) || doneStall) {
    stopAll();

    if (phase == PHASE_FWD) {
      phase = PHASE_PAUSE;
      pauseUntilMs = millis() + PAUSE_MS;
      digitalWrite(LED1, HIGH);
    } else if (phase == PHASE_REV) {
      phase = PHASE_DONE;
      digitalWrite(LED1, HIGH);
    }
  }
}

void setup() {
  pinMode(AN1, OUTPUT); pinMode(AN2, OUTPUT);
  pinMode(BN1, OUTPUT); pinMode(BN2, OUTPUT);
  pinMode(STBY, OUTPUT);
  pinMode(LED1, OUTPUT);

  pinMode(ENC_A_A, INPUT_PULLUP);
  pinMode(ENC_A_B, INPUT_PULLUP);
  pinMode(ENC_B_A, INPUT_PULLUP);
  pinMode(ENC_B_B, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(ENC_A_A), isrEncA, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_B_A), isrEncB, RISING);

  Serial.begin(38400);
  Serial.println(F("ms,phase,dt_ms,ctrl_us_last,ctrl_us_max,ctrl_us_avg,encA,encB,remain,vCmd,vA,vB,vTa,vTb,eA,eB,pwmAt,pwmBt,pwmA,pwmB"));

  digitalWrite(STBY, HIGH);
  stopAll();
  resetSegment();

  digitalWrite(LED1, LOW);
  lastControlMs = millis();
  lastLogMs = lastControlMs;
}

void loop() {
  unsigned long now = millis();

  if (phase == PHASE_PAUSE) {
    stopAll();
    if ((long)(now - pauseUntilMs) >= 0) {
      phase = PHASE_REV;
      resetSegment();
      lastControlMs = now; // prevent a large first dt after pause
      digitalWrite(LED1, LOW);
    }
    return;
  }

  if (phase == PHASE_DONE) {
    stopAll();
    static unsigned long tBlink = 0;
    if (now - tBlink > 600) {
      tBlink = now;
      digitalWrite(LED1, !digitalRead(LED1));
    }
    return;
  }

  if (now - lastControlMs >= CONTROL_MS) {
    uint16_t dtMs = (uint16_t)(now - lastControlMs);
    if (dtMs > DT_MAX_MS) dtMs = DT_MAX_MS;
    lastControlMs = now;
    uint32_t t0 = micros();
    controlStep(dtMs);
    ctrlExecUsLast = micros() - t0;
    if (ctrlExecUsLast > ctrlExecUsMax) ctrlExecUsMax = ctrlExecUsLast;
    ctrlExecUsSum += ctrlExecUsLast;
    ctrlExecSamples++;

    if (now - lastLogMs >= LOG_MS) {
      lastLogMs = now;
      noInterrupts();
      long a = encA;
      long b = encB;
      interrupts();
      uint32_t avgUs = (ctrlExecSamples == 0) ? 0 : (ctrlExecUsSum / ctrlExecSamples);

      Serial.print(now); Serial.print(',');
      Serial.print((int)phase); Serial.print(',');
      Serial.print(dtMs); Serial.print(',');
      Serial.print(ctrlExecUsLast); Serial.print(',');
      Serial.print(ctrlExecUsMax); Serial.print(',');
      Serial.print(avgUs); Serial.print(',');
      Serial.print(a); Serial.print(',');
      Serial.print(b); Serial.print(',');
      Serial.print(remaining_dbg); Serial.print(',');
      Serial.print(vCmd_tps); Serial.print(',');
      Serial.print(vA_filt_tps); Serial.print(',');
      Serial.print(vB_filt_tps); Serial.print(',');
      Serial.print(vTargetA_dbg); Serial.print(',');
      Serial.print(vTargetB_dbg); Serial.print(',');
      Serial.print(errA_dbg); Serial.print(',');
      Serial.print(errB_dbg); Serial.print(',');
      Serial.print(pwmA_target_dbg); Serial.print(',');
      Serial.print(pwmB_target_dbg); Serial.print(',');
      Serial.print(pwmA_cmd); Serial.print(',');
      Serial.println(pwmB_cmd);
    }
  }
}
