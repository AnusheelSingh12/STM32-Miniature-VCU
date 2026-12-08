/*
  MINIATURE VCU MOTOR CONTROLLER  --  v2 (development, NOT yet compiled on hardware)
  Board: STM32 NUCLEO-F446RE (Arduino STM32 core)
  Driver: TB6612FNG   Motor: N20 DC motor with quadrature Hall encoder

  PURPOSE OF v2
  v1 stays frozen as the baseline. v2 adds what the experiments need and fixes
  things found while analysing v1. With the LEGACY switches below left at their
  defaults, the PI loop, thresholds and pedal-to-target map behave like v1.

  WHAT CHANGED vs v1
   1. Fixed 20 ms control tick on micros(); RPM uses the real elapsed time.
   2. Pedals are sampled every loop pass; protection is enforced immediately
      (no waiting for the next control tick). Optional latency pin for a scope.
   3. Raw ADC values and percentages in telemetry come from the SAME sample.
   4. Telemetry row is emitted right after a control step, so each row matches
      one control step. Log period is selectable (20 ms ... 1 s).
   5. Host test modes over serial (fixed target, open-loop PWM, set gains),
      with a host heartbeat timeout. Protections still gate every mode.
   6. Integral bound can be set in output units (LEGACY_INTEGRAL_BOUND = 0).
   7. Optional APPS/brake hysteresis and APPS debounce (default off = v1).
   8. Encoder skipped-transition counter (diagnoses missed counts).
   9. Derivative term removed: the controller is PI. Fake calibration flag removed.

  SERIAL COMMANDS (line ends with newline; the host must send "H" at least
  every HOST_TIMEOUT_MS while in a test mode or the motor halts):
    H            heartbeat
    T,<rpm>      closed-loop fixed target (0..MAX_TARGET_RPM)
    O,<pwm>      open-loop PWM (0..MAX_PWM)
    K,<kp>,<ki>  set gains (clears integral)
    L,<ms>       log period, rounded to a multiple of 20 ms (20..1000)
    X            halt (motor off until P, T or O)
    P            return to pedal mode
    ?            print one '#' status line
  MATLAB must ignore lines that start with '#'.

  The prototype is NOT a safety-rated controller.
*/

#include <Arduino.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define FW_VERSION "v2.0-dev"

// ---------------- BEHAVIOUR SWITCHES (defaults = v1 behaviour) -------------
#define LEGACY_INTEGRAL_BOUND 1     // 1: I limited to +-300 RPM*s (v1). 0: |Ki*I| <= MAX_PWM
#define APPS_HYST_PCT         0.0f  // fault clears when diff <= threshold - hysteresis
#define BRAKE_HYST_PCT        0.0f  // override clears when brake < threshold - hysteresis
#define APPS_DEBOUNCE_MS      0     // diff must exceed threshold this long to fault
#define ADC_OVERSAMPLE        1     // samples averaged per pedal channel
#define ENABLE_LATENCY_PIN    1     // LATENCY_PIN HIGH while the motor is inhibited
#define PRINT_VERSION_COMMENT 0     // 1: print "# fw=..." before the CSV header
#define SERIAL_BAUD           115200 // use 460800 when logging every 20 ms (set MATLAB to match)
#define MOTOR_STATE_ACTIVE_STR "PID_ACTIVE" // kept so the v1 dashboard still works

// ---------------- PIN ASSIGNMENTS (same as v1) ----------------
const uint8_t APPS1_PIN       = A0;
const uint8_t APPS2_PIN       = A1;
const uint8_t BRAKE_PIN       = A2;

const uint8_t MOTOR_PWM_PIN   = D12;
const uint8_t MOTOR_AIN1_PIN  = D5;
const uint8_t MOTOR_AIN2_PIN  = D6;
const uint8_t MOTOR_STBY_PIN  = D3;

const uint8_t ENCODER_A_PIN   = D10;
const uint8_t ENCODER_B_PIN   = D9;

const uint8_t BRAKE_LED_PIN      = D7;
const uint8_t APPS_FAULT_LED_PIN = D8;
const uint8_t LATENCY_PIN        = D4;   // verify D4 is free on your wiring

// ---------------- CONFIGURATION -------------------
// Provisional: mean of CW -2762 and CCW +2686 single-revolution tests.
// Replace with the repeated multi-revolution calibration result.
const float COUNTS_PER_OUTPUT_REV = 2724.0f;

const float APPS_MAX_DIFFERENCE_PCT = 10.0f;
const float BRAKE_OVERRIDE_PCT      = 10.0f;
const float MAX_TARGET_RPM          = 200.0f;
const float THROTTLE_DEADBAND_PCT   = 3.0f;
const int   MAX_PWM                 = 102;      // about 40 % duty

const uint32_t CONTROL_PERIOD_US = 20000UL;     // 50 Hz control
const uint32_t HOST_TIMEOUT_MS   = 3000UL;

// ---------------- PI GAINS (initial values, not tuned) ----------------
// Output is a PWM count (0..MAX_PWM); the input error is in RPM.
float Kp = 0.50f;
float Ki = 0.15f;

// ---------------- TYPES AND STATE ----------------
enum Mode  { MODE_PEDAL, MODE_TARGET, MODE_OPEN_LOOP, MODE_HALT };
enum State { ST_IDLE, ST_PI_ACTIVE, ST_APPS_FAULT, ST_BRAKE_OVERRIDE, ST_OPEN_LOOP };

const char *stateName(State s) {
  switch (s) {
    case ST_PI_ACTIVE:      return MOTOR_STATE_ACTIVE_STR;
    case ST_APPS_FAULT:     return "APPS_FAULT";
    case ST_BRAKE_OVERRIDE: return "BRAKE_OVERRIDE";
    case ST_OPEN_LOOP:      return "OPEN_LOOP";
    default:                return "IDLE";
  }
}

volatile long     encoderCount = 0;
volatile uint8_t  previousAB   = 0;
volatile uint32_t encoderSkips = 0;   // transitions where a state change was missed

long     previousCount = 0;
long     countAtTick   = 0;
uint32_t prevControlUs = 0;
uint32_t nextControlUs = 0;

int apps1Raw = 0, apps2Raw = 0, brakeRaw = 0;
float apps1Pct = 0, apps2Pct = 0, brakePct = 0;
float pedalTarget = 0;

float measuredRPM = 0, targetRPM = 0, integralTerm = 0;
int   pwmCommand = 0;
bool  appsFault = false, brakeOverride = false, wasInhibited = false;

Mode  mode  = MODE_PEDAL;
State state = ST_IDLE;
float hostTargetRPM = 0;
int   hostPWM = 0;
uint32_t hostLastMs = 0;

uint16_t logDivider = 5;      // 5 x 20 ms = 100 ms (v1 rate)
uint16_t tickCount  = 0;

char cmdBuf[48];
uint8_t cmdLen = 0;

// Quadrature transition lookup table (same as v1).
const int8_t transitionTable[16] = {
   0, -1,  1,  0,
   1,  0,  0, -1,
  -1,  0,  0,  1,
   0,  1, -1,  0
};

// ---------------- HELPERS ----------------
float clampFloat(float x, float low, float high) {
  if (x < low) return low;
  if (x > high) return high;
  return x;
}

float adcToPercent(int raw) {
  return clampFloat((raw * 100.0f) / 4095.0f, 0.0f, 100.0f);
}

int readAdcAveraged(uint8_t pin) {
  long sum = 0;
  for (int i = 0; i < ADC_OVERSAMPLE; i++) sum += analogRead(pin);
  return (int)(sum / ADC_OVERSAMPLE);
}

void encoderISR() {
  uint8_t a = digitalRead(ENCODER_A_PIN) ? 1 : 0;
  uint8_t b = digitalRead(ENCODER_B_PIN) ? 1 : 0;
  uint8_t currentAB = (a << 1) | b;
  uint8_t index = (previousAB << 2) | currentAB;
  int8_t step = transitionTable[index];
  if (step == 0 && previousAB != currentAB) encoderSkips++;   // two bits changed at once
  encoderCount += step;
  previousAB = currentAB;
}

void setMotorOutput(int pwm) {
  pwm = constrain(pwm, 0, MAX_PWM);
  if (pwm <= 0) {
    // Standby: the motor coasts. Braking would need IN1 = IN2 = HIGH instead.
    analogWrite(MOTOR_PWM_PIN, 0);
    digitalWrite(MOTOR_AIN1_PIN, LOW);
    digitalWrite(MOTOR_AIN2_PIN, LOW);
    digitalWrite(MOTOR_STBY_PIN, LOW);
    pwmCommand = 0;
    return;
  }
  digitalWrite(MOTOR_STBY_PIN, HIGH);   // forward only
  digitalWrite(MOTOR_AIN1_PIN, HIGH);
  digitalWrite(MOTOR_AIN2_PIN, LOW);
  analogWrite(MOTOR_PWM_PIN, pwm);
  pwmCommand = pwm;
}

void resetPI() { integralTerm = 0.0f; }

// ---------------- PROTECTION ----------------
bool evalAppsFault(float diff, uint32_t nowMs) {
  static bool fault = false, pending = false;
  static uint32_t since = 0;
  if (fault) {
    if (diff <= APPS_MAX_DIFFERENCE_PCT - APPS_HYST_PCT) { fault = false; pending = false; }
    return fault;
  }
  if (diff > APPS_MAX_DIFFERENCE_PCT) {
    if (!pending) { pending = true; since = nowMs; }
    if ((uint32_t)(nowMs - since) >= (uint32_t)APPS_DEBOUNCE_MS) fault = true;
  } else {
    pending = false;
  }
  return fault;
}

bool evalBrakeOverride(float pct) {
  static bool active = false;
  if (active) {
    if (pct < BRAKE_OVERRIDE_PCT - BRAKE_HYST_PCT) active = false;
  } else if (pct >= BRAKE_OVERRIDE_PCT) {
    active = true;
  }
  return active;
}

// Runs every loop pass: samples pedals, updates protection flags and LEDs.
void readPedalsAndProtect(uint32_t nowMs) {
  apps1Raw = readAdcAveraged(APPS1_PIN);
  apps2Raw = readAdcAveraged(APPS2_PIN);
  brakeRaw = readAdcAveraged(BRAKE_PIN);

  apps1Pct = adcToPercent(apps1Raw);
  apps2Pct = adcToPercent(apps2Raw);
  brakePct = adcToPercent(brakeRaw);

  appsFault     = evalAppsFault(fabs(apps1Pct - apps2Pct), nowMs);
  brakeOverride = evalBrakeOverride(brakePct);

  float demandPct = (apps1Pct + apps2Pct) * 0.5f;
  pedalTarget = (demandPct <= THROTTLE_DEADBAND_PCT) ? 0.0f
                                                     : (demandPct / 100.0f) * MAX_TARGET_RPM;

  digitalWrite(BRAKE_LED_PIN, brakeOverride ? HIGH : LOW);
  digitalWrite(APPS_FAULT_LED_PIN, appsFault ? HIGH : LOW);

  bool inhibit = appsFault || brakeOverride;
#if ENABLE_LATENCY_PIN
  digitalWrite(LATENCY_PIN, inhibit ? HIGH : LOW);
#endif
  if (inhibit && !wasInhibited) {      // enforce at once, do not wait for the control tick
    setMotorOutput(0);
    resetPI();
  }
  wasInhibited = inhibit;
}

// ---------------- SPEED ESTIMATE AND PI ----------------
void updateRPM(uint32_t elapsedUs) {
  long countSnapshot;
  noInterrupts();
  countSnapshot = encoderCount;
  interrupts();
  countAtTick = countSnapshot;

  long deltaCount = countSnapshot - previousCount;
  previousCount = countSnapshot;
  if (elapsedUs == 0) return;

  // Forward rotation gives negative counts in the tested wiring; invert the sign.
  measuredRPM = (-(float)deltaCount * 60.0e6f) / (COUNTS_PER_OUTPUT_REV * (float)elapsedUs);
}

int runPI(float error, float dt) {
#if LEGACY_INTEGRAL_BOUND
  const float iBound = 300.0f;                       // v1: limits Ki*I to 45 counts
#else
  const float iBound = (Ki > 1e-6f) ? (MAX_PWM / Ki) : 1.0e6f;  // |Ki*I| <= MAX_PWM
#endif
  float candidate = clampFloat(integralTerm + error * dt, -iBound, iBound);
  float raw = Kp * error + Ki * candidate;

  // Conditional integration: do not wind further into saturation.
  if ((raw >= 0.0f && raw <= MAX_PWM) ||
      (raw > MAX_PWM && error < 0.0f) ||
      (raw < 0.0f && error > 0.0f)) {
    integralTerm = candidate;
  }
  raw = Kp * error + Ki * integralTerm;
  return (int)roundf(clampFloat(raw, 0.0f, (float)MAX_PWM));
}

void enterHalt() {
  mode = MODE_HALT;
  hostTargetRPM = 0;
  hostPWM = 0;
  resetPI();
}

void controlStep(uint32_t nowUs) {
  uint32_t elapsedUs = nowUs - prevControlUs;
  prevControlUs = nowUs;
  float dt = elapsedUs * 1.0e-6f;
  updateRPM(elapsedUs);

  if (mode != MODE_PEDAL && (millis() - hostLastMs) > HOST_TIMEOUT_MS) enterHalt();

  float requested = 0.0f;
  if (mode == MODE_PEDAL)  requested = pedalTarget;
  if (mode == MODE_TARGET) requested = hostTargetRPM;
  targetRPM = appsFault ? 0.0f : requested;          // same convention as v1

  if (appsFault)     { state = ST_APPS_FAULT;     resetPI(); setMotorOutput(0); return; }
  if (brakeOverride) { state = ST_BRAKE_OVERRIDE; resetPI(); setMotorOutput(0); return; }
  if (mode == MODE_HALT) { state = ST_IDLE; resetPI(); setMotorOutput(0); return; }
  if (mode == MODE_OPEN_LOOP) { state = ST_OPEN_LOOP; setMotorOutput(hostPWM); return; }

  if (targetRPM < 1.0f) { state = ST_IDLE; resetPI(); setMotorOutput(0); return; }

  state = ST_PI_ACTIVE;
  setMotorOutput(runPI(targetRPM - measuredRPM, dt));
}

// ---------------- TELEMETRY ----------------
void printHeader() {
  Serial.println("time_ms,apps1_raw,apps1_pct,apps2_raw,apps2_pct,brake_raw,brake_pct,apps_fault,brake_override,encoder_count,measured_rpm,target_rpm,pwm,motor_state");
}

void emitTelemetry(uint32_t nowMs) {
  Serial.print(nowMs);                Serial.print(',');
  Serial.print(apps1Raw);             Serial.print(',');
  Serial.print(apps1Pct, 2);          Serial.print(',');
  Serial.print(apps2Raw);             Serial.print(',');
  Serial.print(apps2Pct, 2);          Serial.print(',');
  Serial.print(brakeRaw);             Serial.print(',');
  Serial.print(brakePct, 2);          Serial.print(',');
  Serial.print(appsFault ? 1 : 0);    Serial.print(',');
  Serial.print(brakeOverride ? 1 : 0);Serial.print(',');
  Serial.print(countAtTick);          Serial.print(',');
  Serial.print(measuredRPM, 2);       Serial.print(',');
  Serial.print(targetRPM, 2);         Serial.print(',');
  Serial.print(pwmCommand);           Serial.print(',');
  Serial.println(stateName(state));
}

void printStatus() {
  Serial.print("# fw="); Serial.print(FW_VERSION);
  Serial.print(" mode="); Serial.print((int)mode);
  Serial.print(" Kp="); Serial.print(Kp, 3);
  Serial.print(" Ki="); Serial.print(Ki, 3);
  Serial.print(" legacyI="); Serial.print(LEGACY_INTEGRAL_BOUND);
  Serial.print(" logMs="); Serial.print((int)logDivider * 20);
  Serial.print(" skips="); Serial.println((unsigned long)encoderSkips);
}

// ---------------- HOST COMMANDS ----------------
void handleCommand(char *line) {
  char cmd = line[0];
  if (cmd >= 'a' && cmd <= 'z') cmd -= 32;
  char *p1 = strchr(line, ',');
  char *p2 = p1 ? strchr(p1 + 1, ',') : NULL;
  float a = p1 ? (float)atof(p1 + 1) : 0.0f;
  float b = p2 ? (float)atof(p2 + 1) : 0.0f;
  hostLastMs = millis();

  switch (cmd) {
    case 'H': break;
    case 'T':
      if (mode != MODE_TARGET) resetPI();
      hostTargetRPM = clampFloat(a, 0.0f, MAX_TARGET_RPM);
      mode = MODE_TARGET;
      break;
    case 'O':
      hostPWM = (int)clampFloat(a, 0.0f, (float)MAX_PWM);
      resetPI();
      mode = MODE_OPEN_LOOP;
      break;
    case 'K':
      if (p1 && p2 && a >= 0.0f && b >= 0.0f) { Kp = a; Ki = b; resetPI(); }
      break;
    case 'L': {
      int d = (int)(a / 20.0f + 0.5f);
      logDivider = (uint16_t)constrain(d, 1, 50);
      break;
    }
    case 'X': enterHalt(); break;
    case 'P': mode = MODE_PEDAL; resetPI(); break;
    case '?': printStatus(); break;
    default: break;
  }
}

void processSerial() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (cmdLen > 0) { cmdBuf[cmdLen] = '\0'; handleCommand(cmdBuf); cmdLen = 0; }
    } else if (cmdLen < sizeof(cmdBuf) - 1) {
      cmdBuf[cmdLen++] = c;
    } else {
      cmdLen = 0;                               // overlong line: discard
    }
  }
}

// ---------------- SETUP / LOOP ----------------
void setup() {
  analogReadResolution(12);
  analogWriteResolution(8);

  pinMode(MOTOR_PWM_PIN, OUTPUT);
  pinMode(MOTOR_AIN1_PIN, OUTPUT);
  pinMode(MOTOR_AIN2_PIN, OUTPUT);
  pinMode(MOTOR_STBY_PIN, OUTPUT);
  pinMode(BRAKE_LED_PIN, OUTPUT);
  pinMode(APPS_FAULT_LED_PIN, OUTPUT);
#if ENABLE_LATENCY_PIN
  pinMode(LATENCY_PIN, OUTPUT);
  digitalWrite(LATENCY_PIN, LOW);
#endif
  pinMode(ENCODER_A_PIN, INPUT_PULLUP);
  pinMode(ENCODER_B_PIN, INPUT_PULLUP);

  digitalWrite(MOTOR_STBY_PIN, LOW);
  analogWrite(MOTOR_PWM_PIN, 0);

  previousAB = ((digitalRead(ENCODER_A_PIN) ? 1 : 0) << 1) |
                (digitalRead(ENCODER_B_PIN) ? 1 : 0);
  attachInterrupt(digitalPinToInterrupt(ENCODER_A_PIN), encoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER_B_PIN), encoderISR, CHANGE);

  Serial.begin(SERIAL_BAUD);
  delay(500);
#if PRINT_VERSION_COMMENT
  Serial.print("# fw="); Serial.println(FW_VERSION);
#endif
  printHeader();

  prevControlUs = micros();
  nextControlUs = prevControlUs + CONTROL_PERIOD_US;
  hostLastMs = millis();
  previousCount = 0;
  state = ST_IDLE;
}

void loop() {
  uint32_t nowMs = millis();
  readPedalsAndProtect(nowMs);
  processSerial();

  uint32_t nowUs = micros();
  if ((int32_t)(nowUs - nextControlUs) >= 0) {
    nextControlUs += CONTROL_PERIOD_US;
    if ((int32_t)(nowUs - nextControlUs) > (int32_t)CONTROL_PERIOD_US) {
      nextControlUs = nowUs + CONTROL_PERIOD_US;   // fell behind: resynchronise
    }
    controlStep(nowUs);
    if (++tickCount >= logDivider) {
      tickCount = 0;
      emitTelemetry(nowMs);
    }
  }
}
