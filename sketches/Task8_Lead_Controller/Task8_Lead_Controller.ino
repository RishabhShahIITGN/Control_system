// ============================================================================
//  Task 8: Lead Compensator + Anti-Windup Integral – Hardware Implementation (v3)
//  ES 245 Course Project Part-II  |  Ball/Car-and-Beam System
// ============================================================================
//
//  KEY HARDWARE-TESTED IMPROVEMENTS & FIXES in this version:
//    1. maxTiltDeg = 16.0°: Clamps beam deflection to ±16° around trim.
//       (Prevents the beam from tilting like a steep slide and slamming into ends)
//    2. gainMultiplier = 1.0: Matches optimal Task 7 design gain (Kc = 4.50, Pm = 74.6°).
//       (Tuneable live via 'G' command without over-amplifying sensor noise)
//    3. True Zone-based Anti-Windup Integral:
//       - Ki_gain = 0.03 (gentle steady-state trim to overcome track stiction)
//       - integralMax = 5.0° (caps integral contribution strictly to ±5°)
//       - integralZoneCm = ±6.0 cm (integrates ONLY within ±6 cm of setpoint;
//         resets to 0 when outside to prevent windup during large car travel)
//    4. Outlier-Aware Ultrasonic Filter:
//       - Rejects single-pulse reflection spikes
//       - Accepts genuine persistent motion after 5 consecutive samples (100 ms)
//    5. Full Interactive Serial Tuning (115200 baud):
//       - G<val> : Set lead gain multiplier     (e.g. G1.0, G1.5)
//       - T<val> : Set servo neutral trim angle (e.g. T107.6)
//       - R<val> : Set target distance setpoint (e.g. R35.0)
//       - I<val> : Set integral gain Ki        (e.g. I0.03, I0.05)
//       - M<val> : Set max tilt clamp angle    (e.g. M16.0, M25.0)
//       - Z<val> : Set integral zone distance   (e.g. Z6.0, Z50.0)
//       - D      : Flip servo direction        (+1 <-> -1)
//       - S      : Start / Stop control toggle (safe pause at trim)
//       - ?      : Print current configuration & telemetry
//
// ============================================================================

#include <Servo.h>
#include <math.h>

// ─────────────────────────── Pin Definitions ────────────────────────────────
const int TRIG_PIN  = 9;
const int ECHO_PIN  = A1;
const int SERVO_PIN = 3;

// ─────────────────────────── Hardware Configuration ─────────────────────────
float u0_trim   = 107.6;     // Servo neutral trim (deg) - horizontal beam
float setpoint  = 35.0;      // Target distance (cm)

const float SERVO_MIN = 50.0;   // Mechanical absolute lower limit (deg)
const float SERVO_MAX = 160.0;  // Mechanical absolute upper limit (deg)
float maxTiltDeg      = 16.0;   // Maximum allowed tilt (+/- deg around trim)

// Direction = 1 (servo < trim tilts towards sensor; servo > trim tilts away)
int direction = 1;

// ─────────────────── Discrete Lead Compensator Coefficients ─────────────────
// From C(s) = 4.50 * (s + 0.050) / (s + 3.50) via Tustin at Ts = 0.02 s (50 Hz)
const float B0_BASE =  4.350000;
const float B1_BASE = -4.345652;
const float A1_NEG  =  0.932367;

// ─────────────────── Tuning Parameters ──────────────────────────────────────
float gainMultiplier   = 1.0;       // Baseline Task 7 lead compensator gain
float Ki_gain          = 0.03;      // Gentle integral gain to overcome stiction
float integralMax      = 5.0;       // Strictly cap integral to +/- 5.0 deg
float integralZoneCm   = 6.0;       // Zone-based anti-windup window (+/- 6 cm)

// ─────────────────────── Controller State Variables ─────────────────────────
float u_prev     = 0.0;
float error_prev = 0.0;
float integral   = 0.0;

// ─────────────────────── Sensor Filtering ───────────────────────────────────
const float ALPHA_DIST   = 0.25;    // Exponential moving average filter weight
const float MAX_JUMP_CM  = 8.0;     // Noise spike threshold (cm)
float filteredDist       = 20.0;
float lastValidDist      = 20.0;

// ─────────────────────── Timing ─────────────────────────────────────────────
const unsigned long SAMPLE_TIME_MS = 20;   // 50 Hz control loop (Ts = 0.02 s)
unsigned long lastSampleTime = 0;

// ─────────────────────── Control State ──────────────────────────────────────
bool controlEnabled = false;

Servo servo;

// ============================================================================
//  Ultrasonic Sensor Read (HC-SR04)
// ============================================================================
float readUltrasonicCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  // Measure echo duration (timeout 25 ms covers full beam with margin)
  long duration = pulseIn(ECHO_PIN, HIGH, 25000UL);
  if (duration == 0) return -1.0;

  float dist_cm = (float)duration * 0.0343f / 2.0f;
  if (dist_cm < 2.0f || dist_cm > 50.0f) return -1.0;
  return dist_cm;
}

// ============================================================================
//  Filtered Distance with Outlier Rejection + EMA
// ============================================================================
float getFilteredDistance() {
  float raw = readUltrasonicCm();
  if (raw < 0.0f) return filteredDist;

  static int outlierCount = 0;
  // Reject single-pulse noise spikes, but accept after 5 consecutive samples (0.1 s)
  if (fabs(raw - lastValidDist) > MAX_JUMP_CM) {
    outlierCount++;
    if (outlierCount < 5) return filteredDist;
  }
  outlierCount = 0;

  lastValidDist = raw;
  filteredDist = ALPHA_DIST * raw + (1.0f - ALPHA_DIST) * filteredDist;
  return filteredDist;
}

// ============================================================================
//  Serial Command Parser (Non-blocking)
// ============================================================================
void processSerialCommand() {
  if (!Serial.available()) return;

  String cmd = Serial.readStringUntil('\n');
  cmd.trim();
  if (cmd.length() == 0) return;

  char tag = cmd.charAt(0);
  float val = 0.0f;
  if (cmd.length() > 1) {
    val = cmd.substring(1).toFloat();
  }

  switch (tag) {
    case 'G': case 'g':   // Gain multiplier
      if (val > 0.0f && val <= 10.0f) {
        gainMultiplier = val;
        Serial.print(">> Gain set to "); Serial.println(gainMultiplier, 2);
      }
      break;

    case 'T': case 't':   // Trim angle
      if (val >= 60.0f && val <= 150.0f) {
        u0_trim = val;
        Serial.print(">> Trim set to "); Serial.print(u0_trim, 1); Serial.println(" deg");
      }
      break;

    case 'R': case 'r':   // Setpoint distance
      if (val >= 5.0f && val <= 45.0f) {
        setpoint = val;
        u_prev = 0.0f;
        error_prev = 0.0f;
        integral = 0.0f;
        Serial.print(">> Setpoint set to "); Serial.print(setpoint, 1); Serial.println(" cm");
      }
      break;

    case 'I': case 'i':   // Integral gain
      if (val >= 0.0f && val <= 1.0f) {
        Ki_gain = val;
        integral = 0.0f;
        Serial.print(">> Ki set to "); Serial.println(Ki_gain, 3);
      }
      break;

    case 'M': case 'm':   // Max tilt clamp angle
      if (val >= 5.0f && val <= 35.0f) {
        maxTiltDeg = val;
        Serial.print(">> Max tilt set to ±"); Serial.print(maxTiltDeg, 1); Serial.println(" deg");
      }
      break;

    case 'Z': case 'z':   // Integral zone distance
      if (val >= 1.0f && val <= 50.0f) {
        integralZoneCm = val;
        integral = 0.0f;
        Serial.print(">> Integral zone set to ±"); Serial.print(integralZoneCm, 1); Serial.println(" cm");
      }
      break;

    case 'D': case 'd':   // Flip servo direction
      direction = -direction;
      u_prev = 0.0f;
      error_prev = 0.0f;
      integral = 0.0f;
      Serial.print(">> Direction flipped to "); Serial.println(direction);
      break;

    case 'S': case 's':   // Toggle control on/off
      controlEnabled = !controlEnabled;
      if (controlEnabled) {
        u_prev = 0.0f;
        error_prev = 0.0f;
        integral = 0.0f;
        Serial.println(">> CONTROL ENABLED");
      } else {
        servo.write((int)u0_trim);
        Serial.println(">> CONTROL DISABLED (servo at trim)");
      }
      break;

    case '?':   // Print current settings
      Serial.println("--- Current Settings ---");
      Serial.print("  Setpoint:      "); Serial.print(setpoint, 1);       Serial.println(" cm");
      Serial.print("  Trim (u0):     "); Serial.print(u0_trim, 1);       Serial.println(" deg");
      Serial.print("  Gain mult:     "); Serial.println(gainMultiplier, 2);
      Serial.print("  Ki:            "); Serial.println(Ki_gain, 3);
      Serial.print("  Integral Zone: ±"); Serial.print(integralZoneCm, 1); Serial.println(" cm");
      Serial.print("  Integral Max:  ±"); Serial.print(integralMax, 1);    Serial.println(" deg");
      Serial.print("  Max Tilt:      ±"); Serial.print(maxTiltDeg, 1);    Serial.println(" deg");
      Serial.print("  Direction:     "); Serial.println(direction);
      Serial.print("  Control:       "); Serial.println(controlEnabled ? "ENABLED" : "DISABLED");
      Serial.print("  Distance:      "); Serial.print(filteredDist, 1);   Serial.println(" cm");
      Serial.println("------------------------");
      break;

    default:
      Serial.println(">> Commands: G<val>/T<val>/R<val>/I<val>/M<val>/Z<val>/D/S/?");
      break;
  }
}

// ============================================================================
//  Setup
// ============================================================================
void setup() {
  Serial.begin(115200);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  servo.attach(SERVO_PIN);
  servo.write((int)u0_trim);

  Serial.println();
  Serial.println("============================================");
  Serial.println("  Task 8: Lead + Anti-Windup Controller (v3)");
  Serial.println("  Lead: C(s) = 4.50*(s+0.05)/(s+3.50)");
  Serial.println("============================================");
  Serial.print("  Trim Angle:    "); Serial.println(u0_trim, 1);
  Serial.print("  Max Tilt:      ±"); Serial.print(maxTiltDeg, 1); Serial.println(" deg");
  Serial.print("  Direction:     "); Serial.println(direction);
  Serial.print("  Gain Mult:     "); Serial.println(gainMultiplier, 2);
  Serial.print("  Ki:            "); Serial.println(Ki_gain, 3);
  Serial.print("  Integral Zone: ±"); Serial.print(integralZoneCm, 1); Serial.println(" cm");
  Serial.println("============================================");

  delay(500);
  for (int i = 0; i < 10; i++) {
    float d = readUltrasonicCm();
    if (d > 0.0f) {
      filteredDist = d;
      lastValidDist = d;
    }
    delay(25);
  }

  Serial.print("Initial distance: ");
  Serial.print(filteredDist, 1);
  Serial.println(" cm");
  Serial.println("Waiting 3 s at trim, then auto-enabling...");

  delay(3000);

  controlEnabled = true;
  u_prev = 0.0f;
  error_prev = 0.0f;
  integral = 0.0f;
  lastSampleTime = millis();

  Serial.println(">> CONTROL ENABLED (auto-start)");
}

// ============================================================================
//  Main Control Loop (50 Hz)
// ============================================================================
void loop() {
  processSerialCommand();

  unsigned long now = millis();
  if (now - lastSampleTime < SAMPLE_TIME_MS) return;
  lastSampleTime = now;

  float dist_cm = getFilteredDistance();
  float servo_deg;

  if (controlEnabled) {
    float error = setpoint - dist_cm;

    // ── 1. Discrete Lead Compensator (filtered PD) ──
    float u_lead = A1_NEG * u_prev
                 + gainMultiplier * B0_BASE * error
                 + gainMultiplier * B1_BASE * error_prev;

    u_prev     = u_lead;
    error_prev = error;

    // ── 2. Zone-based Anti-Windup Integral ──
    // ONLY accumulate when the car is within +/- integralZoneCm of target.
    // When far away, reset integral to 0 so momentum never builds up to smash into ends!
    if (fabs(error) <= integralZoneCm) {
      integral += Ki_gain * error * (SAMPLE_TIME_MS / 1000.0f);
      integral = constrain(integral, -integralMax, integralMax);
    } else {
      integral = 0.0f; // Clear windup while outside the settling zone
    }

    // ── 3. Total Control Output = Lead + Integral ──
    float u_total = u_lead + integral;

    // ── 4. Tilt Angle Saturation ──
    // Limit beam deflection to +/- maxTiltDeg around trim to prevent violent acceleration
    u_total = constrain(u_total, -maxTiltDeg, maxTiltDeg);

    // ── 5. Servo Command Output ──
    servo_deg = u0_trim + (float)direction * u_total;
    servo_deg = constrain(servo_deg, SERVO_MIN, SERVO_MAX);

    servo.write((int)servo_deg);

  } else {
    servo_deg = u0_trim;
    servo.write((int)servo_deg);
  }

  // ── Stream data for Serial Plotter / Monitor ──
  Serial.print("SP:");    Serial.print(setpoint, 1);            Serial.print(",");
  Serial.print("Dist:");  Serial.print(dist_cm, 1);             Serial.print(",");
  Serial.print("Servo:"); Serial.print(servo_deg, 1);           Serial.print(",");
  Serial.print("Err:");   Serial.print(setpoint - dist_cm, 1);  Serial.print(",");
  Serial.print("Int:");   Serial.println(integral, 2);
}
