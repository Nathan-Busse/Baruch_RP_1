/*
 * Baruch Quadruped - Deployment 1 UNSTOW Legs
 * All servos are OFF at power-up. With no serial monitor, the legs move to
 * the UNSTOWed pose after 7 seconds. With a serial monitor connected,
 * servos stay OFF until you send a command (UNSTOW, UNSTOW <target>).
 *
 * Seesaw movement: the opposite side always mirrors (Right = 180 - Left).
 *
 * UNSTOWed pose:
 *   Set per leg and joint in the *_UNSTOW_ANGLE defines below.
 * Stowed pose the robot starts from:
 *   Set per leg and joint in the *_STOW_ANGLE defines (same as the Stow sketch).
 *
 * UNSTOW sequence:
 *   1) servos are switched on at the STOW angles, where the legs physically are
 *      (no snap to 90 first)
 *   2) ALL joints (coxa, femur and tibia of every selected leg) are driven from
 *      ONE shared timer, so every motor starts, moves and stops together,
 *      eased in and out, at a safe speed (UNSTOW_SPEED)
 */

#include <Wire.h>
#include <EEPROM.h>
#include <BaruchServo.h>

// ---------- USER CONFIGURATION ----------
#define SERVO_FREQ     50      // Hz
#define MIN_PULSE_US   500     // pulse width for   0 deg
#define MAX_PULSE_US   2500    // pulse width for 180 deg
#define MAX_TRIM       45.0f   // largest allowed trim, degrees
#define DEFAULT_SPEED  60.0f   // deg/s (manual moves)
#define EEPROM_MAGIC   0xBA51  // marks valid saved trims

#define SERVO_OFF_TIMER 7000   // all servos stay off after power-up for 7 seconds and when serial monitor is not being used.
#define UNSTOW_SPEED      15.0f  // average deg/s of the longest travel while UNSTOWing (slow = safe, lifting the robot is a heavy load)

// UNSTOW angles per leg and joint (not mirrored). Define each one here.

// Front left:
#define FRONT_LEFT_COXA_UNSTOW_ANGLE  90.0f
#define FRONT_LEFT_FEMUR_UNSTOW_ANGLE 70.0f
#define FRONT_LEFT_TIBIA_UNSTOW_ANGLE 70.0f

// Front right:
#define FRONT_RIGHT_COXA_UNSTOW_ANGLE 90.0f
#define FRONT_RIGHT_FEMUR_UNSTOW_ANGLE 110.0f
#define FRONT_RIGHT_TIBIA_UNSTOW_ANGLE 110.0f

// Back right:
#define BACK_RIGHT_COXA_UNSTOW_ANGLE  90.0f
#define BACK_RIGHT_FEMUR_UNSTOW_ANGLE 110.0f
#define BACK_RIGHT_TIBIA_UNSTOW_ANGLE 110.0f

// Back left:
#define BACK_LEFT_COXA_UNSTOW_ANGLE   90.0f
#define BACK_LEFT_FEMUR_UNSTOW_ANGLE  70.0f
#define BACK_LEFT_TIBIA_UNSTOW_ANGLE  70.0f

// STOW angles: the folded pose the robot is in when UNSTOW starts
// (same values as the Stow sketch).

// Front left:
#define FRONT_LEFT_COXA_STOW_ANGLE  30.0f
#define FRONT_LEFT_FEMUR_STOW_ANGLE 150.0f
#define FRONT_LEFT_TIBIA_STOW_ANGLE 150.0f

// Front right:
#define FRONT_RIGHT_COXA_STOW_ANGLE 30.0f
#define FRONT_RIGHT_FEMUR_STOW_ANGLE 30.0f
#define FRONT_RIGHT_TIBIA_STOW_ANGLE 30.0f

// Back right:
#define BACK_RIGHT_COXA_STOW_ANGLE  30.0f
#define BACK_RIGHT_FEMUR_STOW_ANGLE 30.0f
#define BACK_RIGHT_TIBIA_STOW_ANGLE 30.0f

// Back left:
#define BACK_LEFT_COXA_STOW_ANGLE   30.0f
#define BACK_LEFT_FEMUR_STOW_ANGLE  150.0f
#define BACK_LEFT_TIBIA_STOW_ANGLE  150.0f

// Compile-time check: every servo needs a UNSTOW angle before this builds
#ifndef FRONT_LEFT_COXA_UNSTOW_ANGLE
  #error "Define FRONT_LEFT_COXA_UNSTOW_ANGLE"
#endif
#ifndef FRONT_LEFT_FEMUR_UNSTOW_ANGLE
  #error "Define FRONT_LEFT_FEMUR_UNSTOW_ANGLE"
#endif
#ifndef FRONT_LEFT_TIBIA_UNSTOW_ANGLE
  #error "Define FRONT_LEFT_TIBIA_UNSTOW_ANGLE"
#endif
#ifndef BACK_RIGHT_COXA_UNSTOW_ANGLE
  #error "Define BACK_RIGHT_COXA_UNSTOW_ANGLE"
#endif
#ifndef BACK_RIGHT_FEMUR_UNSTOW_ANGLE
  #error "Define BACK_RIGHT_FEMUR_UNSTOW_ANGLE"
#endif
#ifndef BACK_RIGHT_TIBIA_UNSTOW_ANGLE
  #error "Define BACK_RIGHT_TIBIA_UNSTOW_ANGLE"
#endif
#ifndef BACK_LEFT_COXA_UNSTOW_ANGLE
  #error "Define BACK_LEFT_COXA_UNSTOW_ANGLE"
#endif
#ifndef BACK_LEFT_FEMUR_UNSTOW_ANGLE
  #error "Define BACK_LEFT_FEMUR_UNSTOW_ANGLE"
#endif
#ifndef BACK_LEFT_TIBIA_UNSTOW_ANGLE
  #error "Define BACK_LEFT_TIBIA_UNSTOW_ANGLE"
#endif

#if defined(ESP32) || defined(ESP8266) || defined(ARDUINO_ARCH_RP2040)
  #define EEPROM_NEEDS_COMMIT
#endif
BaruchServo pwm1 = BaruchServo(0x40);

// ---------- SERVO TABLE ----------
struct ServoMapping {
  const char* name;      // format: LEG_joint
  BaruchServo* pwm;
  uint8_t channel;
};

const ServoMapping servoMap[] = {
  {"FRONT_LEFT_coxa", &pwm1, 0},   {"FRONT_LEFT_femur", &pwm1, 1},   {"FRONT_LEFT_tibia", &pwm1, 2},
  {"FRONT_RIGHT_coxa", &pwm1, 4},  {"FRONT_RIGHT_femur", &pwm1, 5},  {"FRONT_RIGHT_tibia", &pwm1, 6},
  {"BACK_RIGHT_coxa", &pwm1, 8},   {"BACK_RIGHT_femur", &pwm1, 9},   {"BACK_RIGHT_tibia", &pwm1, 10},
  {"BACK_LEFT_coxa", &pwm1, 12},   {"BACK_LEFT_femur", &pwm1, 13},   {"BACK_LEFT_tibia", &pwm1, 14}
};
const uint8_t NUM_SERVOS = sizeof(servoMap) / sizeof(servoMap[0]);

// ---------- STATE ----------
float currentAngle[NUM_SERVOS];
float targetAngle[NUM_SERVOS];
float trimAngle[NUM_SERVOS];
bool  active[NUM_SERVOS];
float speedDps = DEFAULT_SPEED;
unsigned long lastUpdate = 0;
unsigned long bootTime = 0;
bool autoUNSTOW = true;   // false if a serial monitor is detected
bool UNSTOWDone = false;

// ============================
// Output
uint16_t pulseFor(uint8_t i) {
  float a = constrain(currentAngle[i] + trimAngle[i], 0.0f, 180.0f);
  return (uint16_t)(MIN_PULSE_US + a * (MAX_PULSE_US - MIN_PULSE_US) / 180.0f + 0.5f);
}

void writeServo(uint8_t i) {
  servoMap[i].pwm->writeMicroseconds(servoMap[i].channel, pulseFor(i));
}

void releaseServo(uint8_t i) {
  servoMap[i].pwm->setPWM(servoMap[i].channel, 0, 4096);  // full off
  active[i] = false;
  targetAngle[i] = currentAngle[i];
}

void moveServo(uint8_t i, float angle) {
  targetAngle[i] = constrain(angle, 0.0f, 180.0f);
  // A released servo's real position is unknown, so it cannot be ramped
  if (!active[i] || speedDps <= 0) {
    currentAngle[i] = targetAngle[i];
    active[i] = true;
    writeServo(i);
  }
}

// Non-blocking ramp towards the targets
void updateMotion() {
  unsigned long now = millis();
  if (now - lastUpdate < 20) return;
  float step = speedDps * (now - lastUpdate) / 1000.0f;
  lastUpdate = now;

  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    float diff = targetAngle[i] - currentAngle[i];
    if (!active[i] || diff == 0) continue;
    if (speedDps <= 0 || fabs(diff) <= step) currentAngle[i] = targetAngle[i];
    else currentAngle[i] += (diff > 0) ? step : -step;
    writeServo(i);
  }
}

// ============================
// Storage
void loadTrims() {
  uint16_t magic = 0;
  EEPROM.get(0, magic);
  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    float t = 0;
    if (magic == EEPROM_MAGIC) EEPROM.get(2 + i * sizeof(float), t);
    trimAngle[i] = (t >= -MAX_TRIM && t <= MAX_TRIM) ? t : 0;
  }
}

void saveTrims() {
  uint16_t magic = EEPROM_MAGIC;
  EEPROM.put(0, magic);
  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    EEPROM.put(2 + i * sizeof(float), trimAngle[i]);
  }
#ifdef EEPROM_NEEDS_COMMIT
  if (!EEPROM.commit()) {
    Serial.println(F("EEPROM save FAILED."));
    return;
  }
#endif
  Serial.println(F("Trims saved."));
}

// ============================
// Printing
void printServo(uint8_t i) {
  Serial.print(servoMap[i].name);
  Serial.print(F("\tch "));
  Serial.print(servoMap[i].channel);
  Serial.print(F("\tangle "));
  if (active[i]) Serial.print(targetAngle[i], 1);
  else Serial.print(F("--"));
  Serial.print(F("\ttrim "));
  Serial.print(trimAngle[i], 1);
  if (!active[i]) Serial.print(F("\t(off)"));
  Serial.println();
}

void printList() {
  for (uint8_t i = 0; i < NUM_SERVOS; i++) printServo(i);
  Serial.print(F("Speed: "));
  Serial.print(speedDps, 0);
  Serial.println(F(" deg/s"));
}

void printHelp() {
  Serial.println(F("\n<target> = FRONT_LEFT_coxa | FRONT_LEFT | SIDE_LEFT | femur | all"));
  Serial.println(F("  trim <target> <n>   set trim"));
  Serial.println(F("  off <target>        release"));
  Serial.println(F("  speed <deg/s>       0 = instant"));
  Serial.println(F("  UNSTOW                from STOW pose: all joints move together, eased, slow"));
  Serial.println(F("  UNSTOW <target>       same for one servo, leg, joint or side"));
  Serial.println(F("  stop                  freeze a running UNSTOW, servos keep holding"));
  Serial.println(F("  save | reset | list | help"));
}

// ============================
// Parsing
bool isLeft(uint8_t i) {
  return strstr(servoMap[i].name, "_LEFT_") != NULL;
}

// The same joint on the opposite side (same FRONT/BACK end)
uint8_t partnerOf(uint8_t i) {
  const char* name = servoMap[i].name;
  for (uint8_t j = 0; j < NUM_SERVOS; j++) {
    const char* other = servoMap[j].name;
    if (other[0] == name[0] && isLeft(j) != isLeft(i) &&
        strcmp(strrchr(other, '_'), strrchr(name, '_')) == 0) return j;
  }
  return i;
}

bool matches(uint8_t i, const char* sel) {
  const char* name = servoMap[i].name;
  if (strcasecmp(sel, "all") == 0 || strcasecmp(sel, name) == 0) return true;
  if (strcasecmp(sel, "SIDE_LEFT") == 0 || strcasecmp(sel, "LEFT") == 0) return isLeft(i);
  if (strcasecmp(sel, "SIDE_RIGHT") == 0 || strcasecmp(sel, "RIGHT") == 0) return !isLeft(i);
  const char* underscore = strrchr(name, '_');   // splits leg and joint
  size_t legLen = underscore - name;
  if (strlen(sel) == legLen && strncasecmp(sel, name, legLen) == 0) return true;  // leg
  return strcasecmp(sel, underscore + 1) == 0;                                    // joint
}

bool isTarget(const char* sel) {
  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    if (matches(i, sel)) return true;
  }
  return false;
}

// Strict number parsing: rejects "9o", "abc", "nan", etc.
bool parseNumber(const char* s, float &out) {
  if (s == NULL) return false;
  char* end;
  float v = strtod(s, &end);
  if (end == s || *end != '\0' || !(v >= -360 && v <= 360)) return false;
  out = v;
  return true;
}

// UNSTOW and STOW angles, in the same order as servoMap
const float UNSTOWAngles[NUM_SERVOS] = {
  FRONT_LEFT_COXA_UNSTOW_ANGLE,  FRONT_LEFT_FEMUR_UNSTOW_ANGLE,  FRONT_LEFT_TIBIA_UNSTOW_ANGLE,
  FRONT_RIGHT_COXA_UNSTOW_ANGLE, FRONT_RIGHT_FEMUR_UNSTOW_ANGLE, FRONT_RIGHT_TIBIA_UNSTOW_ANGLE,
  BACK_RIGHT_COXA_UNSTOW_ANGLE,  BACK_RIGHT_FEMUR_UNSTOW_ANGLE,  BACK_RIGHT_TIBIA_UNSTOW_ANGLE,
  BACK_LEFT_COXA_UNSTOW_ANGLE,   BACK_LEFT_FEMUR_UNSTOW_ANGLE,   BACK_LEFT_TIBIA_UNSTOW_ANGLE
};

const float STOWAngles[NUM_SERVOS] = {
  FRONT_LEFT_COXA_STOW_ANGLE,  FRONT_LEFT_FEMUR_STOW_ANGLE,  FRONT_LEFT_TIBIA_STOW_ANGLE,
  FRONT_RIGHT_COXA_STOW_ANGLE, FRONT_RIGHT_FEMUR_STOW_ANGLE, FRONT_RIGHT_TIBIA_STOW_ANGLE,
  BACK_RIGHT_COXA_STOW_ANGLE,  BACK_RIGHT_FEMUR_STOW_ANGLE,  BACK_RIGHT_TIBIA_STOW_ANGLE,
  BACK_LEFT_COXA_STOW_ANGLE,   BACK_LEFT_FEMUR_STOW_ANGLE,   BACK_LEFT_TIBIA_STOW_ANGLE
};

float UNSTOWAngleFor(uint8_t i) {
  return UNSTOWAngles[i];
}

// ---------- Sequenced UNSTOW ----------
// 1) switch on at the STOW pose  2) settle  3) ALL selected joints move to their
// UNSTOW angles from one shared timer (coxa, femur and tibia arrive together).
// Each servo goes to its own UNSTOW angle (not mirrored). Non-blocking: runs
// from loop() through updateUNSTOW(), so serial commands stay responsive
// (only stop / off / list / help are accepted while it runs).
enum UNSTOWPhase : uint8_t { UNSTOW_IDLE, UNSTOW_SETTLE, UNSTOW_MOVE };
const unsigned long UNSTOW_SETTLE_MS  = 1000;  // time to settle at the STOW pose before moving
uint8_t UNSTOWPhase = UNSTOW_IDLE;
bool UNSTOWSel[NUM_SERVOS];
unsigned long UNSTOWPhaseStart = 0;

// State of the move in progress
bool  moving[NUM_SERVOS];
float moveFrom[NUM_SERVOS];
float moveTo[NUM_SERVOS];
float moveDurationMs = 0;
unsigned long moveStart = 0;

// Start moving every selected servo to its UNSTOW angle. They all share one
// timer, so they arrive at the same moment even if their travel differs; the
// longest travel sets the duration.
void beginMove(float speed) {
  float maxDiff = 0;
  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    moving[i] = UNSTOWSel[i];
    if (!moving[i]) continue;
    moveFrom[i] = currentAngle[i];
    moveTo[i] = constrain(UNSTOWAngleFor(i), 0.0f, 180.0f);
    float d = fabs(moveTo[i] - moveFrom[i]);
    if (d > maxDiff) maxDiff = d;
  }
  moveDurationMs = maxDiff / speed * 1000.0f;
  moveStart = millis();
}

// Advance the move at the servo frame rate (20 ms), writing all motors in one
// pass with the same eased progress. Returns true once it has finished.
bool stepMove() {
  static unsigned long lastStep = 0;
  unsigned long now = millis();
  if (now - lastStep < 20) return false;
  lastStep = now;

  float t = (moveDurationMs > 0) ? (now - moveStart) / moveDurationMs : 1.0f;
  if (t > 1.0f) t = 1.0f;
  float s = t * t * (3.0f - 2.0f * t);   // ease in / ease out, same for every motor

  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    if (!moving[i]) continue;
    currentAngle[i] = moveFrom[i] + (moveTo[i] - moveFrom[i]) * s;
    targetAngle[i] = currentAngle[i];   // keeps updateMotion() out of the way
    writeServo(i);
  }
  return t >= 1.0f;
}

// sel is any <target> (servo, leg, joint, side, all)
void startUNSTOW(const char* sel) {
  if (UNSTOWPhase != UNSTOW_IDLE) {
    Serial.println(F("UNSTOW already running."));
    return;
  }
  Serial.println(F("UNSTOW: switching on at STOW pose (legs must be folded)."));
  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    UNSTOWSel[i] = matches(i, sel);
    if (!UNSTOWSel[i]) continue;
    currentAngle[i] = targetAngle[i] = STOWAngles[i];
    active[i] = true;
    writeServo(i);
    delay(150);  // stagger switch-on to limit current surge
  }
  UNSTOWPhase = UNSTOW_SETTLE;
  UNSTOWPhaseStart = millis();
}

void UNSTOWLegs() {
  startUNSTOW("all");
}

void updateUNSTOW() {
  if (UNSTOWPhase == UNSTOW_IDLE) return;
  unsigned long now = millis();

  switch (UNSTOWPhase) {
    case UNSTOW_SETTLE:
      if (now - UNSTOWPhaseStart < UNSTOW_SETTLE_MS) return;
      Serial.println(F("UNSTOW: all joints moving together."));
      beginMove(UNSTOW_SPEED);
      UNSTOWPhase = UNSTOW_MOVE;
      break;

    case UNSTOW_MOVE:
      if (!stepMove()) return;
      UNSTOWPhase = UNSTOW_IDLE;
      Serial.println(F("UNSTOW complete."));
      for (uint8_t i = 0; i < NUM_SERVOS; i++) if (UNSTOWSel[i]) printServo(i);
      break;
  }
}

void handleCommand(char* line) {
  char* a = strtok(line, " \t");
  char* b = strtok(NULL, " \t");
  char* c = strtok(NULL, " \t");
  if (a == NULL) return;
  if (strtok(NULL, " \t") != NULL) {
    Serial.println(F("Too many words. Type help."));
    return;
  }
  float value;

  // While UNSTOW runs, only stop, off, list and help are accepted
  bool busy = (UNSTOWPhase != UNSTOW_IDLE);
  if (busy && strcasecmp(a, "stop") != 0 && strcasecmp(a, "off") != 0 &&
      strcasecmp(a, "list") != 0 && strcasecmp(a, "help") != 0) {
    Serial.println(F("UNSTOW running. Send stop to freeze or off to release."));
    return;
  }

  if (!b && strcasecmp(a, "list") == 0) { printList(); return; }
  if (!b && strcasecmp(a, "help") == 0) { printHelp(); return; }
  if (!b && strcasecmp(a, "save") == 0) { saveTrims(); return; }

  if (!b && strcasecmp(a, "stop") == 0) {
    UNSTOWPhase = UNSTOW_IDLE;
    Serial.println(F("Stop: frozen, servos still holding. Send off to release."));
    return;
  }

  if (strcasecmp(a, "UNSTOW") == 0) {
    if (c) { Serial.println(F("Usage: UNSTOW [target]")); return; }
    if (!b) { UNSTOWLegs(); return; }                       // UNSTOW = everything
    if (!isTarget(b)) { Serial.println(F("Usage: UNSTOW [target]")); return; }
    startUNSTOW(b);                                         // UNSTOW FRONT_LEFT_coxa, etc.
    return;
  }

  if (!b && strcasecmp(a, "reset") == 0) {
    for (uint8_t i = 0; i < NUM_SERVOS; i++) {
      trimAngle[i] = 0;
      if (active[i]) writeServo(i);
    }
    Serial.println(F("Trims cleared (not yet saved)."));
    return;
  }

  if (strcasecmp(a, "speed") == 0) {
    if (!c && parseNumber(b, value) && value >= 0) {
      speedDps = value;
      Serial.print(F("Speed set to "));
      Serial.println(speedDps, 0);
    } else {
      Serial.println(F("Usage: speed <deg/s>"));
    }
    return;
  }

  if (strcasecmp(a, "off") == 0) {
    const char* sel = b ? b : "all";
    if (busy) {                      // abort: release everything
      sel = "all";
      UNSTOWPhase = UNSTOW_IDLE;
      Serial.println(F("UNSTOW aborted."));
    }
    if (c || !isTarget(sel)) { Serial.println(F("Usage: off <target>")); return; }
    for (uint8_t i = 0; i < NUM_SERVOS; i++) {
      if (matches(i, sel)) { releaseServo(i); printServo(i); }
    }
    return;
  }

  if (strcasecmp(a, "zero") == 0) {
    if (!b || c || !isTarget(b)) { Serial.println(F("Usage: zero <target>")); return; }
    for (uint8_t i = 0; i < NUM_SERVOS; i++) {
      if (!matches(i, b)) continue;
      // Use the angle actually being sent, after clamping
      float sent = constrain(currentAngle[i] + trimAngle[i], 0.0f, 180.0f);
      float newTrim = sent - 90.0f;
      if (!active[i] || currentAngle[i] != targetAngle[i]) {
        Serial.print(F("Skipped (off or moving): "));
      } else if (fabs(newTrim) > MAX_TRIM) {
        Serial.print(F("Skipped (trim too large, refit horn): "));
      } else {
        trimAngle[i] = newTrim;
        currentAngle[i] = targetAngle[i] = 90.0f;
      }
      printServo(i);
    }
    return;
  }

  if (strcasecmp(a, "trim") == 0) {
    if (!b || !isTarget(b) || !parseNumber(c, value) || fabs(value) > MAX_TRIM) {
      Serial.println(F("Usage: trim <target> <-45..45>"));
      return;
    }
    for (uint8_t i = 0; i < NUM_SERVOS; i++) {
      if (!matches(i, b)) continue;
      trimAngle[i] = value;
      if (active[i]) writeServo(i);
      printServo(i);
    }
    return;
  }

  // <target> <angle>
  if (!isTarget(a)) {
    Serial.print(F("Unknown command or servo: "));
    Serial.println(a);
    return;
  }
  bool relative = b && (b[0] == '+' || b[0] == '-');
  if (c || !parseNumber(b, value) || (!relative && value > 180)) {
    Serial.println(F("Usage: <target> <0..180 | +n | -n>"));
    return;
  }
  // Seesaw: every move drives both sides. Right = 180 - Left.
  // If a command covers both sides (all, femur), the angle is the LEFT angle.
  for (uint8_t left = 0; left < NUM_SERVOS; left++) {
    if (!isLeft(left)) continue;
    uint8_t right = partnerOf(left);
    bool leftNamed = matches(left, a);
    if (!leftNamed && !matches(right, a)) continue;

    uint8_t named = leftNamed ? left : right;
    if (relative && !active[named]) {
      Serial.print(F("Off, send an angle first: "));
      Serial.println(servoMap[named].name);
      continue;
    }
    float angle = relative ? targetAngle[named] + value : value;
    float leftAngle = constrain(leftNamed ? angle : 180.0f - angle, 0.0f, 180.0f);

    bool wasOff = !active[left] || !active[right];
    moveServo(left, leftAngle);
    moveServo(right, 180.0f - leftAngle);
    printServo(left);
    printServo(right);
    if (wasOff) delay(150);  // stagger switch-on to limit current surge
  }
}

// Collect one line without blocking the motion update
void readSerial() {
  static char buf[40];
  static uint8_t len = 0;
  static bool overflow = false;

  while (Serial.available()) {
    char ch = Serial.read();
    autoUNSTOW = false;  // any serial input means someone is driving: no auto-UNSTOW
    if (ch == '\n' || ch == '\r') {
      buf[len] = '\0';
      if (overflow) Serial.println(F("Command too long."));
      else if (len) handleCommand(buf);
      len = 0;
      overflow = false;
    } else if (len < sizeof(buf) - 1) {
      buf[len++] = ch;
    } else {
      overflow = true;
    }
  }
}

// ============================
void setup() {
  Serial.begin(115200);
  // Don't hang forever on native-USB boards with no monitor attached
  while (!Serial && millis() < 3000);

#ifdef EEPROM_NEEDS_COMMIT
  EEPROM.begin(64);
#endif
  loadTrims();

  pwm1.begin();
  pwm1.setPWMFreq(SERVO_FREQ);
  Wire.setClock(400000);   // faster I2C so all motors update well inside one 20 ms frame
  delay(10);

  // All servos start OFF for SERVO_OFF_TIMER ms after boot
  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    currentAngle[i] = targetAngle[i] = 90.0f;  // placeholder while off
    releaseServo(i);
  }

  // On native-USB boards Serial is true only while a monitor is connected
  if (Serial) {
    autoUNSTOW = false;
    Serial.println(F("Serial monitor detected. All servos are OFF until you send a command, e.g. UNSTOW"));
  } else {
    Serial.println(F("All servos are OFF. Auto-UNSTOW in 7 s unless serial input arrives."));
  }
  printHelp();
  bootTime = lastUpdate = millis();
}

void loop() {
  readSerial();
  updateMotion();
  updateUNSTOW();

  // UNSTOW automatically once the off period ends (only with no serial monitor)
  if (!UNSTOWDone && millis() - bootTime >= SERVO_OFF_TIMER) {
    UNSTOWDone = true;
    if (autoUNSTOW) UNSTOWLegs();
  }
}