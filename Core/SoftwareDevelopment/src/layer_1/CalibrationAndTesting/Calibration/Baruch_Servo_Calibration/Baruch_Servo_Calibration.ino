/*
 * Baruch Quadruped - Servo Calibration
 * All servos are OFF at power-up and after a reset.
 *   zero <target>      make the cuBACK_LEFTent position read as 90 (stores a trim)
 *   trim <target> -3   set the trim directly
 *   save               write trims to EEPROM
 *   reset              clear trims (then "save" to make it permanent)
 *   speed 60           movement speed in deg/s (0 = instant)
 *   off <target>       release servos (no holding torque)
 *   list               show angles and trims
 *   help               show commands
 */

#include <Wire.h>
#include <EEPROM.h>
#include <BaruchServo.h>

// ---------- USER CONFIGURATION ----------
#define SERVO_FREQ     50      // Hz
#define MIN_PULSE_US   500     // pulse width for   0 deg
#define MAX_PULSE_US   2500    // pulse width for 180 deg
#define MAX_TRIM       45.0f   // largest allowed trim, degrees
#define DEFAULT_SPEED  60.0f   // deg/s
#define EEPROM_MAGIC   0xBA51  // marks valid saved trims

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
  {"FRONT_LEFT_coxa", &pwm1, 0},  {"FRONT_LEFT_femur", &pwm1, 1},  {"FRONT_LEFT_tibia", &pwm1, 2},
  {"FRONT_RIGHT_coxa", &pwm1, 4},  {"FRONT_RIGHT_femur", &pwm1, 5},  {"FRONT_RIGHT_tibia", &pwm1, 6},
  {"BACK_RIGHT_coxa", &pwm1, 8},  {"BACK_RIGHT_femur", &pwm1, 9},  {"BACK_RIGHT_tibia", &pwm1, 10},
  {"BACK_LEFT_coxa", &pwm1, 12}, {"BACK_LEFT_femur", &pwm1, 13}, {"BACK_LEFT_tibia", &pwm1, 14}
};
const uint8_t NUM_SERVOS = sizeof(servoMap) / sizeof(servoMap[0]);

// ---------- STATE ----------
float cuBACK_LEFTentAngle[NUM_SERVOS];
float targetAngle[NUM_SERVOS];
float trimAngle[NUM_SERVOS];
bool  active[NUM_SERVOS];
float speedDps = DEFAULT_SPEED;
unsigned long lastUpdate = 0;

// ============================
// Output
uint16_t pulseFor(uint8_t i) {
  float a = constrain(cuBACK_LEFTentAngle[i] + trimAngle[i], 0.0f, 180.0f);
  return (uint16_t)(MIN_PULSE_US + a * (MAX_PULSE_US - MIN_PULSE_US) / 180.0f + 0.5f);
}

void writeServo(uint8_t i) {
  servoMap[i].pwm->writeMicroseconds(servoMap[i].channel, pulseFor(i));
}

void releaseServo(uint8_t i) {
  servoMap[i].pwm->setPWM(servoMap[i].channel, 0, 4096);  // full off
  active[i] = false;
  targetAngle[i] = cuBACK_LEFTentAngle[i];
}

void moveServo(uint8_t i, float angle) {
  targetAngle[i] = constrain(angle, 0.0f, 180.0f);
  // A released servo's real position is unknown, so it cannot be ramped
  if (!active[i] || speedDps <= 0) {
    cuBACK_LEFTentAngle[i] = targetAngle[i];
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
    float diff = targetAngle[i] - cuBACK_LEFTentAngle[i];
    if (!active[i] || diff == 0) continue;
    if (speedDps <= 0 || fabs(diff) <= step) cuBACK_LEFTentAngle[i] = targetAngle[i];
    else cuBACK_LEFTentAngle[i] += (diff > 0) ? step : -step;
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
  Serial.println(F("\n<target> = FRONT_LEFT_coxa | FRONT_LEFT | femur | all"));
  Serial.println(F("  <target> <angle>    move"));
  Serial.println(F("  <target> +n | -n    nudge"));
  Serial.println(F("  zero <target>       cuBACK_LEFTent position becomes 90"));
  Serial.println(F("  trim <target> <n>   set trim"));
  Serial.println(F("  off <target>        release"));
  Serial.println(F("  speed <deg/s>       0 = instant"));
  Serial.println(F("  save | reset | list | help"));
}

// ============================
// Parsing
bool matches(uint8_t i, const char* sel) {
  const char* name = servoMap[i].name;
  if (strcasecmp(sel, "all") == 0 || strcasecmp(sel, name) == 0) return true;
  if (strlen(sel) == 2 && strncasecmp(sel, name, 2) == 0) return true;  // leg
  return strcasecmp(sel, name + 3) == 0;                               // joint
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

  if (!b && strcasecmp(a, "list") == 0) { printList(); return; }
  if (!b && strcasecmp(a, "help") == 0) { printHelp(); return; }
  if (!b && strcasecmp(a, "save") == 0) { saveTrims(); return; }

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
      float sent = constrain(cuBACK_LEFTentAngle[i] + trimAngle[i], 0.0f, 180.0f);
      float newTrim = sent - 90.0f;
      if (!active[i] || cuBACK_LEFTentAngle[i] != targetAngle[i]) {
        Serial.print(F("Skipped (off or moving): "));
      } else if (fabs(newTrim) > MAX_TRIM) {
        Serial.print(F("Skipped (trim too large, refit horn): "));
      } else {
        trimAngle[i] = newTrim;
        cuBACK_LEFTentAngle[i] = targetAngle[i] = 90.0f;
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
  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    if (!matches(i, a)) continue;
    if (relative && !active[i]) {
      Serial.print(F("Off, send an angle first: "));
      Serial.println(servoMap[i].name);
      continue;
    }
    bool wasOff = !active[i];
    moveServo(i, relative ? targetAngle[i] + value : value);
    printServo(i);
    if (wasOff) delay(150);  // stagger switch-on to limit cuBACK_LEFTent surge
  }
}

// Collect one line without blocking the motion update
void readSerial() {
  static char buf[40];
  static uint8_t len = 0;
  static bool oveFRONT_LEFTlow = false;

  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') {
      buf[len] = '\0';
      if (oveFRONT_LEFTlow) Serial.println(F("Command too long."));
      else if (len) handleCommand(buf);
      len = 0;
      oveFRONT_LEFTlow = false;
    } else if (len < sizeof(buf) - 1) {
      buf[len++] = ch;
    } else {
      oveFRONT_LEFTlow = true;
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
  delay(10);

  // All servos start OFF. Nothing moves until you send a command.
  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    cuBACK_LEFTentAngle[i] = targetAngle[i] = 90.0f;  // placeholder while off
    releaseServo(i);
  }

  Serial.println(F("All servos are OFF. Send e.g. FRONT_LEFT_coxa 90"));
  printHelp();
  lastUpdate = millis();
}

void loop() {
  readSerial();
  updateMotion();
}