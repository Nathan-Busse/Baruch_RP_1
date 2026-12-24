/*
 * 2_Baruch_Deployment_and_Articulation_Test
 *
 * Deployment 1 UNSTOW Legs and Deployment 1 Stow Legs combined in one sketch.00.......
 * All servos are OFF at power-up. With no serial monitor, the sketch runs the
 * AUTO_RUN action after 7 seconds (default: UNSTOW, hold, then STOW). With a
 * serial monitor connected, servos stay OFF until you send a command:
 *   UNSTOW [target], LOWER <degrees>, STOW [target], TEST
 *
 * Seesaw movement: the opposite side always mirrors (Right = 180 - Left).
 *
 * UNSTOWed pose (low crab stance, knees high):
 *   Set per leg and joint in the *_UNSTOW_ANGLE defines below.
 * Stowed pose (folded, maximum upward angles, base on the ground):
 *   Set per leg and joint in the *_STOW_ANGLE defines below.
 *
 * UNSTOW sequence:
 *   1) servos that are off are switched on at the STOW angles, where the legs
 *      physically are(no snap to 90 first); servos already on start from where they are
 *   2) ALL joints (coxa, femur and tibia of every selected leg) move together
 *      to the UNSTOW angles at a safe speed (UNSTOW_SPEED)
 *
 * LOWER command (optional manual ground-clearance check):
 *   LOWER <degrees> advances all femurs and tibias by the same fraction of
 *   their remaining travel toward their individual STOW angles. The largest
 *   joint change is limited to the requested degrees. This keeps each femur /
 *   tibia pair coordinated along one eased joint-space path. Coxas stay at 90°.
 *
 * Stow sequence (LOWER first is optional):
 *   1) any coxa not yet at 90 is eased there
 *   2) femur + tibia move to their configured stow angles while coxas stay at 90
 *   3) coxa moves to its stow angle (all selected coxas together)
 *
 * TEST sequence: UNSTOW, then hold for TEST_HOLD_MS. It deliberately does not
 * STOW automatically: the operator must inspect ground clearance, issue one or
 * more LOWER commands, and then issue STOW.
 *
 * SMOOTH MOTION: every move of every servo, manual or sequenced, follows a
 * minimum-jerk (quintic) curve: it starts and stops with zero speed and zero
 * acceleration. Servos in one move share one timer, so they start, run and stop
 * together. A new command given mid-move continues from the current speed, so
 * there is never a jump. stop brakes smoothly, trim changes are eased in, and
 * nothing blocks the motion update. The only unavoidable jumps are a servo
 * being switched on (its real position is unknown) and off (it just goes limp).
 */

#include <Wire.h>
#include <EEPROM.h>
#include <math.h>
#include <BaruchServo.h>

// ---------- USER CONFIGURATION ----------
#define SERVO_FREQ     50      // Hz
#define MIN_PULSE_US   500     // pulse width for   0 deg
#define MAX_PULSE_US   2500    // pulse width for 180 deg
#define MAX_TRIM       45.0f   // largest allowed trim, degrees
#define DEFAULT_SPEED  60.0f   // average deg/s of the longest travel in a manual move
#define EEPROM_MAGIC   0xBA51  // marks valid saved trims

#define SERVO_OFF_TIMER 7000   // all servos stay off after power-up for 7 seconds and when serial monitor is not being used.

// What runs by itself after SERVO_OFF_TIMER when no serial monitor is attached:
//   0 = nothing   1 = UNSTOW (robot must start folded)   2 = STOW (robot must start standing)
//   3 = TEST: UNSTOW and hold for inspection (robot must start folded)
#define AUTO_RUN          3

#define UNSTOW_SPEED      75.0f  // average deg/s of the longest travel while UNSTOWing (slow = safe, lifting the robot is a heavy load)
#define STOW_SPEED        35.0f  // average deg/s of the longest femur/tibia travel while jacking down
#define COXA_STOW_SPEED   35.0f  // average deg/s for coxa moves of STOW
#define COXA_HOLD_ANGLE   90.0f  // coxa stays here while the body jacks down
#define TEST_HOLD_MS      4000   // standing pause between UNSTOW and STOW in TEST
#define RELEASE_AFTER_STOW 1     // 1 = release servos once stowed (saves power)
#define COXA_SLEEP_MS      3000  // idle time before coxa servos are switched off, 0 = never

#define PCA_ADDR          0x40   // I2C address of the servo driver
#define I2C_CHECK_MS      1000   // how often the driver is checked
#define I2C_TIMEOUT_US    3000   // gives up on a stuck bus instead of freezing

#define MIN_MOVE_MS       150    // shortest allowed move, so tiny moves are never a snap
#define STOP_MS           300    // time the stop command takes to brake smoothly
#define TRIM_RATE         20.0f  // deg/s: how fast a trim change is eased in

// UNSTOW angles per leg and joint (not mirrored). Define each one here.

// Front left:
#define FRONT_LEFT_COXA_UNSTOW_ANGLE  90.0f
#define FRONT_LEFT_FEMUR_UNSTOW_ANGLE 140.0f
#define FRONT_LEFT_TIBIA_UNSTOW_ANGLE 15.0f

// Front right:
#define FRONT_RIGHT_COXA_UNSTOW_ANGLE 90.0f
#define FRONT_RIGHT_FEMUR_UNSTOW_ANGLE 40.0f
#define FRONT_RIGHT_TIBIA_UNSTOW_ANGLE 165.0f

// Back right:
#define BACK_RIGHT_COXA_UNSTOW_ANGLE  90.0f
#define BACK_RIGHT_FEMUR_UNSTOW_ANGLE 40.0f
#define BACK_RIGHT_TIBIA_UNSTOW_ANGLE 165.0f

// Back left:
#define BACK_LEFT_COXA_UNSTOW_ANGLE   90.0f
#define BACK_LEFT_FEMUR_UNSTOW_ANGLE  140.0f
#define BACK_LEFT_TIBIA_UNSTOW_ANGLE  15.0f

// Manual pre-stow lowering configuration.
#define LOWER_SPEED       10.0f  // slow average deg/s for each LOWER increment
#define LOWER_MAX_STEP    20.0f  // maximum degrees accepted in one LOWER command
#define COXA_TOLERANCE     3.0f  // allowed deviation from COXA_HOLD_ANGLE

// In-place turning: a crawl, one foot at a time.
// ---- TURN ANGLES: change these, per joint type (degrees) ----
#define TURN_COXA_SWING_DEG    20.0f  // coxa stroke: bigger turns more per cycle (0..25)

#define TURN_FEMUR_LIFT_DEG    8.0f  // femur of the stepping leg (0..25)
#define TURN_TIBIA_LIFT_DEG    8.0f  // tibia of the stepping leg (0..25)

#define TURN_FEMUR_LEAN_DEG    5.0f  // diagonal leg while a BACK leg steps (0..12)
#define TURN_TIBIA_LEAN_DEG    5.0f
#define TURN_FEMUR_LEAN_FRONT_DEG 5.0f  // diagonal leg while a FRONT leg steps (0..12)
#define TURN_TIBIA_LEAN_FRONT_DEG 5.0f

#define TURN_FEMUR_PITCH_DEG    3.0f  // nose-up bias while turning (0..6)
#define TURN_TIBIA_PITCH_DEG    3.0f
// Femur and tibia angles are measured from UNSTOW, positive toward STOW,
// so one number works for both the left and right legs.
// ---- WALK FORWARD ----
// Walking also uses the lift, lean and pitch angles above.
#define WALK_COXA_SWING_DEG    10.0f  // stride: bigger = longer step (0..25)
#define WALK_DIRECTION          1     // set to -1 if WALK_FORWARD goes backward
#define WALK_MAX_CYCLES        20

#define TURN_SPEED            60.0f   // deg/s of the servo with the longest travel
#define TURN_DEG_PER_CYCLE    12.0f   // body rotation per cycle: MEASURE and update
#define TURN_MAX_DEGREES      180.0f
#define TURN_DIRECTION          1     // set to -1 if TURN_RIGHT goes left

// Stow angles per leg and joint (not mirrored). Define each one here.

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
#ifndef FRONT_RIGHT_COXA_UNSTOW_ANGLE
  #error "Define FRONT_RIGHT_COXA_UNSTOW_ANGLE"
#endif
#ifndef FRONT_RIGHT_FEMUR_UNSTOW_ANGLE
  #error "Define FRONT_RIGHT_FEMUR_UNSTOW_ANGLE"
#endif
#ifndef FRONT_RIGHT_TIBIA_UNSTOW_ANGLE
  #error "Define FRONT_RIGHT_TIBIA_UNSTOW_ANGLE"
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

// Compile-time check: every servo needs a stow angle before this builds
#ifndef FRONT_LEFT_COXA_STOW_ANGLE
  #error "Define FRONT_LEFT_COXA_STOW_ANGLE"
#endif
#ifndef FRONT_LEFT_TIBIA_STOW_ANGLE
  #error "Define FRONT_LEFT_TIBIA_STOW_ANGLE"
#endif
#ifndef FRONT_LEFT_FEMUR_STOW_ANGLE
  #error "Define FRONT_LEFT_FEMUR_STOW_ANGLE"
#endif


#ifndef FRONT_RIGHT_COXA_STOW_ANGLE
  #error "Define FRONT_RIGHT_COXA_STOW_ANGLE"
#endif
#ifndef FRONT_RIGHT_TIBIA_STOW_ANGLE
  #error "Define FRONT_RIGHT_TIBIA_STOW_ANGLE"
#endif
#ifndef FRONT_RIGHT_FEMUR_STOW_ANGLE
  #error "Define FRONT_RIGHT_FEMUR_STOW_ANGLE"
#endif


#ifndef BACK_RIGHT_COXA_STOW_ANGLE
  #error "Define BACK_RIGHT_COXA_STOW_ANGLE"
#endif
#ifndef BACK_RIGHT_TIBIA_STOW_ANGLE
  #error "Define BACK_RIGHT_TIBIA_STOW_ANGLE"
#endif
#ifndef BACK_RIGHT_FEMUR_STOW_ANGLE
  #error "Define BACK_RIGHT_FEMUR_STOW_ANGLE"
#endif




#ifndef BACK_LEFT_COXA_STOW_ANGLE
  #error "Define BACK_LEFT_COXA_STOW_ANGLE"
#endif
#ifndef BACK_LEFT_TIBIA_STOW_ANGLE
  #error "Define BACK_LEFT_TIBIA_STOW_ANGLE"
#endif
#ifndef BACK_LEFT_FEMUR_STOW_ANGLE
  #error "Define BACK_LEFT_FEMUR_STOW_ANGLE"
#endif

#if defined(ESP32) || defined(ESP8266) || defined(ARDUINO_ARCH_RP2040)
  #define EEPROM_NEEDS_COMMIT
#endif
BaruchServo pwm1 = BaruchServo(PCA_ADDR);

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
float currentAngle[NUM_SERVOS];   // angle being sent now
float targetAngle[NUM_SERVOS];    // angle the servo is heading to (= currentAngle when still)
float trimAngle[NUM_SERVOS];      // wanted trim
float trimNow[NUM_SERVOS];        // trim actually applied (eases towards trimAngle)
bool  active[NUM_SERVOS];
float speedDps = DEFAULT_SPEED;
unsigned long lastUpdate = 0;
unsigned long bootTime = 0;
bool autoRun = true;          // false if a serial monitor is detected
bool autoRunDone = false;

// State of each servo's current move (a quintic curve)
bool  moving[NUM_SERVOS];
float segFrom[NUM_SERVOS];        // angle where the move started
float segVel[NUM_SERVOS];         // speed (deg/s) at the start of the move
float segTo[NUM_SERVOS];          // angle where the move ends
float segDurMs[NUM_SERVOS];       // duration of the move
unsigned long segStart[NUM_SERVOS];

// ============================
// Output
uint16_t pulseFor(uint8_t i) {
  float a = constrain(currentAngle[i] + trimNow[i], 0.0f, 180.0f);
  return (uint16_t)(MIN_PULSE_US + a * (MAX_PULSE_US - MIN_PULSE_US) / 180.0f + 0.5f);
}

void writeServo(uint8_t i) {
  servoMap[i].pwm->writeMicroseconds(servoMap[i].channel, pulseFor(i));
}

void releaseServo(uint8_t i) {
  servoMap[i].pwm->setPWM(servoMap[i].channel, 0, 4096);  // full off
  active[i] = false;
  moving[i] = false;
  targetAngle[i] = currentAngle[i];
}

// ============================
// Smooth motion engine
// Position along a minimum-jerk curve: starts at p0 with speed v0T, ends at p1
// with zero speed and zero acceleration. u runs 0..1; v0T is the start speed
// multiplied by the move duration in seconds.
float quinticPos(float p0, float v0T, float p1, float u) {
  float u2 = u * u, u3 = u2 * u, u4 = u3 * u, u5 = u4 * u;
  float h0 = 1.0f - 10.0f * u3 + 15.0f * u4 - 6.0f * u5;
  float h1 = u - 6.0f * u3 + 8.0f * u4 - 3.0f * u5;
  float h3 = 10.0f * u3 - 15.0f * u4 + 6.0f * u5;
  return p0 * h0 + v0T * h1 + p1 * h3;
}

// Slope of the same curve (degrees per unit of u)
float quinticSlope(float p0, float v0T, float p1, float u) {
  float u2 = u * u, u3 = u2 * u, u4 = u3 * u;
  float h0 = -30.0f * u2 + 60.0f * u3 - 30.0f * u4;
  float h1 = 1.0f - 18.0f * u2 + 32.0f * u3 - 15.0f * u4;
  float h3 = 30.0f * u2 - 60.0f * u3 + 30.0f * u4;
  return p0 * h0 + v0T * h1 + p1 * h3;
}

// Speed of a servo right now, deg/s (0 when it is not moving)
float currentVelocity(uint8_t i, unsigned long now) {
  if (!moving[i] || segDurMs[i] <= 0) return 0;
  float u = (now - segStart[i]) / segDurMs[i];
  if (u >= 1.0f) return 0;
  float durS = segDurMs[i] / 1000.0f;
  return quinticSlope(segFrom[i], segVel[i] * durS, segTo[i], u) / durS;
}

// Start a smooth move of one servo. It continues from the speed it has now,
// so a new command in the middle of a move never causes a jump.
void planServo(uint8_t i, float target, float durMs, unsigned long now) {
  float v = currentVelocity(i, now);
  segFrom[i] = currentAngle[i];
  segVel[i] = v;
  segTo[i] = constrain(target, 0.0f, 180.0f);
  segDurMs[i] = durMs;
  segStart[i] = now;
  moving[i] = true;
  targetAngle[i] = segTo[i];
}

// Move every servo with want[i] set to dest[i]. They all share one timer, so
// they start, run and stop together even if their travel differs; the longest
// travel sets the duration (distance / speed). speed <= 0 means instant.
void planMoves(const bool* want, const float* dest, float speed) {
  unsigned long now = millis();
  float maxDiff = 0;
  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    if (!want[i]) continue;
    float d = fabs(constrain(dest[i], 0.0f, 180.0f) - currentAngle[i]);
    if (d > maxDiff) maxDiff = d;
  }
  float durMs = (speed > 0) ? maxDiff / speed * 1000.0f : 0;
  if (speed > 0 && durMs < MIN_MOVE_MS) durMs = MIN_MOVE_MS;

  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    if (!want[i]) continue;
    float target = constrain(dest[i], 0.0f, 180.0f);
    if (fabs(target - currentAngle[i]) < 0.05f && !moving[i]) continue;  // already there
    if (speed <= 0) {                                                    // instant
      currentAngle[i] = targetAngle[i] = target;
      moving[i] = false;
      if (active[i]) writeServo(i);
    } else {
      planServo(i, target, durMs, now);
    }
  }
}

// Brake every moving servo to a smooth halt (servos keep holding)
void smoothStop() {
  unsigned long now = millis();
  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    if (!active[i] || !moving[i]) continue;
    float v = currentVelocity(i, now);
    planServo(i, currentAngle[i] + 0.5f * v * (STOP_MS / 1000.0f), STOP_MS, now);
  }
}

// Called every loop: updates all moving servos at the servo frame rate (20 ms)
// from the clock, so timing hiccups never turn into jumps.
void updateMotion() {
  unsigned long now = millis();
  if (now - lastUpdate < 20) return;
  float dt = (now - lastUpdate) / 1000.0f;
  lastUpdate = now;

  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    if (!active[i]) { trimNow[i] = trimAngle[i]; continue; }

    bool changed = false;
    if (moving[i]) {
      float u = (now - segStart[i]) / segDurMs[i];
      if (u >= 1.0f) {
        currentAngle[i] = segTo[i];
        moving[i] = false;
      } else {
        float durS = segDurMs[i] / 1000.0f;
        currentAngle[i] = constrain(quinticPos(segFrom[i], segVel[i] * durS, segTo[i], u), 0.0f, 180.0f);
      }
      changed = true;
    }
    if (trimNow[i] != trimAngle[i]) {                 // ease trim changes in
      float d = trimAngle[i] - trimNow[i];
      float st = TRIM_RATE * dt;
      if (fabs(d) <= st) trimNow[i] = trimAngle[i];
      else trimNow[i] += (d > 0) ? st : -st;
      changed = true;
    }
    if (changed) writeServo(i);
  }
}

// Wait without stopping the motion update
void waitMs(unsigned long ms) {
  unsigned long t0 = millis();
  while (millis() - t0 < ms) {
    updateMotion();
    delay(1);
  }
}

// Switch a servo on at a known angle (its real position is unknown, so this
// cannot be eased), then wait a moment to limit the current surge
void engageServo(uint8_t i, float angle) {
  currentAngle[i] = targetAngle[i] = constrain(angle, 0.0f, 180.0f);
  moving[i] = false;
  active[i] = true;
  writeServo(i);
  waitMs(150);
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
    trimNow[i] = trimAngle[i];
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
  Serial.println(F("  <target> <angle>    move smoothly (other side mirrors)"));
  Serial.println(F("  <target> +n | -n    nudge"));
  Serial.println(F("  UNSTOW              from STOW pose: all joints move together, eased, slow"));
  Serial.println(F("  UNSTOW <target>     same for one servo, leg, joint or side"));
  Serial.println(F("  LOWER <degrees>     move all 8 femur/tibia joints together toward stow; coxas stay at 90"));
  Serial.println(F("  Repeat LOWER steps only after each move finishes; inspect ground clearance"));
  Serial.println(F("  STOW                stows all legs (LOWER is optional)"));
  Serial.println(F("  STOW <target>       same guarded sequence for one servo, leg, joint or side"));
  Serial.println(F("  TEST                UNSTOW, hold, then STOW (all legs)"));
  Serial.println(F("  TURN_CALIBRATE      one right-turn cycle"));
  Serial.println(F("  TURN_RIGHT <deg>   estimated in-place right turn (1..180 deg)"));
  Serial.println(F("  TURN_LEFT <deg>    estimated in-place left turn (1..180 deg)"));
  Serial.println(F("  WALK_FORWARD [n]    walk forward n cycles (1..20)"));
  Serial.println(F("  stop                brake smoothly, servos keep holding"));
  Serial.println(F("  off <target>        release (the legs go limp)"));
  Serial.println(F("  trim <target> <n>   set trim (eased in)"));
  Serial.println(F("  speed <deg/s>       manual move speed, 0 = instant"));
  Serial.println(F("  zero <target>       current position becomes 90"));
  Serial.println(F("  i2c                 scan the I2C bus and check the servo driver"));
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

float stowAngleFor(uint8_t i) {
  return STOWAngles[i];
}

// ---------- Sequences ----------
// UNSTOW: switch on at the STOW pose -> settle -> ALL selected joints move together
//         to their UNSTOW angles
// STOW:   switch on at the UNSTOW pose (coxa 90) -> settle -> coxa eased to 90 ->
//         femur + tibia jack down together, coxa locked at 90 -> coxa to its stow
//         angle (all coxas together)
// TEST:   UNSTOW -> hold -> STOW (servos keep holding in between)
// Each servo goes to its own angle (not mirrored). Servos that are already on
// start from where they are; only servos that are off are switched on at the
// pose the legs physically have. Non-blocking: runs from loop() through
// updateSequence(), so serial commands stay responsive (only stop / off / list /
// help are accepted while a sequence runs).
enum SeqPhase : uint8_t { SEQ_IDLE, SEQ_SETTLE, SEQ_UNSTOW_MOVE, SEQ_STOW_ALIGN, SEQ_STOW_JACK, SEQ_STOW_COXA, SEQ_TEST_HOLD };
enum SeqOp : uint8_t { OP_UNSTOW, OP_STOW };

const uint8_t COXA_BIT  = 1;
const uint8_t FEMUR_BIT = 2;
const uint8_t TIBIA_BIT = 4;
const unsigned long UNSTOW_SETTLE_MS = 1000;  // time to settle at the STOW pose before moving
const unsigned long STOW_SETTLE_MS   = 1000;  // time to settle at the UNSTOW pose before jacking down

uint8_t seqPhase = SEQ_IDLE;
uint8_t seqOp = OP_UNSTOW;
bool testMode = false;
bool seqSel[NUM_SERVOS];
unsigned long seqPhaseStart = 0;
float coxaHold[NUM_SERVOS];     // COXA_HOLD_ANGLE for every servo (only coxas use it)

bool isJoint(uint8_t i, const char* joint) {
  return strcasecmp(strrchr(servoMap[i].name, '_') + 1, joint) == 0;
}

uint8_t jointBit(uint8_t i) {
  if (isJoint(i, "coxa")) return COXA_BIT;
  if (isJoint(i, "femur")) return FEMUR_BIT;
  return TIBIA_BIT;
}

// Move the selected servos of the chosen joints (bit mask) together to dest
void planJoints(uint8_t jointMask, float speed, const float* dest) {
  bool want[NUM_SERVOS];
  for (uint8_t i = 0; i < NUM_SERVOS; i++) want[i] = seqSel[i] && (jointBit(i) & jointMask);
  planMoves(want, dest, speed);
}

// True while any selected servo is still on its way
bool seqMoving() {
  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    if (seqSel[i] && moving[i]) return true;
  }
  return false;
}

// Select the servos and switch on any that are off, at the pose the legs
// physically have. sel is any <target> (servo, leg, joint, side, all).
void engage(const char* sel, uint8_t op) {
  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    seqSel[i] = matches(i, sel);
    if (!seqSel[i] || active[i]) continue;      // servos already on keep their position
    float a;
    if (op == OP_UNSTOW) a = STOWAngles[i];                                  // folded
    else a = isJoint(i, "coxa") ? COXA_HOLD_ANGLE : UNSTOWAngles[i];         // standing, coxa 90
    engageServo(i, a);
  }
  seqOp = op;
  seqPhase = SEQ_SETTLE;
  seqPhaseStart = millis();
}

bool anyServoMoving();

// The standing angle of servo i (UNSTOW is the low crab pose)
float stanceAngle(uint8_t i) {
  return UNSTOWAngles[i];
}

void startUNSTOW(const char* sel) {
  if (seqPhase != SEQ_IDLE) {
    Serial.println(F("A sequence is already running."));
    return;
  }
  Serial.println(F("UNSTOW: switching on at STOW pose (legs must be folded)."));
  engage(sel, OP_UNSTOW);
}

void UNSTOWLegs() {
  startUNSTOW("all");
}

bool anyServoMoving() {
  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    if (moving[i]) return true;
  }
  return false;
}

void startStow(const char* sel) {
  if (seqPhase != SEQ_IDLE) {
    Serial.println(F("A sequence is already running."));
    return;
  }
  if (anyServoMoving()) {
    Serial.println(F("STOW ignored: wait for every servo movement to finish before issuing STOW."));
    return;
  }
  Serial.println(F("STOW: keeping coxas at 90 while completing the stow sequence."));
  engage(sel, OP_STOW);
}

// Coordinated body lowering along one shared joint-space path.
// Each femur and tibia advances by the SAME FRACTION of its own remaining
// travel to its configured stow angle. This preserves the intended relationship
// between the two joints on each leg instead of forcing every joint to rotate
// by an identical number of degrees. All eight joints are scheduled together
// by one planMoves() call; coxas are never included in the move.
//
// stepDeg is the maximum angular change allowed for any one joint in this
// increment. The other joints move proportionally, so the whole leg set makes
// one coordinated, eased movement and approaches the final pose together.
void lowerBody(float stepDeg) {
  if (seqPhase != SEQ_IDLE) {
    Serial.println(F("LOWER rejected: a sequence is already running."));
    return;
  }
  if (anyServoMoving()) {
    Serial.println(F("LOWER rejected: wait until the current servo movement has finished."));
    return;
  }

  // Confirm that every servo is holding and each coxa is at its hold angle.
  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    if (!active[i]) {
      Serial.println(F("LOWER rejected: all servos must be active. Run UNSTOW first."));
      return;
    }
    if (isJoint(i, "coxa") &&
        fabs((currentAngle[i] + trimNow[i]) - COXA_HOLD_ANGLE) > COXA_TOLERANCE) {
      Serial.println(F("LOWER rejected: every coxa must be at 90 degrees. Align the coxas before lowering."));
      return;
    }
  }

  // Find the greatest remaining femur/tibia travel. This defines the fraction
  // of the complete lowering path to cover in this increment.
  float maxRemaining = 0.0f;
  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    if (isJoint(i, "coxa")) continue;
    float remaining = fabs(STOWAngles[i] - currentAngle[i]);
    if (remaining > maxRemaining) maxRemaining = remaining;
  }

  if (maxRemaining < 0.05f) {
    Serial.println(F("LOWER: femurs and tibias are already at their configured stow angles. Coxas remain at 90 degrees."));
    return;
  }

  // The furthest-travelling joint moves by no more than stepDeg. Every other
  // femur/tibia follows the same normalized progress toward its own endpoint.
  float progress = stepDeg / maxRemaining;
  if (progress > 1.0f) progress = 1.0f;

  bool want[NUM_SERVOS];
  float dest[NUM_SERVOS];
  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    want[i] = false;
    dest[i] = currentAngle[i];
    if (isJoint(i, "coxa")) continue;

    float remaining = STOWAngles[i] - currentAngle[i];
    if (fabs(remaining) < 0.05f) continue;
    dest[i] = currentAngle[i] + remaining * progress;
    want[i] = true;
  }

  // One shared timer and quintic profile: all eight femur/tibia joints start,
  // accelerate, decelerate and stop together. Coxas remain holding at 90°.
  planMoves(want, dest, LOWER_SPEED);
  Serial.print(F("LOWER: all femurs and tibias moving together along the coordinated lowering path; maximum joint step = "));
  Serial.print(stepDeg, 1);
  Serial.println(F(" degrees. Coxas remain at 90 degrees."));
}

void stowLegs() {
  startStow("all");
}

void startTest() {
  if (seqPhase != SEQ_IDLE) {
    Serial.println(F("A sequence is already running."));
    return;
  }
  Serial.println(F("TEST: UNSTOW and hold for inspection. Legs must be folded to start."));
  testMode = true;
  Serial.println(F("UNSTOW: switching on at STOW pose."));
  engage("all", OP_UNSTOW);
}

void finishSequence(const char* label) {
  seqPhase = SEQ_IDLE;
  testMode = false;
  Serial.print(label);
  Serial.println(F(" complete."));
  for (uint8_t i = 0; i < NUM_SERVOS; i++) if (seqSel[i]) printServo(i);
}

void updateSequence() {
  if (seqPhase == SEQ_IDLE) return;
  unsigned long now = millis();

  switch (seqPhase) {
    case SEQ_SETTLE:
      if (seqOp == OP_UNSTOW) {
        if (now - seqPhaseStart < UNSTOW_SETTLE_MS) return;
        Serial.println(F("UNSTOW: all joints moving together."));
        planJoints(COXA_BIT | FEMUR_BIT | TIBIA_BIT, UNSTOW_SPEED, UNSTOWAngles);
        seqPhase = SEQ_UNSTOW_MOVE;
      } else {
        if (now - seqPhaseStart < STOW_SETTLE_MS) return;
        planJoints(COXA_BIT, COXA_STOW_SPEED, coxaHold);   // coxa to 90 if it is not there
        seqPhase = SEQ_STOW_ALIGN;
      }
      break;

    case SEQ_UNSTOW_MOVE:
      if (seqMoving()) return;
      if (testMode) {
        Serial.println(F("UNSTOW done. Holding before stow."));
        seqPhase = SEQ_TEST_HOLD;
        seqPhaseStart = now;
      } else {
        finishSequence("UNSTOW");
      }
      break;

    case SEQ_TEST_HOLD:
      if (now - seqPhaseStart < TEST_HOLD_MS) return;
      // Do not automatically stow: ground clearance must be checked manually.
      finishSequence("TEST UNSTOW");
      Serial.println(F("Inspect ground clearance, then send STOW (LOWER <degrees> first is optional)."));
      break;

    case SEQ_STOW_ALIGN:
      if (seqMoving()) return;
      Serial.println(F("Stow: jacking down, femur + tibia in sync, coxa at 90."));
      planJoints(FEMUR_BIT | TIBIA_BIT, STOW_SPEED, STOWAngles);
      seqPhase = SEQ_STOW_JACK;
      break;

    case SEQ_STOW_JACK:
      if (seqMoving()) return;
      Serial.println(F("Stow: coxa."));
      planJoints(COXA_BIT, COXA_STOW_SPEED, STOWAngles);
      seqPhase = SEQ_STOW_COXA;
      break;

    case SEQ_STOW_COXA:
      if (seqMoving()) return;
#if RELEASE_AFTER_STOW
      for (uint8_t i = 0; i < NUM_SERVOS; i++) if (seqSel[i]) releaseServo(i);
      Serial.println(F("Servos released."));
#endif
      finishSequence(testMode ? "TEST" : "Stow");
      break;
  }
}


// ---------- In-place turning gait, defined in servo degrees ----------
// The angles are set by the TURN_*_DEG values at the top of the sketch.
// One cycle = 4 rows per leg (lean, lift, swing, plant), then level and push.
// A row starts only when the previous one has finished moving.
static_assert(TURN_COXA_SWING_DEG >= 0 && TURN_COXA_SWING_DEG <= 25, "Coxa swing: 0..25");
static_assert(TURN_FEMUR_LIFT_DEG <= 25 && TURN_TIBIA_LIFT_DEG <= 25, "Lift: max 25");
static_assert(TURN_FEMUR_LEAN_DEG >= 0 && TURN_TIBIA_LEAN_DEG >= 0 &&
              TURN_FEMUR_LEAN_FRONT_DEG >= 0 && TURN_TIBIA_LEAN_FRONT_DEG >= 0 &&
              TURN_FEMUR_LEAN_DEG <= 12 && TURN_TIBIA_LEAN_DEG <= 12 &&
              TURN_FEMUR_LEAN_FRONT_DEG <= 12 && TURN_TIBIA_LEAN_FRONT_DEG <= 12, "Lean: 0..12");
static_assert(TURN_FEMUR_LIFT_DEG >= TURN_FEMUR_LEAN_DEG && TURN_FEMUR_LIFT_DEG >= TURN_FEMUR_LEAN_FRONT_DEG &&
              TURN_TIBIA_LIFT_DEG >= TURN_TIBIA_LEAN_DEG && TURN_TIBIA_LIFT_DEG >= TURN_TIBIA_LEAN_FRONT_DEG,
              "Each joint's lift must be at least its lean");
static_assert(TURN_FEMUR_PITCH_DEG >= 0 && TURN_FEMUR_PITCH_DEG <= 6 &&
              TURN_TIBIA_PITCH_DEG >= 0 && TURN_TIBIA_PITCH_DEG <= 6, "Pitch: 0..6");

static_assert(WALK_COXA_SWING_DEG >= 0 && WALK_COXA_SWING_DEG <= 25, "Walk swing: 0..25");

// Leg numbers: 0 FL, 1 FR, 2 BR, 3 BL (servoMap order). Opposite = leg + 2.
const uint8_t turnOrder[4] = { 0, 2, 1, 3 };
const uint8_t walkOrder[4] = { 3, 0, 2, 1 };   // BL, FL, BR, FR
bool walking = false;               // false = turning
const uint8_t TURN_ROWS = 18;       // 16 stepping rows, level, push

bool turnActive = false;
bool turnStopping = false;
uint8_t turnRow = 0;                // next row to run
uint16_t turnCyclesRemaining = 0;
uint16_t turnCyclesTotal = 0;
int8_t turnDir = 1;                 // +1 right, -1 left

uint8_t gaitLeg(uint8_t step) { return walking ? walkOrder[step] : turnOrder[step]; }

// Target angle of servo i in one row of the cycle
float turnAngle(uint8_t row, uint8_t i) {
  uint8_t leg = i / 3;              // the leg this servo belongs to
  uint8_t step = row / 4;           // 0..3 while stepping, 4 = level and push
  uint8_t part = row % 4;           // 0 lean, 1 lift, 2 swing, 3 plant

  if (isJoint(i, "coxa")) {
    bool swung = false;
    if (row < 16) {
      for (uint8_t k = 0; k < 4; k++) {
        if (gaitLeg(k) == leg) swung = step > k || (step == k && part >= 2);
      }
    } else {
      swung = (row == 16);          // row 17 pushes all coxas back together
    }
    float swing = 0.0f;
    if (swung && walking) {
      // forward is a lower coxa angle on the left, a higher one on the right
      swing = (isLeft(i) ? 1 : -1) * WALK_DIRECTION * WALK_COXA_SWING_DEG;
    } else if (swung) {
      swing = turnDir * TURN_DIRECTION * TURN_COXA_SWING_DEG;
    }
    return UNSTOWAngles[i] - swing;
  }

  bool femur = isJoint(i, "femur");
  float pitch = femur ? TURN_FEMUR_PITCH_DEG : TURN_TIBIA_PITCH_DEG;
  float t = (leg < 2) ? -pitch : pitch;           // front push down, back fold
  if (row < 16) {
    uint8_t stepping = gaitLeg(step);
    if (leg == (stepping + 2) % 4) {              // diagonal leg leans
      if (stepping < 2) t += femur ? TURN_FEMUR_LEAN_FRONT_DEG : TURN_TIBIA_LEAN_FRONT_DEG;
      else              t += femur ? TURN_FEMUR_LEAN_DEG : TURN_TIBIA_LEAN_DEG;
    }
    if (leg == stepping && (part == 1 || part == 2)) {   // foot in the air
      t += femur ? TURN_FEMUR_LIFT_DEG : TURN_TIBIA_LIFT_DEG;
    }
  }
  return stanceAngle(i) + ((STOWAngles[i] >= UNSTOWAngles[i]) ? t : -t);
}

// Move to one row. feetOnly = leave the coxas out.
void turnGoTo(uint8_t row, bool feetOnly) {
  bool want[NUM_SERVOS];
  float dest[NUM_SERVOS];
  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    want[i] = !(feetOnly && isJoint(i, "coxa"));
    dest[i] = turnAngle(row, i);
  }
  planMoves(want, dest, TURN_SPEED);
}

void startTurn(uint16_t cycles, int8_t dir, bool walk) {
  if (seqPhase != SEQ_IDLE || turnActive || anyServoMoving()) {
    Serial.println(F("TURN rejected: wait until all sequences and servo moves finish."));
    return;
  }
  for (uint8_t i = 0; i < NUM_SERVOS; ++i) {
    if (!active[i]) {
      Serial.println(F("TURN rejected: all servos must be active. Run UNSTOW first."));
      return;
    }
    if (fabs(currentAngle[i] - stanceAngle(i)) > 5.0f) {
      Serial.println(F("TURN rejected: Baruch must be in the UNSTOW pose. Reposition with UNSTOW first."));
      return;
    }
  }
  turnCyclesRemaining = turnCyclesTotal = cycles;
  turnDir = dir;
  walking = walk;
  turnRow = 0;
  turnStopping = false;
  turnActive = true;
  Serial.print(walk ? F("Walking forward. Cycles: ") : F("Turning. Cycles: "));
  Serial.println(cycles);
  turnGoTo(TURN_ROWS - 1, false);   // ease into the level stance first
}

void updateTurn() {
  if (!turnActive) return;

  if (turnStopping) {               // brake, then put all feet down
    turnActive = false;
    smoothStop();
    turnGoTo(TURN_ROWS - 1, true);
    Serial.println(F("Stopped, feet down. Send UNSTOW to re-centre."));
    return;
  }
  if (anyServoMoving()) return;     // current row not reached yet

  if (turnRow == TURN_ROWS) {       // one full cycle done
    turnRow = 0;
    if (--turnCyclesRemaining == 0) {
      turnActive = false;
      float level[NUM_SERVOS];
      for (uint8_t i = 0; i < NUM_SERVOS; i++) level[i] = stanceAngle(i);
      planMoves(active, level, TURN_SPEED);
      if (walking) {
        Serial.println(F("Walk complete."));
      } else {
        Serial.print(F("Turn complete, estimated "));
        Serial.print(turnCyclesTotal * TURN_DEG_PER_CYCLE, 1);
        Serial.println(F(" deg (open loop; check the real heading)."));
      }
      return;
    }
  }
  turnGoTo(turnRow++, false);
}

// ---------- Power saving ----------
// Coxa shafts are vertical, so they carry no weight while Baruch stands still.
// Their signal is switched off when idle and restored before the next command.
bool coxaAsleep = false;
unsigned long lastBusyMs = 0;

void wakeCoxas() {
  lastBusyMs = millis();
  if (!coxaAsleep) return;
  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    if (active[i] && isJoint(i, "coxa")) writeServo(i);
  }
  coxaAsleep = false;
}

void updatePowerSave() {
  if (COXA_SLEEP_MS == 0) return;
  if (seqPhase != SEQ_IDLE || turnActive || anyServoMoving()) {
    lastBusyMs = millis();
    return;
  }
  if (coxaAsleep || millis() - lastBusyMs < COXA_SLEEP_MS) return;
  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    if (active[i] && isJoint(i, "coxa")) servoMap[i].pwm->setPWM(servoMap[i].channel, 0, 4096);
  }
  coxaAsleep = true;
}

// ---------- I2C checker ----------
bool pcaOk = false;                 // is the servo driver answering?
unsigned long lastI2cCheck = 0;
uint8_t i2cMisses = 0;

bool i2cPresent(uint8_t address) {
  Wire.beginTransmission(address);
  return Wire.endTransmission() == 0;
}

void i2cTimeoutOn() {
#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(I2C_TIMEOUT_US, true);
#endif
}

// List every device on the bus
void i2cScan() {
  Serial.println(F("I2C scan:"));
  uint8_t found = 0;
  for (uint8_t a = 1; a < 127; a++) {
    if (!i2cPresent(a)) continue;
    found++;
    Serial.print(F("  0x"));
    if (a < 16) Serial.print('0');
    Serial.print(a, HEX);
    if (a == PCA_ADDR) Serial.print(F("  servo driver (PCA9685)"));
    if (a == 0x70) Serial.print(F("  PCA9685 all-call (normal)"));
    Serial.println();
  }
  if (found == 0) Serial.println(F("  nothing found: check SDA (A4), SCL (A5), VCC and GND."));
  if (i2cPresent(PCA_ADDR)) Serial.println(F("Servo driver OK."));
  else Serial.println(F("Servo driver NOT found."));
}

// Stop everything the sketch is doing with the servos
void i2cLost() {
  pcaOk = false;
  seqPhase = SEQ_IDLE;
  testMode = false;
  turnActive = false;
  for (uint8_t i = 0; i < NUM_SERVOS; i++) releaseServo(i);
  coxaAsleep = false;
  Serial.println(F("I2C ERROR: servo driver not answering. Movement stopped. Check wiring and power."));
}

void i2cFound() {
  pwm1.begin();
  pwm1.setPWMFreq(SERVO_FREQ);
  Wire.setClock(400000);
  i2cTimeoutOn();
  for (uint8_t i = 0; i < NUM_SERVOS; i++) releaseServo(i);
  pcaOk = true;
  Serial.println(F("I2C: servo driver found. Servos are OFF. Fold the legs, then send UNSTOW."));
}

void updateI2cCheck() {
  if (millis() - lastI2cCheck < I2C_CHECK_MS) return;
  lastI2cCheck = millis();
  bool ok = i2cPresent(PCA_ADDR);
  if (ok) {
    i2cMisses = 0;
    if (!pcaOk) i2cFound();
  } else if (pcaOk && ++i2cMisses >= 3) {   // one missed reply is not a fault
    i2cLost();
  }
}

void handleCommand(char* line) {
  wakeCoxas();
  char* a = strtok(line, " \t");
  char* b = strtok(NULL, " \t");
  char* c = strtok(NULL, " \t");
  if (a == NULL) return;
  if (strtok(NULL, " \t") != NULL) {
    Serial.println(F("Too many words. Type help."));
    return;
  }
  float value;

  if (!b && strcasecmp(a, "i2c") == 0) { i2cScan(); return; }
  if (!pcaOk && strcasecmp(a, "help") != 0 && strcasecmp(a, "list") != 0) {
    Serial.println(F("Blocked: servo driver not found. Send i2c to check the bus."));
    return;
  }

  // While a sequence runs, only stop, off, list and help are accepted
  bool busy = (seqPhase != SEQ_IDLE) || turnActive;
  if (busy && strcasecmp(a, "stop") != 0 && strcasecmp(a, "off") != 0 &&
      strcasecmp(a, "list") != 0 && strcasecmp(a, "help") != 0) {
    Serial.println(F("A sequence is running. Send stop to brake or off to release."));
    return;
  }

  if (!b && strcasecmp(a, "list") == 0) { printList(); return; }
  if (!b && strcasecmp(a, "help") == 0) { printHelp(); return; }
  if (!b && strcasecmp(a, "save") == 0) { saveTrims(); return; }

  if (!b && strcasecmp(a, "stop") == 0) {
    if (turnActive) {               // updateTurn() brakes, then sets the feet down
      turnStopping = true;
      return;
    }
    seqPhase = SEQ_IDLE;
    testMode = false;
    turnActive = false;
    smoothStop();
    Serial.println(F("Stop: braking smoothly, servos keep holding. Send off to release."));
    return;
  }

  if (!b && strcasecmp(a, "TURN_CALIBRATE") == 0) {
    startTurn(1, 1, false);
    return;
  }

  bool turnRight = strcasecmp(a, "TURN_RIGHT") == 0;
  if (turnRight || strcasecmp(a, "TURN_LEFT") == 0) {
    if (!b || c || !parseNumber(b, value) || value <= 0.0f || value > TURN_MAX_DEGREES) {
      Serial.println(F("Usage: TURN_RIGHT | TURN_LEFT <1..180 degrees>"));
      return;
    }
    uint16_t cycles = (uint16_t)ceil(value / TURN_DEG_PER_CYCLE);
    startTurn(cycles, turnRight ? 1 : -1, false);
    return;
  }

  if (strcasecmp(a, "WALK_FORWARD") == 0) {
    value = 1;                       // no number = one cycle
    if (c || (b && !parseNumber(b, value)) || value < 1 || value > WALK_MAX_CYCLES) {
      Serial.println(F("Usage: WALK_FORWARD [1..20 cycles]"));
      return;
    }
    startTurn((uint16_t)value, 1, true);
    return;
  }

  if (!b && strcasecmp(a, "test") == 0) { startTest(); return; }

  if (strcasecmp(a, "UNSTOW") == 0) {
    if (c) { Serial.println(F("Usage: UNSTOW [target]")); return; }
    if (!b) { UNSTOWLegs(); return; }                       // UNSTOW = everything
    if (!isTarget(b)) { Serial.println(F("Usage: UNSTOW [target]")); return; }
    startUNSTOW(b);                                         // UNSTOW FRONT_LEFT_coxa, etc.
    return;
  }

  if (strcasecmp(a, "lower") == 0) {
    if (!b || c || !parseNumber(b, value) || value <= 0.0f || value > LOWER_MAX_STEP) {
      Serial.println(F("Usage: LOWER <degrees> (0..20, positive step toward stow)"));
      return;
    }
    lowerBody(value);
    return;
  }

  if (strcasecmp(a, "stow") == 0) {
    if (c) { Serial.println(F("Usage: stow [target]")); return; }
    if (!b) { stowLegs(); return; }                         // stow = everything
    if (!isTarget(b)) { Serial.println(F("Usage: stow [target]")); return; }
    startStow(b);                                           // stow FRONT_LEFT_coxa, etc.
    return;
  }

  if (!b && strcasecmp(a, "reset") == 0) {
    for (uint8_t i = 0; i < NUM_SERVOS; i++) trimAngle[i] = 0;   // eased in by updateMotion()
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
      seqPhase = SEQ_IDLE;
      testMode = false;
      turnActive = false;
      Serial.println(F("Sequence aborted."));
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
      float sent = constrain(currentAngle[i] + trimNow[i], 0.0f, 180.0f);
      float newTrim = sent - 90.0f;
      if (!active[i] || moving[i]) {
        Serial.print(F("Skipped (off or moving): "));
      } else if (fabs(newTrim) > MAX_TRIM) {
        Serial.print(F("Skipped (trim too large, refit horn): "));
      } else {
        trimAngle[i] = trimNow[i] = newTrim;    // the pulse sent does not change: no jump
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
      trimAngle[i] = value;                     // eased in by updateMotion()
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
  // All servos that are already on move together, smoothly, as one group.
  bool want[NUM_SERVOS];
  bool touched[NUM_SERVOS];
  float dest[NUM_SERVOS];
  for (uint8_t i = 0; i < NUM_SERVOS; i++) { want[i] = false; touched[i] = false; dest[i] = 0; }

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

    uint8_t pair[2] = { left, right };
    float ang[2] = { leftAngle, 180.0f - leftAngle };
    for (uint8_t k = 0; k < 2; k++) {
      uint8_t s = pair[k];
      touched[s] = true;
      if (!active[s]) engageServo(s, ang[k]);   // off: switch on at the angle (staggered)
      else { want[s] = true; dest[s] = ang[k]; }
    }
  }
  planMoves(want, dest, speedDps);
  for (uint8_t i = 0; i < NUM_SERVOS; i++) if (touched[i]) printServo(i);
}

// Collect one line without blocking the motion update
void readSerial() {
  static char buf[40];
  static uint8_t len = 0;
  static bool overflow = false;

  while (Serial.available()) {
    char ch = Serial.read();
    autoRun = false;  // any serial input means someone is driving: no auto-run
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
  i2cTimeoutOn();
  delay(10);
  pcaOk = i2cPresent(PCA_ADDR);
  i2cScan();

  for (uint8_t i = 0; i < NUM_SERVOS; i++) coxaHold[i] = COXA_HOLD_ANGLE;

  // All servos start OFF for SERVO_OFF_TIMER ms after boot
  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    currentAngle[i] = targetAngle[i] = 90.0f;  // placeholder while off
    moving[i] = false;
    releaseServo(i);
  }

  // On native-USB boards Serial is true only while a monitor is connected
  if (Serial) {
    autoRun = false;
    Serial.println(F("Serial monitor detected. All servos are OFF until you send a command, e.g. UNSTOW, STOW or TEST"));
  } else {
#if AUTO_RUN == 1
    Serial.println(F("All servos are OFF. Auto-UNSTOW in 7 s unless serial input arrives."));
#elif AUTO_RUN == 2
    Serial.println(F("All servos are OFF. Auto-stow in 7 s unless serial input arrives."));
#elif AUTO_RUN == 3
    Serial.println(F("All servos are OFF. Auto-TEST (UNSTOW, hold, stow) in 7 s unless serial input arrives."));
#else
    Serial.println(F("All servos are OFF. Auto-run is disabled."));
#endif
  }
  printHelp();
  bootTime = lastUpdate = millis();
}

void loop() {
  updateI2cCheck();
  readSerial();
  updateMotion();
  updateSequence();
  updateTurn();
  updatePowerSave();

  // Run AUTO_RUN once the off period ends (only with no serial monitor)
  if (!autoRunDone && millis() - bootTime >= SERVO_OFF_TIMER) {
    autoRunDone = true;
    if (autoRun && pcaOk) {
#if AUTO_RUN == 1
      UNSTOWLegs();
#elif AUTO_RUN == 2
      stowLegs();
#elif AUTO_RUN == 3
      startTest();
#endif
    }
  }
}