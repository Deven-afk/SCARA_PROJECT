
#include <Servo.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

// =================================================
// SCARA ROBOT - XYZ COORDINATE CONTROL
// Arduino UNO + CNC SHIELD V3 + A4988
// =================================================

// ---------------- MOTOR PINS ----------------

// X = Base / Joint 1
const int STEP_X = 2;
const int DIR_X  = 5;

// Y = Joint 2
const int STEP_Y = 3;
const int DIR_Y  = 6;

// Z = Vertical axis
const int STEP_Z = 4;
const int DIR_Z  = 7;

// Driver enable
const int ENABLE_PIN = 8;

// Limit switches
const int LIMIT_X = 9;
const int LIMIT_Y = 10;
const int LIMIT_Z = 11;

// Servo
const int SERVO_PIN = A5;

Servo gripper;

// ---------------- ARM DIMENSIONS ----------------

const float L1 = 260.0;
const float L2 = 165.0;

// Home position
const float HOME_X = 0.0;
const float HOME_Y = 95.0;
const float HOME_Z = 140.0;

// Home joint angles
const float HOME_JOINT1 = 90.0;
const float HOME_JOINT2 = 180.0;

// ---------------- MOTOR SETTINGS ----------------

const int MOTOR_STEPS = 200;
const int MICROSTEPS = 16;

// Gear ratios
const float BASE_GEAR_RATIO = 20.0;
const float JOINT1_GEAR_RATIO = 16.0;
const float JOINT2_GEAR_RATIO = 4.0;

// X controls the base, so uses the base ratio.
// Y controls Joint 2, so uses the Joint 2 ratio.

const float BASE_STEPS_PER_DEG =
  (MOTOR_STEPS * MICROSTEPS * BASE_GEAR_RATIO) / 360.0;

const float JOINT2_STEPS_PER_DEG =
  (MOTOR_STEPS * MICROSTEPS * JOINT2_GEAR_RATIO) / 360.0;

// Z lead screw:
// 4 starts x 2 mm pitch = 8 mm lead

const float Z_LEAD = 8.0;

const float Z_STEPS_PER_MM =
  (MOTOR_STEPS * MICROSTEPS) / Z_LEAD;

// ---------------- HOMING DIRECTIONS ----------------

const int HOME_DIR_X = LOW;
const int HOME_DIR_Y = LOW;
const int HOME_DIR_Z = HIGH;

// Movement direction corrections
// Keep these as previously configured.

const int BASE_DIR_SIGN = 1;
const int JOINT2_DIR_SIGN = 1;

// ---------------- SPEED ----------------

const int MOTOR_DELAY = 100;

// ---------------- SERVO ----------------

const int GRIPPER_OPEN = 0;
const int GRIPPER_CLOSED = 40;

// ---------------- POSITION TRACKING ----------------

float currentX = HOME_X;
float currentY = HOME_Y;
float currentZ = HOME_Z;

float currentJoint1 = HOME_JOINT1;
float currentJoint2 = HOME_JOINT2;

bool robotHomed = false;

// =================================================
// MOTOR PULSE FUNCTIONS
// =================================================

void pulseX() {
  digitalWrite(STEP_X, HIGH);
  delayMicroseconds(MOTOR_DELAY);
  digitalWrite(STEP_X, LOW);
  delayMicroseconds(MOTOR_DELAY);
}

void pulseY() {
  digitalWrite(STEP_Y, HIGH);
  delayMicroseconds(MOTOR_DELAY);
  digitalWrite(STEP_Y, LOW);
  delayMicroseconds(MOTOR_DELAY);
}

void pulseZ() {
  digitalWrite(STEP_Z, HIGH);
  delayMicroseconds(MOTOR_DELAY);
  digitalWrite(STEP_Z, LOW);
  delayMicroseconds(MOTOR_DELAY);
}

// =================================================
// LIMIT SWITCH FUNCTIONS
// NC wiring + INPUT_PULLUP
// LOW = not pressed
// HIGH = pressed
// =================================================

bool xTriggered() {
  return digitalRead(LIMIT_X) == HIGH;
}

bool yTriggered() {
  return digitalRead(LIMIT_Y) == HIGH;
}

bool zTriggered() {
  return digitalRead(LIMIT_Z) == HIGH;
}

// =================================================
// Z HOMING
// =================================================

bool homeZ() {

  Serial.println("Z HOMING STARTED");

  if (zTriggered()) {
    Serial.println("ERROR: Z switch already pressed");
    return false;
  }

  digitalWrite(DIR_Z, HOME_DIR_Z);

  while (!zTriggered()) {
    pulseZ();
  }

  Serial.println("Z HOMING COMPLETE");

  return true;
}

// =================================================
// X + Y SIMULTANEOUS HOMING
// =================================================

bool homeXY() {

  Serial.println("X + Y HOMING STARTED");

  if (xTriggered() || yTriggered()) {
    Serial.println("ERROR: X or Y switch already pressed");
    return false;
  }

  digitalWrite(DIR_X, HOME_DIR_X);
  digitalWrite(DIR_Y, HOME_DIR_Y);

  bool xDone = false;
  bool yDone = false;

  while (!xDone || !yDone) {

    if (!xDone) {
      if (xTriggered()) {
        xDone = true;
        Serial.println("JOINT 1 HOMED");
      } else {
        pulseX();
      }
    }

    if (!yDone) {
      if (yTriggered()) {
        yDone = true;
        Serial.println("JOINT 2 HOMED");
      } else {
        pulseY();
      }
    }
  }

  Serial.println("X + Y HOMING COMPLETE");

  return true;
}

// =================================================
// COMPLETE HOMING
// =================================================

void homeRobot() {

  Serial.println("\n========== HOMING STARTED ==========");

  robotHomed = false;

  // Enable drivers
  digitalWrite(ENABLE_PIN, LOW);

  // First home Z
  if (!homeZ()) {
    Serial.println("Z HOMING FAILED");
    digitalWrite(ENABLE_PIN, HIGH);
    return;
  }

  // Then home X and Y together
  if (!homeXY()) {
    Serial.println("X/Y HOMING FAILED");
    digitalWrite(ENABLE_PIN, HIGH);
    return;
  }

  // Set home coordinates
  currentX = HOME_X;
  currentY = HOME_Y;
  currentZ = HOME_Z;

  currentJoint1 = HOME_JOINT1;
  currentJoint2 = HOME_JOINT2;

  robotHomed = true;

  Serial.println("\n========== HOMING COMPLETE ==========");

  showPosition();
}

// =================================================
// INVERSE KINEMATICS
// =================================================

bool calculateIK(
  float x,
  float y,
  float &theta1,
  float &theta2
) {

  float radiusSquared = x * x + y * y;

  float cosTheta2 =
    (radiusSquared - L1 * L1 - L2 * L2) /
    (2.0 * L1 * L2);

  if (cosTheta2 < -1.0 || cosTheta2 > 1.0) {
    return false;
  }

  // Elbow branch
  float angle2 = acos(cosTheta2);

  float angle1 =
    atan2(y, x) -
    atan2(
      L2 * sin(angle2),
      L1 + L2 * cos(angle2)
    );

  theta1 = angle1 * 180.0 / PI;
  theta2 = angle2 * 180.0 / PI;

  return true;
}

// =================================================
// SIMULTANEOUS X + Y MOVEMENT
// =================================================

void moveXYSteps(long xSteps, long ySteps) {

  unsigned long countX = labs(xSteps);
  unsigned long countY = labs(ySteps);

  unsigned long totalSteps = max(countX, countY);

  if (totalSteps == 0) {
    return;
  }

  digitalWrite(
    DIR_X,
    (xSteps >= 0 ? HIGH : LOW)
  );

  digitalWrite(
    DIR_Y,
    (ySteps >= 0 ? HIGH : LOW)
  );

  unsigned long accumulatorX = 0;
  unsigned long accumulatorY = 0;

  for (unsigned long i = 0; i < totalSteps; i++) {

    accumulatorX += countX;
    accumulatorY += countY;

    if (accumulatorX >= totalSteps) {
      pulseX();
      accumulatorX -= totalSteps;
    }

    if (accumulatorY >= totalSteps) {
      pulseY();
      accumulatorY -= totalSteps;
    }
  }
}

// =================================================
// Z MOVEMENT
// Positive Z = upwards
// Negative Z = downwards
// =================================================

void moveZ(float targetZ) {

  float difference = targetZ - currentZ;

  long steps = lround(
    fabs(difference) * Z_STEPS_PER_MM
  );

  if (steps == 0) {
    return;
  }

  if (difference > 0) {
    digitalWrite(DIR_Z, HOME_DIR_Z);
  } else {
    digitalWrite(DIR_Z, !HOME_DIR_Z);
  }

  Serial.println("Z MOVING...");

  for (long i = 0; i < steps; i++) {
    pulseZ();
  }

  currentZ = targetZ;

  Serial.println("Z MOVEMENT COMPLETE");
}

// =================================================
// XYZ MOVEMENT
// =================================================

void moveToXYZ(
  float targetX,
  float targetY,
  float targetZ
) {

  if (!robotHomed) {
    Serial.println("ERROR: HOME ROBOT FIRST!");
    return;
  }

  Serial.println("\nCalculating inverse kinematics...");

  float targetJoint1;
  float targetJoint2;

  if (!calculateIK(
    targetX,
    targetY,
    targetJoint1,
    targetJoint2
  )) {

    Serial.println("ERROR: TARGET OUT OF REACH!");
    return;
  }

  Serial.println("Target reachable.");

  // Calculate angle changes
  float deltaJoint1 =
    targetJoint1 - currentJoint1;

  float deltaJoint2 =
    targetJoint2 - currentJoint2;

  // Convert angles to motor steps
  long stepsX = lround(
    deltaJoint1 *
    BASE_STEPS_PER_DEG *
    BASE_DIR_SIGN
  );

  long stepsY = lround(
    deltaJoint2 *
    JOINT2_STEPS_PER_DEG *
    JOINT2_DIR_SIGN
  );

  // 1. Move X and Y together

  Serial.println("MOVING JOINT 1 + JOINT 2...");

  moveXYSteps(stepsX, stepsY);

  currentJoint1 = targetJoint1;
  currentJoint2 = targetJoint2;

  currentX = targetX;
  currentY = targetY;

  Serial.println("JOINT MOVEMENT COMPLETE");

  // 2. Move Z after X and Y

  Serial.println("MOVING Z AXIS...");

  moveZ(targetZ);

  Serial.println("\nTARGET REACHED!");

  showPosition();
}

// =================================================
// GRIPPER
// =================================================

void openGripper() {

  gripper.write(GRIPPER_OPEN);

  Serial.println("GRIPPER OPEN - 0 DEGREES");
}

void closeGripper() {

  gripper.write(GRIPPER_CLOSED);

  Serial.println("GRIPPER CLOSED - 40 DEGREES");
}

// =================================================
// DISPLAY POSITION
// =================================================

void showPosition() {

  Serial.println("\n------ CURRENT POSITION ------");

  Serial.print("X: ");
  Serial.print(currentX);
  Serial.println(" mm");

  Serial.print("Y: ");
  Serial.print(currentY);
  Serial.println(" mm");

  Serial.print("Z: ");
  Serial.print(currentZ);
  Serial.println(" mm");

  Serial.print("Joint 1: ");
  Serial.println(currentJoint1);

  Serial.print("Joint 2: ");
  Serial.println(currentJoint2);

  Serial.println("------------------------------");
}

// =================================================
// COMMAND PROCESSING - FIXED PARSER
// =================================================

void processCommand(String command) {

  command.trim();

  if (command.equalsIgnoreCase("H")) {
    homeRobot();
    return;
  }

  if (command.equalsIgnoreCase("OPEN")) {
    openGripper();
    return;
  }

  if (command.equalsIgnoreCase("CLOSE")) {
    closeGripper();
    return;
  }

  if (command.equalsIgnoreCase("POS")) {
    showPosition();
    return;
  }

  // Convert String into character array
  char buffer[60];

  command.toCharArray(buffer, sizeof(buffer));

  // Split coordinates using spaces or commas
  char *token1 = strtok(buffer, " ,");
  char *token2 = strtok(NULL, " ,");
  char *token3 = strtok(NULL, " ,");

  char *token4 = strtok(NULL, " ,");

  // Require exactly three coordinate values
  if (
    token1 != NULL &&
    token2 != NULL &&
    token3 != NULL &&
    token4 == NULL
  ) {

    float x = atof(token1);
    float y = atof(token2);
    float z = atof(token3);

    moveToXYZ(x, y, z);

    return;
  }

  Serial.println("INVALID COMMAND");
  Serial.println("Use: H");
  Serial.println("Use: X Y Z");
  Serial.println("Use: OPEN");
  Serial.println("Use: CLOSE");
  Serial.println("Use: POS");
}

// =================================================
// SETUP
// =================================================

void setup() {

  Serial.begin(9600);

  pinMode(STEP_X, OUTPUT);
  pinMode(DIR_X, OUTPUT);

  pinMode(STEP_Y, OUTPUT);
  pinMode(DIR_Y, OUTPUT);

  pinMode(STEP_Z, OUTPUT);
  pinMode(DIR_Z, OUTPUT);

  pinMode(ENABLE_PIN, OUTPUT);

  pinMode(LIMIT_X, INPUT_PULLUP);
  pinMode(LIMIT_Y, INPUT_PULLUP);
  pinMode(LIMIT_Z, INPUT_PULLUP);

  digitalWrite(ENABLE_PIN, LOW);

  gripper.attach(SERVO_PIN);
  gripper.write(GRIPPER_OPEN);

  Serial.println("\n================================");
  Serial.println("SCARA ROBOT XYZ CONTROLLER");
  Serial.println("================================");

  Serial.println("H       = Home robot");
  Serial.println("X Y Z   = Move to coordinates");
  Serial.println("OPEN    = Open gripper");
  Serial.println("CLOSE   = Close gripper");
  Serial.println("POS     = Show position");

  Serial.println("\nSend H to begin homing.");
}

// =================================================
// MAIN LOOP
// =================================================

void loop() {

  if (Serial.available()) {

    String command = Serial.readStringUntil('\n');

    processCommand(command);
  }
}
