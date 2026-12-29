
#include <math.h>
#include <stdlib.h>
#include <string.h>

// ==========================================
// CNC SHIELD V3 PIN CONFIGURATION
// ==========================================

// X = Joint 1 (Base)
const int STEP_X = 2;
const int DIR_X  = 5;

// Y = Z Axis (Vertical Lift)
const int STEP_Y = 3;
const int DIR_Y  = 6;

// Z = Joint 2 (Second Arm)
const int STEP_Z = 4;
const int DIR_Z  = 7;

const int ENABLE = 8;


// ==========================================
// SCARA DIMENSIONS
// ==========================================

const float LINK1 = 260.0;
const float LINK2 = 165.0;

const float Z_MAX = 300.0;

// Lead screw: 4 starts x 2 mm pitch
const float Z_LEAD = 8.0;


// ==========================================
// MOTOR CONFIGURATION
// ==========================================

const float MOTOR_STEPS = 200.0;
const float MICROSTEPS = 16.0;

// Gear ratios
const float GEAR_J1 = 25.0;
const float GEAR_J2 = 10.0;
const float GEAR_Z  = 1.0;  // Direct connection

// Direction correction
const int DIR_J1 = 1;
const int DIR_J2 = 1;
const int DIR_Z_SIGN = 1;

// Step pulse timing
const int STEP_DELAY = 1000;


// ==========================================
// POSITION MEMORY
// ==========================================

long currentJ1Steps = 0;
long currentJ2Steps = 0;
long currentLiftSteps = 0;


// ==========================================
// MOTOR MOVEMENT FUNCTION
// ==========================================

void moveMotor(
  int stepPin,
  int dirPin,
  long &currentPosition,
  long targetPosition,
  int directionSign
) {

  long difference = targetPosition - currentPosition;

  if (difference == 0) {
    return;
  }

  bool direction = (difference > 0);

  if (directionSign < 0) {
    direction = !direction;
  }

  digitalWrite(dirPin, direction ? HIGH : LOW);

  delayMicroseconds(10);

  long steps = labs(difference);

  for (long i = 0; i < steps; i++) {

    digitalWrite(stepPin, HIGH);
    delayMicroseconds(5);

    digitalWrite(stepPin, LOW);
    delayMicroseconds(STEP_DELAY);
  }

  currentPosition = targetPosition;
}


// ==========================================
// INVERSE KINEMATICS
// ==========================================

bool calculateIK(
  float x,
  float y,
  float &theta1,
  float &theta2
) {

  float distanceSquared = x * x + y * y;

  float cosTheta2 =
    (distanceSquared - LINK1 * LINK1 - LINK2 * LINK2)
    / (2.0 * LINK1 * LINK2);

  if (cosTheta2 < -1.0 || cosTheta2 > 1.0) {
    return false;
  }

  // Elbow-up solution
  float t2 = acos(cosTheta2);

  float t1 =
    atan2(y, x) -
    atan2(
      LINK2 * sin(t2),
      LINK1 + LINK2 * cos(t2)
    );

  theta1 = t1 * 180.0 / PI;
  theta2 = t2 * 180.0 / PI;

  return true;
}


// ==========================================
// XYZ MOVEMENT
// ==========================================

void moveToXYZ(float x, float y, float z) {

  if (z < 0 || z > Z_MAX) {
    Serial.println("ERROR: Z outside 0-300 mm");
    return;
  }

  float angle1;
  float angle2;

  if (!calculateIK(x, y, angle1, angle2)) {
    Serial.println("ERROR: XY position unreachable");
    return;
  }


  // ========================================
  // CONVERT JOINT ANGLES TO MOTOR STEPS
  // ========================================

  // Joint 1 - X driver

  long targetJ1Steps = lround(
    angle1 / 360.0 *
    MOTOR_STEPS *
    MICROSTEPS *
    GEAR_J1
  );

  // Joint 2 - Z driver

  long targetJ2Steps = lround(
    angle2 / 360.0 *
    MOTOR_STEPS *
    MICROSTEPS *
    GEAR_J2
  );

  // Vertical lift - Y driver
  // 400 steps per mm

  long targetLiftSteps = lround(
    z *
    MOTOR_STEPS *
    MICROSTEPS *
    GEAR_Z /
    Z_LEAD
  );


  // ========================================
  // DISPLAY TARGET POSITION
  // ========================================

  Serial.println();
  Serial.println("===== SCARA TARGET =====");

  Serial.print("X: ");
  Serial.println(x);

  Serial.print("Y: ");
  Serial.println(y);

  Serial.print("Z: ");
  Serial.println(z);

  Serial.println();

  Serial.print("Joint 1 angle: ");
  Serial.println(angle1);

  Serial.print("Joint 2 angle: ");
  Serial.println(angle2);

  Serial.println();

  Serial.print("Joint 1 motor steps: ");
  Serial.println(targetJ1Steps);

  Serial.print("Joint 2 motor steps: ");
  Serial.println(targetJ2Steps);

  Serial.print("Z lift motor steps: ");
  Serial.println(targetLiftSteps);


  // ========================================
  // MOTOR MOVEMENT
  // ========================================

  // 1. Joint 1 - X driver

  Serial.println();
  Serial.println("Moving Joint 1...");

  moveMotor(
    STEP_X,
    DIR_X,
    currentJ1Steps,
    targetJ1Steps,
    DIR_J1
  );


  // 2. Z lift - Y driver

  Serial.println("Moving Z axis...");

  moveMotor(
    STEP_Y,
    DIR_Y,
    currentLiftSteps,
    targetLiftSteps,
    DIR_Z_SIGN
  );


  // 3. Joint 2 - Z driver

  Serial.println("Moving Joint 2...");

  moveMotor(
    STEP_Z,
    DIR_Z,
    currentJ2Steps,
    targetJ2Steps,
    DIR_J2
  );


  Serial.println();
  Serial.println("MOVEMENT COMPLETE!");
  Serial.println("========================");
}


// ==========================================
// READ XYZ COMMAND
// ==========================================

void readCoordinates() {

  if (!Serial.available()) {
    return;
  }

  String input = Serial.readStringUntil('\n');
  input.trim();

  char buffer[64];

  input.toCharArray(buffer, sizeof(buffer));

  char *token = strtok(buffer, " ,");

  if (token == NULL) {
    Serial.println("Invalid input!");
    return;
  }

  float x = atof(token);

  token = strtok(NULL, " ,");

  if (token == NULL) {
    Serial.println("Enter X Y Z coordinates!");
    return;
  }

  float y = atof(token);

  token = strtok(NULL, " ,");

  if (token == NULL) {
    Serial.println("Enter X Y Z coordinates!");
    return;
  }

  float z = atof(token);

  if (strtok(NULL, " ,") != NULL) {
    Serial.println("Enter exactly three values!");
    return;
  }

  Serial.println("Coordinates received!");

  moveToXYZ(x, y, z);
}


// ==========================================
// SETUP
// ==========================================

void setup() {

  Serial.begin(115200);
  Serial.setTimeout(1000);

  pinMode(STEP_X, OUTPUT);
  pinMode(DIR_X, OUTPUT);

  pinMode(STEP_Y, OUTPUT);
  pinMode(DIR_Y, OUTPUT);

  pinMode(STEP_Z, OUTPUT);
  pinMode(DIR_Z, OUTPUT);

  pinMode(ENABLE, OUTPUT);

  digitalWrite(ENABLE, LOW);

  delay(1000);

  Serial.println();
  Serial.println("================================");
  Serial.println("     SCARA ROBOT CONTROLLER");
  Serial.println("================================");

  Serial.println("Motor Configuration:");
  Serial.println("X = Joint 1 (25:1)");
  Serial.println("Y = Z Lift (1:1)");
  Serial.println("Z = Joint 2 (10:1)");

  Serial.println();

  Serial.println("Z calibration:");
  Serial.println("400 steps per mm");

  Serial.println();

  Serial.println("Assumed starting position:");
  Serial.println("Joint 1 = 0 degrees");
  Serial.println("Joint 2 = 0 degrees");
  Serial.println("Z = 0 mm");

  Serial.println();

  Serial.println("Enter coordinates as:");
  Serial.println("X Y Z");

  Serial.println("Example: 300 0 10");
}


// ==========================================
// MAIN LOOP
// ==========================================

void loop() {

  readCoordinates();

}
