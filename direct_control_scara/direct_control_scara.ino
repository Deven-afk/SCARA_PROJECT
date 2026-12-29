#include <math.h>

// CNC Shield V3 pin configuration
const int STEP_X = 2;
const int DIR_X  = 5;

const int STEP_Y = 3;
const int DIR_Y  = 6;

const int STEP_Z = 4;
const int DIR_Z  = 7;

const int ENABLE = 8;

// SCARA dimensions (mm)
const float L1 = 260.0;
const float L2 = 165.0;

// Lead screw: 4 starts x 2 mm pitch
const float Z_LEAD = 8.0;

// Motor settings
const float MOTOR_STEPS = 200.0;
const float MICROSTEPS = 1.0;

// Change these to match your actual gearing
const float GEAR_X = 25.0;
const float GEAR_Y = 10.0;

// Direction corrections: use -1 to reverse an axis
const int DIR_X_SIGN = 1;
const int DIR_Y_SIGN = 1;
const int DIR_Z_SIGN = 1;

// Current motor positions in steps
long currentX = 0;
long currentY = 0;
long currentZ = 0;

// Target joint angles
float targetAngle1 = 0;
float targetAngle2 = 0;

// =====================================
// MOVE ONE MOTOR TO AN ABSOLUTE POSITION
// =====================================

void moveMotor(int stepPin, int dirPin,
               long &currentPosition, long targetPosition,
               int directionSign) {

  long difference = targetPosition - currentPosition;

  if (difference == 0) return;

  bool direction = (difference > 0);

  if (directionSign < 0) {
    direction = !direction;
  }

  digitalWrite(dirPin, direction ? HIGH : LOW);
  delayMicroseconds(10);

  long steps = abs(difference);

  for (long i = 0; i < steps; i++) {
    digitalWrite(stepPin, HIGH);
    delayMicroseconds(800);

    digitalWrite(stepPin, LOW);
    delayMicroseconds(800);
  }

  currentPosition = targetPosition;
}
// =====================================
// INVERSE KINEMATICS
// =====================================
bool calculateIK(float x, float y) {

  float c2 = (x*x + y*y - L1*L1 - L2*L2)
             / (2.0 * L1 * L2);

  if (c2 < -1.0 || c2 > 1.0) {
    return false;
  }

  // Elbow-up solution
  float t2 = acos(c2);

  float t1 = atan2(y, x) -
             atan2(L2 * sin(t2),
                   L1 + L2 * cos(t2));

  targetAngle1 = t1 * 180.0 / PI;
  targetAngle2 = t2 * 180.0 / PI;

  return true;
}
// =====================================
// MOVE TO XYZ COORDINATES
// =====================================
void moveToXYZ(float x, float y, float z) {

  if (z < 0 || z > 300) {
    Serial.println("ERROR: Z outside 0-300 mm");
    return;
  }

  if (!calculateIK(x, y)) {
    Serial.println("ERROR: XY target unreachable");
    return;
  }

  // Convert angles into motor steps
  long targetX = lround(
    targetAngle1 / 360.0 *
    MOTOR_STEPS * MICROSTEPS * GEAR_X
  );

  long targetY = lround(
    targetAngle2 / 360.0 *
    MOTOR_STEPS * MICROSTEPS * GEAR_Y
  );

  // Z steps: 200 / 8 = 25 steps/mm
  long targetZ = lround(
    z * MOTOR_STEPS * MICROSTEPS / Z_LEAD
  );

  Serial.println("\nMoving SCARA robot...");

  Serial.print("Joint 1 angle: ");
  Serial.println(targetAngle1);

  Serial.print("Joint 2 angle: ");
  Serial.println(targetAngle2);

  // Sequential movement
  moveMotor(STEP_X, DIR_X, currentX,
            targetX, DIR_X_SIGN);

  moveMotor(STEP_Y, DIR_Y, currentY,
            targetY, DIR_Y_SIGN);

  moveMotor(STEP_Z, DIR_Z, currentZ,
            targetZ, DIR_Z_SIGN);

  Serial.println("Movement complete!");
}
// =====================================
// SETUP
// =====================================
void setup() {

  Serial.begin(115200);

  pinMode(STEP_X, OUTPUT);
  pinMode(DIR_X, OUTPUT);

  pinMode(STEP_Y, OUTPUT);
  pinMode(DIR_Y, OUTPUT);

  pinMode(STEP_Z, OUTPUT);
  pinMode(DIR_Z, OUTPUT);

  pinMode(ENABLE, OUTPUT);

  // Enable A4988 drivers (active LOW)
  digitalWrite(ENABLE, LOW);

  Serial.println("SCARA ROBOT CONTROLLER READY");
  Serial.println("Enter X Y Z in millimetres.");
  Serial.println("Example: 300 100 100");
}
// =====================================
// MAIN LOOP
// =====================================
void loop() {

  if (Serial.available()) {

    String input = Serial.readStringUntil('\n');

    float x, y, z;

    if (sscanf(input.c_str(), "%f %f %f",
               &x, &y, &z) == 3) {

      Serial.print("Target: ");
      Serial.print(x);
      Serial.print(" ");
      Serial.print(y);
      Serial.print(" ");
      Serial.println(z);

      moveToXYZ(x, y, z);

    } else {

      Serial.println("Invalid input!");
      Serial.println("Example: 300 100 100");
    }
  }
}
