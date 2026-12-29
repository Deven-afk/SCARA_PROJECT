
// CNC Shield - Simultaneous Stepper Motor Control

const int StepX = 2;
const int DirX  = 5;

const int StepY = 3;
const int DirY  = 6;

const int StepZ = 4;
const int DirZ  = 7;

// Number of steps for each motor
const long stepsX = 10000;
const long stepsY = 20000;
const long stepsZ = 5000;

// Speed settings (microseconds)
int speedX = 500;
int speedY = 500;
int speedZ = 500;

void setup() {

  pinMode(StepX, OUTPUT);
  pinMode(DirX, OUTPUT);

  pinMode(StepY, OUTPUT);
  pinMode(DirY, OUTPUT);

  pinMode(StepZ, OUTPUT);
  pinMode(DirZ, OUTPUT);

  // Set directions
  digitalWrite(DirX, HIGH);
  digitalWrite(DirY, LOW);
  digitalWrite(DirZ, HIGH);
}

void loop() {

  long maxSteps = max(stepsX, max(stepsY, stepsZ));

  long countX = 0;
  long countY = 0;
  long countZ = 0;

  for (long i = 0; i < maxSteps; i++) {

    bool moveX = (i < stepsX);
    bool moveY = (i < stepsY);
    bool moveZ = (i < stepsZ);

    // Generate step pulses simultaneously
    if (moveX) digitalWrite(StepX, HIGH);
    if (moveY) digitalWrite(StepY, HIGH);
    if (moveZ) digitalWrite(StepZ, HIGH);

    delayMicroseconds(500);

    if (moveX) digitalWrite(StepX, LOW);
    if (moveY) digitalWrite(StepY, LOW);
    if (moveZ) digitalWrite(StepZ, LOW);

    delayMicroseconds(500);
  }

  delay(1000);
}
