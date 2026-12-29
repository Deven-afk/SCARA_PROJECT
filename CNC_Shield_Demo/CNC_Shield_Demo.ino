
// CNC Shield Stepper Control Demo

const int StepX = 2;
const int DirX = 5;

const int StepY = 3;
const int DirY = 6;

const int StepZ = 4;
const int DirZ = 7;

// Speed settings (microseconds)
int speedX = 10;
int speedY = 10;
int speedZ = 200;

void setup() {
  pinMode(StepX, OUTPUT);
  pinMode(DirX, OUTPUT);

  pinMode(StepY, OUTPUT);
  pinMode(DirY, OUTPUT);

  pinMode(StepZ, OUTPUT);
  pinMode(DirZ, OUTPUT);
}

void loop() {

  digitalWrite(DirX, LOW);
  digitalWrite(DirY, LOW);
  digitalWrite(DirZ, HIGH);

  // X MOTOR
  for (int x = 0; x < 0000; x++) {
    digitalWrite(StepX, HIGH);
    delayMicroseconds(speedX);
    digitalWrite(StepX, LOW);
    delayMicroseconds(speedX);
  }

  delay(1000);

  // Y MOTOR
  for (int x = 0; x < 00000; x++) {
    digitalWrite(StepY, HIGH);
    delayMicroseconds(speedY);
    digitalWrite(StepY, LOW);
    delayMicroseconds(speedY);
  }

  delay(1000);

  // Z MOTOR
  for (int x = 0; x < 10000; x++) {
    digitalWrite(StepZ, HIGH);
    delayMicroseconds(speedZ);
    digitalWrite(StepZ, LOW);
    delayMicroseconds(speedZ);
  }

  delay(1000);
}
