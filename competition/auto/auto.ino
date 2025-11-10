//Code for autonomous robot

#include <Servo.h>

struct Motor {
  int EN, IN1, IN2;
  volatile long *encoderCount; 
  int baseSpeed;
};

struct ServoArm {
  Servo s1;
  Servo s2;
  int downPos1, downPos2;
  int upPos1, upPos2;
  int stepDelay;
};

#define ENCODER_LEFT_PIN 2
#define ENCODER_RIGHT_PIN 3

volatile long left_pulse_count = 0;
volatile long right_pulse_count = 0;

Motor leftMotor  = {11, 13, 12, &left_pulse_count, 170};
Motor rightMotor = {6, 4, 5, &right_pulse_count, 170};

ServoArm arm; 

long pulseArray[2] = {0, 0};  
int pwmArray[2]  = {170, 170}; 

const int pulses_per_rev = 20;
const float wheel_diameter = 7.6; // cm
const float wheel_circumference = 3.1416 * wheel_diameter;
const float distance_per_pulse = wheel_circumference / pulses_per_rev;

const int TURN_PWM = 150;
const unsigned long TURN_DELAY_MS = 550UL;

void leftEncoderISR() { left_pulse_count++; }
void rightEncoderISR() { right_pulse_count++; }

void setupMotor(Motor *m) {
  pinMode(m->EN, OUTPUT);
  pinMode(m->IN1, OUTPUT);
  pinMode(m->IN2, OUTPUT);
  digitalWrite(m->IN1, LOW);
  digitalWrite(m->IN2, LOW);
  analogWrite(m->EN, 0);
}

void setMotor(Motor *m, int speed) {
  if (speed > 255) speed = 255;
  if (speed < -255) speed = -255;

  if (speed > 0) {
    digitalWrite(m->IN1, HIGH);
    digitalWrite(m->IN2, LOW);
  } else if (speed < 0) {
    digitalWrite(m->IN1, LOW);
    digitalWrite(m->IN2, HIGH);
  } else {
    digitalWrite(m->IN1, LOW);
    digitalWrite(m->IN2, LOW);
  }
  analogWrite(m->EN, constrain(abs(speed), 0, 255));
}

void stopMotors() {
  setMotor(&leftMotor, 0);
  setMotor(&rightMotor, 0);
}

void resetEncoders() {
  noInterrupts();
  left_pulse_count = 0;
  right_pulse_count = 0;
  interrupts();
}

void readEncoders() {
  noInterrupts();
  pulseArray[0] = *(leftMotor.encoderCount);
  pulseArray[1] = *(rightMotor.encoderCount);
  interrupts();
}

void moveForward(float target_distance_cm) {
  resetEncoders();
  Serial.print("moveForward -> target (cm): ");
  Serial.println(target_distance_cm);

  while (true) {
    readEncoders();
    float left_dist = pulseArray[0] * distance_per_pulse;
    float right_dist = pulseArray[1] * distance_per_pulse;

    if (left_dist >= target_distance_cm && right_dist >= target_distance_cm) {
      break;
    }

    float diff = left_dist - right_dist; 

    pwmArray[0] = leftMotor.baseSpeed;
    pwmArray[1] = rightMotor.baseSpeed;

    if (diff > 0.5) { pwmArray[0] -= 20; pwmArray[1] += 10; }
    else if (diff < -0.5) { pwmArray[0] += 10; pwmArray[1] -= 20; }

    pwmArray[0] = constrain(pwmArray[0], -255, 255);
    pwmArray[1] = constrain(pwmArray[1], -255, 255);

    setMotor(&leftMotor, pwmArray[0]);
    setMotor(&rightMotor, pwmArray[1]);

    Serial.print("L(cm): ");
    Serial.print(left_dist, 2);
    Serial.print(" | R(cm): ");
    Serial.println(right_dist, 2);

    delay(50);
  }
  stopMotors();
  delay(200);
}

void moveBackward(float target_distance_cm) {
  Serial.print(F("Moving backward "));
  Serial.print(target_distance_cm);
  Serial.println(F(" cm"));

  resetEncoders();

  const float kp = 20.0;

  resetEncoders();

  while (true) {
    readEncoders();
    float left_dist  = abs(pulseArray[0]) * distance_per_pulse;
    float right_dist = abs(pulseArray[1]) * distance_per_pulse;


    if (left_dist >= target_distance_cm && right_dist >= target_distance_cm) break;

    float error = left_dist - right_dist;

    int lcmd = leftMotor.baseSpeed + (int)(kp * error);
    int rcmd = rightMotor.baseSpeed - (int)(kp * error);

    lcmd = constrain(lcmd, 0, 255);
    rcmd = constrain(rcmd, 0, 255);

    setMotor(&leftMotor, -lcmd);
    setMotor(&rightMotor, -rcmd);

    delay(30);
  }

  stopMotors();
  delay(200);
}


void turnLeft() {
  Serial.println("turnLeft()");
  setMotor(&leftMotor, -TURN_PWM);
  setMotor(&rightMotor, TURN_PWM);
  delay(TURN_DELAY_MS);
  stopMotors();
  delay(200);
}

void turnRight() {
  Serial.println("turnRight()");
  setMotor(&leftMotor, TURN_PWM);
  setMotor(&rightMotor, -TURN_PWM);
  delay(TURN_DELAY_MS);
  stopMotors();
  delay(200);
}

void setupServoArm(ServoArm *a) {
  a->downPos1 = 10;
  a->downPos2 = 180;
  a->upPos1 = 170;
  a->upPos2 = 20;
  a->stepDelay = 10;

  a->s1.attach(9);
  a->s2.attach(10);

  a->s1.write(a->downPos1);
  a->s2.write(a->downPos2);
  delay(300);
}

void liftUp(ServoArm *a) {
  for (int pos = 0; pos <= 100; pos++) {
    int angle1 = map(pos, 0, 100, a->downPos1, a->upPos1);
    int angle2 = map(pos, 0, 100, a->downPos2, a->upPos2);
    a->s1.write(angle1);
    a->s2.write(angle2);
    delay(a->stepDelay);
  }
}

void liftDown(ServoArm *a) {
  for (int pos = 100; pos >= 0; pos--) {
    int angle1 = map(pos, 0, 100, a->downPos1, a->upPos1);
    int angle2 = map(pos, 0, 100, a->downPos2, a->upPos2);
    a->s1.write(angle1);
    a->s2.write(angle2);
    delay(a->stepDelay);
  }
}

void setup() {
  Serial.begin(115200);

  pinMode(ENCODER_LEFT_PIN, INPUT_PULLUP);
  pinMode(ENCODER_RIGHT_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENCODER_LEFT_PIN), leftEncoderISR, RISING);
  attachInterrupt(digitalPinToInterrupt(ENCODER_RIGHT_PIN), rightEncoderISR, RISING);

  setupMotor(&leftMotor);
  setupMotor(&rightMotor);
  setupServoArm(&arm);

  delay(3000);
}

void loop() {
  moveForward(15.0);
  turnLeft();
  moveForward(38.0);
  turnLeft();
  moveForward(22.5);
  liftUp(&arm);
  delay(2000);
  moveBackward(22.5);
  turnLeft();
  moveForward(16.0);
  turnRight();
  moveForward(16.0);
  turnLeft();
  moveForward(19.0);

  stopMotors();
  while (1); 
}