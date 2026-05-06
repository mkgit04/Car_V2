#include <IRremote.hpp>

// ================= MOTOR PINS =================
const int motorR1 = 2;
const int motorR2 = 3;

const int motorL1 = 4;
const int motorL2 = 5;

// ================= IR =================
const int IR_RECEIVE_PIN = 9;

unsigned long currentCommand = 0;

// ================= ULTRASONIC =================
const int trigPin = 10;
const int echoPin = 11;

const float SAFE_DISTANCE = 30.0;

// ================= IR CODES =================
const unsigned long CMD_FORWARD = 0xE718FF00;
const unsigned long CMD_BACKWARD = 0xAD52FF00;
const unsigned long CMD_LEFT = 0xF708FF00;
const unsigned long CMD_RIGHT = 0xA55AFF00;
const unsigned long CMD_2 = 0xB946FF00;
const unsigned long CMD_6 = 0xBC43FF00;
const unsigned long CMD_8 = 0xEA15FF00;
const unsigned long CMD_4 = 0xBB44FF00;

const unsigned long CMD_HASH = 0xF20DFF00;
const unsigned long CMD_STAR = 0xE916FF00;
const unsigned long CMD_0 = 0xE619FF00;
const unsigned long CMD_OK = 0xE31CFF00;

const int front_LED = 6;
bool front_LED_status = false;


const int back_LED = 7;
const int right_Flush_LED = 8;
const int left_Flush_LED = 12;

bool isFlushRight = false;
unsigned long lastRightFlushTime = 0;
bool rightFlushState = false;
const int rightFlushInterval = 200;


bool isFlushLeft = false;
unsigned long lastLeftFlushTime = 0;
bool leftFlushState = false;
const int leftFlushInterval = 200;

bool isDoubleFlush = false;


// =================================================
// DISTANCE FUNCTION
// =================================================
float getDistance() {

  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);

  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);

  digitalWrite(trigPin, LOW);

  // Timeout prevents lag
  long travelTime = pulseIn(echoPin, HIGH, 15000);

  // No echo received
  if (travelTime == 0) {
    return 999;
  }

  float distance = (0.034 * travelTime) / 2.0;

  return distance;
}

// =================================================
// MOTOR CONTROL
// =================================================
void stopMotion() {
  turnOffBackLight();
  digitalWrite(motorR1, LOW);
  digitalWrite(motorR2, LOW);

  digitalWrite(motorL1, LOW);
  digitalWrite(motorL2, LOW);
}

void rightForward() {
  digitalWrite(motorR1, HIGH);
  digitalWrite(motorR2, LOW);
}

void rightBackward() {
  digitalWrite(motorR1, LOW);
  digitalWrite(motorR2, HIGH);
}

void leftForward() {
  digitalWrite(motorL1, HIGH);
  digitalWrite(motorL2, LOW);
}

void leftBackward() {
  digitalWrite(motorL1, LOW);
  digitalWrite(motorL2, HIGH);
}

void moveForward() {
  rightForward();
  leftForward();
}

void moveBackward() {
  if (isDoubleFlush == false) {

    doubleFlushConfig();
  }
  turnOnBackLight();
  rightBackward();
  leftBackward();
}

void spinLeft() {
  if (isFlushLeft == false) {
    leftFlushConfig();
  }
  rightForward();
  leftBackward();
}

void spinRight() {
  if (isFlushRight == false) {

    rightFlushConfig();
  }

  rightBackward();
  leftForward();
}

void turnOnBackLight() {
  digitalWrite(back_LED, HIGH);
}
void turnOffBackLight() {
  digitalWrite(back_LED, LOW);
}

void flushRight() {
  if (millis() - lastRightFlushTime >= rightFlushInterval) {
    lastRightFlushTime = millis();

    rightFlushState = !rightFlushState;
    digitalWrite(right_Flush_LED, rightFlushState ? HIGH : LOW);
  }
}
void stopFlushRight() {
  digitalWrite(right_Flush_LED, LOW);
}
void flushLeft() {
  if (millis() - lastLeftFlushTime >= leftFlushInterval) {
    lastLeftFlushTime = millis();

    leftFlushState = !leftFlushState;
    digitalWrite(left_Flush_LED, leftFlushState ? HIGH : LOW);
  }
}

void leftFlushConfig() {
  isFlushLeft = isDoubleFlush ? true : !isFlushLeft;
  isDoubleFlush = false;
  isFlushRight = false;
}

void rightFlushConfig() {
  isFlushRight = isDoubleFlush ? true : !isFlushRight;
  isDoubleFlush = false;
  isFlushLeft = false;
}

void doubleFlushConfig() {
  lastRightFlushTime = false;
  lastLeftFlushTime = false;
  rightFlushState = false;
  leftFlushState = false;
  isDoubleFlush = !isDoubleFlush;
  isFlushLeft = isDoubleFlush;
  isFlushRight = isDoubleFlush;
}
void stopFlushLeft() {
  digitalWrite(left_Flush_LED, LOW);
}

// =================================================
// SETUP
// =================================================
void setup() {

  pinMode(motorR1, OUTPUT);
  pinMode(motorR2, OUTPUT);

  pinMode(motorL1, OUTPUT);
  pinMode(motorL2, OUTPUT);

  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);


  pinMode(back_LED, OUTPUT);
  turnOffBackLight();

  pinMode(right_Flush_LED, OUTPUT);
  stopFlushRight();
  pinMode(left_Flush_LED, OUTPUT);
  stopFlushLeft();

  pinMode(front_LED, OUTPUT);
  digitalWrite(front_LED, LOW);

  Serial.begin(9600);

  IrReceiver.begin(IR_RECEIVE_PIN, ENABLE_LED_FEEDBACK);

  stopMotion();

  Serial.println("Robot Ready");
}

// =================================================
// LOOP
// =================================================
void loop() {
  digitalWrite(front_LED, front_LED_status ? HIGH : LOW);

  if (isFlushRight) {
    flushRight();
  } else {
    stopFlushRight();
  }
  if (isFlushLeft) {
    flushLeft();
  } else {
    stopFlushLeft();
  }
  float distance = getDistance();
  // Serial.print("Distance: ");
  // Serial.println(distance);

  static unsigned long momentaryCommand = 0;
  static unsigned long lastRepeatTime = 0;

  if (IrReceiver.decode()) {
    unsigned long read = IrReceiver.decodedIRData.decodedRawData;
    Serial.println(read, HEX);
    // Handle repeat (button held)
    if (IrReceiver.decodedIRData.flags & IRDATA_FLAGS_IS_REPEAT) {
      read = momentaryCommand;  // keep acting on held command
      lastRepeatTime = millis();
    } else {
      // New press
      lastRepeatTime = millis();

      // Continuous commands (toggle/lock)
      if (read == CMD_2 || read == CMD_4 || read == CMD_6 || read == CMD_8) {
        currentCommand = read;
        momentaryCommand = 0;  // cancel momentary if any
      }

      // Momentary commands (only while held)
      else if (read == CMD_FORWARD || read == CMD_BACKWARD || read == CMD_LEFT || read == CMD_RIGHT) {

        currentCommand = 0;
        momentaryCommand = read;
      } else if (read == CMD_HASH) {

        rightFlushConfig();

      } else if (read == CMD_STAR) {

        leftFlushConfig();

      } else if (read == CMD_0) {

        doubleFlushConfig();

      } else if (read == CMD_OK) {
        front_LED_status = !front_LED_status;

      }

      else {
        currentCommand = 0;
        momentaryCommand = 0;
      }
    }
  }

  // Stop momentary action if no repeat recently (button released)
  if (momentaryCommand != 0 && (millis() - lastRepeatTime > 120)) {
    momentaryCommand = 0;
  }

  // Decide what to do: momentary overrides continuous
  unsigned long active = (momentaryCommand != 0) ? momentaryCommand : currentCommand;

  // Execute action
  if (active == CMD_2 || active == CMD_FORWARD) {
    if (distance > SAFE_DISTANCE) moveForward();
    else stopMotion();
  } else if (active == CMD_8 || active == CMD_BACKWARD) {
    moveBackward();
  } else if (active == CMD_4 || active == CMD_LEFT) {
    spinLeft();
  } else if (active == CMD_6 || active == CMD_RIGHT) {
    spinRight();
  } else {
    stopMotion();
  }

  // Safety stop while moving forward
  if (distance <= SAFE_DISTANCE && (active == CMD_FORWARD || active == CMD_2)) {
    stopMotion();
  }
  IrReceiver.resume();
}