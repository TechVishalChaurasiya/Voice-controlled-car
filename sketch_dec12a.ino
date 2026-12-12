/*
   Voice / Bluetooth / Obstacle robot car  (FAST + NON-BLOCKING VERSION)
   Board  : Arduino Uno + L293D motor shield (AFMotor)
   Sensor : HC-SR04 on servo (Servo 1 header = pin 10)
   Motors : M1, M2 = RIGHT side   |   M3, M4 = LEFT side

   Voice commands:  ^ = go   - = back   < = left 90   > = right 90   * = stop
   Letters F B L R S also work (Bluetooth app)
*/

#include <Servo.h>
#include <AFMotor.h>

// ---------------- Pins ----------------
#define Echo  A0            // Ultrasonic Echo
#define Trig  A1            // Ultrasonic Trigger
#define motor 10            // Servo signal pin (Servo 1 header)

// ---------------- Settings ----------------
#define Speed           255   // Forward / backward speed (0-255, 255 = max)
#define TurnSpeed       255   // Turning speed (0-255)
#define TURN_TIME_LEFT  2000  // ms for 90 degree LEFT turn   <-- TUNE THIS
#define TURN_TIME_RIGHT 2000  // ms for 90 degree RIGHT turn  <-- TUNE THIS
#define spoint          103   // Servo angle: sensor looking straight
#define LEFT_ANGLE      180   // Servo angle: sensor looking left
#define RIGHT_ANGLE     20    // Servo angle: sensor looking right
#define MAX_DIST        200   // Value used when no echo is received
#define DEBUG           true  // true = send received character back to phone

// ---------------- Variables ----------------
char value;                      // Character received from app
int distance;                    // Distance in front
int L = 0;                       // Left distance (obstacle mode)
int R = 0;                       // Right distance (obstacle mode)
bool turning = false;            // true while a 90 degree turn is running
unsigned long turnStart = 0;     // Time when the turn started
unsigned long turnDuration = 0;  // How long the current turn should run

Servo servo;
AF_DCMotor M1(1);                // Right side motor
AF_DCMotor M2(2);                // Right side motor
AF_DCMotor M3(3);                // Left side motor
AF_DCMotor M4(4);                // Left side motor

// ---------------- Setup ----------------
void setup() {
  Serial.begin(9600);            // Must match Bluetooth module baud rate
  pinMode(Trig, OUTPUT);
  pinMode(Echo, INPUT);
  servo.attach(motor);
  servo.write(spoint);           // Sensor looks straight at start
  setAllSpeed(Speed);
  Stop();                        // Car stopped at power on
}

// ---------------- Main loop ----------------
void loop() {
  // Enable ONLY ONE mode:
  //Obstacle();
  //Bluetoothcontrol();
  voicecontrol();
}

// ---------------- Voice control (no delay, instant) ----------------
void voicecontrol() {
  if (Serial.available() > 0) {          // New command arrived
    value = Serial.read();               // Read it

    // DEBUG: send every received character back to the phone app
    if (DEBUG && value != '\n' && value != '\r') {
      Serial.print("Got: ");
      Serial.println(value);
    }

    if (value == '^' || value == 'F') {              // GO
      cancelTurn();                                  // Cancel any running turn
      forward();
    } else if (value == '-' || value == 'B') {       // BACK
      cancelTurn();
      backward();
    } else if (value == '*' || value == 'S') {       // STOP
      cancelTurn();
      Stop();
    } else if (value == '<' || value == 'L') {       // LEFT 90
      startTurn(true);                               // true = left
    } else if (value == '>' || value == 'R') {       // RIGHT 90
      startTurn(false);                              // false = right
    }
    // Other characters (\n, \r) are ignored
  }

  updateTurn();                          // Ends the turn after its time (runs every loop)
}

// Start a 90 degree turn: motors AND servo move immediately
void startTurn(bool isLeft) {
  if (isLeft) {
    servo.write(LEFT_ANGLE);             // Sensor looks left at once
    left();                              // Motors turn left at once
    turnDuration = TURN_TIME_LEFT;       // Left turn time
  } else {
    servo.write(RIGHT_ANGLE);            // Sensor looks right at once
    right();                             // Motors turn right at once
    turnDuration = TURN_TIME_RIGHT;      // Right turn time
  }
  turning = true;                        // Remember a turn is running
  turnStart = millis();                  // Remember when it started
}

// Called every loop: ends the turn when time is over (no delay used)
void updateTurn() {
  if (turning && (millis() - turnStart >= turnDuration)) {
    Stop();                              // 90 degrees done, stop motors
    servo.write(spoint);                 // Sensor back to straight
    turning = false;
  }
}

// Cancel a running turn (used by go / back / stop)
void cancelTurn() {
  if (turning) {
    turning = false;
    servo.write(spoint);                 // Sensor back to straight
  }
}

// ---------------- Bluetooth control ----------------
void Bluetoothcontrol() {
  if (Serial.available() > 0) {
    value = Serial.read();
    if (value == 'F') forward();
    else if (value == 'B') backward();
    else if (value == 'L') left();
    else if (value == 'R') right();
    else if (value == 'S') Stop();
  }
}

// ---------------- Obstacle avoiding mode ----------------
void Obstacle() {
  distance = ultrasonic();
  if (distance <= 12) {                  // Obstacle close
    Stop();
    backward();
    delay(100);
    Stop();
    servo.write(LEFT_ANGLE);  delay(300);  L = ultrasonic();   // Look left
    servo.write(RIGHT_ANGLE); delay(500);  R = ultrasonic();   // Look right
    servo.write(spoint);                                       // Look straight
    if (L < R) {                         // More space on the right
      right();
      delay(TURN_TIME_RIGHT);
    } else {                             // More space on the left
      left();
      delay(TURN_TIME_LEFT);
    }
    Stop();
  } else {
    forward();                           // Path clear
  }
}

// ---------------- Ultrasonic distance ----------------
int ultrasonic() {
  digitalWrite(Trig, LOW);
  delayMicroseconds(4);
  digitalWrite(Trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(Trig, LOW);
  long t = pulseIn(Echo, HIGH, 30000);   // Give up after 30 ms
  if (t == 0) return MAX_DIST;           // No echo = free space
  return t / 29 / 2;                     // Convert to cm
}

// ---------------- Motor functions ----------------
void setAllSpeed(int s) {
  M1.setSpeed(s);
  M2.setSpeed(s);
  M3.setSpeed(s);
  M4.setSpeed(s);
}

void forward() {
  setAllSpeed(Speed);
  M1.run(FORWARD);
  M2.run(FORWARD);
  M3.run(FORWARD);
  M4.run(FORWARD);
}

void backward() {
  setAllSpeed(Speed);
  M1.run(BACKWARD);
  M2.run(BACKWARD);
  M3.run(BACKWARD);
  M4.run(BACKWARD);
}

// RIGHT turn: right side motors (M1, M2) backward, left side motors (M3, M4) forward
void right() {
  setAllSpeed(TurnSpeed);
  M1.run(BACKWARD);    // right side backward
  M2.run(BACKWARD);
  M3.run(FORWARD);     // left side forward
  M4.run(FORWARD);
}

// LEFT turn: right side motors (M1, M2) forward, left side motors (M3, M4) backward
void left() {
  setAllSpeed(TurnSpeed);
  M1.run(FORWARD);     // right side forward
  M2.run(FORWARD);
  M3.run(BACKWARD);    // left side backward
  M4.run(BACKWARD);
}

void Stop() {
  M1.run(RELEASE);
  M2.run(RELEASE);
  M3.run(RELEASE);
  M4.run(RELEASE);
}