/*
  Smart 4WD Robot Car - Autonomous Obstacle Avoidance + Bluetooth Control

  Board      : Arduino Uno
  Motors     : 4 DC gear motors (two per side) driven by one L298N module
  Sensor     : HC-SR04 ultrasonic sensor mounted on an SG90 servo
  Bluetooth  : HC-05 (9600 baud), controlled from an Android app (MIT App Inventor)
  Indicators : green LED, red LED, active buzzer

  Phone -> Car (one character per command)
    F B L R S : forward / backward / spin left / spin right / stop
    G I       : forward-left / forward-right   (curve)
    H J       : backward-left / backward-right (curve)
    A         : Auto mode (obstacle avoidance)
    M         : Manual mode (app button or serial terminal)
    0-9 , q   : speed (q = maximum). Levels 8, 9 and q are all limited to MAX_PWM.
    .         : keep-alive sent by the app while a button is held (ignored)

  Hold-to-move (Manual mode only): the app keeps sending the command while the
  finger is down. If no move command arrives for CMD_TIMEOUT ms, the car stops
  by itself. Auto mode does not need any command to keep running.

  Car -> Phone (only if SEND_TELEMETRY = true)
    *D<cm>*   : distance in cm (every SEND_EVERY ms)
    *T<text>* : current mode (AUTO / MANUAL)
*/

#include <SoftwareSerial.h>
#include <Servo.h>

// ---------------- Pins ----------------
const byte BT_RX     = 2;   // Arduino RX <- HC-05 TXD
const byte BT_TX     = 3;   // Arduino TX -> HC-05 RXD (through a 1K / 2K voltage divider, 5 V -> 3.3 V)
const byte BUZZER    = 4;   // active buzzer (+)
// L298N channel A = ENA/IN1/IN2 (terminals OUT1/OUT2). On this car it drives the physically RIGHT side.
// L298N channel B = ENB/IN3/IN4 (terminals OUT3/OUT4). On this car it drives the physically LEFT side.
const byte ENA       = 5;   // channel A speed (PWM) - right side
const byte ENB       = 6;   // channel B speed (PWM) - left side
const byte IN1       = 7;   // channel A direction - right side
const byte IN2       = 8;   // channel A direction - right side
const byte SERVO_PIN = 9;   // servo signal. The Servo library uses Timer1, which disables analogWrite() on pins 9 and 10
const byte IN3       = 11;  // channel B direction - left side
const byte IN4       = 12;  // channel B direction - left side
const byte TRIG      = A0;  // HC-SR04 Trig (output)
const byte ECHO      = A1;  // HC-SR04 Echo (input)
const byte LED_GREEN = A2;  // green LED (through a 220 ohm resistor)
const byte LED_RED   = A3;  // red LED (through a 220 ohm resistor)

// ---------------- Settings (calibrate on the real car) ----------------
const bool  SEND_TELEMETRY = false; // true = send distance/mode to the phone. Off because the app does not show them and
                                    // SoftwareSerial cannot send and receive at the same time (incoming bytes can be lost)
const float TURN_RATIO   = 0.40;  // curves: the inner side runs at this fraction of the speed
const int OBSTACLE_CM    = 25;    // Auto: avoid an obstacle at or below this distance. Also the warning
                                  // (red LED + buzzer) threshold in Manual mode
const int MANUAL_STOP_CM = 12;    // Manual: forward motion (F, G, I) is blocked below this distance
const int MAX_PWM        = 230;   // upper PWM limit. Protects the gear motors (assumed 3-6 V):
                                  // battery ~8.4 V minus ~2 V drop in the L298N is still above 6 V at 255
const int AUTO_SPEED     = 170;   // Auto: driving speed (PWM 0..255)
const int TURN_SPEED     = 210;   // Auto: speed while spinning (spinning in place needs more torque)
const int BACK_MS        = 300;   // Auto: reverse time after detecting an obstacle
const int TURN_MS        = 350;   // Auto: spin time for roughly 90 degrees (depends on floor and battery, calibrate)
const int UTURN_MS       = 700;   // Auto: spin time for roughly 180 degrees (calibrate)
const int SERVO_CENTER   = 90;    // servo angle: looking straight ahead
const int SERVO_RIGHT    = 20;    // servo angle used to look right (swap with SERVO_LEFT if the servo is mounted reversed)
const int SERVO_LEFT     = 160;   // servo angle used to look left
const unsigned long PING_EVERY  = 60;    // ms between ultrasonic measurements
const unsigned long SEND_EVERY  = 100;   // ms between distance messages (only if SEND_TELEMETRY)
const unsigned long CMD_TIMEOUT = 200;   // Manual: ms without a move command before the car stops (calibrate)

SoftwareSerial bt(BT_RX, BT_TX);
Servo scanner;

bool autoMode   = false;
char motion     = 'S';   // current manual move command (reset to 'S' by the hold-to-move timeout)
int  speedPwm   = 180;   // Manual: speed, set by the commands 0-9 and q
int  distanceCm = 400;   // last measured distance (400 = nothing within range)
unsigned long lastPing = 0, lastSend = 0;
unsigned long lastMoveCmd = 0;   // time (ms) when the last move command was received

// ================= Motors =================
// 'left' is L298N channel A and 'right' is channel B. Because channel A drives the physically
// RIGHT side of this car (see the pin map), 'left' here means the physical right side.
// Values go from -255 (full reverse) to 255 (full forward) and are limited to +/-MAX_PWM.
void setMotors(int left, int right) {
  left  = constrain(left,  -MAX_PWM, MAX_PWM);
  right = constrain(right, -MAX_PWM, MAX_PWM);
  digitalWrite(IN1, left > 0);
  digitalWrite(IN2, left < 0);
  digitalWrite(IN3, right > 0);
  digitalWrite(IN4, right < 0);
  analogWrite(ENA, abs(left));
  analogWrite(ENB, abs(right));
}

// Converts a command letter into motor speeds. The two arguments of setMotors() are
// (channel A = physical right side, channel B = physical left side).
void drive(char dir, int pwm) {
  int slow = (int)(pwm * TURN_RATIO);   // speed of the inner side in a curve
  switch (dir) {
    case 'F': setMotors(pwm, pwm);     break;  // forward
    case 'B': setMotors(-pwm, -pwm);   break;  // backward
    // 'L' = right side forward, left side backward -> the car spins left in place
    case 'L': setMotors(pwm, -pwm);    break;  // spin left in place
    case 'R': setMotors(-pwm, pwm);    break;  // spin right in place
    case 'G': setMotors(pwm, slow);    break;  // forward-left curve  (left side slower)
    case 'I': setMotors(slow, pwm);    break;  // forward-right curve (right side slower)
    case 'H': setMotors(-pwm, -slow);  break;  // backward-left curve (left side slower)
    case 'J': setMotors(-slow, -pwm);  break;  // backward-right curve (right side slower)
    default:  setMotors(0, 0);         break;  // any other letter (including 'S') = stop
  }
}

void stopCar() { setMotors(0, 0); }

// ================= Sensor =================
// Returns the distance in cm.
int readDistance() {
  digitalWrite(TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG, HIGH);                          // 10 microsecond trigger pulse
  delayMicroseconds(10);
  digitalWrite(TRIG, LOW);
  unsigned long us = pulseIn(ECHO, HIGH, 25000UL);  // echo time in microseconds; waits at most 25 ms (about 4.3 m)
  if (us == 0) return 400;                           // no echo within the timeout: nothing in range, treated as far
  return us / 58;                                    // round-trip time in microseconds / 58 = distance in cm
}

// Non-blocking: measures every PING_EVERY ms and optionally reports the distance to the phone.
void updateDistance() {
  unsigned long now = millis();
  if (now - lastPing >= PING_EVERY) {
    lastPing = now;
    distanceCm = readDistance();
  }
  if (SEND_TELEMETRY && now - lastSend >= SEND_EVERY) {
    lastSend = now;
    bt.print("*D");
    bt.print(distanceCm);
    bt.print("*");
  }
}

// ================= Alerts =================
void setWarning(bool on) {          // red LED = warning, green LED = normal (only one is on at a time)
  digitalWrite(LED_RED, on);
  digitalWrite(LED_GREEN, !on);
}

// Parking-sensor style: below OBSTACLE_CM the buzzer toggles on/off, and the closer the obstacle
// the shorter the toggle interval (400 ms at 25 cm down to 80 ms at 5 cm or less).
unsigned long lastBeep = 0;
bool buzzerOn = false;

void updateBuzzer() {
  if (distanceCm >= OBSTACLE_CM) {
    buzzerOn = false;
    digitalWrite(BUZZER, LOW);
    return;
  }
  int d = constrain(distanceCm, 5, OBSTACLE_CM);
  unsigned long interval = map(d, 5, OBSTACLE_CM, 80, 400);  // ms
  if (millis() - lastBeep >= interval) {
    lastBeep = millis();
    buzzerOn = !buzzerOn;
    digitalWrite(BUZZER, buzzerOn);
  }
}

void sendText(const char* text) {
  if (!SEND_TELEMETRY) return;
  bt.print("*T");
  bt.print(text);
  bt.print("*");
}

// ================= Bluetooth =================
// Leaves Auto mode: stops the car, centers the servo and silences the alerts.
void leaveAuto() {
  if (!autoMode) return;
  autoMode = false;
  stopCar();
  scanner.write(SERVO_CENTER);
  digitalWrite(BUZZER, LOW);
  setWarning(false);
  sendText("MANUAL");
}

void handleCommand(char c) {
  // Speed: 0-9 maps to PWM 90..255 and q = 255. setMotors() limits the result to MAX_PWM,
  // so levels 8, 9 and q all end up at MAX_PWM.
  if (c >= '0' && c <= '9') { speedPwm = map(c - '0', 0, 9, 90, 255); return; }
  if (c == 'q')             { speedPwm = 255; return; }

  switch (c) {
    case 'A':
      if (!autoMode) {
        autoMode = true;
        motion = 'S';
        scanner.write(SERVO_CENTER);
        sendText("AUTO");
      }
      break;
    case 'M':
      leaveAuto();
      motion = 'S';
      break;
    case 'F': case 'B': case 'L': case 'R': case 'S':
    case 'G': case 'H': case 'I': case 'J':
      leaveAuto();              // any move command cancels Auto mode (safety)
      motion = c;
      lastMoveCmd = millis();   // refresh the hold-to-move timer
      break;
  }
}

void readBluetooth() {
  while (bt.available()) {
    char c = bt.read();
    if (c == '\n' || c == '\r' || c == ' ' || c == '.') continue;  // ignore whitespace and the app keep-alive '.'
    Serial.print("CMD: ");      // debug output on the USB serial monitor
    Serial.println(c);
    handleCommand(c);
  }
}

// Waits for 'ms' milliseconds while still listening to the phone.
// Returns false if the user left Auto mode during the wait.
bool waitMs(unsigned long ms) {
  unsigned long start = millis();
  while (millis() - start < ms) {
    readBluetooth();
    if (!autoMode) return false;
  }
  return true;
}

// ================= Modes =================
void runManual() {
  // Hold-to-move: no move command for CMD_TIMEOUT ms -> stop
  if (motion != 'S' && millis() - lastMoveCmd > CMD_TIMEOUT) motion = 'S';

  updateDistance();
  // Safety stop: only forward motion (F and the forward curves G, I) is blocked; backward is not protected
  bool goingForward = (motion == 'F' || motion == 'G' || motion == 'I');
  bool blocked = (goingForward && distanceCm < MANUAL_STOP_CM);
  if (blocked) stopCar();
  else         drive(motion, speedPwm);
  updateBuzzer();                           // beeps below OBSTACLE_CM
  setWarning(distanceCm < OBSTACLE_CM);     // red LED below OBSTACLE_CM, green otherwise
}

void runAuto() {
  updateDistance();

  if (distanceCm > OBSTACLE_CM) {          // path is clear: keep driving forward
    drive('F', AUTO_SPEED);
    setWarning(false);
    digitalWrite(BUZZER, LOW);
    return;
  }

  // ---- Obstacle ahead (distance <= OBSTACLE_CM) ----
  stopCar();
  setWarning(true);
  digitalWrite(BUZZER, HIGH);                // two short beeps
  if (!waitMs(100)) return;
  digitalWrite(BUZZER, LOW);
  if (!waitMs(80)) return;
  digitalWrite(BUZZER, HIGH);
  if (!waitMs(100)) return;
  digitalWrite(BUZZER, LOW);

  drive('B', AUTO_SPEED);                  // back off a little
  if (!waitMs(BACK_MS)) return;
  stopCar();
  digitalWrite(BUZZER, LOW);

  scanner.write(SERVO_RIGHT);              // turn the sensor to the right, wait for the servo, then measure
  if (!waitMs(450)) return;
  int right = readDistance();

  scanner.write(SERVO_LEFT);               // turn the sensor to the left, wait for the servo, then measure
  if (!waitMs(600)) return;
  int left = readDistance();

  scanner.write(SERVO_CENTER);             // look straight ahead again
  if (!waitMs(350)) return;

  Serial.print("Right: "); Serial.print(right);
  Serial.print("  Left: "); Serial.println(left);

  if (right < OBSTACLE_CM && left < OBSTACLE_CM) {   // both sides blocked (dead end): turn around
    drive('R', TURN_SPEED);
    if (!waitMs(UTURN_MS)) return;
  } else if (right >= left) {              // more free space on the right (or equal): turn right
    drive('R', TURN_SPEED);
    if (!waitMs(TURN_MS)) return;
  } else {                                 // more free space on the left: turn left
    drive('L', TURN_SPEED);
    if (!waitMs(TURN_MS)) return;
  }

  stopCar();
  setWarning(false);
  distanceCm = readDistance();             // fresh reading facing forward
}

// ================= Setup / Loop =================
void setup() {
  pinMode(ENA, OUTPUT);  pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT);  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);  pinMode(IN4, OUTPUT);
  pinMode(TRIG, OUTPUT); pinMode(ECHO, INPUT);
  pinMode(LED_GREEN, OUTPUT);
  pinMode(LED_RED, OUTPUT);
  pinMode(BUZZER, OUTPUT);

  Serial.begin(9600);      // USB serial monitor (debug)
  bt.begin(9600);          // HC-05 data mode baud rate

  scanner.attach(SERVO_PIN);
  scanner.write(SERVO_CENTER);
  stopCar();
  setWarning(false);       // green LED on

  digitalWrite(BUZZER, HIGH);  // startup beep
  delay(120);
  digitalWrite(BUZZER, LOW);

  sendText("MANUAL");
  Serial.println("Robot ready");
}

void loop() {
  readBluetooth();
  if (autoMode) runAuto();
  else          runManual();
}

