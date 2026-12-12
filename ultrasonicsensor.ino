#include <LiquidCrystal.h>

// LCD Keypad Shield
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// ---------------- Ultrasonic HC-SR04 ----------------
const int TRIG_PIN = 12;
const int ECHO_PIN = 13;

// ---------------- Motor driver ----------------
const int IN1 = A4;    // Right motor 1
const int IN2 = A3;    // Right motor 2
const int IN3 = A1;    // Left motor 1
const int IN4 = A2;    // Left motor 2
const int ENA = 3;     // Right speed (PWM)
const int ENB = 11;    // Left speed (PWM)

// ---------------- Settings (tune these) ----------------
const int SPEED_FAST = 140;                 // normal speed
const int SPEED_SLOW = 100;                 // speed in the slow-down zone (keep >= 90 or motors stall)
const int TURN_SPEED = 150;

const float SLOW_CM = 40.0;                 // slow down below this distance
const float STOP_CM = 15.0;                 // stop and reroute below this distance

const unsigned long STOP_PAUSE_MS = 400;    // pause after stopping
const unsigned long BACK_MS       = 400;    // reverse time
const unsigned long TURN_MS       = 450;    // turn time to go around the obstacle (tune for ~90 deg)

const unsigned long PING_INTERVAL_MS = 60;  // time between distance readings

// ---------------- Variables ----------------
float distanceCm = 400;
int closeCount = 0;                         // consecutive close readings (filters false triggers)
unsigned long lastPing = 0;
unsigned long lastLcd = 0;

// ---------------- Distance measurement ----------------
float readDistanceCm()
{
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);                    // 10 us trigger pulse
  digitalWrite(TRIG_PIN, LOW);

  unsigned long t = pulseIn(ECHO_PIN, HIGH, 25000);   // timeout 25 ms (about 4 m)
  if (t == 0) return 400.0;                 // no echo = nothing in range

  return (0.034 * t) / 2.0;                 // Distance = (speed x time) / 2
}

// ---------------- Motor functions ----------------
void forward(int spd)
{
  analogWrite(ENA, spd);
  analogWrite(ENB, spd);
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
}

void backward(int spd)
{
  analogWrite(ENA, spd);
  analogWrite(ENB, spd);
  digitalWrite(IN1, LOW);  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, LOW);  digitalWrite(IN4, HIGH);
}

void turnRight()
{
  analogWrite(ENA, TURN_SPEED);
  analogWrite(ENB, TURN_SPEED);
  digitalWrite(IN1, LOW);  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
}

void stopCar()
{
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
}

// ---------------- LCD ----------------
void showStatus(const char *status)
{
  lcd.setCursor(0, 0);
  lcd.print("Dist: ");
  if (distanceCm >= 400.0) lcd.print("No echo ");
  else {
    lcd.print(distanceCm, 1);
    lcd.print("cm   ");
  }

  lcd.setCursor(0, 1);
  lcd.print(status);
  lcd.print("            ");
}

// ---------------- Reroute around the obstacle ----------------
void avoidObstacle()
{
  showStatus("OBSTACLE: stop");
  stopCar();
  delay(STOP_PAUSE_MS);

  showStatus("Reversing");
  backward(SPEED_SLOW);
  delay(BACK_MS);
  stopCar();
  delay(150);

  showStatus("Turning");
  turnRight();
  delay(TURN_MS);
  stopCar();
  delay(150);

  closeCount = 0;
  distanceCm = 400;
}

void setup()
{
  lcd.begin(16, 2);

  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pinMode(ENA, OUTPUT); pinMode(ENB, OUTPUT);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  stopCar();

  lcd.setCursor(0, 0);
  lcd.print("Task III ready");
  delay(1000);
  lcd.clear();
}

void loop()
{
  // Measure distance every PING_INTERVAL_MS
  if (millis() - lastPing >= PING_INTERVAL_MS) {
    lastPing = millis();
    distanceCm = readDistanceCm();

    if (distanceCm < STOP_CM) closeCount++;
    else closeCount = 0;
  }

  // Obstacle very close (2 readings in a row): stop and reroute
  if (closeCount >= 2) {
    avoidObstacle();
    return;
  }

  // Slow zone: obstacle ahead, slow down
  if (distanceCm < SLOW_CM) {
    forward(SPEED_SLOW);
    if (millis() - lastLcd >= 150) { lastLcd = millis(); showStatus("Slowing down"); }
  }
  // Clear: full speed
  else {
    forward(SPEED_FAST);
    if (millis() - lastLcd >= 150) { lastLcd = millis(); showStatus("Clear: forward"); }
  }
}