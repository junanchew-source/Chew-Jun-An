#include <LiquidCrystal.h>
#include <Wire.h>

// LCD Keypad Shield pin configuration
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// Line sensors:
// The sketch reads what each sensor shows on white paper at start-up (setup),
// so it works whichever way round the sensors switch.
int leftsensor = 13;
int rightsensor = 1;   // D1 = Serial TX: do NOT use Serial.print, unplug when uploading

// Motor Driver Pins
const int IN1 = 12;    // Right Motor Control 1
const int IN2 = A3;    // Right Motor Control 2
const int IN3 = A1;    // Left Motor Control 1
const int IN4 = A2;    // Left Motor Control 2

const int ENA = 3;     // Right Motor Speed (PWM)
const int ENB = 11;    // Left Motor Speed (PWM)

// Speeds (tune these)
const int FLAT_SPEED = 180;
const int RAMP_SPEED = 255;
const int TURN_SPEED = 150;

// Single encoder
const int encoderPin = 2;
volatile long pulse_count = 0;
volatile unsigned long lastPulseUs = 0;
int lastEncoderState = HIGH;

float wheel_circumference = 20.42; // cm
float distance = 0;                // cm, total
float distanceM = 0;
float seconds = 0;
int holesperRev = 20;

// Line-following pivot turn timer
volatile bool turning = false;
unsigned long turnStartTime = 0;
const unsigned long turnDuration = 400;   // max pivot time (safety)
const unsigned long turnMinMs = 40;       // always pivot at least this long

// Sensor reference (measured at start, so polarity never matters):
// whiteL / whiteR = what each sensor reads on WHITE paper
int whiteL = 0;
int whiteR = 1;

// Finish-line detection
bool finished = false;

unsigned long startTime = 0;
unsigned long finishTime = 0;
unsigned long lastLcdUpdate = 0;

// ---------------- Task settings ----------------
const int GROUP_NO = 17;                                   // <-- SET YOUR GROUP NUMBER
const float TARGET_AFTER_RAMP_CM  = GROUP_NO * 10.0;      // Task I: X0 cm (group 17 -> 170 cm)
const unsigned long AFTER_STOP_MS = (GROUP_NO % 2 == 0) ? 3000 : 2000;  // even = 3 s, odd = 2 s

const unsigned long TOP_STOP_MS   = 4000;     // Task II: stop at top of ramp
const float SPIN_TARGET_DEG       = 350.0;    // Task II: spin angle (a little under 360 because the car coasts)
const unsigned long SPIN_TIMEOUT_MS = 4000;   // safety: stop spinning after this long

// ---------------- MPU6050 (SDA = A4, SCL = A5) ----------------
const int MPU_ADDR = 0x68;
float ax, ay, az;
float angleOffset = 0;
float angleFiltered = 0;
float gyroYBias = 0;                // deg/s, pitch-rate bias (measured while still)
float gyroZBias = 0;                // deg/s, yaw-rate bias (measured while still)
unsigned long lastAngleUs = 0;

// Angle filter tuning
const float GYRO_SIGN = -1.0;       // flip to +1.0 if the angle swings the wrong way when you tilt nose-up
const float ANGLE_TAU = 1.0;        // seconds: higher = trusts gyro more (smoother, slower to correct)

// Ramp angle shown on the LCD = average angle while on the ramp (not the peak)
float rampSum = 0;
long  rampN = 0;
float rampAngle = 0;

const float RAMP_ON_DEG = 10.0;    // above this = on the ramp
const float RAMP_TOP_DEG = 8;    // below this (while on ramp) = ramp finished
const int FLAT_NEEDED = 5;         // consecutive flat readings to confirm
int flatCount = 0;

const int RAMP_NEEDED = 5;                   // consecutive readings above RAMP_ON_DEG
int rampCount = 0;
bool climbing = false;                       // true while on / starting up the ramp -> full power
const float CLIMB_DEG = 5.0;                 // angle that already counts as climbing
const float MIN_RAMP_CM = 40.0;              // TUNE: about half the ramp length (see LCD "D" value)
const unsigned long START_IGNORE_MS = 1500;  // ignore angle right after start
long pulsesAtRampStart = 0;
float distOnRamp = 0;

// ---------------- State machine ----------------
enum State { PRE_RAMP, ON_RAMP, TOP_STOP, SPIN, AFTER_RAMP, FINAL };
State state = PRE_RAMP;
long pulsesAtRampEnd = 0;


// ---------------- Encoder (interrupt on D2) ----------------
void encoderISR()
{
  unsigned long now = micros();
  if (!turning && (now - lastPulseUs) > 1500) {   // ignore pulses while pivoting + tiny bounce
    pulse_count++;
    lastPulseUs = now;
  }
}

long pulses()
{
  noInterrupts();
  long p = pulse_count;
  interrupts();
  return p;
}

// ---------------- LCD buttons ----------------
int read_LCD_button() {
  int adc_key_in = analogRead(A0);

  if (adc_key_in < 50)   return 0; // RIGHT
  if (adc_key_in < 195)  return 1; // UP
  if (adc_key_in < 380)  return 2; // DOWN
  if (adc_key_in < 555)  return 3; // LEFT
  if (adc_key_in < 790)  return 4; // SELECT

  return -1;
}

// ---------------- MPU functions ----------------
int16_t read16() {
  int16_t hi = Wire.read();
  int16_t lo = Wire.read();
  return (hi << 8) | lo;
}

bool mpuInit() {
  Wire.begin();
  Wire.setClock(400000);   // faster reads
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);   // power management register
  Wire.write(0);      // wake up
  if (Wire.endTransmission(true) != 0) return false;

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1B);   // gyro config
  Wire.write(0x08);   // +-500 deg/s (65.5 LSB per deg/s)
  return Wire.endTransmission(true) == 0;
}

// Reads accel (ax, ay, az in g) and gyro Y (deg/s) in one burst.
// Returns false if the read failed, so bad data is never used.
bool readMPU(float &gyroY) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, 14, true) != 14) return false;

  int16_t rax = read16();
  int16_t ray = read16();
  int16_t raz = read16();
  read16();                      // temperature
  read16();                      // gyro X
  int16_t rgy = read16();        // gyro Y
  read16();                      // gyro Z

  ax = rax / 16384.0;     // +-2g range
  ay = ray / 16384.0;
  az = raz / 16384.0;
  gyroY = rgy / 65.5;     // +-500 deg/s range
  return true;
}

// Yaw rate (deg/s) around Z, board lying flat
float readGyroZ() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x47);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 2, true);
  int16_t raw = read16();
  return raw / 65.5;
}

// If the angle stays 0 on the ramp, swap ax with ay here
float rawAngle() {
  return atan2(ax, sqrt(ay * ay + az * az)) * 180.0 / PI;
}

// Gyro predicts the angle, accelerometer slowly corrects it
// (only when the accelerometer is mostly measuring gravity, i.e. not accelerating).
void updateAngle() {
  float gy;
  if (!readMPU(gy)) return;      // bad read: keep the last angle

  unsigned long now = micros();
  float dt = (now - lastAngleUs) / 1000000.0;
  lastAngleUs = now;
  if (dt > 0.1) dt = 0.1;        // after long pauses (spin, stops)

  // 1. Predict with the gyro
  angleFiltered += GYRO_SIGN * (gy - gyroYBias) * dt;

  // 2. Correct with the accelerometer when total acceleration is close to 1 g
  float mag = sqrt(ax * ax + ay * ay + az * az);
  if (mag > 0.9 && mag < 1.1) {
    float accAngle = rawAngle() - angleOffset;
    float k = dt / (ANGLE_TAU + dt);
    angleFiltered += k * (accAngle - angleFiltered);
  }
}

void calibrateMPU() {
  float sumA = 0, sumGy = 0;
  int n = 0;
  for (int i = 0; i < 200; i++) {
    float gy;
    if (readMPU(gy)) {
      sumA += rawAngle();
      sumGy += gy;
      n++;
    }
    delay(5);
  }
  if (n > 0) {
    angleOffset = sumA / n;
    gyroYBias = sumGy / n;
  }
  angleFiltered = 0;

  float sumG = 0;
  for (int i = 0; i < 100; i++) {
    sumG += readGyroZ();
    delay(5);
  }
  gyroZBias = sumG / 100.0;
  lastAngleUs = micros();
}

// ---------------- Motor functions ----------------
void run_forward(int spd)
{
  analogWrite(ENA, spd);
  analogWrite(ENB, spd);
  digitalWrite(IN1, HIGH); // Right motor forward
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH); // Left motor forward
  digitalWrite(IN4, LOW);
}

void turn_left()
{
  if (climbing) {
    // On the ramp: no pivot (it wastes torque). Right wheel drives, left wheel stops.
    analogWrite(ENA, RAMP_SPEED);
    analogWrite(ENB, RAMP_SPEED);
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
    return;
  }
  analogWrite(ENA, TURN_SPEED);
  analogWrite(ENB, TURN_SPEED);

  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);

  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
}

void turn_right()
{
  if (climbing) {
    // On the ramp: no pivot. Left wheel drives, right wheel stops.
    analogWrite(ENA, RAMP_SPEED);
    analogWrite(ENB, RAMP_SPEED);
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
    return;
  }
  analogWrite(ENA, TURN_SPEED);
  analogWrite(ENB, TURN_SPEED);

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);

  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
}

void stop_car()
{
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

// ---------------- Display ----------------
void updateLCD()
{
  lcd.setCursor(0, 0);
  lcd.print("Time: ");
  lcd.print(seconds, 1);
  lcd.print(" s   ");

  lcd.setCursor(0, 1);
  if (state == PRE_RAMP) {
    lcd.print("Ang: ");
    lcd.print(fabs(angleFiltered), 1);
    lcd.print(" deg  ");
  } else if (state == ON_RAMP) {
    // live angle + distance climbed (use D to set MIN_RAMP_CM)
    lcd.print("A:");
    lcd.print(fabs(angleFiltered), 1);
    lcd.print(" D:");
    lcd.print(distOnRamp, 0);
    lcd.print("cm   ");
  } else if (state == TOP_STOP || state == SPIN) {
    // hold the average angle measured on the ramp
    lcd.print("Ramp: ");
    lcd.print(rampAngle, 1);
    lcd.print(" deg ");
  } else {
    lcd.print("Dist: ");
    lcd.print(distanceM, 2);
    lcd.print(" m   ");
  }
}

// Wait while keeping the clock and LCD updating
void holdFor(unsigned long ms)
{
  unsigned long t0 = millis();
  while (millis() - t0 < ms) {
    seconds = (millis() - startTime) / 1000.0;
    updateLCD();
    delay(100);
  }
}

// True in-place pivot: wheels turn in opposite directions at the same speed
void spin_in_place()
{
  analogWrite(ENA, 255);
  analogWrite(ENB, 255);
  digitalWrite(IN1, LOW);    // right motor backward
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH);   // left motor forward
  digitalWrite(IN4, LOW);
}

// Spin in place by integrating the gyro yaw rate (no timing guess needed)
void spin360()
{
  float yaw = 0;
  unsigned long last = micros();
  unsigned long t0 = millis();
  unsigned long lastLcd = 0;

  turning = true;                // do not count encoder pulses while spinning
  spin_in_place();               // to spin the other way, swap the right/left motor directions in spin_in_place()
  while (fabs(yaw) < SPIN_TARGET_DEG && millis() - t0 < SPIN_TIMEOUT_MS) {
    float gz = readGyroZ() - gyroZBias;
    unsigned long now = micros();
    yaw += gz * (now - last) / 1000000.0;
    last = now;

    if (millis() - lastLcd >= 200) {
      lastLcd = millis();
      seconds = (millis() - startTime) / 1000.0;
      updateLCD();
    }
  }
  stop_car();
  turning = false;
}

// Stop at top of ramp, then spin 360 degrees
void topOfRampSequence()
{
  turning = false;
  climbing = false;              // make sure the spin is a pivot, not a one-wheel arc
  stop_car();

  state = TOP_STOP;
  holdFor(TOP_STOP_MS);          // stop 4 s

  state = SPIN;
  spin360();
  delay(300);                    // let the car settle
  lastAngleUs = micros();        // avoid a big dt in the angle filter

  // restart distance counting for the 170 cm run
  lastEncoderState = digitalRead(encoderPin);
  pulsesAtRampEnd = pulses();
  state = AFTER_RAMP;
}

// Stop after the target distance, showing time and distance
void stopAtTarget()
{
  stop_car();
  turning = false;
  state = FINAL;                 // LCD shows distance
  holdFor(AFTER_STOP_MS);
  lastEncoderState = digitalRead(encoderPin);
}

void setup()
{
  lcd.begin(16, 2);

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);

  pinMode(leftsensor, INPUT);
  pinMode(rightsensor, INPUT);

  pinMode(encoderPin, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(encoderPin), encoderISR, RISING);

  if (!mpuInit()) {
    lcd.setCursor(0, 0);
    lcd.print("MPU6050 not");
    lcd.setCursor(0, 1);
    lcd.print("Check A4/A5");
    while (true) { }
  }

  // Start prompt
  lcd.setCursor(0, 0);
  lcd.print("Flat + on WHITE");
  lcd.setCursor(0, 1);
  lcd.print("Press SELECT");

  while (read_LCD_button() != 4) {
    delay(50);
  }

  // Calibrate the MPU on flat ground (keep the car still)
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Calibrating...");
  calibrateMPU();

  // Measure what both sensors read on white (majority of 25 readings)
  int sumL = 0, sumR = 0;
  for (int i = 0; i < 25; i++) {
    sumL += digitalRead(leftsensor);
    sumR += digitalRead(rightsensor);
    delay(10);
  }
  whiteL = (sumL > 12) ? 1 : 0;
  whiteR = (sumR > 12) ? 1 : 0;

  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("White: L=");
  lcd.print(whiteL);
  lcd.print(" R=");
  lcd.print(whiteR);
  lcd.setCursor(0, 1);
  lcd.print("Robot running...");
  delay(1000);
  lcd.clear();

  startTime = millis();
  lastAngleUs = micros();
}

void loop()
{
  // Distance (total)
  distance = ((float)pulses() / (float)holesperRev) * wheel_circumference;
  distanceM = distance / 100;

  // Ramp angle
  updateAngle();

  // Full power as soon as the car tilts up, not only after the ramp state is confirmed
  climbing = (state == ON_RAMP) ||
             (state == PRE_RAMP && millis() - startTime > START_IGNORE_MS && fabs(angleFiltered) > CLIMB_DEG);

  // Elapsed time (frozen once finished)
  unsigned long elapsed = finished ? finishTime : (millis() - startTime);
  seconds = elapsed / 1000.0;

  // Update LCD only every 200 ms
  if (millis() - lastLcdUpdate >= 200) {
    lastLcdUpdate = millis();
    updateLCD();
  }

  // Read both IR sensors (mapping kept exactly as you set it)
  int L = (digitalRead(leftsensor)  != whiteL) ? 0 : 1;
  int R = (digitalRead(rightsensor) != whiteR) ? 0 : 1;

  // 1. Finished: stay stopped
  if (finished == true) {
    stop_car();
    return;
  }

  // 2. Ramp state machine
  if (state == PRE_RAMP) {
    if (millis() - startTime > START_IGNORE_MS && fabs(angleFiltered) > RAMP_ON_DEG) {
      rampCount++;
    } else {
      rampCount = 0;
    }

    if (rampCount >= RAMP_NEEDED) {
      state = ON_RAMP;
      flatCount = 0;
      pulsesAtRampStart = pulses();
      rampSum = 0;
      rampN = 0;
      rampAngle = fabs(angleFiltered);
    }
  }
  else if (state == ON_RAMP) {
    distOnRamp = ((float)(pulses() - pulsesAtRampStart) / (float)holesperRev) * wheel_circumference;

    // Average the angle once past the entry bump (skips the first 10 cm)
    if (distOnRamp > 10 && fabs(angleFiltered) > RAMP_ON_DEG) {
      rampSum += fabs(angleFiltered);
      rampN++;
      rampAngle = rampSum / rampN;
    }

    // only look for the top after the car has really climbed
    if (distOnRamp >= MIN_RAMP_CM && fabs(angleFiltered) < RAMP_TOP_DEG) {
      flatCount++;
    } else {
      flatCount = 0;
    }

    if (flatCount >= FLAT_NEEDED) {
      topOfRampSequence();   // stop 4 s, spin 360, then state = AFTER_RAMP
      return;
    }
  }
  else if (state == AFTER_RAMP) {
    float distAfterRamp = ((float)(pulses() - pulsesAtRampEnd) / (float)holesperRev) * wheel_circumference;
    if (distAfterRamp >= TARGET_AFTER_RAMP_CM) {
      stopAtTarget();        // stop, then state = FINAL
      return;
    }
  }

  // 3. Finish line: both sensors on black (L = 1, R = 0 in your mapping)
  if ((state == AFTER_RAMP || state == FINAL) && L == 0 && R == 0) {
    finished = true;
    finishTime = millis() - startTime;
    turning = false;
    stop_car();

    return;
  }

  // 4. Pivot turn: keep turning until the sensors read "on the line" again (L=0, R=1),
  //    or until turnDuration has passed (safety limit)
  if (turning == true) {
    unsigned long t = millis() - turnStartTime;
    if (t < turnMinMs) {
      return;
    }
    if (t < turnDuration && !(L == 1 && R == 1)) {
      return;
    }
    turning = false;
  }

  // 5. Normal line-following decisions
  if (L == 0 && R == 1) {            // turn left
    turn_left();
    turning = true;
    turnStartTime = millis();
  }
  else if (L == 1 && R == 0) {       // turn right
    turn_right();
    turning = true;
    turnStartTime = millis();
  }
  else if (L == 1 && R == 1) {       // on the line -> straight left 1 is dark
    int spd = climbing ? RAMP_SPEED : FLAT_SPEED;
    run_forward(spd);
  }
  else {                             // L == 0 && R == 0: both off the line / crossing
    run_forward(climbing ? RAMP_SPEED : FLAT_SPEED);   // keep going straight at the right speed
  }
}
