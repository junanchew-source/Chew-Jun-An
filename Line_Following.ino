#include <LiquidCrystal.h>

// LCD Keypad Shield pin configuration
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// Line sensors:
// Left sensor:  0 = bright/white, 1 = dark (line)
// Right sensor: 1 = bright/white, 0 = dark (line)
int leftsensor = 13;
int rightsensor = 1;

// Motor Driver Pins
const int IN1 = 12;    // Right Motor Control 1
const int IN2 = A3;    // Right Motor Control 2
const int IN3 = A1;    // Left Motor Control 1
const int IN4 = A2;    // Left Motor Control 2

const int ENA = 3;     // Right Motor Speed (PWM)
const int ENB = 11;    // Left Motor Speed (PWM)

// Encoder pins
const int EncoderPin = 2;

int lastEncoderState = HIGH;

float wheel_circumference = 20.42; // cm
float distance = 0;
int holesperRev = 20;

// Turning timer
bool turning = false;
unsigned long turnStartTime = 0;
const unsigned long turnDuration = 290;

// Finish-line detection
bool finished = false;

unsigned long startTime = 0;
unsigned long finishTime = 0;
unsigned long lastLcdUpdate = 0;

// Function to read buttons from the LCD shield's analog pin (A0)
int read_LCD_button() {
  int adc_key_in = analogRead(A0); // Buttons are on Analog pin 0
  
  if (adc_key_in < 50)   return 0; // RIGHT
  if (adc_key_in < 195)  return 1; // UP
  if (adc_key_in < 380)  return 2; // DOWN
  if (adc_key_in < 555)  return 3; // LEFT
  if (adc_key_in < 790)  return 4; // SELECT
  
  return -1; // No button pressed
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
  
  pinMode(leftEncoderPin, INPUT_PULLUP);
  pinMode(rightEncoderPin, INPUT_PULLUP);

  // 1. Display start prompt on the LCD screen
  lcd.setCursor(0, 0);
  lcd.print("Press SELECT");
  lcd.setCursor(0, 1);
  lcd.print("to Start Robot");

  // 2. Pause setup execution until the SELECT button is pressed
  while (read_LCD_button() != 4) {
    delay(50); 
  }

  // 3. Button pressed! Clear screen and notify user
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Robot running...");
  delay(1000);
  lcd.clear();

  startTime = millis();   // start timing here

}

void loop()
{
  // --- Polling the Encoders ---
  int currentLeftState = digitalRead(leftEncoderPin);
  if (currentLeftState == HIGH && lastLeftEncoderState == LOW) {
    left_pulse_count++;
  }
  lastLeftEncoderState = currentLeftState;

  int currentRightState = digitalRead(rightEncoderPin);
  if (currentRightState == HIGH && lastRightEncoderState == LOW) {
    right_pulse_count++;
  }
  lastRightEncoderState = currentRightState;

  // Calculate distance
  long avg_pulses = (left_pulse_count + right_pulse_count) / 2;
  distance = ((float)avg_pulses / (float)holesperRev) * wheel_circumference;
  float distanceM = distance / 100;

  // Elapsed time (frozen once finished)
  unsigned long elapsed = finished ? finishTime : (millis() - startTime);
  float seconds = elapsed / 1000.0;

  // Update LCD only every 200 ms (LCD printing is slow and can make you miss encoder pulses)
  if (millis() - lastLcdUpdate >= 200) {
    lastLcdUpdate = millis();

    lcd.setCursor(0, 0);
    lcd.print("Time: ");
    lcd.print(seconds, 1);
    lcd.print(" s   ");

    lcd.setCursor(0, 1);
    lcd.print("Dist: ");
    lcd.print(distanceM, 2);
    lcd.print(" m   ");
  }

  // Read both IR sensors
  int L = digitalRead(leftsensor);
  int R = digitalRead(rightsensor);



  // 1. Check whether the robot has reached the finish line
  if (finished == true) {
    stop_car();
    return;
  }

  if (L == 0 && R == 0) {
    finished = true;
    finishTime = millis() - startTime;   // freeze the time
    turning = false;
    stop_car();
    return;
  }

  // 2. Check whether the robot is currently turning
  if (turning == true) {

    if (millis() - turnStartTime < turnDuration) {
      return;  // Continue turning while checking sensors next loop
    }

    turning = false;
  }

  // 3. Normal line-following decisions
  if (L == 0 && R == 1) {
    turn_left();
    turning = true;
    turnStartTime = millis();
  }
  else if (L == 1 && R == 0) {
    turn_right();
    turning = true;
    turnStartTime = millis();
  }
  else if (L == 1 && R == 1) {
    run_forward();
  }

  delay(10);

}

void run_forward()
{
  analogWrite(ENA, 90);
  analogWrite(ENB, 90);
  digitalWrite(IN1, HIGH); // Right motor forward
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH); // Left motor forward
  digitalWrite(IN4, LOW);
}

void turn_left()
{
  analogWrite(ENA, 150);
  analogWrite(ENB, 150);

  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);

  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
}

void turn_right()
{
  analogWrite(ENA, 150);
  analogWrite(ENB, 150);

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