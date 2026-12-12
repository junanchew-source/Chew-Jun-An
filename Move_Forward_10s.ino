#include <LiquidCrystal.h>

// Initialize the LCD with your pin configuration
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// Motor direction pins (using analog pins as digital outputs)
const int IN1 = A1;
const int IN2 = A2;
const int IN3 = A3;
const int IN4 = A4;

// Motor speed/enable pins
const int ENA = 3;  // Enable pin for Motor A (PWM)
const int ENB = 3;   // Enable pin for Motor B (PWM)

void setup() {
  lcd.begin(16, 2);
  
  // Set motor control pins as outputs
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  // Set enable pins as outputs
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);

  lcd.setCursor(0, 0);
  lcd.print("Robot running...");

  // Turn on the motors at full speed (255 = max speed)
  analogWrite(ENA, 255); 
  analogWrite(ENB, 255); 
  
  // Move forward
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);

  // 10-second countdown timer loop
  for (int i = 10; i >= 0; i--) {
    lcd.setCursor(0, 1);
    lcd.print("Time left: ");
    if (i < 10) {
      lcd.print(" ");
    }
    lcd.print(i);
    lcd.print("s  ");

    delay(1000);
  }

  // Stop motors and disable them after time runs out
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
  
  digitalWrite(ENA, LOW);
  digitalWrite(ENB, LOW);

  // Display completion message
  lcd.setCursor(0, 0);
  lcd.print("FINISHED!       ");
  lcd.setCursor(0, 1);
  lcd.print("Car Stopped     ");
}

void loop() {}
  // Left empty so it runs once on startup and stops
  // Left empty so it runs once on startup and stops