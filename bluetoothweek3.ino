#include <LiquidCrystal.h>

// 1. LCD pin
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// 2. 电机 PWM 调速引脚与方向引脚
const int ENA = 3;  // 左轮速度 PWM (使用前需拔掉 L298N 对应跳线帽)
const int ENB = 11;   // 右轮速度 PWM
const int IN1 = A4;
const int IN2 = A3;
const int IN3 = A1;
const int IN4 = A2;

// 5. speed
const int forwardSpeed = 225;
const int turnSpeed    = 160;

char btCmd = 'S'; // 'F' 前进, 'B' 后退, 'L' 左转, 'R' 右转, 'S' 停止

// 时间记录变量
unsigned long runStartTime = 0;
unsigned long finalElapsedMs = 0;
bool timerStarted = false;
bool hasFinalTime = false;

void setup() {
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);



  // (D0=RX, D1=TX，serial 9600)
  Serial.begin(9600);

  lcd.begin(16, 2);
  lcd.clear();
  lcd.print("HC-05 BT Ready");
  delay(800);
}

void loop() {
  // 读取蓝牙指令
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '\r' || c == '\n' || c == ' ') {
      continue;
    }
    if (c == 'F' || c == 'f' || c == '1') {
      btCmd = 'F';
    } else if (c == 'B' || c == 'b' || c == '2') {
      btCmd = 'B';
    } else if (c == 'L' || c == 'l' || c == '3') {
      btCmd = 'L';
    } else if (c == 'R' || c == 'r' || c == '4') {
      btCmd = 'R';
    } else if (c == 'S' || c == 's' || c == '0') {
      btCmd = 'S';
    }
  }

  unsigned long now = millis();
  bool isMoving = false;

  switch (btCmd) {
    case 'F':
      moveForward(forwardSpeed);
      isMoving = true;
      break;
    case 'B':
      moveBackward(forwardSpeed);
      isMoving = true;
      break;
    case 'L':
      turnLeft(turnSpeed);
      isMoving = true;
      break;
    case 'R':
      turnRight(turnSpeed);
      isMoving = true;
      break;
    default:
      stopCar();
      isMoving = false;
      break;
  }

  // 记录运动时间与停止时的最终时间
  if (isMoving) {
    if (!timerStarted) {
      runStartTime = now;
      timerStarted = true;
    }
    finalElapsedMs = now - runStartTime;
    hasFinalTime = false;
  } else if (timerStarted && !hasFinalTime) {
    finalElapsedMs = now - runStartTime;
    hasFinalTime = true;
  }

  float displayTimeSec = finalElapsedMs / 1000.0;


  // LCD 第一行：显示行驶距离与最终/当前时间
  lcd.setCursor(0, 0);
  lcd.print(hasFinalTime ? "FT:" : "T:");
  lcd.print(displayTimeSec, 1);
  lcd.print("s   ");

  // LCD 第二行：显示当前蓝牙指令与运行状态
  lcd.setCursor(0, 1);
  lcd.print("BT CMD:");
  lcd.print(btCmd);
  lcd.print(isMoving ? "    RUN" : "    STP");

  delay(80);
}


// 电机前进
void moveForward(int spd) {
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
  analogWrite(ENA, spd);
  analogWrite(ENB, spd);
}

// 电机后退
void moveBackward(int spd) {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
  analogWrite(ENA, spd);
  analogWrite(ENB, spd);
}

// 电机停止
void stopCar() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
}

// 向左转：左轮后退，右轮前进
void turnLeft(int spd) {
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
  analogWrite(ENA, spd);
  analogWrite(ENB, spd);
}

// 向右转：左轮前进，右轮后退
void turnRight(int spd) {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
  analogWrite(ENA, spd);
  analogWrite(ENB, spd);
}