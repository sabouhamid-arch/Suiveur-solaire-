#include <ESP32Servo.h>
#include <Wire.h>
#include <RTClib.h>

RTC_DS3231 rtc;

Servo horizontal;        // Horizontal Servo Motor
int servohori = 175;
int servohoriLimitHigh = 175;
int servohoriLimitLow  = 5;

Servo vertical;          // Vertical Servo Motor
int servovert = 45;
int servovertLimitHigh = 160;
int servovertLimitLow  = 1;

// LDR pin connections
int ldrbl = 32;  // Bottom Left  LDR
int ldrbr = 33;  // Bottom Right LDR
int ldrtl = 34;  // Top Left     LDR
int ldrtr = 35;  // Top Right    LDR

void setup() {
//LDR
  horizontal.attach(18);
  vertical.attach(19);
  horizontal.write(175);
  vertical.write(45);
  delay(2500);
  // RTC 
  Serial.begin(115200);
  Wire.begin(21, 22);

  if (!rtc.begin()) {
    Serial.println("RTC not found!");
    while (1);
  }

  if (rtc.lostPower()) {
    rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
  }
}

void loop() {

// RTC time reading
  static unsigned long lastRTC = 0;

  if (millis() - lastRTC >= 1000) {
    lastRTC = millis();

    DateTime now = rtc.now();

    Serial.print(now.year());
    Serial.print("/");
    Serial.print(now.month());
    Serial.print("/");
    Serial.print(now.day());

    Serial.print("  ");

    Serial.print(now.hour());
    Serial.print(":");
    Serial.print(now.minute());
    Serial.print(":");
    Serial.println(now.second());
  }

  // LDR readings
  int bl = analogRead(ldrbl);
  int br = analogRead(ldrbr);
  int tl = analogRead(ldrtl);
  int tr = analogRead(ldrtr);

  

 int dtime = 20;
int tol = 90;

// Average light intensity
int avt = (tl + tr) / 2;  // Top
int avd = (bl + br) / 2;  // Bottom
int avl = (tl + bl) / 2;  // Left
int avr = (tr + br) / 2;  // Right

// Difference
int dvert = avt - avd;
int dhoriz = avl - avr;

// Vertical correction
if (abs(dvert) > tol) {
  if (dvert > 0) {
    servovert--;
  } else {
    servovert++;
  }

  servovert = constrain(
    servovert,
    servovertLimitLow,
    servovertLimitHigh
  );

  vertical.write(servovert);
}

// Horizontal correction
if (abs(dhoriz) > tol) {
  if (dhoriz > 0) {
    servohori--;
  } else {
    servohori++;
  }

  servohori = constrain(
    servohori,
    servohoriLimitLow,
    servohoriLimitHigh
  );

  horizontal.write(servohori);
}

delay(dtime);
}