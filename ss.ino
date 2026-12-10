#include <ESP32Servo.h>
#include <Wire.h>
#include <RTClib.h>
#include <Adafruit_INA219.h>
#include <math.h>

struct Mesure {
  float tension_V;
  float courant_mA;
  float puissance_mW;
};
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




// Project geographical coordinates
const double latitude = 33.89;
const double longitude = -5.55;
const double utcOffset = 1.0; // Morocco UTC+1 (verify at runtime)

// Solar position results
struct SolarPosition {
  double azimuth;
  double elevation;
};

// Check leap year
int daysInYear(int year) {
  return ((year % 4 == 0 && year % 100 != 0) ||
          (year % 400 == 0)) ? 366 : 365;
}

// Calculate day number in the year
int dayOfYear(int year, int month, int day) {
  const int monthDays[] = {
    31, 28, 31, 30, 31, 30,
    31, 31, 30, 31, 30, 31
  };

  int result = day;

  for (int i = 0; i < month - 1; i++) {
    result += monthDays[i];
  }

  if (month > 2 && daysInYear(year) == 366) {
    result++;
  }

  return result;
}

// Astronomical solar position calculation
SolarPosition calculateSolarPosition(DateTime now) {

  int year = now.year();
  int day = dayOfYear(year, now.month(), now.day());

  double hour = now.hour()
              + now.minute() / 60.0
              + now.second() / 3600.0;

  double gamma = 2.0 * PI / daysInYear(year) *
                 (day - 1 + (hour - 12.0) / 24.0);

  // Equation of Time (minutes)
  double eqTime = 229.18 * (
      0.000075
      + 0.001868 * cos(gamma)
      - 0.032077 * sin(gamma)
      - 0.014615 * cos(2 * gamma)
      - 0.040849 * sin(2 * gamma)
  );

  // Solar declination (radians)
  double declination =
      0.006918
      - 0.399912 * cos(gamma)
      + 0.070257 * sin(gamma)
      - 0.006758 * cos(2 * gamma)
      + 0.000907 * sin(2 * gamma)
      - 0.002697 * cos(3 * gamma)
      + 0.001480 * sin(3 * gamma);

  // True Solar Time (minutes)
  double solarTime = hour * 60.0
                   + eqTime
                   + 4.0 * longitude
                   - 60.0 * utcOffset;

  while (solarTime < 0) solarTime += 1440;
  while (solarTime >= 1440) solarTime -= 1440;

  // Hour angle
  double hourAngle = solarTime / 4.0 - 180.0;
  double H = hourAngle * PI / 180.0;

  double lat = latitude * PI / 180.0;

  // Solar elevation
  double cosZenith =
      sin(lat) * sin(declination) +
      cos(lat) * cos(declination) * cos(H);

  cosZenith = constrain(cosZenith, -1.0, 1.0);

  double zenith = acos(cosZenith);
  double elevation = 90.0 - zenith * 180.0 / PI;

  // Solar azimuth (clockwise from North)
  double azimuth = atan2(
      sin(H),
      cos(H) * sin(lat) -
      tan(declination) * cos(lat)
  ) * 180.0 / PI + 180.0;

  if (azimuth >= 360.0) azimuth -= 360.0;

  SolarPosition result;
  result.azimuth = azimuth;
  result.elevation = elevation;

  return result;
}
// INA219 sensors
Adafruit_INA219 inaFixe(0x40);
Adafruit_INA219 inaSuiveur(0x41);



Mesure mFixe, mSuiveur;

// Measurement period
const unsigned long PERIODE_MS = 1000;
unsigned long dernierTemps = 0;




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

// Initialize INA219 sensors
if (!inaFixe.begin()) {
  Serial.println("INA219 FIXE not found!");
  while (1) delay(10);
}

if (!inaSuiveur.begin()) {
  Serial.println("INA219 SUIVEUR not found!");
  while (1) delay(10);
}

// Calibration
inaFixe.setCalibration_32V_1A();
inaSuiveur.setCalibration_32V_1A();

}


Mesure lireCapteur(Adafruit_INA219 &ina) {
  Mesure m;

  float vBus_V = ina.getBusVoltage_V();
  float vShunt_mV = ina.getShuntVoltage_mV();

  m.tension_V = vBus_V + (vShunt_mV / 1000.0);
  m.courant_mA = ina.getCurrent_mA();

  if (m.courant_mA < 0)
    m.courant_mA = 0;

  m.puissance_mW = m.tension_V * m.courant_mA;

  return m;
}


void loop() {

// RTC time reading
  static unsigned long lastRTC = 0;

  if (millis() - lastRTC >= 1000) {
    lastRTC = millis();

    DateTime now = rtc.now();

SolarPosition sun = calculateSolarPosition(now);

Serial.print("Azimuth: ");
Serial.print(sun.azimuth);
Serial.println(" degrees");

Serial.print("Elevation: ");
Serial.print(sun.elevation);
Serial.println(" degrees");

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

// Read both panels every second
if (millis() - dernierTemps >= PERIODE_MS) {
  dernierTemps = millis();

  mFixe = lireCapteur(inaFixe);
  mSuiveur = lireCapteur(inaSuiveur);

  Serial.print("Fixed - V: ");
  Serial.print(mFixe.tension_V);
  Serial.print(" V | I: ");
  Serial.print(mFixe.courant_mA);
  Serial.print(" mA | P: ");
  Serial.print(mFixe.puissance_mW);
  Serial.println(" mW");

  Serial.print("Tracker - V: ");
  Serial.print(mSuiveur.tension_V);
  Serial.print(" V | I: ");
  Serial.print(mSuiveur.courant_mA);
  Serial.print(" mA | P: ");
  Serial.print(mSuiveur.puissance_mW);
  Serial.println(" mW");
}


delay(dtime);
}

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
