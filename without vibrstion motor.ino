#include <Wire.h>
#include <HardwareSerial.h>
#include <Adafruit_NeoPixel.h>
#include <MPU6050_tockn.h>
#include <Adafruit_VL53L0X.h>
#include <TinyGPS++.h>
#include <MAX30105.h>
#include <heartRate.h> // SparkFun library

// ========== Pin Definitions ==========
#define MPU_SDA 4
#define MPU_SCL 5
#define MAX_SDA 21
#define MAX_SCL 22
#define LIDAR_SDA 23
#define LIDAR_SCL 19
#define SIM800_RX 16
#define SIM800_TX 17
#define GPS_RX 26
#define GPS_TX 27
#define LED_PIN 25
#define LED_COUNT 15

// ========== Objects ==========
Adafruit_NeoPixel strip(LED_COUNT, LED_PIN, NEO_GRB + NEO_KHZ800);
HardwareSerial sim800(1);
HardwareSerial gpsSerial(2);
MPU6050 mpu(Wire);
Adafruit_VL53L0X lox = Adafruit_VL53L0X();
TinyGPSPlus gps;
MAX30105 particleSensor;

// ========== Variables ==========
unsigned long tiltStart = 0;
bool tiltSMSsent = false;
unsigned long bpmStart = 0;
bool bpmSMSsent = false;

// ========== Setup ==========
void setup() {
  Serial.begin(115200);

  // I2C Buses
  Wire.begin(MPU_SDA, MPU_SCL);       // Default Wire for MPU
  Wire1.begin(LIDAR_SDA, LIDAR_SCL);  // For LIDAR

  // MPU6050 Init
  Wire.beginTransmission(0x68);
  if (Wire.endTransmission() == 0) {
    mpu.begin();
    mpu.calcGyroOffsets(true);
  } else {
    Serial.println("MPU6500 not found!");
  }

  // MAX30102 Init
  Wire.begin(MAX_SDA, MAX_SCL);
  if (!particleSensor.begin(Wire)) {
    Serial.println("MAX30102 not found!");
  } else {
    particleSensor.setup(); // Default settings
    particleSensor.setPulseAmplitudeRed(0x0A);
    particleSensor.setPulseAmplitudeGreen(0); // Turn off green LED
  }

  // LIDAR Init
  if (!lox.begin(VL53L0X_I2C_ADDR, false, &Wire1)) {
    Serial.println("VL53L0X not found!");
  }

  // SIM800L
  sim800.begin(9600, SERIAL_8N1, SIM800_RX, SIM800_TX);

  // GPS
  gpsSerial.begin(9600, SERIAL_8N1, GPS_RX, GPS_TX);

  // LED strip
  strip.begin();
  strip.show();

  Serial.println("System Ready.");
}

// ========== Loop ==========
void loop() {
  checkTilt();
  checkHeartRate();
  gpsSerialEvent();
  checkLidar();
  delay(300);
}

// ========== Tilt Detection ==========
void checkTilt() {
  mpu.update();
  float ax = mpu.getAccX(), ay = mpu.getAccY(), az = mpu.getAccZ();
  float angle = acos(az / sqrt(ax * ax + ay * ay + az * az)) * 180 / PI;
  Serial.print("Tilt: "); Serial.println(angle);

  if (angle > 45) {
    if (tiltStart == 0) tiltStart = millis();
    if (millis() - tiltStart > 10000 && !tiltSMSsent) {
      sendAlert("Tilt Alert!", true);
      tiltSMSsent = true;
    }
  } else {
    tiltStart = 0;
    tiltSMSsent = false;
  }
}

// ========== Heart Rate Detection ==========
void checkHeartRate() {
  long irValue = particleSensor.getIR();
  if (irValue > 50000) {
    static byte rates[4];
    static byte rateSpot = 0;
    static long lastBeat = 0;
    long delta;

    if (checkForBeat(irValue)) {
      long now = millis();
      delta = now - lastBeat;
      lastBeat = now;
      int bpm = 60000 / delta;
      rates[rateSpot++] = bpm;
      rateSpot %= 4;
      int avgBPM = 0;
      for (int i = 0; i < 4; i++) avgBPM += rates[i];
      avgBPM /= 4;

      Serial.print("BPM: "); Serial.println(avgBPM);

      if ((avgBPM < 60 || avgBPM > 100) && !bpmSMSsent) {
        if (bpmStart == 0) bpmStart = millis();
        if (millis() - bpmStart > 5000) {
          sendAlert("Abnormal BPM detected!", true);
          bpmSMSsent = true;
        }
      } else {
        bpmStart = 0;
        bpmSMSsent = false;
      }
    }
  } else {
    Serial.println("No finger on sensor.");
  }
}

// ========== LIDAR Distance Check ==========
void checkLidar() {
  VL53L0X_RangingMeasurementData_t measure;
  lox.rangingTest(&measure, false);

  if (measure.RangeStatus == 0) {
    Serial.print("Distance: "); Serial.print(measure.RangeMilliMeter); Serial.println(" mm");
  } else {
    Serial.println("LIDAR out of range");
  }
}

// ========== GPS Serial Listener ==========
void gpsSerialEvent() {
  while (gpsSerial.available()) {
    gps.encode(gpsSerial.read());
  }
}

// ========== Send SMS with Location ==========
void sendAlert(String msg, bool glow) {
  String fullMsg = msg;

  if (gps.location.isValid()) {
    fullMsg += "\nLat: ";
    fullMsg += String(gps.location.lat(), 6);
    fullMsg += ", Lon: ";
    fullMsg += String(gps.location.lng(), 6);
  } else {
    fullMsg += "\nLocation: Not Fixed";
  }

  sim800.println("AT+CMGF=1"); delay(500);
  sim800.println("AT+CMGS=\"+918925715104\""); delay(500);
  sim800.print(fullMsg); sim800.write(26);
  Serial.println("SMS Sent: " + fullMsg);

  if (glow) glowRedLED();
}

// ========== LED Alert ==========
void glowRedLED() {
  for (int i = 0; i < LED_COUNT; i++) {
    strip.setPixelColor(i, strip.Color(255, 0, 0));
  }
  strip.show();
}
