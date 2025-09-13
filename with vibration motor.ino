#include <Wire.h>
#include <HardwareSerial.h>
#include <Adafruit_NeoPixel.h>
#include <Adafruit_VL53L0X.h>
#include <TinyGPS++.h>
#include <MPU6050_light.h>  // Alternative MPU library

// ========== Pin Definitions ==========
#define MPU_SDA 4
#define MPU_SCL 5
#define LIDAR_SDA 23
#define LIDAR_SCL 19
#define SIM800_RX 16
#define SIM800_TX 17
#define GPS_RX 26
#define GPS_TX 27
#define LED_PIN 25
#define LED_COUNT 30

#define MOTOR_LIDAR_PIN 32
#define MOTOR_SMS_PIN 33

// ========== Objects ==========
Adafruit_NeoPixel strip(LED_COUNT, LED_PIN, NEO_GRB + NEO_KHZ800);
HardwareSerial sim800(1);
HardwareSerial gpsSerial(2);
MPU6050 mpu(Wire);  // MPU6050_light object
Adafruit_VL53L0X lox = Adafruit_VL53L0X();
TinyGPSPlus gps;

// ========== Variables ==========
unsigned long tiltStart = 0;
bool tiltSMSsent = false;

// ========== Setup ==========
void setup() {
  Serial.begin(115200);

  // I2C Buses
  Wire.begin(MPU_SDA, MPU_SCL);       // MPU
  Wire1.begin(LIDAR_SDA, LIDAR_SCL);  // VL53L0X

  // MPU6050 Init
  mpu.begin();
  delay(1000);
  mpu.calcOffsets(); // Calibrate gyro and accel
  Serial.println("MPU initialized.");

  // VL53L0X Init
  if (!lox.begin(VL53L0X_I2C_ADDR, false, &Wire1)) {
    Serial.println("VL53L0X not found!");
  } else {
    Serial.println("VL53L0X initialized.");
  }

  // SIM800L
  sim800.begin(9600, SERIAL_8N1, SIM800_RX, SIM800_TX);

  // GPS
  gpsSerial.begin(9600, SERIAL_8N1, GPS_RX, GPS_TX);

  // LED strip
  strip.begin();
  strip.show();

  // Motor pins
  pinMode(MOTOR_LIDAR_PIN, OUTPUT);
  pinMode(MOTOR_SMS_PIN, OUTPUT);
  digitalWrite(MOTOR_LIDAR_PIN, LOW);
  digitalWrite(MOTOR_SMS_PIN, LOW);

  Serial.println("System Ready.");
}

// ========== Loop ==========
void loop() {
  checkTilt();
  gpsSerialEvent();
  checkLidar();
  delay(300);
}

// ========== Tilt Detection ==========
void checkTilt() {
  mpu.update();
  // Calculate tilt angle from accel data
  float ax = mpu.getAccX();
  float ay = mpu.getAccY();
  float az = mpu.getAccZ();
  float magnitude = sqrt(ax * ax + ay * ay + az * az);
  float angle = acos(az / magnitude) * 180.0 / PI;

  Serial.print("Tilt angle: ");
  Serial.println(angle);

  if (angle >= 40 && angle <= 60) {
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

// ========== LIDAR Distance Check ==========
void checkLidar() {
  VL53L0X_RangingMeasurementData_t measure;
  lox.rangingTest(&measure, false);

  if (measure.RangeStatus == 0) {
    int dist = measure.RangeMilliMeter;
    Serial.print("Distance: ");
    Serial.print(dist);
    Serial.println(" mm");

    if (dist > 200) {
      digitalWrite(MOTOR_LIDAR_PIN, HIGH);  // Motor ON
      Serial.println("Vibration Motor (LIDAR) ON");
    } else {
      digitalWrite(MOTOR_LIDAR_PIN, LOW);   // Motor OFF
      Serial.println("Vibration Motor (LIDAR) OFF");
    }

  } else {
    Serial.println("LIDAR out of range");
    digitalWrite(MOTOR_LIDAR_PIN, LOW);
    Serial.println("Vibration Motor (LIDAR) OFF");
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
  sim800.print(fullMsg);
  sim800.write(26); // CTRL+Z to send
  Serial.println("SMS Sent: " + fullMsg);

  if (glow) glowRedLED();

  // Vibrate motor 2 for 5 seconds
  Serial.println("Vibration Motor (SMS Alert) ON");
  digitalWrite(MOTOR_SMS_PIN, HIGH);
  delay(5000);
  digitalWrite(MOTOR_SMS_PIN, LOW);
  Serial.println("Vibration Motor (SMS Alert) OFF");
}

// ========== LED Alert ==========
void glowRedLED() {
  for (int i = 0; i < LED_COUNT; i++) {
    strip.setPixelColor(i, strip.Color(255, 0, 0));
  }
  strip.show();
}
