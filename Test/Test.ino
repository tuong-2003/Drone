#include <WiFi.h>
#include <TinyGPS++.h>
#include <Firebase_ESP_Client.h>
#include <Wire.h>
#include <MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_HMC5883_U.h>
#include <Preferences.h>
Preferences prefs;

MPU6050 mpu;
Adafruit_HMC5883_Unified mag = Adafruit_HMC5883_Unified(12345);
float roll, pitch;
float levelRoll = 0;
float levelPitch = 0;
bool levelSet = false;
float headingDeg = 0;

#define JOY_LEFT_Y   34   // Tiến / Lùi
#define JOY_RIGHT_X  35   // Trái / Phải
#define DEADZONE 200

/* ===== WIFI ===== */
#define WIFI_SSID "Ngoi Nha Dien Tu"
#define WIFI_PASSWORD "62510200"

/* ===== FIREBASE ===== */
#define DATABASE_URL "https://drone-63e7f-default-rtdb.firebaseio.com/"
#define DATABASE_SECRET "EDqwwgLrdfjpiZ1B78oqIQUNwWhlLu2irv2BuDdZ"

FirebaseData fbdo;
FirebaseAuth auth;
FirebaseConfig config;

/* ===== GPS UART ===== */
#define RXD2 16
#define TXD2 17
#define GPS_BAUD 9600

#define AX_OFFSET  2198
#define AY_OFFSET  964
#define AZ_OFFSET  15778

unsigned long lastSend = 0;

TinyGPSPlus gps;
HardwareSerial gpsSerial(2);

void saveLevel() {
  prefs.begin("level", false);
  prefs.putFloat("roll", levelRoll);
  prefs.putFloat("pitch", levelPitch);
  prefs.putBool("valid", true);
  prefs.end();
}

void setLevel() {
  if (abs(roll * 180 / PI) > 5 || abs(pitch * 180 / PI) > 5) {
    Serial.println("❌ Khong the set level (drone nghieng)");
    return;
  }

  levelRoll = roll;
  levelPitch = pitch;
  levelSet = true;
  saveLevel();

  Serial.println("✅ LEVEL DA DUOC SET");
}

void loadLevel() {
  prefs.begin("level", true);
  levelSet = prefs.getBool("valid", false);
  if (levelSet) {
    levelRoll  = prefs.getFloat("roll", 0);
    levelPitch = prefs.getFloat("pitch", 0);
  }
  prefs.end();
}

int normalize(int value) {
  int center = 2048;
  if (abs(value - center) < DEADZONE) return 0;
  return map(value, 0, 4095, -100, 100);
}

void readMPU6050(float &roll, float &pitch) {
  int16_t ax, ay, az;
  mpu.getAcceleration(&ax, &ay, &az);

  ax -= AX_OFFSET;
  ay -= AY_OFFSET;
  az -= AZ_OFFSET;

  float axf = ax / 16384.0;
  float ayf = ay / 16384.0;
  float azf = az / 16384.0;

  roll  = atan2(ayf, azf);
  pitch = atan2(-axf, sqrt(ayf * ayf + azf * azf));
}

float readTiltCompensatedHeading() {
  sensors_event_t event;
  mag.getEvent(&event);

  readMPU6050(roll, pitch);

  float Xh = event.magnetic.x * cos(pitch)
           + event.magnetic.z * sin(pitch);

  float Yh = event.magnetic.x * sin(roll) * sin(pitch)
           + event.magnetic.y * cos(roll)
           - event.magnetic.z * sin(roll) * cos(pitch);

  float heading = atan2(Yh, Xh);

  if (heading < 0)
    heading += 2 * PI;

  return heading * 180 / PI;
}

void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22);      // I2C
  /* ===== MPU6050 ===== */
  mpu.initialize();
    if (!mpu.testConnection()) {
    Serial.println("❌ MPU6050 loi");
    while (1);
  }
  Serial.println("✅ MPU6050 OK");

  loadLevel();

  if (!mag.begin()) {
  Serial.println("❌ Khong tim thay HMC5883L");
  while (1);
  }
  Serial.println("✅ La ban HMC5883L san sang");

  Serial.println("ESP32 Joystick Ready");

  /* ===== GPS ===== */
  gpsSerial.begin(GPS_BAUD, SERIAL_8N1, RXD2, TXD2);
  Serial.println("GPS Serial started");

  /* ===== WIFI ===== */
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("Dang ket noi WiFi");
  while (WiFi.status() != WL_CONNECTED) {
    Serial.print(".");
    delay(500);
  }
  Serial.println("\nWiFi da ket noi");

  /* ===== FIREBASE ===== */
  config.database_url = DATABASE_URL;
  config.signer.tokens.legacy_token = DATABASE_SECRET;

  Firebase.begin(&config, &auth);
  Firebase.reconnectWiFi(true);

  Serial.println("Firebase san sang");
}

void loop() {

  /* ===== ĐỌC GPS LIÊN TỤC ===== */
  while (gpsSerial.available()) {
    gps.encode(gpsSerial.read());
  }

  /* ===== JOYSTICK ===== */
  int joyLY = analogRead(JOY_LEFT_Y);
  int joyRX = analogRead(JOY_RIGHT_X);

  int forwardBackward = normalize(joyLY);
  int leftRight = normalize(joyRX);

  /* ===== GỬI FIREBASE MỖI 1s ===== */
  if (millis() - lastSend > 1000) {
    lastSend = millis();

    // Gửi joystick
    Firebase.RTDB.setInt(&fbdo, "/drone/fb", forwardBackward);
    Firebase.RTDB.setInt(&fbdo, "/drone/lr", leftRight);

    // Gửi GPS
    if (gps.location.isValid()) {
      Firebase.RTDB.setFloat(&fbdo, "/drone/lat", gps.location.lat());
      Firebase.RTDB.setFloat(&fbdo, "/drone/lng", gps.location.lng());
    }

    headingDeg = readTiltCompensatedHeading();

    float rollOut  = roll;
    float pitchOut = pitch;

    if (levelSet) {
      rollOut  -= levelRoll;
      pitchOut -= levelPitch;
    }

    // ===== Firebase =====
    Firebase.RTDB.setFloat(&fbdo, "/drone/heading", headingDeg);
    Firebase.RTDB.setFloat(&fbdo, "/drone/roll", rollOut * 180 / PI);
    Firebase.RTDB.setFloat(&fbdo, "/drone/pitch", pitchOut * 180 / PI);

    // ===== Debug =====
    Serial.printf(
      "Heading: %.2f deg | Roll: %.2f deg | Pitch: %.2f deg %s\n",
      headingDeg,
      rollOut * 180 / PI,
      pitchOut * 180 / PI,
      levelSet ? "" : "(ABS)"
    );

  }

  // ---- ALWAYS CHECK SERIAL ----
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'L') {
      readMPU6050(roll, pitch);
      setLevel();
    }
  }

}