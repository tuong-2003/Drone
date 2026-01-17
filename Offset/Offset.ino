#include <WiFi.h>
#include <TinyGPS++.h>
#include <Firebase_ESP_Client.h>
#include <Wire.h>
#include <MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_HMC5883_U.h>
#include <Preferences.h>

Preferences prefs; // Lưu trữ dữ liệu vĩnh viễn

MPU6050 mpu;
Adafruit_HMC5883_Unified mag = Adafruit_HMC5883_Unified(12345);

// ===== BIẾN OFFSET (Sẽ được load từ bộ nhớ) =====
// Không dùng #define nữa
int16_t off_ax = 0, off_ay = 0, off_az = 0;
int16_t off_gx = 0, off_gy = 0, off_gz = 0;
bool isCalibrated = false;

// ===== BIẾN GÓC =====
float roll = 0, pitch = 0;
float levelRoll = 0, levelPitch = 0;
bool levelSet = false;
float headingDeg = 0;

// ===== THAM SỐ BỘ LỌC =====
unsigned long lastTimeIMU = 0;
float dt = 0;
const float alpha = 0.96; // 96% Gyro, 4% Accel

#define JOY_LEFT_Y   34
#define JOY_RIGHT_X  35
#define DEADZONE 200

#define WIFI_SSID "Ngoi Nha Dien Tu"
#define WIFI_PASSWORD "62510200"
#define DATABASE_URL "https://drone-63e7f-default-rtdb.firebaseio.com/"
#define DATABASE_SECRET "EDqwwgLrdfjpiZ1B78oqIQUNwWhlLu2irv2BuDdZ"
#define RXD2 16
#define TXD2 17
#define GPS_BAUD 9600

FirebaseData fbdo;
FirebaseAuth auth;
FirebaseConfig config;
unsigned long lastSend = 0;
TinyGPSPlus gps;
HardwareSerial gpsSerial(2);

// ===== HÀM LƯU & LOAD CALIBRATION =====
void loadIMUCalibration() {
  prefs.begin("imu_calib", true); // Mở chế độ chỉ đọc (Read-only)
  isCalibrated = prefs.getBool("done", false);
  
  if (isCalibrated) {
    off_ax = prefs.getShort("ax", 0);
    off_ay = prefs.getShort("ay", 0);
    off_az = prefs.getShort("az", 0);
    off_gx = prefs.getShort("gx", 0);
    off_gy = prefs.getShort("gy", 0);
    off_gz = prefs.getShort("gz", 0);
    Serial.println("✅ Da load Offset tu bo nho!");
    Serial.printf("A: %d %d %d | G: %d %d %d\n", off_ax, off_ay, off_az, off_gx, off_gy, off_gz);
  } else {
    Serial.println("⚠️ CHUA CALIBRATE! Hay go 'cal' vao Serial de can chinh.");
  }
  prefs.end();
}

void performCalibration() {
  Serial.println("\n=== BAT DAU CALIBRATION ===");
  Serial.println("Giữ yên mạch trên mặt phẳng chuẩn trong 3 giây...");
  delay(3000);

  long sumAx=0, sumAy=0, sumAz=0;
  long sumGx=0, sumGy=0, sumGz=0;
  int samples = 2000;

  for (int i=0; i<samples; i++) {
    int16_t ax, ay, az, gx, gy, gz;
    mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
    sumAx += ax; sumAy += ay; sumAz += az;
    sumGx += gx; sumGy += gy; sumGz += gz;
    delay(2);
  }

  // Tính trung bình
  // Gia tốc Z cần trừ đi 16384 (1g) để tìm ra sai số
  int16_t new_ax = sumAx / samples;
  int16_t new_ay = sumAy / samples;
  int16_t new_az = (sumAz / samples) - 16384; 
  
  int16_t new_gx = sumGx / samples;
  int16_t new_gy = sumGy / samples;
  int16_t new_gz = sumGz / samples;

  // Lưu vào bộ nhớ
  prefs.begin("imu_calib", false); // Mở chế độ Ghi (Read-Write)
  prefs.putShort("ax", new_ax);
  prefs.putShort("ay", new_ay);
  prefs.putShort("az", new_az);
  prefs.putShort("gx", new_gx);
  prefs.putShort("gy", new_gy);
  prefs.putShort("gz", new_gz);
  prefs.putBool("done", true);
  prefs.end();

  // Cập nhật biến hiện tại luôn
  off_ax = new_ax; off_ay = new_ay; off_az = new_az;
  off_gx = new_gx; off_gy = new_gy; off_gz = new_gz;
  isCalibrated = true;

  Serial.println("✅ DA LUU THANH CONG! He thong se khoi dong lai...");
  delay(1000);
  ESP.restart(); // Reset lại để áp dụng sạch sẽ
}

// ... (Các hàm saveLevel, setLevel giữ nguyên) ...
void saveLevel() {
  prefs.begin("level", false);
  prefs.putFloat("roll", levelRoll);
  prefs.putFloat("pitch", levelPitch);
  prefs.putBool("valid", true);
  prefs.end();
}
void setLevel() {
  if (abs(roll) > 5 || abs(pitch) > 5) return;
  levelRoll = roll; levelPitch = pitch;
  levelSet = true;
  saveLevel();
  Serial.println("✅ LEVEL SET");
}
void loadLevel() {
  prefs.begin("level", true);
  levelSet = prefs.getBool("valid", false);
  if (levelSet) {
    levelRoll = prefs.getFloat("roll", 0);
    levelPitch = prefs.getFloat("pitch", 0);
  }
  prefs.end();
}

int normalize(int value) {
  int center = 2048;
  if (abs(value - center) < DEADZONE) return 0;
  return map(value, 0, 4095, -100, 100);
}

// ===== UPDATE IMU (Dùng biến offset load từ bộ nhớ) =====
void updateIMU() {
  int16_t ax_raw, ay_raw, az_raw;
  int16_t gx_raw, gy_raw, gz_raw;

  mpu.getMotion6(&ax_raw, &ay_raw, &az_raw, &gx_raw, &gy_raw, &gz_raw);

  // Trừ Offset đã load từ bộ nhớ
  float ax = ax_raw - off_ax;
  float ay = ay_raw - off_ay;
  float az = az_raw - off_az; // Z đã được xử lý để giữ lại 16384 khi calib

  float accRoll  = atan2(ay, az) * 180.0 / PI;
  float accPitch = atan2(-ax, sqrt(ay * ay + az * az)) * 180.0 / PI;

  float gyroRateX = (gx_raw - off_gx) / 131.0;
  float gyroRateY = (gy_raw - off_gy) / 131.0;

  unsigned long now = millis();
  dt = (now - lastTimeIMU) / 1000.0;
  lastTimeIMU = now;

  roll  = alpha * (roll  + gyroRateX * dt) + (1.0 - alpha) * accRoll;
  pitch = alpha * (pitch + gyroRateY * dt) + (1.0 - alpha) * accPitch;
}

float readTiltCompensatedHeading() {
  sensors_event_t event;
  mag.getEvent(&event);
  float rollRad = roll * PI / 180.0;
  float pitchRad = pitch * PI / 180.0;
  float Xh = event.magnetic.x * cos(pitchRad) + event.magnetic.z * sin(pitchRad);
  float Yh = event.magnetic.x * sin(rollRad) * sin(pitchRad) + event.magnetic.y * cos(rollRad) - event.magnetic.z * sin(rollRad) * cos(pitchRad);
  float heading = atan2(Yh, Xh);
  if (heading < 0) heading += 2 * PI;
  return heading * 180 / PI;
}

void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22);

  mpu.initialize();
  if (!mpu.testConnection()) {
    Serial.println("MPU Error"); while(1);
  }
  
  // 1. LOAD OFFSET TỪ BỘ NHỚ
  loadIMUCalibration();
  
  loadLevel(); // Load level set (chức năng chữ L cũ)

  if (!mag.begin()) { Serial.println("HMC5883L Error"); while(1); }
  gpsSerial.begin(GPS_BAUD, SERIAL_8N1, RXD2, TXD2);
  
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  while (WiFi.status() != WL_CONNECTED) delay(500);

  config.database_url = DATABASE_URL;
  config.signer.tokens.legacy_token = DATABASE_SECRET;
  Firebase.begin(&config, &auth);
  Firebase.reconnectWiFi(true);

  // Khởi tạo góc ban đầu nhanh
  int16_t ax, ay, az, gx, gy, gz;
  mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
  float start_ax = ax - off_ax;
  float start_ay = ay - off_ay;
  float start_az = az - off_az;
  roll = atan2(start_ay, start_az) * 180.0 / PI;
  pitch = atan2(-start_ax, sqrt(start_ay * start_ay + start_az * start_az)) * 180.0 / PI;

  lastTimeIMU = millis();
  Serial.println("System Ready. Type 'cal' to calibrate or 'L' to set level.");
}

void loop() {
  updateIMU();
  while (gpsSerial.available()) gps.encode(gpsSerial.read());

  if (millis() - lastSend > 1000) {
    lastSend = millis();
    int joyLY = normalize(analogRead(JOY_LEFT_Y));
    int joyRX = normalize(analogRead(JOY_RIGHT_X));
    
    Firebase.RTDB.setInt(&fbdo, "/drone/fb", joyLY);
    Firebase.RTDB.setInt(&fbdo, "/drone/lr", joyRX);

    if (gps.location.isValid()) {
      Firebase.RTDB.setFloat(&fbdo, "/drone/lat", gps.location.lat());
      Firebase.RTDB.setFloat(&fbdo, "/drone/lng", gps.location.lng());
    }

    headingDeg = readTiltCompensatedHeading();
    float rollOut = roll;
    float pitchOut = pitch;
    if (levelSet) { rollOut -= levelRoll; pitchOut -= levelPitch; }

    Firebase.RTDB.setFloat(&fbdo, "/drone/heading", headingDeg);
    Firebase.RTDB.setFloat(&fbdo, "/drone/roll", rollOut);
    Firebase.RTDB.setFloat(&fbdo, "/drone/pitch", pitchOut);
    
    Serial.printf("H:%.0f | R:%.2f | P:%.2f\n", headingDeg, rollOut, pitchOut);
  }

  // ===== XỬ LÝ LỆNH TỪ SERIAL =====
  if (Serial.available()) {
    String input = Serial.readStringUntil('\n');
    input.trim(); // Xóa khoảng trắng thừa

    if (input == "cal") {
      performCalibration(); // Chạy cân chỉnh và lưu
    }
    else if (input == "L" || input == "l") {
      setLevel(); // Set mốc cân bằng
    }
  }
}