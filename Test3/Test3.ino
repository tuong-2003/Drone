#include <WiFi.h>
#include <Wire.h>
#include <Preferences.h>
#include <MPU6050.h>
#include <Adafruit_Sensor.h> // Chuẩn chung cho các cảm biến (HMC5883)
#include <Adafruit_HMC5883_U.h>
#include <TinyGPS++.h>
#include <Firebase_ESP_Client.h>

#define WIFI_SSID       "Ngoi Nha Dien Tu"
#define WIFI_PASSWORD   "62510200"

#define DATABASE_URL    "https://drone-63e7f-default-rtdb.firebaseio.com/"
#define DATABASE_SECRET "EDqwwgLrdfjpiZ1B78oqIQUNwWhlLu2irv2BuDdZ"

#define GPS_RX_PIN      16
#define GPS_TX_PIN      17
#define JOY_LEFT_Y      34
#define JOY_RIGHT_X     35
#define DEADZONE        200 // Vùng an toàn 400

// Thông số bộ lọc
#define FILTER_ALPHA    0.96  // 96% Gyro, 4% Accel

Preferences prefs;
MPU6050 mpu;
Adafruit_HMC5883_Unified mag = Adafruit_HMC5883_Unified(12345);
TinyGPSPlus gps;
HardwareSerial gpsSerial(2);

FirebaseData fbdo;
FirebaseAuth auth;
FirebaseConfig config;

// Biến Offset (Lưu trong Flash)
struct Config {
  int16_t ax, ay, az;
  int16_t gx, gy, gz;
  float mx, my, mz;
  float levelRoll, levelPitch;
  bool mpuCalibrated;
  bool magCalibrated;
  bool levelSet;
} calibData;

// Biến Trạng Thái Bay
float roll = 0, pitch = 0;
float heading = 0;
unsigned long lastTimeIMU = 0;
unsigned long lastTelemetry = 0;
float dt = 0;

// HÀM HỆ THỐNG
void loadConfig() {
  prefs.begin("drone_cfg", true); // Read-only
  prefs.getBytes("data", &calibData, sizeof(calibData));
  prefs.end();

  if (!calibData.mpuCalibrated) {
    Serial.println("CHƯA CALIBRATE MPU! Hãy gõ 'cal' để cân chỉnh.");
    memset(&calibData, 0, sizeof(calibData));
  } else {
    Serial.println("Đã load thông số Calib từ bộ nhớ.");
  }
}

void saveConfig() {
  prefs.begin("drone_cfg", false); // Read-Write
  prefs.putBytes("data", &calibData, sizeof(calibData));
  prefs.end();
  Serial.println("Đã lưu cấu hình vào Flash!");
}

int normalizeJoy(int value) {
  int center = 2048;
  if (abs(value - center) < DEADZONE) return 0;
  return map(value, 0, 4095, -100, 100);
}

// HÀM XỬ LÝ CẢM BIẾN (CORE)
void calibrateMPU() {
  Serial.println("\n=== ĐANG CÂN CHỈNH GYRO & ACCEL ===");
  Serial.println("GIỮ MẠCH NẰM YÊN TUYỆT ĐỐI TRONG 3 GIÂY...");
  delay(3000);

  long sAx=0, sAy=0, sAz=0, sGx=0, sGy=0, sGz=0;
  const int N = 2000;

  for(int i=0; i<N; i++) {
    int16_t ax, ay, az, gx, gy, gz;
    mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
    sAx += ax; sAy += ay; sAz += az;
    sGx += gx; sGy += gy; sGz += gz;
    delay(1);
  }

  // Tính Offset
  calibData.ax = sAx / N;
  calibData.ay = sAy / N;
  calibData.az = (sAz / N) - 16384; // Trừ trọng lực 1g (Giả sử chip mặt ngửa)
  calibData.gx = sGx / N;
  calibData.gy = sGy / N;
  calibData.gz = sGz / N;
  
  calibData.mpuCalibrated = true;
  saveConfig();
  Serial.println("MPU Calib xong! Đang khởi động lại...");
  delay(1000); ESP.restart();
}

void calibrateMag() {
  Serial.println("\n=== ĐANG CÂN CHỈNH LA BÀN ===");
  Serial.println("Hãy xoay Drone mọi hướng (vẽ số 8) trong 15 giây...");
  delay(2000);

  float minX=9999, maxX=-9999, minY=9999, maxY=-9999, minZ=9999, maxZ=-9999;
  unsigned long start = millis();

  while(millis() - start < 15000) {
    sensors_event_t event; mag.getEvent(&event);
    if(event.magnetic.x < minX) minX = event.magnetic.x;
    if(event.magnetic.x > maxX) maxX = event.magnetic.x;
    if(event.magnetic.y < minY) minY = event.magnetic.y;
    if(event.magnetic.y > maxY) maxY = event.magnetic.y;
    if(event.magnetic.z < minZ) minZ = event.magnetic.z;
    if(event.magnetic.z > maxZ) maxZ = event.magnetic.z;
    
    // In dấu chấm mỗi giây để báo hiệu
    if ((millis() - start) % 1000 < 20) Serial.print(".");
    delay(10);
  }

  calibData.mx = (minX + maxX) / 2;
  calibData.my = (minY + maxY) / 2;
  calibData.mz = (minZ + maxZ) / 2;
  calibData.magCalibrated = true;
  
  saveConfig();
  Serial.println("\nLa bàn Calib xong! Đang khởi động lại...");
  delay(1000); ESP.restart();
}

void setLevel() {
  if (abs(roll) > 10 || abs(pitch) > 10) {
    Serial.println("Quá nghiêng, không thể set level!"); return;
  }
  calibData.levelRoll = roll;
  calibData.levelPitch = pitch;
  calibData.levelSet = true;
  saveConfig();
  Serial.println("Đã lưu mốc cân bằng (Level Set).");
}

void updateIMU() {
  int16_t ax_raw, ay_raw, az_raw, gx_raw, gy_raw, gz_raw;
  mpu.getMotion6(&ax_raw, &ay_raw, &az_raw, &gx_raw, &gy_raw, &gz_raw);

  // Trừ Offset
  float ax = ax_raw - calibData.ax;
  float ay = ay_raw - calibData.ay;
  float az = az_raw - calibData.az;
  float gx = (gx_raw - calibData.gx) / 131.0;
  float gy = (gy_raw - calibData.gy) / 131.0;

  unsigned long now = millis();
  dt = (now - lastTimeIMU) / 1000.0;
  lastTimeIMU = now;

  float accRoll  = atan2(ay, az) * 180.0 / PI;
  float accPitch = atan2(-ax, sqrt(ay*ay + az*az)) * 180.0 / PI;

  roll  = FILTER_ALPHA * (roll + gx * dt) + (1.0 - FILTER_ALPHA) * accRoll;
  pitch = FILTER_ALPHA * (pitch + gy * dt) + (1.0 - FILTER_ALPHA) * accPitch;
}

void updateCompass() {
  sensors_event_t event; mag.getEvent(&event);
  
  float mx = event.magnetic.x - calibData.mx;
  float my = event.magnetic.y - calibData.my;
  float mz = event.magnetic.z - calibData.mz;

  // Tính Heading (Bù nghiêng)
  float rollRad = roll * PI / 180.0;
  float pitchRad = pitch * PI / 180.0;
  
  // Công thức chuẩn bù nghiêng
  float Xh = mx * cos(pitchRad) + mz * sin(pitchRad);
  float Yh = mx * sin(rollRad) * sin(pitchRad) + my * cos(rollRad) - mz * sin(rollRad) * cos(pitchRad);
  
  heading = atan2(Yh, Xh) * 180.0 / PI;
  
  // Từ trường địa lý (Magnetic Declination) tại Việt Nam khoảng -0.5 đến +0.5 độ
  // Không đáng kể, có thể bỏ qua hoặc cộng thêm nếu cần chính xác tuyệt đối.
  
  if(heading < 0) heading += 360;
}

void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22);
  Wire.setClock(400000); // I2C Fast Mode

  // 1. Khởi tạo cảm biến
  mpu.initialize();
  // QUAN TRỌNG: Set cứng dải đo để khớp với tính toán /131.0
  mpu.setFullScaleGyroRange(MPU6050_GYRO_FS_250);
  mpu.setFullScaleAccelRange(MPU6050_ACCEL_FS_2);

  if(!mpu.testConnection()) { Serial.println("❌ MPU6050 Lỗi!"); while(1); }
  if(!mag.begin()) { Serial.println("❌ HMC5883L Lỗi!"); while(1); }
  
  // 2. Load Cấu hình
  loadConfig();

  // 3. Khởi tạo GPS & WiFi
  gpsSerial.begin(9600, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
  
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("Connecting WiFi");
  while(WiFi.status() != WL_CONNECTED) { Serial.print("."); delay(500); }
  Serial.println(" OK!");

  config.database_url = DATABASE_URL;
  config.signer.tokens.legacy_token = DATABASE_SECRET;
  Firebase.begin(&config, &auth);
  Firebase.reconnectWiFi(true);

  // 4. Khởi tạo góc ban đầu (ĐÃ SỬA LỖI LOGIC)
  // Phải đọc dữ liệu thực tế tại thời điểm này, không dùng offset cũ để tính
  int16_t ax, ay, az, gx, gy, gz;
  mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
  
  // Trừ offset để có giá trị chuẩn
  float st_ax = ax - calibData.ax;
  float st_ay = ay - calibData.ay;
  float st_az = az - calibData.az;

  // Tính góc xuất phát chuẩn
  roll = atan2(st_ay, st_az) * 180.0 / PI;
  pitch = atan2(-st_ax, sqrt(st_ay*st_ay + st_az*st_az)) * 180.0 / PI;
  lastTimeIMU = millis();

  Serial.println("\nSYSTEM READY!");
  Serial.println("Gõ lệnh: 'cal' (MPU), 'calmag' (La bàn), 'setlevel' (Cân bằng)");
}

void loop() {
  // 1. LUÔN CHẠY: Cập nhật IMU & Đọc GPS liên tục (Không delay)
  updateIMU();
  while (gpsSerial.available()) gps.encode(gpsSerial.read());

  // 2. CHẠY ĐỊNH KỲ: Gửi Telemetry (Mỗi 100ms - Tốc độ cao)
  if (millis() - lastTelemetry > 100) { 
    lastTelemetry = millis();
    
    updateCompass(); // Đọc la bàn

    // --- KHAI BÁO BIẾN Ở ĐÂY (Sửa lỗi "not declared") ---
    // Tính toán góc hiển thị (Trừ đi góc lệch nếu đã cân bằng)
    float showRoll = roll - (calibData.levelSet ? calibData.levelRoll : 0);
    float showPitch = pitch - (calibData.levelSet ? calibData.levelPitch : 0);

    // In ra Serial để kiểm tra trên máy tính
    Serial.printf("Roll: %6.2f | Pitch: %6.2f | Head: %5.1f\n", showRoll, showPitch, heading);

    // --- TỐI ƯU GỬI FIREBASE (GỬI JSON 1 LẦN) ---
    if(WiFi.status() == WL_CONNECTED && Firebase.ready()) {
        FirebaseJson json;
        
        // Đóng gói tất cả vào 1 gói tin JSON duy nhất
        json.set("roll", showRoll);
        json.set("pitch", showPitch);
        json.set("heading", heading);
        
        // Chỉ gửi GPS nếu bắt được sóng (để tiết kiệm băng thông)
        if (gps.location.isValid()) {
            json.set("lat", gps.location.lat());
            json.set("lng", gps.location.lng());
        }

        // Gửi lệnh update 1 lần duy nhất vào node "/drone"
        // Lệnh updateNodeSilent giúp gửi nhanh hơn, không chờ phản hồi
        Firebase.RTDB.updateNodeSilent(&fbdo, "/drone", &json);
    }
  }

  // 3. XỬ LÝ LỆNH SERIAL (Để bạn gõ lệnh calib từ máy tính)
  if (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    if (cmd == "cal") calibrateMPU();
    else if (cmd == "calmag") calibrateMag();
    else if (cmd == "setlevel") setLevel();
  }
}