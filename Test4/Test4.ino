#include <WiFi.h>
#include <Wire.h>
#include <Preferences.h>
#include <MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_HMC5883_U.h>
#include <TinyGPS++.h>
#include <Firebase_ESP_Client.h>
#include <ESP32Servo.h>

#define WIFI_SSID       "Ngoi Nha Dien Tu"
#define WIFI_PASSWORD   "62510200"
#define DATABASE_URL    "https://drone-63e7f-default-rtdb.firebaseio.com/"
#define DATABASE_SECRET "EDqwwgLrdfjpiZ1B78oqIQUNwWhlLu2irv2BuDdZ"

#define GPS_RX_PIN      16
#define GPS_TX_PIN      17
#define DEADZONE        200

// Cấu hình chân ESC (Quad-X)
#define ESC_FL_PIN 18   
#define ESC_FR_PIN 13   
#define ESC_RR_PIN 15   
#define ESC_RL_PIN 23   

// Cấu hình tốc độ ESC
#define ESC_MIN 1450    
#define ESC_MAX 2000    

// [QUAN TRỌNG] Thêm volatile cho các biến chia sẻ giữa 2 luồng
volatile int baseThrottle = 1000; 
volatile bool motorArmed = false;

// ================= PID CONFIG =================
float kp = 2.5;
float ki = 0.02;
float kd = 0.1;
float kp_yaw = 3.0;     

float pidRoll, pidPitch, pidYaw;
float iRoll = 0, iPitch = 0;
float lastRollMeas = 0, lastPitchMeas = 0;

#define PID_LIMIT 200   
#define I_LIMIT   100   

// ================= BIẾN HỆ THỐNG =================
Servo escFL, escFR, escRR, escRL;

// Biến điều khiển từ App (Core 0 nhận, Core 1 thực hiện)
int targetFB = 0; 
int targetLR = 0; 
int targetUD = 0; 
volatile float setpointRoll = 0;
volatile float setpointPitch = 0;

// Biến Hiển thị (Core 1 tính -> Core 0 gửi lên App)
volatile float showRoll = 0;
volatile float showPitch = 0;
volatile float showHeading = 0;

#define FILTER_ALPHA    0.96

Preferences prefs;
MPU6050 mpu;
Adafruit_HMC5883_Unified mag = Adafruit_HMC5883_Unified(12345);
TinyGPSPlus gps;
HardwareSerial gpsSerial(2);

FirebaseData fbdo;
FirebaseData fbControl; 
FirebaseAuth auth;
FirebaseConfig config;

struct Config {
  int16_t ax, ay, az;
  int16_t gx, gy, gz;
  float mx, my, mz;
  float levelRoll, levelPitch;
  bool mpuCalibrated;
  bool magCalibrated;
  bool levelSet;
} calibData;

// Trạng thái bay
float roll = 0, pitch = 0;
float heading = 0;
unsigned long lastTimeIMU = 0;
unsigned long lastTelemetry = 0;
float dt = 0;

// Khai báo nguyên mẫu hàm
void calibrateMPU(); 
void calibrateMag();
void setLevel(); 

// ==================== CÁC HÀM HỆ THỐNG (GIỮ NGUYÊN) ====================
void armESC() {
  Serial.println(">>> START ARMING (MỞ KHÓA ESC)...");
  escFL.writeMicroseconds(1000);
  escFR.writeMicroseconds(1000);
  escRR.writeMicroseconds(1000);
  escRL.writeMicroseconds(1000);
  delay(4000); 
  motorArmed = true;
  Serial.println("ARMED SUCCESS! (ĐỘNG CƠ ĐÃ QUAY)");
}

float computePID(float setpoint, float measured, float &iTerm, float &lastInput) {
  float error = setpoint - measured;
  iTerm += error * dt;
  iTerm = constrain(iTerm, -I_LIMIT, I_LIMIT); 
  float dTerm = (measured - lastInput) / dt;
  lastInput = measured;    
  float output = kp * error + ki * iTerm - kd * dTerm; 
  return constrain(output, -PID_LIMIT, PID_LIMIT);
}

void updateMotors() {
  if (!motorArmed) return;

  if (baseThrottle < 1100) {
    pidRoll = 0; pidPitch = 0; pidYaw = 0;
    iRoll = 0; iPitch = 0; 
    escFL.writeMicroseconds(1000);
    escFR.writeMicroseconds(1000);
    escRR.writeMicroseconds(1000);
    escRL.writeMicroseconds(1000);
    return; 
  }

  pidRoll  = computePID(setpointRoll, roll,  iRoll,  lastRollMeas);
  pidPitch = computePID(setpointPitch, pitch, iPitch, lastPitchMeas);

  float gyroZ = (mpu.getRotationZ() - calibData.gz) / 131.0;
  pidYaw = kp_yaw * (0 - gyroZ);
  pidYaw = constrain(pidYaw, -50, 50);

  int mFL = baseThrottle + pidPitch + pidRoll - pidYaw;
  int mFR = baseThrottle + pidPitch - pidRoll + pidYaw;
  int mRR = baseThrottle - pidPitch - pidRoll - pidYaw;
  int mRL = baseThrottle - pidPitch + pidRoll + pidYaw;

  mFL = constrain(mFL, ESC_MIN + 20, ESC_MAX);
  mFR = constrain(mFR, ESC_MIN + 20, ESC_MAX);
  mRR = constrain(mRR, ESC_MIN + 20, ESC_MAX);
  mRL = constrain(mRL, ESC_MIN + 20, ESC_MAX);

  escFL.writeMicroseconds(mFL);
  escFR.writeMicroseconds(mFR);
  escRR.writeMicroseconds(mRR);
  escRL.writeMicroseconds(mRL);
}

// ==================== CÁC HÀM CẢM BIẾN & CALIB (GIỮ NGUYÊN) ====================

void loadConfig() {
  prefs.begin("drone_cfg", true);
  prefs.getBytes("data", &calibData, sizeof(calibData));
  prefs.end();
  if (!calibData.mpuCalibrated) memset(&calibData, 0, sizeof(calibData));
}

void saveConfig() {
  prefs.begin("drone_cfg", false);
  prefs.putBytes("data", &calibData, sizeof(calibData));
  prefs.end();
}

// HÀM ĐỌC LỆNH TỪ FIREBASE
void readControl() {
  if (WiFi.status() == WL_CONNECTED && Firebase.ready()) {
    
    if (Firebase.RTDB.getInt(&fbControl, "/drone/fb")) targetFB = fbControl.intData();
    if (Firebase.RTDB.getInt(&fbControl, "/drone/lr")) targetLR = fbControl.intData();
    
    if (Firebase.RTDB.getInt(&fbControl, "/drone/ud")) {
       targetUD = fbControl.intData();
       if (targetUD < 5) {
          baseThrottle = 1000;
       } else {
          baseThrottle = map(targetUD, 5, 100, 1100, 1800);
       }
    }

    setpointPitch = map(targetFB, -100, 100, -20, 20); 
    setpointRoll  = map(targetLR, -100, 100, -20, 20);

    // XỬ LÝ LỆNH CALIB TỪ APP
    if (Firebase.RTDB.getInt(&fbControl, "/drone/cal")) {
      int calCmd = fbControl.intData();
      if (calCmd == 1) {
        Serial.println("\n>>> NHẬN LỆNH CALIB TỪ APP! <<<");
        baseThrottle = 1000; 
        escFL.writeMicroseconds(1000);
        escFR.writeMicroseconds(1000);
        escRR.writeMicroseconds(1000);
        escRL.writeMicroseconds(1000);
        
        Firebase.RTDB.setInt(&fbControl, "/drone/cal", 0);
        delay(200); 
        calibrateMPU(); 
      }
    }
  }
}

void calibrateMPU() {
  Serial.println(">>> CALIBRATING MPU...");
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
  calibData.ax = sAx / N;
  calibData.ay = sAy / N;
  calibData.az = (sAz / N) - 16384; 
  calibData.gx = sGx / N;
  calibData.gy = sGy / N;
  calibData.gz = sGz / N;
  calibData.mpuCalibrated = true;
  saveConfig();
  Serial.println("MPU DONE! Restarting...");
  delay(1000); ESP.restart();
}

void calibrateMag() {
  Serial.println(">>> CALIBRATING MAG...");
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
    if ((millis() - start) % 1000 < 20) Serial.print(".");
    delay(10);
  }
  calibData.mx = (minX + maxX) / 2;
  calibData.my = (minY + maxY) / 2;
  calibData.mz = (minZ + maxZ) / 2;
  calibData.magCalibrated = true;
  saveConfig();
  Serial.println("MAG DONE! Restarting...");
  delay(1000); ESP.restart();
}

void setLevel() {
  if (abs(roll) > 10 || abs(pitch) > 10) {
    Serial.println("Quá nghiêng! Hãy đặt phẳng hơn."); return;
  }
  calibData.levelRoll = roll;
  calibData.levelPitch = pitch;
  calibData.levelSet = true;
  saveConfig();
  Serial.println("Level Set Saved!");
}

void updateIMU() {
  int16_t ax_raw, ay_raw, az_raw, gx_raw, gy_raw, gz_raw;
  mpu.getMotion6(&ax_raw, &ay_raw, &az_raw, &gx_raw, &gy_raw, &gz_raw);
  float ax = ax_raw - calibData.ax;
  float ay = ay_raw - calibData.ay;
  float az = az_raw - calibData.az;
  float gx = (gx_raw - calibData.gx) / 131.0;
  float gy = (gy_raw - calibData.gy) / 131.0;
  
  unsigned long now = micros(); // Dùng micros cho chính xác
  dt = (now - lastTimeIMU) / 1000000.0;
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
  float rollRad = roll * PI / 180.0;
  float pitchRad = pitch * PI / 180.0;
  float Xh = mx * cos(pitchRad) + mz * sin(pitchRad);
  float Yh = mx * sin(rollRad) * sin(pitchRad) + my * cos(rollRad) - mz * sin(rollRad) * cos(pitchRad);
  heading = atan2(Yh, Xh) * 180.0 / PI;
  if(heading < 0) heading += 360;
  
  // Cập nhật biến hiển thị
  showHeading = heading;
}

// =========================================================================
// [QUAN TRỌNG] TASK 1: NHIỆM VỤ BAY (CORE 1)
// Chạy PID và Motor, ưu tiên cao nhất, không bị WiFi làm phiền
// =========================================================================
void TaskFlight(void *pvParameters) {
  lastTimeIMU = micros();
  for (;;) { 
    // 1. Đọc cảm biến
    updateIMU(); 

    // 2. Tính toán PID và xuất xung ra Motor
    updateMotors();
    
    // 3. Cập nhật biến hiển thị để Task kia gửi đi
    showRoll = roll - (calibData.levelSet ? calibData.levelRoll : 0);
    showPitch = pitch - (calibData.levelSet ? calibData.levelPitch : 0);
    
    // 4. Delay 2ms để giữ nhịp 500Hz ổn định
    vTaskDelay(2 / portTICK_PERIOD_MS);
  }
}

// =========================================================================
// [QUAN TRỌNG] TASK 2: NHIỆM VỤ GIAO TIẾP (CORE 0)
// Chạy WiFi, Firebase, GPS. Dù có lag cũng không ảnh hưởng việc bay
// =========================================================================
void TaskComm(void *pvParameters) {
  for (;;) {
     // 1. Đọc GPS liên tục
     while (gpsSerial.available()) gps.encode(gpsSerial.read());
     
     // 2. Xử lý Firebase mỗi 60ms
     static unsigned long lastTele = 0;
     if (millis() - lastTele > 60) {
        lastTele = millis();
        
        updateCompass(); // Đọc la bàn
        readControl();   // Đọc lệnh từ App (Hàm readControl cũ của bạn)

        // Gửi dữ liệu lên App
        if(WiFi.status() == WL_CONNECTED && Firebase.ready()) {
            FirebaseJson json;
            json.set("roll", showRoll);
            json.set("pitch", showPitch);
            json.set("heading", showHeading);
            json.set("throttle", baseThrottle); 
            if (gps.location.isValid()) {
                json.set("lat", gps.location.lat());
                json.set("lng", gps.location.lng());
            }
            Firebase.RTDB.updateNodeSilent(&fbdo, "/drone", &json);
        }
     }
     
     // Nhường CPU 10ms cho các tác vụ WiFi ngầm
     vTaskDelay(10 / portTICK_PERIOD_MS); 
  }
}

// ==================== SETUP & LOOP ====================

void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22);
  Wire.setClock(400000); 

  mpu.initialize();
  mpu.setDLPFMode(MPU6050_DLPF_BW_42);
  mpu.setFullScaleGyroRange(MPU6050_GYRO_FS_250);
  mpu.setFullScaleAccelRange(MPU6050_ACCEL_FS_2);
  if(!mpu.testConnection()) { Serial.println("❌ MPU Fail!"); while(1); }
  if(!mag.begin()) { Serial.println("❌ MAG Fail!"); while(1); }
  
  loadConfig(); 

  gpsSerial.begin(9600, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("WiFi");
  while(WiFi.status() != WL_CONNECTED) { Serial.print("."); delay(500); }
  Serial.println(" OK!");

  config.database_url = DATABASE_URL;
  config.signer.tokens.legacy_token = DATABASE_SECRET;
  Firebase.begin(&config, &auth);
  Firebase.reconnectWiFi(true);

  // Khởi tạo giá trị ban đầu cho IMU
  int16_t ax, ay, az, gx, gy, gz;
  mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
  float st_ax = ax - calibData.ax;
  float st_ay = ay - calibData.ay;
  float st_az = az - calibData.az;
  roll = atan2(st_ay, st_az) * 180.0 / PI;
  pitch = atan2(-st_ax, sqrt(st_ay*st_ay + st_az*st_az)) * 180.0 / PI;
  lastTimeIMU = millis();

  Serial.println("SYSTEM READY!");
  
  escFL.attach(ESC_FL_PIN, 1000, 2000);
  escFR.attach(ESC_FR_PIN, 1000, 2000);
  escRR.attach(ESC_RR_PIN, 1000, 2000);
  escRL.attach(ESC_RL_PIN, 1000, 2000);

  armESC(); 

  // ============================================================
  // KÍCH HOẠT ĐA LUỒNG (QUAN TRỌNG NHẤT)
  // ============================================================
  
  // 1. Task Bay: Ép vào CORE 1 (Core chạy nhanh) - Ưu tiên 5 (Cao nhất)
  xTaskCreatePinnedToCore(TaskFlight, "Flight", 8192, NULL, 5, NULL, 1);

  // 2. Task Giao tiếp: Ép vào CORE 0 (Core phụ) - Ưu tiên 1 (Thấp)
  xTaskCreatePinnedToCore(TaskComm, "Comm", 8192, NULL, 1, NULL, 0);
}

void loop() {
  // Loop để trống hoàn toàn vì đã chia việc cho 2 Task trên rồi.
  // Xóa task này đi để giải phóng tài nguyên.
  vTaskDelete(NULL); 
}