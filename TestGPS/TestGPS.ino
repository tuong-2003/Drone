#include <WiFi.h>
#include <TinyGPS++.h>
#include <Firebase_ESP_Client.h>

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

unsigned long lastSend = 0;

TinyGPSPlus gps;
HardwareSerial gpsSerial(2);

int normalize(int value) {
  int center = 2048;
  if (abs(value - center) < DEADZONE) return 0;
  return map(value, 0, 4095, -100, 100);
}

void setup() {
  Serial.begin(115200);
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

  //Serial.printf("FB: %d | LR: %d\n", forwardBackward, leftRight);

  /* ===== GỬI FIREBASE MỖI 500ms ===== */
  if (millis() - lastSend > 1000) {
    lastSend = millis();

    // Gửi joystick
    Firebase.RTDB.setInt(&fbdo, "/drone/fb", forwardBackward);
    Firebase.RTDB.setInt(&fbdo, "/drone/lr", leftRight);

    // Gửi GPS nếu hợp lệ
    if (gps.location.isUpdated()) {
      Firebase.RTDB.setFloat(&fbdo, "/drone/lat", gps.location.lat());
      Firebase.RTDB.setFloat(&fbdo, "/drone/lng", gps.location.lng());
    }
  }
}

