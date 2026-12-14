#include <Wire.h>
#include <math.h>
#include <WiFi.h>
#include <WiFiUdp.h>

// ESP32 tự phát WiFi; laptop nối vào WiFi này rồi chạy imu_udp_logger.py ở chế độ UDP.
// Laptop gửi "HELLO" đến 192.168.4.1:4210 mỗi giây, ESP32 gửi dữ liệu lại đúng địa chỉ đó.
// Mỗi dòng dữ liệu: seq,t_us,roll,pitch,gX,gY,gZ,angZ,satZ
const char* ssid = "tuan";
const char* password = "Tuan2501";
const int udpPort = 4210;

const int ICM20602_ADDR = 0x69;
const uint32_t SAMPLE_US = 2000;          // đọc cảm biến và tích phân gZ ở 500 Hz
const int SEND_EVERY = 10;                // gửi dữ liệu ở 50 Hz
const uint32_t CLIENT_TIMEOUT_MS = 5000;  // quá lâu không có HELLO -> ngừng gửi UDP

WiFiUDP udp;
IPAddress clientIP;
uint16_t clientPort = 0;
uint32_t lastHelloMs = 0;

float aX, aY, aZ, gX, gY, gZ, roll, pitch;
double angZ = 0;
uint32_t satZ = 0, seq = 0, lastSampleUs = 0;
int sampleCount = 0;

void writeReg(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(ICM20602_ADDR);
  Wire.write(reg); Wire.write(value);
  Wire.endTransmission(true);
}

bool readIMU() {
  Wire.beginTransmission(ICM20602_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  if (Wire.requestFrom(ICM20602_ADDR, 14, true) != 14) return false;

  uint8_t b[14];
  for (int i = 0; i < 14; i++) b[i] = Wire.read();
  int16_t accelX = (b[0] << 8) | b[1];
  int16_t accelY = (b[2] << 8) | b[3];
  int16_t accelZ = (b[4] << 8) | b[5];
  int16_t gyroX = (b[8] << 8) | b[9];
  int16_t gyroY = (b[10] << 8) | b[11];
  int16_t gyroZ = (b[12] << 8) | b[13];

  aX = accelX / 16384.0; aY = accelY / 16384.0; aZ = accelZ / 16384.0;
  gX = gyroX / 131.0;    gY = gyroY / 131.0;    gZ = gyroZ / 131.0;
  if (gyroZ == 32767 || gyroZ == -32768) satZ++;
  return true;
}

void checkHello() {
  if (udp.parsePacket() > 0) {
    clientIP = udp.remoteIP();
    clientPort = udp.remotePort();
    lastHelloMs = millis();
    udp.flush();  // bỏ nội dung HELLO; còn dữ liệu chưa đọc thì parsePacket() luôn trả về 0
  }
}

void sendData() {
  roll  = atan2(aY, aZ) * 180.0 / PI;
  pitch = atan2(-aX, sqrt(aY * aY + aZ * aZ)) * 180.0 / PI;

  char packet[128];
  snprintf(packet, sizeof(packet), "%lu,%lu,%.2f,%.2f,%.2f,%.2f,%.2f,%.3f,%lu",
           (unsigned long)seq++, (unsigned long)lastSampleUs, roll, pitch, gX, gY, gZ, angZ, (unsigned long)satZ);

  if (clientPort != 0 && millis() - lastHelloMs < CLIENT_TIMEOUT_MS) {
    udp.beginPacket(clientIP, clientPort);
    udp.print(packet);
    udp.endPacket();
  }
  Serial.println(packet);
}

void setup() {
  Serial.begin(115200);

  WiFi.mode(WIFI_AP);
  if (WiFi.softAP(ssid, password)) {
    Serial.println("\nDa phat WiFi. IP ESP32: " + WiFi.softAPIP().toString());
  } else {
    Serial.println("\nLoi: khong phat duoc WiFi");
  }
  udp.begin(udpPort);

  Wire.begin(21, 22);
  Wire.setClock(400000);
  writeReg(0x6B, 0x00);  // thoát chế độ ngủ
  delay(100);
  writeReg(0x1A, 0x01);  // lọc thông thấp gyro 176 Hz, tốc độ nội 1 kHz
  writeReg(0x19, 0x01);  // chia 2 -> cảm biến xuất mẫu 500 Hz
  lastSampleUs = micros();
}

void loop() {
  uint32_t now = micros();
  if (now - lastSampleUs < SAMPLE_US) return;
  if (!readIMU()) return;

  angZ += gZ * (now - lastSampleUs) * 1e-6;
  lastSampleUs = now;

  if (++sampleCount >= SEND_EVERY) {
    sampleCount = 0;
    checkHello();
    sendData();
  }
}
