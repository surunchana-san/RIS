/*
 * ====================================================
 * COFFIN SLEEP RITUAL - Merged System (ESP32 Single Board)
 * Sensors: DHT11 | MAX30102 | MPU-6050
 * Output: Serial Monitor & WebSocket Dashboard
 * ====================================================
 */

#include <Wire.h>
#include <DHT.h>
#include <MAX30105.h>         
#include <heartRate.h>        
#include <spo2_algorithm.h>   
#include <MPU6050_light.h>    
#include <ArduinoJson.h>      
#include <WiFi.h>
#include <WebSocketsServer.h>

// ─── WiFi CONFIG ────────────────────────────────────
const char* WIFI_SSID     = "ilovegaes";
const char* WIFI_PASSWORD = "tim13579";
WebSocketsServer webSocket(81);

// ─── PIN DEFINITIONS ───────────────────────────────
#define DHT_PIN      4        // DHT11 data pin
#define DHT_TYPE     DHT11
#define SDA_PIN      21       
#define SCL_PIN      22       

// ─── SENSOR OBJECTS ────────────────────────────────
DHT        dht(DHT_PIN, DHT_TYPE);
MAX30105   particleSensor;
MPU6050    mpu(Wire);

// ─── MAX30102 BUFFERS ───────────────────────────────
#define BUFFER_LENGTH  100
uint32_t irBuffer[BUFFER_LENGTH];
uint32_t redBuffer[BUFFER_LENGTH];
int32_t  spo2;
int8_t   validSPO2;
int32_t  heartRate;
int8_t   validHeartRate;

// ─── TIMING ────────────────────────────────────────
unsigned long lastSendTime    = 0;
unsigned long lastMPUTime     = 0;
const unsigned long SEND_INTERVAL = 2000;   
const unsigned long MPU_INTERVAL  = 100;    

// ─── MPU MOTION STATE ──────────────────────────────
float accelX, accelY, accelZ;
float gyroX, gyroY, gyroZ;
float angleX, angleY;
bool motionDetected = false;
float motionThreshold = 1.5; 

// ─── WEBSOCKET EVENT HANDLER ───────────────────────
void webSocketEvent(uint8_t num, WStype_t type, uint8_t* payload, size_t length) {
  if (type == WStype_CONNECTED) {
    Serial.printf("[WS] Client #%u connected\n", num);
  }
}

// ─── SETUP ─────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  Wire.begin(SDA_PIN, SCL_PIN);
  pinMode(2, OUTPUT); // ไฟ LED บนบอร์ด (ขา 2)

  Serial.println(F("\n[COFFIN] Initializing System..."));

  // 1. เชื่อมต่อ WiFi (จุดที่เพิ่มเข้ามา)
  Serial.print(F("[WiFi] Connecting to "));
  Serial.println(WIFI_SSID);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
    digitalWrite(2, !digitalRead(2)); // ไฟกระพริบระหว่างรอ
  }
  digitalWrite(2, HIGH); // ไฟติดค้างเมื่อต่อติด
  Serial.println(F("\n[WiFi] Connected!"));
  Serial.print(F("[WiFi] IP Address: "));
  Serial.println(WiFi.localIP());

  // 2. เริ่ม WebSocket Server (จุดที่เพิ่มเข้ามา)
  webSocket.begin();
  webSocket.onEvent(webSocketEvent);
  Serial.println(F("[WS] WebSocket server started on port 81"));

  // 3. เริ่มเซนเซอร์ต่างๆ
  dht.begin();
  if (!particleSensor.begin(Wire, I2C_SPEED_FAST)) {
    Serial.println(F("[MAX30102] ERROR: Not found!"));
    while (1);
  }
  particleSensor.setup();
  
  byte status = mpu.begin();
  if (status != 0) {
    Serial.println(F("[MPU6050] ERROR!"));
    while (1);
  }
  Serial.println(F("[MPU6050] Calibrating..."));
  mpu.calcOffsets(true, true);

  fillMAX30102Buffer();
  Serial.println(F("[COFFIN] All systems ready."));
}

// ─── LOOP ──────────────────────────────────────────
void loop() {
  webSocket.loop(); // สำคัญมาก: ต้องรันเพื่อให้ WiFi ทำงานตลอดเวลา

  unsigned long now = millis();

  if (now - lastMPUTime >= MPU_INTERVAL) {
    mpu.update();
    accelX = mpu.getAccX();
    accelY = mpu.getAccY();
    accelZ = mpu.getAccZ();
    angleX = mpu.getAngleX();
    angleY = mpu.getAngleY();
    float totalAccel = sqrt(accelX*accelX + accelY*accelY + accelZ*accelZ);
    motionDetected = (abs(totalAccel - 1.0) > motionThreshold * 0.1);
    lastMPUTime = now;
  }

  updateMAX30102();

  if (now - lastSendTime >= SEND_INTERVAL) {
    sendSensorData();
    lastSendTime = now;
  }
}

// ─── ฟังก์ชันอื่นๆ คงเดิม แต่ปรับปรุงการส่งข้อมูล ───────

void fillMAX30102Buffer() {
  for (byte i = 0; i < BUFFER_LENGTH; i++) {
    while (!particleSensor.available()) particleSensor.check();
    redBuffer[i] = particleSensor.getRed();
    irBuffer[i]  = particleSensor.getIR();
    particleSensor.nextSample();
  }
  maxim_heart_rate_and_oxygen_saturation(irBuffer, BUFFER_LENGTH, redBuffer, &spo2, &validSPO2, &heartRate, &validHeartRate);
}

void updateMAX30102() {
  for (byte i = 25; i < BUFFER_LENGTH; i++) {
    redBuffer[i - 25] = redBuffer[i];
    irBuffer[i - 25]  = irBuffer[i];
  }
  for (byte i = 75; i < BUFFER_LENGTH; i++) {
    while (!particleSensor.available()) particleSensor.check();
    redBuffer[i] = particleSensor.getRed();
    irBuffer[i]  = particleSensor.getIR();
    particleSensor.nextSample();
  }
  maxim_heart_rate_and_oxygen_saturation(irBuffer, BUFFER_LENGTH, redBuffer, &spo2, &validSPO2, &heartRate, &validHeartRate);
}

void sendSensorData() {
  float temp = dht.readTemperature();
  float humidity = dht.readHumidity();
  int bpm = (validHeartRate && heartRate > 20 && heartRate < 255) ? heartRate : 0;
  int spo2v = (validSPO2 && spo2 > 70 && spo2 <= 100) ? spo2 : 0;
  bool fingerOn = (irBuffer[BUFFER_LENGTH - 1] > 50000);

  StaticJsonDocument<768> doc; // เพิ่มขนาดเล็กน้อยให้ครอบคลุม
  doc["ts"] = millis();
  doc["ip"] = WiFi.localIP().toString(); // ส่ง IP ไปโชว์ที่หน้าเว็บด้วย

  JsonObject dhtObj = doc.createNestedObject("dht11");
  dhtObj["temp"] = isnan(temp) ? -999 : temp;
  dhtObj["humidity"] = isnan(humidity) ? -999 : humidity;

  JsonObject maxObj = doc.createNestedObject("max30102");
  maxObj["bpm"] = bpm;
  maxObj["spo2"] = spo2v;
  maxObj["finger"] = fingerOn;

  JsonObject mpuObj = doc.createNestedObject("mpu6050");
  mpuObj["ax"] = accelX; mpuObj["ay"] = accelY; mpuObj["az"] = accelZ;
  mpuObj["angX"] = angleX; mpuObj["angY"] = angleY;
  mpuObj["motion"] = motionDetected;

  // ส่งออกทาง Serial (สำหรับดูผ่านคอม)
  serializeJson(doc, Serial);
  Serial.println();

  // ส่งออกทาง WebSocket (สำหรับส่งเข้าหน้า Dashboard)
  String jsonOutput;
  serializeJson(doc, jsonOutput);
  webSocket.broadcastTXT(jsonOutput);
}