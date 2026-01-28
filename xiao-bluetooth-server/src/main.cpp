#include <Arduino.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

// ===== BLE =====
BLEServer* pServer = nullptr;
BLECharacteristic* pCharacteristic = nullptr;
bool deviceConnected = false;
bool oldDeviceConnected = false;
unsigned long previousMillis = 0;
const long interval = 200;   // send at most 5 Hz (adjustable)

// Your UUIDs (keep server & client consistent)
#define SERVICE_UUID        "eeabaefc-3e38-4d9a-9172-823539b4c4d6"
#define CHARACTERISTIC_UUID "7df829f4-18f5-4475-bef0-87391170ac16"

// ===== HC-SR04 Pins =====
static const int TRIG_PIN = 3;   // Trig → GPIO3
static const int ECHO_PIN = 2;   // Echo → GPIO2 (⚠️ 通过分压/电平转换)


// ===== Sensor/DSP globals =====
float raw_cm = 0.0f;
float denoised_cm = 0.0f;

// Simple DSP: Exponential Moving Average (EMA) low-pass filter
// alpha: 0~1, smaller = smoother but slower response
static const float alpha = 0.2f;

// Read distance from HC-SR04 (returns cm; returns NAN on timeout)
float readDistanceCM() {
  // Trigger pulse
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  // Read echo pulse width (timeout to avoid blocking forever)
  // timeout 30ms ~ ~5m range; for indoor lab, 20-30ms is fine
  unsigned long duration = pulseIn(ECHO_PIN, HIGH, 30000UL);

  if (duration == 0) {
    return NAN; // timeout / no echo
  }

  // Speed of sound ~ 343m/s => 0.0343 cm/us
  float cm = (duration * 0.0343f) / 2.0f;
  return cm;
}

float emaFilter(float prev, float current) {
  if (isnan(prev)) return current;
  return (alpha * current) + ((1.0f - alpha) * prev);
}

class MyServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer* pServer) override {
    deviceConnected = true;
  }
  void onDisconnect(BLEServer* pServer) override {
    deviceConnected = false;
  }
};

void setup() {
  Serial.begin(115200);
  delay(800);
  Serial.println("Starting BLE Server + HC-SR04...");

  // ===== Sensor pin setup =====
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);

  // Initialize denoised value as NAN so first EMA sets it
  denoised_cm = NAN;

  // ===== BLE setup =====
  BLEDevice::init("ChuangXiao_BLE_Server");  // device name (unique!)
  pServer = BLEDevice::createServer();
  pServer->setCallbacks(new MyServerCallbacks());

  BLEService* pService = pServer->createService(SERVICE_UUID);

  pCharacteristic = pService->createCharacteristic(
    CHARACTERISTIC_UUID,
    BLECharacteristic::PROPERTY_READ |
    BLECharacteristic::PROPERTY_WRITE |
    BLECharacteristic::PROPERTY_NOTIFY
  );
  pCharacteristic->addDescriptor(new BLE2902());
  pCharacteristic->setValue("Server ready");

  pService->start();

  BLEAdvertising* pAdvertising = BLEDevice::getAdvertising();
  pAdvertising->addServiceUUID(SERVICE_UUID);
  pAdvertising->setScanResponse(true);
  pAdvertising->setMinPreferred(0x06);
  pAdvertising->setMinPreferred(0x12);
  pAdvertising->start();

  Serial.println("Advertising started.");
}

void loop() {
  // ===== 1) Read raw sensor data =====
  float cm = readDistanceCM();

  // If timeout, print and skip sending
  if (isnan(cm)) {
    Serial.println("Raw: timeout | Denoised: timeout");
  } else {
    raw_cm = cm;

    // ===== 2) DSP denoise =====
    denoised_cm = emaFilter(denoised_cm, raw_cm);

    // ===== 3) Print both raw & denoised =====
    Serial.print("Raw(cm): ");
    Serial.print(raw_cm, 1);
    Serial.print(" | Denoised(cm): ");
    Serial.println(denoised_cm, 1);
  }

  // ===== 4) Transmit over BLE only if denoised < 30 cm =====
  if (deviceConnected && !isnan(denoised_cm)) {
    unsigned long currentMillis = millis();
    if (currentMillis - previousMillis >= interval) {
      previousMillis = currentMillis;

      if (denoised_cm < 30.0f) {
        // Send a simple text payload (safe for lab)
        char payload[16];
        snprintf(payload, sizeof(payload), "%.1f", denoised_cm);

        pCharacteristic->setValue((uint8_t*)payload, strlen(payload));
        pCharacteristic->notify();

        Serial.print("BLE Notify (denoised cm) -> ");
        Serial.println(payload);
      }
    }
  }

  // ===== BLE reconnect handling (keep as your template) =====
  if (!deviceConnected && oldDeviceConnected) {
    delay(500);
    pServer->startAdvertising();
    Serial.println("Restart advertising");
    oldDeviceConnected = deviceConnected;
  }
  if (deviceConnected && !oldDeviceConnected) {
    oldDeviceConnected = deviceConnected;
  }

  delay(100); // sensor update rate
}
