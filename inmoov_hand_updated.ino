#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <ESP32Servo.h>

/* ================= CONFIG ================= */

#define NUM_SERVOS 5
#define STAGGER_DELAY_MS 25     // 20–30 ms = safe for MG995
#define MICRO_STAGGER_MS 5      // tiny stagger for live CV
#define DEADBAND 3              // degrees (kills jitter)

// LEDs
#define LED_GREEN 2
#define LED_RED   4

// BLE UUIDs
#define SERVICE_UUID        "12345678-1234-1234-1234-123456789012"
#define CHARACTERISTIC_UUID "abcdef12-3456-7890-abcd-ef1234567890"

// Servo pins (adjust if needed)
int servoPins[NUM_SERVOS] = {13, 12, 14, 27, 26};

// InMoov-safe limits (tuned)
int SERVO_MIN[NUM_SERVOS] = {10, 15, 20, 15, 10};
int SERVO_MAX[NUM_SERVOS] = {140, 150, 155, 145, 135};

Servo servos[NUM_SERVOS];

/* ================= STATE ================= */

bool bleConnected = false;
bool dataFlowing  = false;

unsigned long lastDataTime = 0;
unsigned long lastBlink    = 0;

bool greenBlinkState = false;
bool redBlinkState   = false;

// Track last positions to avoid jitter
int lastPos[NUM_SERVOS] = {0,0,0,0,0};

/* ================= SAFE SERVO HELPERS ================= */

void staggerCloseAll() {
  for (int i = 0; i < NUM_SERVOS; i++) {
    servos[i].write(SERVO_MAX[i]);
    lastPos[i] = SERVO_MAX[i];
    delay(STAGGER_DELAY_MS);
  }
}

void staggerOpenAll() {
  for (int i = 0; i < NUM_SERVOS; i++) {
    servos[i].write(SERVO_MIN[i]);
    lastPos[i] = SERVO_MIN[i];
    delay(STAGGER_DELAY_MS);
  }
}

void staggerOpenOneByOne() {
  for (int i = 0; i < NUM_SERVOS; i++) {
    servos[i].write(SERVO_MIN[i]);
    lastPos[i] = SERVO_MIN[i];
    delay(STAGGER_DELAY_MS);
  }
}

/* ================= BLE SERVER CALLBACK ================= */

class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer*) {
    bleConnected = true;
    dataFlowing = false;

    digitalWrite(LED_RED, LOW);
    digitalWrite(LED_GREEN, HIGH);

    Serial.println("BLE CONNECTED");
  }

  void onDisconnect(BLEServer*) {
    bleConnected = false;
    dataFlowing = false;

    digitalWrite(LED_GREEN, LOW);
    digitalWrite(LED_RED, HIGH);

    Serial.println("BLE DISCONNECTED");
    BLEDevice::startAdvertising();
  }
};

/* ================= BLE RX CALLBACK ================= */

class ServoCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* pChar) {

    lastDataTime = millis();
    dataFlowing = true;

    String rx = pChar->getValue().c_str();
    if (rx.length() == 0) return;

    Serial.println("RX: " + rx);

    /* ===== COMMAND MODE ===== */
    if (rx.startsWith("CMD:")) {

      // ---- SERVO TEST ----
      if (rx == "CMD:TEST") {
        staggerCloseAll();
        delay(300);
        staggerOpenAll();
      }

      // ---- OPEN ----
      else if (rx == "CMD:OPEN") {
        staggerOpenAll();
      }

      // ---- FIST ----
      else if (rx == "CMD:FIST") {
        staggerCloseAll();
      }

      // ---- CALIBRATION SEQUENCE ----
      else if (rx == "CMD:CAL_SEQ") {
        Serial.println("CALIBRATION SEQUENCE START");

        staggerCloseAll();
        delay(300);

        staggerOpenOneByOne();
        delay(300);

        staggerCloseAll();
        delay(300);

        staggerOpenAll();

        Serial.println("CALIBRATION SEQUENCE END");
      }

      return;
    }

    /* ===== LIVE CV DATA ===== */
    int v[NUM_SERVOS];
    if (sscanf(rx.c_str(), "%d,%d,%d,%d,%d",
               &v[0], &v[1], &v[2], &v[3], &v[4]) != NUM_SERVOS)
      return;

    for (int i = 0; i < NUM_SERVOS; i++) {
      v[i] = constrain(v[i], 0, 180);
      int mapped = map(v[i], 0, 180, SERVO_MIN[i], SERVO_MAX[i]);

      // Deadband + micro-stagger (prevents jitter & spikes)
      if (abs(mapped - lastPos[i]) > DEADBAND) {
        servos[i].write(mapped);
        lastPos[i] = mapped;
        delay(MICRO_STAGGER_MS);
      }
    }
  }
};

/* ================= SETUP ================= */

void setup() {
  Serial.begin(115200);

  pinMode(LED_GREEN, OUTPUT);
  pinMode(LED_RED, OUTPUT);

  digitalWrite(LED_GREEN, LOW);
  digitalWrite(LED_RED, HIGH);

  for (int i = 0; i < NUM_SERVOS; i++) {
    servos[i].attach(servoPins[i]);
    servos[i].write(SERVO_MIN[i]);
    lastPos[i] = SERVO_MIN[i];
  }

  BLEDevice::init("InMoov-Hand");

  BLEServer* server = BLEDevice::createServer();
  server->setCallbacks(new ServerCallbacks());

  BLEService* service = server->createService(SERVICE_UUID);
  BLECharacteristic* characteristic = service->createCharacteristic(
    CHARACTERISTIC_UUID,
    BLECharacteristic::PROPERTY_WRITE
  );

  characteristic->setCallbacks(new ServoCallbacks());
  service->start();

  BLEAdvertising* adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(SERVICE_UUID);
  adv->start();

  Serial.println("InMoov Hand BLE READY");
}

/* ================= LOOP ================= */

void loop() {
  unsigned long now = millis();

  if (bleConnected) {
    if (dataFlowing && (now - lastDataTime < 500)) {
      if (now - lastBlink > 120) {
        greenBlinkState = !greenBlinkState;
        digitalWrite(LED_GREEN, greenBlinkState);
        lastBlink = now;
      }
    } else {
      digitalWrite(LED_GREEN, HIGH);
      dataFlowing = false;
    }
    digitalWrite(LED_RED, LOW);
  } else {
    digitalWrite(LED_GREEN, LOW);
    if (now - lastBlink > 800) {
      redBlinkState = !redBlinkState;
      digitalWrite(LED_RED, redBlinkState);
      lastBlink = now;
    }
  }

  delay(20); // safe idle delay, does NOT affect BLE
}
