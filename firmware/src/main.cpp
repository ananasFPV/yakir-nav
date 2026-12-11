// ЯКІР: навігація авто при GPS-спуфінгу. Чернетка прошивки MVP (ESP32-S3).
// Потоки даних: OBD2/CAN (швидкість) + IMU (гіроскоп) + GNSS u-blox M10 (UBX) -> фільтр -> BLE -> застосунок.
// Статус: скелет архітектури; драйвер IMU та точні калібрування — наступний крок.
#include <Arduino.h>
#include <NimBLEDevice.h>
#include <Adafruit_NeoPixel.h>
#include "driver/twai.h"
#include "ubx.h"
#include "nav.h"

// ---- піни (узгодити зі схемою) ----
constexpr int PIN_CAN_TX = 4, PIN_CAN_RX = 5;
constexpr int PIN_GNSS_RX = 17, PIN_GNSS_TX = 18;
constexpr int PIN_LED = 38, PIN_BTN = 0, PIN_BUZ = 21;

Adafruit_NeoPixel leds(3, PIN_LED, NEO_GRB + NEO_KHZ800);
UbxParser ubx;
Navigator nav;
NimBLECharacteristic* chPos = nullptr;

// ---------- OBD2 по CAN (ISO 15765-4, 11 біт, 500 кбіт/с) ----------
bool canBegin() {
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)PIN_CAN_TX, (gpio_num_t)PIN_CAN_RX, TWAI_MODE_NORMAL);
  twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  return twai_driver_install(&g, &t, &f) == ESP_OK && twai_start() == ESP_OK;
}
void requestSpeed() {               // Mode 01, PID 0x0D — швидкість авто, км/год
  twai_message_t m = {};
  m.identifier = 0x7DF; m.data_length_code = 8;
  uint8_t d[8] = {0x02, 0x01, 0x0D, 0x55, 0x55, 0x55, 0x55, 0x55};
  memcpy(m.data, d, 8);
  twai_transmit(&m, pdMS_TO_TICKS(5));
}
void pollCan() {
  twai_message_t m;
  while (twai_receive(&m, 0) == ESP_OK) {
    if (m.identifier >= 0x7E8 && m.identifier <= 0x7EF && m.data[1] == 0x41 && m.data[2] == 0x0D)
      nav.onWheelSpeed(m.data[3] / 3.6f, millis());
  }
}

// ---------- IMU ICM-42688-P (SPI) ----------
// TODO: драйвер; поки що заглушка повертає 0. Частота 200 Гц, діапазон ±250 °/с.
bool imuRead(float& gz, float& ax) { gz = 0; ax = 0; return true; }

// ---------- індикація ----------
void showState(NavMode mode) {
  uint32_t c = mode == NavMode::GNSS_OK ? leds.Color(0, 60, 0)
             : mode == NavMode::SPOOFED_DR ? leds.Color(0, 0, 80) : leds.Color(80, 30, 0);
  for (int i = 0; i < 3; i++) leds.setPixelColor(i, c);
  leds.show();
}

void setup() {
  Serial.begin(115200);
  Serial1.begin(38400, SERIAL_8N1, PIN_GNSS_RX, PIN_GNSS_TX);
  ubx.enableSecurityMessages(Serial1);   // UBX-SEC-SIG + NAV-PVT 5 Гц
  leds.begin();
  pinMode(PIN_BTN, INPUT_PULLUP);
  if (!canBegin()) Serial.println("CAN: помилка запуску");
  NimBLEDevice::init("YAKIR");
  auto* srv = NimBLEDevice::createServer();
  auto* svc = srv->createService("6f9a0001-5b3c-4a8e-9a8b-79616b697200");
  chPos = svc->createCharacteristic("6f9a0002-5b3c-4a8e-9a8b-79616b697200", NIMBLE_PROPERTY::NOTIFY | NIMBLE_PROPERTY::READ);
  svc->start();
  NimBLEDevice::getAdvertising()->addServiceUUID(svc->getUUID());
  NimBLEDevice::getAdvertising()->start();
}

void loop() {
  static uint32_t tObd = 0, tImu = 0, tBle = 0;
  uint32_t now = millis();
  while (Serial1.available()) {
    if (ubx.feed(Serial1.read())) {
      if (ubx.hasPvt()) nav.onGnss(ubx.pvt(), now);
      if (ubx.hasSec()) nav.onSecurity(ubx.sec());
    }
  }
  if (now - tObd >= 50) { tObd = now; requestSpeed(); }     // 20 Гц запит
  pollCan();
  if (now - tImu >= 5) {                                    // 200 Гц
    float gz, ax; float dt = (now - tImu) / 1000.0f; tImu = now;
    if (imuRead(gz, ax)) nav.onImu(gz, ax, dt);
  }
  if (now - tBle >= 200) {                                  // 5 Гц на телефон
    tBle = now;
    NavOut o = nav.output();
    char buf[96];
    snprintf(buf, sizeof buf, "%.7f,%.7f,%.1f,%.1f,%d,%.0f", o.lat, o.lon, o.headingDeg, o.speed, (int)o.mode, o.sigmaM);
    chPos->setValue((uint8_t*)buf, strlen(buf)); chPos->notify();
    showState(o.mode);
  }
}
