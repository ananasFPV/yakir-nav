// Мінімальний парсер UBX для u-blox M10: NAV-PVT та SEC-SIG (детектор глушіння/спуфінгу).
// Розкладку SEC-SIG звірити з "u-blox M10 SPG 5.10 Interface Description" (UBX-21035062).
#pragma once
#include <Arduino.h>
struct Pvt { double lat, lon; float speed, headingDeg, hAcc, sAcc; uint8_t fixType, numSv; uint32_t iTow; };
struct Sec { uint8_t jamming;  // 0 невідомо, 1 немає, 2 попередження, 3 критично
             uint8_t spoofing; // 0 невідомо, 1 немає, 2 ознаки, 3 підтверджено
};
class UbxParser {
  uint8_t buf[128]; uint16_t len = 0, need = 0; uint8_t st = 0, cls = 0, id = 0;
  bool newPvt = false, newSec = false; Pvt p{}; Sec s{};
  static int32_t i32(const uint8_t* b) { return (int32_t)(b[0] | b[1] << 8 | b[2] << 16 | (uint32_t)b[3] << 24); }
  void handle() {
    if (cls == 0x01 && id == 0x07 && len >= 92) {          // NAV-PVT
      p.iTow = (uint32_t)i32(buf); p.fixType = buf[20]; p.numSv = buf[23];
      p.lon = i32(buf + 24) * 1e-7; p.lat = i32(buf + 28) * 1e-7;
      p.hAcc = (uint32_t)i32(buf + 40) / 1000.0f; p.speed = i32(buf + 60) / 1000.0f;
      p.headingDeg = i32(buf + 64) * 1e-5f; p.sAcc = (uint32_t)i32(buf + 68) / 1000.0f; newPvt = true;
    } else if (cls == 0x27 && id == 0x09 && len >= 4) {    // SEC-SIG v1
      s.jamming = (buf[1] >> 1) & 0x03; s.spoofing = (buf[3] >> 1) & 0x07; newSec = true;
    }
  }
public:
  void enableSecurityMessages(Stream& io) {
    // UBX-CFG-VALSET: CFG-MSGOUT-UBX_NAV_PVT_UART1=1, CFG-MSGOUT-UBX_SEC_SIG_UART1=1, CFG-RATE-MEAS=200 мс
    // TODO: зібрати пакет з контрольною сумою (ключі з Interface Description).
  }
  bool feed(uint8_t c) {
    static uint8_t ck_a, ck_b;
    switch (st) {
      case 0: st = (c == 0xB5); return false;
      case 1: st = (c == 0x62) ? 2 : 0; return false;
      case 2: cls = c; ck_a = c; ck_b = ck_a; st = 3; return false;
      case 3: id = c; ck_a += c; ck_b += ck_a; st = 4; return false;
      case 4: need = c; ck_a += c; ck_b += ck_a; st = 5; return false;
      case 5: need |= c << 8; ck_a += c; ck_b += ck_a; len = 0; st = need ? 6 : 7; return false;
      case 6: if (len < sizeof buf) buf[len] = c; len++; ck_a += c; ck_b += ck_a; if (len >= need) st = 7; return false;
      case 7: st = (c == ck_a) ? 8 : 0; return false;
      case 8: st = 0; if (c == ck_b && need <= sizeof buf) { handle(); return true; } return false;
    }
    st = 0; return false;
  }
  bool hasPvt() { bool r = newPvt; newPvt = false; return r; }
  bool hasSec() { bool r = newSec; newSec = false; return r; }
  const Pvt& pvt() const { return p; }
  const Sec& sec() const { return s; }
};
