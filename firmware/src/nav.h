// Навігатор: перевірка достовірності GNSS + рахування позиції без GPS (dead reckoning).
#pragma once
#include <math.h>
#include "ubx.h"
enum class NavMode : uint8_t { GNSS_OK = 0, SUSPECT = 1, SPOOFED_DR = 2 };
struct NavOut { double lat, lon; float headingDeg, speed, sigmaM; NavMode mode; };

class Navigator {
  // стан у локальній системі ENU відносно останньої довіреної точки
  double lat0 = 50.45, lon0 = 30.52; float e = 0, n = 0, hdg = 0, v = 0;
  float gyroBias = 0, scale = 1.0f, sigma = 5; uint32_t stillMs = 0, lastWheel = 0;
  NavMode mode = NavMode::GNSS_OK; int badCount = 0, goodCount = 0;
  Pvt lastGood{}; bool haveGood = false;
  static constexpr float R = 6371000.0f;
  // Україна приблизно: 44..52.5 пн. ш., 22..40.5 сх. д.
  static bool insideUkraine(double la, double lo) { return la > 44 && la < 52.5 && lo > 22 && lo < 40.5; }
public:
  void onSecurity(const Sec& s) { if (s.spoofing >= 2 || s.jamming >= 3) badCount += 5; }
  void onGnss(const Pvt& p, uint32_t now) {
    bool bad = p.fixType < 3 || !insideUkraine(p.lat, p.lon);
    if (haveGood && !bad) {
      // фізика: стрибок позиції та розбіжність швидкості з колесами
      float dE = (p.lon - lastGood.lon) * M_PI / 180 * R * cosf(lastGood.lat * M_PI / 180);
      float dN = (p.lat - lastGood.lat) * M_PI / 180 * R;
      float jump = sqrtf(dE * dE + dN * dN);
      if (jump > 60.0f + v * 1.5f) bad = true;                 // > можливого за 0.2 с
      if (fabsf(p.speed - v) > 4.0f && lastWheel && now - lastWheel < 500) bad = true;
    }
    if (bad) { badCount++; goodCount = 0; } else { goodCount++; badCount = max(0, badCount - 1); }
    if (mode != NavMode::SPOOFED_DR && badCount >= 3) mode = NavMode::SPOOFED_DR;   // ігноруємо GNSS
    if (mode == NavMode::SPOOFED_DR && goodCount >= 50) mode = NavMode::GNSS_OK;     // 10 с чистого сигналу
    if (mode == NavMode::GNSS_OK && !bad) {
      // довіряємо GNSS: калібруємо масштаб колеса й курс, скидаємо точку відліку
      if (p.speed > 8 && v > 8) scale = 0.99f * scale + 0.01f * (p.speed / (v / scale));
      if (p.speed > 5) hdg = p.headingDeg * M_PI / 180;
      lat0 = p.lat; lon0 = p.lon; e = n = 0; sigma = p.hAcc; lastGood = p; haveGood = true;
    }
  }
  void onWheelSpeed(float mps, uint32_t now) { v = mps * scale; lastWheel = now; }
  void onImu(float gz, float ax, float dt) {
    if (v < 0.05f) { stillMs += dt * 1000; if (stillMs > 2000) gyroBias = 0.98f * gyroBias + 0.02f * gz; }
    else stillMs = 0;
    hdg += (gz - gyroBias) * dt;
    e += v * sinf(hdg) * dt; n += v * cosf(hdg) * dt;           // курс від півночі за годинниковою
    if (mode == NavMode::SPOOFED_DR) sigma += 0.01f * v * dt;   // невизначеність ~1 % пройденого
  }
  NavOut output() const {
    NavOut o; o.lat = lat0 + n / R * 180 / M_PI; o.lon = lon0 + e / (R * cos(lat0 * M_PI / 180)) * 180 / M_PI;
    o.headingDeg = fmodf(hdg * 180 / M_PI + 360, 360); o.speed = v; o.sigmaM = sigma; o.mode = mode; return o;
  }
};
