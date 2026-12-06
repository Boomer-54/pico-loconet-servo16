// SPDX-License-Identifier: MIT
// Projekt: https://github.com/Boomer-54/pico-loconet-railcom
//
// Empfang der Meldungen eines RailCom-Moduls: Textzeilen "R:<lok>:<belegt>\n" mit 9600 Baud.
// Ohne Arduino-Abhängigkeit, damit es auf dem PC getestet werden kann.
#pragma once
#include <stdint.h>

class ModulEmpfang {
public:
  static const uint32_t TIMEOUT_MS = 3000;  // Modul sendet sonst jede Sekunde

  // Ein empfangenes Zeichen verarbeiten. true = gültige Zeile, lok()/belegt() aktualisiert.
  bool zeichen(char c, uint32_t jetztMs) {
    if (c == '\r') return false;
    if (c != '\n') {
      if (_len < sizeof(_buf) - 1) _buf[_len++] = c;
      else _len = sizeof(_buf);  // zu lang: Zeile verwerfen
      return false;
    }
    bool ok = false;
    if (_len < sizeof(_buf)) {
      _buf[_len] = 0;
      uint16_t lok;
      bool b;
      if (parse(_buf, lok, b)) {
        _lok = lok;
        _belegt = b;
        _zuletzt = jetztMs;
        _online = true;
        ok = true;
      }
    }
    _len = 0;
    return ok;
  }

  // Regelmäßig aufrufen: nach TIMEOUT_MS ohne gültige Zeile gilt das Modul als weg (frei, keine Lok).
  void pruefen(uint32_t jetztMs) {
    if (_online && jetztMs - _zuletzt > TIMEOUT_MS) {
      _online = false;
      _lok = 0;
      _belegt = false;
    }
  }

  uint16_t lok() const { return _lok; }
  bool belegt() const { return _belegt; }
  bool online() const { return _online; }

  // "R:<lok>:<0|1>", lok 0..10239
  static bool parse(const char *s, uint16_t &lok, bool &belegt) {
    if (s[0] != 'R' || s[1] != ':') return false;
    s += 2;
    uint32_t v = 0;
    int n = 0;
    while (*s >= '0' && *s <= '9') {
      v = v * 10 + (uint32_t)(*s++ - '0');
      if (++n > 5) return false;
    }
    if (n == 0 || v > 10239 || *s++ != ':') return false;
    if ((*s != '0' && *s != '1') || s[1] != 0) return false;
    lok = (uint16_t)v;
    belegt = (*s == '1');
    return true;
  }

private:
  char _buf[24];
  uint8_t _len = 0;
  uint16_t _lok = 0;
  bool _belegt = false;
  bool _online = false;
  uint32_t _zuletzt = 0;
};
