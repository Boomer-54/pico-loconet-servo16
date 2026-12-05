// SPDX-License-Identifier: MIT
// Projekt: https://github.com/Boomer-54/pico-loconet-railcom
//
// LocoNet-Transpondermeldung OPC_MULTI_SENSE (0xD0), wie sie Digitrax-
// Transponding und RailCom-Melder (z.B. DR5088RC) senden:
//
//   D0  b1  b2  b3  b4  chk
//   b1 = 0 0 P Z11..Z7   P = 1 Lok erkannt, 0 = Lok weg
//   b2 = 0 Z6..Z0        Z = Melderadresse - 1
//   b3/b4 = Lokadresse:  kurz: b3 = 0x7D, b4 = Adresse
//                        lang: b3 = A13..A7, b4 = A6..A0
//
// Rückrechnung wie in JMRI: Melder = (b1 & 0x1F) * 128 + b2 + 1,
// Lok = (b3 == 0x7D) ? b4 : b3 * 128 + b4
#pragma once
#include <stdint.h>

const uint8_t OPC_MULTI_SENSE = 0xD0;
const uint8_t LN_TRANSPONDER_LEN = 6;  // mit Prüfsummenbyte

// Füllt m[0..4]. m[5] (Prüfsumme) setzt PicoLocoNet::send().
inline void buildTransponder(uint8_t m[LN_TRANSPONDER_LEN], uint16_t melder, uint16_t lok, bool present) {
  uint16_t z = (uint16_t)(melder - 1);
  m[0] = OPC_MULTI_SENSE;
  m[1] = (uint8_t)((present ? 0x20 : 0x00) | ((z >> 7) & 0x1F));
  m[2] = (uint8_t)(z & 0x7F);
  if (lok < 128) {
    m[3] = 0x7D;
    m[4] = (uint8_t)lok;
  } else {
    m[3] = (uint8_t)((lok >> 7) & 0x7F);
    m[4] = (uint8_t)(lok & 0x7F);
  }
  m[5] = 0;
}
