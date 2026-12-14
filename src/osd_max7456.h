/*
 * osd_max7456.h — Драйвер аналогового SPI OSD (MAX7456 / AT7456E) для узла RX.
 * Ревизия 4:
 *  - уменьшенный чёткий шрифт 5x7 с тонкой чёрной обводкой (высота 7 строк вместо 16 штатных);
 *  - исправлена запись NVM по последовательности Betaflight (VM0 = 0x00 без блокировки генератором
 *    развёртки) и честная верификация со сбросом теневого ОЗУ чипа (исключает вывод чужих иконок
 *    Betaflight, если чип запитан от <4.7 В или является OTP-клоном);
 *  - стандартный режим автоинкремента DMM (0x01) без искажения адресации на AT7456E.
 */

#pragma once

#include <stdint.h>
#include <string.h>
#include <Arduino.h>
#include "config.h"

#if !IS_TX_NODE

#define OSD_REG_VM0               0x00
#define OSD_REG_VM1               0x01
#define OSD_REG_HOS               0x02
#define OSD_REG_VOS               0x03
#define OSD_REG_DMM               0x04
#define OSD_REG_DMAH              0x05
#define OSD_REG_DMAL              0x06
#define OSD_REG_DMDI              0x07
#define OSD_REG_CMM               0x08
#define OSD_REG_CMAH              0x09
#define OSD_REG_CMAL              0x0A
#define OSD_REG_CMDI              0x0B
#define OSD_REG_OSDM              0x0C
#define OSD_REG_RB0               0x10
#define OSD_REG_OSDBL             0x6C
#define OSD_REG_STAT              0xA0
#define OSD_REG_CMDO              0xC0

#define OSD_VM0_RESET             0x02
#define OSD_VM0_OSD_ENABLE        0x08
#define OSD_VM0_VIDEO_PAL         0x40
#define OSD_VM1_BLINK_DUTY_75_25  0x03
#define OSD_VM1_BLINK_TIME_1      0x04
#define OSD_DMM_AUTO_INC          0x01
#define OSD_DMM_CLEAR             0x04
#define OSD_CMM_READ_NVR          0x50
#define OSD_CMM_WRITE_NVR         0xA0
#define OSD_STAT_PAL              0x01
#define OSD_STAT_NTSC             0x02
#define OSD_STAT_LOS              0x04
#define OSD_STAT_NVR_BUSY         0x20
#define OSD_RB_SHARP_100W_0B      0x01

#define OSD_ADD_READ              0x80
#define OSD_END_STRING            0xFF
#define OSD_OSDM_DEFAULT          0x1B

#define OSD_CHARS_PER_LINE        30
#define OSD_LINES_PAL             16
#define OSD_LINES_NTSC            13
#define OSD_BUFFER_CHARS_PAL      (OSD_CHARS_PER_LINE * OSD_LINES_PAL)

// Коды пользовательских символов спектра в NVM чипа (используются только после успешной верификации NVM)
#define OSD_SYM_BAR_GRID_TOP      0x80   // 0x80..0x92: столбик 0..18 пикс. + пунктир сетки (0, -30, -60 dBm)
#define OSD_SYM_BAR_PLAIN         0x93   // 0x93..0xA5: нижний ряд столбика 0..18 пикс. + линия -90 dBm
#define OSD_SYM_YAXIS_TOP         0xA6   // ось Y с рисками
#define OSD_SYM_YAXIS_BOT         0xA7   // нижний угол оси Y (-90 dBm)
#define OSD_SYM_XAXIS_LINE        0xA8   // линия оси частот
#define OSD_SYM_XAXIS_TICK        0xA9   // засечка частоты
#define OSD_SYM_XAXIS_FHSS        0xAA   // полоса активного окна FHSS
#define OSD_SYM_XAXIS_NOW         0xAB   // указатель ▲ текущей частоты NOW
#define OSD_SYM_XAXIS_BEST        0xAC   // указатель ◆ лучшей частоты BEST
#define OSD_SYM_XAXIS_BOTH        0xAD   // совпадение NOW == BEST
#define OSD_SYM_HBAR_TRACK        0xB0   // горизонтальный столбик: пустая ячейка (тонкий трек 2 пикс.)
#define OSD_SYM_HBAR_FILL         0xB1   // горизонтальный столбик: заполненная ячейка (сплошной блок 6 пикс.)
#define OSD_SYM_SIGNATURE         0xFE
#define OSD_FONT_MAGIC_VER        0x42   // версия: + глифы горизонтальных столбиков OSD1 (старый NVM сбрасывается)

static uint8_t osdShadow[OSD_BUFFER_CHARS_PAL];
static uint8_t osdShown[OSD_BUFFER_CHARS_PAL];
static uint8_t osdRows         = OSD_LINES_NTSC;
static uint8_t osdVideoMode    = OSD_VM0_OSD_ENABLE;
static uint8_t osdDmmMode      = 0;
static bool    osdDeviceOk     = false;
static bool    osdCustomFontOk = false;

static SPIClass osdSPI(HSPI);
static SPISettings osdSpiSettings(4000000, MSBFIRST, SPI_MODE0);

static inline void osdCsLow(void)  { digitalWrite(PIN_OSD_CS, LOW); }
static inline void osdCsHigh(void) { digitalWrite(PIN_OSD_CS, HIGH); }

static inline void osdWriteReg(uint8_t addr, uint8_t value) {
  osdCsLow();
  osdSPI.beginTransaction(osdSpiSettings);
  osdSPI.transfer(addr);
  osdSPI.transfer(value);
  osdSPI.endTransaction();
  osdCsHigh();
}

static inline uint8_t osdReadReg(uint8_t addr) {
  osdCsLow();
  osdSPI.beginTransaction(osdSpiSettings);
  osdSPI.transfer(addr | OSD_ADD_READ);
  const uint8_t value = osdSPI.transfer(0x00);
  osdSPI.endTransaction();
  osdCsHigh();
  return value;
}

// Компактный чёткий шрифт 5x7 (коды 0x20..0x5F)
static const uint8_t OSD_FONT_5X7[64][5] = {
  {0x00,0x00,0x00,0x00,0x00}, {0x00,0x00,0x5F,0x00,0x00}, {0x00,0x07,0x00,0x07,0x00}, {0x14,0x7F,0x14,0x7F,0x14},
  {0x24,0x2A,0x7F,0x2A,0x12}, {0x23,0x13,0x08,0x64,0x62}, {0x36,0x49,0x55,0x22,0x50}, {0x00,0x05,0x03,0x00,0x00},
  {0x00,0x1C,0x22,0x41,0x00}, {0x00,0x41,0x22,0x1C,0x00}, {0x14,0x08,0x3E,0x08,0x14}, {0x08,0x08,0x3E,0x08,0x08},
  {0x00,0x50,0x30,0x00,0x00}, {0x08,0x08,0x08,0x08,0x08}, {0x00,0x60,0x60,0x00,0x00}, {0x20,0x10,0x08,0x04,0x02},
  {0x3E,0x51,0x49,0x45,0x3E}, {0x00,0x42,0x7F,0x40,0x00}, {0x42,0x61,0x51,0x49,0x46}, {0x21,0x41,0x45,0x4B,0x31},
  {0x18,0x14,0x12,0x7F,0x10}, {0x27,0x45,0x45,0x45,0x39}, {0x3C,0x4A,0x49,0x49,0x30}, {0x01,0x71,0x09,0x05,0x03},
  {0x36,0x49,0x49,0x49,0x36}, {0x06,0x49,0x49,0x29,0x1E}, {0x00,0x36,0x36,0x00,0x00}, {0x00,0x56,0x36,0x00,0x00},
  {0x08,0x14,0x22,0x41,0x00}, {0x14,0x14,0x14,0x14,0x14}, {0x00,0x41,0x22,0x14,0x08}, {0x02,0x01,0x51,0x09,0x06},
  {0x32,0x49,0x79,0x41,0x3E}, {0x7E,0x11,0x11,0x11,0x7E}, {0x7F,0x49,0x49,0x49,0x36}, {0x3E,0x41,0x41,0x41,0x22},
  {0x7F,0x41,0x41,0x22,0x1C}, {0x7F,0x49,0x49,0x49,0x41}, {0x7F,0x09,0x09,0x09,0x01}, {0x3E,0x41,0x49,0x49,0x7A},
  {0x7F,0x08,0x08,0x08,0x7F}, {0x00,0x41,0x7F,0x41,0x00}, {0x20,0x40,0x41,0x3F,0x01}, {0x7F,0x08,0x14,0x22,0x41},
  {0x7F,0x40,0x40,0x40,0x40}, {0x7F,0x02,0x0C,0x02,0x7F}, {0x7F,0x04,0x08,0x10,0x7F}, {0x3E,0x41,0x41,0x41,0x3E},
  {0x7F,0x09,0x09,0x09,0x06}, {0x3E,0x41,0x51,0x21,0x5E}, {0x7F,0x09,0x19,0x29,0x46}, {0x46,0x49,0x49,0x49,0x31},
  {0x01,0x01,0x7F,0x01,0x01}, {0x3F,0x40,0x40,0x40,0x3F}, {0x1F,0x20,0x40,0x20,0x1F}, {0x3F,0x40,0x38,0x40,0x3F},
  {0x63,0x14,0x08,0x14,0x63}, {0x07,0x08,0x70,0x08,0x07}, {0x61,0x51,0x49,0x45,0x43}, {0x00,0x7F,0x41,0x41,0x00},
  {0x02,0x04,0x08,0x10,0x20}, {0x00,0x41,0x41,0x7F,0x00}, {0x04,0x02,0x01,0x02,0x04}, {0x40,0x40,0x40,0x40,0x40}
};

static void osdPackGridToGlyph(uint8_t px[18][12], bool autoOutline, uint8_t out54[54]) {
  if (autoOutline) {
    for (int y = 0; y < 18; y++) {
      for (int x = 0; x < 12; x++) {
        if (px[y][x] == 2) continue;
        bool nearWhite = false;
        for (int dy = -1; dy <= 1 && !nearWhite; dy++) {
          int ny = y + dy;
          if (ny < 0 || ny >= 18) continue;
          for (int dx = -1; dx <= 1; dx++) {
            int nx = x + dx;
            if (nx >= 0 && nx < 12 && px[ny][nx] == 2) { nearWhite = true; break; }
          }
        }
        if (nearWhite) px[y][x] = 0;
      }
    }
  }
  uint8_t idx = 0;
  for (int y = 0; y < 18; y++) {
    for (int b = 0; b < 3; b++) {
      const uint8_t p0 = px[y][b * 4 + 0] & 0x03u;
      const uint8_t p1 = px[y][b * 4 + 1] & 0x03u;
      const uint8_t p2 = px[y][b * 4 + 2] & 0x03u;
      const uint8_t p3 = px[y][b * 4 + 3] & 0x03u;
      out54[idx++] = (uint8_t)((p0 << 6) | (p1 << 4) | (p2 << 2) | p3);
    }
  }
}

// Истинный мелкий шрифт 5x7 по центру ячейки 12x18 (строки 5..11, с чёрной обводкой = 7x9 пикс.)
static void osdBuildAsciiGlyph(uint8_t asciiIdx, uint8_t out54[54]) {
  uint8_t px[18][12];
  memset(px, 1, sizeof(px));
  const uint8_t* cols = OSD_FONT_5X7[asciiIdx & 0x3Fu];
  for (int sy = 0; sy < 7; sy++) {
    for (int sx = 0; sx < 5; sx++) {
      if ((cols[sx] >> sy) & 1u) px[5 + sy][3 + sx] = 2;
    }
  }
  osdPackGridToGlyph(px, true, out54);
}

// Узкие аккуратные столбики спектра (ширина 4 белых пикс. x=4..7 + обводка x=3,8 + зазор 6 пикс.) и сетка
static void osdBuildSpectrumGlyph(uint8_t sym, uint8_t out54[54]) {
  uint8_t px[18][12];
  memset(px, 1, sizeof(px));

  if (sym >= OSD_SYM_BAR_GRID_TOP && sym <= (OSD_SYM_BAR_GRID_TOP + 18)) {
    const int h = (int)(sym - OSD_SYM_BAR_GRID_TOP);
    for (int x = 0; x < 12; x += 4) { px[0][x] = 2; px[0][x + 1] = 0; }
    px[9][1] = 2; px[9][2] = 0;

    if (h > 0) {
      const int yTop = 18 - h;
      if (yTop > 0) {
        for (int x = 3; x <= 8; x++) px[yTop - 1][x] = 0;
      }
      for (int y = yTop; y < 18; y++) {
        px[y][3] = 0;
        for (int x = 4; x <= 7; x++) px[y][x] = 2;
        px[y][8] = 0;
      }
    }
    osdPackGridToGlyph(px, false, out54);
    return;
  }

  if (sym >= OSD_SYM_BAR_PLAIN && sym <= (OSD_SYM_BAR_PLAIN + 18)) {
    const int h = (int)(sym - OSD_SYM_BAR_PLAIN);
    for (int x = 0; x < 12; x += 3) { px[17][x] = 2; px[17][x + 1] = 0; }
    px[9][1] = 2; px[9][2] = 0;

    if (h > 0) {
      const int yTop = 18 - h;
      if (yTop > 0) {
        for (int x = 3; x <= 8; x++) px[yTop - 1][x] = 0;
      }
      for (int y = yTop; y < 18; y++) {
        px[y][3] = 0;
        for (int x = 4; x <= 7; x++) px[y][x] = 2;
        px[y][8] = 0;
      }
    }
    osdPackGridToGlyph(px, false, out54);
    return;
  }

  if (sym == OSD_SYM_YAXIS_TOP || sym == OSD_SYM_YAXIS_BOT) {
    for (int y = 0; y < 18; y++) px[y][9] = 2;
    for (int x = 6; x <= 11; x++) px[0][x] = 2;
    for (int x = 7; x <= 10; x++) px[9][x] = 2;
    if (sym == OSD_SYM_YAXIS_BOT) {
      for (int x = 5; x <= 11; x++) px[17][x] = 2;
    }
    osdPackGridToGlyph(px, true, out54);
    return;
  }

  if (sym == OSD_SYM_XAXIS_LINE || sym == OSD_SYM_XAXIS_TICK || sym == OSD_SYM_XAXIS_FHSS) {
    for (int x = 0; x < 12; x++) px[1][x] = 2;
    if (sym == OSD_SYM_XAXIS_FHSS) {
      for (int x = 0; x < 12; x++) px[2][x] = 2;
    }
    if (sym == OSD_SYM_XAXIS_TICK) {
      for (int y = 0; y <= 5; y++) px[y][5] = 2;
    }
    osdPackGridToGlyph(px, true, out54);
    return;
  }

  if (sym == OSD_SYM_XAXIS_NOW) {
    for (int x = 0; x < 12; x++) px[1][x] = 2;
    px[3][5] = 2; px[3][6] = 2;
    for (int x = 4; x <= 7; x++) px[4][x] = 2;
    for (int x = 3; x <= 8; x++) px[5][x] = 2;
    osdPackGridToGlyph(px, true, out54);
    return;
  }

  if (sym == OSD_SYM_XAXIS_BEST) {
    for (int x = 0; x < 12; x++) px[1][x] = 2;
    px[3][5] = 2; px[3][6] = 2;
    for (int x = 4; x <= 7; x++) { px[4][x] = 2; px[6][x] = 2; }
    for (int x = 3; x <= 8; x++) px[5][x] = 2;
    px[7][5] = 2; px[7][6] = 2;
    osdPackGridToGlyph(px, true, out54);
    return;
  }

  if (sym == OSD_SYM_XAXIS_BOTH) {
    for (int x = 0; x < 12; x++) px[1][x] = 2;
    for (int x = 3; x <= 8; x++) { px[3][x] = 2; px[6][x] = 2; }
    px[4][3] = 2; px[4][8] = 2; px[5][3] = 2; px[5][8] = 2;
    osdPackGridToGlyph(px, true, out54);
    return;
  }

  osdPackGridToGlyph(px, false, out54);
}

// Ячейки горизонтального столбика OSD1 (TLQ/RSSI/SNR): FILL — сплошной блок 12x6 пикс.,
// TRACK — тонкий трек 12x2 пикс. по центру блока (пустые ячейки образуют непрерывную шкалу)
static void osdBuildHBarGlyph(uint8_t sym, uint8_t out54[54]) {
  uint8_t px[18][12];
  memset(px, 1, sizeof(px));
  if (sym == OSD_SYM_HBAR_FILL) {
    for (int y = 6; y <= 11; y++) for (int x = 0; x < 12; x++) px[y][x] = 2;
  } else {
    for (int x = 0; x < 12; x++) { px[8][x] = 2; px[9][x] = 2; }
  }
  osdPackGridToGlyph(px, false, out54);
}

static bool osdWaitNvrIdle(uint16_t maxMs) {
  for (uint16_t t = 0; t < maxMs * 4u; t++) {
    if ((osdReadReg(OSD_REG_STAT) & OSD_STAT_NVR_BUSY) == 0) return true;
    delayMicroseconds(250);
  }
  return false;
}

static void osdWriteNvmGlyph(uint8_t chIdx, const uint8_t glyph[54]) {
  osdWaitNvrIdle(20);
  osdWriteReg(OSD_REG_CMAH, chIdx);
  for (uint8_t a = 0; a < 54; a++) {
    osdWriteReg(OSD_REG_CMAL, a);
    osdWriteReg(OSD_REG_CMDI, glyph[a]);
  }
  osdWriteReg(OSD_REG_CMM, OSD_CMM_WRITE_NVR);
  delay(13);
  osdWaitNvrIdle(25);
  feedWdt();
}

// Честная проверка NVM со сбросом теневого буфера RAM через чтение символа 0x00
static bool osdVerifyNvmLoaded(void) {
  osdWaitNvrIdle(15);
  osdWriteReg(OSD_REG_CMAH, 0x00);
  osdWriteReg(OSD_REG_CMM, OSD_CMM_READ_NVR);
  delay(2);
  osdWaitNvrIdle(10);

  osdWriteReg(OSD_REG_CMAH, OSD_SYM_SIGNATURE);
  osdWriteReg(OSD_REG_CMM, OSD_CMM_READ_NVR);
  delay(2);
  osdWaitNvrIdle(10);
  osdWriteReg(OSD_REG_CMAL, 0); const uint8_t s0 = osdReadReg(OSD_REG_CMDO);
  osdWriteReg(OSD_REG_CMAL, 1); const uint8_t s1 = osdReadReg(OSD_REG_CMDO);
  osdWriteReg(OSD_REG_CMAL, 2); const uint8_t s2 = osdReadReg(OSD_REG_CMDO);
  if (s0 != 0xA4 || s1 != 0x5B || s2 != OSD_FONT_MAGIC_VER) return false;

  uint8_t ref[54];
  osdBuildSpectrumGlyph((uint8_t)(OSD_SYM_BAR_GRID_TOP + 10), ref);
  osdWriteReg(OSD_REG_CMAH, (uint8_t)(OSD_SYM_BAR_GRID_TOP + 10));
  osdWriteReg(OSD_REG_CMM, OSD_CMM_READ_NVR);
  delay(2);
  osdWaitNvrIdle(10);
  osdWriteReg(OSD_REG_CMAL, 30); const uint8_t b30 = osdReadReg(OSD_REG_CMDO);
  osdWriteReg(OSD_REG_CMAL, 31); const uint8_t b31 = osdReadReg(OSD_REG_CMDO);
  return (b30 == ref[30] && b31 == ref[31]);
}

static void osdEnsureCompactFontLoaded(void) {
  // Строго по последовательности Betaflight max7456WriteNvm: VM0 = 0x00 отключает OSD
  // и освобождает шину NVM (без принудительного SYNC_INTERNAL, блокировавшего прожиг EEPROM)
  osdWriteReg(OSD_REG_DMM, 0x00);
  osdWriteReg(OSD_REG_VM0, 0x00);
  delay(20);

  if (osdVerifyNvmLoaded()) {
    osdCustomFontOk = true;
    osdWriteReg(OSD_REG_VM0, osdVideoMode);
    return;
  }

  Serial.println("[RX OSD] Прошивка мелкого шрифта 5x7 и графики спектра в NVM (требуется VCC=5В на чипе)...");
  uint8_t g[54];
  for (uint8_t i = 0; i < 64; i++) {
    osdBuildAsciiGlyph(i, g);
    osdWriteNvmGlyph((uint8_t)(0x20u + i), g);
  }
  for (uint8_t sym = OSD_SYM_BAR_GRID_TOP; sym <= OSD_SYM_XAXIS_BOTH; sym++) {
    osdBuildSpectrumGlyph(sym, g);
    osdWriteNvmGlyph(sym, g);
  }
  for (uint8_t sym = OSD_SYM_HBAR_TRACK; sym <= OSD_SYM_HBAR_FILL; sym++) {
    osdBuildHBarGlyph(sym, g);
    osdWriteNvmGlyph(sym, g);
  }
  memset(g, 0x55, sizeof(g));
  g[0] = 0xA4; g[1] = 0x5B; g[2] = OSD_FONT_MAGIC_VER;
  osdWriteNvmGlyph(OSD_SYM_SIGNATURE, g);

  osdCustomFontOk = osdVerifyNvmLoaded();
  Serial.printf("[RX OSD] Статус NVM глифов: %s\n",
                osdCustomFontOk ? "OK (мелкий шрифт и пиксельные столбики)"
                                : "ASCII-режим (NVM не перезаписана — проверьте 5В питания чипа)");
  osdWriteReg(OSD_REG_VM0, osdVideoMode);
}

static void osdWriteRun(uint16_t start, uint16_t len) {
  osdCsLow();
  osdSPI.beginTransaction(osdSpiSettings);
  osdSPI.transfer(OSD_REG_DMM);
  osdSPI.transfer(osdDmmMode | OSD_DMM_AUTO_INC);
  osdSPI.transfer(OSD_REG_DMAH);
  osdSPI.transfer((uint8_t)((start >> 8) & 0x01u));
  osdSPI.transfer(OSD_REG_DMAL);
  osdSPI.transfer((uint8_t)(start & 0xFFu));
  for (uint16_t k = 0; k < len; k++) {
    uint8_t ch = osdShadow[start + k];
    if (ch == OSD_END_STRING) ch = ' ';
    osdSPI.transfer(OSD_REG_DMDI);
    osdSPI.transfer(ch);
  }
  osdSPI.transfer(OSD_REG_DMDI);
  osdSPI.transfer(OSD_END_STRING);
  osdSPI.transfer(OSD_REG_DMM);
  osdSPI.transfer(osdDmmMode);
  osdSPI.endTransaction();
  osdCsHigh();
}

static bool osdHardwareReset(void) {
  osdWriteReg(OSD_REG_VM0, OSD_VM0_RESET);
  delayMicroseconds(200);
  for (uint16_t t = 0; t < 200; t++) {
    if ((osdReadReg(OSD_REG_VM0) & OSD_VM0_RESET) == 0) return true;
    delay(1);
  }
  return false;
}

static void osdClearScreen(void) {
  osdWriteReg(OSD_REG_DMM, osdDmmMode | OSD_DMM_CLEAR);
  delayMicroseconds(40);
  osdWriteReg(OSD_REG_DMM, osdDmmMode);
  memset(osdShadow, ' ', OSD_BUFFER_CHARS_PAL);
  memset(osdShown,  ' ', OSD_BUFFER_CHARS_PAL);
}

static void osdRefreshAll(void) {
  if (!osdDeviceOk) return;
  osdWriteRun(0, (uint16_t)osdRows * OSD_CHARS_PER_LINE);
  memcpy(osdShown, osdShadow, sizeof(osdShown));
}

static void osdRefresh(void) {
  if (!osdDeviceOk) return;
  const uint16_t size = (uint16_t)osdRows * OSD_CHARS_PER_LINE;
  uint16_t pos = 0;
  while (pos < size) {
    if (osdShadow[pos] == osdShown[pos]) { pos++; continue; }
    const uint16_t start = pos;
    while (pos < size && osdShadow[pos] != osdShown[pos]) pos++;
    osdWriteRun(start, pos - start);
    for (uint16_t k = start; k < pos; k++) osdShown[k] = osdShadow[k];
  }
}

static void osdWriteChar(uint8_t x, uint8_t y, uint8_t c) {
  if (!osdDeviceOk || x >= OSD_CHARS_PER_LINE || y >= osdRows) return;
  if (c >= 'a' && c <= 'z') c = (uint8_t)(c - 'a' + 'A');
  osdShadow[(uint16_t)y * OSD_CHARS_PER_LINE + x] = c;
}

static void osdWrite(uint8_t x, uint8_t y, const char *text) {
  if (!osdDeviceOk) return;
  const uint8_t* p = (const uint8_t*)text;
  while (*p && x < OSD_CHARS_PER_LINE && y < osdRows) {
    osdWriteChar(x, y, *p++);
    x++;
  }
}

static void osdClearAll(void) { osdClearScreen(); }

static void osdSyncVideoMode(void) {
  if (!osdDeviceOk) return;
  const uint8_t stat = osdReadReg(OSD_REG_STAT);
  if (stat & OSD_STAT_LOS) return;
  const bool pal = (stat & OSD_STAT_PAL) != 0;
  const uint8_t rows = pal ? OSD_LINES_PAL : OSD_LINES_NTSC;
  const uint8_t mode = OSD_VM0_OSD_ENABLE | (pal ? OSD_VM0_VIDEO_PAL : 0);
  if (rows == osdRows && mode == osdVideoMode) return;
  osdRows      = rows;
  osdVideoMode = mode;
  osdWriteReg(OSD_REG_VM0, osdVideoMode);
  osdClearScreen();
}

static bool osdInit(void) {
  osdDeviceOk = false;
  osdSPI.begin(PIN_OSD_SCK, PIN_OSD_MISO, PIN_OSD_MOSI, -1);
  pinMode(PIN_OSD_CS, OUTPUT);
  osdCsHigh();

  if (!osdHardwareReset()) return false;

  osdCsLow();
  osdSPI.beginTransaction(osdSpiSettings);
  osdSPI.transfer(OSD_END_STRING);
  osdSPI.endTransaction();
  osdCsHigh();
  if (osdReadReg(OSD_REG_OSDM) != OSD_OSDM_DEFAULT) return false;
  osdDeviceOk = true;

  const uint8_t stat = osdReadReg(OSD_REG_STAT);
  const bool pal = (stat & OSD_STAT_LOS) != 0 || (stat & OSD_STAT_PAL) != 0;
  osdRows      = pal ? OSD_LINES_PAL : OSD_LINES_NTSC;
  osdVideoMode = OSD_VM0_OSD_ENABLE | (pal ? OSD_VM0_VIDEO_PAL : 0);

  uint8_t osdbl = osdReadReg(OSD_REG_OSDBL);
  osdWriteReg(OSD_REG_OSDBL, (uint8_t)(osdbl & ~0x10u));
  for (uint8_t r = 0; r < 16; r++) osdWriteReg(OSD_REG_RB0 + r, OSD_RB_SHARP_100W_0B);

  osdDmmMode = 0;
  osdEnsureCompactFontLoaded();

  osdWriteReg(OSD_REG_VM0, osdVideoMode);
  osdWriteReg(OSD_REG_HOS, 32);
  osdWriteReg(OSD_REG_VOS, 16);
  osdWriteReg(OSD_REG_VM1, OSD_VM1_BLINK_TIME_1 | OSD_VM1_BLINK_DUTY_75_25);

  osdClearScreen();
  return true;
}

static bool osdIsReady(void)         { return osdDeviceOk; }
static bool osdHasCustomGlyphs(void) { return osdCustomFontOk; }
static uint8_t osdGetRowsCount(void) { return osdRows; }

#endif // !IS_TX_NODE
