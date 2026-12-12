/*
 * osd_max7456.h — отдельный аналоговый OSD (MAX7456 / AT7456E по SPI) для узла RX.
 *
 * Последовательности регистров и обмена соответствуют MAX7456/AT7456E:
 *   - SPI mode 0, отдельный автобус (osdSPI): SCK=PIN_OSD_SCK, MISO=PIN_OSD_MISO,
 *     MOSI=PIN_OSD_MOSI, CS=PIN_OSD_CS; не зависит от радио-автобуса radioSPI;
 *   - любая транзакция завершается байтом END_STRING (0xFF), иначе чип ждёт продолжения;
 *   - видеобуфер пишется через DMA-режим DMM/DMAH/DMAL/DMDI с автинкрементом адреса;
 *   - экран 30 символов в строке; PAL — 16 строк (480 символов), NTSC — 13 (390);
 *   - шрифтовый набор — заводской ROM чипа: коды 0x20..0x7E совпадают с ASCII
 *     (по этим кодам текст рисует и Betaflight в osd_symbols.h).
 * Экран обновляется по диффу: в osdShadow лежит Desired-кадр, в osdShown — уже
 * отправленный; osdRefresh() дописывает только изменившиеся символы.
 */

#pragma once

#include <stdint.h>
#include <string.h>

#include <Arduino.h>

#include "config.h"

#if !IS_TX_NODE

// Регистры MAX7456/AT7456E
#define OSD_REG_VM0     0x00
#define OSD_REG_VM1     0x01
#define OSD_REG_HOS     0x02
#define OSD_REG_VOS     0x03
#define OSD_REG_DMM     0x04
#define OSD_REG_DMAH    0x05
#define OSD_REG_DMAL    0x06
#define OSD_REG_DMDI    0x07
#define OSD_REG_CMM     0x08
#define OSD_REG_CMAH    0x09
#define OSD_REG_CMAL    0x0A
#define OSD_REG_CMDI    0x0B
#define OSD_REG_OSDM    0x0C
#define OSD_REG_RB0     0x10
#define OSD_REG_STAT    0xA0

// Биты VM0 / VM1 / DMM / STAT
#define OSD_VM0_RESET             0x02
#define OSD_VM0_VIDEO_PAL         0x40
#define OSD_VM0_OSD_ENABLE        0x08
#define OSD_VM1_BLINK_DUTY_75_25  0x03
#define OSD_VM1_BLINK_TIME_1      0x04
#define OSD_DMM_AUTO_INC          0x01
#define OSD_DMM_CLEAR             0x04
#define OSD_STAT_PAL              0x01
#define OSD_STAT_NTSC             0x02
#define OSD_STAT_LOS              0x04

#define OSD_ADD_READ              0x80
#define OSD_END_STRING            0xFF
#define OSD_OSDM_DEFAULT          0x1B    // значение OSDM после сброса (детект чипа)

#define OSD_CHARS_PER_LINE        30
#define OSD_LINES_PAL             16
#define OSD_LINES_NTSC            13
#define OSD_BUFFER_CHARS_PAL      (OSD_CHARS_PER_LINE * OSD_LINES_PAL)
#define OSD_BUFFER_CHARS_NTSC     (OSD_CHARS_PER_LINE * OSD_LINES_NTSC)

static uint8_t osdShadow[OSD_BUFFER_CHARS_PAL];   // желаемый кадр
static uint8_t osdShown[OSD_BUFFER_CHARS_PAL];    // уже отправленный в чип кадр
static uint8_t osdRows      = OSD_LINES_NTSC;
static uint8_t osdVideoMode = OSD_VM0_OSD_ENABLE;
static uint8_t osdDmmMode   = 0;
static bool    osdDeviceOk  = false;

// Отдельный SPI-автобус OSD (шина HSPI, не radioSPI/FSPI): CS управляется вручную
// (osdCsLow/osdCsHigh), пины задаются в osdInit() через osdSPI.begin()
static SPIClass osdSPI(HSPI);
static SPISettings osdSpiSettings(4000000, MSBFIRST, SPI_MODE0);

static void osdCsLow(void)  { digitalWrite(PIN_OSD_CS, LOW); }
static void osdCsHigh(void) { digitalWrite(PIN_OSD_CS, HIGH); }

static void osdWriteReg(uint8_t addr, uint8_t value) {
  osdCsLow();
  osdSPI.beginTransaction(osdSpiSettings);
  osdSPI.transfer(addr);
  osdSPI.transfer(value);
  osdSPI.endTransaction();
  osdCsHigh();
}

static uint8_t osdReadReg(uint8_t addr) {
  osdCsLow();
  osdSPI.beginTransaction(osdSpiSettings);
  osdSPI.transfer(addr | OSD_ADD_READ);
  const uint8_t value = osdSPI.transfer(0x00);
  osdSPI.endTransaction();
  osdCsHigh();
  return value;
}

// Запись символов видеобуфера через DMA с автинкрементом от адреса start
static void osdWriteRun(uint16_t start, uint16_t len) {
  osdCsLow();
  osdSPI.beginTransaction(osdSpiSettings);
  osdSPI.transfer(OSD_REG_DMM);
  osdSPI.transfer(osdDmmMode | OSD_DMM_AUTO_INC);
  osdSPI.transfer(OSD_REG_DMAH);
  osdSPI.transfer((uint8_t)(start >> 8));
  osdSPI.transfer(OSD_REG_DMAL);
  osdSPI.transfer((uint8_t)(start & 0xFF));
  for (uint16_t k = 0; k < len; k++) {
    osdSPI.transfer(OSD_REG_DMDI);
    osdSPI.transfer(osdShadow[start + k]);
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

// Очистка VRAM и теневого буфера пробелами
static void osdClearScreen(void) {
  osdWriteReg(OSD_REG_DMM, osdDmmMode | OSD_DMM_CLEAR);
  osdWriteReg(OSD_REG_DMM, osdDmmMode);
  memset(osdShadow, ' ', OSD_BUFFER_CHARS_PAL);
}

// Полный перерисовыв экрана (все строки текущего формата)
static void osdRefreshAll(void) {
  if (!osdDeviceOk) return;
  osdWriteRun(0, (uint16_t)osdRows * OSD_CHARS_PER_LINE);
  memcpy(osdShown, osdShadow, sizeof(osdShown));
}

// Дифф-обновление: дописываются только изменившиеся символы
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

static void osdWriteChar(uint8_t x, uint8_t y, char c) {
  if (!osdDeviceOk || x >= OSD_CHARS_PER_LINE || y >= osdRows) return;
  osdShadow[(uint16_t)y * OSD_CHARS_PER_LINE + x] = (uint8_t)c;
}

static void osdWrite(uint8_t x, uint8_t y, const char *text) {
  if (!osdDeviceOk) return;
  while (*text && x < OSD_CHARS_PER_LINE && y < osdRows) {
    osdWriteChar(x, y, *text++);
    x++;
  }
}

// Заводской ROM-шрифт: пробелы и ASCII 0x20..0x7E
static void osdClearAll(void) {
  osdClearScreen();
}

// Сверка формата видео (PAL/NTSC) по STAT: при смене — пересчёт строк и очистка
static void osdSyncVideoMode(void) {
  if (!osdDeviceOk) return;
  const uint8_t stat = osdReadReg(OSD_REG_STAT);
  if (stat & OSD_STAT_LOS) return;                       // видео нет — режим не меняем
  const bool pal = (stat & OSD_STAT_PAL) != 0;
  // !LOS && !PAL — особенность клонов (AB7456): считаем NTSC (как VIN_IS_NTSC_alt в Betaflight)
  const uint8_t rows = pal ? OSD_LINES_PAL : OSD_LINES_NTSC;
  const uint8_t mode = OSD_VM0_OSD_ENABLE | (pal ? OSD_VM0_VIDEO_PAL : 0);
  if (rows == osdRows && mode == osdVideoMode) return;
  osdRows      = rows;
  osdVideoMode = mode;
  osdWriteReg(OSD_REG_VM0, osdVideoMode);
  osdClearScreen();
  osdRefreshAll();
}

// Инициализация чипа: сброс, детект по OSDM (0x1B), формат видео, яркость, очистка
static bool osdInit(void) {
  osdDeviceOk = false;
  osdSPI.begin(PIN_OSD_SCK, PIN_OSD_MISO, PIN_OSD_MOSI, -1);
  pinMode(PIN_OSD_CS, OUTPUT);
  osdCsHigh();

  if (!osdHardwareReset()) return false;

  // Завершить возможную незакрытую SPI-транзакцию и проверить OSDM (default 0x1B)
  osdCsLow();
  osdSPI.beginTransaction(osdSpiSettings);
  osdSPI.transfer(OSD_END_STRING);
  osdSPI.endTransaction();
  osdCsHigh();
  if (osdReadReg(OSD_REG_OSDM) != OSD_OSDM_DEFAULT) return false;
  osdDeviceOk = true;

  const uint8_t stat = osdReadReg(OSD_REG_STAT);
  // Нет сигнала (LOS) — fallback на PAL (как в Betaflight); !LOS && !PAL — NTSC
  const bool pal = (stat & OSD_STAT_LOS) != 0 || (stat & OSD_STAT_PAL) != 0;
  osdRows      = pal ? OSD_LINES_PAL : OSD_LINES_NTSC;
  osdVideoMode = OSD_VM0_OSD_ENABLE | (pal ? OSD_VM0_VIDEO_PAL : 0);

  osdWriteReg(OSD_REG_VM0, osdVideoMode);
  osdWriteReg(OSD_REG_HOS, 32);    // 32 - h_offset, h_offset = 0
  osdWriteReg(OSD_REG_VOS, 16);    // 16 - v_offset, v_offset = 0
  osdWriteReg(OSD_REG_VM1, OSD_VM1_BLINK_TIME_1 | OSD_VM1_BLINK_DUTY_75_25);
  // Яркость строк RB0..RB15: (black << 2) | (3 - white); по умолчанию нейтральная
  for (uint8_t r = 0; r < 16; r++) osdWriteReg(OSD_REG_RB0 + r, 0x00);

  osdDmmMode = 0;
  osdClearScreen();
  osdRefreshAll();
  return true;
}

static bool osdIsReady(void) {
  return osdDeviceOk;
}

static uint8_t osdGetRowsCount(void) {
  return osdRows;
}

#endif // !IS_TX_NODE