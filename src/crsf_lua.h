#pragma once
/**
 * crsf_lua.h — Протокол CRSF, телеметрия LinkStats для FC, полудуплексный CRSF (GPIO 17 на ESP32-S3)
 * и меню EdgeTX / ExpressLRS Lua-скрипта для упрощённой прошивки без FHSS, шифрования и эпох.
 *
 * Ревизия 2:
 *  - полудуплекс с переключением направления пина: push-pull при передаче, вход при приёме
 *    (вместо Open-Drain, который при инверсии держал линию в LOW и блокировал пульт);
 *  - на время передачи вход UART отключён от пина (нет эха собственных байт);
 *  - подтяжка в режиме приёма соответствует уровню покоя линии (инверсия -> вниз, прямая -> вверх);
 *  - Lua-меню и запись параметров работают с рабочим профилем workRfProfile.
 *
 * Ревизия 3:
 *  - убран неиспользуемый флаг hasNewRcData.
 *
 * Ревизия 4:
 *  - Lua-меню: выбор полосы (150/300/500/700/900 МГц и 2.4 ГГц);
 *  - параметр 5 Freq — UINT16 с абсолютной текущей частотой в МГц (рядом с min/max полосы);
 *  - после записи Band дескриптор Freq отправляется заново (новые min/max полосы).
 *
 * Ревизия 5:
 *  - параметр 7 FHSS — ширина окна прыжков в МГц (шаг 1 МГц, 2..max полосы);
 *  - после записи Band заново отправляются дескрипторы Freq и FHSS.
 *
 * Ревизия 6:
 *  - меню Band содержит только полосы, включённые в config.h (BAND_ENABLE_*):
 *    значение параметра — позиция в этом списке, а не абсолютный индекс полосы.
 *
 * Ревизия 7:
 *  - заголовок устройства в меню пульта: «KB <версия>» (FW_VERSION_STR),
 *    во время привязки добавляется пометка « BIND».
 *
 * Ревизия 8:
 *  - вывод на OSD перенесён на отдельный SPI-чип MAX7456/AT7456E (драйвер osd_max7456.h,
 *    узел RX): sendCrsfOsdFrameToFc() удалён; штатный поток CRSF в FC (каналы RC и
 *    LINK_STATS) не изменяется.
 */

#include "config.h"

#if IS_TX_NODE
  #if __has_include(<esp_rom_gpio.h>)
    #include <esp_rom_gpio.h>
  #else
    #include <rom/gpio.h>
    #define esp_rom_gpio_connect_out_signal gpio_matrix_out
    #define esp_rom_gpio_connect_in_signal  gpio_matrix_in
  #endif
  #include <soc/gpio_sig_map.h>
  #if __has_include(<soc/gpio_pins.h>)
    #include <soc/gpio_pins.h>
  #endif
  // Константные входы матрицы GPIO для ESP32-S3
  #ifndef GPIO_MATRIX_CONST_ONE_INPUT
    #define GPIO_MATRIX_CONST_ONE_INPUT  (0x38)
  #endif
  #ifndef GPIO_MATRIX_CONST_ZERO_INPUT
    #define GPIO_MATRIX_CONST_ZERO_INPUT (0x3C)
  #endif
#endif

void saveSettingsToNvs();
void queueTxChipPowerDbm(int8_t newDbm);
void queueTxPowerByIndex(uint8_t idx);
void startTxBindMode();

static inline uint8_t crsfCrc8(const uint8_t* ptr, uint8_t len) {
  uint8_t crc = 0;
  for (uint8_t i = 0; i < len; i++) {
    crc ^= ptr[i];
    for (uint8_t b = 0; b < 8; b++) {
      crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0xD5) : (uint8_t)(crc << 1);
    }
  }
  return crc;
}

static inline uint8_t getCrsfPowerEnum(uint8_t pwrIdx) {
  if (pwrIdx >= NUM_POWER_LEVELS) pwrIdx = NUM_POWER_LEVELS - 1;
  return CRSF_POWER_ENUM[pwrIdx];
}

#if IS_TX_NODE

static uint32_t s_crsfTxSig = 0;
static uint32_t s_crsfRxSig = 0;
static bool     s_crsfInvert = (CRSF_UART_INVERT != 0);

// Диагностика линии CRSF (RX от пульта): все принятые байты и ошибки CRC кадров
extern uint32_t txCrsfRawCnt;
extern uint32_t txCrsfCrcErrCnt;

// Режим приёма: пин — вход, подтяжка к уровню покоя линии, RX UART подключён к пину
static inline void crsfDuplexSetRx() {
  gpio_set_direction((gpio_num_t)PIN_SPORT, GPIO_MODE_INPUT);
  if (s_crsfInvert) {
    gpio_set_pull_mode((gpio_num_t)PIN_SPORT, GPIO_PULLDOWN_ONLY);   // инвертированная линия: покой = LOW
  } else {
    gpio_set_pull_mode((gpio_num_t)PIN_SPORT, GPIO_PULLUP_ONLY);     // прямая линия: покой = HIGH
  }
  esp_rom_gpio_connect_in_signal(PIN_SPORT, s_crsfRxSig, false);
}

// Режим передачи: RX UART отвязан от пина (константа «покой»), пин — push-pull выход TX UART
static inline void crsfDuplexSetTx() {
  if (s_crsfInvert) {
    // UART инвертирует вход сам (RXD_INV), поэтому «покой» на входе матрицы = 0
    esp_rom_gpio_connect_in_signal(GPIO_MATRIX_CONST_ZERO_INPUT, s_crsfRxSig, false);
  } else {
    esp_rom_gpio_connect_in_signal(GPIO_MATRIX_CONST_ONE_INPUT, s_crsfRxSig, false);
  }
  gpio_set_pull_mode((gpio_num_t)PIN_SPORT, GPIO_FLOATING);
  gpio_set_direction((gpio_num_t)PIN_SPORT, GPIO_MODE_OUTPUT);
  esp_rom_gpio_connect_out_signal(PIN_SPORT, s_crsfTxSig, false, false);
}

// Переключение инверсии линии на ходу (команда "inv 0|1" в USB-порту)
static inline void setTxCrsfInvert(bool inv) {
  s_crsfInvert = inv;
  uart_set_line_inverse(CRSF_UART_NUM,
    inv ? (UART_SIGNAL_RXD_INV | UART_SIGNAL_TXD_INV) : UART_SIGNAL_INV_DISABLE);
  crsfDuplexSetRx();
  uart_flush_input(CRSF_UART_NUM);
}

static inline void initTxSportUart() {
  uart_config_t cfg = {};
  cfg.baud_rate = CRSF_BAUD_TX_LUA;
  cfg.data_bits = UART_DATA_8_BITS;
  cfg.parity    = UART_PARITY_DISABLE;
  cfg.stop_bits = UART_STOP_BITS_1;
  cfg.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
#if ESP_IDF_VERSION_MAJOR >= 5
  cfg.source_clk = UART_SCLK_DEFAULT;
#endif
  uart_driver_install(CRSF_UART_NUM, 512, 512, 0, NULL, 0);
  uart_param_config(CRSF_UART_NUM, &cfg);
  uart_set_pin(CRSF_UART_NUM, PIN_SPORT, PIN_SPORT, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);

  uart_set_line_inverse(CRSF_UART_NUM,
    s_crsfInvert ? (UART_SIGNAL_RXD_INV | UART_SIGNAL_TXD_INV) : UART_SIGNAL_INV_DISABLE);

  s_crsfTxSig = (CRSF_UART_NUM == UART_NUM_0) ? U0TXD_OUT_IDX : U1TXD_OUT_IDX;
  s_crsfRxSig = (CRSF_UART_NUM == UART_NUM_0) ? U0RXD_IN_IDX  : U1RXD_IN_IDX;

  // По умолчанию линия в режиме приёма (пульт — ведущий)
  crsfDuplexSetRx();
  uart_flush_input(CRSF_UART_NUM);
}

static inline void sendCrsfFrameToRadio(uint8_t type, const uint8_t* payload, uint8_t payloadLen) {
  uint8_t frame[64];
  if (payloadLen + 4 > sizeof(frame)) return;
  frame[0] = CRSF_ADDR_RADIO;
  frame[1] = payloadLen + 2;
  frame[2] = type;
  if (payloadLen > 0) memcpy(&frame[3], payload, payloadLen);
  frame[3 + payloadLen] = crsfCrc8(&frame[2], payloadLen + 1);

  crsfDuplexSetTx();
  uart_write_bytes(CRSF_UART_NUM, (const char*)frame, payloadLen + 4);
  uart_wait_tx_done(CRSF_UART_NUM, pdMS_TO_TICKS(10));
  crsfDuplexSetRx();
  uart_flush_input(CRSF_UART_NUM);
}

static inline void sendCrsfDeviceInfo() {
  uint8_t buf[48];
  uint8_t idx = 0;
  buf[idx++] = CRSF_ADDR_RADIO;
  buf[idx++] = CRSF_ADDR_TX_MOD;
  // Заголовок в пульте: «KB v<версия>», во время привязки — с пометкой « BIND»
  char devName[24];
  snprintf(devName, sizeof(devName), "KB v%s%s", FW_VERSION_STR, txBindMode ? " BIND" : "");
  size_t nLen = strlen(devName) + 1;
  memcpy(&buf[idx], devName, nLen);
  idx += nLen;
  const char* magic = "ELRS";
  memcpy(&buf[idx], magic, 4); idx += 4;
  memset(&buf[idx], 0, 8);     idx += 8;
  buf[idx++] = 7; // 7 параметров в Lua-меню
  buf[idx++] = 0;
  sendCrsfFrameToRadio(CRSF_TYPE_DEVICE_INFO, buf, idx);
}

static inline void sendCrsfParamEntry(uint8_t paramId) {
  uint8_t buf[60];
  uint8_t idx = 0;
  buf[idx++] = CRSF_ADDR_RADIO;
  buf[idx++] = CRSF_ADDR_TX_MOD;
  buf[idx++] = paramId;
  buf[idx++] = 0;

  auto appendStr = [&](const char* s) {
    size_t l = strlen(s) + 1;
    memcpy(&buf[idx], s, l);
    idx += l;
  };

  buf[idx++] = 0; // parent = root
  const uint16_t  targetHalf = pendingConfigCmd ? pendingFreqHalfMhz : workFreqHalfMhz;
  const uint8_t   bandIdx    = freqBandIndex(targetHalf);
  const FreqBand& band       = FREQ_BANDS[bandIdx];
  switch (paramId) {
    case 1: // Профиль модуляции (рабочий или ожидающий применения)
      buf[idx++] = CRSF_PARAM_TEXT_SEL;
      appendStr("RF Profile");
      appendStr("Fast 55Hz;LR 20Hz");
      buf[idx++] = (uint8_t)(pendingConfigCmd ? pendingProfile : workRfProfile);
      buf[idx++] = 0; buf[idx++] = 1; buf[idx++] = 0;
      appendStr("");
      break;
    case 2: // Ступень мощности
      buf[idx++] = CRSF_PARAM_TEXT_SEL;
      appendStr("TX Power");
      appendStr("25mW;50mW;100mW;250mW;500mW;1000mW");
      buf[idx++] = currentPowerIdx;
      buf[idx++] = 0; buf[idx++] = NUM_POWER_LEVELS - 1; buf[idx++] = DEFAULT_POWER_IDX;
      appendStr("");
      break;
    case 3: // Точная мощность чипа (-9..+22 -> смещение +9 => 0..31)
      buf[idx++] = CRSF_PARAM_UINT8;
      appendStr("Fine Pwr(+9)");
      buf[idx++] = (uint8_t)(currentChipDbm + 9);
      buf[idx++] = 0; buf[idx++] = 31; buf[idx++] = 9;
      appendStr("dBm");
      break;
    case 4: { // Полоса частот (в списке — только включённые в config.h)
      buf[idx++] = CRSF_PARAM_TEXT_SEL;
      appendStr("Band");
      char opts[48];
      size_t olen = 0;
      for (uint8_t i = 0; i < NUM_FREQ_BANDS; i++) {
        if (!FREQ_BANDS[i].enabled) continue;
        if (olen > 0) opts[olen++] = ';';
        size_t l = strlen(FREQ_BANDS[i].name);
        memcpy(opts + olen, FREQ_BANDS[i].name, l);
        olen += l;
      }
      opts[olen] = '\0';
      appendStr(opts);
      const int8_t curMenu = bandMenuFromReal(bandIdx);
      buf[idx++] = (uint8_t)(curMenu < 0 ? 0 : curMenu);
      buf[idx++] = 0; buf[idx++] = (uint8_t)(bandMenuCount() - 1); buf[idx++] = 0;
      appendStr("");
      break;
    }
    case 5: { // Текущая частота, МГц (UINT16, big-endian: значение/min/max/default)
      const uint16_t curMhz = targetHalf / 2;
      const uint16_t minMhz = band.minHalfMhz / 2;
      const uint16_t maxMhz = band.maxHalfMhz / 2;
      const uint16_t defMhz = band.defHalfMhz / 2;
      buf[idx++] = CRSF_PARAM_UINT16;
      appendStr("Freq");
      buf[idx++] = (uint8_t)(curMhz >> 8); buf[idx++] = (uint8_t)(curMhz & 0xFF);
      buf[idx++] = (uint8_t)(minMhz >> 8); buf[idx++] = (uint8_t)(minMhz & 0xFF);
      buf[idx++] = (uint8_t)(maxMhz >> 8); buf[idx++] = (uint8_t)(maxMhz & 0xFF);
      buf[idx++] = (uint8_t)(defMhz >> 8); buf[idx++] = (uint8_t)(defMhz & 0xFF);
      appendStr("MHz");
      break;
    }
    case 6: // Команда привязки
      buf[idx++] = CRSF_PARAM_COMMAND;
      appendStr("Bind");
      buf[idx++] = txBindMode ? 2 : 0;
      buf[idx++] = 50;
      appendStr(txBindMode ? "Binding..." : "Ready");
      break;
    case 7: { // Ширина окна FHSS, МГц (шаг 1 МГц)
      const uint8_t curW = pendingConfigCmd ? pendingHopWidthMhz : fhssWidthMhz;
      const uint8_t maxW = band.maxHopWidthMhz;
      const uint8_t defW = (DEFAULT_HOP_WIDTH_MHZ > maxW) ? maxW : (uint8_t)DEFAULT_HOP_WIDTH_MHZ;
      buf[idx++] = CRSF_PARAM_UINT8;
      appendStr("FHSS");
      buf[idx++] = curW;
      buf[idx++] = HOP_MIN_WIDTH_MHZ;
      buf[idx++] = maxW;
      buf[idx++] = defW;
      appendStr("MHz");
      break;
    }
    default:
      return;
  }
  sendCrsfFrameToRadio(CRSF_TYPE_PARAM_ENTRY, buf, idx);
}

static inline void handleTxParamWrite(uint8_t paramId, uint16_t val) {
  bool refreshFreqEntry = false;
  switch (paramId) {
    case 1:
      if (val <= 1) {
        pendingProfile     = (RfProfile)val;
        pendingFreqHalfMhz = pendingConfigCmd ? pendingFreqHalfMhz : workFreqHalfMhz;
        pendingHopWidthMhz = pendingConfigCmd ? pendingHopWidthMhz : fhssWidthMhz;
        pendingConfigCmd   = true;
        cmdSyncRepeats     = CMD_SYNC_REPEATS;
      }
      break;
    case 2:
      queueTxPowerByIndex((uint8_t)val);
      break;
    case 3:
      queueTxChipPowerDbm((int8_t)constrain((int)val - 9, TX_MIN_CHIP_DBM, TX_MAX_CHIP_DBM));
      break;
    case 4: { // Полоса: val — позиция в списке включённых полос
      const int8_t realIdx = bandRealFromMenu((uint8_t)val);
      if (realIdx >= 0) {
        const FreqBand& nb = FREQ_BANDS[realIdx];
        pendingFreqHalfMhz = nb.defHalfMhz;
        pendingProfile     = pendingConfigCmd ? pendingProfile : workRfProfile;
        pendingConfigCmd   = true;
        cmdSyncRepeats     = CMD_SYNC_REPEATS;
        // Новая полоса может иметь меньший максимум ширины FHSS
        const uint8_t maxW = nb.maxHopWidthMhz;
        pendingHopWidthMhz = (pendingHopWidthMhz < HOP_MIN_WIDTH_MHZ) ? HOP_MIN_WIDTH_MHZ : pendingHopWidthMhz;
        if (pendingHopWidthMhz > maxW) pendingHopWidthMhz = maxW;
        refreshFreqEntry   = true;
        Serial.printf("[TX CFG] Полоса %s: запланирована %.1f МГц, FHSS %u МГц\n",
                      nb.name, pendingFreqHalfMhz * 0.5f, pendingHopWidthMhz);
      }
      break;
    }
    case 5: { // Частота в МГц (абсолютное значение с пульта)
      const uint16_t  curHalf = pendingConfigCmd ? pendingFreqHalfMhz : workFreqHalfMhz;
      const FreqBand& band    = FREQ_BANDS[freqBandIndex(curHalf)];
      uint16_t newHalf = (uint16_t)val * 2;
      newHalf = constrain(newHalf, band.minHalfMhz, band.maxHalfMhz);
      pendingFreqHalfMhz = newHalf;
      pendingProfile     = pendingConfigCmd ? pendingProfile : workRfProfile;
      pendingHopWidthMhz = pendingConfigCmd ? pendingHopWidthMhz : fhssWidthMhz;
      pendingConfigCmd   = true;
      cmdSyncRepeats     = CMD_SYNC_REPEATS;
      Serial.printf("[TX CFG] Запланирована частота %.1f МГц (полоса %s)\n",
                    newHalf * 0.5f, band.name);
      break;
    }
    case 6:
      if (val == 1) startTxBindMode();
      break;
    case 7: { // Ширина окна FHSS, МГц (шаг 1 МГц)
      const uint16_t  curHalf = pendingConfigCmd ? pendingFreqHalfMhz : workFreqHalfMhz;
      const FreqBand& band    = FREQ_BANDS[freqBandIndex(curHalf)];
      pendingHopWidthMhz = (uint8_t)constrain((int)val, (int)HOP_MIN_WIDTH_MHZ, (int)band.maxHopWidthMhz);
      pendingFreqHalfMhz = pendingConfigCmd ? pendingFreqHalfMhz : workFreqHalfMhz;
      pendingProfile     = pendingConfigCmd ? pendingProfile : workRfProfile;
      pendingConfigCmd   = true;
      cmdSyncRepeats     = CMD_SYNC_REPEATS;
      Serial.printf("[TX CFG] Запланирована ширина FHSS %u МГц (полоса %s)\n",
                    pendingHopWidthMhz, band.name);
      break;
    }
  }
  sendCrsfParamEntry(paramId);
  // После смены полосы у полей Freq и FHSS меняются min/max — отправляем их заново,
  // иначе пульт продолжает присылать значения по старым границам полосы.
  if (refreshFreqEntry) {
    sendCrsfParamEntry(5);
    sendCrsfParamEntry(7);
  }
}

static inline void pollTxCrsfUart() {
  static uint8_t rxBuf[64];
  static uint8_t rxPos = 0;

  uint8_t byteIn = 0;
  while (uart_read_bytes(CRSF_UART_NUM, &byteIn, 1, 0) == 1) {
    txCrsfRawCnt++;
    if (rxPos == 0) {
      if (byteIn == CRSF_ADDR_TX_MOD || byteIn == CRSF_ADDR_FC || byteIn == CRSF_ADDR_RADIO) {
        rxBuf[rxPos++] = byteIn;
      }
      continue;
    }
    rxBuf[rxPos++] = byteIn;
    if (rxPos == 2) {
      if (rxBuf[1] < 2 || rxBuf[1] > 62) rxPos = 0;
      continue;
    }
    uint8_t totalLen = rxBuf[1] + 2;
    if (rxPos >= totalLen) {
      uint8_t crc = crsfCrc8(&rxBuf[2], rxBuf[1] - 1);
      if (crc == rxBuf[totalLen - 1]) {
        uint8_t type = rxBuf[2];
        if (type == CRSF_TYPE_RC_CHANNELS && rxBuf[1] >= 24) {
          memcpy(rcChannelsPacked, &rxBuf[3], 22);
          txCrsfRcCnt++;
        } else if (type == CRSF_TYPE_DEVICE_PING) {
          if (rxBuf[1] < 4 || rxBuf[3] == 0x00 || rxBuf[3] == CRSF_ADDR_TX_MOD) {
            txLuaReqCnt++;
            sendCrsfDeviceInfo();
          }
        } else if (type == CRSF_TYPE_PARAM_READ && rxBuf[1] >= 5) {
          if (rxBuf[3] == 0x00 || rxBuf[3] == CRSF_ADDR_TX_MOD) {
            txLuaReqCnt++;
            sendCrsfParamEntry(rxBuf[5]);
          }
        } else if (type == CRSF_TYPE_PARAM_WRITE && rxBuf[1] >= 6) {
          if (rxBuf[3] == 0x00 || rxBuf[3] == CRSF_ADDR_TX_MOD) {
            txLuaReqCnt++;
            uint8_t  pid = rxBuf[5];
            uint16_t v   = rxBuf[6];
            // Параметр 5 (Freq) — UINT16 big-endian
            if (pid == 5 && rxBuf[1] >= 7) v = ((uint16_t)rxBuf[6] << 8) | rxBuf[7];
            handleTxParamWrite(pid, v);
          }
        }
      } else {
        txCrsfCrcErrCnt++;
      }
      rxPos = 0;
    }
  }
}

#else // RX NODE: Отправка RC-каналов и LinkStats в полётный контроллер

static inline void sendCrsfRcChannelsToFc(const uint8_t rc22[22]) {
  uint8_t frame[26];
  frame[0] = CRSF_ADDR_FC;
  frame[1] = 24;
  frame[2] = CRSF_TYPE_RC_CHANNELS;
  memcpy(&frame[3], rc22, 22);
  frame[25] = crsfCrc8(&frame[2], 23);
  crsfSerial.write(frame, sizeof(frame));
}

static inline void sendCrsfLinkStatsToFc() {
  CrsfLinkStats st = {};
  uint8_t rssiAbs = (lastRssi < -120.0f) ? 120 : (uint8_t)constrain((int)(-lastRssi), 1, 120);
  st.uplink_RSSI_1         = rssiAbs;
  st.uplink_RSSI_2         = rssiAbs;
  st.uplink_Link_quality   = currentLq;
  st.uplink_SNR            = (int8_t)constrain((int)lastSnr, -30, 30);
  st.active_antenna        = 0;
  st.rf_Mode               = (currentRfProfile == PROF_LR) ? 1 : 2;
  st.uplink_TX_Power       = getCrsfPowerEnum(rxReportedPwrIdx);
  st.downlink_RSSI         = rssiAbs;
  st.downlink_Link_quality = currentLq;
  st.downlink_SNR          = st.uplink_SNR;

  uint8_t frame[14];
  frame[0] = CRSF_ADDR_FC;
  frame[1] = sizeof(CrsfLinkStats) + 2;
  frame[2] = CRSF_TYPE_LINK_STATS;
  memcpy(&frame[3], &st, sizeof(CrsfLinkStats));
  frame[13] = crsfCrc8(&frame[2], sizeof(CrsfLinkStats) + 1);
  crsfSerial.write(frame, sizeof(frame));
}

#endif // IS_TX_NODE
