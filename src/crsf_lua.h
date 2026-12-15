#pragma once
// crsf_lua.h — CRSF UART, телеметрия LinkStats для FC и Lua-меню EdgeTX/ELRS (16 параметров)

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

extern uint32_t txCrsfRawCnt;
extern uint32_t txCrsfCrcErrCnt;

static inline void crsfDuplexSetRx() {
  gpio_set_direction((gpio_num_t)PIN_SPORT, GPIO_MODE_INPUT);
  if (s_crsfInvert) {
    gpio_set_pull_mode((gpio_num_t)PIN_SPORT, GPIO_PULLDOWN_ONLY);
  } else {
    gpio_set_pull_mode((gpio_num_t)PIN_SPORT, GPIO_PULLUP_ONLY);
  }
  esp_rom_gpio_connect_in_signal(PIN_SPORT, s_crsfRxSig, false);
}

static inline void crsfDuplexSetTx() {
  if (s_crsfInvert) {
    esp_rom_gpio_connect_in_signal(GPIO_MATRIX_CONST_ZERO_INPUT, s_crsfRxSig, false);
  } else {
    esp_rom_gpio_connect_in_signal(GPIO_MATRIX_CONST_ONE_INPUT, s_crsfRxSig, false);
  }
  gpio_set_pull_mode((gpio_num_t)PIN_SPORT, GPIO_FLOATING);
  gpio_set_direction((gpio_num_t)PIN_SPORT, GPIO_MODE_OUTPUT);
  esp_rom_gpio_connect_out_signal(PIN_SPORT, s_crsfTxSig, false, false);
}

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
  char devName[24];
  snprintf(devName, sizeof(devName), "KB_TOPAZ%s", txBindMode ? " BIND" : "");
  size_t nLen = strlen(devName) + 1;
  memcpy(&buf[idx], devName, nLen);
  idx += nLen;
  const char* magic = "ELRS";
  memcpy(&buf[idx], magic, 4); idx += 4;
  memset(&buf[idx], 0, 8);     idx += 8;
  buf[idx++] = 19; // 19 параметров (1..14 + Phr Char + Phrase Set + Prof Sw Ch + Jam Thr + Band Auto)
  buf[idx++] = 0;
  sendCrsfFrameToRadio(CRSF_TYPE_DEVICE_INFO, buf, idx);
}

// Редактор BIND-фразы (черновик живёт в RAM TX; в NVS попадает только после
// успешной миграции: RX подтвердил -> оба узла переключились на хопе commitHop)
static const char PHRASE_CHARSET[] =
  "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789-_";
static char    s_phraseDraft[BIND_PHRASE_LEN] = "";
static uint8_t s_phraseDraftLen = 0;

static inline void sendCrsfParamEntry(uint8_t paramId) {
  uint8_t buf[96];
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

  buf[idx++] = 0;
  const uint16_t  targetHalf = pendingConfigCmd ? pendingFreqHalfMhz : workFreqHalfMhz;
  const uint8_t   bandIdx    = freqBandIndex(targetHalf);
  const FreqBand& band       = FREQ_BANDS[bandIdx];
  switch (paramId) {
    case 1:
      buf[idx++] = CRSF_PARAM_TEXT_SEL;
      appendStr("RF Profile");
      appendStr("Fast 50Hz;LR 250k/SF7");
      buf[idx++] = (uint8_t)(pendingConfigCmd ? pendingProfile : workRfProfile);
      buf[idx++] = 0; buf[idx++] = 1; buf[idx++] = 0;
      appendStr("");
      break;
    case 2:
      buf[idx++] = CRSF_PARAM_TEXT_SEL;
      appendStr("TX Power");
      appendStr("25mW;50mW;100mW;250mW;500mW;1000mW");
      buf[idx++] = currentPowerIdx;
      buf[idx++] = 0; buf[idx++] = NUM_POWER_LEVELS - 1; buf[idx++] = DEFAULT_POWER_IDX;
      appendStr("");
      break;
    case 3:
      buf[idx++] = CRSF_PARAM_UINT8;
      appendStr("Fine Pwr(+9)");
      buf[idx++] = (uint8_t)(currentChipDbm + 9);
      buf[idx++] = 0; buf[idx++] = 31; buf[idx++] = 9;
      appendStr("dBm");
      break;
    case 4: {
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
    case 5: {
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
    case 6:
      buf[idx++] = CRSF_PARAM_COMMAND;
      appendStr("Bind");
      buf[idx++] = txBindMode ? 2 : 0;
      buf[idx++] = 50;
      appendStr(txBindMode ? "Binding..." : "Ready");
      break;
    case 7: {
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
    case 8: {
      const uint8_t curSync = pendingConfigCmd ? pendingSyncFreqCnt : syncFreqCnt;
      buf[idx++] = CRSF_PARAM_UINT8;
      appendStr("Sync Freqs");
      buf[idx++] = curSync;
      buf[idx++] = SYNC_FREQ_MIN;
      buf[idx++] = SYNC_FREQ_MAX;
      buf[idx++] = DEFAULT_SYNC_FREQ_CNT;
      appendStr("ch");
      break;
    }
    case 9: // Фоновое зондирование по 2 точкам спектра полосы на RX
      buf[idx++] = CRSF_PARAM_TEXT_SEL;
      appendStr("Spec Scan");
      appendStr("Off;On");
      buf[idx++] = specScanEnabled ? 1 : 0;
      buf[idx++] = 0; buf[idx++] = 1; buf[idx++] = 1;
      appendStr("");
      break;
    case 10: // Автоуход в чистый участок BEST / REC
      buf[idx++] = CRSF_PARAM_TEXT_SEL;
      appendStr("Auto Retune");
      appendStr("Off;On");
      buf[idx++] = autoRetuneEnabled ? 1 : 0;
      buf[idx++] = 0; buf[idx++] = 1; buf[idx++] = 0;
      appendStr("");
      break;
    case 11: // Автопереход на BW 250 кГц / SF7 при заградительном глушении
      buf[idx++] = CRSF_PARAM_TEXT_SEL;
      appendStr("Auto LR(SF7)");
      appendStr("Off;On;Auto+Back");
      buf[idx++] = (autoLrMode <= AUTO_LR_BACK) ? autoLrMode : 0;
      buf[idx++] = 0; buf[idx++] = 2; buf[idx++] = 0;
      appendStr("");
      break;
    case 12: { // Режим OSD: Off / OSD1 / OSD2
      const uint8_t effOsd = evalOsdModeFromRc(rcChannelsPacked, osdSwitchIdx, osdModeCfg);
      buf[idx++] = CRSF_PARAM_TEXT_SEL;
      appendStr("OSD Mode");
      appendStr("Off;OSD1;OSD2");
      buf[idx++] = effOsd;
      buf[idx++] = 0; buf[idx++] = 2; buf[idx++] = 1;
      appendStr("");
      break;
    }
    case 13: // Тумблер переключения режимов OSD (Off или CH5..CH16)
      buf[idx++] = CRSF_PARAM_TEXT_SEL;
      appendStr("OSD Sw Ch");
      appendStr("Off;5;6;7;8;9;10;11;12;13;14;15;16");
      buf[idx++] = (osdSwitchIdx <= OSD_SW_MAX_IDX) ? osdSwitchIdx : 0;
      buf[idx++] = 0; buf[idx++] = OSD_SW_MAX_IDX; buf[idx++] = 0;
      appendStr("");
      break;
    case 14: { // Шаг сканирования спектра OSD2: 0.25 / 0.5 / 1 / 2 / 4 МГц
      buf[idx++] = CRSF_PARAM_TEXT_SEL;
      appendStr("Spec Step");
      appendStr("0.25;0.5;1;2;4");
      buf[idx++] = (specStepIdx < SPEC_STEP_IDX_COUNT) ? specStepIdx : (uint8_t)SPEC_STEP_DEFAULT_IDX;
      buf[idx++] = 0;
      buf[idx++] = (uint8_t)(SPEC_STEP_IDX_COUNT - 1);
      buf[idx++] = (uint8_t)SPEC_STEP_DEFAULT_IDX;
      appendStr("MHz");
      break;
    }
    case 15: // Поштучный ввод фразы: 0..63 — символ, 64 — DEL, 65 — CLEAR
      buf[idx++] = CRSF_PARAM_UINT8;
      appendStr("Phr Char");
      buf[idx++] = s_phraseDraftLen;
      buf[idx++] = 0; buf[idx++] = 65; buf[idx++] = 0;
      appendStr("");
      break;
    case 16: { // Команда «Применить»: миграция фразы TX->RX по живому каналу
      // Семантика COMMAND как у «Bind» (param 6): 0 = свободно, 2 = выполняется.
      // Значение 1 скрипт ELRS принимает за «уже идёт» и висит в «установке».
      char st[BIND_PHRASE_LEN + 10];
      if (txPhraseMigActive)          snprintf(st, sizeof(st), "Sending...");
      else if (s_phraseDraftLen == 0) snprintf(st, sizeof(st), "(empty)");
      else if (s_phraseDraftLen < PHRASE_MIN_LEN)
        snprintf(st, sizeof(st), "%s (short)", s_phraseDraft);
      else                            snprintf(st, sizeof(st), "%s", s_phraseDraft);
      buf[idx++] = CRSF_PARAM_COMMAND;
      appendStr("Phrase Set");
      buf[idx++] = txPhraseMigActive ? 2 : 0;
      buf[idx++] = 50;
      appendStr(st);
      break;
    }
    case 17: // Тумблер профиля РЧ: Off или CH5..CH16 (3 позиции: F50 / LR / Auto)
      buf[idx++] = CRSF_PARAM_TEXT_SEL;
      appendStr("Prof Sw Ch");
      appendStr("Off;5;6;7;8;9;10;11;12;13;14;15;16");
      buf[idx++] = (profSwIdx <= OSD_SW_MAX_IDX) ? profSwIdx : 0;
      buf[idx++] = 0; buf[idx++] = OSD_SW_MAX_IDX; buf[idx++] = 0;
      appendStr("");
      break;
    case 18: { // Критерий зашумления: порог RSSI (дБм), выше которого полоса/бин считается занятым
      char thrNames[64];
      size_t tl = 0;
      thrNames[0] = '\0';
      for (uint8_t i = 0; i < JAM_THR_COUNT && tl < sizeof(thrNames) - 8; i++) {
        if (i) thrNames[tl++] = ';';
        tl += (size_t)snprintf(thrNames + tl, sizeof(thrNames) - tl, "%d", (int)JAM_THR_DBM[i]);
      }
      buf[idx++] = CRSF_PARAM_TEXT_SEL;
      appendStr("Jam Thr");
      appendStr(thrNames);
      buf[idx++] = (jamThrIdx < JAM_THR_COUNT) ? jamThrIdx : (uint8_t)JAM_THR_DEFAULT_IDX;
      buf[idx++] = 0; buf[idx++] = (uint8_t)(JAM_THR_COUNT - 1); buf[idx++] = 0;
      appendStr("dBm");
      break;
    }
    case 19: // Автомиграция FHSS в чистый под-диапазон (в пределах полосы)
      buf[idx++] = CRSF_PARAM_TEXT_SEL;
      appendStr("Band Auto");
      appendStr("Off;On");
      buf[idx++] = bandAutoEnabled ? 1 : 0;
      buf[idx++] = 0; buf[idx++] = 1; buf[idx++] = 0;
      appendStr("");
      break;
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
        autoLrEngaged      = false;
        pendingProfile     = (RfProfile)val;
        pendingFreqHalfMhz = pendingConfigCmd ? pendingFreqHalfMhz : workFreqHalfMhz;
        pendingHopWidthMhz = pendingConfigCmd ? pendingHopWidthMhz : fhssWidthMhz;
        pendingSyncFreqCnt = pendingConfigCmd ? pendingSyncFreqCnt : syncFreqCnt;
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
    case 4: {
      const int8_t realIdx = bandRealFromMenu((uint8_t)val);
      if (realIdx >= 0) {
        const FreqBand& nb = FREQ_BANDS[realIdx];
        const uint8_t curW = pendingConfigCmd ? pendingHopWidthMhz : fhssWidthMhz;
        pendingFreqHalfMhz = nb.defHalfMhz;
        pendingProfile     = pendingConfigCmd ? pendingProfile : workRfProfile;
        pendingSyncFreqCnt = pendingConfigCmd ? pendingSyncFreqCnt : syncFreqCnt;
        const uint8_t maxW = nb.maxHopWidthMhz;
        pendingHopWidthMhz = (curW < HOP_MIN_WIDTH_MHZ) ? HOP_MIN_WIDTH_MHZ : curW;
        if (pendingHopWidthMhz > maxW) pendingHopWidthMhz = maxW;
        pendingConfigCmd   = true;
        cmdSyncRepeats     = CMD_SYNC_REPEATS;
        refreshFreqEntry   = true;
        Serial.printf("[TX CFG] Полоса %s: %.1f МГц, FHSS %u МГц\n",
                      nb.name, pendingFreqHalfMhz * 0.5f, pendingHopWidthMhz);
      }
      break;
    }
    case 5: {
      const uint16_t  curHalf = pendingConfigCmd ? pendingFreqHalfMhz : workFreqHalfMhz;
      const FreqBand& band    = FREQ_BANDS[freqBandIndex(curHalf)];
      uint16_t newHalf = constrain((uint16_t)(val * 2), band.minHalfMhz, band.maxHalfMhz);
      pendingFreqHalfMhz = newHalf;
      pendingProfile     = pendingConfigCmd ? pendingProfile : workRfProfile;
      pendingHopWidthMhz = pendingConfigCmd ? pendingHopWidthMhz : fhssWidthMhz;
      pendingSyncFreqCnt = pendingConfigCmd ? pendingSyncFreqCnt : syncFreqCnt;
      pendingConfigCmd   = true;
      cmdSyncRepeats     = CMD_SYNC_REPEATS;
      break;
    }
    case 6:
      if (val == 1) startTxBindMode();
      break;
    case 7: {
      const uint16_t  curHalf = pendingConfigCmd ? pendingFreqHalfMhz : workFreqHalfMhz;
      const FreqBand& band    = FREQ_BANDS[freqBandIndex(curHalf)];
      pendingHopWidthMhz = (uint8_t)constrain((int)val, (int)HOP_MIN_WIDTH_MHZ, (int)band.maxHopWidthMhz);
      pendingFreqHalfMhz = pendingConfigCmd ? pendingFreqHalfMhz : workFreqHalfMhz;
      pendingProfile     = pendingConfigCmd ? pendingProfile : workRfProfile;
      pendingSyncFreqCnt = pendingConfigCmd ? pendingSyncFreqCnt : syncFreqCnt;
      pendingConfigCmd   = true;
      cmdSyncRepeats     = CMD_SYNC_REPEATS;
      break;
    }
    case 8: {
      pendingSyncFreqCnt = (uint8_t)constrain((int)val, (int)SYNC_FREQ_MIN, (int)SYNC_FREQ_MAX);
      pendingFreqHalfMhz = pendingConfigCmd ? pendingFreqHalfMhz : workFreqHalfMhz;
      pendingProfile     = pendingConfigCmd ? pendingProfile : workRfProfile;
      pendingHopWidthMhz = pendingConfigCmd ? pendingHopWidthMhz : fhssWidthMhz;
      pendingConfigCmd   = true;
      cmdSyncRepeats     = CMD_SYNC_REPEATS;
      break;
    }
    case 9:
      specScanEnabled = (val != 0);
      saveSettingsToNvs();
      cmdSyncRepeats  = 4;
      Serial.printf("[TX CFG] Spec Scan (зондирование спектра): %s\n", specScanEnabled ? "ON" : "OFF");
      break;
    case 10:
      autoRetuneEnabled = (val != 0);
      saveSettingsToNvs();
      cmdSyncRepeats    = 4;
      Serial.printf("[TX CFG] Auto-Retune: %s\n", autoRetuneEnabled ? "ON" : "OFF");
      break;
    case 11:
      autoLrMode = (uint8_t)constrain((int)val, (int)AUTO_LR_OFF, (int)AUTO_LR_BACK);
      if (autoLrMode == AUTO_LR_OFF) autoLrEngaged = false;
      saveSettingsToNvs();
      cmdSyncRepeats = 4;
      Serial.printf("[TX CFG] Auto-LR(SF7): %u\n", autoLrMode);
      break;
    case 12:
      osdModeCfg   = (uint8_t)constrain((int)val, (int)OSD_MODE_OFF, (int)OSD_MODE_2);
      osdSwitchIdx = 0; // ручной выбор из меню переводит управление OSD в ручной режим
      saveSettingsToNvs();
      cmdSyncRepeats = 4;
      sendCrsfParamEntry(13);
      Serial.printf("[TX CFG] OSD Mode: %u (ручной)\n", osdModeCfg);
      break;
    case 13:
      osdSwitchIdx = (uint8_t)constrain((int)val, 0, (int)OSD_SW_MAX_IDX);
      saveSettingsToNvs();
      cmdSyncRepeats = 4;
      sendCrsfParamEntry(12);
      if (osdSwitchIdx == 0) Serial.println("[TX CFG] OSD Switch: Off");
      else Serial.printf("[TX CFG] OSD Switch: CH%u\n", (unsigned)(osdSwitchIdx + 4));
      break;
    case 14: { // Шаг сканирования спектра: TX сохраняет и рассылает RX в поле CTRL specStepIdx
      specStepIdx = (uint8_t)constrain((int)val, 0, (int)(SPEC_STEP_IDX_COUNT - 1));
      saveSettingsToNvs();
      cmdSyncRepeats = 4;
      static const char* const stepNames[SPEC_STEP_IDX_COUNT] = {"0.25", "0.5", "1", "2", "4"};
      Serial.printf("[TX CFG] Spec Step: %s MHz\n", stepNames[specStepIdx]);
      break;
    }
    case 15: // Поштучный редактор BIND-фразы
      if (val == 64) {           // DEL — удалить последний символ
        if (s_phraseDraftLen > 0) s_phraseDraft[--s_phraseDraftLen] = '\0';
      } else if (val == 65) {    // CLEAR — очистить черновик
        s_phraseDraft[0] = '\0';
        s_phraseDraftLen = 0;
      } else if (val < 64 && s_phraseDraftLen < BIND_PHRASE_LEN - 1) {
        s_phraseDraft[s_phraseDraftLen++] = PHRASE_CHARSET[val];
        s_phraseDraft[s_phraseDraftLen] = '\0';
      }
      break;
    case 18: // Критерий зашумления (порог RSSI для спектра и автомиграции)
      jamThrIdx = (uint8_t)constrain((int)val, 0, (int)(JAM_THR_COUNT - 1));
      saveSettingsToNvs();
      Serial.printf("[TX CFG] Jam Thr: %d dBm\n", (int)JAM_THR_DBM[jamThrIdx]);
      break;
    case 19: // Автомиграция FHSS в чистый под-диапазон: вкл/выкл
      bandAutoEnabled = (val != 0);
      saveSettingsToNvs();
      Serial.println(bandAutoEnabled ? "[TX CFG] Band Auto: On" : "[TX CFG] Band Auto: Off");
      break;
    case 17: // Выбор канала тумблера профиля РЧ
      profSwIdx      = (uint8_t)constrain((int)val, 0, (int)OSD_SW_MAX_IDX);
      saveSettingsToNvs();
      cmdSyncRepeats = 4;
      txLastProfSwPos = 0xFF; // переприменить профиль уже на новом канале
      if (profSwIdx == 0) Serial.println("[TX CFG] Prof Switch: Off");
      else Serial.printf("[TX CFG] Prof Switch: CH%u\n", (unsigned)(profSwIdx + 4));
      break;
    case 16: // «Применить»: запустить миграцию фразы TX->RX
      if ((val == 1 || val == 2) && !txPhraseMigActive && s_phraseDraftLen >= PHRASE_MIN_LEN) {
        memcpy(txPhraseMig, s_phraseDraft, s_phraseDraftLen + 1);
        txPhraseMig[s_phraseDraftLen] = '\0';
        txPhraseMigStartMs  = millis();
        txPhraseCommitHop   = (uint32_t)(millis() / HOP_PERIOD_MS) + 8;
        txPhraseMigOk       = false;
        txPhraseMigActive   = true;
        cmdSyncRepeats      = CMD_SYNC_REPEATS;
        Serial.printf("[TX CFG] Миграция фразы '%s': переключение на хопе %lu\n",
                      txPhraseMig, (unsigned long)txPhraseCommitHop);
      }
      break;
  }
  sendCrsfParamEntry(paramId);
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

#else // RX NODE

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
