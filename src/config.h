#pragma once
// config.h — CRSF <-> Semtech LR2021 (ESP32-S3, Smart-FHSS, Sync 1..4, SpecScan, Auto-Retune, Auto-LR, OSD1/OSD2)

#include <Arduino.h>
#include <SPI.h>
#include <RadioLib.h>
#include <Preferences.h>
#include <esp_task_wdt.h>
#include <esp_idf_version.h>
#include <driver/uart.h>
#include <driver/gpio.h>
#include <stddef.h>

#ifndef IS_TX_NODE
#define IS_TX_NODE 1
#endif

#ifndef BIND_PHRASE
#define BIND_PHRASE "my-secret-lr2021-phrase"
#endif

// RUNTIME-фраза: загружается из NVS при старте; меняется через Lua-меню TX
// (миграция передаёт новую фразу по живому каналу старым ключом, оба узла
// перестраивают uid/ключи одновременно на границе хопа commitHop)
#define BIND_PHRASE_LEN   24   // буфер фразы (23 символа + NUL)
#define PHRASE_MIN_LEN    4    // минимальная длина фразы
extern char bindPhrase[BIND_PHRASE_LEN];

#define FW_VERSION_STR "1.3"

#define PIN_SPI_SCK    12
#define PIN_SPI_MISO   13
#define PIN_SPI_MOSI   11
#define PIN_LR_NSS     10
#define PIN_LR_BUSY    14
#define PIN_LR_RST     9
#define PIN_LR_IRQ     8
#define PIN_LED        2
#define PIN_BTN        0

#define PIN_OSD_SCK    16
#define PIN_OSD_MISO   21
#define PIN_OSD_MOSI   47
#define PIN_OSD_CS     38

#if IS_TX_NODE
  #define PIN_FAN          4
  #define PIN_SPORT        17
  #define CRSF_UART_INVERT 1
#else
  #define PIN_UART_RX      18
  #define PIN_UART_TX      17
#endif

#define BTN_DEBOUNCE_MS       50UL
#define BTN_RESET_HOLD_MS     5000UL

#define MIN_FREQ_HALF_MHZ     300
#define MAX_FREQ_HALF_MHZ     5000
#define DEFAULT_FREQ_HALF_MHZ 630    // 315 МГц — центр полосы 315M (рабочая частота по умолчанию)

// Включена только полоса 315M: все передачи (RC/CTRL/телеметрия/BIND/зонды спектра)
// идут исключительно в ней; сохранённые в NVS частоты других полос отбраковываются
// при старте с откатом на дефолт 315 МГц
#define BAND_ENABLE_150M 0
#define BAND_ENABLE_315M 1
#define BAND_ENABLE_500M 0
#define BAND_ENABLE_700M 0
#define BAND_ENABLE_900M 0
#define BAND_ENABLE_2G4  0

struct FreqBand {
  const char* name;
  uint16_t    minHalfMhz;
  uint16_t    maxHalfMhz;
  uint16_t    defHalfMhz;
  uint8_t     maxHopWidthMhz;
  uint8_t     enabled;
};
static const FreqBand FREQ_BANDS[] = {
  { "150M",  300,  340,  300,   8, BAND_ENABLE_150M },
  { "315M",  580,  680,  630,  16, BAND_ENABLE_315M },
  { "500M",  920, 1080, 1000,  25, BAND_ENABLE_500M },
  { "700M", 1300, 1500, 1400,  30, BAND_ENABLE_700M },
  { "900M", 1660, 1920, 1800,  40, BAND_ENABLE_900M },
  { "2.4G", 4800, 5000, 4900, 100, BAND_ENABLE_2G4  },
};
#define NUM_FREQ_BANDS (sizeof(FREQ_BANDS) / sizeof(FREQ_BANDS[0]))

static_assert(BAND_ENABLE_150M || BAND_ENABLE_315M || BAND_ENABLE_500M ||
              BAND_ENABLE_700M || BAND_ENABLE_900M || BAND_ENABLE_2G4,
              "At least one frequency band must be enabled");

static inline uint8_t bandMenuCount() {
  uint8_t n = 0;
  for (uint8_t i = 0; i < NUM_FREQ_BANDS; i++) if (FREQ_BANDS[i].enabled) n++;
  return n;
}

static inline int8_t bandRealFromMenu(uint8_t menuIdx) {
  for (uint8_t i = 0; i < NUM_FREQ_BANDS; i++) {
    if (!FREQ_BANDS[i].enabled) continue;
    if (menuIdx == 0) return (int8_t)i;
    menuIdx--;
  }
  return -1;
}

static inline int8_t bandMenuFromReal(uint8_t realIdx) {
  int8_t menuIdx = 0;
  for (uint8_t i = 0; i < NUM_FREQ_BANDS; i++) {
    if (!FREQ_BANDS[i].enabled) continue;
    if (i == realIdx) return menuIdx;
    menuIdx++;
  }
  return -1;
}

static inline bool bandEnabledForHalf(uint16_t halfMhz) {
  for (uint8_t i = 0; i < NUM_FREQ_BANDS; i++) {
    const FreqBand& b = FREQ_BANDS[i];
    if (halfMhz >= b.minHalfMhz && halfMhz <= b.maxHalfMhz) return b.enabled != 0;
  }
  return false;
}

static inline uint8_t freqBandIndex(uint16_t halfMhz) {
  uint8_t  best     = 0xFF;
  uint32_t bestDist = 0xFFFFFFFFUL;
  for (uint8_t i = 0; i < NUM_FREQ_BANDS; i++) {
    const FreqBand& b = FREQ_BANDS[i];
    if (!b.enabled) continue;
    if (best == 0xFF) best = i;
    if (halfMhz >= b.minHalfMhz && halfMhz <= b.maxHalfMhz) return i;
    uint32_t dist = (halfMhz < b.minHalfMhz) ? (uint32_t)(b.minHalfMhz - halfMhz)
                                             : (uint32_t)(halfMhz - b.maxHalfMhz);
    if (dist < bestDist) { bestDist = dist; best = i; }
  }
  return best;
}

#define HOP_MIN_WIDTH_MHZ        2
#define DEFAULT_HOP_WIDTH_MHZ    16
#define HOP_PERIOD_MS            250UL

#define SYNC_FREQ_MIN            1
#define SYNC_FREQ_MAX            4
#define DEFAULT_SYNC_FREQ_CNT    2
#define SYNC_HOP_PERIOD          4

enum AutoLrMode : uint8_t {
  AUTO_LR_OFF   = 0,
  AUTO_LR_LATCH = 1,
  AUTO_LR_BACK  = 2
};

enum OsdMode : uint8_t {
  OSD_MODE_OFF = 0,
  OSD_MODE_1   = 1,   // телеметрия радиоканала и предупреждения об угрозах
  OSD_MODE_2   = 2    // анализатор спектра текущей полосы + лучшая чистая частота BEST
};

// Переключатель OSD с пульта: 0 = выкл (ручной выбор), 1..12 = каналы CH5..CH16
#define OSD_SW_MAX_IDX           12

#define AUTO_RETUNE_COOLDOWN_MS  8000UL
#define AUTO_LR_COOLDOWN_MS      6000UL
#define AUTO_LR_RECOVER_MS       20000UL
#define SPEC_MAX_BINS            528   // 900M-полоса при шаге 0.25 МГц: 521 бин
// Варианты шага сканирования спектра (в единицах 250 кГц): 0.25 / 0.5 / 1 / 2 / 4 МГц
#define SPEC_STEP_IDX_COUNT      5
#define SPEC_STEP_DEFAULT_IDX    2
static inline uint8_t specStepUnitsFromIdx(uint8_t idx) {
  static const uint8_t units[SPEC_STEP_IDX_COUNT] = {1, 2, 4, 8, 16};
  return units[(idx < SPEC_STEP_IDX_COUNT) ? idx : SPEC_STEP_DEFAULT_IDX];
}

// Критерий зашумленности (настраивается в Lua): бин/средний шум выше порога = занят
static const int8_t JAM_THR_DBM[] = { -95, -90, -86, -82, -78, -74, -70, -66, -62 };
#define JAM_THR_COUNT       (sizeof(JAM_THR_DBM) / sizeof(JAM_THR_DBM[0]))
#define JAM_THR_DEFAULT_IDX 4       // -78 dBm

#define AUTO_MODE_BIT_RETUNE     0x01
#define AUTO_MODE_BIT_ALR_LATCH  0x02
#define AUTO_MODE_BIT_ALR_BACK   0x04
#define AUTO_MODE_BIT_SCAN       0x08

struct HopPlan {
  uint16_t startHalf;
  uint8_t  count;
};

static inline HopPlan computeHopPlan(uint16_t centerHalf, uint8_t widthMhz) {
  const FreqBand& band = FREQ_BANDS[freqBandIndex(centerHalf)];
  uint8_t w = widthMhz;
  if (w < HOP_MIN_WIDTH_MHZ) w = HOP_MIN_WIDTH_MHZ;
  if (w > band.maxHopWidthMhz) w = band.maxHopWidthMhz;
  int32_t start = (int32_t)centerHalf - (int32_t)w;
  int32_t end   = start + 2 * (int32_t)w;
  if (start < band.minHalfMhz) start = band.minHalfMhz;
  if (end > band.maxHalfMhz) { end = band.maxHalfMhz; start = end - 2 * (int32_t)w; }
  if (start < band.minHalfMhz) start = band.minHalfMhz;
  HopPlan p;
  p.startHalf = (uint16_t)start;
  p.count     = (uint8_t)(((end - start) / 2) + 1);
  return p;
}

// Распаковка 11-битного канала CRSF (chIdx = 0..15 для CH1..CH16; ~172=1000us, ~992=1500us, ~1811=2000us)
static inline uint16_t unpackCrsfChannel(const uint8_t rc[22], uint8_t chIdx) {
  if (chIdx >= 16) return 992;
  const uint16_t bitOff  = (uint16_t)chIdx * 11u;
  const uint8_t  byteIdx = (uint8_t)(bitOff >> 3);
  const uint8_t  shift   = (uint8_t)(bitOff & 7u);
  const uint32_t b0 = rc[byteIdx];
  const uint32_t b1 = rc[byteIdx + 1];
  const uint32_t b2 = (byteIdx + 2 < 22) ? rc[byteIdx + 2] : 0;
  return (uint16_t)(((b0 | (b1 << 8) | (b2 << 16)) >> shift) & 0x07FFu);
}

// 3-поз. тумблер пульта: верх (<650) -> OSD1, середина (650..1350) -> OSD2, низ (>1350) -> OSD Off
static inline uint8_t evalOsdModeFromRc(const uint8_t rc[22], uint8_t swIdx, uint8_t fallbackMode) {
  if (swIdx == 0 || swIdx > OSD_SW_MAX_IDX) return (fallbackMode <= OSD_MODE_2) ? fallbackMode : OSD_MODE_1;
  const uint16_t v = unpackCrsfChannel(rc, (uint8_t)(swIdx + 3)); // swIdx 1 -> CH5 (индекс 4)
  if (v == 0) return (fallbackMode <= OSD_MODE_2) ? fallbackMode : OSD_MODE_1;
  if (v < 650)  return OSD_MODE_1;
  if (v <= 1350) return OSD_MODE_2;
  return OSD_MODE_OFF;
}

// Переключение РЧ-профиля тумблером пульта (3 позиции на CH5..CH16):
// верх (<650) -> жёстко Fast 50, середина (650..1350) -> жёстко LR 250k/SF7,
// низ (>1350) -> Auto (старт с Fast 50, авто-даунгрейд в LR при глушении и возврат)
enum ProfSwPos : uint8_t {
  PROF_SW_F50  = 0,
  PROF_SW_LR   = 1,
  PROF_SW_AUTO = 2
};

static inline uint8_t evalProfileSwFromRc(const uint8_t rc[22], uint8_t swIdx) {
  if (swIdx == 0 || swIdx > OSD_SW_MAX_IDX) return 0xFF;
  const uint16_t v = unpackCrsfChannel(rc, (uint8_t)(swIdx + 3)); // swIdx 1 -> CH5 (индекс 4)
  if (v == 0) return 0xFF;
  if (v < 650)   return PROF_SW_F50;
  if (v <= 1350) return PROF_SW_LR;
  return PROF_SW_AUTO;
}

// Единственная частота BIND: 314 МГц (628 half-MHz), внутри полосы 315M.
// HF-BIND (2.4G) отключён, т.к. BAND_ENABLE_2G4 = 0 — привязка только на 314 МГц.
#define BIND_FREQ_LF_HALF_MHZ 628
#define BIND_FREQ_HF_HALF_MHZ 4800

static inline uint16_t bindFreqHalfMhzFor(uint16_t workHalfMhz) {
  const FreqBand& hfBand = FREQ_BANDS[NUM_FREQ_BANDS - 1];
  return (hfBand.enabled && workHalfMhz >= hfBand.minHalfMhz) ? BIND_FREQ_HF_HALF_MHZ
                                                              : BIND_FREQ_LF_HALF_MHZ;
}

#define TX_INTERVAL_FAST_MS   20UL
#define TX_INTERVAL_LR_MS     48UL
#define CTRL_INTERVAL_MS      150UL
#define TX_TIMEOUT_MS         80UL
#define TX_BIND_DURATION_MS   8000UL
#define RX_LOST_SYNC_MS       1500UL
#define RX_RESCAN_MS          500UL
#define CMD_SYNC_REPEATS      16

#define HOP_MAX_CHANNELS      16
#define AFH_BLOCK_THRESHOLD   40
#define AFH_MIN_CLEAN         6
#define AFH_REHAB_MS          2000UL
#define AFH_LOW_SNR_DB        (-7.0f)
#define TELEM_EVERY_PKTS      8
#define MASK_COUNTDOWN_HOPS   8
#define MASK_FALLBACK_MS      10000UL
#define REV_WINDOW_START_MS   190UL
#define REV_WINDOW_LEN_MS     56UL
#define REV_SEND_OFFSET_MS    202UL
#define REV_SEND_WINDOW_MS    18UL

#define THREAT_JAM            0x01
#define THREAT_SPOOF          0x02
#define THREAT_LOW_SNR        0x04
#define THREAT_BARRAGE        0x08
#define TELEM_FLAG_PHRASE_OK  0x10  // RX принял новую BIND-фразу (подтверждение миграции)
#define THREAT_BAND_OK        0x20  // RX нашёл чистый под-диапазон (bestFreqHalf = его центр)

#define TX_MIN_CHIP_DBM     (-9)
#define TX_MAX_CHIP_DBM     (22)
#define NUM_POWER_LEVELS    6
#define DEFAULT_POWER_IDX   2
#define BIND_TX_POWER_IDX   2

static const int8_t   TX_POWER_CHIP_DBM[NUM_POWER_LEVELS]    = { -9, -5,  0,   6,  12,   18 };
static const uint16_t TX_POWER_MW_TABLE[NUM_POWER_LEVELS]    = { 25, 50, 100, 250, 500, 1000 };
static const int8_t   TX_POWER_CHIP_DBM_HF[NUM_POWER_LEVELS] = { -9, -7, -5,  -3,  -1,    0 };
static const uint8_t  CRSF_POWER_ENUM[NUM_POWER_LEVELS]      = {  2,  8,   3,   7,   4,    5 };

static inline bool isHfFreqHalfMhz(uint16_t halfMhz) { return halfMhz >= 3000; }

static const uint32_t rfswitch_dio_pins[] = {
  RADIOLIB_LR2021_DIO5, RADIOLIB_LR2021_DIO6, RADIOLIB_LR2021_DIO8, RADIOLIB_NC, RADIOLIB_NC
};
static const Module::RfSwitchMode_t rfswitch_table[] = {
  { LR2021::MODE_STBY,  { LOW,  LOW,  LOW  } },
  { LR2021::MODE_RX,    { LOW,  LOW,  LOW  } },
  { LR2021::MODE_TX,    { LOW,  HIGH, LOW  } },
  { LR2021::MODE_RX_HF, { HIGH, LOW,  LOW  } },
  { LR2021::MODE_TX_HF, { LOW,  LOW,  HIGH } },
  END_OF_MODE_TABLE,
};

#define CRSF_BAUD_RX_FC          420000
#define CRSF_BAUD_TX_LUA         400000
#define CRSF_UART_NUM            UART_NUM_1

#define CRSF_ADDR_FC             0xC8
#define CRSF_ADDR_RADIO          0xEA
#define CRSF_ADDR_TX_MOD         0xEE

#define CRSF_TYPE_LINK_STATS     0x14
#define CRSF_TYPE_RC_CHANNELS    0x16
#define CRSF_TYPE_DEVICE_PING    0x28
#define CRSF_TYPE_DEVICE_INFO    0x29
#define CRSF_TYPE_PARAM_ENTRY    0x2B
#define CRSF_TYPE_PARAM_READ     0x2C
#define CRSF_TYPE_PARAM_WRITE    0x2D

#define CRSF_PARAM_UINT8         0x00
#define CRSF_PARAM_UINT16        0x02
#define CRSF_PARAM_TEXT_SEL      0x09
#define CRSF_PARAM_COMMAND       0x0D

#define OSD_FRAME_PERIOD_MS      200UL

#define PKT_KIND_MASK            0xC0
#define PKT_KIND_BIND            0x00
#define PKT_KIND_FAST_RC         0x40
#define PKT_KIND_CTRL            0x80
#define PKT_KIND_TELEM           0xC0

static inline uint8_t makePktHdr(uint8_t kind) { return (kind & PKT_KIND_MASK); }

enum RfProfile : uint8_t { PROF_FAST = 0, PROF_LR = 1 };
static inline const char* profileName(RfProfile p) { return (p == PROF_LR) ? "LR20" : "F50"; }

#define CRYPTO_KEY_LEN   16
#define CRYPTO_TAG_LEN   8

// Итерации PBKDF2-HMAC-SHA256 при выводе ключа и uid из BIND-фразы:
// офлайн-перебор фразы дорожает во ~100000 раз против одиночного SHA-256.
// Время вывода логируется при старте; при долгой загрузке значение можно снизить.
#define KDF_PBKDF2_ITERS 100000
#define CRYPTO_DOMAIN_DL 0
#define CRYPTO_DOMAIN_UL 1

struct __attribute__((packed)) BindPacket {
  uint8_t  hdr;
  uint32_t uid;
  uint32_t session;
  uint32_t pktCtr;
  uint32_t flightEpoch;  // эпоха полёта (открытым текстом): RX принимает её с BIND и сверяет с ней все пакеты
  uint8_t  rfProfile;
  uint16_t freqHalfMhz;
  uint8_t  fhssWidthMhz;
  uint8_t  syncFreqCnt;
  uint32_t txMs;
  uint8_t  mic[CRYPTO_TAG_LEN];
};

struct __attribute__((packed)) FastRcPacket {
  uint8_t  hdr;
  uint32_t uid;
  uint32_t session;
  uint32_t pktCtr;
  uint8_t  rcPayload[22];
  uint32_t txMs;
  uint8_t  mic[CRYPTO_TAG_LEN];
};

struct __attribute__((packed)) CtrlPacket {
  uint8_t  hdr;
  uint32_t uid;
  uint32_t session;
  uint32_t pktCtr;
  uint8_t  rfProfile;
  uint16_t freqHalfMhz;
  uint8_t  txPowerIdx;
  uint8_t  fhssWidthMhz;
  uint8_t  syncFreqCnt;
  uint8_t  autoMode;      // AUTO_MODE_BIT_* (Retune, AutoLR, SpecScan)
  uint8_t  osdCfg;        // bits 0..1: osdMode (0..2), bits 2..5: osdSwitchIdx (0..12)
  uint8_t  specStepIdx;   // шаг сканирования спектра (0..4: 0.25/0.5/1/2/4 МГц)
  uint8_t  jamThrIdx;     // индекс порога зашумления (0..JAM_THR_COUNT-1); бит 0x80 = авто-миграция полос включена
  uint8_t  rcPayload[22];
  uint32_t txMs;
  uint8_t  actMaskGen;
  uint8_t  pendMaskGen;
  uint16_t pendMask;
  uint16_t pendApplyHop;
  uint8_t  newPhrase[BIND_PHRASE_LEN]; // новая BIND-фраза (шифруется ТЕКУЩИМ ключом)
  uint16_t commitHop;                  // абсолютный хоп синхронного переключения ключей
  uint8_t  mic[CRYPTO_TAG_LEN];
};

struct __attribute__((packed)) TelemPacket {
  uint8_t  hdr;
  uint32_t uid;
  uint32_t session;
  uint32_t pktCtr;
  uint16_t cleanMask;
  uint8_t  flags;
  uint8_t  maskGen;
  uint16_t bestFreqHalf;
  uint8_t  recWidthMhz;
  uint8_t  rxLq;
  uint32_t rxMs;
  uint8_t  mic[CRYPTO_TAG_LEN];
};

static constexpr size_t BIND_ENC_OFF  = offsetof(BindPacket, rfProfile);
static constexpr size_t BIND_ENC_LEN  = offsetof(BindPacket, mic) - BIND_ENC_OFF;
static constexpr size_t BIND_MIC_LEN  = offsetof(BindPacket, mic);
static constexpr size_t FAST_ENC_OFF  = offsetof(FastRcPacket, rcPayload);
static constexpr size_t FAST_ENC_LEN  = offsetof(FastRcPacket, mic) - FAST_ENC_OFF;
static constexpr size_t FAST_MIC_LEN  = offsetof(FastRcPacket, mic);
static constexpr size_t CTRL_ENC_OFF  = offsetof(CtrlPacket, rfProfile);
static constexpr size_t CTRL_ENC_LEN  = offsetof(CtrlPacket, mic) - CTRL_ENC_OFF;
static constexpr size_t CTRL_MIC_LEN  = offsetof(CtrlPacket, mic);
static constexpr size_t TELEM_ENC_OFF = offsetof(TelemPacket, cleanMask);
static constexpr size_t TELEM_ENC_LEN = offsetof(TelemPacket, mic) - TELEM_ENC_OFF;
static constexpr size_t TELEM_MIC_LEN = offsetof(TelemPacket, mic);

static_assert(sizeof(BindPacket)   == 34, "BindPacket layout changed");
static_assert(sizeof(FastRcPacket) == 47, "FastRcPacket layout changed");
static_assert(sizeof(CtrlPacket)   == 89, "CtrlPacket layout changed");
static_assert(sizeof(TelemPacket)  == 33, "TelemPacket layout changed");

struct __attribute__((packed)) CrsfLinkStats {
  uint8_t uplink_RSSI_1;
  uint8_t uplink_RSSI_2;
  uint8_t uplink_Link_quality;
  int8_t  uplink_SNR;
  uint8_t active_antenna;
  uint8_t rf_Mode;
  uint8_t uplink_TX_Power;
  uint8_t downlink_RSSI;
  uint8_t downlink_Link_quality;
  int8_t  downlink_SNR;
};

class LR2021Node : public LR2021 {
 public:
  using LR2021::LR2021;
  int16_t setDioFunctionRaw(uint8_t dio, uint8_t func, uint8_t pullDrive) {
    uint8_t buf[] = { dio, (uint8_t)((func & 0xF0) | (pullDrive & 0x0F)) };
    return this->SPIcommand(RADIOLIB_LR2021_CMD_SET_DIO_FUNCTION, true, buf, sizeof(buf));
  }
};

extern SPIClass radioSPI;
extern LR2021Node radio;
extern Preferences nvsPrefs;

#if !IS_TX_NODE
extern HardwareSerial crsfSerial;
#endif

extern bool     wdtInitialized;
extern uint32_t bindUid;

extern RfProfile currentRfProfile;
extern RfProfile workRfProfile;
extern uint16_t  currentFreqHalfMhz;
extern uint16_t  workFreqHalfMhz;
extern uint16_t  prevWorkFreqHalfMhz;

extern uint8_t  currentPowerIdx;
extern int8_t   currentChipDbm;
extern bool     pendingPowerUpdate;
extern uint8_t  rxReportedPwrIdx;

extern uint8_t  fhssWidthMhz;
extern uint8_t  pendingHopWidthMhz;
extern uint8_t  syncFreqCnt;
extern uint8_t  pendingSyncFreqCnt;
extern bool     specScanEnabled;
extern uint8_t  specStepIdx;
extern bool     autoRetuneEnabled;
extern uint8_t  autoLrMode;
extern bool     autoLrEngaged;
extern uint8_t  osdModeCfg;
extern uint8_t  osdSwitchIdx;
extern uint8_t  profSwIdx;      // канал тумблера профиля РЧ (0 = выкл, 1..12 = CH5..CH16)
extern bool     bandAutoEnabled; // авто-миграция FHSS в чистую полосу (Lua «Band Auto»)
extern uint8_t  jamThrIdx;      // индекс порога зашумления (Lua «Jam Thr»)

extern uint8_t  rcChannelsPacked[22];

extern uint32_t txCrsfRcCnt;
extern uint32_t txLuaReqCnt;
extern uint32_t rxIrqCount;
extern uint32_t rxCrcErrors;
extern uint32_t rxUidErrors;
extern uint32_t rxMicErrors;
extern uint32_t rxReplayRejects;
extern uint32_t txPktCtr;
extern uint32_t cryptoSessionId;
extern uint32_t flightEpoch;    // TX: случайная на старте; RX: принята из BIND, вся константа на полёт

extern uint32_t windowReceived;
extern uint8_t  currentLq;
extern float    lastRssi;
extern float    lastSnr;

extern bool     rxSyncLocked;
extern bool     txBindMode;
extern bool     rxBindMode;

#if IS_TX_NODE
extern bool          txPhraseMigActive;   // идёт миграция BIND-фразы TX->RX
extern bool          txPhraseMigOk;       // RX подтвердил фразу (PHRASE_OK)
extern char          txPhraseMig[BIND_PHRASE_LEN];
extern uint32_t      txPhraseCommitHop;   // абсолютный хоп переключения ключей
extern unsigned long txPhraseMigStartMs;
extern uint8_t       txLastProfSwPos;     // последняя применённая позиция тумблера профиля (0xFF = нет)
#endif

extern bool      pendingConfigCmd;
extern RfProfile pendingProfile;
extern uint16_t  pendingFreqHalfMhz;
extern uint8_t   cmdSyncRepeats;

static inline uint32_t getSlotIntervalMs() {
  return (currentRfProfile == PROF_LR) ? TX_INTERVAL_LR_MS : TX_INTERVAL_FAST_MS;
}

static inline void feedWdt() {
  if (wdtInitialized) esp_task_wdt_reset();
}

static inline void initHardwareWatchdog() {
#if ESP_IDF_VERSION_MAJOR >= 5
  esp_task_wdt_config_t wdt_cfg = { .timeout_ms = 3000, .idle_core_mask = 0, .trigger_panic = true };
  esp_task_wdt_reconfigure(&wdt_cfg);
  esp_task_wdt_add(NULL);
#else
  esp_task_wdt_init(3, true);
  esp_task_wdt_add(NULL);
#endif
  wdtInitialized = true;
}


