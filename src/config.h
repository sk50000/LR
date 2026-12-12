#pragma once
/**
 * config.h — Конфигурация, распиновка ESP32-S3, структуры пакетов и настройки радиоканала
 * CRSF <-> Semtech LR2021 (150..2500 МГц, полосы 150/300/500/700/900 МГц и 2.4 ГГц выбираются с пульта).
 *
 * Приёмник (RX): NiceRF LoRa2021F33-2G4 (внешние PA/LNA: питание DIO7, TXEN DIO6/DIO8, LNA DIO5)
 * Передатчик (TX): NiceRF LoRa2021F33-2G4 (внешние PA/LNA: питание DIO7, TXEN DIO6/DIO8, LNA DIO5)
 *
 * Убрано: N эпохи, RTToF, обратная телеметрия.
 *
 * Ревизия 15:
 *  - отдельный аналоговый OSD (MAX7456/AT7456E по SPI, драйвер osd_max7456.h):
 *    RX рисует на нём частоту, LQ/RSSI/SNR, состояние AFH и предупреждения об
 *    угрозах (JAM/SPOOF/LOW_SNR); включение/выключение — serial-команда
 *    "osd 0|1" (NVS, ключ "osdEn"); поток CRSF в FC (RC + LINK_STATS) не меняется;
 *  - OSD вынесен на отдельный SPI-автобус (SCK 16 / MISO 21 / MOSI 47 / CS 38),
 *    не зависящий от радио-автобуса radioSPI; GPIO 15 освобождён.
 *
 * Ревизия 13:
 *  - Smart-FHSS: канал каждого хопа выбирается криптографической PRF SipHash-2-4
 *    (ключ из BIND_PHRASE + BIND_UID, номер слота, ID сессии); следующий хоп не попадает
 *    на ту же или соседнюю частоту;
 *  - AFH: RX ведёт рейтинг 16 каналов сетки, чистая маска уходит на TX обратным TDD-слотом
 *    (раз в 8 пакетов), оба конца применяют её на абсолютном номере хопа;
 *  - MIC — AES-128-CCM-64 (8 байт) вместо усечённого CMAC-32.
 *
 * Ревизия 12:
 *  - в заголовке Lua-меню (CRSF DEVICE_INFO) вместо «LR2021 S3 TX» выводится
 *    «KB <версия>» (FW_VERSION_STR) с пометкой « BIND» во время привязки.
 *
 * Ревизия 11:
 *  - полосы можно включать/отключать переключателями BAND_ENABLE_* (сейчас активны
 *    500 и 900 МГц); отключённые полосы не показываются в меню Band, их частоты
 *    не используются (NVS, команда f, поиск RX), 2.4G не задействует канал BIND.
 *
 * Ревизия 10:
 *  - шифрование трафика: тело каждого пакета — AES-128-CTR (аппаратный AES ESP32-S3),
 *    целостность и подлинность — усечённый AES-CMAC (MIC, 4 байта); ключ выводится
 *    из BIND_PHRASE через SHA-256 и в эфир не передаётся;
 *  - счётчик пакетов: 4-байтовый счётчик TX + 4-байтовый случайный ID сессии (новый при
 *    каждой загрузке TX); RX отбрасывает повторы и пакеты с неверным MIC. ID сессии делает
 *    nonce AES-CTR уникальным после перезагрузки TX и позволяет сразу принять новую сессию;
 *  - размеры пакетов: Bind 24, FastRC 43, Ctrl 48 байт (менять оба конца одновременно).
 *
 * Ревизия 9:
 *  - FHSS с шагом 1 МГц: окно прыжков с центром в рабочей частоте, ширина выбирается
 *    в Lua-меню (2..8 МГц на 150, 2..16 на 300, 2..25 на 500, 2..30 на 700, 2..40 на 900,
 *    2..100 МГц на 2.4G); окно автоматически сдвигается внутрь полосы;
 *  - номер канала — функция времени TX: idx = (txMs / HOP_PERIOD_MS) % N, где txMs —
 *    метка времени TX из пакета; RX вычисляет смещение часов по пакетам и прыгает синхронно;
 *  - BindPacket/FastRcPacket/CtrlPacket получили метку времени TX; CtrlPacket — ещё и ширину FHSS.
 *
 * Ревизия 8:
 *  - DIO7 = «2.4G VCC PAEN» поднимается в GPIO HIGH (как в референсном коде NiceRF demo V1.1):
 *    без него внешние PA/LNA 2.4 ГГц обесточены — линия «работает» только на утечке с RSSI -105..-110;
 *  - DIO5 (LNA 2.4 ГГц) HIGH строго в RX_HF, как в референсе (в STBY — LOW).
 *
 * Ревизия 7:
 *  - отдельная таблица ступеней мощности для 2.4 ГГц (TX_POWER_CHIP_DBM_HF): внешний FEM
 *    насыщается выше ~0 dBm управления, поэтому прежние ступени 100..1000 мВт давали
 *    одинаковую мощность на антенне; теперь ступени распределены 11..30 dBm.
 *
 * Ревизия 6:
 *  - RF-переключатель LoRa2021F33-2G4: добавлен DIO8 (TXEN 2.4G-FEM, HIGH только в MODE_TX_HF);
 *    без него внешний PA на 2.4 ГГц не включался — крайне низкий RSSI на дальнем конце;
 *  - DIO5 (RXEN/LNA 2.4G) удерживается HIGH в STBY и RX_HF (bypass off, +12 дБ к чувствительности).
 *
 * Ревизия 5:
 *  - добавлена полоса 2.4 ГГц (2400..2500 МГц): чип переходит на HF-путь, макс. мощность +12 dBm;
 *  - абсолютный предел частоты поднят до 2500 МГц;
 *  - канал BIND зависит от полосы: LF-полосы -> 504 МГц, 2.4G -> 2400 МГц
 *    (2355 МГц вне диапазонов LR2021: 150..1090, 1900..2200, 2400..2500 МГц).
 *
 * Ревизия 4:
 *  - рабочий диапазон расширен до 150..960 МГц; в Lua-меню добавлены выбор полосы
 *    (150/300/500/700/900 МГц) и выбор частоты внутри полосы с шагом 1 МГц.
 *
 * Ревизия 3:
 *  - RX переведён на модуль NiceRF LoRa2021F33-2G4: TCXO 1.8 В и RF-переключатель
 *    DIO5/DIO6 настраиваются для обоих узлов (раньше — только для TX);
 *  - удалена неиспользуемая переменная hasNewRcData;
 *  - исправлен замер мгновенного RSSI на RX (getRSSI(false, true) — без ухода в STANDBY).
 *
 * Ревизия 2:
 *  - исправлена таблица CRSF_POWER_ENUM (значения мощности по спецификации CRSF);
 *  - добавлен рабочий профиль workRfProfile (отделён от фактического профиля чипа currentRfProfile);
 *  - добавлена предыдущая рабочая частота prevWorkFreqHalfMhz (резервный канал поиска на RX);
 *  - число повторов команды смены частоты/профиля вынесено в CMD_SYNC_REPEATS;
 *  - конец таблицы RF-переключателя — стандартный макрос RadioLib END_OF_MODE_TABLE.
 */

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

// Версия прошивки — показывается в заголовке Lua-меню (CRSF DEVICE_INFO) и в boot-строке
#define FW_VERSION_STR "1.0"

// ==================== РАСПИНОВКА ESP32-S3 ====================
// Стандартные безопасные пины FSPI (SPI2); USB (GPIO 19/20) и Flash/PSRAM (26..37) не заняты.
#define PIN_SPI_SCK    12
#define PIN_SPI_MISO   13
#define PIN_SPI_MOSI   11
#define PIN_LR_NSS     10
#define PIN_LR_BUSY    14
#define PIN_LR_RST     9
#define PIN_LR_IRQ     8    // DIO9 модуля LR2021
#define PIN_LED        2    // Индикаторный светодиод (активный HIGH)
#define PIN_BTN        0    // Штатная кнопка BOOT на ESP32-S3 (INPUT_PULLUP, активный LOW)
// Отдельный SPI-автобус OSD (MAX7456/AT7456E, только RX): не зависит от радио-автобуса radioSPI;
// GPIO 15 больше не используется (освобождён при переносе CS с 15 на 38).
#define PIN_OSD_SCK    16   // SPI OSD — тактирование
#define PIN_OSD_MISO   21   // SPI OSD — приём (MISO чипа)
#define PIN_OSD_MOSI   47   // SPI OSD — передача (MOSI чипа)
#define PIN_OSD_CS     38   // SPI OSD — выбор чипа

#if IS_TX_NODE
  #define PIN_FAN          4    // Управление вентилятором PA (вкл. при >= 250 мВт)
  #define PIN_SPORT        17   // Полудуплексный CRSF / S.Port (UART1)
  // 1 = инвертированная линия (как в ELRS: отсек внешнего модуля пульта, уровень покоя LOW);
  // 0 = прямая линия (уровень покоя HIGH). Уровень покоя рекомендуется проверить анализатором.
  #define CRSF_UART_INVERT 1
#else
  #define PIN_UART_RX      18   // CRSF RX от полётного контроллера (UART1)
  #define PIN_UART_TX      17   // CRSF TX к полётному контроллеру (UART1)
#endif

// ==================== ТАЙМИНГИ И ЧАСТОТА ====================
#define BTN_DEBOUNCE_MS       50UL
#define BTN_RESET_HOLD_MS     5000UL

// Абсолютные границы настройки чипа: LR2021 принимает 150..1090 МГц (LF) и 2400..2500 МГц (HF).
#define MIN_FREQ_HALF_MHZ     300     // 150.0 МГц
#define MAX_FREQ_HALF_MHZ     5000    // 2500.0 МГц
#define DEFAULT_FREQ_HALF_MHZ 1000    // 500.0 МГц — частота при первом запуске (должна лежать во включённой полосе)

// Полосы для выбора с пульта (Lua-меню): частота внутри полосы — шаг 1 МГц.
// 150 МГц: нижняя граница 150.0, а не 145.0 — чип/RadioLib не настраивается ниже 150 МГц.
// maxHopWidthMhz — максимальная ширина окна FHSS (шаг прыжков 1 МГц).
// Включение/отключение полосы — переключатели ниже (1 = включена). Отключённая полоса
// не попадает в меню Band, её частоты заменяются ближайшей включённой при загрузке NVS,
// а RX не сканирует её канал BIND (2.4G) и не слушает 2400 МГц в режиме привязки.
#define BAND_ENABLE_150M 0
#define BAND_ENABLE_300M 0
#define BAND_ENABLE_500M 1
#define BAND_ENABLE_700M 0
#define BAND_ENABLE_900M 1
#define BAND_ENABLE_2G4 0

struct FreqBand {
  const char* name;
  uint16_t    minHalfMhz;
  uint16_t    maxHalfMhz;
  uint16_t    defHalfMhz;
  uint8_t     maxHopWidthMhz;
  uint8_t     enabled;
};
static const FreqBand FREQ_BANDS[] = {
  { "150M",  300,  340,  300,   8, BAND_ENABLE_150M },  // 150.0..170.0, по умолчанию 150.0
  { "300M",  540,  660,  600,  16, BAND_ENABLE_300M },  // 270.0..330.0, по умолчанию 300.0
  { "500M",  920, 1080, 1000,  25, BAND_ENABLE_500M },  // 460.0..540.0, по умолчанию 500.0
  { "700M", 1300, 1500, 1400,  30, BAND_ENABLE_700M },  // 650.0..750.0, по умолчанию 700.0
  { "900M", 1660, 1920, 1800,  40, BAND_ENABLE_900M },  // 830.0..960.0, по умолчанию 900.0
  { "2.4G", 4800, 5000, 4900, 100, BAND_ENABLE_2G4 },   // 2400..2500 (HF-путь чипа), по умолчанию 2450.0
};
#define NUM_FREQ_BANDS (sizeof(FREQ_BANDS) / sizeof(FREQ_BANDS[0]))

static_assert(BAND_ENABLE_150M || BAND_ENABLE_300M || BAND_ENABLE_500M ||
              BAND_ENABLE_700M || BAND_ENABLE_900M || BAND_ENABLE_2G4,
              "At least one frequency band must be enabled");

// Позиция полосы в меню Band: только включённые полосы, в порядке FREQ_BANDS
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

// Частота попадает в диапазон включённой полосы
static inline bool bandEnabledForHalf(uint16_t halfMhz) {
  for (uint8_t i = 0; i < NUM_FREQ_BANDS; i++) {
    const FreqBand& b = FREQ_BANDS[i];
    if (halfMhz >= b.minHalfMhz && halfMhz <= b.maxHalfMhz) return b.enabled != 0;
  }
  return false;
}

// Индекс ближайшей ВКЛЮЧЁННОЙ полосы (частоты вне полос привязываются к ближайшей)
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

// ==================== FHSS (ПРЫЖКИ ПО ЧАСТОТЕ, ШАГ 1 МГц) ====================
#define HOP_MIN_WIDTH_MHZ      2
#define DEFAULT_HOP_WIDTH_MHZ  16      // 16 МГц -> сетка 16 каналов (Smart-FHSS/AFH)
#define HOP_PERIOD_MS          250UL   // стоянка на одном канале

struct HopPlan {
  uint16_t startHalf;   // первый канал окна, полу-МГц
  uint8_t  count;       // число каналов (шаг 1 МГц, обе границы включены)
};

// Окно прыжков шириной widthMhz с центром centerHalf; при выходе за полосу сдвигается внутрь.
static inline HopPlan computeHopPlan(uint16_t centerHalf, uint8_t widthMhz) {
  const FreqBand& band = FREQ_BANDS[freqBandIndex(centerHalf)];
  uint8_t w = widthMhz;
  if (w < HOP_MIN_WIDTH_MHZ) w = HOP_MIN_WIDTH_MHZ;
  if (w > band.maxHopWidthMhz) w = band.maxHopWidthMhz;
  int32_t halfSpan = (int32_t)w;                     // ±w/2 МГц = ±w полу-МГц
  int32_t start    = (int32_t)centerHalf - halfSpan;
  int32_t end      = start + 2 * (int32_t)w;         // w шагов по 1 МГц = 2w полу-МГц
  if (start < band.minHalfMhz) start = band.minHalfMhz;
  if (end > band.maxHalfMhz) { end = band.maxHalfMhz; start = end - 2 * (int32_t)w; }
  if (start < band.minHalfMhz) start = band.minHalfMhz;
  HopPlan p;
  p.startHalf = (uint16_t)start;
  p.count     = (uint8_t)(((end - start) / 2) + 1);
  return p;
}

// Канал на момент txMs вычисляет Smart-FHSS (SipHash-2-4 PRF + маска AFH) в main.cpp:
// номер слота = txMs / HOP_PERIOD_MS, общий для TX и RX.

// Канал привязки выбирается по рабочей полосе: LF-полосы -> 504 МГц, 2.4G -> 2400 МГц.
// 2355 МГц недоступна: LR2021 настраивается только на 150..1090, 1900..2200 и 2400..2500 МГц.
#define BIND_FREQ_LF_HALF_MHZ 1008    // 504.0 МГц
#define BIND_FREQ_HF_HALF_MHZ 4800    // 2400.0 МГц

static inline uint16_t bindFreqHalfMhzFor(uint16_t workHalfMhz) {
  const FreqBand& hfBand = FREQ_BANDS[NUM_FREQ_BANDS - 1];
  return (hfBand.enabled && workHalfMhz >= hfBand.minHalfMhz) ? BIND_FREQ_HF_HALF_MHZ
                                                              : BIND_FREQ_LF_HALF_MHZ;
}

#define TX_INTERVAL_FAST_MS   18UL    // ~55 Гц (BW 500 кГц / SF6 / CR5)
#define TX_INTERVAL_LR_MS     48UL    // ~20 Гц (BW 250 кГц / SF7 / CR5)
#define CTRL_INTERVAL_MS      150UL   // Период отправки служебного CtrlPacket
#define TX_TIMEOUT_MS         80UL
#define TX_BIND_DURATION_MS   8000UL
#define RX_LOST_SYNC_MS       1500UL
#define RX_RESCAN_MS          500UL   // Переключение профиля/канала при поиске сигнала
#define CMD_SYNC_REPEATS      16      // Сколько CTRL-пакетов анонсируют новую частоту/профиль до перехода

// ==================== SMART-FHSS + AFH ====================
#define HOP_MAX_CHANNELS      16      // Размер сетки FHSS (и битов cleanMask)
#define AFH_BLOCK_THRESHOLD   40      // Канал ниже этого рейтинга исключается из cleanMask
#define AFH_MIN_CLEAN         6       // Минимум «чистых» каналов (сетка не должна схлопнуться)
#define AFH_REHAB_MS          2000UL  // Период реабилитации заблокированных каналов (+2)
#define AFH_LOW_SNR_DB        (-7.0f) // Порог «низкого SNR» для штрафа канала
#define TELEM_EVERY_PKTS      8       // RX: обратная телеметрия раз в N принятых пакетов
#define MASK_COUNTDOWN_HOPS   8       // TX: через сколько хопов применяется маска из телеметрии
#define MASK_FALLBACK_MS      10000UL // TX: без телеметрии столько мс — маска сбрасывается на все каналы
#define REV_WINDOW_START_MS   195UL   // Обратный TDD-слот на чётных хопах: начало приёма TX
#define REV_WINDOW_LEN_MS     45UL    // Длина окна приёма TX
#define REV_SEND_OFFSET_MS    210UL   // RX: передача телеметрии внутри хопа TX
#define REV_SEND_WINDOW_MS    20UL    // RX: окно старта передачи телеметрии (до закрытия слота TX)

// Флаги угроз в TelemPacket.flags
#define THREAT_JAM            0x01
#define THREAT_SPOOF          0x02
#define THREAT_LOW_SNR        0x04

// ==================== МОЩНОСТЬ И RF-ПЕРЕКЛЮЧАТЕЛЬ LoRa2021F33-2G4 (ОБА УЗЛА) ====================
#define TX_MIN_CHIP_DBM     (-9)
#define TX_MAX_CHIP_DBM     (22)
#define NUM_POWER_LEVELS    6
#define DEFAULT_POWER_IDX   2
#define BIND_TX_POWER_IDX   2         // Мощность на время BIND (ступень 100 mW)

// ВНИМАНИЕ: соответствие dBm чипа -> mW на антенне оценочное, требует калибровки измерителем мощности.
static const int8_t   TX_POWER_CHIP_DBM[NUM_POWER_LEVELS] = { -9, -5,  0,   6,  12,   18 };
static const uint16_t TX_POWER_MW_TABLE[NUM_POWER_LEVELS] = { 25, 50, 100, 250, 500, 1000 };
// Ступени для 2.4 ГГц (HF-путь). Внешний FEM модуля насыщается выше ~0 dBm управления чипа:
// по таблице NiceRF reg 4 -> 30.1 dBm, reg 13 -> 29.5 dBm, т.е. при 6/12/18 dBm мощность
// на антенне не растёт (и падает на верхних ступенях). Поэтому все ступени HF лежат
// в линейной зоне -9..0 dBm чипа: примерно 11/17/21/25/28/30 dBm на антенне.
static const int8_t   TX_POWER_CHIP_DBM_HF[NUM_POWER_LEVELS] = { -9, -7, -5, -3, -1, 0 };

// Частоты > 1500 МГц обслуживает HF-путь чипа и внешний FEM 2.4 ГГц (граница LF/HF в LR2021)
static inline bool isHfFreqHalfMhz(uint16_t halfMhz) { return halfMhz >= 3000; }

// CRSF: 0=0mW, 1=10mW, 2=25mW, 3=100mW, 4=500mW, 5=1000mW, 6=2000mW, 7=250mW, 8=50mW
static const uint8_t  CRSF_POWER_ENUM[NUM_POWER_LEVELS]   = {  2,  8,   3,   7,   4,    5 };

// Оба узла (TX и RX) используют модуль NiceRF LoRa2021F33-2G4 с внешними PA/LNA,
// поэтому таблица RF-переключателя задаётся всегда.
// Раскладка взята из референсного кода NiceRF (LoRa2021F33-2G4 demo V1.1, lr2021.c):
//   DIO7 — «2.4G VCC PAEN»: GPIO HIGH, питание внешних PA/LNA (см. setup() в main.cpp);
//   DIO6 — TXEN Sub-GHz тракта (HIGH в TX_LF);
//   DIO8 — TXEN 2.4 ГГц (HIGH в TX_HF);
//   DIO5 — LNA 2.4 ГГц (HIGH в RX_HF).
// Без DIO7 внешние PA/LNA обесточены: на 2.4 ГГц остаётся только утечка (RSSI -105..-110).
static const uint32_t rfswitch_dio_pins[] = {
  RADIOLIB_LR2021_DIO5, RADIOLIB_LR2021_DIO6, RADIOLIB_LR2021_DIO8, RADIOLIB_NC, RADIOLIB_NC
};
static const Module::RfSwitchMode_t rfswitch_table[] = {
  // режим               DIO5  DIO6  DIO8
  { LR2021::MODE_STBY,  { LOW,  LOW,  LOW  } },
  { LR2021::MODE_RX,    { LOW,  LOW,  LOW  } },
  { LR2021::MODE_TX,    { LOW,  HIGH, LOW  } },
  { LR2021::MODE_RX_HF, { HIGH, LOW,  LOW  } },
  { LR2021::MODE_TX_HF, { LOW,  LOW,  HIGH } },
  END_OF_MODE_TABLE,
};

// ==================== CRSF И ПАКЕТЫ (AES-128-CTR + CMAC-32 MIC, СЧЁТЧИК ПАКЕТОВ) ====================
#define CRSF_BAUD_RX_FC    420000
#define CRSF_BAUD_TX_LUA   400000
#define CRSF_UART_NUM      UART_NUM_1

#define CRSF_ADDR_FC       0xC8
#define CRSF_ADDR_RADIO    0xEA
#define CRSF_ADDR_TX_MOD   0xEE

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

// SPI OSD (MAX7456/AT7456E, драйвер osd_max7456.h): период обновления экрана.
#define OSD_FRAME_PERIOD_MS      200UL  // период обновления OSD (5 Гц)

#define PKT_KIND_MASK      0xC0
#define PKT_KIND_BIND      0x00
#define PKT_KIND_FAST_RC   0x40
#define PKT_KIND_CTRL      0x80
#define PKT_KIND_TELEM     0xC0

static inline uint8_t makePktHdr(uint8_t kind) {
  return (kind & PKT_KIND_MASK);
}

enum RfProfile : uint8_t { PROF_FAST = 0, PROF_LR = 1 };

static inline const char* profileName(RfProfile p) {
  return (p == PROF_LR) ? "LR20" : "F55";
}

// Общий заголовок радиопакетов: hdr, uid (фильтр), session (ID сессии TX), pktCtr (счётчик).
// session/pktCtr передаются открыто, но входят в MIC. Тело шифруется AES-128-CTR,
// MIC — усечённый до 64 бит тег AES-128-CCM (заголовок — associated data).
#define CRYPTO_KEY_LEN   16   // AES-128
#define CRYPTO_TAG_LEN   8    // AES-128-CCM-64: MIC, байт
#define CRYPTO_DOMAIN_DL 0    // nonce: направление TX -> RX (нисходящий канал)
#define CRYPTO_DOMAIN_UL 1    // nonce: направление RX -> TX (AFH-телеметрия)

// 28 байт: пакет привязки (профиль, частота) + метка времени TX
struct __attribute__((packed)) BindPacket {
  uint8_t  hdr;
  uint32_t uid;
  uint32_t session;
  uint32_t pktCtr;
  uint8_t  rfProfile;     // ниже — шифруемая часть
  uint16_t freqHalfMhz;
  uint32_t txMs;
  uint8_t  mic[CRYPTO_TAG_LEN];
};

// 47 байт: быстрый пакет RC-каналов (16 каналов x 11 бит) + метка времени TX
struct __attribute__((packed)) FastRcPacket {
  uint8_t  hdr;
  uint32_t uid;
  uint32_t session;
  uint32_t pktCtr;
  uint8_t  rcPayload[22]; // ниже — шифруемая часть
  uint32_t txMs;
  uint8_t  mic[CRYPTO_TAG_LEN];
};

// 58 байт: служебный пакет параметров + RC-каналы + эхо маски AFH + метка времени TX
struct __attribute__((packed)) CtrlPacket {
  uint8_t  hdr;
  uint32_t uid;
  uint32_t session;
  uint32_t pktCtr;
  uint8_t  rfProfile;     // ниже — шифруемая часть
  uint16_t freqHalfMhz;
  uint8_t  txPowerIdx;
  uint8_t  fhssWidthMhz;
  uint8_t  rcPayload[22];
  uint32_t txMs;
  uint8_t  actMaskGen;    // активное поколение маски
  uint8_t  pendMaskGen;   // 0 = ожидающей маски нет
  uint16_t pendMask;      // маска, которая будет применена
  uint16_t pendApplyHop;  // младшие 16 бит номера хопа применения
  uint8_t  mic[CRYPTO_TAG_LEN];
};

// 29 байт: обратная телеметрия RX -> TX (AFH-маска и флаги угроз), защищённый TDD-слот
struct __attribute__((packed)) TelemPacket {
  uint8_t  hdr;
  uint32_t uid;
  uint32_t session;
  uint32_t pktCtr;
  uint16_t cleanMask;     // ниже — шифруемая часть
  uint8_t  flags;         // THREAT_*
  uint8_t  maskGen;       // поколение маски RX
  uint32_t rxMs;          // метка времени RX (для диагностики)
  uint8_t  mic[CRYPTO_TAG_LEN];
};

// Границы шифруемой части и положение MIC каждого пакета
static constexpr size_t BIND_ENC_OFF = offsetof(BindPacket, rfProfile);
static constexpr size_t BIND_ENC_LEN = offsetof(BindPacket, mic) - BIND_ENC_OFF;
static constexpr size_t BIND_MIC_LEN = offsetof(BindPacket, mic);
static constexpr size_t FAST_ENC_OFF = offsetof(FastRcPacket, rcPayload);
static constexpr size_t FAST_ENC_LEN = offsetof(FastRcPacket, mic) - FAST_ENC_OFF;
static constexpr size_t FAST_MIC_LEN = offsetof(FastRcPacket, mic);
static constexpr size_t CTRL_ENC_OFF = offsetof(CtrlPacket, rfProfile);
static constexpr size_t CTRL_ENC_LEN = offsetof(CtrlPacket, mic) - CTRL_ENC_OFF;
static constexpr size_t CTRL_MIC_LEN = offsetof(CtrlPacket, mic);
static constexpr size_t TELEM_ENC_OFF = offsetof(TelemPacket, cleanMask);
static constexpr size_t TELEM_ENC_LEN = offsetof(TelemPacket, mic) - TELEM_ENC_OFF;
static constexpr size_t TELEM_MIC_LEN = offsetof(TelemPacket, mic);

static_assert(sizeof(BindPacket)   == 28, "BindPacket layout changed");
static_assert(sizeof(FastRcPacket) == 47, "FastRcPacket layout changed");
static_assert(sizeof(CtrlPacket)   == 58, "CtrlPacket layout changed");
static_assert(sizeof(TelemPacket)  == 29, "TelemPacket layout changed");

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

// ==================== ГЛОБАЛЬНЫЕ ОБЪЕКТЫ И ПЕРЕМЕННЫЕ ====================
// RadioLib не предоставляет публичного API для настройки DIO-функций LR2021,
// а DIO7 («2.4G VCC PAEN») нужно поднять в GPIO HIGH — обёртка над SET_DIO_FUNCTION.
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

extern RfProfile currentRfProfile;     // Фактический профиль чипа (меняется при BIND и поиске)
extern RfProfile workRfProfile;        // Рабочий профиль (NVS, BIND, CTRL)
extern uint16_t  currentFreqHalfMhz;   // Фактическая частота чипа
extern uint16_t  workFreqHalfMhz;      // Рабочая фиксированная частота
extern uint16_t  prevWorkFreqHalfMhz;  // Предыдущая рабочая частота (0 = нет)

extern uint8_t  currentPowerIdx;
extern int8_t   currentChipDbm;
extern bool     pendingPowerUpdate;
extern uint8_t  rxReportedPwrIdx;

extern uint8_t  fhssWidthMhz;         // Ширина окна FHSS, МГц (NVS)
extern uint8_t  pendingHopWidthMhz;   // Ширина ожидающего применения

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

extern uint32_t windowReceived;
extern uint8_t  currentLq;
extern float    lastRssi;
extern float    lastSnr;

extern bool     rxSyncLocked;
extern bool     txBindMode;
extern bool     rxBindMode;

extern bool      pendingConfigCmd;
extern RfProfile pendingProfile;
extern uint16_t  pendingFreqHalfMhz;
extern uint8_t   cmdSyncRepeats;

// ==================== БАЗОВЫЕ ХЕЛПЕРЫ И WDT ====================
// Интервал слота по фактическому профилю чипа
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
  // Arduino-ESP32 2.x: TWDT уже инициализирован ядром, init может вернуть ошибку (останется таймаут ядра)
  esp_task_wdt_init(3, true);
  esp_task_wdt_add(NULL);
#endif
  wdtInitialized = true;
}

// Простой 32-битный UID из BIND_PHRASE (FNV-1a, без криптографии)
static inline void computeBindUid() {
  uint32_t hash = 2166136261UL;
  const char* p = BIND_PHRASE;
  while (*p) {
    hash ^= (uint8_t)(*p++);
    hash *= 16777619UL;
  }
  bindUid = (hash != 0) ? hash : 0x4A91C7E2UL;
}
