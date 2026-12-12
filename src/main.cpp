/**
 * main.cpp — Односторонний радиоканал CRSF <-> Semtech LR2021 на ESP32-S3 (150..2500 МГц,
 * полосы 150/300/500/700/900 МГц и 2.4 ГГц выбираются из Lua-меню пульта, частота — внутри полосы).
 * Приёмник (RX): NiceRF LoRa2021F33-2G4 (внешние PA/LNA: питание DIO7, TXEN DIO6/DIO8, LNA DIO5).
 * Передатчик (TX): NiceRF LoRa2021F33-2G4 (внешние PA/LNA: питание DIO7, TXEN DIO6/DIO8, LNA DIO5).
 *
 * Адаптировано под RadioLib 8.x:
 *   - инициализация через ConfigLoRa_t (частота и полоса в Гц);
 *   - настройка radio.tcxoVoltage (RadioLibTCXOVoltage_t), radio.irqDioNum = 9 и setRfSwitchTable() до begin();
 *   - единый обработчик прерываний radio.setIrqAction(onRadioIrq).
 * AES-128-CTR/CCM-64 (тело + MIC) с ID сессии.
 * Без N эпохи и без RTToF.
 *
 * Ревизия 15 (отдельный SPI OSD MAX7456/AT7456E):
 *   - RX рисует частоту, LQ/RSSI/SNR, состояние AFH и предупреждения об угрозах
 *     (JAM/SPOOF/LOW_SNR) на отдельном аналоговом OSD-чипе по SPI (osd_max7456.h);
 *     обновление экрана — период OSD_FRAME_PERIOD_MS и немедленно при смене флагов;
 *     serial-команда "osd 0|1" (NVS). Поток CRSF в FC (RC + LINK_STATS) не меняется;
 *   - OSD на отдельном SPI-автобусе (SCK 16 / MISO 21 / MOSI 47 / CS 38), не зависит
 *     от радио-автобуса radioSPI; GPIO 15 освобождён;
 *   - если чип OSD не ответил при старте, osdInit() повторяется раз в 5 секунд (ленивый повтор).
 *
 * Ревизия 11 (Smart-FHSS + AFH):
 *   - прыжки по PRF SipHash-2-4 (ключ из BIND_PHRASE и BIND_UID, номер слота, ID сессии):
 *     без ключа последовательность непредсказуема, соседние хопы не на смежных частотах;
 *   - RX ведёт рейтинг 16 каналов сетки (+12 успех, -18 пропуск, -12 низкий SNR,
 *     -35 CRC/тег), блокирует каналы < 40, всегда оставляет минимум 6 лучших;
 *   - раз в 8 пакетов RX по обратному TDD-слоту шлёт шифрованную телеметрию (cleanMask,
 *     флаги угроз); TX применяет маску через MASK_COUNTDOWN_HOPS по абсолютному номеру
 *     хопа, без телеметрии 10 с — безопасный сброс на все каналы;
 *   - MIC усилен до AES-128-CCM-64 (8 байт): Bind 28, FastRC 47, Ctrl 58, Telem 29 байт.
 *
 * Ревизия 10:
 *   - состояние BIND в заголовке Lua-меню обновляется на лету: TX сам отправляет
 *     DEVICE_INFO (и строку параметра Bind) при входе/выходе из привязки, а во время
 *     BIND дублирует DEVICE_INFO раз в секунду — повторно открывать меню не нужно.
 *
 * Ревизия 9:
 *   - в заголовке Lua-меню — «KB <версия>» (FW_VERSION_STR) с пометкой BIND при привязке;
 *     версия добавлена в boot-строку.
 *
 * Ревизия 8:
 *   - полосы 150/300/700/2.4G отключены переключателями BAND_ENABLE_* в config.h
 *     (активны 500 и 900 МГц); меню Band, загрузка NVS и поиск RX учитывают только
 *     включённые полосы, 2.4G не используется в канале BIND и в поиске.
 *
 * Ревизия 7:
 *   - шифрование и защита от повторов: AES-128-CTR по телу пакета, усечённый CMAC (MIC 4 байта),
 *     ключ из BIND_PHRASE (SHA-256); 4-байтовый счётчик пакетов + случайный ID сессии TX:
 *     RX отбрасывает повторы и пакеты с неверным MIC, перезагрузка TX распознаётся по новому ID;
 *   - размеры пакетов: Bind 24, FastRC 43, Ctrl 48 байт.
 *
 * Ревизия 6:
 *   - FHSS: TX переключает канал каждые HOP_PERIOD_MS по окну шириной fhssWidthMhz
 *     (центр — рабочая частота); в каждом пакете передаётся метка времени TX, RX
 *     вычисляет смещение часов и прыгает синхронно (устойчиво к потерям пакетов).
 *
 * Ревизия 5:
 *   - после radio.begin() DIO7 переводится в GPIO HIGH («2.4G VCC PAEN» по референсному коду
 *     NiceRF demo V1.1): включает питание внешних PA/LNA, без него 2.4 ГГц работал на утечке.
 *
 * Ревизия 4:
 *   - Lua-меню: полосы 150/300/500/700/900 МГц и 2.4 ГГц; Freq — абсолютная частота (UINT16);
 *   - BIND: 504 МГц для LF-полос, 2400 МГц для 2.4G; RX в привязке слушает оба канала по очереди;
 *   - мощность чипа ограничивается лимитами текущего пути LF/HF (2.4 ГГц: -19..+12 dBm).
 *
 * Ревизия 3:
 *   - RX переведён на модуль NiceRF LoRa2021F33-2G4 (TCXO 1.8 В и RF-переключатель DIO5/DIO6
 *     настраиваются одинаково для обоих узлов);
 *   - замер мгновенного RSSI на RX больше не выводит чип из режима приёма (getRSSI(false, true));
 *   - убрана неиспользуемая переменная hasNewRcData.
 *
 * Ревизия 2:
 *   - рабочий профиль workRfProfile отделён от фактического currentRfProfile (BIND больше не затирает LR);
 *   - CRSF-порт (TX: полудуплекс к пульту, RX: UART к FC) запускается независимо от успеха radio.begin();
 *   - irqFlag сбрасывается перед каждым startReceive() (нет повторной обработки старого пакета);
 *   - проверка кодов возврата RadioLib при смене профиля, частоты, мощности и CRC;
 *   - RX: поиск начинается со второго варианта после рабочего профиля, добавлен резервный поиск
 *     на предыдущей рабочей частоте;
 *   - TX: мощность не меняется во время BIND; повторов анонса новой частоты/профиля — CMD_SYNC_REPEATS;
 *   - при загрузке в лог выводится время в эфире CtrlPacket.
 */

#include "config.h"
#include "crsf_lua.h"
#include "osd_max7456.h"

#include <mbedtls/aes.h>
#include <mbedtls/sha256.h>

// ==================== ОПРЕДЕЛЕНИЕ ГЛОБАЛЬНЫХ ПЕРЕМЕННЫХ ====================
SPIClass radioSPI(FSPI);
LR2021Node radio = new Module(PIN_LR_NSS, PIN_LR_IRQ, PIN_LR_RST, PIN_LR_BUSY, radioSPI);
Preferences nvsPrefs;

#if !IS_TX_NODE
HardwareSerial crsfSerial(1);
#endif

bool     wdtInitialized   = false;
bool     radioOk          = false;
uint32_t bindUid          = 0;
uint32_t cryptoSessionId  = 1;   // случайный ID сессии TX (новый при каждой загрузке)
uint32_t txPktCtr         = 0;   // счётчик отправленных радиопакетов

RfProfile currentRfProfile    = PROF_FAST;
RfProfile workRfProfile       = PROF_FAST;
uint16_t  currentFreqHalfMhz  = DEFAULT_FREQ_HALF_MHZ;
uint16_t  workFreqHalfMhz     = DEFAULT_FREQ_HALF_MHZ;
uint16_t  prevWorkFreqHalfMhz = 0;

uint8_t  currentPowerIdx     = DEFAULT_POWER_IDX;
int8_t   currentChipDbm      = TX_POWER_CHIP_DBM[DEFAULT_POWER_IDX];
bool     pendingPowerUpdate  = false;
uint8_t  rxReportedPwrIdx    = DEFAULT_POWER_IDX;

uint8_t  fhssWidthMhz        = DEFAULT_HOP_WIDTH_MHZ;
uint8_t  pendingHopWidthMhz  = DEFAULT_HOP_WIDTH_MHZ;
int32_t  hsOffset            = 0;      // смещение часов RX относительно TX, мс
bool     hopTimeValid        = false;  // получена хотя бы одна метка времени TX

uint8_t  rcChannelsPacked[22] = {0};

uint32_t txCrsfRcCnt         = 0;
uint32_t txLuaReqCnt         = 0;
uint32_t txCrsfRawCnt        = 0;
uint32_t txCrsfCrcErrCnt     = 0;
uint32_t rxIrqCount          = 0;
uint32_t rxCrcErrors         = 0;
uint32_t rxUidErrors         = 0;
uint32_t rxMicErrors         = 0;
uint32_t rxReplayRejects     = 0;

// Диагностика пропусков (за 1 с, затем сброс): дырки в счётчике pktCtr TX показывают,
// сколько пакетов узел не принял (не успел/не услышал/потерял в эфире). Сравнение
// rxPktGaps с rxCrcErrors разделяет «чип поймал битый кадр» и «RX был глух».
uint32_t rxPktGaps           = 0;  // суммарные пропущенные номера pktCtr
uint32_t rxGapEvents         = 0;  // число эпизодов с дыркой
uint32_t rxGapMax            = 0;  // максимальная дырка за эпизод
uint32_t rxProcMaxUs         = 0;  // максимум времени обработки пакета (IRQ -> RX готов), мкс
uint32_t rxRestartMaxUs      = 0;  // максимум времени restartRx (standby + startReceive), мкс

uint32_t windowReceived      = 0;
uint8_t  currentLq           = 0;
float    lastRssi            = -120.0f;
float    lastSnr             = 0.0f;

bool          rxSyncLocked     = false;
bool          txBindMode       = false;
bool          rxBindMode       = false;
unsigned long txBindStartMs    = 0;
unsigned long lastBindSendMs   = 0;
unsigned long lastBindLedMs    = 0;

bool          btnLastRaw       = false;
bool          btnPressed       = false;
bool          btnLongHandled   = false;
unsigned long btnDebounceMs    = 0;
unsigned long btnPressStartMs  = 0;

volatile bool irqFlag = false;
void IRAM_ATTR onRadioIrq() { irqFlag = true; }

enum TxState : uint8_t { TX_IDLE = 0, TX_SENDING, TX_LISTEN };
TxState       txState          = TX_IDLE;
unsigned long txStartMs        = 0;
uint32_t      txOkCount        = 0;
uint32_t      txTimeoutCnt     = 0;
uint8_t       txRawBuf[64];

bool      pendingConfigCmd     = false;
RfProfile pendingProfile       = PROF_FAST;
uint16_t  pendingFreqHalfMhz   = DEFAULT_FREQ_HALF_MHZ;
uint8_t   cmdSyncRepeats       = 0;

unsigned long lastCtrlSendMs   = 0;
unsigned long lastTxSendMs     = 0;
unsigned long lastRxPacketMs   = 0;
unsigned long lastRescanMs     = 0;
uint8_t       rxRescanStep     = 0;
unsigned long lastStatsMs      = 0;
unsigned long lastLinkStatMs   = 0;

#if IS_TX_NODE
// Рассылка DEVICE_INFO при смене режима BIND (заголовок меню обновляется без переоткрытия)
bool          devInfoFirstDone     = false;
bool          devInfoBindAnnounced = false;
uint8_t       devInfoRepeats       = 0;
unsigned long lastDevInfoMs        = 0;

// AFH на TX: активная маска чистых каналов и ожидающее переключение
uint16_t      txActiveMask     = 0xFFFF;
uint8_t       txActiveGen      = 1;
bool          txPendSet        = false;
uint16_t      txPendMask       = 0xFFFF;
uint8_t       txPendGen        = 0;
uint16_t      txPendApplyHop   = 0;
uint32_t      txLastHopSeq     = 0xFFFFFFFFu;
unsigned long lastTelemMs      = 0;
unsigned long txListenStartMs  = 0;
#endif

#if !IS_TX_NODE
int16_t  rxLastStartCode       = 0;   // код возврата последнего startReceive()
uint32_t rxStartErrCnt         = 0;   // сколько раз startReceive() завершился ошибкой
#endif

// Криптосостояние: контекст аппаратного AES и состояние антиповтора на RX
static mbedtls_aes_context aesCtx;
static uint8_t  cryptoKey[CRYPTO_KEY_LEN];
static bool     aesReady = false;

#if !IS_TX_NODE
static uint32_t rxLastSession = 0;
static uint32_t rxLastCtr     = 0;
static bool     rxHaveSession = false;

// AFH на RX: рейтинг каналов сетки и состояние маски
static uint8_t  afhScore[HOP_MAX_CHANNELS];
static uint16_t afhActiveMask   = 0xFFFF;
static uint8_t  afhActiveGen    = 1;
static uint16_t afhProposalMask = 0xFFFF;
static uint8_t  afhProposalGen  = 1;
static uint16_t afhSchedMask    = 0;
static uint8_t  afhSchedGen     = 0;
static uint16_t afhSchedHop     = 0;
static uint8_t  pktSinceTelem   = 0;
static uint8_t  telemFlags      = 0;
static bool     telemPending    = false;
static uint32_t rxTelemCtr      = 0;
static bool     rxTelemInFlight = false;
static unsigned long rxTelemStartMs = 0;
static uint32_t rxLastHopSeq    = 0xFFFFFFFFu;
static uint16_t rxPrevHopHalf   = 0;
static uint8_t  packetsThisHop  = 0;
static unsigned long lastRehabMs = 0;
static uint16_t rxGridCenter    = 0;
static uint8_t  rxGridWidth     = 0;
static uint8_t  rxGridN         = 0;

// SPI OSD MAX7456/AT7456E (частота, угрозы, AFH-маска на экране чипа)
static bool        osdEnabled      = true;
static unsigned long lastOsdFrameMs = 0;
static uint8_t     osdLastFlags    = 0xFF;
static unsigned long lqZeroSinceMs = 0;
static unsigned long lastOsdInitRetryMs = 0;
#endif

// ==================== ПОМОЩНИКИ RADIOLIB 8.x ====================
// skipReceive=true обязателен: getRSSI(false) в RadioLib делает startReceive()+standby()
// и оставляет чип в STANDBY, из-за чего приёмник перестаёт принимать пакеты.
template <typename T>
auto readInstantRssiImpl(T& r, int) -> decltype(r.getRSSI(false, true)) { return r.getRSSI(false, true); }
template <typename T>
auto readInstantRssiImpl(T& r, long) -> decltype(r.getRssiInst()) { return r.getRssiInst(); }
template <typename T>
float readInstantRssiImpl(T& r, ...) { return r.getRSSI(); }
float readInstantRssiDbm() { return readInstantRssiImpl(radio, 0); }

static inline uint32_t halfMhzToHz(uint16_t halfMhz) {
  return (uint32_t)halfMhz * 500000UL;
}

static inline uint32_t profileBandwidthHz(RfProfile prof) {
  return (prof == PROF_LR) ? 250000UL : 500000UL;
}

static inline uint8_t profileSpreadingFactor(RfProfile prof) {
  return (prof == PROF_LR) ? 7 : 6;
}

void attachRadioIrq() {
  radio.setIrqAction(onRadioIrq);
}

// Меняет только фактический профиль чипа (currentRfProfile); рабочий профиль не трогает
void applyRfProfile(RfProfile prof) {
  int stBw = radio.setBandwidth(profileBandwidthHz(prof));
  int stSf = radio.setSpreadingFactor(profileSpreadingFactor(prof));
  int stCr = radio.setCodingRate(5);
  if (stBw != RADIOLIB_ERR_NONE || stSf != RADIOLIB_ERR_NONE || stCr != RADIOLIB_ERR_NONE) {
    Serial.printf("[RADIO] Ошибка профиля %s: BW=%d SF=%d CR=%d\n", profileName(prof), stBw, stSf, stCr);
  }
  currentRfProfile = prof;
}

bool setRadioFreqHalfMhz(uint16_t halfMhz) {
  if (halfMhz < MIN_FREQ_HALF_MHZ || halfMhz > MAX_FREQ_HALF_MHZ) return false;
  if (halfMhz == currentFreqHalfMhz) return true;
  int st = radio.setFrequency(halfMhzToHz(halfMhz));
  if (st == RADIOLIB_ERR_NONE) {
    currentFreqHalfMhz = halfMhz;
    return true;
  }
  Serial.printf("[RADIO] Ошибка setFrequency(%.1f МГц): код %d\n", halfMhz * 0.5f, st);
  return false;
}

// Полная перенастройка чипа: standby, профиль и принудительная запись частоты
void tuneRadio(RfProfile prof, uint16_t halfMhz) {
  radio.standby();
  applyRfProfile(prof);
  currentFreqHalfMhz = 0;
  setRadioFreqHalfMhz(halfMhz);
}

#if !IS_TX_NODE
// Полный перезапуск приёма — только из STANDBY (после tuneRadio, смены режима или ошибки чтения).
// standby() обязателен: LR2021 отвергает команды настройки, находясь в режиме RX (SPI_CMD_INVALID).
static inline void restartRx() {
  const uint32_t t0 = micros();
  irqFlag = false;
  radio.standby();
  rxLastStartCode = radio.startReceive();
  if (rxLastStartCode != RADIOLIB_ERR_NONE) rxStartErrCnt++;
  const uint32_t dt = (uint32_t)(micros() - t0);
  if (dt > rxRestartMaxUs) rxRestartMaxUs = dt;
}

// После пакета чип в RX continuous (timeout INF) сам продолжает приём:
// повторный startReceive() из RX не нужен и отвергается (SPI_CMD_INVALID, -706).
static inline void resumeRx() {
  irqFlag = false;
}
#endif

// ==================== ШИФРОВАНИЕ ПАКЕТОВ (AES-128-CTR + AES-CCM-64), SMART-FHSS PRF ====================
// Ключ: первые 16 байт SHA-256(соль || BIND_PHRASE). В эфир не передаётся.
static void deriveCryptoKey() {
  uint8_t digest[32];
  mbedtls_sha256_context ctx;
  mbedtls_sha256_init(&ctx);
  mbedtls_sha256_starts(&ctx, 0);
  static const char salt[] = "LR2021-LINK-AES128";
  mbedtls_sha256_update(&ctx, (const uint8_t*)salt, sizeof(salt) - 1);
  mbedtls_sha256_update(&ctx, (const uint8_t*)BIND_PHRASE, strlen(BIND_PHRASE));
  mbedtls_sha256_finish(&ctx, digest);
  mbedtls_sha256_free(&ctx);
  memcpy(cryptoKey, digest, CRYPTO_KEY_LEN);
  mbedtls_aes_init(&aesCtx);
  aesReady = (mbedtls_aes_setkey_enc(&aesCtx, cryptoKey, CRYPTO_KEY_LEN * 8) == 0);
  Serial.printf("[CRYPTO] AES-128: %s\n", aesReady ? "OK" : "ОШИБКА");
}

static void aesEncryptBlock(const uint8_t in[16], uint8_t out[16]) {
  uint8_t tmp[16];
  memcpy(tmp, in, 16);
  mbedtls_aes_crypt_ecb(&aesCtx, ESP_AES_ENCRYPT, tmp, out);   // esp_aes: аппаратный AES
}

// ---------- SipHash-2-4: PRF для выбора канала хопа ----------
static uint64_t siphashK0 = 0, siphashK1 = 0;

static inline uint64_t rotl64(uint64_t x, int b) { return (x << b) | (x >> (64 - b)); }

static inline void sipRound(uint64_t& v0, uint64_t& v1, uint64_t& v2, uint64_t& v3) {
  v0 += v1; v1 = rotl64(v1, 13); v1 ^= v0; v0 = rotl64(v0, 32);
  v2 += v3; v3 = rotl64(v3, 16); v3 ^= v2;
  v0 += v3; v3 = rotl64(v3, 21); v3 ^= v0;
  v2 += v1; v1 = rotl64(v1, 17); v1 ^= v2; v2 = rotl64(v2, 32);
}

static uint64_t siphash24(const uint8_t* in, size_t len, uint64_t k0, uint64_t k1) {
  uint64_t v0 = 0x736f6d6570736575ULL ^ k0;
  uint64_t v1 = 0x646f72616e646f6dULL ^ k1;
  uint64_t v2 = 0x6c7967656e657261ULL ^ k0;
  uint64_t v3 = 0x7465646279746573ULL ^ k1;
  const uint8_t* p = in;
  size_t left = len;
  for (; left >= 8; left -= 8, p += 8) {
    uint64_t m = 0;
    for (int i = 7; i >= 0; i--) m = (m << 8) | p[i];
    v3 ^= m;
    sipRound(v0, v1, v2, v3); sipRound(v0, v1, v2, v3);
    v0 ^= m;
  }
  uint64_t b = (uint64_t)len << 56;
  for (size_t i = 0; i < left; i++) b |= (uint64_t)p[i] << (8 * i);
  v3 ^= b;
  sipRound(v0, v1, v2, v3); sipRound(v0, v1, v2, v3);
  v0 ^= b;
  v2 ^= 0xFF;
  sipRound(v0, v1, v2, v3); sipRound(v0, v1, v2, v3);
  sipRound(v0, v1, v2, v3); sipRound(v0, v1, v2, v3);
  return v0 ^ v1 ^ v2 ^ v3;
}

// Ключ PRF: SHA-256("LR2021-HOP-SIPHASH" || AES-ключ || BIND_UID)
static void deriveHopPrfKey() {
  uint8_t d[32];
  mbedtls_sha256_context ctx;
  mbedtls_sha256_init(&ctx);
  mbedtls_sha256_starts(&ctx, 0);
  static const char salt[] = "LR2021-HOP-SIPHASH";
  mbedtls_sha256_update(&ctx, (const uint8_t*)salt, sizeof(salt) - 1);
  mbedtls_sha256_update(&ctx, cryptoKey, CRYPTO_KEY_LEN);
  const uint8_t uidb[4] = { (uint8_t)(bindUid >> 24), (uint8_t)(bindUid >> 16),
                            (uint8_t)(bindUid >> 8),  (uint8_t)bindUid };
  mbedtls_sha256_update(&ctx, uidb, 4);
  mbedtls_sha256_finish(&ctx, d);
  mbedtls_sha256_free(&ctx);
  siphashK0 = 0; siphashK1 = 0;
  for (int i = 0; i < 8; i++) {
    siphashK0 |= (uint64_t)d[i] << (8 * i);
    siphashK1 |= (uint64_t)d[8 + i] << (8 * i);
  }
}

static inline void putBe32(uint8_t* p, uint32_t v) {
  p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16);
  p[2] = (uint8_t)(v >> 8);  p[3] = (uint8_t)v;
}

// PRF(key, номер хопа, BIND_UID, epoch сессии): без ключа последовательность непредсказуема
static uint32_t hopPrf32(uint32_t hopSeq) {
  uint8_t msg[13];
  putBe32(&msg[0], hopSeq);
  putBe32(&msg[4], bindUid);
  putBe32(&msg[8], cryptoSessionId);
  msg[12] = 0x5A;
  return (uint32_t)(siphash24(msg, sizeof(msg), siphashK0, siphashK1) & 0xFFFFFFFFu);
}

// Сетка хопов: до 16 частот внутри окна (шаг 1 МГц; при широком окне — равномерная выборка)
struct HopGrid {
  uint16_t half[HOP_MAX_CHANNELS];
  uint8_t  n;
};

static HopGrid buildHopGrid(uint16_t centerHalf, uint8_t widthMhz) {
  HopPlan p = computeHopPlan(centerHalf, widthMhz);
  HopGrid g;
  g.n = (p.count > HOP_MAX_CHANNELS) ? HOP_MAX_CHANNELS : p.count;
  for (uint8_t i = 0; i < g.n; i++) {
    uint16_t idx = (p.count <= HOP_MAX_CHANNELS)
                     ? i
                     : (uint16_t)(((uint32_t)i * (p.count - 1)) / (g.n - 1));
    g.half[i] = (uint16_t)(p.startHalf + 2u * idx);
  }
  return g;
}

// Канал хопа: PRF по номеру слота; соседние хопы не попадают на ту же/соседнюю частоту.
// Номер слота (а не pktCtr) выбран потому, что RX вычисляет канал ДО приёма пакета:
// при основе на pktCtr первый же потерянный пакет развёл бы расписания TX и RX.
static uint16_t selectHopHalf(uint32_t hopSeq, uint16_t centerHalf, uint8_t widthMhz, uint16_t mask) {
  HopGrid g = buildHopGrid(centerHalf, widthMhz);
  uint8_t cl[HOP_MAX_CHANNELS];
  uint8_t m = 0;
  for (uint8_t i = 0; i < g.n; i++) if ((mask >> i) & 1u) cl[m++] = i;
  if (m == 0) for (uint8_t i = 0; i < g.n; i++) cl[m++] = i;
  uint8_t k = (uint8_t)(hopPrf32(hopSeq) % m);
  if (m > 2) {
    uint8_t pk = (uint8_t)(hopPrf32(hopSeq ? (hopSeq - 1) : 0xFFFFFFFFu) % m);
    for (uint8_t t = 0; t < m; t++) {
      int d = (int)cl[k] - (int)cl[pk];
      if (d < 0) d = -d;
      if (d >= 2) break;
      k = (uint8_t)((k + 1) % m);
    }
  }
  return g.half[cl[k]];
}

// ---------- AES-128-CCM-64 (RFC 3610, L=2, nonce 13 байт, тег 8 байт) ----------
static void makeNonce13(uint8_t nonce[13], uint32_t session, uint32_t pktCtr, uint8_t domain) {
  nonce[0] = (uint8_t)(session >> 24); nonce[1] = (uint8_t)(session >> 16);
  nonce[2] = (uint8_t)(session >> 8);  nonce[3] = (uint8_t)session;
  nonce[4] = (uint8_t)(pktCtr >> 24);  nonce[5] = (uint8_t)(pktCtr >> 16);
  nonce[6] = (uint8_t)(pktCtr >> 8);   nonce[7] = (uint8_t)pktCtr;
  nonce[8] = domain;                   // домен направления исключает совпадение счётчиков
  nonce[9] = 0; nonce[10] = 0; nonce[11] = 0; nonce[12] = 0;
}

static void ccmCtrBlock(const uint8_t nonce[13], uint16_t counter, uint8_t out[16]) {
  uint8_t a[16];
  a[0] = 0x01;                       // flags: L-1 = 1
  memcpy(&a[1], nonce, 13);
  a[14] = (uint8_t)(counter >> 8);
  a[15] = (uint8_t)counter;
  aesEncryptBlock(a, out);
}

// CTR-поток CCM: блоки данных начинаются со счётчика 1 (0 занят тегом)
static void ccmXorBody(uint8_t* data, size_t len, const uint8_t nonce[13]) {
  uint8_t s[16];
  uint16_t ctr = 1;
  size_t off = 0;
  while (off < len) {
    ccmCtrBlock(nonce, ctr++, s);
    size_t n = len - off;
    if (n > 16) n = 16;
    for (size_t i = 0; i < n; i++) data[off + i] ^= s[i];
    off += n;
  }
}

static void ccmMacFeed(uint8_t x[16], const uint8_t* data, size_t len) {
  size_t off = 0;
  while (off < len) {
    uint8_t blk[16] = {0};
    size_t n = len - off;
    if (n > 16) n = 16;
    memcpy(blk, data + off, n);
    for (int j = 0; j < 16; j++) x[j] ^= blk[j];
    aesEncryptBlock(x, x);
    off += n;
  }
}

static void ccmComputeTag(const uint8_t* hdr, size_t aLen, const uint8_t* body, size_t bLen,
                          const uint8_t nonce[13], uint8_t tag[CRYPTO_TAG_LEN]) {
  uint8_t x[16];
  uint8_t b0[16];
  b0[0] = 0x59;                      // Adata=1, (M-2)/2=3 (M=8), L-1=1
  memcpy(&b0[1], nonce, 13);
  b0[14] = (uint8_t)(bLen >> 8);
  b0[15] = (uint8_t)bLen;
  aesEncryptBlock(b0, x);
  if (aLen > 0 && aLen <= 14) {
    uint8_t ab[16] = {0};
    ab[0] = 0;
    ab[1] = (uint8_t)aLen;
    memcpy(&ab[2], hdr, aLen);
    ccmMacFeed(x, ab, 16);
  }
  ccmMacFeed(x, body, bLen);
  uint8_t s0[16];
  ccmCtrBlock(nonce, 0, s0);
  for (size_t i = 0; i < CRYPTO_TAG_LEN; i++) tag[i] = x[i] ^ s0[i];
}

static void ccmXorBodyWithKey(uint8_t* buf, size_t encOff, size_t encLen,
                              uint32_t session, uint32_t ctr, uint8_t domain) {
  uint8_t nonce[13];
  makeNonce13(nonce, session, ctr, domain);
  ccmXorBody(buf + encOff, encLen, nonce);
}

// Encrypt-then-MAC: тело шифруется CTR, тег CCM считается по заголовку и шифротексту
static void sealPacket(uint8_t* buf, size_t encOff, size_t encLen, size_t micOff,
                       uint32_t session, uint32_t ctr, uint8_t domain) {
  if (!aesReady) { memset(buf + micOff, 0, CRYPTO_TAG_LEN); return; }
  uint8_t nonce[13];
  makeNonce13(nonce, session, ctr, domain);
  ccmXorBody(buf + encOff, encLen, nonce);
  ccmComputeTag(buf, encOff, buf + encOff, encLen, nonce, buf + micOff);
}

static bool verifyPacketTag(const uint8_t* buf, size_t encOff, size_t encLen, size_t micOff,
                            uint32_t session, uint32_t ctr, uint8_t domain) {
  if (!aesReady) return false;
  uint8_t nonce[13], tag[CRYPTO_TAG_LEN];
  makeNonce13(nonce, session, ctr, domain);
  ccmComputeTag(buf, encOff, buf + encOff, encLen, nonce, tag);
  uint8_t diff = 0;
  for (size_t i = 0; i < CRYPTO_TAG_LEN; i++) diff |= (uint8_t)(tag[i] ^ buf[micOff + i]);
  return diff == 0;
}

static inline void decryptPacketBody(uint8_t* buf, size_t encOff, size_t encLen,
                                     uint32_t session, uint32_t ctr, uint8_t domain) {
  ccmXorBodyWithKey(buf, encOff, encLen, session, ctr, domain);
}

#if !IS_TX_NODE
// Антиповтор: строго возрастающий счётчик в пределах сессии. BIND и новый ID сессии
// (перезагрузка TX) сбрасывают счётчик; подделать сессию нельзя — она входит в тег.
static bool acceptRxCounter(uint32_t session, uint32_t ctr, bool isBind) {
  if (isBind || !rxHaveSession || session != rxLastSession) {
    rxLastSession = session;
    rxLastCtr     = ctr;
    rxHaveSession = true;
    return true;
  }
  if ((int32_t)(ctr - rxLastCtr) <= 0) return false;
  const uint32_t gap = ctr - rxLastCtr - 1;
  if (gap > 0) {
    rxPktGaps  += gap;
    rxGapEvents++;
    if (gap > rxGapMax) rxGapMax = gap;
  }
  rxLastCtr = ctr;
  return true;
}

// ---------- AFH на RX: рейтинг каналов и маска ----------
// Чистая маска: каналы >= AFH_BLOCK_THRESHOLD; если чистых меньше AFH_MIN_CLEAN —
// принудительно оставляем AFH_MIN_CLEAN лучших по рейтингу.
static uint16_t afhBuildCleanMask(uint8_t n) {
  uint16_t mask = 0;
  uint8_t  clean = 0;
  for (uint8_t i = 0; i < n; i++) {
    if (afhScore[i] >= AFH_BLOCK_THRESHOLD) { mask |= (uint16_t)(1u << i); clean++; }
  }
  if (clean < AFH_MIN_CLEAN) {
    uint16_t bestMask = 0;
    bool used[HOP_MAX_CHANNELS] = {false};
    for (uint8_t k = 0; k < AFH_MIN_CLEAN && k < n; k++) {
      uint8_t best = 0xFF;
      for (uint8_t i = 0; i < n; i++) {
        if (used[i]) continue;
        if (best == 0xFF || afhScore[i] > afhScore[best]) best = i;
      }
      used[best] = true;
      bestMask |= (uint16_t)(1u << best);
    }
    mask = bestMask;
  }
  if (mask == 0) mask = (n >= HOP_MAX_CHANNELS) ? 0xFFFF : (uint16_t)((1u << n) - 1);
  return mask;
}

static void afhRecomputeProposal() {
  HopGrid g = buildHopGrid(workFreqHalfMhz, fhssWidthMhz);
  uint16_t mask = afhBuildCleanMask(g.n);
  if (mask != afhProposalMask) {
    afhProposalMask = mask;
    afhProposalGen++;
    if (afhProposalGen == 0) afhProposalGen = 1;
    telemPending = true;
  }
}

// Изменение рейтинга канала: успех +12, пропуск -18, низкий SNR -12, CRC/тег -35
static void afhRateHalf(uint16_t half, int delta) {
  HopGrid g = buildHopGrid(workFreqHalfMhz, fhssWidthMhz);
  for (uint8_t i = 0; i < g.n; i++) {
    if (g.half[i] == half) {
      int s = (int)afhScore[i] + delta;
      afhScore[i] = (uint8_t)constrain(s, 0, 100);
      afhRecomputeProposal();
      return;
    }
  }
}

// Обратный TDD-слот: телеметрия RX -> TX (маска + флаги угроз), CCM-64
static void sendTelemNow(uint32_t txHopSeq) {
  TelemPacket tp = {};
  tp.hdr       = makePktHdr(PKT_KIND_TELEM);
  tp.uid       = bindUid;
  tp.session   = cryptoSessionId;
  tp.pktCtr    = ++rxTelemCtr;
  tp.cleanMask = afhProposalMask;
  tp.flags     = telemFlags;
  tp.maskGen   = afhProposalGen;
  tp.rxMs      = (uint32_t)(millis() + (uint32_t)hsOffset);

  HopGrid g = buildHopGrid(workFreqHalfMhz, fhssWidthMhz);
  uint8_t blocked = 0;
  for (uint8_t i = 0; i < g.n; i++) if (((afhProposalMask >> i) & 1u) == 0) blocked++;
  if (blocked >= 4) tp.flags |= THREAT_JAM;

  uint8_t raw[sizeof(TelemPacket)];
  memcpy(raw, &tp, sizeof(tp));
  sealPacket(raw, TELEM_ENC_OFF, TELEM_ENC_LEN, TELEM_MIC_LEN,
             tp.session, tp.pktCtr, CRYPTO_DOMAIN_UL);

  const uint16_t hopHalf = selectHopHalf(txHopSeq, workFreqHalfMhz, fhssWidthMhz, afhActiveMask);
  radio.standby();
  if (hopHalf != currentFreqHalfMhz) {
    currentFreqHalfMhz = 0;
    setRadioFreqHalfMhz(hopHalf);
  }
  irqFlag = false;
  if (radio.startTransmit(raw, sizeof(raw)) == RADIOLIB_ERR_NONE) {
    rxTelemInFlight = true;
    rxTelemStartMs  = millis();
    telemPending    = false;
    pktSinceTelem   = 0;
    telemFlags     &= (uint8_t)~(THREAT_SPOOF | THREAT_LOW_SNR);   // отправлены
  } else {
    restartRx();
  }
}
#endif

// ==================== НАСТРОЙКИ NVS, МОЩНОСТЬ И BIND ====================
void saveSettingsToNvs() {
  nvsPrefs.putUShort("freq", workFreqHalfMhz);
  nvsPrefs.putUShort("pfrq", prevWorkFreqHalfMhz);
  nvsPrefs.putUChar("prof",  (uint8_t)workRfProfile);
  nvsPrefs.putUChar("pwrI",  currentPowerIdx);
  nvsPrefs.putChar("pwrD",   currentChipDbm);
  nvsPrefs.putUChar("fhss",  fhssWidthMhz);
#if !IS_TX_NODE
  nvsPrefs.putUChar("osdEn", osdEnabled ? 1 : 0);
#endif
}

void loadSettingsFromNvs() {
  const uint16_t storedFreq = nvsPrefs.getUShort("freq", DEFAULT_FREQ_HALF_MHZ);
  const FreqBand& bootBand  = FREQ_BANDS[freqBandIndex(storedFreq)];
  // Частота из отключённой полосы (или вне полос) заменяется значением по умолчанию
  // ближайшей включённой полосы
  workFreqHalfMhz  = bandEnabledForHalf(storedFreq)
                       ? constrain(storedFreq, bootBand.minHalfMhz, bootBand.maxHalfMhz)
                       : bootBand.defHalfMhz;
  uint16_t pf      = nvsPrefs.getUShort("pfrq", 0);
  prevWorkFreqHalfMhz = (pf >= MIN_FREQ_HALF_MHZ && pf <= MAX_FREQ_HALF_MHZ &&
                         bandEnabledForHalf(pf) && pf != workFreqHalfMhz) ? pf : 0;
  workRfProfile    = (nvsPrefs.getUChar("prof", (uint8_t)PROF_FAST) == (uint8_t)PROF_LR) ? PROF_LR : PROF_FAST;
  currentPowerIdx  = constrain(nvsPrefs.getUChar("pwrI", DEFAULT_POWER_IDX), 0, NUM_POWER_LEVELS - 1);
  currentChipDbm   = constrain(nvsPrefs.getChar("pwrD", TX_POWER_CHIP_DBM[DEFAULT_POWER_IDX]), TX_MIN_CHIP_DBM, TX_MAX_CHIP_DBM);
  const FreqBand& band = FREQ_BANDS[freqBandIndex(workFreqHalfMhz)];
  fhssWidthMhz     = constrain(nvsPrefs.getUChar("fhss", DEFAULT_HOP_WIDTH_MHZ),
                               HOP_MIN_WIDTH_MHZ, band.maxHopWidthMhz);
  pendingHopWidthMhz = fhssWidthMhz;
#if !IS_TX_NODE
  osdEnabled       = (nvsPrefs.getUChar("osdEn", 1) != 0);
#endif
}

#if IS_TX_NODE
// Лимиты мощности зависят от пути чипа: LF 150..1090 МГц (-9..+22 dBm), HF 2400..2500 МГц (-19..+12 dBm)
static inline int8_t clampChipPowerForBand(int8_t dbm) {
  if (!radioOk) return dbm;
  return constrain(dbm, radio.getOutputPowerMin(), radio.getOutputPowerMax());
}

void applyPendingTxPowerNow() {
  if (!pendingPowerUpdate) return;
  pendingPowerUpdate = false;
  radio.standby();
  const int8_t applied = clampChipPowerForBand(currentChipDbm);
  int st = radio.setOutputPower(applied);
  digitalWrite(PIN_FAN, (currentPowerIdx >= 3) ? HIGH : LOW);
  if (st == RADIOLIB_ERR_NONE) {
    Serial.printf("[TX PWR] Установлено: %d dBm (ступень %u: %u mW)%s\n",
                  applied, currentPowerIdx, TX_POWER_MW_TABLE[currentPowerIdx],
                  (applied != currentChipDbm) ? " [ограничено для текущего диапазона]" : "");
  } else {
    Serial.printf("[TX PWR] ОШИБКА setOutputPower(%d dBm): код %d\n", applied, st);
  }
}

void queueTxChipPowerDbm(int8_t newDbm) {
  newDbm = constrain(newDbm, TX_MIN_CHIP_DBM, TX_MAX_CHIP_DBM);
  currentChipDbm = newDbm;
  uint8_t bestIdx = 0; int8_t minDiff = 100;
  for (uint8_t i = 0; i < NUM_POWER_LEVELS; i++) {
    int8_t diff = abs(newDbm - TX_POWER_CHIP_DBM[i]);
    if (diff < minDiff) { minDiff = diff; bestIdx = i; }
  }
  currentPowerIdx    = bestIdx;
  pendingPowerUpdate = true;   // во время BIND будет применено после его завершения
  saveSettingsToNvs();
}

void queueTxPowerByIndex(uint8_t idx) {
  if (idx >= NUM_POWER_LEVELS) idx = NUM_POWER_LEVELS - 1;
  currentPowerIdx    = idx;
  // На 2.4 ГГц — отдельная таблица: FEM насыщается, старые ступени давали одинаковый выход
  currentChipDbm     = isHfFreqHalfMhz(currentFreqHalfMhz) ? TX_POWER_CHIP_DBM_HF[idx]
                                                           : TX_POWER_CHIP_DBM[idx];
  pendingPowerUpdate = true;
  saveSettingsToNvs();
}

void startTxBindMode() {
  if (txBindMode || !radioOk) return;
  radio.standby();
  txState        = TX_IDLE;
  txBindMode     = true;
  txBindStartMs  = millis();
  lastBindSendMs = 0;
  // Привязка — чистый старт: маска AFH сбрасывается, после BIND оба узла на всех каналах
  txActiveMask   = 0xFFFF;
  txPendSet      = false;
  // Меняется только фактический профиль чипа; workRfProfile сохраняется и уходит в BindPacket
  const uint16_t bindHalf = bindFreqHalfMhzFor(workFreqHalfMhz);
  tuneRadio(PROF_FAST, bindHalf);
  int st = radio.setOutputPower(TX_POWER_CHIP_DBM[BIND_TX_POWER_IDX]);
  if (st != RADIOLIB_ERR_NONE) {
    Serial.printf("[TX BIND] ОШИБКА setOutputPower: код %d\n", st);
  }
  attachRadioIrq();
  Serial.printf("[TX BIND] Старт привязки на %.1f МГц (8 с, %u mW). Передаём: %.1f МГц, %s\n",
                bindHalf * 0.5f, TX_POWER_MW_TABLE[BIND_TX_POWER_IDX],
                workFreqHalfMhz * 0.5f, profileName(workRfProfile));
}

void stopTxBindMode() {
  if (!txBindMode) return;
  txBindMode = false;
  tuneRadio(workRfProfile, workFreqHalfMhz);
  pendingPowerUpdate = true;
  applyPendingTxPowerNow();
  attachRadioIrq();
  txState        = TX_IDLE;
  cmdSyncRepeats = CMD_SYNC_REPEATS;
  lastTxSendMs   = millis();
  lastTelemMs    = millis();
  Serial.printf("[TX BIND] Привязка завершена. Работа на %.1f МГц (%s)\n",
                workFreqHalfMhz * 0.5f, profileName(workRfProfile));
}

#else // RX NODE

void setRxBindMode(bool enable) {
  if (!radioOk) return;
  rxBindMode = enable;
  if (enable) {
    rxSyncLocked = false;
    tuneRadio(PROF_FAST, BIND_FREQ_LF_HALF_MHZ);
    lastRescanMs = millis();
    if (FREQ_BANDS[NUM_FREQ_BANDS - 1].enabled) {
      Serial.printf("[RX BIND] Включён режим привязки (%.1f / %.1f МГц, Fast 55Hz).\n",
                    BIND_FREQ_LF_HALF_MHZ * 0.5f, BIND_FREQ_HF_HALF_MHZ * 0.5f);
    } else {
      Serial.printf("[RX BIND] Включён режим привязки (%.1f МГц, Fast 55Hz).\n",
                    BIND_FREQ_LF_HALF_MHZ * 0.5f);
    }
  } else {
    tuneRadio(workRfProfile, workFreqHalfMhz);
    lastRescanMs = millis();
    rxRescanStep = 1;   // рабочая конфигурация уже выставлена
    digitalWrite(PIN_LED, LOW);
    Serial.println("[RX BIND] Режим привязки выключен.");
  }
  attachRadioIrq();
  restartRx();
}
#endif

// ==================== ПЕРЕДАЧА ПАКЕТОВ НА TX (ФИКСИРОВАННАЯ ЧАСТОТА) ====================
#if IS_TX_NODE
void sendBindPacketNow() {
  BindPacket pkt = {};
  pkt.hdr         = makePktHdr(PKT_KIND_BIND);
  pkt.uid         = bindUid;
  pkt.rfProfile   = (uint8_t)workRfProfile;
  pkt.freqHalfMhz = workFreqHalfMhz;
  pkt.txMs        = (uint32_t)millis();
  pkt.session     = cryptoSessionId;
  pkt.pktCtr      = ++txPktCtr;

  memcpy(txRawBuf, &pkt, sizeof(pkt));
  sealPacket(txRawBuf, BIND_ENC_OFF, BIND_ENC_LEN, BIND_MIC_LEN,
             pkt.session, pkt.pktCtr, CRYPTO_DOMAIN_DL);
  irqFlag = false;
  if (radio.startTransmit(txRawBuf, sizeof(pkt)) == RADIOLIB_ERR_NONE) {
    txState   = TX_SENDING;
    txStartMs = millis();
  }
}

void sendNextRcOrCtrlPacket(unsigned long now) {
  bool isCtrl = (now - lastCtrlSendMs >= CTRL_INTERVAL_MS) || (cmdSyncRepeats > 0);

  if (pendingConfigCmd && cmdSyncRepeats == 1) {
    if (pendingFreqHalfMhz != workFreqHalfMhz) prevWorkFreqHalfMhz = workFreqHalfMhz;
    workFreqHalfMhz  = pendingFreqHalfMhz;
    workRfProfile    = pendingProfile;
    fhssWidthMhz     = pendingHopWidthMhz;
    radio.standby();
    if (workRfProfile != currentRfProfile) applyRfProfile(workRfProfile);
    setRadioFreqHalfMhz(workFreqHalfMhz);
    // При переходе LF <-> HF (2.4 ГГц) меняются и лимиты мощности, и рабочая зона FEM:
    // пересчитываем ступень по таблице новой полосы и применяем мощность заново
    currentChipDbm = isHfFreqHalfMhz(workFreqHalfMhz) ? TX_POWER_CHIP_DBM_HF[currentPowerIdx]
                                                      : TX_POWER_CHIP_DBM[currentPowerIdx];
    pendingPowerUpdate = true;
    applyPendingTxPowerNow();
    saveSettingsToNvs();
    pendingConfigCmd = false;
    Serial.printf("[TX CFG] Переход выполнен: %.1f МГц, %s, FHSS %u МГц\n",
                  workFreqHalfMhz * 0.5f, profileName(workRfProfile), fhssWidthMhz);
  }
  if (cmdSyncRepeats > 0) cmdSyncRepeats--;

  // Smart-FHSS: канал на текущий слот времени TX (PRF + активная маска AFH)
  const uint16_t hopHalf = selectHopHalf((uint32_t)(now / HOP_PERIOD_MS),
                                         workFreqHalfMhz, fhssWidthMhz, txActiveMask);
  if (hopHalf != currentFreqHalfMhz) {
    radio.standby();
    currentFreqHalfMhz = 0;
    setRadioFreqHalfMhz(hopHalf);
  }

  size_t pktLen = 0;
  if (isCtrl) {
    lastCtrlSendMs = now;
    CtrlPacket pkt = {};
    pkt.hdr          = makePktHdr(PKT_KIND_CTRL);
    pkt.uid          = bindUid;
    pkt.rfProfile    = (uint8_t)(pendingConfigCmd ? pendingProfile : workRfProfile);
    pkt.freqHalfMhz  = pendingConfigCmd ? pendingFreqHalfMhz : workFreqHalfMhz;
    pkt.txPowerIdx   = currentPowerIdx;
    pkt.fhssWidthMhz = pendingConfigCmd ? pendingHopWidthMhz : fhssWidthMhz;
    pkt.txMs         = (uint32_t)now;
    memcpy(pkt.rcPayload, rcChannelsPacked, 22);
    pkt.actMaskGen   = txActiveGen;
    pkt.pendMaskGen  = txPendSet ? txPendGen : 0;
    pkt.pendMask     = txPendSet ? txPendMask : 0;
    pkt.pendApplyHop = txPendSet ? txPendApplyHop : 0;
    pkt.session      = cryptoSessionId;
    pkt.pktCtr       = ++txPktCtr;

    memcpy(txRawBuf, &pkt, sizeof(pkt));
    sealPacket(txRawBuf, CTRL_ENC_OFF, CTRL_ENC_LEN, CTRL_MIC_LEN,
               pkt.session, pkt.pktCtr, CRYPTO_DOMAIN_DL);
    pktLen = sizeof(pkt);
  } else {
    FastRcPacket pkt = {};
    pkt.hdr = makePktHdr(PKT_KIND_FAST_RC);
    pkt.uid = bindUid;
    memcpy(pkt.rcPayload, rcChannelsPacked, 22);
    pkt.txMs    = (uint32_t)now;
    pkt.session = cryptoSessionId;
    pkt.pktCtr  = ++txPktCtr;

    memcpy(txRawBuf, &pkt, sizeof(pkt));
    sealPacket(txRawBuf, FAST_ENC_OFF, FAST_ENC_LEN, FAST_MIC_LEN,
               pkt.session, pkt.pktCtr, CRYPTO_DOMAIN_DL);
    pktLen = sizeof(pkt);
  }

  irqFlag = false;
  if (radio.startTransmit(txRawBuf, pktLen) == RADIOLIB_ERR_NONE) {
    txState   = TX_SENDING;
    txStartMs = millis();
  }
}

// Приём AFH-телеметрии RX в обратном TDD-слоте (CCM-64, домен UL, антиповтор)
void handleTxTelemetryPacket() {
  static uint32_t telemLastSession = 0;
  static uint32_t telemLastCtr     = 0;
  static bool     telemHaveSession = false;

  size_t len = radio.getPacketLength();
  if (len == sizeof(TelemPacket)) {
    uint8_t raw[sizeof(TelemPacket)];
    if (radio.readData(raw, len) == RADIOLIB_ERR_NONE) {
      TelemPacket tp;
      memcpy(&tp, raw, sizeof(tp));
      if ((tp.hdr & PKT_KIND_MASK) == PKT_KIND_TELEM && tp.uid == bindUid &&
          verifyPacketTag(raw, TELEM_ENC_OFF, TELEM_ENC_LEN, TELEM_MIC_LEN,
                          tp.session, tp.pktCtr, CRYPTO_DOMAIN_UL)) {
        bool fresh = (!telemHaveSession || tp.session != telemLastSession ||
                      (int32_t)(tp.pktCtr - telemLastCtr) > 0);
        if (fresh) {
          telemHaveSession = true;
          telemLastSession = tp.session;
          telemLastCtr     = tp.pktCtr;

          decryptPacketBody(raw, TELEM_ENC_OFF, TELEM_ENC_LEN,
                            tp.session, tp.pktCtr, CRYPTO_DOMAIN_UL);
          memcpy(&tp, raw, sizeof(tp));
          lastTelemMs = millis();

          const uint16_t mask = tp.cleanMask ? tp.cleanMask : 0xFFFF;
          if (tp.maskGen == txActiveGen) {
            if (mask == txActiveMask) txPendSet = false;
          } else if (!txPendSet || txPendGen != tp.maskGen || txPendMask != mask) {
            txPendMask     = mask;
            txPendGen      = tp.maskGen;
            txPendApplyHop = (uint16_t)((uint32_t)(millis() / HOP_PERIOD_MS) + MASK_COUNTDOWN_HOPS);
            txPendSet      = true;
            Serial.printf("[TX AFH] Маска 0x%04X (gen %u), применение через %u хопов\n",
                          mask, tp.maskGen, (unsigned)MASK_COUNTDOWN_HOPS);
          }

          static uint8_t lastFlags = 0;
          if (tp.flags != lastFlags) {
            lastFlags = tp.flags;
            Serial.printf("[TX AFH] Угрозы: 0x%02X%s%s%s\n", tp.flags,
                          (tp.flags & THREAT_JAM) ? " JAM" : "",
                          (tp.flags & THREAT_SPOOF) ? " SPOOF" : "",
                          (tp.flags & THREAT_LOW_SNR) ? " LOWSNR" : "");
          }
        }
      }
    }
  }
  radio.standby();
  txState      = TX_IDLE;
  lastTxSendMs = millis();
}

void updateTxRadioLoop() {
  unsigned long now = millis();
  const uint32_t hopSeq = (uint32_t)(now / HOP_PERIOD_MS);

  // Маска AFH применяется на абсолютном номере хопа: RX получает тот же номер в эхе Ctrl
  if (hopSeq != txLastHopSeq) {
    txLastHopSeq = hopSeq;
    if (txPendSet && (uint16_t)hopSeq == txPendApplyHop) {
      txActiveMask = txPendMask;
      txActiveGen  = txPendGen;
      txPendSet    = false;
      Serial.printf("[TX AFH] Маска применена: 0x%04X (gen %u)\n", txActiveMask, txActiveGen);
    }
  }

  // Обратный канал заглушён: 10 с без телеметрии — безопасный сброс на все каналы
  if (!txBindMode && txActiveMask != 0xFFFF && now - lastTelemMs >= MASK_FALLBACK_MS) {
    txPendMask     = 0xFFFF;
    txPendGen      = (uint8_t)(txActiveGen + 1);
    if (txPendGen == 0) txPendGen = 1;
    txPendApplyHop = (uint16_t)(hopSeq + MASK_COUNTDOWN_HOPS);
    txPendSet      = true;
    lastTelemMs    = now;
    Serial.println("[TX AFH] Нет телеметрии 10 с: маска сброшена на все каналы");
  }

  if (txBindMode && (now - txBindStartMs >= TX_BIND_DURATION_MS)) {
    stopTxBindMode();
  }

  if (txState == TX_SENDING) {
    if (irqFlag) {
      irqFlag = false;
      radio.finishTransmit();
      txOkCount++;
      txState = TX_IDLE;
      digitalWrite(PIN_LED, !digitalRead(PIN_LED));
    } else if (now - txStartMs >= TX_TIMEOUT_MS) {
      radio.standby();
      txTimeoutCnt++;
      txState = TX_IDLE;
    }
  }

  if (txState == TX_LISTEN) {
    // Резервный опрос IRQ по SPI, если DIO9 не доходит до GPIO
    static unsigned long lastListenPollMs = 0;
    if (!irqFlag && (now - lastListenPollMs >= 2UL)) {
      lastListenPollMs = now;
      if (radio.getIrqFlags() & RADIOLIB_LR2021_IRQ_RX_DONE) irqFlag = true;
    }
    if (irqFlag) {
      irqFlag = false;
      handleTxTelemetryPacket();
    } else if (now - txListenStartMs >= REV_WINDOW_LEN_MS) {
      radio.standby();
      txState      = TX_IDLE;
      lastTxSendMs = now;
    }
    return;
  }

  if (txState == TX_IDLE) {
    if (txBindMode) {
      // Мощность BIND фиксирована; изменения мощности применятся в stopTxBindMode()
      if (now - lastBindSendMs >= 25UL) {
        lastBindSendMs = now;
        sendBindPacketNow();
      }
      return;
    }

    // Обратный TDD-слот на чётных хопах: слушаем телеметрию RX
    const uint32_t phase = (uint32_t)(now % HOP_PERIOD_MS);
    if ((hopSeq & 1u) == 0 &&
        phase >= REV_WINDOW_START_MS && phase < REV_WINDOW_START_MS + REV_WINDOW_LEN_MS) {
      const uint16_t hopHalf = selectHopHalf(hopSeq, workFreqHalfMhz, fhssWidthMhz, txActiveMask);
      radio.standby();
      if (hopHalf != currentFreqHalfMhz) {
        currentFreqHalfMhz = 0;
        setRadioFreqHalfMhz(hopHalf);
      }
      irqFlag = false;
      if (radio.startReceive() == RADIOLIB_ERR_NONE) {
        txState         = TX_LISTEN;
        txListenStartMs = now;
        return;
      }
    }

    applyPendingTxPowerNow();

    uint32_t slotMs = getSlotIntervalMs();
    if (now - lastTxSendMs >= slotMs) {
      if (now - lastTxSendMs > slotMs * 3) {
        lastTxSendMs = now;
      } else {
        lastTxSendMs += slotMs;
      }
      sendNextRcOrCtrlPacket(now);
    }
  }
}
#endif // IS_TX_NODE

// ==================== ПРИЁМ ПАКЕТОВ НА RX (ФИКСИРОВАННАЯ ЧАСТОТА) ====================
#if !IS_TX_NODE
// Оценка часов TX: метка txMs + эфирное время пакета (ToA).
// txMs проставляется в TX перед началом передачи, а `now` на RX — уже после
// окончания приёма, поэтому без компенсации ToA оценка систематически отстаёт
// от реального времени TX на величину ToA: RX поздно перестраивается на новый
// канал хопа и промахивается пакетами, а окно передачи телеметрии [210, 230)
// уезжает за пределы окна приёма TX [195, 240).
static int32_t rxHsFromTxStamp(uint32_t txMs, unsigned long now, size_t len) {
  const uint32_t toAms = (radio.getTimeOnAir((uint16_t)len) + 999UL) / 1000UL;
  return (int32_t)(txMs - (uint32_t)now) + (int32_t)toAms;
}

// Опережающая перестройка канала: RX уходит на частоту следующего хопа за
// HOP_RETUNE_LEAD_MS до границы, чтобы к моменту перехода TX уже был готов и
// не пропускал пакеты, начавшиеся сразу после границы хопа
static constexpr uint32_t HOP_RETUNE_LEAD_MS = 8;

// Отладочный лог отказов приёма (uid/MIC/неизвестный пакет): первые 20 событий.
// По нему видно, чужая это ссылка (несовпадение uid/session) или свои пакеты
// не расшифровываются (рассинхрон сессии/ключа, помехи, перегрузка входа)
static uint8_t rxDbgRejectsLeft = 20;
static void rxLogReject(uint8_t kind, size_t len, uint32_t uid, uint32_t session,
                        uint32_t ctr, float rssi) {
  if (rxDbgRejectsLeft == 0) return;
  rxDbgRejectsLeft--;
  Serial.printf("[RX DBG] REJ kind=%u len=%u uid=%08lX ses=%08lX ctr=%lu rssi=%.1f\n",
                (unsigned)kind, (unsigned)len, (unsigned long)uid, (unsigned long)session,
                (unsigned long)ctr, rssi);
}

void handleRxPacketIrq() {
  unsigned long now = millis();
  rxIrqCount++;

  size_t len = radio.getPacketLength();
  if (len == 0 || len > 64) {
    restartRx();
    return;
  }

  uint8_t raw[64];
  int st = radio.readData(raw, len);
  if (st != RADIOLIB_ERR_NONE) {
    rxCrcErrors++;
    if (rxSyncLocked) afhRateHalf(currentFreqHalfMhz, -35);   // CRC: канал шумит
    restartRx();
    return;
  }

  float pktRssi = radio.getRSSI();
  float pktSnr  = radio.getSNR();
  uint8_t hdr   = raw[0];
  uint8_t kind  = hdr & PKT_KIND_MASK;
  bool retuned  = false;

  // 1. Пакет привязки BIND (принимается в rxBindMode или при поиске без захвата)
  if (kind == PKT_KIND_BIND && len == sizeof(BindPacket)) {
    if (rxSyncLocked && !rxBindMode) {
      resumeRx();
      return;
    }
    BindPacket pkt;
    memcpy(&pkt, raw, sizeof(pkt));
    if (pkt.uid != bindUid) {
      rxUidErrors++;
      rxLogReject(kind, len, pkt.uid, pkt.session, pkt.pktCtr, pktRssi);
      resumeRx();
      return;
    }
    if (!verifyPacketTag(raw, BIND_ENC_OFF, BIND_ENC_LEN, BIND_MIC_LEN,
                         pkt.session, pkt.pktCtr, CRYPTO_DOMAIN_DL)) {
      rxMicErrors++;
      rxLogReject(kind, len, pkt.uid, pkt.session, pkt.pktCtr, pktRssi);
      resumeRx();
      return;
    }
    if (!acceptRxCounter(pkt.session, pkt.pktCtr, true)) {
      rxReplayRejects++;
      resumeRx();
      return;
    }
    decryptPacketBody((uint8_t*)&pkt, BIND_ENC_OFF, BIND_ENC_LEN,
                      pkt.session, pkt.pktCtr, CRYPTO_DOMAIN_DL);
    cryptoSessionId = pkt.session;   // эпоха PRF и телеметрии — сессия TX
    hsOffset     = rxHsFromTxStamp(pkt.txMs, now, len);
    hopTimeValid = true;

    RfProfile newProf = (pkt.rfProfile == (uint8_t)PROF_LR) ? PROF_LR : PROF_FAST;
    uint16_t  newFreq = constrain(pkt.freqHalfMhz, MIN_FREQ_HALF_MHZ, MAX_FREQ_HALF_MHZ);
    if (newFreq != workFreqHalfMhz) prevWorkFreqHalfMhz = workFreqHalfMhz;
    workFreqHalfMhz = newFreq;
    workRfProfile   = newProf;
    saveSettingsToNvs();
    tuneRadio(workRfProfile, workFreqHalfMhz);

    rxBindMode     = false;
    rxSyncLocked   = false;
    lastRxPacketMs = now;
    lastRescanMs   = now;
    rxRescanStep   = 1;   // рабочая конфигурация уже выставлена
    lastRssi       = pktRssi;
    lastSnr        = pktSnr;
    // Новая сессия после BIND — оба узла начинают с полной сетки каналов
    for (uint8_t i = 0; i < HOP_MAX_CHANNELS; i++) afhScore[i] = 100;
    afhActiveMask   = 0xFFFF;
    afhActiveGen    = 1;
    afhSchedGen     = 0;
    afhProposalMask = 0xFFFF;
    telemPending    = false;
    telemFlags      = 0;
    digitalWrite(PIN_LED, LOW);
    Serial.printf("[RX BIND] Привязка успешна! Freq:%.1fM Prof:%s\n",
                  workFreqHalfMhz * 0.5f, profileName(workRfProfile));
    restartRx();
    return;
  }

  // 2. Служебный пакет CTRL
  if (kind == PKT_KIND_CTRL && len == sizeof(CtrlPacket)) {
    CtrlPacket pkt;
    memcpy(&pkt, raw, sizeof(pkt));
    if (pkt.uid != bindUid) {
      rxUidErrors++;
      rxLogReject(kind, len, pkt.uid, pkt.session, pkt.pktCtr, pktRssi);
      resumeRx();
      return;
    }
    if (!verifyPacketTag(raw, CTRL_ENC_OFF, CTRL_ENC_LEN, CTRL_MIC_LEN,
                         pkt.session, pkt.pktCtr, CRYPTO_DOMAIN_DL)) {
      rxMicErrors++;
      rxLogReject(kind, len, pkt.uid, pkt.session, pkt.pktCtr, pktRssi);
      if (rxSyncLocked) afhRateHalf(currentFreqHalfMhz, -35);   // ошибка подписи: резко снижаем канал
      telemFlags |= THREAT_SPOOF;
      resumeRx();
      return;
    }
    if (!acceptRxCounter(pkt.session, pkt.pktCtr, false)) {
      rxReplayRejects++;
      resumeRx();
      return;
    }
    decryptPacketBody((uint8_t*)&pkt, CTRL_ENC_OFF, CTRL_ENC_LEN,
                      pkt.session, pkt.pktCtr, CRYPTO_DOMAIN_DL);
    cryptoSessionId = pkt.session;   // эпоха PRF и телеметрии — сессия TX

    // Эхо маски AFH от TX: применяем на том же абсолютном номере хопа, что и TX
    if (pkt.pendMaskGen != 0 && pkt.pendMaskGen != afhActiveGen) {
      const int16_t remaining = (int16_t)(pkt.pendApplyHop -
                                  (uint16_t)(((uint32_t)now + (uint32_t)hsOffset) / HOP_PERIOD_MS));
      if (remaining > 0 && remaining <= 100) {
        afhSchedMask = pkt.pendMask ? pkt.pendMask : 0xFFFF;
        afhSchedGen  = pkt.pendMaskGen;
        afhSchedHop  = pkt.pendApplyHop;
      }
    } else if (pkt.pendMaskGen == 0) {
      afhSchedGen = 0;
    }

    rxReportedPwrIdx = (pkt.txPowerIdx < NUM_POWER_LEVELS) ? pkt.txPowerIdx : (NUM_POWER_LEVELS - 1);
    memcpy(rcChannelsPacked, pkt.rcPayload, 22);
    sendCrsfRcChannelsToFc(rcChannelsPacked);

    // Метка времени TX: смещение часов для синхронных прыжков FHSS
    hsOffset     = rxHsFromTxStamp(pkt.txMs, now, len);
    hopTimeValid = true;

    RfProfile newProf = (pkt.rfProfile == (uint8_t)PROF_LR) ? PROF_LR : PROF_FAST;
    uint16_t  newFreq = constrain(pkt.freqHalfMhz, MIN_FREQ_HALF_MHZ, MAX_FREQ_HALF_MHZ);
    uint8_t   newWidth = constrain(pkt.fhssWidthMhz, HOP_MIN_WIDTH_MHZ,
                                   FREQ_BANDS[freqBandIndex(newFreq)].maxHopWidthMhz);

    // Обновление рабочей конфигурации (NVS)
    if (newProf != workRfProfile || newFreq != workFreqHalfMhz || newWidth != fhssWidthMhz) {
      if (newFreq != workFreqHalfMhz) prevWorkFreqHalfMhz = workFreqHalfMhz;
      workRfProfile   = newProf;
      workFreqHalfMhz = newFreq;
      fhssWidthMhz    = newWidth;
      saveSettingsToNvs();
      Serial.printf("[RX CFG] Новая конфигурация: %.1f МГц, %s, FHSS %u МГц\n",
                    workFreqHalfMhz * 0.5f, profileName(workRfProfile), fhssWidthMhz);
    }
    // Синхронизация фактического состояния чипа (в т.ч. после захвата во время поиска)
    if (newProf != currentRfProfile || newFreq != currentFreqHalfMhz) {
      tuneRadio(newProf, newFreq);
      retuned = true;
    }
  }
  // 3. Быстрый пакет FastRC
  else if (kind == PKT_KIND_FAST_RC && len == sizeof(FastRcPacket)) {
    FastRcPacket pkt;
    memcpy(&pkt, raw, sizeof(pkt));
    if (pkt.uid != bindUid) {
      rxUidErrors++;
      rxLogReject(kind, len, pkt.uid, pkt.session, pkt.pktCtr, pktRssi);
      resumeRx();
      return;
    }
    if (!verifyPacketTag(raw, FAST_ENC_OFF, FAST_ENC_LEN, FAST_MIC_LEN,
                         pkt.session, pkt.pktCtr, CRYPTO_DOMAIN_DL)) {
      rxMicErrors++;
      rxLogReject(kind, len, pkt.uid, pkt.session, pkt.pktCtr, pktRssi);
      if (rxSyncLocked) afhRateHalf(currentFreqHalfMhz, -35);
      telemFlags |= THREAT_SPOOF;
      resumeRx();
      return;
    }
    if (!acceptRxCounter(pkt.session, pkt.pktCtr, false)) {
      rxReplayRejects++;
      resumeRx();
      return;
    }
    decryptPacketBody((uint8_t*)&pkt, FAST_ENC_OFF, FAST_ENC_LEN,
                      pkt.session, pkt.pktCtr, CRYPTO_DOMAIN_DL);
    cryptoSessionId = pkt.session;   // эпоха PRF и телеметрии — сессия TX
    memcpy(rcChannelsPacked, pkt.rcPayload, 22);
    sendCrsfRcChannelsToFc(rcChannelsPacked);
    hsOffset     = rxHsFromTxStamp(pkt.txMs, now, len);
    hopTimeValid = true;
  } else {
    rxUidErrors++;
    rxLogReject(kind, len, 0, 0, 0, pktRssi);
    resumeRx();
    return;
  }

  // Валидный пакет принят: обновляем рейтинг канала сетки и счётчик телеметрии
  rxBindMode     = false;
  rxSyncLocked   = true;
  windowReceived++;
  lastRxPacketMs = now;
  lastRssi       = pktRssi;
  lastSnr        = pktSnr;
  packetsThisHop++;
  rxPrevHopHalf  = currentFreqHalfMhz;
  pktSinceTelem++;
  if (pktSinceTelem >= TELEM_EVERY_PKTS) telemPending = true;
  if (pktSnr < AFH_LOW_SNR_DB) {
    telemFlags |= THREAT_LOW_SNR;
    afhRateHalf(currentFreqHalfMhz, -12);
  } else {
    afhRateHalf(currentFreqHalfMhz, 12);
  }
  digitalWrite(PIN_LED, HIGH);
  if (retuned) restartRx(); else resumeRx();
}

void updateRxRadioLoop() {
  unsigned long now = millis();

  // Резервный опрос статуса IRQ по SPI: принимает пакеты, даже если линия DIO9 не подключена
  // к GPIO8. При штатной работе прерывание выставляет irqFlag раньше опроса.
  static unsigned long lastIrqPollMs = 0;
  if (!irqFlag && (now - lastIrqPollMs >= 2UL)) {
    lastIrqPollMs = now;
    if (radio.getIrqFlags() & RADIOLIB_LR2021_IRQ_RX_DONE) irqFlag = true;
  }

  // Страховка: зависание в режиме передачи телеметрии дольше 100 мс
  if (rxTelemInFlight && (now - rxTelemStartMs >= 100UL)) {
    radio.standby();
    rxTelemInFlight = false;
    restartRx();
  }

  if (irqFlag) {
    irqFlag = false;
    if (rxTelemInFlight) {
      // Завершили передачу телеметрии: возвращаемся в приём
      radio.finishTransmit();
      rxTelemInFlight = false;
      restartRx();
    } else {
      const uint32_t t0 = micros();
      handleRxPacketIrq();
      const uint32_t dt = (uint32_t)(micros() - t0);
      if (dt > rxProcMaxUs) rxProcMaxUs = dt;
    }
  }

  if (rxBindMode) {
    if (now - lastBindLedMs >= 120UL) {
      lastBindLedMs = now;
      digitalWrite(PIN_LED, !digitalRead(PIN_LED));
    }
    // В режиме привязки прослушиваем канал LF и, если полоса 2.4G включена, HF
    if (now - lastRescanMs >= RX_RESCAN_MS) {
      lastRescanMs = now;
      uint16_t nextBind = BIND_FREQ_LF_HALF_MHZ;
      if (FREQ_BANDS[NUM_FREQ_BANDS - 1].enabled && currentFreqHalfMhz == BIND_FREQ_LF_HALF_MHZ) {
        nextBind = BIND_FREQ_HF_HALF_MHZ;
      }
      tuneRadio(PROF_FAST, nextBind);
      restartRx();
    }
    return;
  }

  // Smart-FHSS: следуем расписанию TX, пока держим синхронизацию (или свежая метка времени после BIND)
  HopGrid grid = buildHopGrid(workFreqHalfMhz, fhssWidthMhz);
  const bool hopTrack = hopTimeValid &&
                        (rxSyncLocked || (now - lastRxPacketMs < 2000UL));
  if (hopTrack) {
    const uint32_t txNowMs = (uint32_t)now + (uint32_t)hsOffset;
    const uint32_t hopSeq  = txNowMs / HOP_PERIOD_MS;

    if (hopSeq != rxLastHopSeq) {
      // Пропуск пакетов на прошедшем хопе — штраф его каналу
      if (rxLastHopSeq != 0xFFFFFFFFu && rxSyncLocked && packetsThisHop == 0) {
        afhRateHalf(rxPrevHopHalf, -18);
      }
      // Маска из эха TX применяется на абсолютном номере хопа
      if (afhSchedGen != 0 && (uint16_t)hopSeq == afhSchedHop) {
        afhActiveMask = afhSchedMask ? afhSchedMask : 0xFFFF;
        afhActiveGen  = afhSchedGen;
        afhSchedGen   = 0;
        Serial.printf("[RX AFH] Маска применена: 0x%04X (gen %u)\n", afhActiveMask, afhActiveGen);
      }
      // Смена центра/ширины сетки — рейтинги начинаются заново
      if (grid.n != rxGridN || workFreqHalfMhz != rxGridCenter || fhssWidthMhz != rxGridWidth) {
        rxGridN = grid.n; rxGridCenter = workFreqHalfMhz; rxGridWidth = fhssWidthMhz;
        for (uint8_t i = 0; i < HOP_MAX_CHANNELS; i++) afhScore[i] = 100;
        afhRecomputeProposal();
      }
      rxLastHopSeq   = hopSeq;
      packetsThisHop = 0;
    }

    const uint16_t hopHalf = selectHopHalf(hopSeq, workFreqHalfMhz, fhssWidthMhz, afhActiveMask);
    // Опережающая перестройка: за HOP_RETUNE_LEAD_MS до границы хопа RX уже занимает
    // канал следующего хопа, поэтому пакеты его начала не теряются на перестройке
    const uint32_t phaseMs = txNowMs % HOP_PERIOD_MS;
    if (phaseMs + HOP_RETUNE_LEAD_MS >= HOP_PERIOD_MS) {
      const uint16_t nextHalf = selectHopHalf(hopSeq + 1, workFreqHalfMhz, fhssWidthMhz, afhActiveMask);
      if (nextHalf != currentFreqHalfMhz && nextHalf != hopHalf) {
        radio.standby();
        currentFreqHalfMhz = 0;
        setRadioFreqHalfMhz(nextHalf);
        restartRx();
      }
    } else if (hopHalf != currentFreqHalfMhz) {
      radio.standby();
      currentFreqHalfMhz = 0;
      setRadioFreqHalfMhz(hopHalf);
      restartRx();
    }

    // Реабилитация заблокированных каналов: +2 раз в AFH_REHAB_MS
    if (now - lastRehabMs >= AFH_REHAB_MS) {
      lastRehabMs = now;
      bool changed = false;
      for (uint8_t i = 0; i < HOP_MAX_CHANNELS; i++) {
        if (afhScore[i] < 100) {
          afhScore[i] = (uint8_t)((afhScore[i] + 2 > 100) ? 100 : afhScore[i] + 2);
          changed = true;
        }
      }
      if (changed) afhRecomputeProposal();
    }

    // Обратный TDD-слот: телеметрия на TX (раз в 8 пакетов или при смене маски)
    const uint32_t phase = txNowMs % HOP_PERIOD_MS;
    if ((hopSeq & 1u) == 0 &&
        phase >= REV_SEND_OFFSET_MS && phase < REV_SEND_OFFSET_MS + REV_SEND_WINDOW_MS &&
        telemPending && !rxTelemInFlight) {
      sendTelemNow(hopSeq);
      return;
    }
  } else {
    rxLastHopSeq = 0xFFFFFFFFu;
  }

  if (rxSyncLocked) {
    if (now - lastRxPacketMs >= RX_LOST_SYNC_MS) {
      rxSyncLocked = false;
      currentLq    = 0;
      lastRescanMs = now;
      rxRescanStep = 1;   // чип и так на рабочей конфигурации — начинаем со следующего варианта
      digitalWrite(PIN_LED, LOW);
      Serial.println("[RX] Связь потеряна, поиск...");
    }
  } else if (!hopTrack && now - lastRescanMs >= RX_RESCAN_MS) {
    // Цикл поиска: рабочий профиль / другой профиль на рабочей частоте, канал BIND,
    // затем (если известна) предыдущая рабочая частота в обоих профилях и все каналы
    // сетки Smart-FHSS (PRF непредсказуем — после перезагрузки TX нужен перебор).
    // Шаг HF-канала BIND включается только при включённой полосе 2.4G.
    lastRescanMs = now;
    const bool      hasPrev = (prevWorkFreqHalfMhz != 0) && (prevWorkFreqHalfMhz != workFreqHalfMhz);
    const RfProfile other   = (workRfProfile == PROF_LR) ? PROF_FAST : PROF_LR;
    RfProfile profs[6 + HOP_MAX_CHANNELS];
    uint16_t  freqs[6 + HOP_MAX_CHANNELS];
    uint8_t   n = 0;
    profs[n] = workRfProfile; freqs[n++] = workFreqHalfMhz;
    profs[n] = other;         freqs[n++] = workFreqHalfMhz;
    profs[n] = PROF_FAST;     freqs[n++] = BIND_FREQ_LF_HALF_MHZ;
    if (FREQ_BANDS[NUM_FREQ_BANDS - 1].enabled) {
      profs[n] = PROF_FAST;   freqs[n++] = BIND_FREQ_HF_HALF_MHZ;
    }
    if (hasPrev) {
      profs[n] = workRfProfile; freqs[n++] = prevWorkFreqHalfMhz;
      profs[n] = other;         freqs[n++] = prevWorkFreqHalfMhz;
    }
    HopGrid g = buildHopGrid(workFreqHalfMhz, fhssWidthMhz);
    for (uint8_t i = 0; i < g.n; i++) {
      bool dup = (g.half[i] == workFreqHalfMhz) || (g.half[i] == prevWorkFreqHalfMhz);
      for (uint8_t k = 0; k < n && !dup; k++) if (freqs[k] == g.half[i]) dup = true;
      if (!dup) { profs[n] = workRfProfile; freqs[n++] = g.half[i]; }
    }
    const uint8_t s = rxRescanStep % n;
    tuneRadio(profs[s], freqs[s]);
    rxRescanStep = (uint8_t)((s + 1) % n);
    restartRx();
  }
}
#endif // !IS_TX_NODE

// ==================== КНОПКА BOOT (GPIO 0) И НЕБЛОКИРУЮЩИЙ USB SERIAL ====================
void handleSerialCommand(const char* cmd) {
  if (strcasecmp(cmd, "bind") == 0) {
#if IS_TX_NODE
    startTxBindMode();
#else
    setRxBindMode(!rxBindMode);
#endif
  } else if (strcasecmp(cmd, "reset") == 0) {
    nvsPrefs.clear();
    ESP.restart();
  }
#if IS_TX_NODE
  else if ((cmd[0] == 'p' || cmd[0] == 'P') && cmd[1] == ' ') {
    queueTxChipPowerDbm((int8_t)atoi(cmd + 2));
  } else if ((cmd[0] == 'f' || cmd[0] == 'F') && cmd[1] == ' ') {
    float fMhz = atof(cmd + 2);
    uint16_t newHalf = (uint16_t)constrain((int)lroundf(fMhz * 2.0f), MIN_FREQ_HALF_MHZ, MAX_FREQ_HALF_MHZ);
    // Частоты отключённых полос не используются: прижимаем к ближайшей включённой
    const FreqBand& fband = FREQ_BANDS[freqBandIndex(newHalf)];
    newHalf = constrain(newHalf, fband.minHalfMhz, fband.maxHalfMhz);
    pendingFreqHalfMhz = newHalf;
    pendingProfile     = pendingConfigCmd ? pendingProfile : workRfProfile;
    pendingHopWidthMhz = pendingConfigCmd ? pendingHopWidthMhz : fhssWidthMhz;
    pendingConfigCmd   = true;
    cmdSyncRepeats     = CMD_SYNC_REPEATS;
    Serial.printf("[TX FREQ] Запланирован переход на %.1f МГц\n", newHalf * 0.5f);
  } else if (strncasecmp(cmd, "inv ", 4) == 0) {
    bool inv = (atoi(cmd + 4) != 0);
    setTxCrsfInvert(inv);
    Serial.printf("[TX CRSF] Инверсия линии: %d\n", inv ? 1 : 0);
  }
#endif
#if !IS_TX_NODE
  else if (strncasecmp(cmd, "osd ", 4) == 0) {
    osdEnabled = (atoi(cmd + 4) != 0);
    nvsPrefs.putUChar("osdEn", osdEnabled ? 1 : 0);
    if (!osdEnabled && osdIsReady()) {
      osdClearAll();
      osdRefreshAll();
    }
    Serial.printf("[RX OSD] SPI OSD: %s\n", osdEnabled ? "включён" : "выключен");
  }
#endif
}

void pollButtonAndSerial() {
  unsigned long now = millis();
  bool rawBtn = (digitalRead(PIN_BTN) == LOW);
  if (rawBtn != btnLastRaw) {
    btnLastRaw = rawBtn;
    btnDebounceMs = now;
  }
  if (now - btnDebounceMs >= BTN_DEBOUNCE_MS) {
    if (rawBtn && !btnPressed) {
      btnPressed = true;
      btnLongHandled = false;
      btnPressStartMs = now;
    } else if (rawBtn && btnPressed && !btnLongHandled) {
      if (now - btnPressStartMs >= BTN_RESET_HOLD_MS) {
        btnLongHandled = true;
        Serial.println("[SYSTEM] Сброс NVS до заводских настроек (Factory Reset)...");
        nvsPrefs.clear();
        delay(200);
        ESP.restart();
      }
    } else if (!rawBtn && btnPressed) {
      btnPressed = false;
      if (!btnLongHandled) {
#if IS_TX_NODE
        if (txBindMode) stopTxBindMode(); else startTxBindMode();
#else
        setRxBindMode(!rxBindMode);
#endif
      }
    }
  }

  static char cmdBuf[32];
  static uint8_t cmdPos = 0;
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n') {
      if (cmdPos > 0) {
        cmdBuf[cmdPos] = '\0';
        handleSerialCommand(cmdBuf);
        cmdPos = 0;
      }
    } else if (cmdPos < sizeof(cmdBuf) - 1) {
      cmdBuf[cmdPos++] = c;
    }
  }
}

// ==================== SETUP & LOOP ====================
void setup() {
  Serial.begin(115200);
  delay(200);

  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LOW);
  pinMode(PIN_BTN, INPUT_PULLUP);
  pinMode(PIN_LR_NSS, OUTPUT);
  digitalWrite(PIN_LR_NSS, HIGH);
#if IS_TX_NODE
  pinMode(PIN_FAN, OUTPUT);
  digitalWrite(PIN_FAN, LOW);
#endif

  radioSPI.begin(PIN_SPI_SCK, PIN_SPI_MISO, PIN_SPI_MOSI);
  nvsPrefs.begin("lr2021s3", false);
  loadSettingsFromNvs();
  computeBindUid();
  deriveCryptoKey();
  cryptoSessionId = esp_random();
  if (cryptoSessionId == 0) cryptoSessionId = 0x4C523230UL;   // ID сессии TX для nonce CCM
  deriveHopPrfKey();                                          // ключ Smart-FHSS PRF
#if !IS_TX_NODE
  for (uint8_t i = 0; i < HOP_MAX_CHANNELS; i++) afhScore[i] = 100;
  lastRehabMs = millis();
  osdInit();
#else
  lastTelemMs = millis();
#endif
  currentRfProfile = workRfProfile;

  // CRSF-порт поднимается всегда — Lua-меню / связь с FC работают даже при сбое радио
#if IS_TX_NODE
  cmdSyncRepeats = CMD_SYNC_REPEATS;
  initTxSportUart();
#else
  crsfSerial.begin(CRSF_BAUD_RX_FC, SERIAL_8N1, PIN_UART_RX, PIN_UART_TX);
#endif

  initHardwareWatchdog();

  // Настройки железа LR2021 задаются строго ДО вызова radio.begin(cfg).
  // Оба узла используют NiceRF LoRa2021F33-2G4: TCXO 1.8 В и внешний PA/LNA (RF-ключ DIO5/DIO6).
  radio.irqDioNum = 9; // PIN_LR_IRQ подключён к DIO9 модуля LR2021
  radio.tcxoVoltage = RadioLibTCXOVoltage_t::Voltage1V8;
  radio.setRfSwitchTable(rfswitch_dio_pins, rfswitch_table);

  // NVS может хранить мощность, выбранную на другой полосе (например +18 dBm при 2.4 ГГц):
  // до radio.begin() приводим её к лимитам текущей полосы, иначе begin вернёт INVALID_OUTPUT_POWER
  const bool bootHf = isHfFreqHalfMhz(workFreqHalfMhz);
  currentChipDbm = constrain(currentChipDbm, bootHf ? (int8_t)-19 : TX_MIN_CHIP_DBM,
                                             bootHf ? (int8_t)12  : TX_MAX_CHIP_DBM);

  ConfigLoRa_t cfg;
  cfg.frequency       = halfMhzToHz(workFreqHalfMhz);
  cfg.bandwidth       = profileBandwidthHz(workRfProfile);
  cfg.spreadingFactor = profileSpreadingFactor(workRfProfile);
  cfg.codingRate      = 5;
  cfg.syncWord        = RADIOLIB_LR2021_LORA_SYNC_WORD_PRIVATE;
  cfg.power           = currentChipDbm;
  cfg.preambleLength  = 8;

  int state = radio.begin(cfg);
  if (state != RADIOLIB_ERR_NONE) {
    Serial.printf("[RADIO] Ошибка инициализации LR2021: код %d\n", state);
  } else {
    radioOk            = true;
    currentFreqHalfMhz = workFreqHalfMhz;
    currentRfProfile   = workRfProfile;

    // DIO7 = «2.4G VCC PAEN» — питание внешних PA/LNA модуля (референсный код NiceRF demo V1.1).
    // Без него 2.4 ГГц работает на утечке: RSSI около -105..-110 независимо от мощности.
    int stPaEn = radio.setDioFunctionRaw(7, RADIOLIB_LR2021_DIO_FUNCTION_GPIO_OUTPUT_HIGH,
                                         RADIOLIB_LR2021_DIO_SLEEP_PULL_UP);
    if (stPaEn != RADIOLIB_ERR_NONE) {
      Serial.printf("[RADIO] Ошибка DIO7 (2.4G PAEN): код %d\n", stPaEn);
    }

    int stCrc = radio.setCRC(2);
    if (stCrc != RADIOLIB_ERR_NONE) {
      Serial.printf("[RADIO] Ошибка setCRC: код %d\n", stCrc);
    }
#if IS_TX_NODE
    int8_t bootDbm = clampChipPowerForBand(currentChipDbm);
    int stPwr = radio.setOutputPower(bootDbm);
    if (stPwr != RADIOLIB_ERR_NONE) {
      Serial.printf("[RADIO] Ошибка setOutputPower(%d dBm): код %d\n", bootDbm, stPwr);
    }
    digitalWrite(PIN_FAN, (currentPowerIdx >= 3) ? HIGH : LOW);
    attachRadioIrq();
#else
    attachRadioIrq();
    restartRx();
#endif

    Serial.printf("[RADIO] ToA CtrlPacket (%u байт, %s): %lu мкс, слот %lu мс\n",
                  (unsigned)sizeof(CtrlPacket), profileName(currentRfProfile),
                  (unsigned long)radio.getTimeOnAir(sizeof(CtrlPacket)),
                  (unsigned long)getSlotIntervalMs());
  }

  Serial.printf("[BOOT] %s ESP32-S3 готов (KB v%s) | UID:0x%08lX | Sess:0x%08lX | Freq:%.1fM | Prof:%s | Radio:%s | AES:%s\n",
                IS_TX_NODE ? "TX" : "RX", FW_VERSION_STR,
                (unsigned long)bindUid, (unsigned long)cryptoSessionId,
                workFreqHalfMhz * 0.5f, profileName(workRfProfile), radioOk ? "OK" : "FAIL",
                aesReady ? "OK" : "FAIL");
}

#if IS_TX_NODE
// Заголовок и строка Bind в Lua-меню обновляются без переоткрытия: при смене режима
// привязки TX сам отправляет DEVICE_INFO и параметр 6, повторяя DEVICE_INFO несколько раз
// (кадр может разминуться с запросом скрипта), а во время BIND — раз в секунду.
void pollTxDeviceInfoUpdates(unsigned long now) {
  if (!devInfoFirstDone || txBindMode != devInfoBindAnnounced) {
    devInfoFirstDone     = true;
    devInfoBindAnnounced = txBindMode;
    sendCrsfDeviceInfo();
    sendCrsfParamEntry(6);
    devInfoRepeats = 4;
    lastDevInfoMs  = now;
    return;
  }
  if (txBindMode) {
    if (now - lastDevInfoMs >= 1000UL) {
      lastDevInfoMs = now;
      sendCrsfDeviceInfo();
    }
  } else if (devInfoRepeats > 0 && now - lastDevInfoMs >= 300UL) {
    devInfoRepeats--;
    lastDevInfoMs = now;
    sendCrsfDeviceInfo();
    if (devInfoRepeats == 0) sendCrsfParamEntry(6);
  }
}
#endif

#if !IS_TX_NODE
// Экран SPI OSD: частота, состояние канала, предупреждения об угрозах (строка 5).
static void osdUpdateScreen(uint8_t osdFlags, uint8_t osdStatus) {
  if (!osdIsReady()) return;
  char line[31];

  snprintf(line, sizeof(line), "LR2021 RX %s",
           osdStatus == 2 ? "BIND" : (osdStatus == 1 ? "LINK" : "SCAN"));
  osdWrite(0, 0, line);
  snprintf(line, sizeof(line), "FREQ %.1f MHz", workFreqHalfMhz * 0.5f);
  osdWrite(0, 1, line);
  snprintf(line, sizeof(line), "LQ:%3u%% RSSI:%d", currentLq, (int)lastRssi);
  osdWrite(0, 2, line);
  snprintf(line, sizeof(line), "SNR:%.1f  FHSS:%uM", lastSnr, fhssWidthMhz);
  osdWrite(0, 3, line);
  snprintf(line, sizeof(line), "AFH:%04X G%u", afhActiveMask, afhActiveGen);
  osdWrite(0, 4, line);

  char threat[16];
  threat[0] = '\0';
  int n = 0;
  if (osdFlags & THREAT_JAM)     n += snprintf(threat + n, sizeof(threat) - n, "JAM ");
  if (osdFlags & THREAT_SPOOF)   n += snprintf(threat + n, sizeof(threat) - n, "SPF ");
  if (osdFlags & THREAT_LOW_SNR) n += snprintf(threat + n, sizeof(threat) - n, "LOWSNR");
  if (n == 0) {
    snprintf(line, sizeof(line),
             osdStatus == 1 ? "LINK OK" : (osdStatus == 2 ? "BIND MODE" : "NO LINK"));
  } else {
    snprintf(line, sizeof(line), "!! %s !!", threat);
  }
  osdWrite(0, 5, line);
  osdRefresh();
}
#endif

void loop() {
  feedWdt();
  pollButtonAndSerial();

  unsigned long now = millis();

#if IS_TX_NODE
  pollTxCrsfUart();
  pollTxDeviceInfoUpdates(now);
  if (radioOk) updateTxRadioLoop();

  if (now - lastStatsMs >= 1000UL) {
    lastStatsMs = now;
    Serial.printf("[TX%s] %-4s | %5.1fM | FHSS:%uM | AFH:%04X/G%u | Ctr:%lu | Pwr:%ddBm(%umW) | TX_OK:%lu TO:%lu | RC:%lu LUA:%lu Raw:%lu CrcE:%lu Inv:%d%s\n",
                  txBindMode ? " BIND" : "", profileName(currentRfProfile), currentFreqHalfMhz * 0.5f,
                  fhssWidthMhz, txActiveMask, txActiveGen,
                  (unsigned long)txPktCtr,
                  clampChipPowerForBand(currentChipDbm), TX_POWER_MW_TABLE[currentPowerIdx],
                  (unsigned long)txOkCount, (unsigned long)txTimeoutCnt,
                  (unsigned long)txCrsfRcCnt, (unsigned long)txLuaReqCnt,
                  (unsigned long)txCrsfRawCnt, (unsigned long)txCrsfCrcErrCnt,
                  s_crsfInvert ? 1 : 0,
                  radioOk ? "" : " | RADIO FAIL");
  }
#else
  if (radioOk) updateRxRadioLoop();

  if (now - lastLinkStatMs >= 100UL) {
    lastLinkStatMs = now;
    sendCrsfLinkStatsToFc();
  }

  // Ленивый повтор: если чип OSD не ответил при старте (питание ещё не подано,
  // видеокамера инициализируется), osdInit() повторяется раз в 5 секунд
  if (osdEnabled && !osdIsReady() && now - lastOsdInitRetryMs >= 5000UL) {
    lastOsdInitRetryMs = now;
    if (osdInit()) Serial.println("[RX OSD] SPI OSD: инициализация выполнена при повторе");
  }

  // SPI OSD: перерисовка экрана с частотой и флагами угроз (периодически и
  // немедленно при смене флагов). JAM дополнительно детектируется по провалу LQ
  // в синхронизации дольше 2 с; LOW_SNR — по SNR и по RSSI ниже -110 дБм.
  if (osdEnabled && osdIsReady()) {
    uint8_t osdFlags = telemFlags;
    if (rxSyncLocked && currentLq == 0) {
      if (lqZeroSinceMs == 0)                            lqZeroSinceMs = now;
      else if (now - lqZeroSinceMs >= 2000UL)            osdFlags |= THREAT_JAM;
    } else {
      lqZeroSinceMs = 0;
    }
    if (rxSyncLocked && lastRssi < -110.0f) osdFlags |= THREAT_LOW_SNR;
    const uint8_t osdStatus = rxBindMode ? 2 : (rxSyncLocked ? 1 : 0);
    if (now - lastOsdFrameMs >= OSD_FRAME_PERIOD_MS || osdFlags != osdLastFlags) {
      lastOsdFrameMs = now;
      osdLastFlags   = osdFlags;
      osdSyncVideoMode();
      osdUpdateScreen(osdFlags, osdStatus);
    }
  }

  if (now - lastStatsMs >= 1000UL) {
    lastStatsMs = now;
    // TX передаёт не каждый слот: на чётных хопах он заглушён обратным TDD-окном
    // [195, 240) мс. За 500 мс он передаёт 445 мс (250 мс нечётного хопа + 195 мс
    // чётного), поэтому знаменатель LQ учитывает это окно — иначе LQ физически
    // не может достигать 100% даже при идеальном радио.
    uint32_t expectedPerSec = (1000UL * 445UL) / (500UL * getSlotIntervalMs());
    if (rxSyncLocked && expectedPerSec > 0) {
      uint32_t lq = (windowReceived * 100UL) / expectedPerSec;
      currentLq = (lq > 100UL) ? 100 : (uint8_t)lq;
    } else if (!rxSyncLocked) {
      currentLq = 0;
    }
    windowReceived = 0;

    float instRssi = radioOk ? readInstantRssiDbm() : -127.0f;
    uint32_t irqRaw = radioOk ? radio.getIrqFlags() : 0;
    Serial.printf("[RX%s] %-4s | %5.1fM | FHSS:%uM | AFH:%04X/G%u | LQ:%u%% | RSSI:%d | Inst:%d | SNR:%.1f | IRQ:%lu CRC:%lu UID:%lu MIC:%lu Rep:%lu | Gp:%u/%u mx%u | Proc:%uus Rst:%uus | OSD:%02X%s | Pin:%d Fl:%08lX St:%d E:%lu%s\n",
                  rxBindMode ? " BIND" : "", profileName(currentRfProfile), currentFreqHalfMhz * 0.5f,
                  fhssWidthMhz, afhActiveMask, afhActiveGen,
                  currentLq, (int)lastRssi, (int)instRssi, lastSnr,
                  (unsigned long)rxIrqCount, (unsigned long)rxCrcErrors,
                  (unsigned long)rxUidErrors, (unsigned long)rxMicErrors,
                  (unsigned long)rxReplayRejects,
                  (unsigned)rxPktGaps, (unsigned)rxGapEvents, (unsigned)rxGapMax,
                  (unsigned)rxProcMaxUs, (unsigned)rxRestartMaxUs, osdLastFlags,
                  osdEnabled ? "" : " OSD-OFF",
                  digitalRead(PIN_LR_IRQ), (unsigned long)irqRaw,
                  (int)rxLastStartCode, (unsigned long)rxStartErrCnt,
                  radioOk ? "" : " | RADIO FAIL");
    rxPktGaps      = 0;
    rxGapEvents    = 0;
    rxGapMax       = 0;
    rxProcMaxUs    = 0;
    rxRestartMaxUs = 0;
  }
#endif
}
