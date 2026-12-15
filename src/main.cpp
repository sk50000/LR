// main.cpp — Основной модуль TX/RX CRSF <-> Semtech LR2021 (ESP32-S3, Smart-FHSS, Auto-Retune, Auto-LR, OSD1/OSD2)
// Ревизия 24 (совместно с config.h v1.3, crsf_lua.h, osd_max7456.h v3 и rf_engine.h)

#include "config.h"
#include "crsf_lua.h"
#include "osd_max7456.h"
#include "rf_engine.h"

// 15 мс: RX успевает сделать переход хопа (standby+setFrequency+restartRx ~6-10 мс)
// до первого пакета TX — иначе теряется первый слот каждого хопа (Gp 1-4/сек -> LQ 96%)
static constexpr uint32_t HOP_START_GUARD_MS = 15UL;
static constexpr uint32_t HOP_END_GUARD_MS   = 3UL;
// Жёсткий бюджет зонда спектра: окно [221,239) мс, хоп кончается на 250 мс —
// если зонд затянется, RX пропадёт на первом слоте следующего хопа (потери ~2 пакет/с)
static constexpr uint32_t SPEC_PROBE_BUDGET_US = 10000UL;

SPIClass radioSPI(FSPI);
LR2021Node radio = new Module(PIN_LR_NSS, PIN_LR_IRQ, PIN_LR_RST, PIN_LR_BUSY, radioSPI);
Preferences nvsPrefs;

#if !IS_TX_NODE
HardwareSerial crsfSerial(1);
#endif

bool     wdtInitialized    = false;
bool     radioOk           = false;
char     bindPhrase[BIND_PHRASE_LEN] = BIND_PHRASE;   // RUNTIME-фраза (NVS "bphr")
uint32_t bindUid           = 0;
uint32_t cryptoSessionId   = 1;
uint32_t txPktCtr          = 0;

RfProfile currentRfProfile    = PROF_FAST;
RfProfile workRfProfile       = PROF_FAST;
uint16_t  currentFreqHalfMhz  = DEFAULT_FREQ_HALF_MHZ;
uint16_t  workFreqHalfMhz     = DEFAULT_FREQ_HALF_MHZ;
uint16_t  prevWorkFreqHalfMhz = 0;

uint8_t  currentPowerIdx      = DEFAULT_POWER_IDX;
int8_t   currentChipDbm       = TX_POWER_CHIP_DBM[DEFAULT_POWER_IDX];
bool     pendingPowerUpdate   = false;
uint8_t  rxReportedPwrIdx     = DEFAULT_POWER_IDX;

uint8_t  fhssWidthMhz         = DEFAULT_HOP_WIDTH_MHZ;
uint8_t  pendingHopWidthMhz   = DEFAULT_HOP_WIDTH_MHZ;
uint8_t  syncFreqCnt          = DEFAULT_SYNC_FREQ_CNT;
uint8_t  pendingSyncFreqCnt   = DEFAULT_SYNC_FREQ_CNT;
bool     specScanEnabled      = true;
uint8_t  specStepIdx          = SPEC_STEP_DEFAULT_IDX;   // шаг спектра: 0=0.25 .. 4=4 МГц
bool     autoRetuneEnabled    = false;
uint8_t  autoLrMode           = AUTO_LR_OFF;
bool     autoLrEngaged        = false;
bool     bandAutoEnabled      = true;    // авто-миграция FHSS в чистую полосу (Lua «Band Auto»)
uint8_t  jamThrIdx            = JAM_THR_DEFAULT_IDX;  // критерий зашумления (Lua «Jam Thr»)
uint8_t  osdModeCfg           = OSD_MODE_1;
uint8_t  osdSwitchIdx         = 0;
uint8_t  profSwIdx            = 0;
int32_t  hsOffset             = 0;
bool     hopTimeValid         = false;
uint32_t flightEpoch          = 0;   // TX: esp_random() на старте; RX: из BIND-пакета

uint8_t  rcChannelsPacked[22] = {0};

uint32_t txCrsfRcCnt          = 0;
uint32_t txLuaReqCnt          = 0;
uint32_t txCrsfRawCnt         = 0;
uint32_t txCrsfCrcErrCnt      = 0;
uint32_t rxIrqCount           = 0;
uint32_t rxCrcErrors          = 0;
uint32_t rxUidErrors          = 0;
uint32_t rxMicErrors          = 0;
uint32_t rxReplayRejects      = 0;

uint32_t rxPktGaps            = 0;
uint32_t rxGapEvents          = 0;
uint32_t rxGapMax             = 0;
uint32_t rxProcMaxUs          = 0;
uint32_t rxRestartMaxUs       = 0;
uint32_t rxTransMaxUs         = 0;

uint32_t windowReceived       = 0;
uint8_t  currentLq            = 0;
float    lastRssi             = -120.0f;
float    lastSnr              = 0.0f;

bool          rxSyncLocked    = false;
bool          txBindMode      = false;
bool          rxBindMode      = false;

#if !IS_TX_NODE
bool          rxPhraseMigPending       = false;           // получена новая фраза от TX
char          rxPhraseMigPhrase[BIND_PHRASE_LEN] = {};
uint32_t      rxPhraseCommitHop        = 0;               // хоп синхронного переключения
#endif
unsigned long txBindStartMs   = 0;
unsigned long lastBindSendMs  = 0;
unsigned long lastBindLedMs   = 0;
unsigned long lastBindCastMs  = 0;   // последняя авто-трансляция BIND (восстановление связи)

bool          btnLastRaw      = false;
bool          btnPressed      = false;
bool          btnLongHandled  = false;
unsigned long btnDebounceMs   = 0;
unsigned long btnPressStartMs = 0;

volatile bool irqFlag = false;
void IRAM_ATTR onRadioIrq() { irqFlag = true; }

enum TxState : uint8_t { TX_IDLE = 0, TX_SENDING, TX_LISTEN };
TxState       txState         = TX_IDLE;
unsigned long txStartMs       = 0;
uint32_t      txOkCount       = 0;
uint32_t      txTimeoutCnt    = 0;
uint32_t      txTxStartFailCnt = 0;
uint8_t       txRawBuf[sizeof(CtrlPacket)];   // самый большой пакет — CtrlPacket (88B)

bool      pendingConfigCmd    = false;
RfProfile pendingProfile      = PROF_FAST;
uint16_t  pendingFreqHalfMhz  = DEFAULT_FREQ_HALF_MHZ;
uint8_t   cmdSyncRepeats      = 0;

unsigned long lastCtrlSendMs  = 0;
unsigned long lastTxSendMs    = 0;
unsigned long lastRxPacketMs  = 0;
unsigned long lastRescanMs    = 0;
unsigned long rxRescanDwellMs = RX_RESCAN_MS;
uint8_t       rxRescanStep    = 0;
unsigned long lastStatsMs     = 0;
unsigned long lastLinkStatMs  = 0;

#if IS_TX_NODE
bool          devInfoFirstDone     = false;
bool          devInfoBindAnnounced = false;
uint8_t       devInfoRepeats       = 0;
unsigned long lastDevInfoMs        = 0;

uint16_t      txActiveMask     = 0xFFFF;
uint8_t       txActiveGen      = 1;
bool          txPendSet        = false;
uint16_t      txPendMask       = 0xFFFF;
uint8_t       txPendGen        = 0;
uint16_t      txPendApplyHop   = 0;
uint32_t      txLastHopSeq     = 0xFFFFFFFFu;
uint32_t      txListenDoneHop  = 0xFFFFFFFFu;
uint32_t      txTelemCnt       = 0;
uint16_t      txTelemHist      = 0;
uint8_t       txTelemHistValid = 0;
uint8_t       txTelemLq        = 0;
unsigned long lastTelemMs      = 0;
unsigned long lastTelemDecayMs = 0;
unsigned long txListenStartMs  = 0;
uint32_t      txTelemAnyCnt    = 0;   // приём IRQ в окне телеметрии (пакет любой длины)
uint32_t      txTelemLenErr    = 0;   // длина != sizeof(TelemPacket)
uint32_t      txTelemMicErr    = 0;   // uid/MIC/заголовок не прошли
uint32_t      txTelemStaleCnt  = 0;   // пакет не «свежий» (сессия/счётчик)

unsigned long lastAutoRetuneMs = 0;
unsigned long lastAutoLrMs     = 0;
unsigned long txCleanSinceMs   = 0;
uint8_t       txBarrageHits    = 0;
uint16_t      txLastBestHalf   = 0;
uint8_t       txLastRecWidth   = 0;
bool          txLuaRefreshCfg  = false;
uint8_t       txLastEffOsd     = 0xFF;
uint8_t       txLastProfSwPos  = 0xFF;

#if IS_TX_NODE
bool          txPhraseMigActive   = false;                // идёт миграция BIND-фразы
bool          txPhraseMigOk       = false;                // RX подтвердил (PHRASE_OK)
char          txPhraseMig[BIND_PHRASE_LEN] = {};
uint32_t      txPhraseCommitHop   = 0;                    // абсолютный хоп переключения
unsigned long txPhraseMigStartMs  = 0;
#endif

static uint8_t calcTxTelemLq() {
  if (txTelemHistValid == 0) return 0;
  uint8_t ones = 0;
  for (uint8_t i = 0; i < txTelemHistValid; i++) {
    if ((txTelemHist >> i) & 1u) ones++;
  }
  return (uint8_t)((ones * 100u) / txTelemHistValid);
}

static void recordTxTelemResult(bool received, uint32_t missedBefore) {
  if (missedBefore > 16u) missedBefore = 16u;
  for (uint32_t i = 0; i < missedBefore; i++) {
    txTelemHist <<= 1;
    if (txTelemHistValid < 16) txTelemHistValid++;
  }
  if (received) {
    txTelemHist = (uint16_t)((txTelemHist << 1) | 1u);
    if (txTelemHistValid < 16) txTelemHistValid++;
  }
  txTelemLq = calcTxTelemLq();
}
#endif

#if !IS_TX_NODE
int16_t  rxLastStartCode          = 0;
uint32_t rxStartErrCnt            = 0;

static uint32_t rxLastSession     = 0;
static uint32_t rxLastCtr         = 0;
static bool     rxHaveSession     = false;

static uint8_t  afhScore[HOP_MAX_CHANNELS];
static uint16_t afhActiveMask     = 0xFFFF;
static uint8_t  afhActiveGen      = 1;
static uint16_t afhProposalMask   = 0xFFFF;
static uint8_t  afhProposalGen    = 1;
static uint16_t afhSchedMask      = 0;
static uint8_t  afhSchedGen       = 0;
static uint16_t afhSchedHop       = 0;
static uint8_t  pktSinceTelem     = 0;
static uint8_t  telemFlags        = 0;
static bool     telemPending      = false;
static uint32_t rxTelemCtr        = 0;
static bool     rxTelemInFlight   = false;
static unsigned long rxTelemStartMs = 0;
static uint32_t rxTelemSentCnt    = 0;
static uint32_t rxTelemFailCnt    = 0;
static int8_t   rxAppliedTelemDbm = 127;
static uint32_t rxLastHopSeq      = 0xFFFFFFFFu;
static uint16_t rxPrevHopHalf     = 0;
static uint8_t  packetsThisHop    = 0;
static unsigned long lastRehabMs  = 0;
static uint16_t rxGridCenter      = 0;
static uint8_t  rxGridWidth       = 0;
static uint8_t  rxGridN           = 0;
static uint8_t  rxAutoMode        = AUTO_MODE_BIT_SCAN;
static uint8_t  rxTelemLq         = 0;
static uint32_t specProbedHop     = 0xFFFFFFFFu;
static uint32_t rxTelemSentHop    = 0xFFFFFFFFu;
static uint32_t rxProbeMaxUs      = 0;
static uint32_t osdMaxUs          = 0;
static uint32_t osdDrawCnt        = 0;
static unsigned long lastProbeEndMs = 0;

static uint8_t       rxActiveOsdMode    = OSD_MODE_1;
static uint8_t       osdPrevDrawnMode   = 0xFF;
static unsigned long lastOsdFrameMs     = 0;
static unsigned long lastUnlinkProbeMs  = 0;
static uint8_t       osdLastFlags       = 0xFF;
static unsigned long lqZeroSinceMs      = 0;
static unsigned long lastOsdInitRetryMs = 0;
#endif

void attachRadioIrq() { radio.setIrqAction(onRadioIrq); }

void applyRfProfile(RfProfile prof) {
  int stBw = radio.setBandwidth(profileBandwidthHz(prof));
  int stSf = radio.setSpreadingFactor(profileSpreadingFactor(prof));
  int stCr = radio.setCodingRate(5);
  if ((stBw != RADIOLIB_ERR_NONE || stSf != RADIOLIB_ERR_NONE || stCr != RADIOLIB_ERR_NONE) && serialCanPrintLine()) {
    Serial.printf("[RADIO] Ошибка профиля %s: BW=%d SF=%d CR=%d\n", profileName(prof), stBw, stSf, stCr);
  }
  currentRfProfile = prof;
}

bool setRadioFreqHalfMhz(uint16_t halfMhz, bool skipCal = false) {
  if (halfMhz < MIN_FREQ_HALF_MHZ || halfMhz > MAX_FREQ_HALF_MHZ) return false;
  if (halfMhz == currentFreqHalfMhz) return true;
  const bool prevHf = isHfFreqHalfMhz(currentFreqHalfMhz);
  int st = radio.setFrequency(halfMhzToHz(halfMhz), skipCal);
  if (st == RADIOLIB_ERR_FRONTEND_CALIBRATION_FAILED) {
    // Калибровка фронтенда LR2021 срывается при сильном сигнале (насыщение RSSI) —
    // повторяем без калибровки, чтобы не оставаться глухим на старой частоте
    st = radio.setFrequency(halfMhzToHz(halfMhz), true);
    if (st == RADIOLIB_ERR_NONE && serialCanPrintLine()) {
      Serial.printf("[RADIO] Калибровка срвалась (%.1f МГц) — частота выставлена без калибровки\n",
                    halfMhz * 0.5f);
    }
  }
  if (st == RADIOLIB_ERR_NONE) {
    currentFreqHalfMhz = halfMhz;
#if !IS_TX_NODE
    if (isHfFreqHalfMhz(halfMhz) != prevHf) rxAppliedTelemDbm = 127;
#else
    (void)prevHf;
#endif
    return true;
  }
  if (serialCanPrintLine()) {
    Serial.printf("[RADIO] Ошибка setFrequency(%.1f МГц): код %d\n", halfMhz * 0.5f, st);
  }
  return false;
}

void tuneRadio(RfProfile prof, uint16_t halfMhz) {
  radio.standby();
  applyRfProfile(prof);
  currentFreqHalfMhz = 0;
  setRadioFreqHalfMhz(halfMhz);
#if !IS_TX_NODE
  rxAppliedTelemDbm = 127;
#endif
}

#if !IS_TX_NODE
static inline void restartRx() {
  const uint32_t t0 = micros();
  irqFlag = false;
  radio.standby();
  rxLastStartCode = radio.startReceive();
  if (rxLastStartCode != RADIOLIB_ERR_NONE) rxStartErrCnt++;
  const uint32_t dt = (uint32_t)(micros() - t0);
  if (dt > rxRestartMaxUs) rxRestartMaxUs = dt;
}

static inline void resumeRx() { irqFlag = false; }

static bool acceptRxCounter(uint32_t session, uint32_t ctr, bool isBind) {
  if (isBind || !rxHaveSession || session != rxLastSession) {
    rxLastSession = session;
    rxLastCtr     = ctr;
    rxHaveSession = true;
    return true;
  }
  if ((int32_t)(ctr - rxLastCtr) <= 0) return false;
  const uint32_t gap = ctr - rxLastCtr - 1u;
  if (gap > 0) {
    rxPktGaps += gap;
    rxGapEvents++;
    if (gap > rxGapMax) rxGapMax = gap;
    if (serialCanPrintLine()) {
      // Локализация потерь: фаза принятого пакета, чётность/зонд текущего и предыдущего хопа
      const uint32_t gMs  = (uint32_t)millis() + (uint32_t)hsOffset;
      const uint32_t gHop = gMs / HOP_PERIOD_MS;
      Serial.printf("[RX GAP] ф:%lu пропуск:%u тих:%lu мс хоп%lu(з:%d) пред%lu(з:%d)\n",
                    (unsigned long)(gMs % HOP_PERIOD_MS), (unsigned)gap,
                    (unsigned long)(millis() - lastRxPacketMs),
                    (unsigned long)(gHop & 0xFFFFFFu), (int)((gHop & 1u) == 0 && specProbedHop == gHop),
                    (unsigned long)((gHop - 1) & 0xFFFFFFu), (int)(specProbedHop == gHop - 1));
    }
  }
  rxLastCtr = ctr;
  return true;
}

static uint16_t afhBuildCleanMask(uint8_t n) {
  uint16_t mask = 0;
  uint8_t clean = 0;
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
  if (mask == 0) mask = (n >= HOP_MAX_CHANNELS) ? 0xFFFFu : (uint16_t)((1u << n) - 1u);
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

static void afhRateHalf(uint16_t half, int delta) {
  HopGrid g = buildHopGrid(workFreqHalfMhz, fhssWidthMhz);
  for (uint8_t i = 0; i < g.n; i++) {
    if (g.half[i] == half) {
      afhScore[i] = (uint8_t)constrain((int)afhScore[i] + delta, 0, 100);
      afhRecomputeProposal();
      if (specScanEnabled) specRecomputeBest(workFreqHalfMhz, afhScore);
      return;
    }
  }
}

static int8_t computeRxTelemChipDbm() {
  const bool hf = isHfFreqHalfMhz(currentFreqHalfMhz);
  int8_t dbm = hf ? TX_POWER_CHIP_DBM_HF[rxReportedPwrIdx] : TX_POWER_CHIP_DBM[rxReportedPwrIdx];
  if (rxSyncLocked && lastRssi > -12.0f) {
    dbm = hf ? (int8_t)-19 : (int8_t)TX_MIN_CHIP_DBM;
  }
  if (radioOk) dbm = constrain(dbm, radio.getOutputPowerMin(), radio.getOutputPowerMax());
  return dbm;
}

// ==================== АВТО-МИГРАЦИЯ ПОЛОС: ОБСЛЕДОВАНИЕ RX ДРУГИХ ПОЛОС ====================
// Когда текущая полоса зашумлена (specBarrage), RX в окна зонда спектра меряет
// RSSI в нескольких точках каждой соседней полосы. Итог уходит в телеметрии
// (bestFreqHalf + THREAT_BAND_OK / THREAT_BAND_SCAN), а TX переносит всю
// FHSS-сетку через CTRL. Если чистой полосы нет — TX откатывается в LR (auto).
#define BAND_CENSUS_PTS         6       // точек замера на полосу
#define BAND_CENSUS_MARGIN_HM   6       // отступ от края полосы (в half-MHz)
#define BAND_CENSUS_BLOCK_MS    30000UL // пауза повтора, если чистой полосы нет

static bool     bandCensusActive = false;
static uint16_t bandCensusTarget = 0;
static uint8_t  bandCensusOrder[NUM_FREQ_BANDS];
static int32_t  bandCensusSum[NUM_FREQ_BANDS];
static uint16_t bandCensusCnt[NUM_FREQ_BANDS];
static uint8_t  bandCensusN    = 0;
static uint8_t  bandCensusBand = 0;
static uint8_t  bandCensusPt   = 0;
static uint32_t bandCensusBlockUntilMs = 0;

static void bandCensusReset() {
  bandCensusActive = false;
  bandCensusTarget = 0;
}

static void bandCensusStart(uint16_t curHalf) {
  const uint8_t curIdx = freqBandIndex(curHalf);
  uint8_t  order[NUM_FREQ_BANDS];
  uint32_t dist[NUM_FREQ_BANDS];
  uint8_t  m = 0;
  for (uint8_t i = 0; i < NUM_FREQ_BANDS; i++) {
    if (!FREQ_BANDS[i].enabled || i == curIdx) continue;
    const uint16_t c = FREQ_BANDS[i].defHalfMhz;
    order[m] = i;
    dist[m]  = (curHalf > c) ? ((uint32_t)curHalf - c) : ((uint32_t)c - curHalf);
    m++;
  }
  for (uint8_t a = 1; a < m; a++) {   // вставка по удалённости центра от текущей полосы
    const uint8_t  oi = order[a];
    const uint32_t di = dist[a];
    int8_t b = (int8_t)a - 1;
    while (b >= 0 && dist[b] > di) { order[b + 1] = order[b]; dist[b + 1] = dist[b]; b--; }
    order[b + 1] = oi;
    dist[b + 1]  = di;
  }
  bandCensusN    = m;
  bandCensusBand = 0;
  bandCensusPt   = 0;
  bandCensusTarget = 0;
  bandCensusActive = (m > 0);
  for (uint8_t i = 0; i < m; i++) {
    bandCensusOrder[i] = order[i];
    bandCensusSum[i]   = 0;
    bandCensusCnt[i]   = 0;
  }
  if (!bandCensusActive) bandCensusBlockUntilMs = millis() + BAND_CENSUS_BLOCK_MS;
  if (serialCanPrintLine())
    Serial.printf("[RX BAND] Обследование полос начато: кандидатов %d\n", (int)m);
}

static void bandCensusFinish() {
  uint16_t bestHalf = 0;
  uint32_t bestDist = 0xFFFFFFFFu;
  int8_t   bestAvg  = 0;
  for (uint8_t i = 0; i < bandCensusN; i++) {
    if (bandCensusCnt[i] == 0) continue;
    const int8_t avg = (int8_t)(bandCensusSum[i] / (int32_t)bandCensusCnt[i]);
    if (avg > specJamThrDbm) continue;               // полоса не чистая по порогу Lua
    const FreqBand& b = FREQ_BANDS[bandCensusOrder[i]];
    const uint32_t d  = (workFreqHalfMhz > b.defHalfMhz) ? ((uint32_t)workFreqHalfMhz - b.defHalfMhz)
                                                         : ((uint32_t)b.defHalfMhz - workFreqHalfMhz);
    if (d < bestDist || (d == bestDist && avg < bestAvg)) {
      bestDist = d;
      bestHalf = b.defHalfMhz;
      bestAvg  = avg;
    }
  }
  bandCensusActive = false;
  if (bestHalf) {
    bandCensusTarget = bestHalf;
    if (serialCanPrintLine())
      Serial.printf("[RX BAND] Найдена чистая полоса: центр %u МГц, шум %d dBm (порог %d)\n",
                    (unsigned)bestHalf, (int)bestAvg, (int)specJamThrDbm);
  } else {
    bandCensusBlockUntilMs = millis() + BAND_CENSUS_BLOCK_MS;
    if (serialCanPrintLine())
      Serial.println("[RX BAND] Чистых полос нет — TX должен уйти в LR");
  }
}

static void bandCensusStepPoints(uint16_t restoreHalf, uint8_t points) {
  const uint32_t t0 = micros();
  for (uint8_t k = 0; k < points && bandCensusActive; k++) {
    if (k && (uint32_t)(micros() - t0) > SPEC_PROBE_BUDGET_US) break;
    const FreqBand& b = FREQ_BANDS[bandCensusOrder[bandCensusBand]];
    const uint16_t lo = (uint16_t)(b.minHalfMhz + BAND_CENSUS_MARGIN_HM);
    const uint16_t hi = (uint16_t)(b.maxHalfMhz - BAND_CENSUS_MARGIN_HM);
    const uint16_t f  = (hi > lo)
        ? (uint16_t)(lo + ((uint32_t)(hi - lo) * bandCensusPt) / (BAND_CENSUS_PTS - 1u))
        : b.defHalfMhz;
    radio.standby();
    if (radio.setFrequency((uint32_t)f * 500000UL, true) == RADIOLIB_ERR_NONE) {
      currentFreqHalfMhz = 0;
      if (radio.startReceive() == RADIOLIB_ERR_NONE) {
        delayMicroseconds(350);
        const int32_t r = constrain((int)readInstantRssiDbm(), -115, 0);
        bandCensusSum[bandCensusBand] += r;
        bandCensusCnt[bandCensusBand]++;
      }
    }
    if (++bandCensusPt >= BAND_CENSUS_PTS) {
      bandCensusPt   = 0;
      bandCensusBand++;
      if (bandCensusBand >= bandCensusN) bandCensusFinish();
    }
  }
  radio.standby();
  currentFreqHalfMhz = 0;
  setRadioFreqHalfMhz(restoreHalf, true); // возврат на сетку без калибровки
  restartRx();
  lastProbeEndMs = millis();
}

static void sendTelemNow(uint32_t txHopSeq) {
  if (specScanEnabled) specRecomputeBest(workFreqHalfMhz, afhScore);

  TelemPacket tp = {};
  tp.hdr          = makePktHdr(PKT_KIND_TELEM);
  tp.uid          = bindUid;
  tp.session      = cryptoSessionId;
  tp.pktCtr       = ++rxTelemCtr;
  tp.cleanMask    = afhProposalMask;
  tp.flags        = telemFlags;
  tp.maskGen      = afhProposalGen;
  tp.bestFreqHalf = (specScanEnabled && specBestHalf != 0) ? specBestHalf : 0;
  tp.recWidthMhz  = specRecWidth;
  // Отчёт обследования полос: во время — THREAT_BAND_SCAN (TX держит LR),
  // при найденной чистой полосе — её центр в bestFreqHalf + THREAT_BAND_OK
  if (bandCensusActive) {
    tp.flags |= THREAT_BAND_SCAN;
  } else if (bandCensusTarget != 0) {
    tp.bestFreqHalf = bandCensusTarget;
    tp.recWidthMhz  = constrain(fhssWidthMhz, HOP_MIN_WIDTH_MHZ,
                                FREQ_BANDS[freqBandIndex(bandCensusTarget)].maxHopWidthMhz);
    tp.flags |= THREAT_BAND_OK;
  }
  tp.rxLq         = currentLq;
  tp.rxMs         = (uint32_t)(millis() + (uint32_t)hsOffset);

  HopGrid g = buildHopGrid(workFreqHalfMhz, fhssWidthMhz);
  uint8_t blocked = 0;
  for (uint8_t i = 0; i < g.n; i++) if (((afhProposalMask >> i) & 1u) == 0) blocked++;
  if (blocked >= 4) tp.flags |= THREAT_JAM;
  if (specScanEnabled && specBarrage && (blocked >= 3 || currentLq < 70)) tp.flags |= THREAT_BARRAGE;

  uint8_t raw[sizeof(TelemPacket)];
  memcpy(raw, &tp, sizeof(tp));
  sealPacket(raw, TELEM_ENC_OFF, TELEM_ENC_LEN, TELEM_MIC_LEN, tp.session, tp.pktCtr,
             CRYPTO_DOMAIN_UL, flightEpoch);

  const uint16_t hopHalf = selectHopHalf(txHopSeq, workFreqHalfMhz, fhssWidthMhz, afhActiveMask, syncFreqCnt);
  radio.standby();
  if (hopHalf != currentFreqHalfMhz) {
    currentFreqHalfMhz = 0;
    setRadioFreqHalfMhz(hopHalf);
  }
  const int8_t telemDbm = computeRxTelemChipDbm();
  if (telemDbm != rxAppliedTelemDbm) {
    if (radio.setOutputPower(telemDbm) == RADIOLIB_ERR_NONE) rxAppliedTelemDbm = telemDbm;
  }
  irqFlag = false;
  if (radio.startTransmit(raw, sizeof(raw)) == RADIOLIB_ERR_NONE) {
    rxTelemSentCnt++;
    rxTelemInFlight = true;
    rxTelemStartMs  = millis();
    rxTelemSentHop  = txHopSeq;
    telemPending    = false;
    pktSinceTelem   = 0;
    telemFlags     &= (uint8_t)~(THREAT_SPOOF | THREAT_LOW_SNR);
  } else {
    rxTelemFailCnt++;
    restartRx();
  }
}

static void specProbeStep(uint16_t restoreHalf, uint8_t points) {
  specInitIfNeeded(workFreqHalfMhz);
  if (specCount == 0) return;
  const uint32_t probeT0 = micros();
  uint8_t donePts = 0;
  for (uint8_t k = 0; k < points; k++) {
    // Бюджет: лучше недосканировать (курсор продолжит со следующего вызова),
    // чем выйти за конец хопа и потерять первый пакет следующего
    if (k && (uint32_t)(micros() - probeT0) > SPEC_PROBE_BUDGET_US) break;
    const uint32_t pHz = specBinToKhz(specCursor) * 1000UL;
    radio.standby();
    // Зонд прыгает по всей полосе (включая переход сетки через край = десятки МГц):
    // калибровку не запускаем — при сильном сигнале она срывается и глушит RX на ~100 мс
    if (radio.setFrequency(pHz, true) == RADIOLIB_ERR_NONE) {
      currentFreqHalfMhz = (uint16_t)(pHz / 500000UL);
      if (radio.startReceive() == RADIOLIB_ERR_NONE) {
        delayMicroseconds(350);
        specRecordSample(specCursor, readInstantRssiDbm());
      }
    }
    specCursor++;
    donePts++;
    if (specCursor >= specCount) {
      specCursor = 0;
      if (specSweeps < 250) specSweeps++;
    }
  }
  specRecomputeBest(workFreqHalfMhz, afhScore);
  radio.standby();
  currentFreqHalfMhz = 0;
  setRadioFreqHalfMhz(restoreHalf, true); // возврат на сетку без калибровки — быстрый и устойчивый
  restartRx();
  lastProbeEndMs = millis();
  const uint32_t probeUs = (uint32_t)(micros() - probeT0);
  if (probeUs > rxProbeMaxUs) rxProbeMaxUs = probeUs;
  if (serialCanPrintLine()) {
    const uint32_t endPhase = ((uint32_t)millis() + (uint32_t)hsOffset) % HOP_PERIOD_MS;
    Serial.printf("[RX PRB] ф:%lu точек:%u/%u заняло:%lu.%03lu мс\n",
                  (unsigned long)endPhase, donePts, points,
                  (unsigned long)(probeUs / 1000UL), (unsigned long)(probeUs % 1000UL));
  }
}
#endif

// ==================== NVS, МОЩНОСТЬ И РЕЖИМ ПРИВЯЗКИ ====================
void saveSettingsToNvs() {
  nvsPrefs.putUShort("freq",  workFreqHalfMhz);
  nvsPrefs.putUShort("pfrq",  prevWorkFreqHalfMhz);
  nvsPrefs.putUChar("prof",   (uint8_t)workRfProfile);
  nvsPrefs.putUChar("pwrI",   currentPowerIdx);
  nvsPrefs.putChar("pwrD",    currentChipDbm);
  nvsPrefs.putUChar("fhss",   fhssWidthMhz);
  nvsPrefs.putUChar("sync",   syncFreqCnt);
  nvsPrefs.putUChar("sScan",  specScanEnabled ? 1 : 0);
  nvsPrefs.putUChar("spSt",   specStepIdx);
  nvsPrefs.putUChar("autoRt", autoRetuneEnabled ? 1 : 0);
  nvsPrefs.putUChar("autoLr", autoLrMode);
  nvsPrefs.putUChar("osdMd",  osdModeCfg);
  nvsPrefs.putUChar("osdSw",  osdSwitchIdx);
  nvsPrefs.putUChar("profSw", profSwIdx);
  nvsPrefs.putUChar("bndA",   bandAutoEnabled ? 1 : 0);
  nvsPrefs.putUChar("jThr",   jamThrIdx);
  nvsPrefs.putString("bphr",  bindPhrase);
}

void loadSettingsFromNvs() {
  const uint16_t storedFreq = nvsPrefs.getUShort("freq", DEFAULT_FREQ_HALF_MHZ);
  const FreqBand& bootBand  = FREQ_BANDS[freqBandIndex(storedFreq)];
  workFreqHalfMhz = bandEnabledForHalf(storedFreq)
                      ? constrain(storedFreq, bootBand.minHalfMhz, bootBand.maxHalfMhz)
                      : bootBand.defHalfMhz;
  uint16_t pf = nvsPrefs.getUShort("pfrq", 0);
  prevWorkFreqHalfMhz = (pf >= MIN_FREQ_HALF_MHZ && pf <= MAX_FREQ_HALF_MHZ &&
                         bandEnabledForHalf(pf) && pf != workFreqHalfMhz) ? pf : 0;
  workRfProfile       = (nvsPrefs.getUChar("prof", (uint8_t)PROF_FAST) == (uint8_t)PROF_LR) ? PROF_LR : PROF_FAST;
  currentPowerIdx     = constrain(nvsPrefs.getUChar("pwrI", DEFAULT_POWER_IDX), 0, NUM_POWER_LEVELS - 1);
  currentChipDbm      = constrain(nvsPrefs.getChar("pwrD", TX_POWER_CHIP_DBM[DEFAULT_POWER_IDX]), TX_MIN_CHIP_DBM, TX_MAX_CHIP_DBM);
  const FreqBand& band = FREQ_BANDS[freqBandIndex(workFreqHalfMhz)];
  fhssWidthMhz        = constrain(nvsPrefs.getUChar("fhss", DEFAULT_HOP_WIDTH_MHZ), HOP_MIN_WIDTH_MHZ, band.maxHopWidthMhz);
  pendingHopWidthMhz  = fhssWidthMhz;
  syncFreqCnt         = constrain(nvsPrefs.getUChar("sync", DEFAULT_SYNC_FREQ_CNT), SYNC_FREQ_MIN, SYNC_FREQ_MAX);
  pendingSyncFreqCnt  = syncFreqCnt;
  specScanEnabled     = (nvsPrefs.getUChar("sScan", 1) != 0);
  specStepIdx         = constrain(nvsPrefs.getUChar("spSt", SPEC_STEP_DEFAULT_IDX), 0, SPEC_STEP_IDX_COUNT - 1);
  autoRetuneEnabled   = (nvsPrefs.getUChar("autoRt", 0) != 0);
  autoLrMode          = constrain(nvsPrefs.getUChar("autoLr", AUTO_LR_OFF), AUTO_LR_OFF, AUTO_LR_BACK);
  uint8_t defOsd      = nvsPrefs.isKey("osdEn") ? (nvsPrefs.getUChar("osdEn", 1) ? OSD_MODE_1 : OSD_MODE_OFF) : OSD_MODE_1;
  osdModeCfg          = constrain(nvsPrefs.getUChar("osdMd", defOsd), OSD_MODE_OFF, OSD_MODE_2);
  osdSwitchIdx        = constrain(nvsPrefs.getUChar("osdSw", 0), 0, OSD_SW_MAX_IDX);
  profSwIdx           = constrain(nvsPrefs.getUChar("profSw", 0), 0, OSD_SW_MAX_IDX);
  bandAutoEnabled     = (nvsPrefs.getUChar("bndA", 1) != 0);
  jamThrIdx           = constrain(nvsPrefs.getUChar("jThr", JAM_THR_DEFAULT_IDX), 0, (uint8_t)(JAM_THR_COUNT - 1));
  const String sp     = nvsPrefs.getString("bphr", "");
  if (sp.length() >= PHRASE_MIN_LEN && sp.length() < BIND_PHRASE_LEN) {
    memcpy(bindPhrase, sp.c_str(), sp.length() + 1);
    bindPhrase[sp.length()] = '\0';
  }
#if !IS_TX_NODE
  rxActiveOsdMode     = osdModeCfg;
  rxAutoMode          = specScanEnabled ? AUTO_MODE_BIT_SCAN : 0;
#endif
}

#if IS_TX_NODE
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
  if (st != RADIOLIB_ERR_NONE && serialCanPrintLine()) {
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
  pendingPowerUpdate = true;
  saveSettingsToNvs();
}

void queueTxPowerByIndex(uint8_t idx) {
  if (idx >= NUM_POWER_LEVELS) idx = NUM_POWER_LEVELS - 1;
  currentPowerIdx    = idx;
  currentChipDbm     = isHfFreqHalfMhz(currentFreqHalfMhz) ? TX_POWER_CHIP_DBM_HF[idx] : TX_POWER_CHIP_DBM[idx];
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
  txActiveMask   = 0xFFFF;
  txPendSet      = false;
  const uint16_t bindHalf = bindFreqHalfMhzFor(workFreqHalfMhz);
  tuneRadio(PROF_FAST, bindHalf);
  radio.setOutputPower(TX_POWER_CHIP_DBM[BIND_TX_POWER_IDX]);
  attachRadioIrq();
}

void stopTxBindMode() {
  if (!txBindMode) return;
  txBindMode = false;
  tuneRadio(workRfProfile, workFreqHalfMhz);
  pendingPowerUpdate = true;
  applyPendingTxPowerNow();
  attachRadioIrq();
  txState          = TX_IDLE;
  cmdSyncRepeats   = CMD_SYNC_REPEATS;
  lastTxSendMs     = millis();
  lastTelemMs      = millis();
  lastTelemDecayMs = millis();
  txListenDoneHop  = 0xFFFFFFFFu;
}
#else
void setRxBindMode(bool enable) {
  if (!radioOk) return;
  rxBindMode = enable;
  if (enable) {
    rxSyncLocked    = false;
    tuneRadio(PROF_FAST, BIND_FREQ_LF_HALF_MHZ);
    lastRescanMs    = millis();
    rxRescanDwellMs = RX_RESCAN_MS;
  } else {
    tuneRadio(workRfProfile, workFreqHalfMhz);
    lastRescanMs    = millis();
    rxRescanDwellMs = 260UL;
    rxRescanStep    = 1;
    digitalWrite(PIN_LED, LOW);
  }
  attachRadioIrq();
  restartRx();
}
#endif

// ==================== РАДИОЦИКЛ TX ====================
#if IS_TX_NODE
void sendBindPacketNow() {
  BindPacket pkt = {};
  pkt.hdr          = makePktHdr(PKT_KIND_BIND);
  pkt.uid          = bindUid;
  pkt.rfProfile    = (uint8_t)workRfProfile;
  pkt.freqHalfMhz  = workFreqHalfMhz;
  pkt.fhssWidthMhz = fhssWidthMhz;
  pkt.syncFreqCnt  = syncFreqCnt;
  pkt.txMs         = (uint32_t)millis();
  pkt.session      = cryptoSessionId;
  pkt.pktCtr       = ++txPktCtr;
  pkt.flightEpoch  = flightEpoch;

  memcpy(txRawBuf, &pkt, sizeof(pkt));
  // BIND: эпоха 0 — RX ещё не знает эпоху полёта; сама эпоха едет открытым полем pkt.flightEpoch
  sealPacket(txRawBuf, BIND_ENC_OFF, BIND_ENC_LEN, BIND_MIC_LEN, pkt.session, pkt.pktCtr, CRYPTO_DOMAIN_DL, 0);
  irqFlag = false;
  if (radio.startTransmit(txRawBuf, sizeof(pkt)) == RADIOLIB_ERR_NONE) {
    txState   = TX_SENDING;
    txStartMs = millis();
  }
}

void sendNextRcOrCtrlPacket(unsigned long now, bool isCtrl) {
  if (pendingConfigCmd && cmdSyncRepeats == 1) {
    const bool gridChanged = (pendingFreqHalfMhz != workFreqHalfMhz) || (pendingHopWidthMhz != fhssWidthMhz);
    if (pendingFreqHalfMhz != workFreqHalfMhz) prevWorkFreqHalfMhz = workFreqHalfMhz;
    workFreqHalfMhz = pendingFreqHalfMhz;
    workRfProfile   = pendingProfile;
    fhssWidthMhz    = pendingHopWidthMhz;
    syncFreqCnt     = pendingSyncFreqCnt;
    if (gridChanged) {
      txActiveMask = 0xFFFF;
      txActiveGen++;
      if (txActiveGen == 0) txActiveGen = 1;
      txPendSet = false;
    }
    radio.standby();
    if (workRfProfile != currentRfProfile) applyRfProfile(workRfProfile);
    setRadioFreqHalfMhz(workFreqHalfMhz);
    currentChipDbm     = isHfFreqHalfMhz(workFreqHalfMhz) ? TX_POWER_CHIP_DBM_HF[currentPowerIdx]
                                                          : TX_POWER_CHIP_DBM[currentPowerIdx];
    pendingPowerUpdate = true;
    applyPendingTxPowerNow();
    saveSettingsToNvs();
    pendingConfigCmd   = false;
    txLuaRefreshCfg    = true;
  }
  if (cmdSyncRepeats > 0) cmdSyncRepeats--;

#if IS_TX_NODE
  // Миграция BIND-фразы: переключение ключей строго на границе хопа commitHop
  // (RX делает то же самое в своём цикле — узлы синхронны, окно рассинхрона нулевое)
  if (txPhraseMigActive) {
    const uint32_t absHop = (uint32_t)(now / HOP_PERIOD_MS);
    if (!txPhraseMigOk) {
      if (millis() - txPhraseMigStartMs >= 1200UL) {
        txPhraseMigActive = false;
        cmdSyncRepeats    = 0;
        Serial.println("[TX PHR] Отмена миграции: RX не подтвердил новую фразу");
        sendCrsfParamEntry(16);   // снять состояние «занято» в Lua-меню
      }
    } else if (absHop >= txPhraseCommitHop) {
      memcpy(bindPhrase, txPhraseMig, BIND_PHRASE_LEN);
      bindPhrase[BIND_PHRASE_LEN - 1] = '\0';
      txPhraseMigActive = false;
      saveSettingsToNvs();
      deriveCryptoSecrets();
      deriveHopPrfKey();
      Serial.printf("[TX PHR] Фраза применена: %s, UID %08lX\n",
                    bindPhrase, (unsigned long)bindUid);
      sendCrsfParamEntry(16);     // снять состояние «занято» в Lua-меню
    }
  }
#endif

  const uint16_t hopHalf = selectHopHalf((uint32_t)(now / HOP_PERIOD_MS),
                                         workFreqHalfMhz, fhssWidthMhz, txActiveMask, syncFreqCnt);
  if (hopHalf != currentFreqHalfMhz) {
    radio.standby();
    currentFreqHalfMhz = 0;
    setRadioFreqHalfMhz(hopHalf);
  }

  size_t pktLen = 0;
  if (isCtrl) {
    lastCtrlSendMs = now;
    const uint8_t sCnt = pendingConfigCmd ? pendingSyncFreqCnt : syncFreqCnt;
    CtrlPacket pkt = {};
    pkt.hdr          = makePktHdr(PKT_KIND_CTRL);
    pkt.uid          = bindUid;
    pkt.rfProfile    = (uint8_t)(pendingConfigCmd ? pendingProfile : workRfProfile);
    pkt.freqHalfMhz  = pendingConfigCmd ? pendingFreqHalfMhz : workFreqHalfMhz;
    pkt.txPowerIdx   = currentPowerIdx;
    pkt.fhssWidthMhz = pendingConfigCmd ? pendingHopWidthMhz : fhssWidthMhz;
    pkt.syncFreqCnt  = packSyncWithTlq(sCnt, txTelemLq);
    pkt.autoMode     = packAutoModeWithTlq(txTelemLq);
    pkt.osdCfg       = packOsdCfgByte();
    pkt.specStepIdx  = specStepIdx;
    pkt.jamThrIdx    = (uint8_t)(jamThrIdx | (bandAutoEnabled ? 0x80u : 0u));
    pkt.txMs         = (uint32_t)now;
    memcpy(pkt.rcPayload, rcChannelsPacked, 22);
    pkt.actMaskGen   = txActiveGen;
    pkt.pendMaskGen  = txPendSet ? txPendGen : 0;
    pkt.pendMask     = txPendSet ? txPendMask : 0;
    pkt.pendApplyHop = txPendSet ? txPendApplyHop : 0;
    if (txPhraseMigActive) {
      memcpy(pkt.newPhrase, txPhraseMig, BIND_PHRASE_LEN);
      pkt.commitHop  = (uint16_t)txPhraseCommitHop;
    }
    pkt.session      = cryptoSessionId;
    pkt.pktCtr       = ++txPktCtr;

    memcpy(txRawBuf, &pkt, sizeof(pkt));
    sealPacket(txRawBuf, CTRL_ENC_OFF, CTRL_ENC_LEN, CTRL_MIC_LEN, pkt.session, pkt.pktCtr,
               CRYPTO_DOMAIN_DL, flightEpoch);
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
    sealPacket(txRawBuf, FAST_ENC_OFF, FAST_ENC_LEN, FAST_MIC_LEN, pkt.session, pkt.pktCtr,
               CRYPTO_DOMAIN_DL, flightEpoch);
    pktLen = sizeof(pkt);
  }

  irqFlag = false;
  if (radio.startTransmit(txRawBuf, pktLen) == RADIOLIB_ERR_NONE) {
    txState   = TX_SENDING;
    txStartMs = millis();
  } else {
    // pktCtr уже израсходован при формировании — пакет пропал, RX честно видит разрыв
    txTxStartFailCnt++;
  }
}

static unsigned long lastBandMigMs = 0;   // cooldown авто-миграции полосы

static void evaluateTxAutoAdapt(const TelemPacket& tp, unsigned long now) {
  HopGrid g = buildHopGrid(workFreqHalfMhz, fhssWidthMhz);
  uint8_t blocked = 0;
  for (uint8_t i = 0; i < g.n; i++) if (((tp.cleanMask >> i) & 1u) == 0) blocked++;

  if (tp.bestFreqHalf >= MIN_FREQ_HALF_MHZ && tp.bestFreqHalf <= MAX_FREQ_HALF_MHZ) {
    txLastBestHalf = tp.bestFreqHalf;
    txLastRecWidth = tp.recWidthMhz;
  }

  const bool severeJam = ((tp.flags & THREAT_BARRAGE) != 0) ||
                         (tp.rxLq > 0 && tp.rxLq < 55) ||
                         (blocked * 2u >= g.n) ||
                         ((tp.flags & THREAT_JAM) && (tp.flags & THREAT_LOW_SNR));
  if (severeJam) {
    if (txBarrageHits < 10) txBarrageHits++;
    txCleanSinceMs = 0;
  } else {
    txBarrageHits = 0;
    if (blocked == 0 && tp.rxLq >= 94 && (tp.flags & (THREAT_JAM | THREAT_BARRAGE | THREAT_LOW_SNR)) == 0) {
      if (txCleanSinceMs == 0) txCleanSinceMs = now;
    } else {
      txCleanSinceMs = 0;
    }
  }

  if (pendingConfigCmd) return;

  // Авто-миграция полосы: RX досконально обследовал соседние полосы и сообщил
  // о чистой — TX переносит всю FHSS-сетку на её центр (выбирается ближайшая)
  if (bandAutoEnabled && (tp.flags & THREAT_BAND_OK) != 0 &&
      tp.bestFreqHalf >= MIN_FREQ_HALF_MHZ && tp.bestFreqHalf <= MAX_FREQ_HALF_MHZ &&
      bandEnabledForHalf(tp.bestFreqHalf) &&
      freqBandIndex(tp.bestFreqHalf) != freqBandIndex(workFreqHalfMhz) &&
      (now - lastBandMigMs >= AUTO_RETUNE_COOLDOWN_MS)) {
    lastBandMigMs      = now;
    const FreqBand& nb = FREQ_BANDS[freqBandIndex(tp.bestFreqHalf)];
    pendingFreqHalfMhz = constrain(tp.bestFreqHalf, nb.minHalfMhz, nb.maxHalfMhz);
    pendingHopWidthMhz = constrain(tp.recWidthMhz, HOP_MIN_WIDTH_MHZ, nb.maxHopWidthMhz);
    pendingProfile     = workRfProfile;
    pendingSyncFreqCnt = syncFreqCnt;
    pendingConfigCmd   = true;
    cmdSyncRepeats     = CMD_SYNC_REPEATS;
    if (serialCanPrintLine())
      Serial.printf("[TX BAND] Миграция в полосу %s: центр %u МГц, ширина %u МГц\n",
                    nb.name, (unsigned)pendingFreqHalfMhz, (unsigned)pendingHopWidthMhz);
    return;
  }
  // Пока RX обследует полосы — даунгрейд в LR откладывается:
  // LR остаётся запасным вариантом, когда чистая полоса не найдена
  const bool deferLr = bandAutoEnabled && ((tp.flags & THREAT_BAND_SCAN) != 0);

  if (autoLrMode != AUTO_LR_OFF) {
    if (workRfProfile == PROF_FAST && !deferLr &&
        (txBarrageHits >= 2 || (tp.flags & THREAT_BARRAGE)) &&
        (now - lastAutoLrMs >= AUTO_LR_COOLDOWN_MS)) {
      lastAutoLrMs       = now;
      autoLrEngaged      = true;
      pendingProfile     = PROF_LR;
      pendingFreqHalfMhz = workFreqHalfMhz;
      pendingHopWidthMhz = fhssWidthMhz;
      pendingSyncFreqCnt = syncFreqCnt;
      if (autoRetuneEnabled && specScanEnabled &&
          tp.bestFreqHalf >= MIN_FREQ_HALF_MHZ && bandEnabledForHalf(tp.bestFreqHalf)) {
        const FreqBand& b  = FREQ_BANDS[freqBandIndex(workFreqHalfMhz)];
        pendingFreqHalfMhz = constrain(tp.bestFreqHalf, b.minHalfMhz, b.maxHalfMhz);
        pendingHopWidthMhz = constrain(tp.recWidthMhz, HOP_MIN_WIDTH_MHZ, b.maxHopWidthMhz);
        lastAutoRetuneMs   = now;
      }
      pendingConfigCmd = true;
      cmdSyncRepeats   = CMD_SYNC_REPEATS;
      return;
    }
    if (autoLrMode == AUTO_LR_BACK && autoLrEngaged && workRfProfile == PROF_LR &&
        txCleanSinceMs != 0 && (now - txCleanSinceMs >= AUTO_LR_RECOVER_MS) &&
        (now - lastAutoLrMs >= AUTO_LR_COOLDOWN_MS)) {
      lastAutoLrMs       = now;
      autoLrEngaged      = false;
      txCleanSinceMs     = 0;
      pendingProfile     = PROF_FAST;
      pendingFreqHalfMhz = workFreqHalfMhz;
      pendingHopWidthMhz = fhssWidthMhz;
      pendingSyncFreqCnt = syncFreqCnt;
      pendingConfigCmd   = true;
      cmdSyncRepeats     = CMD_SYNC_REPEATS;
      return;
    }
  }

  if (autoRetuneEnabled && specScanEnabled &&
      tp.bestFreqHalf >= MIN_FREQ_HALF_MHZ &&
      freqBandIndex(tp.bestFreqHalf) == freqBandIndex(workFreqHalfMhz) &&
      (now - lastAutoRetuneMs >= AUTO_RETUNE_COOLDOWN_MS)) {
    const bool needMove = (blocked >= 3) || ((tp.flags & THREAT_JAM) != 0) ||
                          ((tp.flags & THREAT_LOW_SNR) != 0 && tp.rxLq < 82);
    int diffHalf = (int)tp.bestFreqHalf - (int)workFreqHalfMhz;
    if (diffHalf < 0) diffHalf = -diffHalf;
    const FreqBand& b = FREQ_BANDS[freqBandIndex(workFreqHalfMhz)];
    const uint8_t newW = constrain(tp.recWidthMhz, HOP_MIN_WIDTH_MHZ, b.maxHopWidthMhz);
    if (needMove && (diffHalf >= 4 || abs((int)newW - (int)fhssWidthMhz) >= 2)) {
      lastAutoRetuneMs   = now;
      pendingFreqHalfMhz = constrain(tp.bestFreqHalf, b.minHalfMhz, b.maxHalfMhz);
      pendingHopWidthMhz = newW;
      pendingProfile     = workRfProfile;
      pendingSyncFreqCnt = syncFreqCnt;
      pendingConfigCmd   = true;
      cmdSyncRepeats     = CMD_SYNC_REPEATS;
    }
  }
}

bool handleTxTelemetryPacket() {
  static uint32_t telemLastSession = 0;
  static uint32_t telemLastCtr     = 0;
  static bool     telemHaveSession = false;

  bool gotValid = false;
  size_t len = radio.getPacketLength();
  txTelemAnyCnt++;
  if (len == sizeof(TelemPacket)) {
    uint8_t raw[sizeof(TelemPacket)];
    if (radio.readData(raw, len) == RADIOLIB_ERR_NONE) {
      TelemPacket tp;
      memcpy(&tp, raw, sizeof(tp));
      if ((tp.hdr & PKT_KIND_MASK) == PKT_KIND_TELEM && tp.uid == bindUid &&
          verifyPacketTag(raw, TELEM_ENC_OFF, TELEM_ENC_LEN, TELEM_MIC_LEN,
                          tp.session, tp.pktCtr, CRYPTO_DOMAIN_UL, flightEpoch)) {
        bool fresh = (!telemHaveSession || tp.session != telemLastSession ||
                      (int32_t)(tp.pktCtr - telemLastCtr) > 0);
        // После перезаписи RX счётчик телеметрии стартует с нового случайного seed —
        // TX может «помнить» более высокое значение и отбраковывать телеметрию часами.
        // Если телеметрия молчала >= 30 c, доверяем новому счётчику (самолечение).
        bool staleReseed = false;
        if (!fresh && telemHaveSession && tp.session == telemLastSession &&
            millis() - lastTelemMs >= 30000UL) {
          fresh         = true;
          staleReseed   = true;
        }
        if (fresh) {
          uint32_t missed = 0;
          if (telemHaveSession && tp.session == telemLastSession && tp.pktCtr > telemLastCtr + 1u) {
            missed = tp.pktCtr - telemLastCtr - 1u;
          } else if (!telemHaveSession || tp.session != telemLastSession) {
            txTelemHist      = 0;
            txTelemHistValid = 0;
          }
          telemHaveSession = true;
          telemLastSession = tp.session;
          telemLastCtr     = tp.pktCtr;
          recordTxTelemResult(true, missed);

          decryptPacketBody(raw, TELEM_ENC_OFF, TELEM_ENC_LEN, tp.session, tp.pktCtr, CRYPTO_DOMAIN_UL, flightEpoch);
          memcpy(&tp, raw, sizeof(tp));
          const unsigned long now = millis();
          lastTelemMs      = now;
          lastTelemDecayMs = now;
          txTelemCnt++;
          gotValid = true;
          if (staleReseed) {
            Serial.println("[TX TLM] Принят новый счётчик RX (телеметрия молчала >=30 c)");
          }

          const uint16_t fullMask = fullHopGridMask(workFreqHalfMhz, fhssWidthMhz);
          const uint16_t mask     = (tp.cleanMask & fullMask) ? (tp.cleanMask & fullMask) : fullMask;
          if (tp.maskGen == txActiveGen) {
            if ((txActiveMask & fullMask) == mask) txPendSet = false;
          } else if (!txPendSet || txPendGen != tp.maskGen || txPendMask != mask) {
            txPendMask     = mask;
            txPendGen      = tp.maskGen;
            txPendApplyHop = (uint16_t)((uint32_t)(now / HOP_PERIOD_MS) + MASK_COUNTDOWN_HOPS);
            txPendSet      = true;
          }

          evaluateTxAutoAdapt(tp, now);

          if (txPhraseMigActive && (tp.flags & TELEM_FLAG_PHRASE_OK)) {
            if (!txPhraseMigOk) {
              Serial.println("[TX PHR] RX подтвердил новую фразу (PHRASE_OK)");
              txPhraseMigOk = true;
            }
          }
        } else {
          txTelemStaleCnt++;
        }
      } else {
        txTelemMicErr++;
      }
    }
  } else {
    txTelemLenErr++;
  }
  if (gotValid) {
    radio.standby();
    txState      = TX_IDLE;
    lastTxSendMs = millis();
    return true;
  }
  irqFlag = false;
  radio.standby();
  if (radio.startReceive() != RADIOLIB_ERR_NONE) {
    txState      = TX_IDLE;
    lastTxSendMs = millis();
  }
  return false;
}

void updateTxRadioLoop() {
  unsigned long now = millis();
  const uint32_t hopSeq = (uint32_t)(now / HOP_PERIOD_MS);

  if (hopSeq != txLastHopSeq) {
    txLastHopSeq = hopSeq;
    if (txPendSet && (uint16_t)hopSeq == txPendApplyHop) {
      txActiveMask = txPendMask;
      txActiveGen  = txPendGen;
      txPendSet    = false;
    }
  }

  if (!txBindMode && now - lastTelemMs >= 1000UL && now - lastTelemDecayMs >= 500UL) {
    lastTelemDecayMs = now;
    recordTxTelemResult(false, 1);
  }

  const uint16_t fullMask = fullHopGridMask(workFreqHalfMhz, fhssWidthMhz);
  if (!txBindMode && (txActiveMask & fullMask) != fullMask && now - lastTelemMs >= MASK_FALLBACK_MS) {
    txPendMask     = 0xFFFF;
    txPendGen      = (uint8_t)(txActiveGen + 1);
    if (txPendGen == 0) txPendGen = 1;
    txPendApplyHop = (uint16_t)(hopSeq + MASK_COUNTDOWN_HOPS);
    txPendSet      = true;
    lastTelemMs    = now;
  }

  if (txBindMode && (now - txBindStartMs >= TX_BIND_DURATION_MS)) stopTxBindMode();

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
    static unsigned long lastListenPollMs = 0;
    if (!irqFlag && (now - lastListenPollMs >= 2UL)) {
      lastListenPollMs = now;
      if (radio.getIrqFlags() & RADIOLIB_LR2021_IRQ_RX_DONE) irqFlag = true;
    }
    const uint32_t phaseNow = (uint32_t)(now % HOP_PERIOD_MS);
    if (irqFlag) {
      irqFlag = false;
      handleTxTelemetryPacket();
    } else if (hopSeq != txListenDoneHop ||
               phaseNow >= (REV_WINDOW_START_MS + REV_WINDOW_LEN_MS) ||
               (now - txListenStartMs >= REV_WINDOW_LEN_MS + 4UL)) {
      radio.standby();
      txState      = TX_IDLE;
      lastTxSendMs = now;
    }
    return;
  }

  if (txState == TX_IDLE) {
    if (txBindMode) {
      if (now - lastBindSendMs >= 25UL) {
        lastBindSendMs = now;
        sendBindPacketNow();
      }
      return;
    }

    // Авто-восстановление связи: если телеметрия молчит >= 5 c (RX не синхронизирован —
    // после прошивки/перезагрузки эпоха полёта ему неизвестна и CTRL/FAST валятся),
    // трансляция BIND-пакета по сетке хопов каждые 500 мс. RX примет его, примет эпоху
    // полёта (flightEpoch), рекалибрует часы (hsOffset) и подхватит CTRL/FAST.
    // Трансляция прекращается с первой телеметрией.
    if (txOkCount >= 20 && now - lastTelemMs >= 5000UL && now - lastBindCastMs >= 500UL) {
      lastBindCastMs = now;
      sendBindPacketNow();
      return;
    }

    const uint32_t phase = (uint32_t)(now % HOP_PERIOD_MS);
    if ((hopSeq & 1u) == 0 && txListenDoneHop != hopSeq &&
        phase >= REV_WINDOW_START_MS && phase < REV_WINDOW_START_MS + REV_WINDOW_LEN_MS) {
      const uint16_t hopHalf = selectHopHalf(hopSeq, workFreqHalfMhz, fhssWidthMhz, txActiveMask, syncFreqCnt);
      radio.standby();
      if (hopHalf != currentFreqHalfMhz) {
        currentFreqHalfMhz = 0;
        setRadioFreqHalfMhz(hopHalf);
      }
      irqFlag = false;
      if (radio.startReceive() == RADIOLIB_ERR_NONE) {
        txState         = TX_LISTEN;
        txListenStartMs = now;
        txListenDoneHop = hopSeq;
        return;
      }
    }

    applyPendingTxPowerNow();

    const uint32_t slotMs = getSlotIntervalMs();
    if (now - lastTxSendMs >= slotMs) {
      const bool     nextIsCtrl = (now - lastCtrlSendMs >= CTRL_INTERVAL_MS) || (cmdSyncRepeats > 0);
      const uint32_t needAirMs  = getPacketAirMs(nextIsCtrl ? sizeof(CtrlPacket) : sizeof(FastRcPacket));
      const uint32_t phaseEnd   = ((hopSeq & 1u) == 0 && txListenDoneHop != hopSeq)
                                    ? REV_WINDOW_START_MS
                                    : (HOP_PERIOD_MS - HOP_END_GUARD_MS);
      const bool canStart = (phase >= HOP_START_GUARD_MS) && (phase + needAirMs <= phaseEnd);
      if (!canStart) {
        if (now - lastTxSendMs > slotMs) lastTxSendMs = now - slotMs;
        return;
      }
      if (now - lastTxSendMs > slotMs * 2UL) lastTxSendMs = now;
      else                                   lastTxSendMs += slotMs;
      sendNextRcOrCtrlPacket(now, nextIsCtrl);
    }
  }
}
#endif

// ==================== РАДИОЦИКЛ RX ====================
#if !IS_TX_NODE
static void rxUpdateClockOffset(uint32_t txMs, unsigned long now, size_t len) {
  const uint32_t toAms = (radio.getTimeOnAir((uint16_t)len) + 999UL) / 1000UL;
  const int32_t sample = (int32_t)(txMs - (uint32_t)now) + (int32_t)toAms;
  if (!hopTimeValid || abs(sample - hsOffset) > 4) hsOffset = sample;
  else                                             hsOffset = (hsOffset * 3 + sample) / 4;
  hopTimeValid = true;
}

void handleRxPacketIrq() {
  unsigned long now = millis();
  rxIrqCount++;

  size_t len = radio.getPacketLength();
  if (len == 0 || len > sizeof(CtrlPacket)) {
    // Пустой FIFO по ложному IRQ — обычное дело; подозрителен переполнение или «свежий» зонд
    const bool recentPrb = (now - lastProbeEndMs < 60UL);
    if (serialCanPrintLine() && (len > sizeof(CtrlPacket) || recentPrb)) {
      Serial.printf("[RX LEN] len:%u прб:%d\n", (unsigned)len, (int)recentPrb);
    }
    restartRx(); return;
  }

  uint8_t raw[sizeof(CtrlPacket)];
  if (radio.readData(raw, len) != RADIOLIB_ERR_NONE) {
    rxCrcErrors++;
    if (rxSyncLocked && lastRssi < -20.0f) afhRateHalf(currentFreqHalfMhz, -35);
    restartRx();
    return;
  }

  float pktRssi = radio.getRSSI();
  float pktSnr  = radio.getSNR();
  uint8_t kind  = raw[0] & PKT_KIND_MASK;
  bool retuned  = false;

  if (kind == PKT_KIND_BIND && len == sizeof(BindPacket)) {
    if (rxSyncLocked && !rxBindMode) { resumeRx(); return; }
    BindPacket pkt;
    memcpy(&pkt, raw, sizeof(pkt));
    if (pkt.uid != bindUid) {
      rxUidErrors++;
      if (serialCanPrintLine()) {
        const uint32_t uMs = (uint32_t)millis() + (uint32_t)hsOffset;
        Serial.printf("[RX UID] ф:%lu len:%u raw:%02X%02X%02X%02X%02X%02X rssi:%d prb:%d\n",
                      (unsigned long)(uMs % HOP_PERIOD_MS), (unsigned)len,
                      raw[0], raw[1], raw[2], raw[3], raw[4], raw[5], (int)pktRssi,
                      (int)((now - lastProbeEndMs < 60UL) ? 1 : 0));
      }
      resumeRx(); return;
    }
    if (!verifyPacketTag(raw, BIND_ENC_OFF, BIND_ENC_LEN, BIND_MIC_LEN,
                         pkt.session, pkt.pktCtr, CRYPTO_DOMAIN_DL, 0)) {
      rxMicErrors++; resumeRx(); return;
    }
    if (!acceptRxCounter(pkt.session, pkt.pktCtr, true)) { rxReplayRejects++; resumeRx(); return; }
    decryptPacketBody((uint8_t*)&pkt, BIND_ENC_OFF, BIND_ENC_LEN, pkt.session, pkt.pktCtr, CRYPTO_DOMAIN_DL, 0);

    cryptoSessionId = pkt.session;
    flightEpoch     = pkt.flightEpoch;
    hopTimeValid    = false;
    rxUpdateClockOffset(pkt.txMs, now, len);

    RfProfile newProf  = (pkt.rfProfile == (uint8_t)PROF_LR) ? PROF_LR : PROF_FAST;
    uint16_t  newFreq  = constrain(pkt.freqHalfMhz, MIN_FREQ_HALF_MHZ, MAX_FREQ_HALF_MHZ);
    const FreqBand& nb = FREQ_BANDS[freqBandIndex(newFreq)];
    uint8_t   newWidth = constrain(pkt.fhssWidthMhz, HOP_MIN_WIDTH_MHZ, nb.maxHopWidthMhz);
    uint8_t   newSync  = constrain(pkt.syncFreqCnt, SYNC_FREQ_MIN, SYNC_FREQ_MAX);

    if (newFreq != workFreqHalfMhz) prevWorkFreqHalfMhz = workFreqHalfMhz;
    workFreqHalfMhz = newFreq;
    workRfProfile   = newProf;
    fhssWidthMhz    = newWidth;
    syncFreqCnt     = newSync;
    specBandIdx     = 0xFF;
    saveSettingsToNvs();
    tuneRadio(workRfProfile, workFreqHalfMhz);

    rxBindMode      = false;
    rxSyncLocked    = false;
    lastRxPacketMs  = millis();
    lastRescanMs    = lastRxPacketMs;
    rxRescanDwellMs = 260UL;
    rxRescanStep    = 1;
    lastRssi        = pktRssi;
    lastSnr         = pktSnr;
    for (uint8_t i = 0; i < HOP_MAX_CHANNELS; i++) afhScore[i] = 100;
    afhActiveMask   = 0xFFFF;
    afhActiveGen    = 1;
    afhSchedGen     = 0;
    afhProposalMask = 0xFFFF;
    telemPending    = false;
    telemFlags      = 0;
    digitalWrite(PIN_LED, LOW);
    restartRx();
    return;
  }

  if (kind == PKT_KIND_CTRL && len == sizeof(CtrlPacket)) {
    CtrlPacket pkt;
    memcpy(&pkt, raw, sizeof(pkt));
    if (pkt.uid != bindUid) {
      rxUidErrors++;
      if (serialCanPrintLine()) {
        const uint32_t uMs = (uint32_t)millis() + (uint32_t)hsOffset;
        Serial.printf("[RX UID] ф:%lu len:%u raw:%02X%02X%02X%02X%02X%02X rssi:%d prb:%d\n",
                      (unsigned long)(uMs % HOP_PERIOD_MS), (unsigned)len,
                      raw[0], raw[1], raw[2], raw[3], raw[4], raw[5], (int)pktRssi,
                      (int)((now - lastProbeEndMs < 60UL) ? 1 : 0));
      }
      resumeRx(); return;
    }
    if (flightEpoch == 0) { rxMicErrors++; resumeRx(); return; } // эпоха полёта ещё не принята — ждём BIND
    if (!verifyPacketTag(raw, CTRL_ENC_OFF, CTRL_ENC_LEN, CTRL_MIC_LEN,
                         pkt.session, pkt.pktCtr, CRYPTO_DOMAIN_DL, flightEpoch)) {
      rxMicErrors++;
      if (rxSyncLocked) afhRateHalf(currentFreqHalfMhz, -35);
      telemFlags |= THREAT_SPOOF;
      resumeRx();
      return;
    }
    if (!acceptRxCounter(pkt.session, pkt.pktCtr, false)) { rxReplayRejects++; resumeRx(); return; }
    decryptPacketBody((uint8_t*)&pkt, CTRL_ENC_OFF, CTRL_ENC_LEN, pkt.session, pkt.pktCtr,
                      CRYPTO_DOMAIN_DL, flightEpoch);
    cryptoSessionId = pkt.session;

    // Миграция BIND-фразы: CTRL шифруется ТЕКУЩИМ (старым) ключом — принимаем,
    // подтверждаем телеметрией (PHRASE_OK) и переключимся на хопе commitHop
    if (pkt.newPhrase[0] != 0) {
      const size_t plen = strnlen((const char*)pkt.newPhrase, BIND_PHRASE_LEN);
      if (plen >= PHRASE_MIN_LEN && plen < BIND_PHRASE_LEN) {
        if (!rxPhraseMigPending || rxPhraseCommitHop != pkt.commitHop ||
            memcmp(rxPhraseMigPhrase, pkt.newPhrase, plen) != 0) {
          memcpy(rxPhraseMigPhrase, pkt.newPhrase, plen + 1);
          rxPhraseMigPhrase[plen] = '\0';
          rxPhraseCommitHop = pkt.commitHop;
          rxPhraseMigPending = true;
        }
      }
      telemFlags |= TELEM_FLAG_PHRASE_OK;
      telemPending = true;   // подтверждение с ближайшим окном телеметрии
    }

    rxReportedPwrIdx = (pkt.txPowerIdx < NUM_POWER_LEVELS) ? pkt.txPowerIdx : (NUM_POWER_LEVELS - 1);
    rxTelemLq        = unpackTlqFromCtrl(pkt.autoMode, pkt.syncFreqCnt);
    rxAutoMode       = (uint8_t)(pkt.autoMode & 0x0Fu);

    const bool newScanEn  = ((rxAutoMode & AUTO_MODE_BIT_SCAN) != 0);
    const uint8_t newOsdM = (uint8_t)(pkt.osdCfg & 0x03u);
    const uint8_t newSw   = (uint8_t)((pkt.osdCfg >> 2) & 0x0Fu);
    bool auxCfgChanged    = false;
    if (newScanEn != specScanEnabled) { specScanEnabled = newScanEn; auxCfgChanged = true; }
    if (newSw <= OSD_SW_MAX_IDX && newSw != osdSwitchIdx) { osdSwitchIdx = newSw; auxCfgChanged = true; }
    if (osdSwitchIdx == 0 && newOsdM <= OSD_MODE_2 && newOsdM != osdModeCfg) {
      osdModeCfg = newOsdM;
      auxCfgChanged = true;
    }
    if (pkt.specStepIdx < SPEC_STEP_IDX_COUNT && pkt.specStepIdx != specStepIdx) {
      specStepIdx   = pkt.specStepIdx;
      specBandIdx   = 0xFF;   // перестроить карту спектра с новым шагом
      auxCfgChanged = true;
    }
    // Порог зашумления и разрешение авто-миграции полос приходят из Lua TX
    const uint8_t bc     = pkt.jamThrIdx;
    const bool    newBandAuto = (bc & 0x80u) != 0;
    const uint8_t newJamThr  = (uint8_t)(bc & 0x7Fu);
    if (newBandAuto != bandAutoAllowed) { bandAutoAllowed = newBandAuto; auxCfgChanged = true; }
    if (newJamThr < JAM_THR_COUNT && newJamThr != jamThrIdx) {
      jamThrIdx     = newJamThr;
      specJamThrDbm = JAM_THR_DBM[jamThrIdx];
      auxCfgChanged = true;
    }

    memcpy(rcChannelsPacked, pkt.rcPayload, 22);
    rxActiveOsdMode = (osdSwitchIdx == 0)
                        ? ((newOsdM <= OSD_MODE_2) ? newOsdM : osdModeCfg)
                        : evalOsdModeFromRc(rcChannelsPacked, osdSwitchIdx, osdModeCfg);
    sendCrsfRcChannelsToFc(rcChannelsPacked);

    rxUpdateClockOffset(pkt.txMs, now, len);
    const uint32_t curHop = ((uint32_t)now + (uint32_t)hsOffset) / HOP_PERIOD_MS;

    if (pkt.pendMaskGen != 0 && pkt.pendMaskGen != afhActiveGen) {
      const int16_t rem = (int16_t)(pkt.pendApplyHop - (uint16_t)curHop);
      if (rem > 0 && rem <= 100) {
        afhSchedMask = pkt.pendMask ? pkt.pendMask : 0xFFFF;
        afhSchedGen  = pkt.pendMaskGen;
        afhSchedHop  = pkt.pendApplyHop;
      }
    } else if (pkt.pendMaskGen == 0) {
      afhSchedGen = 0;
      if (pkt.actMaskGen != afhActiveGen) {
        afhActiveMask = 0xFFFF;
        afhActiveGen  = pkt.actMaskGen;
        telemPending  = true;
      }
    }

    RfProfile newProf  = (pkt.rfProfile == (uint8_t)PROF_LR) ? PROF_LR : PROF_FAST;
    uint16_t  newFreq  = constrain(pkt.freqHalfMhz, MIN_FREQ_HALF_MHZ, MAX_FREQ_HALF_MHZ);
    const FreqBand& nb = FREQ_BANDS[freqBandIndex(newFreq)];
    uint8_t   newWidth = constrain(pkt.fhssWidthMhz, HOP_MIN_WIDTH_MHZ, nb.maxHopWidthMhz);
    uint8_t   newSync  = constrain((uint8_t)(pkt.syncFreqCnt & 0x0Fu), SYNC_FREQ_MIN, SYNC_FREQ_MAX);

    if (newProf != workRfProfile || newFreq != workFreqHalfMhz ||
        newWidth != fhssWidthMhz || newSync != syncFreqCnt) {
      const bool gridChanged = (newFreq != workFreqHalfMhz) || (newWidth != fhssWidthMhz);
      if (newFreq != workFreqHalfMhz) {
        if (freqBandIndex(newFreq) != freqBandIndex(workFreqHalfMhz)) specBandIdx = 0xFF;
        prevWorkFreqHalfMhz = workFreqHalfMhz;
      }
      workRfProfile = newProf;
      workFreqHalfMhz = newFreq;
      fhssWidthMhz = newWidth;
      syncFreqCnt = newSync;
      if (gridChanged) {
        for (uint8_t i = 0; i < HOP_MAX_CHANNELS; i++) afhScore[i] = 100;
        afhActiveMask   = 0xFFFF;
        afhSchedGen     = 0;
        afhProposalMask = fullHopGridMask(workFreqHalfMhz, fhssWidthMhz);
        bandCensusReset();   // сетка сменилась — отчёт обследования устарел
      }
      saveSettingsToNvs();
      auxCfgChanged = false;
    }
    if (auxCfgChanged) saveSettingsToNvs();

    if (newProf != currentRfProfile || !rxSyncLocked) {
      const uint16_t targetHalf = selectHopHalf(curHop, workFreqHalfMhz, fhssWidthMhz, afhActiveMask, syncFreqCnt);
      tuneRadio(newProf, targetHalf);
      retuned = true;
    }
  } else if (kind == PKT_KIND_FAST_RC && len == sizeof(FastRcPacket)) {
    FastRcPacket pkt;
    memcpy(&pkt, raw, sizeof(pkt));
    if (pkt.uid != bindUid) {
      rxUidErrors++;
      if (serialCanPrintLine()) {
        const uint32_t uMs = (uint32_t)millis() + (uint32_t)hsOffset;
        Serial.printf("[RX UID] ф:%lu len:%u raw:%02X%02X%02X%02X%02X%02X rssi:%d prb:%d\n",
                      (unsigned long)(uMs % HOP_PERIOD_MS), (unsigned)len,
                      raw[0], raw[1], raw[2], raw[3], raw[4], raw[5], (int)pktRssi,
                      (int)((now - lastProbeEndMs < 60UL) ? 1 : 0));
      }
      resumeRx(); return;
    }
    if (flightEpoch == 0) { rxMicErrors++; resumeRx(); return; } // эпоха полёта ещё не принята — ждём BIND
    if (!verifyPacketTag(raw, FAST_ENC_OFF, FAST_ENC_LEN, FAST_MIC_LEN,
                         pkt.session, pkt.pktCtr, CRYPTO_DOMAIN_DL, flightEpoch)) {
      rxMicErrors++;
      if (rxSyncLocked) afhRateHalf(currentFreqHalfMhz, -35);
      telemFlags |= THREAT_SPOOF;
      resumeRx();
      return;
    }
    if (!acceptRxCounter(pkt.session, pkt.pktCtr, false)) { rxReplayRejects++; resumeRx(); return; }
    decryptPacketBody((uint8_t*)&pkt, FAST_ENC_OFF, FAST_ENC_LEN, pkt.session, pkt.pktCtr,
                      CRYPTO_DOMAIN_DL, flightEpoch);
    cryptoSessionId = pkt.session;
    memcpy(rcChannelsPacked, pkt.rcPayload, 22);
    if (osdSwitchIdx > 0) {
      rxActiveOsdMode = evalOsdModeFromRc(rcChannelsPacked, osdSwitchIdx, osdModeCfg);
    }
    sendCrsfRcChannelsToFc(rcChannelsPacked);
    rxUpdateClockOffset(pkt.txMs, now, len);
  } else {
    rxUidErrors++;
    resumeRx();
    return;
  }

  // Отмечаем реальный RSSI пакета на текущем частотном канале в карте спектра OSD2
  specNoteRxPacket(currentFreqHalfMhz, pktRssi);

  rxBindMode     = false;
  rxSyncLocked   = true;
  windowReceived++;
  lastRxPacketMs = millis();
  lastRssi       = pktRssi;
  lastSnr        = pktSnr;
  packetsThisHop++;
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

  static unsigned long lastIrqPollMs = 0;
  if (!irqFlag && (now - lastIrqPollMs >= 2UL)) {
    lastIrqPollMs = now;
    const uint32_t mask = rxTelemInFlight ? RADIOLIB_LR2021_IRQ_TX_DONE : RADIOLIB_LR2021_IRQ_RX_DONE;
    if (radio.getIrqFlags() & mask) irqFlag = true;
  }

  if (rxTelemInFlight && (now - rxTelemStartMs >= 90UL)) {
    // TX_DONE не пришёл — RX был глух ~90 мс; это даёт серии пропусков (MaxG 3..7)
    if (serialCanPrintLine()) Serial.println("[RX TMO] TX_DONE телеметрии не пришёл за 90 мс");
    radio.standby();
    rxTelemInFlight = false;
    restartRx();
  }

  if (irqFlag) {
    irqFlag = false;
    if (rxTelemInFlight) {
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

  now = millis();
  if (rxBindMode) {
    if (now - lastBindLedMs >= 120UL) {
      lastBindLedMs = now;
      digitalWrite(PIN_LED, !digitalRead(PIN_LED));
    }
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

  const unsigned long sinceRx = (now >= lastRxPacketMs) ? (now - lastRxPacketMs) : 0UL;
  HopGrid grid = buildHopGrid(workFreqHalfMhz, fhssWidthMhz);
  const bool hopTrack = hopTimeValid && (rxSyncLocked || (sinceRx < 2000UL));

#if !IS_TX_NODE
  // Миграция BIND-фразы: переключение ключей одновременно с TX на хопе commitHop.
  // Привязано к часам (hopTimeValid), а не к синхронизации — RX коммитит по
  // расписанию даже при кратковременной потере приёма. До вычисла hopHalf,
  // иначе текущий хоп RX уже слушал бы по старой сетке.
  if (rxPhraseMigPending && hopTimeValid) {
    const uint32_t phHopSeq = ((uint32_t)now + (uint32_t)hsOffset) / HOP_PERIOD_MS;
    if (phHopSeq >= rxPhraseCommitHop) {
      rxPhraseMigPending = false;
      memcpy(bindPhrase, rxPhraseMigPhrase, BIND_PHRASE_LEN);
      bindPhrase[BIND_PHRASE_LEN - 1] = '\0';
      telemFlags &= (uint8_t)~TELEM_FLAG_PHRASE_OK;
      saveSettingsToNvs();
      deriveCryptoSecrets();
      deriveHopPrfKey();
      Serial.printf("[RX PHR] Фраза применена: %s, UID %08lX\n",
                    bindPhrase, (unsigned long)bindUid);
    }
  }
#endif

  if (hopTrack) {
    const uint32_t txNowMs = (uint32_t)now + (uint32_t)hsOffset;
    const uint32_t hopSeq  = txNowMs / HOP_PERIOD_MS;
    const uint16_t hopHalf = selectHopHalf(hopSeq, workFreqHalfMhz, fhssWidthMhz, afhActiveMask, syncFreqCnt);

    if (hopSeq != rxLastHopSeq) {
      const bool hadPrevHop = (rxLastHopSeq != 0xFFFFFFFFu);
      if (hadPrevHop && rxSyncLocked && packetsThisHop == 0 && rxPrevHopHalf != 0) {
        afhRateHalf(rxPrevHopHalf, -18);
      }
      if (afhSchedGen != 0 && (uint16_t)hopSeq == afhSchedHop) {
        afhActiveMask = afhSchedMask ? afhSchedMask : 0xFFFF;
        afhActiveGen  = afhSchedGen;
        afhSchedGen   = 0;
      }
      if (grid.n != rxGridN || workFreqHalfMhz != rxGridCenter || fhssWidthMhz != rxGridWidth) {
        rxGridN = grid.n; rxGridCenter = workFreqHalfMhz; rxGridWidth = fhssWidthMhz;
        for (uint8_t i = 0; i < HOP_MAX_CHANNELS; i++) afhScore[i] = 100;
        afhRecomputeProposal();
      }
      rxLastHopSeq  = hopSeq;
      rxPrevHopHalf = hopHalf;
      if (hadPrevHop) packetsThisHop = 0;
    }

    if (!rxTelemInFlight && hopHalf != currentFreqHalfMhz) {
      const uint32_t trT0 = micros();
      radio.standby();
      currentFreqHalfMhz = 0;
      // Прыжок внутри сетки <=8 МГц: без калибровки — иначе медленный переход
      // накладывается на первый слот хопа и даёт пропуск:1 на каждом чётном хопе
      setRadioFreqHalfMhz(hopHalf, true);
      restartRx();
      const uint32_t trUs = (uint32_t)(micros() - trT0);
      if (trUs > rxTransMaxUs) rxTransMaxUs = trUs;
    }

    if (now - lastRehabMs >= AFH_REHAB_MS) {
      lastRehabMs = now;
      bool changed = false;
      for (uint8_t i = 0; i < HOP_MAX_CHANNELS; i++) {
        if (afhScore[i] < 100) {
          afhScore[i] = (uint8_t)min(100, (int)afhScore[i] + 2);
          changed = true;
        }
      }
      if (changed) afhRecomputeProposal();
    }

    const uint32_t phase = txNowMs % HOP_PERIOD_MS;
    if ((hopSeq & 1u) == 0 &&
        phase >= REV_SEND_OFFSET_MS && phase < REV_SEND_OFFSET_MS + REV_SEND_WINDOW_MS &&
        telemPending && !rxTelemInFlight) {
      sendTelemNow(hopSeq);
      return;
    }

    // Зонд спектра: чётный хоп (TX молчит после REV_WINDOW_START_MS), фаза ПОСЛЕ окна
    // телеметрии [REV_SEND_OFFSET, +REV_SEND_WINDOW) и до конца хопа (guard HOP_END_GUARD_MS).
    // Хопы с отправленной телеметрией НЕ пропускаются — зонд просто идёт позже окна.
    if (specScanEnabled && currentRfProfile == PROF_FAST &&
        (hopSeq & 1u) == 0 &&
        phase >= (REV_SEND_OFFSET_MS + REV_SEND_WINDOW_MS + 1UL) && phase < 239UL &&
        !rxTelemInFlight && specProbedHop != hopSeq) {
      specProbedHop = hopSeq;
      // Возврат радиоприёмника сразу на частоту СЛЕДУЮЩЕГО хопа: переход хопа
      // не потребует повторного standby+setFrequency+restartRx и приёмник будет
      // готов к первому слоту TX (иначе теряется его первый пакет).
      const uint16_t nextHalf = selectHopHalf(hopSeq + 1u, workFreqHalfMhz, fhssWidthMhz,
                                              afhActiveMask, syncFreqCnt);
      if (!specBarrage && bandCensusTarget) bandCensusReset();  // полоса очистилась — отчёт устарел
      if (bandCensusActive) {
        bandCensusStepPoints(nextHalf, 3);
        return;
      }
      if (bandCensusTarget == 0 && bandAutoAllowed && rxSyncLocked && specBarrage &&
          (long)(millis() - bandCensusBlockUntilMs) >= 0) {
        bandCensusStart(workFreqHalfMhz);
        bandCensusStepPoints(nextHalf, 3);
        return;
      }
      specProbeStep(nextHalf, (rxActiveOsdMode == OSD_MODE_2) ? 8 : 4);
      return;
    }
  } else {
    rxLastHopSeq  = 0xFFFFFFFFu;
    rxPrevHopHalf = 0;
    // Когда связь не установлена, но открыт сканер OSD2 и включён Spec Scan — сканируем полосу напрямую!
    if (specScanEnabled && rxActiveOsdMode == OSD_MODE_2 && (now - lastUnlinkProbeMs >= 90UL)) {
      lastUnlinkProbeMs = now;
      specProbeStep(currentFreqHalfMhz, 8);
    }
  }

  if (rxSyncLocked) {
    if (sinceRx >= RX_LOST_SYNC_MS) {
      rxSyncLocked    = false;
      currentLq       = 0;
      lastRescanMs    = now;
      rxRescanDwellMs = 260UL;
      rxRescanStep    = 0;
      digitalWrite(PIN_LED, LOW);
      if (serialCanPrintLine()) Serial.println("[RX] Связь потеряна, поиск...");
    }
  } else if (!hopTrack && (now - lastRescanMs >= rxRescanDwellMs)) {
    lastRescanMs = now;
    const bool      hasPrev = (prevWorkFreqHalfMhz != 0) && (prevWorkFreqHalfMhz != workFreqHalfMhz);
    const RfProfile other   = (workRfProfile == PROF_LR) ? PROF_FAST : PROF_LR;
    SyncPlan sp = buildSyncPlan(grid, workFreqHalfMhz, syncFreqCnt);

    RfProfile profs[36];
    uint16_t  freqs[36];
    uint16_t  dwells[36];
    uint8_t   n = 0;

    for (int8_t i = (int8_t)sp.n - 1; i >= 0 && n < 32; i--) {
      profs[n]  = workRfProfile;
      freqs[n]  = sp.half[i];
      dwells[n] = (sp.n <= 1) ? 1050 : (uint16_t)(sp.n * HOP_PERIOD_MS + 40u);
      n++;
    }
    for (int8_t i = (int8_t)sp.n - 1; i >= 0 && n < 32; i--) {
      profs[n]  = other;
      freqs[n]  = sp.half[i];
      dwells[n] = 320;
      n++;
    }
    profs[n] = PROF_FAST; freqs[n] = BIND_FREQ_LF_HALF_MHZ; dwells[n++] = 120;
    if (FREQ_BANDS[NUM_FREQ_BANDS - 1].enabled) {
      profs[n] = PROF_FAST; freqs[n] = BIND_FREQ_HF_HALF_MHZ; dwells[n++] = 120;
    }
    if (hasPrev && n < 34) {
      profs[n] = workRfProfile; freqs[n] = prevWorkFreqHalfMhz; dwells[n++] = 320;
      profs[n] = other;         freqs[n] = prevWorkFreqHalfMhz; dwells[n++] = 320;
    }
    const FreqBand& wb = FREQ_BANDS[freqBandIndex(workFreqHalfMhz)];
    const uint16_t stepH = (uint16_t)(max((int)fhssWidthMhz, 8) * 2);
    for (uint16_t f = (uint16_t)(wb.minHalfMhz + stepH / 2u); f <= wb.maxHalfMhz && n < 34; f = (uint16_t)(f + stepH)) {
      profs[n] = workRfProfile; freqs[n] = f; dwells[n++] = 280;
      if (n < 35) { profs[n] = other; freqs[n] = f; dwells[n++] = 280; }
    }

    const uint8_t s = rxRescanStep % n;
    tuneRadio(profs[s], freqs[s]);
    rxRescanDwellMs = dwells[s];
    rxRescanStep    = (uint8_t)((s + 1) % n);
    restartRx();
  }
}
#endif

// ==================== USB КОМАНДЫ И КНОПКА BOOT ====================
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
  } else if (strncasecmp(cmd, "scan ", 5) == 0) {
    specScanEnabled = (atoi(cmd + 5) != 0);
    saveSettingsToNvs();
#if IS_TX_NODE
    cmdSyncRepeats = 4;
#else
    if (specScanEnabled) rxAutoMode |= AUTO_MODE_BIT_SCAN;
    else                 rxAutoMode &= (uint8_t)~AUTO_MODE_BIT_SCAN;
#endif
  } else if (strncasecmp(cmd, "osd ", 4) == 0) {
    osdModeCfg   = (uint8_t)constrain(atoi(cmd + 4), (int)OSD_MODE_OFF, (int)OSD_MODE_2);
    osdSwitchIdx = 0;
    saveSettingsToNvs();
#if IS_TX_NODE
    cmdSyncRepeats = 4;
#else
    rxActiveOsdMode = osdModeCfg;
#endif
  }
#if IS_TX_NODE
  else if ((cmd[0] == 'p' || cmd[0] == 'P') && cmd[1] == ' ') {
    queueTxChipPowerDbm((int8_t)atoi(cmd + 2));
  } else if ((cmd[0] == 'f' || cmd[0] == 'F') && cmd[1] == ' ') {
    float fMhz = atof(cmd + 2);
    uint16_t newHalf = (uint16_t)constrain((int)lroundf(fMhz * 2.0f), MIN_FREQ_HALF_MHZ, MAX_FREQ_HALF_MHZ);
    const FreqBand& fband = FREQ_BANDS[freqBandIndex(newHalf)];
    newHalf = constrain(newHalf, fband.minHalfMhz, fband.maxHalfMhz);
    pendingFreqHalfMhz = newHalf;
    pendingProfile     = pendingConfigCmd ? pendingProfile : workRfProfile;
    pendingHopWidthMhz = pendingConfigCmd ? pendingHopWidthMhz : fhssWidthMhz;
    pendingSyncFreqCnt = pendingConfigCmd ? pendingSyncFreqCnt : syncFreqCnt;
    pendingConfigCmd   = true;
    cmdSyncRepeats     = CMD_SYNC_REPEATS;
  } else if ((cmd[0] == 's' || cmd[0] == 'S') && cmd[1] == ' ') {
    pendingSyncFreqCnt = (uint8_t)constrain(atoi(cmd + 2), (int)SYNC_FREQ_MIN, (int)SYNC_FREQ_MAX);
    pendingFreqHalfMhz = pendingConfigCmd ? pendingFreqHalfMhz : workFreqHalfMhz;
    pendingProfile     = pendingConfigCmd ? pendingProfile : workRfProfile;
    pendingHopWidthMhz = pendingConfigCmd ? pendingHopWidthMhz : fhssWidthMhz;
    pendingConfigCmd   = true;
    cmdSyncRepeats     = CMD_SYNC_REPEATS;
  } else if (strncasecmp(cmd, "ar ", 3) == 0) {
    autoRetuneEnabled = (atoi(cmd + 3) != 0);
    saveSettingsToNvs();
    cmdSyncRepeats = 4;
  } else if (strncasecmp(cmd, "alr ", 4) == 0) {
    autoLrMode = (uint8_t)constrain(atoi(cmd + 4), (int)AUTO_LR_OFF, (int)AUTO_LR_BACK);
    if (autoLrMode == AUTO_LR_OFF) autoLrEngaged = false;
    saveSettingsToNvs();
    cmdSyncRepeats = 4;
  } else if (strncasecmp(cmd, "lr ", 3) == 0) {
    autoLrEngaged      = false;
    pendingProfile     = (atoi(cmd + 3) != 0) ? PROF_LR : PROF_FAST;
    pendingFreqHalfMhz = pendingConfigCmd ? pendingFreqHalfMhz : workFreqHalfMhz;
    pendingHopWidthMhz = pendingConfigCmd ? pendingHopWidthMhz : fhssWidthMhz;
    pendingSyncFreqCnt = pendingConfigCmd ? pendingSyncFreqCnt : syncFreqCnt;
    pendingConfigCmd   = true;
    cmdSyncRepeats     = CMD_SYNC_REPEATS;
  } else if (strncasecmp(cmd, "inv ", 4) == 0) {
    setTxCrsfInvert(atoi(cmd + 4) != 0);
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

#if IS_TX_NODE
// Позиция тумблера профиля -> режим: F55/LR жёстко фиксируют профиль и глушат
// автологику; Auto включает авто-даунгрейд в LR при глушении с возвратом (BACK).
static void applyProfileSwitchPos(uint8_t pos) {
  const bool     wantAuto = (pos == PROF_SW_AUTO);
  const uint8_t  newAutoLr = wantAuto ? AUTO_LR_BACK : AUTO_LR_OFF;
  autoLrEngaged = false;
  if (autoLrMode != newAutoLr) {
    autoLrMode = newAutoLr;
    saveSettingsToNvs();
  }
  const RfProfile target = (pos == PROF_SW_LR) ? PROF_LR : PROF_FAST;
  if (workRfProfile == target) return;
  pendingProfile     = target;
  pendingFreqHalfMhz = workFreqHalfMhz;
  pendingHopWidthMhz = fhssWidthMhz;
  pendingSyncFreqCnt = syncFreqCnt;
  pendingConfigCmd   = true;
  cmdSyncRepeats     = CMD_SYNC_REPEATS;
  Serial.printf("[TX PROF] Тумблер профиля: %s\n",
                wantAuto ? "Auto (F55 + AutoLR-Back)" : profileName(target));
}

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
  if (txLuaRefreshCfg) {
    txLuaRefreshCfg = false;
    sendCrsfParamEntry(1);
    sendCrsfParamEntry(5);
    sendCrsfParamEntry(7);
  }
  const uint8_t effOsd = evalOsdModeFromRc(rcChannelsPacked, osdSwitchIdx, osdModeCfg);
  if (osdSwitchIdx > 0 && effOsd != txLastEffOsd) {
    txLastEffOsd = effOsd;
  }
  if (profSwIdx > 0 && !txBindMode) {
    const uint8_t pos = evalProfileSwFromRc(rcChannelsPacked, profSwIdx);
    // при активном pendingConfigCmd позиция не запоминается — повтор на следующем опросе
    if (pos != 0xFF && pos != txLastProfSwPos && !pendingConfigCmd) {
      txLastProfSwPos = pos;
      applyProfileSwitchPos(pos);
    }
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

// ==================== SETUP & LOOP ====================
void setup() {
  setSerialTxBufImpl(Serial, 0);
  Serial.begin(115200);
  setSerialNonBlockingImpl(Serial, 0);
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
  deriveCryptoSecrets();
  cryptoSessionId = esp_random();
  if (cryptoSessionId == 0) cryptoSessionId = 0x4C523230UL;
  deriveHopPrfKey();

#if !IS_TX_NODE
  for (uint8_t i = 0; i < HOP_MAX_CHANNELS; i++) afhScore[i] = 100;
  specInitIfNeeded(workFreqHalfMhz);
  lastRehabMs = millis();
  // Счётчик телеметрии сеется случайным: после перезагрузки RX без TX его откат к нулю
  // TX счёл бы пакет устаревшим реплеем и молчал, пока счётчик RX не догонит старый (часы)
  rxTelemCtr = esp_random() & 0x7FFFFFFFu; // < 2^31: сверка свежести на TX знаковая
  osdInit();
#else
  lastTelemMs      = millis();
  lastTelemDecayMs = millis();
  flightEpoch      = esp_random();
  if (flightEpoch == 0) flightEpoch = 0x464C5930UL;
#endif
  currentRfProfile = workRfProfile;

#if IS_TX_NODE
  cmdSyncRepeats = CMD_SYNC_REPEATS;
  initTxSportUart();
#else
  crsfSerial.begin(CRSF_BAUD_RX_FC, SERIAL_8N1, PIN_UART_RX, PIN_UART_TX);
#endif

  initHardwareWatchdog();

  radio.irqDioNum   = 9;
  radio.tcxoVoltage = RadioLibTCXOVoltage_t::Voltage1V8;
  radio.setRfSwitchTable(rfswitch_dio_pins, rfswitch_table);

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
    radio.setDioFunctionRaw(7, RADIOLIB_LR2021_DIO_FUNCTION_GPIO_OUTPUT_HIGH,
                            RADIOLIB_LR2021_DIO_SLEEP_PULL_UP);
    radio.setCRC(2);
#if IS_TX_NODE
    radio.setOutputPower(clampChipPowerForBand(currentChipDbm));
    digitalWrite(PIN_FAN, (currentPowerIdx >= 3) ? HIGH : LOW);
    attachRadioIrq();
#else
    attachRadioIrq();
    restartRx();
#endif
  }

  Serial.printf("[BOOT] %s ESP32-S3 (KB v%s) | Freq:%.1fM | FHSS:%uM | Sync:%u | Scan:%u | AR:%u | ALR:%u | OSD:%u\n",
                IS_TX_NODE ? "TX" : "RX", FW_VERSION_STR,
                workFreqHalfMhz * 0.5f, fhssWidthMhz, syncFreqCnt,
                specScanEnabled ? 1 : 0, autoRetuneEnabled ? 1 : 0, autoLrMode, osdModeCfg);
}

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
    if (serialCanPrintLine()) {
      const uint8_t effOsd = evalOsdModeFromRc(rcChannelsPacked, osdSwitchIdx, osdModeCfg);
      static uint32_t txPrevWinCtr = 0;
      const uint32_t sentWin = txPktCtr - txPrevWinCtr;
      txPrevWinCtr = txPktCtr;
      Serial.printf("[TX%s] %-4s | %5.1fM | FHSS:%uM/S%u | AFH:%04X/G%u | BEST:%.1f/%uM | OSD:%u | Ctr:%lu Sent:%lu Fail:%lu TLM:%lu(%u%%) TxA:%lu L:%lu M:%lu S:%lu | Pwr:%ddBm | OK:%lu TO:%lu\n",
                    txBindMode ? " BIND" : "", profileName(currentRfProfile), currentFreqHalfMhz * 0.5f,
                    fhssWidthMhz, syncFreqCnt, txActiveMask, txActiveGen,
                    txLastBestHalf * 0.5f, txLastRecWidth, effOsd,
                    (unsigned long)txPktCtr, (unsigned long)sentWin, (unsigned long)txTxStartFailCnt,
                    (unsigned long)txTelemCnt, txTelemLq,
                    (unsigned long)txTelemAnyCnt, (unsigned long)txTelemLenErr,
                    (unsigned long)txTelemMicErr, (unsigned long)txTelemStaleCnt,
                    clampChipPowerForBand(currentChipDbm),
                    (unsigned long)txOkCount, (unsigned long)txTimeoutCnt);
    }
  }
#else
  if (radioOk) updateRxRadioLoop();

  if (now - lastLinkStatMs >= 100UL) {
    lastLinkStatMs = now;
    sendCrsfLinkStatsToFc();
  }

  if (rxActiveOsdMode != OSD_MODE_OFF && !osdIsReady() && now - lastOsdInitRetryMs >= 5000UL) {
    lastOsdInitRetryMs = now;
    osdInit();
  }

  if (osdIsReady() && !rxTelemInFlight) {
    if (rxActiveOsdMode == OSD_MODE_OFF) {
      if (osdPrevDrawnMode != OSD_MODE_OFF) {
        osdPrevDrawnMode = OSD_MODE_OFF;
        osdClearScreen();
      }
    } else {
      uint8_t osdFlags = telemFlags;
      if (specScanEnabled && specBarrage) osdFlags |= THREAT_BARRAGE;
      if (rxSyncLocked && currentLq == 0) {
        if (lqZeroSinceMs == 0)                 lqZeroSinceMs = now;
        else if (now - lqZeroSinceMs >= 2000UL) osdFlags |= THREAT_JAM;
      } else {
        lqZeroSinceMs = 0;
      }
      if (rxSyncLocked && lastRssi < -110.0f) osdFlags |= THREAT_LOW_SNR;
      const uint8_t osdStatus = rxBindMode ? 2 : (rxSyncLocked ? 1 : 0);

      if (osdPrevDrawnMode != rxActiveOsdMode) {
        osdPrevDrawnMode = rxActiveOsdMode;
        osdClearScreen();
        lastOsdFrameMs = 0;
      }
      if (now - lastOsdFrameMs >= OSD_FRAME_PERIOD_MS || osdFlags != osdLastFlags) {
        lastOsdFrameMs = now;
        osdLastFlags   = osdFlags;
        const uint32_t osdT0 = micros();
        osdSyncVideoMode();
        if (rxActiveOsdMode == OSD_MODE_2) osdDrawMode2(osdFlags, rxAutoMode, afhScore);
        else                               osdDrawMode1(osdFlags, osdStatus, rxAutoMode, afhActiveMask, afhActiveGen, rxTelemLq);
        osdRefresh();
        const uint32_t osdUs = (uint32_t)(micros() - osdT0);
        if (osdUs > osdMaxUs) osdMaxUs = osdUs;
        osdDrawCnt++;
      }
    }
  }

  if (now - lastStatsMs >= 1000UL) {
    lastStatsMs = now;
    const uint32_t slotMs   = getSlotIntervalMs();
    const uint32_t airAvgMs = getPacketAirMs(sizeof(FastRcPacket));
    const uint32_t oddCap   = (HOP_PERIOD_MS - HOP_START_GUARD_MS - HOP_END_GUARD_MS - airAvgMs) / slotMs + 1UL;
    const uint32_t evenCap  = (REV_WINDOW_START_MS - HOP_START_GUARD_MS - airAvgMs) / slotMs + 1UL;
    const uint32_t nomPerSec = (oddCap + evenCap) * 2UL;

    if (rxSyncLocked && nomPerSec > 0) {
      const uint32_t totalSent = windowReceived + rxPktGaps;
      const uint32_t denom     = (windowReceived > 0 && totalSent >= (nomPerSec * 7UL) / 10UL) ? totalSent : nomPerSec;
      const uint32_t lq        = (denom > 0) ? ((windowReceived * 100UL + denom / 2UL) / denom) : 0UL;
      currentLq = (lq > 100UL) ? 100 : (uint8_t)lq;
    } else if (!rxSyncLocked) {
      currentLq = 0;
    }
    const uint32_t recWin = windowReceived;
    windowReceived = 0;

    if (serialCanPrintLine()) {
      float instRssi = radioOk ? readInstantRssiDbm() : -127.0f;
      Serial.printf("[RX%s] %-4s | %5.1fM | FHSS:%uM/S%u | AFH:%04X/G%u | LQ:%u%% TLQ:%u%% TSnt:%lu/%lu | BEST:%.1f/%uM | OSD:%u | RSSI:%d Inst:%d SNR:%.1f | CRC:%lu Gp:%u/%u MaxG:%lu Rec:%lu Rej:%lu Uid:%lu Mic:%lu | Proc:%lu Probe:%lu Rest:%lu Tr:%lu Osd:%lu/%lu us\n",
                    rxBindMode ? " BIND" : "", profileName(currentRfProfile), currentFreqHalfMhz * 0.5f,
                    fhssWidthMhz, syncFreqCnt, afhActiveMask, afhActiveGen,
                    currentLq, rxTelemLq,
                    (unsigned long)rxTelemSentCnt, (unsigned long)rxTelemFailCnt,
                    specBestHalf * 0.5f, specRecWidth, rxActiveOsdMode,
                    (int)lastRssi, (int)instRssi, lastSnr,
                    (unsigned long)rxCrcErrors, (unsigned)rxPktGaps, (unsigned)rxGapEvents,
                    (unsigned long)rxGapMax,
                    (unsigned long)recWin, (unsigned long)rxReplayRejects,
                    (unsigned long)rxUidErrors, (unsigned long)rxMicErrors,
                    (unsigned long)rxProcMaxUs, (unsigned long)rxProbeMaxUs,
                    (unsigned long)rxRestartMaxUs, (unsigned long)rxTransMaxUs,
                    (unsigned long)osdMaxUs, (unsigned long)osdDrawCnt);
    }
    rxPktGaps      = 0;
    rxGapEvents    = 0;
    rxGapMax       = 0;
    rxProcMaxUs    = 0;
    rxRestartMaxUs = 0;
    rxTransMaxUs   = 0;
    rxProbeMaxUs   = 0;
    osdMaxUs       = 0;
    osdDrawCnt     = 0;
  }
#endif
}
