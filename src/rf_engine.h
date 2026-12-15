#pragma once
// rf_engine.h — PBKDF2-HMAC-SHA256 (ключ+uid из фразы), AES-128-CCM-64, SipHash-2-4, Smart-FHSS + Sync 1..4,
// анализатор спектра (-90..0 dBm) и компактные экраны OSD1 / OSD2 по центру слева с отступом от края

#include "config.h"
#include "osd_max7456.h"

#include <mbedtls/aes.h>
#include <mbedtls/sha256.h>
#include <mbedtls/md.h>

extern bool radioOk;

template <typename T>
auto setSerialTxBufImpl(T& s, int) -> decltype(s.setTxBufferSize(512), void()) { s.setTxBufferSize(512); }
template <typename T>
void setSerialTxBufImpl(T&, ...) {}

template <typename T>
auto setSerialNonBlockingImpl(T& s, int) -> decltype(s.setTxTimeoutMs(0), void()) { s.setTxTimeoutMs(0); }
template <typename T>
void setSerialNonBlockingImpl(T&, ...) {}

static inline bool serialCanPrintLine() { return Serial.availableForWrite() >= 64; }

template <typename T>
auto readInstantRssiImpl(T& r, int) -> decltype(r.getRSSI(false, true)) { return r.getRSSI(false, true); }
template <typename T>
auto readInstantRssiImpl(T& r, long) -> decltype(r.getRssiInst()) { return r.getRssiInst(); }
template <typename T>
float readInstantRssiImpl(T& r, ...) { return r.getRSSI(); }
inline float readInstantRssiDbm() { return readInstantRssiImpl(radio, 0); }

static inline uint32_t halfMhzToHz(uint16_t halfMhz) { return (uint32_t)halfMhz * 500000UL; }
static inline uint32_t profileBandwidthHz(RfProfile prof) { return (prof == PROF_LR) ? 250000UL : 500000UL; }
static inline uint8_t  profileSpreadingFactor(RfProfile prof) { return (prof == PROF_LR) ? 7 : 6; }
// Знаменатель CR (4/N): Fast — 4/7 против 4/5 (+~1 дБ помехоустойчивости, airtime 47B ~18 мс
// влезает в слот 20 мс); LR — остаётся 4/5, т.к. 4/7 дал бы ~60 мс airtime > слота 48 мс
static inline uint8_t  profileCodingRate(RfProfile prof) { return (prof == PROF_LR) ? 5 : 7; }

static inline uint32_t getPacketAirMs(size_t pktBytes) {
  if (!radioOk) return (currentRfProfile == PROF_LR) ? 58UL : 19UL;
  return (radio.getTimeOnAir((uint16_t)pktBytes) + 999UL) / 1000UL;
}

static inline uint8_t packAutoFlagsLow4() {
  uint8_t m = autoRetuneEnabled ? AUTO_MODE_BIT_RETUNE : 0;
  if (autoLrMode == AUTO_LR_LATCH)     m |= AUTO_MODE_BIT_ALR_LATCH;
  else if (autoLrMode == AUTO_LR_BACK) m |= AUTO_MODE_BIT_ALR_BACK;
  if (specScanEnabled)                 m |= AUTO_MODE_BIT_SCAN;
  return (uint8_t)(m & 0x0Fu);
}

static inline uint8_t packAutoModeWithTlq(uint8_t tlq) {
  if (tlq > 100) tlq = 100;
  return (uint8_t)(packAutoFlagsLow4() | ((tlq & 0x0Fu) << 4));
}

static inline uint8_t packSyncWithTlq(uint8_t syncCnt, uint8_t tlq) {
  if (tlq > 100) tlq = 100;
  return (uint8_t)((syncCnt & 0x0Fu) | (((tlq >> 4) & 0x07u) << 4));
}

static inline uint8_t unpackTlqFromCtrl(uint8_t autoByte, uint8_t syncByte) {
  uint8_t v = (uint8_t)(((autoByte >> 4) & 0x0Fu) | (((syncByte >> 4) & 0x07u) << 4));
  return (v > 100) ? 100 : v;
}

static inline uint8_t packOsdCfgByte() {
  const uint8_t eff = evalOsdModeFromRc(rcChannelsPacked, osdSwitchIdx, osdModeCfg);
  return (uint8_t)((eff & 0x03u) | ((osdSwitchIdx & 0x0Fu) << 2));
}

// ==================== КРИПТОГРАФИЯ (AES-128-CCM-64) И SIPHASH-2-4 ====================
static mbedtls_aes_context aesCtx;
static uint8_t  cryptoKey[CRYPTO_KEY_LEN];
static bool     aesReady  = false;
static uint64_t siphashK0 = 0, siphashK1 = 0;

// PBKDF2-HMAC-SHA256 (RFC 8018), один блок выхода (32 байта): out = U_c,
// где U_1 = HMAC(pw, salt||BE32(1)), U_j = HMAC(pw, U_{j-1}). Цепочка HMAC
// последовательна — распараллеливание и «пропуск итераций» невозможны.
static inline void pbkdf2Sha256Block(const uint8_t* pw, size_t pwLen,
                                     const uint8_t* salt, size_t saltLen,
                                     uint32_t iters, uint8_t out[32]) {
  mbedtls_md_context_t ctx;
  const mbedtls_md_info_t* md = mbedtls_md_info_from_type(MBEDTLS_MD_SHA256);
  mbedtls_md_init(&ctx);
  mbedtls_md_setup(&ctx, md, 1); // 1 = HMAC-режим
  uint8_t a[32];
  static const uint8_t be4One[4] = { 0, 0, 0, 1 };
  mbedtls_md_hmac_starts(&ctx, pw, pwLen);
  mbedtls_md_hmac_update(&ctx, salt, saltLen);
  mbedtls_md_hmac_update(&ctx, be4One, 4);
  mbedtls_md_hmac_finish(&ctx, a);                    // U1
  for (uint32_t i = 1; i < iters; i++) {              // U2..Uc
    mbedtls_md_hmac_reset(&ctx);
    mbedtls_md_hmac_update(&ctx, a, 32);
    mbedtls_md_hmac_finish(&ctx, a);
    if ((i & 0x3FFu) == 0) esp_task_wdt_reset();      // страховка, если WDT уже активен
  }
  mbedtls_md_free(&ctx);
  memcpy(out, a, 32);
}

// Единый вывод секрета сети: PBKDF2(фраза, соль-v2, KDF_PBKDF2_ITERS) ->
// cryptoKey[0..15] (AES-128) и bindUid = BE32(out[16..19]). uid открыт в эфире,
// поэтому он обязан быть производным от растянутого секрета — иначе перебор
// фразы сводился бы к дешёвой сверке быстрым FNV-хэшем в обход PBKDF2.
// Соль «-v2» отделяет схему от старой (однократный SHA-256): узлы со старой прошивкой
// не свяжутся (у них другой uid и ключ) — обновлять TX и RX одновременно.
static inline void deriveCryptoSecrets() {
  const unsigned long t0 = millis();
  uint8_t out[32];
  static const char salt[] = "LR2021-LINK-AES128-v2";
  pbkdf2Sha256Block((const uint8_t*)bindPhrase, strlen(bindPhrase),
                    (const uint8_t*)salt, sizeof(salt) - 1,
                    KDF_PBKDF2_ITERS, out);
  memcpy(cryptoKey, out, CRYPTO_KEY_LEN);
  const uint32_t uid = ((uint32_t)out[16] << 24) | ((uint32_t)out[17] << 16) |
                       ((uint32_t)out[18] << 8)  |  (uint32_t)out[19];
  bindUid = (uid != 0) ? uid : 0x4A91C7E2UL;
  mbedtls_aes_init(&aesCtx);
  aesReady = (mbedtls_aes_setkey_enc(&aesCtx, cryptoKey, CRYPTO_KEY_LEN * 8) == 0);
  Serial.printf("[CRYPTO] PBKDF2-HMAC-SHA256 iters:%u time:%lums AES-128: %s uid:%08lX\n",
                (unsigned)KDF_PBKDF2_ITERS, millis() - t0,
                aesReady ? "OK" : "ОШИБКА", (unsigned long)bindUid);
}

static inline void aesEncryptBlock(const uint8_t in[16], uint8_t out[16]) {
  uint8_t tmp[16];
  memcpy(tmp, in, 16);
  mbedtls_aes_crypt_ecb(&aesCtx, ESP_AES_ENCRYPT, tmp, out);
}

static inline uint64_t rotl64(uint64_t x, int b) { return (x << b) | (x >> (64 - b)); }

static inline void sipRound(uint64_t& v0, uint64_t& v1, uint64_t& v2, uint64_t& v3) {
  v0 += v1; v1 = rotl64(v1, 13); v1 ^= v0; v0 = rotl64(v0, 32);
  v2 += v3; v3 = rotl64(v3, 16); v3 ^= v2;
  v0 += v3; v3 = rotl64(v3, 21); v3 ^= v0;
  v2 += v1; v1 = rotl64(v1, 17); v1 ^= v2; v2 = rotl64(v2, 32);
}

static inline uint64_t siphash24(const uint8_t* in, size_t len, uint64_t k0, uint64_t k1) {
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

static inline void deriveHopPrfKey() {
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

static inline uint32_t hopPrf32(uint32_t hopSeq) {
  uint8_t msg[13];
  putBe32(&msg[0], hopSeq);
  putBe32(&msg[4], bindUid);
  putBe32(&msg[8], cryptoSessionId);
  msg[12] = 0x5A;
  return (uint32_t)(siphash24(msg, sizeof(msg), siphashK0, siphashK1) & 0xFFFFFFFFu);
}

// Эпоха = номер полёта (flightEpoch): случайное число, выбранное TX один раз на старте.
// Постоянна в течение полёта; BIND запечатывается с эпохой 0 (RX ещё не знает эпоху).
// Пакет другой эпохи (прошлый полёт) не верифицируется и не расшифровывается.
static inline void makeNonce13(uint8_t nonce[13], uint32_t session, uint32_t pktCtr,
                               uint8_t domain, uint32_t epoch) {
  putBe32(&nonce[0], session);
  putBe32(&nonce[4], pktCtr);
  nonce[8] = domain;
  putBe32(&nonce[9], epoch);
}

static inline void ccmCtrBlock(const uint8_t nonce[13], uint16_t counter, uint8_t out[16]) {
  uint8_t a[16];
  a[0] = 0x01;
  memcpy(&a[1], nonce, 13);
  a[14] = (uint8_t)(counter >> 8);
  a[15] = (uint8_t)counter;
  aesEncryptBlock(a, out);
}

static inline void ccmXorBody(uint8_t* data, size_t len, const uint8_t nonce[13]) {
  uint8_t s[16];
  uint16_t ctr = 1;
  size_t off = 0;
  while (off < len) {
    ccmCtrBlock(nonce, ctr++, s);
    size_t n = (len - off > 16) ? 16 : (len - off);
    for (size_t i = 0; i < n; i++) data[off + i] ^= s[i];
    off += n;
  }
}

static inline void ccmMacFeed(uint8_t x[16], const uint8_t* data, size_t len) {
  size_t off = 0;
  while (off < len) {
    uint8_t blk[16] = {0};
    size_t n = (len - off > 16) ? 16 : (len - off);
    memcpy(blk, data + off, n);
    for (int j = 0; j < 16; j++) x[j] ^= blk[j];
    aesEncryptBlock(x, x);
    off += n;
  }
}

static inline void ccmComputeTag(const uint8_t* hdr, size_t aLen, const uint8_t* body, size_t bLen,
                                 const uint8_t nonce[13], uint8_t tag[CRYPTO_TAG_LEN]) {
  uint8_t x[16], b0[16];
  b0[0] = 0x59;
  memcpy(&b0[1], nonce, 13);
  b0[14] = (uint8_t)(bLen >> 8);
  b0[15] = (uint8_t)bLen;
  aesEncryptBlock(b0, x);
  if (aLen > 0 && aLen <= 14) {
    uint8_t ab[16] = {0};
    ab[1] = (uint8_t)aLen;
    memcpy(&ab[2], hdr, aLen);
    ccmMacFeed(x, ab, 16);
  }
  ccmMacFeed(x, body, bLen);
  uint8_t s0[16];
  ccmCtrBlock(nonce, 0, s0);
  for (size_t i = 0; i < CRYPTO_TAG_LEN; i++) tag[i] = x[i] ^ s0[i];
}

static inline void sealPacket(uint8_t* buf, size_t encOff, size_t encLen, size_t micOff,
                              uint32_t session, uint32_t ctr, uint8_t domain, uint32_t epoch) {
  if (!aesReady) { memset(buf + micOff, 0, CRYPTO_TAG_LEN); return; }
  uint8_t nonce[13];
  makeNonce13(nonce, session, ctr, domain, epoch);
  ccmXorBody(buf + encOff, encLen, nonce);
  ccmComputeTag(buf, encOff, buf + encOff, encLen, nonce, buf + micOff);
}

static inline bool verifyPacketTag(const uint8_t* buf, size_t encOff, size_t encLen, size_t micOff,
                                   uint32_t session, uint32_t ctr, uint8_t domain, uint32_t epoch) {
  if (!aesReady) return false;
  uint8_t nonce[13], tag[CRYPTO_TAG_LEN];
  makeNonce13(nonce, session, ctr, domain, epoch);
  ccmComputeTag(buf, encOff, buf + encOff, encLen, nonce, tag);
  uint8_t diff = 0;
  for (size_t i = 0; i < CRYPTO_TAG_LEN; i++) diff |= (uint8_t)(tag[i] ^ buf[micOff + i]);
  return diff == 0;
}

static inline void decryptPacketBody(uint8_t* buf, size_t encOff, size_t encLen,
                                     uint32_t session, uint32_t ctr, uint8_t domain, uint32_t epoch) {
  uint8_t nonce[13];
  makeNonce13(nonce, session, ctr, domain, epoch);
  ccmXorBody(buf + encOff, encLen, nonce);
}

// ==================== СЕТКА SMART-FHSS И ОПОРНЫЕ ЧАСТОТЫ СИНХРОНИЗАЦИИ (1..4) ====================
struct HopGrid {
  uint16_t half[HOP_MAX_CHANNELS];
  uint8_t  n;
};

static inline HopGrid buildHopGrid(uint16_t centerHalf, uint8_t widthMhz) {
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

static inline uint16_t fullHopGridMask(uint16_t centerHalf, uint8_t widthMhz) {
  HopGrid g = buildHopGrid(centerHalf, widthMhz);
  return (g.n >= HOP_MAX_CHANNELS) ? 0xFFFFu : (uint16_t)((1u << g.n) - 1u);
}

struct SyncPlan {
  uint16_t half[SYNC_FREQ_MAX];
  uint8_t  gridIdx[SYNC_FREQ_MAX];
  uint8_t  n;
};

static inline SyncPlan buildSyncPlan(const HopGrid& g, uint16_t centerHalf, uint8_t reqCount) {
  SyncPlan sp = {};
  if (g.n == 0) return sp;
  uint8_t k = (uint8_t)constrain((int)reqCount, (int)SYNC_FREQ_MIN, (int)SYNC_FREQ_MAX);
  if (k > g.n) k = g.n;
  if (k <= 1) {
    uint8_t best = 0;
    uint16_t bestDiff = 0xFFFFu;
    for (uint8_t i = 0; i < g.n; i++) {
      uint16_t d = (g.half[i] > centerHalf) ? (g.half[i] - centerHalf) : (centerHalf - g.half[i]);
      if (d < bestDiff) { bestDiff = d; best = i; }
    }
    sp.gridIdx[0] = best;
    sp.half[0]    = g.half[best];
    sp.n          = 1;
    return sp;
  }
  for (uint8_t i = 0; i < k; i++) {
    uint8_t idx = (uint8_t)(((uint32_t)i * (g.n - 1) + (k - 1) / 2) / (k - 1));
    if (sp.n == 0 || sp.gridIdx[sp.n - 1] != idx) {
      sp.gridIdx[sp.n] = idx;
      sp.half[sp.n]    = g.half[idx];
      sp.n++;
    }
  }
  return sp;
}

static inline uint8_t selectHopGridIdx(const HopGrid& g, uint32_t hopSeq, uint16_t centerHalf,
                                       uint16_t mask, uint8_t syncCnt, uint8_t prevIdx) {
  if ((hopSeq & (SYNC_HOP_PERIOD - 1u)) == (SYNC_HOP_PERIOD - 1u)) {
    SyncPlan sp = buildSyncPlan(g, centerHalf, syncCnt);
    uint8_t cleanSync[SYNC_FREQ_MAX];
    uint8_t cs = 0;
    for (uint8_t i = 0; i < sp.n; i++) {
      if ((mask >> sp.gridIdx[i]) & 1u) cleanSync[cs++] = sp.gridIdx[i];
    }
    if (cs > 0) return cleanSync[(hopSeq / SYNC_HOP_PERIOD) % cs];
  }
  uint8_t cl[HOP_MAX_CHANNELS];
  uint8_t m = 0;
  for (uint8_t i = 0; i < g.n; i++) if ((mask >> i) & 1u) cl[m++] = i;
  if (m == 0) for (uint8_t i = 0; i < g.n; i++) cl[m++] = i;
  uint8_t k = (uint8_t)(hopPrf32(hopSeq) % m);
  if (m > 2 && prevIdx < g.n) {
    for (uint8_t t = 0; t < m; t++) {
      int d = (int)cl[k] - (int)prevIdx;
      if (d < 0) d = -d;
      if (d >= 2) break;
      k = (uint8_t)((k + 1) % m);
    }
  }
  return cl[k];
}

static inline uint16_t selectHopHalf(uint32_t hopSeq, uint16_t centerHalf, uint8_t widthMhz,
                                     uint16_t mask, uint8_t syncCnt) {
  HopGrid g = buildHopGrid(centerHalf, widthMhz);
  if (g.n == 0) return centerHalf;
  const uint32_t prevSeq = hopSeq ? (hopSeq - 1u) : 0xFFFFFFFFu;
  const uint8_t  prevIdx = selectHopGridIdx(g, prevSeq, centerHalf, mask, syncCnt, 0xFFu);
  const uint8_t  curIdx  = selectHopGridIdx(g, hopSeq, centerHalf, mask, syncCnt, prevIdx);
  return g.half[curIdx];
}

// ==================== АНАЛИЗАТОР СПЕКТРА (-90..0 dBm) И ЭКРАНЫ OSD1 / OSD2 ====================
#if !IS_TX_NODE
// Отступ слева от края экрана (2 символа = 24 пикс., защита от оверскана мониторов/очков)
static constexpr uint8_t OSD_MARGIN_X = 2;

static int8_t   specNoiseDbm[SPEC_MAX_BINS];
static int8_t   specLinkDbm[SPEC_MAX_BINS];
static uint8_t  specBandIdx   = 0xFF;
static uint16_t specCount     = 0;
static uint8_t  specStepU     = 4;      // единицы 250 кГц: 1..16 = 0.25..4 МГц
static uint16_t specCursor    = 0;
static uint8_t  specSweeps    = 0;
static uint16_t specBestHalf  = 0;
static uint8_t  specRecWidth  = DEFAULT_HOP_WIDTH_MHZ;
static bool     specBarrage   = false;
static int8_t   specJamThrDbm = JAM_THR_DBM[JAM_THR_DEFAULT_IDX]; // критерий зашумления (из Lua через CTRL)
static bool     bandAutoAllowed = true;  // разрешена ли RX автомиграция внутри полосы (бит 0x80 CTRL)

static inline void specInitIfNeeded(uint16_t workHalf) {
  const uint8_t bIdx = freqBandIndex(workHalf);
  if (bIdx == specBandIdx && specCount > 0) return;
  specBandIdx = bIdx;
  const FreqBand& b = FREQ_BANDS[bIdx];
  const uint32_t spanQ = (uint32_t)(b.maxHalfMhz - b.minHalfMhz) * 2u;  // в единицах 250 кГц
  uint8_t  stepU = specStepUnitsFromIdx(specStepIdx);
  uint32_t cnt   = (spanQ / stepU) + 1u;
  while (cnt > SPEC_MAX_BINS) {   // страховка: шаг удваиваем, пока карта не влезет
    stepU = (uint8_t)(stepU * 2u);
    cnt   = (spanQ / stepU) + 1u;
  }
  specStepU    = stepU;
  specCount    = (uint16_t)cnt;
  specCursor   = 0;
  specSweeps   = 0;
  specBestHalf = 0;
  specRecWidth = constrain(fhssWidthMhz, HOP_MIN_WIDTH_MHZ, b.maxHopWidthMhz);
  specBarrage  = false;
  for (uint16_t i = 0; i < SPEC_MAX_BINS; i++) {
    specNoiseDbm[i] = -105;
    specLinkDbm[i]  = -110;
  }
}

// Частота центра бина в кГц (сетка 0.25..4 МГц, недостижимая для целых half-MHz)
static inline uint32_t specBinToKhz(uint16_t bin) {
  return (uint32_t)FREQ_BANDS[specBandIdx].minHalfMhz * 500u +
         (uint32_t)bin * (uint32_t)specStepU * 250u;
}

static inline int16_t specHalfToBin(uint16_t half) {
  const FreqBand& b = FREQ_BANDS[specBandIdx];
  if (half < b.minHalfMhz || half > b.maxHalfMhz || specCount == 0) return -1;
  const uint32_t stepK = (uint32_t)specStepU * 250u;
  const uint32_t baseK = (uint32_t)b.minHalfMhz * 500u;
  const uint32_t khz   = (uint32_t)half * 500u;
  uint32_t idx = (khz - baseK + stepK / 2u) / stepK;
  if (idx >= specCount) idx = (uint32_t)specCount - 1u;
  return (int16_t)idx;
}

static inline void specRecordSample(uint16_t bin, float rssiDbm) {
  if (bin >= specCount) return;
  int r = constrain((int)rssiDbm, -115, 0);
  int prev = specNoiseDbm[bin];
  specNoiseDbm[bin] = (int8_t)((r > prev) ? ((prev + r * 2) / 3) : ((prev * 3 + r) / 4));
  if (specLinkDbm[bin] > -110) specLinkDbm[bin] = (int8_t)max(-110, (int)specLinkDbm[bin] - 3);
}

static inline void specNoteRxPacket(uint16_t halfMhz, float pktRssi) {
  specInitIfNeeded(workFreqHalfMhz);
  const int16_t b = specHalfToBin(halfMhz);
  if (b < 0) return;
  specLinkDbm[b] = (int8_t)constrain((int)pktRssi, -110, 0);
}

static inline int8_t specEffectiveNoiseDbm(uint16_t bin, const HopGrid& g, const uint8_t afhScore[HOP_MAX_CHANNELS]) {
  int8_t v = specNoiseDbm[bin];
  const uint32_t bh = specBinToKhz(bin);
  const uint32_t halfStepK = (uint32_t)specStepU * 125u;   // половина шага в кГц
  for (uint8_t i = 0; i < g.n; i++) {
    const uint32_t gh   = (uint32_t)g.half[i] * 500u;
    const uint32_t diff = (gh > bh) ? (gh - bh) : (bh - gh);
    if (diff <= halfStepK && afhScore[i] < AFH_BLOCK_THRESHOLD) {
      int pen = -35 - ((int)afhScore[i]);
      if (v < pen) v = (int8_t)constrain(pen, -85, -35);
    }
  }
  return v;
}

static inline void specRecomputeBest(uint16_t workHalf, const uint8_t afhScore[HOP_MAX_CHANNELS]) {
  specInitIfNeeded(workHalf);
  if (specCount < 3) return;
  const FreqBand& band = FREQ_BANDS[specBandIdx];
  HopGrid g = buildHopGrid(workHalf, fhssWidthMhz);

  int minDbm = 0;
  uint16_t noisyBins = 0;
  static int8_t eff[SPEC_MAX_BINS];
  const uint32_t stepK = (uint32_t)specStepU * 250u;
  for (uint16_t i = 0; i < specCount; i++) {
    eff[i] = specEffectiveNoiseDbm(i, g, afhScore);
    if (i == 0 || eff[i] < minDbm) minDbm = eff[i];
    if (eff[i] > specJamThrDbm) noisyBins++;
  }
  const int cleanThr = max(minDbm + 10, -86);
  const uint8_t coreMhz = (band.maxHopWidthMhz < 8) ? band.maxHopWidthMhz : 8;
  uint16_t coreBins = (uint16_t)((coreMhz * 2000u) / stepK + 1u);
  if (coreBins > specCount) coreBins = specCount;
  if (coreBins < 2) coreBins = 2;

  int bestMetric = 100000;
  uint16_t bestStart = 0;
  int bestAvg = 0;
  for (uint16_t s = 0; s + coreBins <= specCount; s++) {
    int sum = 0, pk = -128;
    for (uint16_t k = 0; k < coreBins; k++) {
      int v = eff[s + k];
      sum += v;
      if (v > pk) pk = v;
    }
    int avg = sum / (int)coreBins;
    int metric = avg * 2 + pk;
    if (metric < bestMetric) {
      bestMetric = metric;
      bestStart  = s;
      bestAvg    = avg;
    }
  }

  uint16_t lo = bestStart;
  uint16_t hi = (uint16_t)(bestStart + coreBins - 1u);
  const uint16_t maxBins = (uint16_t)((band.maxHopWidthMhz * 2000u) / stepK + 1u);
  while ((hi - lo + 1u) < maxBins) {
    bool canLo = (lo > 0) && (eff[lo - 1] <= cleanThr);
    bool canHi = (hi + 1u < specCount) && (eff[hi + 1] <= cleanThr);
    if (!canLo && !canHi) break;
    if (canLo && (!canHi || eff[lo - 1] <= eff[hi + 1])) lo--;
    else hi++;
    if ((hi - lo + 1u) >= maxBins) break;
  }

  const uint16_t loHalf = (uint16_t)(specBinToKhz(lo) / 500u);
  const uint16_t hiHalf = (uint16_t)(specBinToKhz(hi) / 500u);
  uint16_t centerHalf = (uint16_t)(((loHalf + hiHalf) / 2u) & ~1u);
  centerHalf = constrain(centerHalf, band.minHalfMhz, band.maxHalfMhz);
  uint8_t recW = (uint8_t)((hiHalf - loHalf) / 2u);
  const uint8_t minRec = (band.maxHopWidthMhz >= 6) ? 6 : HOP_MIN_WIDTH_MHZ;
  recW = (uint8_t)constrain((int)recW, (int)minRec, (int)band.maxHopWidthMhz);

  specBestHalf = centerHalf;
  specRecWidth = recW;
  specBarrage  = ((uint32_t)noisyBins * 100u >= (uint32_t)specCount * 65u) || (bestAvg > specJamThrDbm);
}

// Автомиграция внутри полосы: по спектрокарте найти ближайший чистый под-диапазон
// в пределах текущей полосы (окно = текущая ширина FHSS). Кандидаты обходятся
// наружу от текущей позиции шагом в половину окна; критерий чистоты — среднее
// в окне и пик не выше порога Lua «Jam Thr» (+8 dB запас на пик). Минимальный
// перенос — половина окна (в half-MHz численно равна ширине).
// Возвращает центр в half-MHz или 0, если чистого под-диапазона нет.
static uint16_t specFindNearestCleanCenter(uint16_t workHalf, const uint8_t afhScore[HOP_MAX_CHANNELS]) {
  specInitIfNeeded(workHalf);
  if (specCount < 3) return 0;
  const FreqBand& band = FREQ_BANDS[specBandIdx];
  const uint32_t stepK = (uint32_t)specStepU * 250u;
  const uint16_t winBins = (uint16_t)((fhssWidthMhz * 2000u + stepK - 1u) / stepK + 1u);
  if (winBins < 2u || (uint32_t)winBins + 1u > (uint32_t)specCount) return 0;

  HopGrid g = buildHopGrid(workHalf, fhssWidthMhz);
  static int8_t eff[SPEC_MAX_BINS];
  for (uint16_t i = 0; i < specCount; i++) eff[i] = specEffectiveNoiseDbm(i, g, afhScore);

  const int32_t maxStart = (int32_t)specCount - (int32_t)winBins;
  int32_t curStart = (int32_t)specHalfToBin(workHalf) - (int32_t)(winBins / 2u);
  if (curStart < 0) curStart = 0;
  if (curStart > maxStart) curStart = maxStart;
  const int32_t stepBins = (winBins > 2u) ? (int32_t)(winBins / 2u) : 1;
  const int32_t minMove  = (int32_t)fhssWidthMhz;  // половина окна в half-MHz

  const int32_t limUp = maxStart - curStart;
  const int32_t lim   = (limUp > curStart) ? limUp : curStart;
  for (int32_t off = stepBins; off <= lim + stepBins; off += stepBins) {
    for (uint8_t sgn = 0; sgn < 2; sgn++) {
      const int32_t s = (sgn == 0) ? (curStart + off) : (curStart - off);
      if (s < 0 || s > maxStart) continue;
      uint16_t cHalf = (uint16_t)(specBinToKhz((uint16_t)s + (uint16_t)(winBins / 2u)) / 500u) & ~1u;
      const int32_t diff = (int32_t)cHalf - (int32_t)workHalf;
      if ((diff < 0 ? -diff : diff) < minMove) continue;
      int    sum = 0;
      int8_t pk  = -128;
      for (uint16_t k = 0; k < winBins; k++) {
        const int v = eff[(uint16_t)s + k];
        sum += v;
        if (v > pk) pk = (int8_t)v;
      }
      if (sum / (int)winBins > (int)specJamThrDbm || (int)pk > (int)specJamThrDbm + 8) continue;
      if (cHalf < band.minHalfMhz) cHalf = band.minHalfMhz;
      if (cHalf > band.maxHalfMhz) cHalf = band.maxHalfMhz;
      return cHalf;
    }
  }
  return 0;
}

// Вывод строки с отступом слева OSD_MARGIN_X и выравниванием по ширине блока
static inline void osdWriteIndented(uint8_t row, const char* text, uint8_t width) {
  char buf[31];
  const uint8_t maxW = (uint8_t)(OSD_CHARS_PER_LINE - OSD_MARGIN_X - 1u);
  if (width > maxW) width = maxW;
  size_t l = strlen(text);
  if (l > width) l = width;
  memcpy(buf, text, l);
  while (l < width) buf[l++] = ' ';
  buf[width] = '\0';
  osdWrite(OSD_MARGIN_X, row, buf);
}

// Горизонтальный столбик OSD1: 7 ячеек (на 30% уже прежних 10), percent 0..100.
// С кастомными глифами — графика: сплошной блок (FILL) / тонкий трек (TRACK);
// без них (NVM не перезаписана) — ASCII '#' заполнено, '.' пусто.
static inline void osdMakeHBar(char out[8], uint8_t percent) {
  const uint8_t filled = (uint8_t)(((uint16_t)constrain((int)percent, 0, 100) * 7u + 50u) / 100u);
  const bool    custom = osdHasCustomGlyphs();
  for (uint8_t i = 0; i < 7u; i++) {
    if (i < filled) out[i] = custom ? (char)OSD_SYM_HBAR_FILL  : '#';
    else            out[i] = custom ? (char)OSD_SYM_HBAR_TRACK : '.';
  }
  out[7] = '\0';
}

// OSD1: по центру слева с отступом 2 символа (7 строк × 18 симв. — компактность на 30%;
// TLQ/RSSI/SNR — графические горизонтальные столбики 7 ячеек со значением справа)
static inline void osdDrawMode1(uint8_t osdFlags, uint8_t osdStatus, uint8_t rxAutoMode,
                                uint16_t afhMask, uint8_t afhGen, uint8_t telemLq) {
  (void)afhGen;
  const uint8_t totalRows = osdGetRowsCount();
  const uint8_t y0 = (totalRows > 7u) ? (uint8_t)((totalRows - 7u) / 2u) : 0u;
  char raw[28];
  char bar[8];

  const char* stStr = (osdStatus == 2) ? "BND" : ((osdStatus == 1) ? "LNK" : "SCN");
  snprintf(raw, sizeof(raw), "%s %s %s%s%s",
           stStr, profileName(currentRfProfile),
           (rxAutoMode & AUTO_MODE_BIT_RETUNE) ? "AR " : "",
           (rxAutoMode & (AUTO_MODE_BIT_ALR_LATCH | AUTO_MODE_BIT_ALR_BACK)) ? "AL " : "",
           (rxAutoMode & AUTO_MODE_BIT_SCAN) ? "SC" : "");
  osdWriteIndented((uint8_t)(y0 + 0u), raw, 18);

  snprintf(raw, sizeof(raw), "FRQ:%5.1f FH:%u/%u", workFreqHalfMhz * 0.5f, fhssWidthMhz, syncFreqCnt);
  osdWriteIndented((uint8_t)(y0 + 1u), raw, 18);

  const uint8_t tlqShow = (osdStatus == 1) ? telemLq : 0u;
  osdMakeHBar(bar, tlqShow);
  snprintf(raw, sizeof(raw), "TLQ [%s] %3u%%", bar, (unsigned)tlqShow);
  osdWriteIndented((uint8_t)(y0 + 2u), raw, 18);

  // RSSI: шкала -100..0 дБм (0 дБм — полный столбик, -100 дБм и хуже — пустой)
  {
    const int rPct = constrain((int)lastRssi + 100, 0, 100);
    osdMakeHBar(bar, (uint8_t)rPct);
    snprintf(raw, sizeof(raw), "RSS [%s] %4d", bar, (int)lastRssi);
  }
  osdWriteIndented((uint8_t)(y0 + 3u), raw, 18);

  // SNR: шкала -10..+14 дБ
  {
    const int sPct = constrain((int)((lastSnr + 10.0f) * 100.0f / 24.0f), 0, 100);
    osdMakeHBar(bar, (uint8_t)sPct);
    snprintf(raw, sizeof(raw), "SNR [%s] %4.1f", bar, lastSnr);
  }
  osdWriteIndented((uint8_t)(y0 + 4u), raw, 18);

  if (!(rxAutoMode & AUTO_MODE_BIT_SCAN)) {
    snprintf(raw, sizeof(raw), "BEST:SCAN OFF");
  } else if (specBestHalf == 0) {
    snprintf(raw, sizeof(raw), "BEST:SCANNING");
  } else {
    snprintf(raw, sizeof(raw), "BEST:%5.1f R:%2uM", specBestHalf * 0.5f, specRecWidth);
  }
  osdWriteIndented((uint8_t)(y0 + 5u), raw, 18);

  char thr[16] = {0};
  int n = 0;
  if (osdFlags & THREAT_BARRAGE) n += snprintf(thr + n, sizeof(thr) - n, "BRG ");
  if (osdFlags & THREAT_JAM)     n += snprintf(thr + n, sizeof(thr) - n, "JAM ");
  if (osdFlags & THREAT_SPOOF)   n += snprintf(thr + n, sizeof(thr) - n, "SPF ");
  if (osdFlags & THREAT_LOW_SNR) n += snprintf(thr + n, sizeof(thr) - n, "LOW");
  if (n == 0) {
    snprintf(raw, sizeof(raw), "AFH:%04X LQ:%3u%%", afhMask, currentLq);
  } else {
    snprintf(raw, sizeof(raw), "! %s!", thr);
  }
  osdWriteIndented((uint8_t)(y0 + 6u), raw, 18);
}

// OSD2: уменьшенный на 30% по ширине анализатор спектра (13 столбиков + 4 симв. шкалы = 17 симв. ширины),
// расположен по центру слева с отступом OSD_MARGIN_X = 2; шкала -90..0 dBm, сетка частот 270..330 МГц (шаг 5 МГц)
static inline void osdDrawMode2(uint8_t osdFlags, uint8_t rxAutoMode, const uint8_t afhScore[HOP_MAX_CHANNELS]) {
  specInitIfNeeded(workFreqHalfMhz);
  const uint8_t totalRows = osdGetRowsCount();
  const uint8_t y0 = (totalRows > 7u) ? (uint8_t)((totalRows - 7u) / 2u) : 0u;
  const FreqBand& band = FREQ_BANDS[specBandIdx];
  const unsigned bMin = band.minHalfMhz / 2u;
  const unsigned bMax = band.maxHalfMhz / 2u;
  const unsigned bMid = (bMin + bMax) / 2u;
  const unsigned bSpan = (bMax > bMin) ? (bMax - bMin) : 60u;
  const bool customOk = osdHasCustomGlyphs();
  char raw[28];

  // Строка 0: Лучшая чистая частота BEST и ширина REC
  if (!(rxAutoMode & AUTO_MODE_BIT_SCAN)) {
    snprintf(raw, sizeof(raw), "%u-%uM [OFF]", bMin, bMax);
  } else if (specBestHalf == 0) {
    snprintf(raw, sizeof(raw), "SCAN %3u/%3u LQ:%u", (unsigned)specCursor, (unsigned)specCount, currentLq);
  } else {
    snprintf(raw, sizeof(raw), "BST:%5.1fM R:%2uM", specBestHalf * 0.5f, specRecWidth);
  }
  osdWriteIndented((uint8_t)(y0 + 0u), raw, 18);

  // 13 столбиков (на 270..330 МГц — ровно по 5 МГц на столбик: 270, 275, ..., 330 МГц)
  static constexpr uint8_t COLS = 13;
  HopGrid g = buildHopGrid(workFreqHalfMhz, fhssWidthMhz);
  uint8_t barPx[COLS];
  int peakDbm = -120;

  for (uint8_t c = 0; c < COLS; c++) {
    uint16_t b0 = (uint16_t)(((uint32_t)c * specCount) / COLS);
    uint16_t b1 = (uint16_t)(((uint32_t)(c + 1u) * specCount) / COLS);
    if (b1 <= b0) b1 = (uint16_t)(b0 + 1u);
    int pk = -115;
    for (uint16_t b = b0; b < b1 && b < specCount; b++) {
      int vn = specEffectiveNoiseDbm(b, g, afhScore);
      int vl = specLinkDbm[b];
      int v  = (vl > vn) ? vl : vn;
      if (v > pk) pk = v;
    }
    if (pk > peakDbm) peakDbm = pk;
    int px = 0;
    if (pk <= -90) {
      px = (pk > -104) ? 1 : 0;
    } else if (pk >= 0) {
      px = 54;
    } else {
      px = ((pk + 90) * 54 + 45) / 90;
      if (px < 2) px = 2;
    }
    barPx[c] = (uint8_t)constrain(px, 0, 54);
  }

  static const char* const yTags[3] = { "  0", "-30", "-60" };
  for (uint8_t r = 0; r < 3; r++) {
    char line[22];
    memcpy(line, yTags[r], 3);
    line[3] = customOk ? (char)((r == 2) ? OSD_SYM_YAXIS_BOT : OSD_SYM_YAXIS_TOP) : '|';
    const int rowBotPx = (int)(2u - r) * 18;

    for (uint8_t c = 0; c < COLS; c++) {
      int h = (int)barPx[c] - rowBotPx;
      h = constrain(h, 0, 18);
      if (customOk) {
        const uint8_t base = (r == 2) ? OSD_SYM_BAR_PLAIN : OSD_SYM_BAR_GRID_TOP;
        line[4 + c] = (char)(base + (uint8_t)h);
      } else {
        // Чистые вертикальные столбики на стандартном ASCII (0x20..0x5F), без спецсимволов 0x80+
        if (h >= 12)     line[4 + c] = 'I';
        else if (h >= 5) line[4 + c] = ':';
        else if (h >= 2) line[4 + c] = '.';
        else             line[4 + c] = ((c % 6u) == 0) ? '.' : ' ';
      }
    }
    line[4 + COLS] = '\0';
    osdWriteIndented((uint8_t)(y0 + 1u + r), line, 18);
  }

  // Строка 4: Ось -90 dBm + засечки частот (c = 0, 3, 6, 9, 12 -> шаг 15 МГц), окно FHSS, ^ NOW и * BEST
  HopPlan hp = computeHopPlan(workFreqHalfMhz, fhssWidthMhz);
  const uint16_t hpEnd  = (uint16_t)(hp.startHalf + (uint16_t)(hp.count - 1u) * 2u);
  const uint16_t spanH  = (band.maxHalfMhz > band.minHalfMhz) ? (band.maxHalfMhz - band.minHalfMhz) : 2u;
  const uint8_t curCol  = (uint8_t)constrain((int)(((uint32_t)(workFreqHalfMhz - band.minHalfMhz) * (COLS - 1u) + spanH / 2u) / spanH), 0, COLS - 1);
  const uint8_t bestCol = (specBestHalf >= band.minHalfMhz)
                            ? (uint8_t)constrain((int)(((uint32_t)(specBestHalf - band.minHalfMhz) * (COLS - 1u) + spanH / 2u) / spanH), 0, COLS - 1)
                            : 0xFFu;
  char xAxis[22];
  memcpy(xAxis, "-90+", 4);
  for (uint8_t c = 0; c < COLS; c++) {
    uint16_t chHalf = (uint16_t)(band.minHalfMhz + ((uint32_t)c * spanH) / (COLS - 1u));
    const bool inFhss = (chHalf >= hp.startHalf && chHalf <= hpEnd);
    const bool isTick = ((c % 3u) == 0);
    if (customOk) {
      xAxis[4 + c] = inFhss ? (char)OSD_SYM_XAXIS_FHSS
                            : (isTick ? (char)OSD_SYM_XAXIS_TICK : (char)OSD_SYM_XAXIS_LINE);
    } else {
      xAxis[4 + c] = inFhss ? '=' : (isTick ? '+' : '-');
    }
  }
  xAxis[4 + curCol] = customOk ? (char)OSD_SYM_XAXIS_NOW : '^';
  if (bestCol < COLS && specBestHalf != 0) {
    if (bestCol == curCol) xAxis[4 + bestCol] = customOk ? (char)OSD_SYM_XAXIS_BOTH : '@';
    else                   xAxis[4 + bestCol] = customOk ? (char)OSD_SYM_XAXIS_BEST : '*';
  }
  xAxis[4 + COLS] = '\0';
  osdWriteIndented((uint8_t)(y0 + 4u), xAxis, 18);

  // Строка 5: Сетка частот точно под c = 0, 6, 12 (на 315M: "   290   315  340")
  if (bMax >= 1000) {
    snprintf(raw, sizeof(raw), "  %4u %4u %4u", bMin, bMid, bMax);
  } else {
    snprintf(raw, sizeof(raw), "   %3u   %3u  %3u", bMin, bMid, bMax);
  }
  osdWriteIndented((uint8_t)(y0 + 5u), raw, 18);

  // Строка 6: Рабочая частота NOW, пик PK и LQ
  if (osdFlags & (THREAT_BARRAGE | THREAT_JAM | THREAT_SPOOF)) {
    snprintf(raw, sizeof(raw), "N:%5.1f !JAM!%3d", workFreqHalfMhz * 0.5f, peakDbm);
  } else {
    snprintf(raw, sizeof(raw), "N:%5.1f PK:%3ddB", workFreqHalfMhz * 0.5f, peakDbm);
  }
  osdWriteIndented((uint8_t)(y0 + 6u), raw, 18);
}
#endif // !IS_TX_NODE
