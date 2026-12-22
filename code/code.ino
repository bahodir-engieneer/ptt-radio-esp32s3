/*
 * =====================================================================
 *  ESP32-S3  PTT (Push-to-Talk) RATSIYA  —  ESP-NOW   (v2)
 *  INMP441 (I2S0)  +  MAX98357A (I2S1)  +  PTT tugma (GPIO2)
 * =====================================================================
 *  Ikkala ratsiyaga AYNAN BIR XIL kod yuklanadi (MAC kerak emas, broadcast).
 *  Ikkalasida ESPNOW_CHANNEL va GROUP_ID bir xil bo'lsin.
 *
 *  v2 NIMALARNI TUZATADI
 *  ---------------------
 *  1) "Ovoz birozdan keyin pasayib ketadi": oldingi avto-kuchaytirish (AGC)
 *     olib tashlandi. U baland tovushdan keyin kuchaytirishni tez tushirib,
 *     juda sekin tiklardi. Endi kuchaytirish DOIMIY (MIC_GAIN), faqat
 *     yumshoq limiter bor (baland tovush qirqilmaydi, past tovush pasaymaydi).
 *  2) "Shig'irlash (hiss)":
 *       - mikrofon signali 200 Hz..4 kHz polosasiga filtrlanadi
 *         (shovqinning katta qismi 4 kHz dan yuqorida);
 *       - shovqin eshigi (noise gate): gapirmayotganda mikrofon shovqini
 *         efirga umuman uzatilmaydi, so'z boshi qirqilmaydi;
 *       - qabul tomonida ADAPTIV jitter bufer: Wi-Fi kechikib qolsa, bufer
 *         o'zi kattalashadi (oldingi kodda bitta uzilishdan keyin zaxira
 *         yo'qolib, oxirigacha "chirsillash" davom etardi);
 *       - ijro boshi/oxirida yumshoq fade (click yo'q); yo'qolgan paket
 *         yumshoqroq to'ldiriladi; kechikish juda oshsa avtomatik qisqaradi.
 *  3) Jonli sozlash: Serial Monitor (115200) da harf yuboring:
 *         +  /  -   mikrofon kuchaytirishi (uzatuvchi ratsiyada)
 *         u  /  d   dinamik ovozi (qabul qiluvchi ratsiyada)
 *         g          shovqin eshigini yoqish/o'chirish
 *         ?          yordam
 *       Yoqqan qiymatlaringizni keyin MIC_GAIN / SPK_GAIN_Q8 ga yozib qo'ying.
 *
 *  ARXITEKTURA (FreeRTOS)
 *    ESP-NOW qabul callback (WiFi task, Core 0): paketni tekshiradi, mu-law ni
 *                          PCM ga ochadi, yo'qolganini to'ldiradi, rxRing ga yozadi
 *    netTask  (Core 0)   : txRing -> esp_now_send, EOT, beacon
 *    micTask  (Core 1)   : INMP441 -> filtr -> gate -> gain -> limiter -> mu-law -> txRing
 *    spkTask  (Core 1)   : rxRing -> adaptiv jitter bufer -> MAX98357A
 *    loop()              : PTT tugma, aloqa holati, Serial statistika va buyruqlar
 *
 *  Audio : 16000 Hz mono, G.711 mu-law (8 bit); 1 paket = 10 ms = 4 + 160 bayt
 *
 *  Ovozli kodlar (yoqilganda):
 *      1 ta "tiit" (1000 Hz)        = dinamik va kuchaytirgich ishlayapti
 *      1 ta yuqori "tiit" (1600 Hz) = hammasi joyida
 *      3 ta past "tiit"             = ESP-NOW ishga tushmadi
 *      2 ta past "tiit"             = mikrofon muammosi
 *      4 ta past "tiit"             = oldingi ishga tushish BROWNOUT (quvvat tushgan)
 *    Ikkinchi ratsiya topilganda qisqa "ding" eshitiladi.
 *
 *  Board : ESP32S3 Dev Module, Arduino-ESP32 core 2.0.x yoki 3.x.
 * =====================================================================
 */

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <atomic>
#include <string.h>
#include <math.h>
#include "esp_system.h"
#include "driver/i2s.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// =====================================================================
//  PINLAR
// =====================================================================
#define PIN_MIC_WS     4
#define PIN_MIC_SCK    5
#define PIN_MIC_SD     6

#define PIN_SPK_BCLK   15
#define PIN_SPK_LRC    16
#define PIN_SPK_DIN    17

#define PIN_PTT        2

// ---- CONFIG BEGIN ----
// =====================================================================
//  SOZLAMALAR
// =====================================================================
#define AUDIO_RATE          16000     // Hz
#define PKT_MS              10        // 1 paket davomiyligi
#define MIC_SLOT            0         // 0 = chap slot (L/R->GND), 1 = o'ng slot

// ---- Mikrofon (uzatish) ovoz zanjiri ----
#define MIC_GAIN            10.0f     // DOIMIY kuchaytirish (Serial: + / -). Ovoz past bo'lsa oshiring
#define TX_HPF_HZ           200.0f    // shundan past chastotalar kesiladi (shamol, 100 Hz g'uvillash, DC)
#define TX_LPF_HZ           4000.0f   // shundan yuqori chastotalar kesiladi (shig'irlash shu yerda)
#define LIMIT_KNEE          20000.0f  // yumshoq limiter boshlanadigan sath (32767 gacha)

// ---- Shovqin eshigi (noise gate) ----
#define GATE_ENABLE         1         // 1 = yoqilgan (Serial: g)
#define GATE_MIN_RMS        6.0f      // eng kichik ochilish bo'sag'asi (kuchaytirishdan OLDIN, 16-bit birlikda)
#define GATE_OPEN_RATIO     3.0f      // fon shovqinidan necha marta baland bo'lsa ochiladi
#define GATE_CLOSE_RATIO    2.0f      // shundan past bo'lsa yopila boshlaydi
#define GATE_HANG_MS        250       // gap tugagach eshik shuncha vaqt ochiq turadi
#define GATE_FLOOR          0.0f      // yopiq holatda qoladigan ulush (0 = to'liq jim)

// ---- Dinamik (qabul) ----
#define SPK_GAIN_Q8         256       // 256 = 1.0x (Serial: u / d)
#define JITTER_MIN_PKTS     4         // eng kichik jitter bufer (4 x 10 ms = 40 ms)
#define JITTER_MAX_PKTS     12        // eng katta jitter bufer (120 ms)
#define JITTER_CATCHUP_PKTS 6         // bufer maqsaddan shuncha paketga oshsa eng eskilari tashlanadi
#define JITTER_RELAX_MS     4000      // uzilishsiz shuncha vaqtdan keyin bufer 1 paketga qisqaradi
#define UNDERRUN_WAIT_MS    8         // bufer bo'sh bo'lsa shuncha kutib, keyin "uzilish" deb hisoblanadi
#define RX_TIMEOUT_MS       150       // shuncha vaqt audio kelmasa - uzatish tugagan
#define EOT_REPEAT          3         // PTT qo'yib yuborilganda "oxiri" paketlar soni

// ---- Aloqa ----
#define BEACON_MS           1000      // aloqa tekshiruv paketi davri (faqat RX rejimida)
#define PEER_ALIVE_MS       3500      // shuncha vaqt ichida paket kelgan bo'lsa - aloqa bor
#define PTT_DEBOUNCE_MS     25

#define ESPNOW_CHANNEL      1         // 1..11, ikkalasida bir xil. Chirsillash ko'p bo'lsa 6 yoki 11 ni sinang
#define ESPNOW_TX_POWER     WIFI_POWER_11dBm   // yaqin masofa uchun yetarli. Uzoqqa kerak bo'lsa 15dBm...19_5dBm
#define ESPNOW_LONG_RANGE   0         // 1 = LR rejimi (ikkalasida ham 1 bo'lsin)
#define GROUP_ID            0x01      // bir nechta juft ratsiya bo'lsa, har juftga boshqa raqam
#define PKT_MAGIC           0xA7

static constexpr int PKT_SAMPLES = AUDIO_RATE * PKT_MS / 1000;   // 160 (16 kHz)
// ---- CONFIG END ----

// =====================================================================
//  PAKET FORMATI
// =====================================================================
enum : uint8_t { PT_AUDIO = 1, PT_EOT = 2, PT_BEACON = 3 };

struct __attribute__((packed)) PktHdr {
  uint8_t magic;
  uint8_t group;
  uint8_t type;
  uint8_t seq;
};

struct __attribute__((packed)) AudioPacket {
  PktHdr  h;
  uint8_t pcm[PKT_SAMPLES];
};
static_assert(sizeof(AudioPacket) <= 250, "ESP-NOW paketi 250 baytdan oshmasligi kerak");

// ---- DSP BEGIN ----
// =====================================================================
//  LOCK-FREE HALQA BUFER (1 yozuvchi, 1 o'quvchi)
// =====================================================================
template <typename T, uint32_t SIZE>
class SpscRing {
  static_assert((SIZE & (SIZE - 1)) == 0, "SIZE 2 ning darajasi bo'lishi kerak");
 public:
  uint32_t available() const {
    return head_.load(std::memory_order_acquire) - tail_.load(std::memory_order_acquire);
  }
  bool write(const T* src, uint32_t n) {                  // faqat yozuvchi; hammasini yozadi yoki hech narsa
    const uint32_t h = head_.load(std::memory_order_relaxed);
    const uint32_t t = tail_.load(std::memory_order_acquire);
    if (SIZE - (h - t) < n) return false;
    for (uint32_t i = 0; i < n; i++) buf_[(h + i) & (SIZE - 1)] = src[i];
    head_.store(h + n, std::memory_order_release);
    return true;
  }
  uint32_t read(T* dst, uint32_t n) {                     // faqat o'quvchi
    const uint32_t t = tail_.load(std::memory_order_relaxed);
    const uint32_t h = head_.load(std::memory_order_acquire);
    const uint32_t av = h - t;
    if (n > av) n = av;
    for (uint32_t i = 0; i < n; i++) dst[i] = buf_[(t + i) & (SIZE - 1)];
    tail_.store(t + n, std::memory_order_release);
    return n;
  }
  uint32_t skip(uint32_t n) {                             // faqat o'quvchi: eng eskilarini tashlaydi
    const uint32_t t = tail_.load(std::memory_order_relaxed);
    const uint32_t h = head_.load(std::memory_order_acquire);
    const uint32_t av = h - t;
    if (n > av) n = av;
    tail_.store(t + n, std::memory_order_release);
    return n;
  }
  void clear() {                                          // faqat o'quvchi
    tail_.store(head_.load(std::memory_order_acquire), std::memory_order_release);
  }
 private:
  T buf_[SIZE];
  std::atomic<uint32_t> head_{0};
  std::atomic<uint32_t> tail_{0};
};

// =====================================================================
//  BIQUAD FILTR (RBJ kitobi, Direct Form II Transposed)
// =====================================================================
struct Biquad {
  float b0 = 1.0f, b1 = 0.0f, b2 = 0.0f, a1 = 0.0f, a2 = 0.0f;
  float z1 = 0.0f, z2 = 0.0f;
  inline float run(float x) {
    const float y = b0 * x + z1;
    z1 = b1 * x - a1 * y + z2;
    z2 = b2 * x - a2 * y;
    return y;
  }
};

static void makeBiquad(Biquad& q, bool highpass, float fc, float Q, float fs) {
  const float w0 = 2.0f * (float)M_PI * fc / fs;
  const float c = cosf(w0), s = sinf(w0);
  const float alpha = s / (2.0f * Q);
  const float a0 = 1.0f + alpha;
  if (highpass) {
    q.b0 = ((1.0f + c) * 0.5f) / a0;
    q.b1 = (-(1.0f + c)) / a0;
    q.b2 = q.b0;
  } else {
    q.b0 = ((1.0f - c) * 0.5f) / a0;
    q.b1 = (1.0f - c) / a0;
    q.b2 = q.b0;
  }
  q.a1 = (-2.0f * c) / a0;
  q.a2 = (1.0f - alpha) / a0;
}

// Mikrofon filtr zanjiri: HPF (4-tartib) + LPF (4-tartib), Butterworth
struct VoiceFilter {
  Biquad hp1, hp2, lp1, lp2;
  void init() {
    makeBiquad(hp1, true,  TX_HPF_HZ, 0.5412f, (float)AUDIO_RATE);
    makeBiquad(hp2, true,  TX_HPF_HZ, 1.3066f, (float)AUDIO_RATE);
    makeBiquad(lp1, false, TX_LPF_HZ, 0.5412f, (float)AUDIO_RATE);
    makeBiquad(lp2, false, TX_LPF_HZ, 1.3066f, (float)AUDIO_RATE);
  }
  inline float run(float x) { return lp2.run(lp1.run(hp2.run(hp1.run(x)))); }
};

// Yumshoq limiter: KNEE gacha o'zgarishsiz, undan keyin tanh bilan 32767 ga yaqinlashadi
static inline float softLimit(float v) {
  const float K = LIMIT_KNEE;
  const float a = fabsf(v);
  if (a <= K) return v;
  const float room = 32767.0f - K;
  const float r = K + room * tanhf((a - K) / room);
  return (v < 0.0f) ? -r : r;
}

// =====================================================================
//  SHOVQIN ESHIGI (noise gate): blok (10 ms) RMS asosida, 1 blok kechikishsiz
// =====================================================================
struct NoiseGate {
  float noise = 2.0f;     // fon shovqini sathi (RMS, 16-bit birlikda)
  bool  open  = false;
  int   hang  = 0;
  void reset() { open = false; hang = 0; }
  bool update(float rms) {
    const float openThr  = fmaxf(GATE_MIN_RMS, noise * GATE_OPEN_RATIO);
    const float closeThr = fmaxf(GATE_MIN_RMS * 0.6f, noise * GATE_CLOSE_RATIO);
    if (!open) {
      if (rms > openThr) {
        open = true;
        hang = GATE_HANG_MS / PKT_MS;
      }
    } else {
      if (rms > closeThr) hang = GATE_HANG_MS / PKT_MS;
      else if (--hang <= 0) open = false;
    }
    // Fon shovqinini kuzatish: pasayishga tez, ko'tarilishga sekin (gapirayotganda juda sekin).
    // Gap oralaridagi pauzalar sathni tez pasaytirib turadi; doimiy shovqin (masalan ventilyator)
    // bo'lsa, sath asta ko'tarilib, eshik o'zi yopiladi.
    const float k = (rms < noise) ? 0.2f : (open ? 0.0005f : 0.01f);
    noise += (rms - noise) * k;
    if (noise < 0.3f) noise = 0.3f;
    return open;
  }
};

// =====================================================================
//  G.711 mu-law
// =====================================================================
static int16_t ulawTable[256];

static void buildUlawTable() {
  for (int i = 0; i < 256; i++) {
    const uint8_t u = (uint8_t)~i;
    int32_t t = (((u & 0x0F) << 3) + 0x84) << ((u & 0x70) >> 4);
    ulawTable[i] = (int16_t)((u & 0x80) ? (0x84 - t) : (t - 0x84));
  }
}

static inline uint8_t linearToUlaw(int32_t pcm) {
  const int32_t BIAS = 0x84, CLIP = 32635;
  if (pcm > 32767) pcm = 32767;
  if (pcm < -32768) pcm = -32768;
  const uint8_t sign = (uint8_t)((pcm >> 8) & 0x80);
  if (sign) pcm = -pcm;
  if (pcm > CLIP) pcm = CLIP;
  pcm += BIAS;
  int exponent = 7;
  for (int32_t mask = 0x4000; (pcm & mask) == 0 && exponent > 0; mask >>= 1) exponent--;
  const int mantissa = (pcm >> (exponent + 3)) & 0x0F;
  return (uint8_t)~(sign | (exponent << 4) | mantissa);
}
// ---- DSP END ----

// =====================================================================
//  GLOBAL OBYEKTLAR
// =====================================================================
static constexpr uint8_t MODE_RX = 0;
static constexpr uint8_t MODE_TX = 1;

static SpscRing<uint8_t, 4096> txRing;   // micTask -> netTask        (mu-law baytlar)
static SpscRing<int16_t, 8192> rxRing;   // ESP-NOW callback -> spkTask (PCM, 8192 = 0.5 s)

static std::atomic<bool>     pttRequested{false};
static std::atomic<uint8_t>  radioMode{MODE_RX};
static std::atomic<bool>     rxEnded{false};
static std::atomic<uint8_t>  beepReq{0};

static std::atomic<uint32_t> lastRxPktMs{0};     // oxirgi AUDIO/EOT paket vaqti
static std::atomic<uint32_t> lastPeerMs{0};      // oxirgi har qanday to'g'ri paket vaqti
static std::atomic<int8_t>   peerRssi{0};

// jonli sozlanadigan qiymatlar
static std::atomic<uint16_t> micGainX100{(uint16_t)(MIC_GAIN * 100.0f)};
static std::atomic<uint16_t> spkGainQ8{(uint16_t)SPK_GAIN_Q8};
static std::atomic<bool>     gateEnabled{GATE_ENABLE != 0};

// statistika
static std::atomic<uint32_t> statTxPkts{0}, statTxErr{0}, statTxDrop{0};
static std::atomic<uint32_t> statRxPkts{0}, statLost{0}, statRingDrop{0}, statUnderrun{0};
static std::atomic<uint32_t> statBeaconRx{0}, statDup{0}, statMicErr{0}, statCatchup{0};
static std::atomic<uint16_t> micRmsX10{0}, micNoiseX10{0}, micOutPeak{0}, rxPeak1s{0};
static std::atomic<uint8_t>  gateOpenPct{0}, jitterTarget{JITTER_MIN_PKTS};

static bool      micInstalled = false, spkInstalled = false, micReadOk = false, espnowOk = false;
static esp_err_t micErr = ESP_OK, spkErr = ESP_OK, lastSendErr = ESP_OK;
static float     micRms[2] = {0, 0};
static float     gateNoiseInit = 2.0f;    // ishga tushganda o'lchangan fon shovqini (filtrlangan RMS)

static const uint8_t BCAST_MAC[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

RTC_DATA_ATTR static uint32_t rtcBootCount = 0;

static const char* resetReasonName(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON:   return "POWERON (quvvat berildi)";
    case ESP_RST_EXT:       return "EXT (tashqi reset)";
    case ESP_RST_SW:        return "SW (dasturiy reset)";
    case ESP_RST_PANIC:     return "PANIC (dastur qulagan)";
    case ESP_RST_INT_WDT:   return "INT_WDT (watchdog)";
    case ESP_RST_TASK_WDT:  return "TASK_WDT (watchdog)";
    case ESP_RST_WDT:       return "WDT (watchdog)";
    case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
    case ESP_RST_BROWNOUT:  return "BROWNOUT (kuchlanish tushib ketdi!)";
    default:                return "NOMA'LUM";
  }
}

// =====================================================================
//  I2S
// =====================================================================
static bool initMicI2S() {
  i2s_config_t cfg;
  memset(&cfg, 0, sizeof(cfg));
  cfg.mode                 = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX);
  cfg.sample_rate          = AUDIO_RATE;
  cfg.bits_per_sample      = I2S_BITS_PER_SAMPLE_32BIT;
  cfg.channel_format       = I2S_CHANNEL_FMT_RIGHT_LEFT;   // stereo o'qiymiz, slotni MIC_SLOT tanlaydi
  cfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
  cfg.intr_alloc_flags     = ESP_INTR_FLAG_LEVEL1;
  cfg.dma_buf_count        = 8;
  cfg.dma_buf_len          = 64;
  cfg.use_apll             = false;
  cfg.tx_desc_auto_clear   = false;
  cfg.fixed_mclk           = 0;
  micErr = i2s_driver_install(I2S_NUM_0, &cfg, 0, NULL);
  if (micErr != ESP_OK) return false;

  i2s_pin_config_t pins;
  memset(&pins, 0, sizeof(pins));
  pins.mck_io_num   = I2S_PIN_NO_CHANGE;
  pins.bck_io_num   = PIN_MIC_SCK;
  pins.ws_io_num    = PIN_MIC_WS;
  pins.data_out_num = I2S_PIN_NO_CHANGE;
  pins.data_in_num  = PIN_MIC_SD;
  micErr = i2s_set_pin(I2S_NUM_0, &pins);
  return micErr == ESP_OK;
}

static bool initSpkI2S() {
  i2s_config_t cfg;
  memset(&cfg, 0, sizeof(cfg));
  cfg.mode                 = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX);
  cfg.sample_rate          = AUDIO_RATE;
  cfg.bits_per_sample      = I2S_BITS_PER_SAMPLE_16BIT;
  cfg.channel_format       = I2S_CHANNEL_FMT_RIGHT_LEFT;   // ikkala kanalga bir xil signal
  cfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
  cfg.intr_alloc_flags     = ESP_INTR_FLAG_LEVEL1;
  cfg.dma_buf_count        = 6;                            // 6 x 64 kadr = 24 ms
  cfg.dma_buf_len          = 64;
  cfg.use_apll             = false;
  cfg.tx_desc_auto_clear   = true;                         // data bo'lmasa sukunat
  cfg.fixed_mclk           = 0;
  spkErr = i2s_driver_install(I2S_NUM_1, &cfg, 0, NULL);
  if (spkErr != ESP_OK) return false;

  i2s_pin_config_t pins;
  memset(&pins, 0, sizeof(pins));
  pins.mck_io_num   = I2S_PIN_NO_CHANGE;
  pins.bck_io_num   = PIN_SPK_BCLK;
  pins.ws_io_num    = PIN_SPK_LRC;
  pins.data_out_num = PIN_SPK_DIN;
  pins.data_in_num  = I2S_PIN_NO_CHANGE;
  spkErr = i2s_set_pin(I2S_NUM_1, &pins);
  if (spkErr != ESP_OK) return false;
  i2s_zero_dma_buffer(I2S_NUM_1);
  return true;
}

// Aniq 'bytes' bayt o'qiydi (kanal juftligi buzilmasligi uchun hech narsa tashlanmaydi).
static bool micReadFully(void* dst, size_t bytes, int maxTimeouts) {
  size_t total = 0;
  int timeouts = 0;
  while (total < bytes) {
    size_t got = 0;
    esp_err_t e = i2s_read(I2S_NUM_0, (uint8_t*)dst + total, bytes - total, &got, pdMS_TO_TICKS(100));
    if (e != ESP_OK || got == 0) {
      if (++timeouts > maxTimeouts) return false;
      vTaskDelay(1);
      continue;
    }
    total += got;
  }
  return true;
}

static void micSelfTest() {
  int32_t buf[PKT_SAMPLES * 2];
  VoiceFilter vf;
  vf.init();
  micReadOk = true;
  for (int i = 0; i < 10 && micReadOk; i++) {                    // ~100 ms isinish (filtr ham isiydi)
    micReadOk = micReadFully(buf, sizeof(buf), 5);
    if (micReadOk) {
      for (int k = 0; k < PKT_SAMPLES; k++) vf.run((float)(buf[k * 2 + MIC_SLOT] >> 8) * (1.0f / 256.0f));
    }
  }
  if (!micReadOk) {
    Serial.println("[MIC] XATO: I2S0 dan data kelmayapti (timeout). SCK/WS/SD ulanishini tekshiring.");
    return;
  }
  double sum[2] = {0, 0}, sq[2] = {0, 0}, fsq = 0;
  const int blocks = 30;
  for (int b = 0; b < blocks; b++) {
    if (!micReadFully(buf, sizeof(buf), 5)) { micReadOk = false; return; }
    for (int i = 0; i < PKT_SAMPLES; i++) {
      for (int c = 0; c < 2; c++) {
        const double v = (double)(buf[i * 2 + c] >> 8) / 256.0;   // 16-bit birlikda
        sum[c] += v;
        sq[c]  += v * v;
      }
      const double y = (double)vf.run((float)(buf[i * 2 + MIC_SLOT] >> 8) * (1.0f / 256.0f));
      fsq += y * y;
    }
  }
  const double n = (double)blocks * PKT_SAMPLES;
  for (int c = 0; c < 2; c++) {
    const double m = sum[c] / n;
    double var = sq[c] / n - m * m;
    if (var < 0) var = 0;
    micRms[c] = (float)sqrt(var);
  }
  gateNoiseInit = fmaxf(0.3f, (float)sqrt(fsq / n));
  Serial.printf("[MIC] jim paytdagi RMS (16-bit birlik): chap slot=%.1f  ong slot=%.1f  (MIC_SLOT=%d)\n",
                micRms[0], micRms[1], MIC_SLOT);
  Serial.printf("[MIC] filtrlangan fon shovqini RMS=%.1f  -> shovqin eshigi bo'sag'asi ~ %.1f\n",
                gateNoiseInit, fmaxf(GATE_MIN_RMS, gateNoiseInit * GATE_OPEN_RATIO));
  if (micRms[MIC_SLOT] < 0.3f) {
    Serial.println("[MIC] OGOHLANTIRISH: tanlangan slotda signal yo'q. INMP441 VDD/GND/SD/LR ni tekshiring"
                   + String(micRms[1 - MIC_SLOT] > 0.3f ? " yoki MIC_SLOT ni almashtiring (boshqa slotda signal bor)." : "."));
  } else if (micRms[MIC_SLOT] > 15.0f) {
    Serial.println("[MIC] OGOHLANTIRISH: jim paytdagi shovqin baland (>15). Mikrofon quvvatini (VDD) kondensator bilan"
                   " filtrlang, simlarni qisqartiring, mikrofonni Wi-Fi antennasidan uzoqroq tuting.");
  }
}

static void playBeep(float freq, int ms, int16_t amp) {
  const int total = AUDIO_RATE * ms / 1000;
  int16_t out[64 * 2];
  float phase = 0.0f;
  const float inc = 2.0f * (float)M_PI * freq / (float)AUDIO_RATE;
  int done = 0;
  size_t w = 0;
  while (done < total) {
    int n = total - done;
    if (n > 64) n = 64;
    for (int i = 0; i < n; i++) {
      const int16_t v = (int16_t)(sinf(phase) * amp);
      phase += inc;
      if (phase > 2.0f * (float)M_PI) phase -= 2.0f * (float)M_PI;
      out[i * 2] = v;
      out[i * 2 + 1] = v;
    }
    i2s_write(I2S_NUM_1, out, n * 4, &w, portMAX_DELAY);
    done += n;
  }
}

static void playSilence(int ms) {
  int16_t z[64 * 2];
  memset(z, 0, sizeof(z));
  int total = AUDIO_RATE * ms / 1000;
  size_t w = 0;
  while (total > 0) {
    int n = total > 64 ? 64 : total;
    i2s_write(I2S_NUM_1, z, n * 4, &w, portMAX_DELAY);
    total -= n;
  }
}

static void playBeepN(float freq, int ms, int count) {
  for (int i = 0; i < count; i++) {
    playBeep(freq, ms, 6000);
    playSilence(ms);
  }
}

// =====================================================================
//  ESP-NOW
// =====================================================================
static inline void pushRx(const int16_t* pcm) {
  if (!rxRing.write(pcm, PKT_SAMPLES)) statRingDrop++;
}

// Qabul qilingan paketni qayta ishlaydi. FAQAT WiFi task kontekstida chaqiriladi.
static void handleRx(const uint8_t* data, int len, int rssi) {
  if (len < (int)sizeof(PktHdr)) return;
  const PktHdr* h = (const PktHdr*)data;
  if (h->magic != PKT_MAGIC || h->group != GROUP_ID) return;

  const uint32_t now = millis();
  lastPeerMs.store(now);
  if (rssi != 0) peerRssi.store((int8_t)rssi);

  if (h->type == PT_BEACON) {
    statBeaconRx++;
    return;
  }
  if (radioMode.load() == MODE_TX) return;        // yarim-dupleks: uzatayotganda qabul qilmaymiz

  // Qabul holati (faqat shu funksiya ishlatadi)
  static bool     active = false, havePrev = false;
  static uint8_t  expected = 0;
  static uint32_t lastMs = 0;
  static int16_t  cur[PKT_SAMPLES];
  static int16_t  prev[PKT_SAMPLES];
  static int16_t  fill[PKT_SAMPLES];
  static const int16_t zeros[PKT_SAMPLES] = {0};

  if (h->type == PT_EOT) {
    lastRxPktMs.store(now);
    if (active) {
      active = false;
      rxEnded.store(true);
    }
    return;
  }

  if (h->type != PT_AUDIO || len != (int)sizeof(AudioPacket)) return;
  const AudioPacket* p = (const AudioPacket*)data;

  lastRxPktMs.store(now);
  statRxPkts++;

  if (active && (now - lastMs) > RX_TIMEOUT_MS) active = false;   // eski oqim, yangidan sinxronlanamiz
  if (!active) {
    active = true;
    rxEnded.store(false);
    expected = h->seq;
    havePrev = false;
  }

  const uint8_t gap = (uint8_t)(h->seq - expected);
  if (gap >= 128) {                 // eski yoki takroriy paket
    statDup++;
    return;
  }

  int32_t pk = 0;
  for (int i = 0; i < PKT_SAMPLES; i++) {
    const int16_t s = ulawTable[p->pcm[i]];
    cur[i] = s;
    const int32_t a = (s < 0) ? -(int32_t)s : (int32_t)s;
    if (a > pk) pk = a;
  }
  if ((uint16_t)pk > rxPeak1s.load()) rxPeak1s.store((uint16_t)pk);

  if (gap != 0) {
    statLost += gap;
    if (gap <= 8) {
      for (uint8_t g = 0; g < gap; g++) {
        if (g == 0 && havePrev) {                              // 1-yo'qolgan: oxirgisini yarim sath bilan takrorlaymiz
          for (int i = 0; i < PKT_SAMPLES; i++) fill[i] = (int16_t)(prev[i] >> 1);
          pushRx(fill);
        } else {
          pushRx(zeros);                                       // qolganlari: vaqtni saqlash uchun sukunat
        }
      }
    }
    // gap > 8: qayta sinxronlanamiz
  }

  pushRx(cur);
  memcpy(prev, cur, sizeof(prev));
  havePrev = true;
  expected = (uint8_t)(h->seq + 1);
  lastMs = now;
}

#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
static void onEspNowRecv(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
  int rssi = 0;
  if (info && info->rx_ctrl) rssi = info->rx_ctrl->rssi;
  handleRx(data, len, rssi);
}
#else
static void onEspNowRecv(const uint8_t* mac, const uint8_t* data, int len) {
  (void)mac;
  handleRx(data, len, 0);
}
#endif

static bool initEspNow() {
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(false);
  WiFi.disconnect(false);
  delay(100);

  esp_wifi_set_ps(WIFI_PS_NONE);                       // kam kechikish
#if ESPNOW_LONG_RANGE
  esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N | WIFI_PROTOCOL_LR);
#endif
  WiFi.setTxPower(ESPNOW_TX_POWER);

  esp_err_t e = esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
  if (e != ESP_OK) {
    Serial.printf("[NOW] esp_wifi_set_channel xato: %s\n", esp_err_to_name(e));
    return false;
  }

  e = esp_now_init();
  if (e != ESP_OK) {
    Serial.printf("[NOW] esp_now_init xato: %s\n", esp_err_to_name(e));
    return false;
  }
  e = esp_now_register_recv_cb(onEspNowRecv);
  if (e != ESP_OK) {
    Serial.printf("[NOW] register_recv_cb xato: %s\n", esp_err_to_name(e));
    return false;
  }

  esp_now_peer_info_t peer;
  memset(&peer, 0, sizeof(peer));
  memcpy(peer.peer_addr, BCAST_MAC, 6);
  peer.channel = 0;                    // joriy kanal
  peer.ifidx   = WIFI_IF_STA;
  peer.encrypt = false;
  e = esp_now_add_peer(&peer);
  if (e != ESP_OK && e != ESP_ERR_ESPNOW_EXIST) {
    Serial.printf("[NOW] add_peer xato: %s\n", esp_err_to_name(e));
    return false;
  }

  uint8_t ch = 0;
  wifi_second_chan_t sc;
  esp_wifi_get_channel(&ch, &sc);
  Serial.printf("[NOW] OK. MAC=%s kanal=%u (kutilgan %d)\n", WiFi.macAddress().c_str(), ch, ESPNOW_CHANNEL);
  return true;
}

// Paketni broadcast qilib yuboradi. Navbat to'lgan bo'lsa qisqa kutib qayta urinadi.
static bool sendRaw(const void* data, size_t len) {
  for (int i = 0; i < 4; i++) {
    const esp_err_t e = esp_now_send(BCAST_MAC, (const uint8_t*)data, len);
    if (e == ESP_OK) return true;
    if (e == ESP_ERR_ESPNOW_NO_MEM) {
      vTaskDelay(1);
      continue;
    }
    lastSendErr = e;
    return false;
  }
  lastSendErr = ESP_ERR_ESPNOW_NO_MEM;
  return false;
}

static void sendAudio(uint8_t seq, const uint8_t* pcm) {
  AudioPacket p;
  p.h.magic = PKT_MAGIC;
  p.h.group = GROUP_ID;
  p.h.type  = PT_AUDIO;
  p.h.seq   = seq;
  memcpy(p.pcm, pcm, PKT_SAMPLES);
  if (sendRaw(&p, sizeof(p))) statTxPkts++;
  else                        statTxErr++;
}

static void sendCtrl(uint8_t type, uint8_t seq) {
  PktHdr h;
  h.magic = PKT_MAGIC;
  h.group = GROUP_ID;
  h.type  = type;
  h.seq   = seq;
  if (!sendRaw(&h, sizeof(h)) && type != PT_BEACON) statTxErr++;
}

// =====================================================================
//  TASK: TARMOQ (Core 0)
// =====================================================================
static void netTask(void*) {
  uint8_t  seq = 0;
  bool     isTx = false;
  uint8_t  pcm[PKT_SAMPLES];
  uint32_t lastBeacon = millis() - (esp_random() % BEACON_MS);   // ikki ratsiya beaconi bir vaqtga tushmasin

  for (;;) {
    const bool want = pttRequested.load();

    // ---------------- RX -> TX ----------------
    if (want && !isTx) {
      txRing.clear();
      seq = 0;
      isTx = true;
      radioMode.store(MODE_TX);       // micTask endi txRing ga yozadi, spkTask jim bo'ladi
    }

    if (isTx) {
      if (!want) {
        // PTT qo'yib yuborildi: qolgan to'liq paketlar, EOT, so'ng qabul rejimi
        radioMode.store(MODE_RX);
        while (txRing.available() >= (uint32_t)PKT_SAMPLES) {
          txRing.read(pcm, PKT_SAMPLES);
          sendAudio(seq++, pcm);
        }
        for (int i = 0; i < EOT_REPEAT; i++) {
          sendCtrl(PT_EOT, seq);
          if (i < EOT_REPEAT - 1) vTaskDelay(3);
        }
        txRing.clear();
        isTx = false;
        lastBeacon = millis();
      } else {
        bool sent = false;
        while (txRing.available() >= (uint32_t)PKT_SAMPLES) {
          txRing.read(pcm, PKT_SAMPLES);
          sendAudio(seq++, pcm);
          sent = true;
        }
        if (!sent) vTaskDelay(1);
      }
    } else {
      // RX rejimida: aloqa tekshiruv paketi (beacon)
      if (millis() - lastBeacon >= BEACON_MS) {
        lastBeacon = millis();
        sendCtrl(PT_BEACON, 0);
      }
      vTaskDelay(pdMS_TO_TICKS(5));
    }
  }
}

// =====================================================================
//  TASK: MIKROFON (Core 1)
//   INMP441 -> HPF(200 Hz, 4-tartib) -> LPF(4 kHz, 4-tartib) -> noise gate
//           -> doimiy gain -> yumshoq limiter -> mu-law -> txRing
//  Filtrlar RX rejimida ham ishlab turadi (PTT bosilganda o'tkinchi jarayon bo'lmasin).
// =====================================================================
static void micTask(void*) {
  int32_t raw[PKT_SAMPLES * 2];
  float   blk[PKT_SAMPLES];
  uint8_t enc[PKT_SAMPLES];

  VoiceFilter vf;
  vf.init();

  NoiseGate gate;
  gate.noise = gateNoiseInit;
  float gGain = 0.0f;                                             // eshik silliqlangan kuchaytirishi
  bool  wasTx = false;
  const float attackCoef  = 1.0f - expf(-1.0f / (0.002f * (float)AUDIO_RATE));   // 2 ms
  const float releaseCoef = 1.0f - expf(-1.0f / (0.030f * (float)AUDIO_RATE));   // 30 ms

  uint32_t winBlocks = 0, winOpen = 0;
  float    winRms = 0.0f;
  uint16_t winOutPeak = 0;

  for (;;) {
    if (!micReadFully(raw, sizeof(raw), 3)) {
      statMicErr++;
      vTaskDelay(pdMS_TO_TICKS(10));
      continue;
    }

    // ---- filtrlash (16-bit birlikda) ----
    float sumSq = 0.0f;
    for (int i = 0; i < PKT_SAMPLES; i++) {
      const float x = (float)(raw[i * 2 + MIC_SLOT] >> 8) * (1.0f / 256.0f);
      const float y = vf.run(x);
      blk[i] = y;
      sumSq += y * y;
    }
    const float rms = sqrtf(sumSq / (float)PKT_SAMPLES);

    const bool tx = (radioMode.load() == MODE_TX);
    if (!tx) {
      wasTx = false;
      winRms += rms;
      if (++winBlocks >= (uint32_t)(1000 / PKT_MS)) {
        micRmsX10.store((uint16_t)fminf(6000.0f, winRms / (float)winBlocks * 10.0f));
        winBlocks = 0; winOpen = 0; winRms = 0.0f; winOutPeak = 0;
      }
      continue;
    }
    if (!wasTx) {                        // PTT yangi bosildi
      wasTx = true;
      gate.reset();
      gGain = 0.0f;
    }

    // ---- shovqin eshigi ----
    bool open = true;
    if (gateEnabled.load()) open = gate.update(rms);
    const float target = open ? 1.0f : GATE_FLOOR;
    const float gain = (float)micGainX100.load() * 0.01f;

    // ---- gain + limiter + mu-law ----
    uint16_t outPeak = 0;
    for (int i = 0; i < PKT_SAMPLES; i++) {
      gGain += (target - gGain) * ((target > gGain) ? attackCoef : releaseCoef);
      const float v = softLimit(blk[i] * gain * gGain);
      const int32_t iv = (int32_t)v;
      const uint16_t a = (uint16_t)(iv < 0 ? -iv : iv);
      if (a > outPeak) outPeak = a;
      enc[i] = linearToUlaw(iv);
    }

    // ---- diagnostika (1 s da bir marta) ----
    winRms += rms;
    if (open) winOpen++;
    if (outPeak > winOutPeak) winOutPeak = outPeak;
    if (++winBlocks >= (uint32_t)(1000 / PKT_MS)) {
      micRmsX10.store((uint16_t)fminf(6000.0f, winRms / (float)winBlocks * 10.0f));
      micNoiseX10.store((uint16_t)fminf(6000.0f, gate.noise * 10.0f));
      micOutPeak.store(winOutPeak);
      gateOpenPct.store((uint8_t)(100 * winOpen / winBlocks));
      winBlocks = 0; winOpen = 0; winRms = 0.0f; winOutPeak = 0;
    }

    if (!txRing.write(enc, PKT_SAMPLES)) statTxDrop++;
  }
}

// =====================================================================
//  TASK: DINAMIK (Core 1)  —  adaptiv jitter bufer + I2S1
// =====================================================================
static void spkTask(void*) {
  int16_t  blk[PKT_SAMPLES];
  int16_t  out[PKT_SAMPLES * 2];
  bool     playing = false, fadeIn = false;
  uint32_t target = JITTER_MIN_PKTS;          // maqsad bufer (paketlarda)
  uint32_t lastChangeMs = millis();
  uint32_t starveSince = 0;
  uint32_t winStart = millis();
  int32_t  winPeak = 0;
  const int FADE = 64;                        // 4 ms

  jitterTarget.store((uint8_t)target);

  for (;;) {
    // TX rejimida dinamik jim: buferni tozalaymiz
    if (radioMode.load() != MODE_RX) {
      if (playing || rxRing.available()) {
        rxRing.clear();
        i2s_zero_dma_buffer(I2S_NUM_1);
        playing = false;
        starveSince = 0;
      }
      vTaskDelay(pdMS_TO_TICKS(5));
      continue;
    }

    // "ding": ikkinchi ratsiya topilganda
    if (beepReq.load() && !playing) {
      beepReq.store(0);
      playBeep(1200.0f, 70, 5000);
      playSilence(40);
      continue;
    }

    const uint32_t now = millis();
    uint32_t avail = rxRing.available();

    // kechikish juda oshib ketgan bo'lsa (Wi-Fi to'xtab, keyin paketlar birdan keldi): eng eskilarini tashlaymiz
    if (playing && avail > (target + JITTER_CATCHUP_PKTS) * (uint32_t)PKT_SAMPLES) {
      rxRing.skip(avail - target * (uint32_t)PKT_SAMPLES);
      avail = rxRing.available();
      statCatchup++;
    }

    // ---- ijroni boshlash: bufer maqsadgacha to'lishini kutamiz ----
    if (!playing) {
      if (avail >= target * (uint32_t)PKT_SAMPLES || (avail >= (uint32_t)PKT_SAMPLES && rxEnded.load())) {
        playing = true;
        fadeIn = true;
        starveSince = 0;
      } else {
        vTaskDelay(1);
        continue;
      }
    }

    // ---- bufer bo'sh ----
    if (avail < (uint32_t)PKT_SAMPLES) {
      int32_t sincePkt = (int32_t)(now - lastRxPktMs.load());   // ikki thread orasida manfiy bo'lib qolmasin
      if (sincePkt < 0) sincePkt = 0;
      if (rxEnded.load() || sincePkt > RX_TIMEOUT_MS) {         // oqim tugadi
        playing = false;
        rxEnded.store(false);
        starveSince = 0;
      } else {
        if (starveSince == 0) starveSince = now;
        if (now - starveSince > UNDERRUN_WAIT_MS) {             // haqiqiy uzilish: zaxirani qayta yig'amiz
          statUnderrun++;
          target += 2;
          if (target > JITTER_MAX_PKTS) target = JITTER_MAX_PKTS;
          jitterTarget.store((uint8_t)target);
          lastChangeMs = now;
          playing = false;
          starveSince = 0;
        }
      }
      vTaskDelay(1);
      continue;
    }
    starveSince = 0;

    // uzoq vaqt uzilishsiz bo'lsa, kechikishni asta kamaytiramiz
    if (target > JITTER_MIN_PKTS && (now - lastChangeMs) > JITTER_RELAX_MS) {
      target--;
      jitterTarget.store((uint8_t)target);
      lastChangeMs = now;
    }

    // ---- 1 paket (10 ms) ijro ----
    rxRing.read(blk, PKT_SAMPLES);
    const bool lastBlk = rxEnded.load() && rxRing.available() == 0;   // oqimning oxirgi bloki: yumshoq tugatamiz
    const int32_t g = (int32_t)spkGainQ8.load();

    for (int i = 0; i < PKT_SAMPLES; i++) {
      int32_t v = ((int32_t)blk[i] * g) >> 8;
      if (v > 32767) v = 32767;
      else if (v < -32768) v = -32768;
      if (fadeIn && i < FADE) v = v * i / FADE;
      if (lastBlk && i >= PKT_SAMPLES - FADE) v = v * (PKT_SAMPLES - 1 - i) / FADE;
      const int32_t a = (v < 0) ? -v : v;
      if (a > winPeak) winPeak = a;
      out[i * 2]     = (int16_t)v;
      out[i * 2 + 1] = (int16_t)v;
    }
    fadeIn = false;

    size_t written = 0;
    i2s_write(I2S_NUM_1, out, sizeof(out), &written, portMAX_DELAY);   // DMA to'lguncha kutadi = real-time sur'at

    if (millis() - winStart >= 1000) {
      rxPeak1s.store((uint16_t)winPeak);
      winPeak = 0;
      winStart = millis();
    }
  }
}

// =====================================================================
//  SERIAL BUYRUQLAR (jonli sozlash)
// =====================================================================
static void printHelp() {
  Serial.println("[CMD] +/-  mikrofon kuchaytirishi (uzatuvchi ratsiyada)");
  Serial.println("[CMD] u/d  dinamik ovozi (qabul qiluvchi ratsiyada)");
  Serial.println("[CMD] g    shovqin eshigini yoqish/o'chirish");
  Serial.println("[CMD] ?    yordam");
}

static void handleSerialCmd(int c) {
  switch (c) {
    case '+':
    case '=': {
      uint32_t v = micGainX100.load();
      v = v * 5 / 4 + 1;
      if (v > 6000) v = 6000;
      micGainX100.store((uint16_t)v);
      Serial.printf("[CMD] mikrofon kuchaytirishi = %lu.%02lux  (MIC_GAIN ga shuni yozing)\n",
                    (unsigned long)(v / 100), (unsigned long)(v % 100));
    } break;
    case '-': {
      uint32_t v = micGainX100.load();
      v = v * 4 / 5;
      if (v < 100) v = 100;
      micGainX100.store((uint16_t)v);
      Serial.printf("[CMD] mikrofon kuchaytirishi = %lu.%02lux  (MIC_GAIN ga shuni yozing)\n",
                    (unsigned long)(v / 100), (unsigned long)(v % 100));
    } break;
    case 'u': {
      uint32_t v = spkGainQ8.load();
      v = v * 5 / 4 + 1;
      if (v > 1024) v = 1024;
      spkGainQ8.store((uint16_t)v);
      Serial.printf("[CMD] dinamik ovozi = %lu  (SPK_GAIN_Q8 ga shuni yozing; 256 = 1.0x)\n", (unsigned long)v);
    } break;
    case 'd': {
      uint32_t v = spkGainQ8.load();
      v = v * 4 / 5;
      if (v < 32) v = 32;
      spkGainQ8.store((uint16_t)v);
      Serial.printf("[CMD] dinamik ovozi = %lu  (SPK_GAIN_Q8 ga shuni yozing; 256 = 1.0x)\n", (unsigned long)v);
    } break;
    case 'g': {
      const bool nv = !gateEnabled.load();
      gateEnabled.store(nv);
      Serial.printf("[CMD] shovqin eshigi: %s\n", nv ? "YOQILGAN" : "O'CHIRILGAN");
    } break;
    case '?':
      printHelp();
      break;
    default:
      break;
  }
}

// =====================================================================
//  SETUP / LOOP
// =====================================================================
void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println();
  Serial.println("=== ESP32-S3 PTT Ratsiya (ESP-NOW v2) ===");

  const esp_reset_reason_t rr = esp_reset_reason();
  if (rr == ESP_RST_POWERON) rtcBootCount = 0;
  rtcBootCount++;
  Serial.printf("[BOOT] reset sababi: %s | ishga tushish #%lu\n", resetReasonName(rr), (unsigned long)rtcBootCount);
  if (rr == ESP_RST_BROWNOUT) {
    Serial.println("[BOOT] OGOHLANTIRISH: kuchlanish tushib ketgan. 5V manba kamida 1A bersin, ESP32 va MAX98357A VIN ga 100-470uF + 100nF qo'ying.");
  }

  pinMode(PIN_PTT, INPUT_PULLUP);
  buildUlawTable();

  // ---- 1. Dinamik birinchi: "tiit" quvvat va kuchaytirgichni tasdiqlaydi ----
  spkInstalled = initSpkI2S();
  if (spkInstalled) {
    Serial.println("[I2S1] dinamik OK");
    playBeep(1000.0f, 100, 6000);
    playSilence(60);
  } else {
    Serial.printf("[I2S1] XATO: %s\n", esp_err_to_name(spkErr));
  }

  // ---- 2. Mikrofon ----
  micInstalled = initMicI2S();
  if (micInstalled) {
    Serial.println("[I2S0] mikrofon OK");
    micSelfTest();
  } else {
    Serial.printf("[I2S0] XATO: %s\n", esp_err_to_name(micErr));
  }

  // ---- 3. ESP-NOW (3 marta urinadi, dastur to'xtab qolmaydi) ----
  for (int i = 0; i < 3 && !espnowOk; i++) {
    if (i > 0) {
      esp_now_deinit();
      delay(200);
    }
    espnowOk = initEspNow();
  }

  // ---- 4. Ovozli natija ----
  const bool micBad = !micInstalled || !micReadOk || micRms[MIC_SLOT] < 0.3f;
  if (spkInstalled) {
    if (espnowOk && !micBad && rr != ESP_RST_BROWNOUT) {
      playBeep(1600.0f, 100, 6000);
      playSilence(60);
    } else {
      if (!espnowOk)           { playBeepN(400.0f, 120, 3); playSilence(300); }
      if (micBad)              { playBeepN(400.0f, 120, 2); playSilence(300); }
      if (rr == ESP_RST_BROWNOUT) playBeepN(400.0f, 120, 4);
    }
  }

  // ---- 5. Tasklar ----
  if (espnowOk)     xTaskCreatePinnedToCore(netTask, "net", 4096, NULL, 5, NULL, 0);
  if (micInstalled) xTaskCreatePinnedToCore(micTask, "mic", 6144, NULL, 4, NULL, 1);
  if (spkInstalled) xTaskCreatePinnedToCore(spkTask, "spk", 5120, NULL, 4, NULL, 1);

  Serial.printf("Tayyor. PTT (GPIO%d) ni bosib turing va gapiring.\n", PIN_PTT);
  printHelp();
}

void loop() {
  // ---- Serial buyruqlar ----
  while (Serial.available() > 0) handleSerialCmd(Serial.read());

  // ---- PTT debounce ----
  static bool     lastRead = false;
  static bool     stable = false;
  static uint32_t tChange = 0;

  const bool pressed = (digitalRead(PIN_PTT) == LOW);
  if (pressed != lastRead) {
    lastRead = pressed;
    tChange = millis();
  }
  if ((millis() - tChange) > PTT_DEBOUNCE_MS && pressed != stable) {
    stable = pressed;
    if (stable && !espnowOk) {
      Serial.println("[PTT] bosildi, LEKIN ESP-NOW ishga tushmagan - uzatib bo'lmaydi");
    } else {
      pttRequested.store(stable);
      Serial.println(stable ? "[PTT] BOSILDI  -> TX" : "[PTT] QO'YILDI -> RX");
      if (stable && !(lastPeerMs.load() != 0 && millis() - lastPeerMs.load() < PEER_ALIVE_MS)) {
        Serial.println("[PTT] eslatma: ikkinchi ratsiya hozir ko'rinmayapti (beacon kelmayapti)");
      }
    }
  }

  // ---- Aloqa holati (ikkinchi ratsiya ko'rindi / yo'qoldi) ----
  static bool peerAlive = false;
  const uint32_t lp = lastPeerMs.load();
  const bool alive = (lp != 0) && ((millis() - lp) < PEER_ALIVE_MS);
  if (alive != peerAlive) {
    peerAlive = alive;
    if (alive) {
      Serial.printf("[LINK] ikkinchi ratsiya TOPILDI (RSSI=%d dBm)\n", (int)peerRssi.load());
      beepReq.store(1);
    } else {
      Serial.println("[LINK] ikkinchi ratsiya YO'QOLDI (paket kelmayapti)");
    }
  }

  // ---- Serial statistika (2 s da bir marta) ----
  static uint32_t lastPrint = 0;
  if (millis() - lastPrint >= 2000) {
    lastPrint = millis();
    const unsigned long rxp = (unsigned long)statRxPkts.load();
    const unsigned long lost = (unsigned long)statLost.load();
    const float lossPct = (rxp + lost) ? (100.0f * (float)lost / (float)(rxp + lost)) : 0.0f;
    const unsigned long mg = (unsigned long)micGainX100.load();
    const unsigned long sg = (unsigned long)spkGainQ8.load();

    Serial.printf("[%s] link=%s rssi=%d | RX: pkt=%lu lost=%lu (%.1f%%) underrun=%lu catchup=%lu jitter=%upkt peak=%u dup=%lu ringDrop=%lu | "
                  "TX: pkt=%lu err=%lu drop=%lu | MIC: rms=%.1f noise=%.1f outPeak=%u gate=%u%% gain=%lu.%02lux %s | SPK=%lu/256\n",
                  radioMode.load() == MODE_TX ? "TX" : "RX",
                  alive ? "BOR" : "YO'Q", (int)peerRssi.load(),
                  rxp, lost, lossPct,
                  (unsigned long)statUnderrun.load(), (unsigned long)statCatchup.load(),
                  (unsigned)jitterTarget.load(), (unsigned)rxPeak1s.load(),
                  (unsigned long)statDup.load(), (unsigned long)statRingDrop.load(),
                  (unsigned long)statTxPkts.load(), (unsigned long)statTxErr.load(), (unsigned long)statTxDrop.load(),
                  (float)micRmsX10.load() / 10.0f, (float)micNoiseX10.load() / 10.0f,
                  (unsigned)micOutPeak.load(), (unsigned)gateOpenPct.load(),
                  mg / 100, mg % 100, gateEnabled.load() ? "gate=ON" : "gate=OFF", sg);
    rxPeak1s.store(0);
    if (statTxErr.load() > 0 && lastSendErr != ESP_OK) {
      Serial.printf("      oxirgi yuborish xatosi: %s\n", esp_err_to_name(lastSendErr));
    }
    if (statMicErr.load() > 0) {
      Serial.printf("      mikrofon o'qish xatolari: %lu\n", (unsigned long)statMicErr.load());
    }
  }

  delay(2);
}