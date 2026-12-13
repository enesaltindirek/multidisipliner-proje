#pragma GCC optimize ("O3")

// Kütüphaneler
#ifdef ARDUINO
#include <Arduino.h>
#include <driver/i2s_std.h>
#include <esp_heap_caps.h>
#endif
#include <string.h>
#include <stdint.h>
#include <math.h>
#ifdef ARDUINO_ARCH_ESP32
#include <esp_attr.h>
#else
#define IRAM_ATTR
#endif

// Ayarlar
namespace pedal {
constexpr int SR = 48000, BLOCK = 64, LINES = 8, PRE = 16384, CAP = 4224;
constexpr float OUT_TRIM = 0.5305f, PI_F = 3.14159265f;
enum Pot { VOL, MIX, RANGE_LOW, RANGE_HIGH, PRE_MS, DECAY, BASS, DAMP, SIZE, MOD, COUNT };
// Kontroller
struct Controls { float p[COUNT]; int type; bool on; };

// Yumuşatma
inline float moveTo(float x, float to, float rate, float eps = 0.00001f) {
  return fabsf(to - x) < eps ? to : x + rate * (to - x);
}
// Plan
struct Tone { float delay, mid, band, top, cut; };
struct Plan {
  Controls c;
  float vol, lowHz, highHz, hp, lp, decay, bass, pre, depth, rate, diffusion;
  Tone line[LINES];
};
struct Buffers { float *pre, *line[LINES]; };

// Filtreler
constexpr float G_BASS = 0.0117815175f, G_TREBLE = 0.1989123674f, Q2 = 1.41421356f;
// Tipler
constexpr int lengths[3][LINES] = {
  {1409, 1607, 1847, 2081, 2309, 2549, 2767, 3019},
  {1471, 1847, 2239, 2549, 2927, 3359, 3761, 4091},
  {2141, 2447, 2699, 3019, 3299, 3593, 3919, 4159}
};

// Asal
static int nextPrime(int n) {
  for (n |= 1; ; n += 2) {
    int d = 3;
    while (d*d <= n && n % d) d += 2;
    if (d*d > n) return n;
  }
}

// Tasarım
Plan design(const Controls &c) {
  Plan p{};
  p.c = c;
  const float *v = c.p;
  p.vol = v[VOL] < 0.02f ? 0 : powf(10, (-24 + 36*v[VOL])/20);
  p.lowHz = 20 * powf(25, v[RANGE_LOW]); p.highHz = 1000 * powf(16, v[RANGE_HIGH]);
  p.hp = tanf(PI_F*p.lowHz/SR); p.lp = tanf(PI_F*p.highHz/SR);
  p.pre = roundf(0.3f*SR*v[PRE_MS]);
  p.depth = 12*v[MOD]; p.rate = 0.3f + 1.2f*v[MOD];
  p.diffusion = 0.4f + 0.15f*c.type;
  p.decay = 0.2f * powf(100, v[DECAY]); p.bass = 0.1f * powf(10, v[BASS]);
  const float treble = powf(0.2f, v[DAMP]);
  for (int j = 0; j < LINES; ++j) {
    Tone &t = p.line[j];
    t.delay = nextPrime(int(lengths[c.type][j] * (0.35f + 0.65f*v[SIZE])));
    const float a = -6.90775528f*t.delay/(SR*p.decay);
    t.mid = expf(a);
    t.top = expf(a/treble);
    t.band = sqrtf(2*t.mid*t.top);
    t.cut = 1 - expf(a*(1/p.bass - 1));
  }
  return p;
}

// Katsayı
struct Coeff {
  float g, inv;
  constexpr Coeff(float k) : g(k), inv(1/(1+k*(k+Q2))) {}
};
// Filtre
struct Filter {
  float s1, s2;
  float lp(float x, Coeff c, float &bp) {
    bp = (s1 + c.g*(x-s2)) * c.inv;
    float y = s2 + c.g*bp;
    s1 = 2*bp - s1;
    s2 = 2*y - s2;
    return y;
  }
};
// Hat
struct Line {
  Filter shelf, low1, low2;
  Tone t;
  float feedback(float x) {
    float bp, tmp, lp = shelf.lp(x, G_TREBLE, bp);
    x = t.top*(x - Q2*bp - lp) + t.band*bp + t.mid*lp;
    float bass = low2.lp(low1.lp(x, G_BASS, bp), G_BASS, tmp);
    return (x - 2*Q2*bp) - t.cut*bass;
  }
};

// Durum
static struct {
  Line line[LINES];
  Filter hp, lp;
  float ap[3][512], phase, depth, delay, hpG, lpG, diffusion;
  int pos, pre, apPos, age;
} fdn;

// Mikser
static struct { float dry, wet, vol, on, noise; } mixer;

// Başlatma
void start(const Plan &p) {
  mixer = {1, 0, 1, 0, 1e-15f};
  memset(&fdn, 0, sizeof(fdn));
  for (int j = 0; j < LINES; ++j) fdn.line[j].t = p.line[j];
  fdn.delay = p.pre; fdn.depth = p.depth; fdn.diffusion = p.diffusion;
  fdn.hpG = p.hp; fdn.lpG = p.lp;
}

// Gecikme
static inline float read(const float *buf, int size, int w, float d) {
  int n = int(d), i = w - n;
  if (n > fdn.age) return 0;
  if (i < 0) i += size;
  float prev = n == fdn.age ? 0 : buf[i ? i-1 : size-1];
  return buf[i] + (d-n)*(prev-buf[i]);
}

// Matris
static inline void hadamard(float *x) {
  for (int h = 1; h < LINES; h *= 2)
    for (int i = 0; i < LINES; i += 2*h)
      for (int j = i; j < i+h; ++j) {
        float a = x[j], b = x[j+h];
        x[j] = a+b; x[j+h] = a-b;
      }
}

// FDN
void IRAM_ATTR runFdn(const Plan &p, Buffers &b, const float *in, float *wet, int n) {
  float d[LINES], step[LINES], from[LINES] = {}, to[LINES] = {};
  if (p.depth || fdn.depth) {
    from[0] = fdn.depth*sinf(fdn.phase); from[1] = fdn.depth*cosf(fdn.phase);
    fdn.depth = moveTo(fdn.depth, p.depth, 0.08f);
    fdn.phase += 2*PI_F*p.rate*n/SR;
    if (fdn.phase >= 2*PI_F) fdn.phase -= 2*PI_F;
    to[0] = fdn.depth*sinf(fdn.phase); to[1] = fdn.depth*cosf(fdn.phase);
    from[2] = -from[0]; from[3] = -from[1];
    to[2] = -to[0]; to[3] = -to[1];
  }
  for (int j = 0; j < LINES; ++j) {
    Tone &t = fdn.line[j].t;
    const Tone &u = p.line[j];
    d[j] = t.delay + from[j];
    t.delay = moveTo(t.delay, u.delay, 0.03f, 0.01f);
    step[j] = (t.delay + to[j] - d[j])/n;
    t.mid = moveTo(t.mid, u.mid, 0.08f);
    t.top = moveTo(t.top, u.top, 0.08f);
    t.band = moveTo(t.band, u.band, 0.08f);
    t.cut = moveTo(t.cut, u.cut, 0.08f);
  }
  fdn.hpG = moveTo(fdn.hpG, p.hp, 0.08f);
  fdn.lpG = moveTo(fdn.lpG, p.lp, 0.08f);
  fdn.diffusion = moveTo(fdn.diffusion, p.diffusion, 0.08f);
  float pre = fdn.delay;
  fdn.delay = moveTo(pre, p.pre, 0.08f, 0.01f);
  float dp = (fdn.delay-pre)/n;
  const Coeff hp(fdn.hpG), lp(fdn.lpG);
  for (int k = 0; k < n; ++k) {
    float bp, x = in[k];
    float lo = fdn.hp.lp(x, hp, bp);
    x = x - lo - Q2*bp;
    b.pre[fdn.pre] = fdn.lp.lp(x, lp, bp);
    x = read(b.pre, PRE, fdn.pre, pre + k*dp);
    fdn.pre = (fdn.pre + 1) & (PRE-1);
    constexpr int apDelay[] = {113, 241, 337};
    for (int j = 0; j < 3; ++j) {
      float z = fdn.ap[j][(fdn.apPos-apDelay[j]) & 511];
      float v = x + fdn.diffusion*z;
      fdn.ap[j][fdn.apPos] = v;
      x = z - fdn.diffusion*v;
    }
    fdn.apPos = (fdn.apPos + 1) & 511;
    float f[LINES], sum = 0;
    for (int j = 0; j < LINES; ++j) {
      float z = read(b.line[j], CAP, fdn.pos, d[j] + k*step[j]);
      sum += (j & 1) ? -z : z;
      f[j] = fdn.line[j].feedback(z);
    }
    hadamard(f);
    constexpr float sign[] = {1,-1,1,-1,-1,1,-1,1};
    for (int j = 0; j < LINES; ++j)
      b.line[j][fdn.pos] = (f[j] + sign[j]*x) * 0.35355339f;
    wet[k] = 0.7f * sum;
    if (++fdn.pos == CAP) fdn.pos = 0;
    if (fdn.age < PRE) ++fdn.age;
  }
}

// Kırpma
static inline float softClip(float x) {
  if (fabsf(x) <= 0.8f) return x;
  return copysignf(0.8f + 0.2f*tanhf(5*(fabsf(x)-0.8f)), x);
}

// İşleme
float IRAM_ATTR process(const Plan &p, Buffers &b, const int32_t *rx, int32_t *tx, int n) {
  if (n <= 0 || n > BLOCK) return 0;
  float in[BLOCK] = {}, wet[BLOCK], peak = 0;
  for (int i = 0; i < n; ++i) {
    float x = rx[2*i] * (1.0f/2147483648.0f);
    peak = fmaxf(peak, fabsf(x));
    mixer.noise = -mixer.noise;
    in[i] = x + mixer.noise;
  }
  runFdn(p, b, in, wet, n);
  float mix = p.c.p[MIX], dryT = fminf(1, 2*(1-mix)), wetT = fminf(1, 2*mix);
  for (int i = 0; i < n; ++i) {
    mixer.dry = moveTo(mixer.dry, dryT, 0.003f, 0.00002f);
    mixer.wet = moveTo(mixer.wet, wetT, 0.003f, 0.00002f);
    mixer.vol = moveTo(mixer.vol, p.vol, 0.003f, 0.00005f);
    mixer.on = moveTo(mixer.on, p.c.on ? 1 : 0, 0.003f, 0.00002f);
    float fx = (in[i]*mixer.dry + wet[i]*mixer.wet)*mixer.vol;
    float y = softClip(mixer.on*fx + (1-mixer.on)*in[i]);
    tx[2*i] = tx[2*i+1] = int32_t(y * OUT_TRIM * 2147483000.0f);
  }
  return peak;
}
}

#ifdef ARDUINO
using namespace pedal;

// Pinler
constexpr int pots[COUNT] = {15,16,18,8,9,10,11,12,13,14};
constexpr int TYPE_L = 39, TYPE_R = 40, FOOT = 47;

// Paylaşım
static i2s_chan_handle_t tx, rx;
static Buffers buffers;
static Plan current, shared;
static Controls controls;
static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

// Sıçrama
struct Switch {
  int value, candidate;
  uint32_t since;
  int read(int raw, bool first = false) {
    if (first) value = raw;
    if (raw != candidate) { candidate = raw; since = millis(); }
    if (millis()-since >= 50) value = candidate;
    return value;
  }
} typeSwitch, footSwitch;

// Anahtarlar
static void readSwitches(Controls &c, bool first) {
  int pos = !digitalRead(TYPE_L) ? 0 : (!digitalRead(TYPE_R) ? 2 : 1);
  c.type = typeSwitch.read(pos, first);
  c.on = footSwitch.read(!digitalRead(FOOT), first);
}

// Potlar
static void readPots(Controls &c, bool first) {
  static float smooth[COUNT];
  for (int i=0; i<COUNT; ++i) {
    analogRead(pots[i]);
    int sum = 0;
    for (int j=0; j<4; ++j) sum += analogRead(pots[i]);
    float v = constrain((sum*0.25f - 40)/4010, 0.f, 1.f);
    smooth[i] += 0.3f*(v - smooth[i]);
    if (first || v==0 || v==1) smooth[i] = c.p[i] = v;
    else if (fabsf(smooth[i]-c.p[i]) > 0.006f) c.p[i] = smooth[i];
  }
}

// Bellek
static float *allocate(int count) {
  size_t bytes = count*sizeof(float);
  float *p = nullptr;
  if (heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT) > bytes + 32768)
    p = (float*)heap_caps_calloc(count, sizeof(float), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  if (!p) p = (float*)heap_caps_calloc(count, sizeof(float), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  while (!p) delay(1000);
  return p;
}

// I2S
static void initAudio() {
  i2s_chan_config_t cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
  cfg.dma_desc_num = 6;
  cfg.dma_frame_num = BLOCK;
  cfg.auto_clear = true;
  ESP_ERROR_CHECK(i2s_new_channel(&cfg, &tx, &rx));
  i2s_std_config_t fmt = {
    .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(SR),
    .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_STEREO),
    .gpio_cfg = {.mclk=GPIO_NUM_4, .bclk=GPIO_NUM_5, .ws=GPIO_NUM_6,
                 .dout=GPIO_NUM_17, .din=GPIO_NUM_7, .invert_flags={}}
  };
  fmt.clk_cfg.mclk_multiple = I2S_MCLK_MULTIPLE_256;
  ESP_ERROR_CHECK(i2s_channel_init_std_mode(tx, &fmt));
  ESP_ERROR_CHECK(i2s_channel_init_std_mode(rx, &fmt));
  for (auto &line : buffers.line) line = allocate(CAP);
  buffers.pre = allocate(PRE);
  ESP_ERROR_CHECK(i2s_channel_enable(tx));
  ESP_ERROR_CHECK(i2s_channel_enable(rx));
}

// Ses
static void audioTask(void *) {
  static int32_t in[2*BLOCK], out[2*BLOCK];
  uint32_t last = millis();
  for (;;) {
    if (millis()-last >= 1000) { last = millis(); vTaskDelay(1); }
    size_t got = 0, sent = 0;
    if (i2s_channel_read(rx, in, sizeof(in), &got, portMAX_DELAY) != ESP_OK || !got || got%8) {
      vTaskDelay(1);
      continue;
    }
    portENTER_CRITICAL(&mux);
    Plan p = shared;
    portEXIT_CRITICAL(&mux);
    process(p, buffers, in, out, got/8);
    i2s_channel_write(tx, out, got, &sent, portMAX_DELAY);
  }
}

// Kurulum
void setup() {
  for (int pin : {TYPE_L,TYPE_R,FOOT}) pinMode(pin, INPUT_PULLUP);
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
  delay(50);
  readSwitches(controls,true);
  readPots(controls,true);
  shared = current = design(controls);
  start(current);
  initAudio();
  xTaskCreatePinnedToCore(audioTask,"audio",8192,nullptr,configMAX_PRIORITIES-2,nullptr,0);
}

// Döngü
void loop() {
  static uint32_t lastRead, lastCalc;
  uint32_t now = millis();
  readSwitches(controls,false);
  if (now-lastRead >= 20) { lastRead = now; readPots(controls,false); }
  bool changed = controls.type != current.c.type;
  for (int j=0; j<COUNT; ++j)
    changed |= fabsf(controls.p[j]-current.c.p[j])>0.004f ||
      ((controls.p[j]==0 || controls.p[j]==1) && controls.p[j]!=current.c.p[j]);
  bool recalc = changed && now-lastCalc>=50;
  if (recalc || controls.on!=current.c.on) {
    if (recalc) { current=design(controls); lastCalc=now; }
    current.c.on=controls.on;
    portENTER_CRITICAL(&mux); shared=current; portEXIT_CRITICAL(&mux);
  }
  delay(2);
}
#endif
