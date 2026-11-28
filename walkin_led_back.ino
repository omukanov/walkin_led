/*
  walkin_led — подсветка коридора адресной лентой WS2811 12В
  Arduino Nano (ATmega328P, 5 В)

  Подключение:
    D3  — PIR №1 (начало полосы, «A»)
    D4  — PIR №2 (конец полосы, «B»)
    A0  — фоторезистор (если AUTO_BRIGHT 1)
    D12 — данные ленты
    +12 В / GND — питание ленты, земля общая с платой
    +5 В / GND — питание датчиков

  Логика:
    - не горит + любой датчик -> волна зажигания от него
    - горит + противоположный датчик -> волна гашения
    - во время гашения любое движение -> зажигаем заново
    - светло (AUTO_BRIGHT 1) -> не зажигаем

  Библиотека: Adafruit NeoPixel
*/

#include <Adafruit_NeoPixel.h>

// ============================ НАСТРОЙКИ ============================

// ---- Железо ----
#define LED_AMOUNT        70      // ЧИСЛО ЧИПОВ ленты (WS2811 12В: 1 чип = 3 светодиода!)
#define DATA_PIN          12      // пин данных ленты (D12)
#define PIR_A_PIN          3      // пин датчика «A» — у начала полосы (D3)
#define PIR_B_PIN          4      // пин датчика «B» — у конца полосы (D4)
#define PHOTO_PIN         A0      // аналоговый пин фоторезистора (A0)

// ---- Анимация волны ----
#define WAVE_DURATION_MS 3500     // за сколько миллисекунд волна проходит всю полосу
#define FEATHER_PX         6      // ширина мягкого края волны в чипах

// ---- Датчик света (день/ночь) ----
#define AUTO_BRIGHT        1      // 1 — учитывать фоторезистор; 0 — всегда как ночью
#define NIGHT_PHOTO_MAX  170      // порог фоторезистора: выше = светло
#define PHOTO_HYST        10      // гистерезис порога
#define MAX_BRIGHT       200      // яркость при движении, 0..255
#define NIGHT_LEVEL        0      // дежурный свет в покое, 0..255

// ---- Датчики движения ----
#define SENSOR_HOLD_MS    80      // антидребезг, мс
#define PIR_A_ACTIVE_HIGH  1      // 1 — активен HIGH; 0 — если выход инверсный
#define PIR_B_ACTIVE_HIGH  1      // 1 — активен HIGH; 0 — если выход инверсный

// ---- Режимы работы ----
#define SELF_TEST          0      // 1 — прогон волны A->B при старте
#define SENSOR_TEST        0      // 1 — режим проверки датчиков
#define STRIP_REVERSED     0      // 1 — если волна бежит не с той стороны
#define DEBUG              1      // 1 — печать событий в Serial

// ---- Тайминги ----
#define FRAME_MS          20      // период кадра анимации, мс

// ---- Поведение датчиков ----
#define TIMEOUT_SEC       10      // гашение по бездействию, секунд
#define OFF_ON_SECOND_SENSOR 1    // 1 — второй датчик гасит ленту; 0 — только по таймауту
#define MIN_ON_MS          0      // минимальное время горения до гашения вторым датчиком (0 — сразу)
#define PAUSE_MS        2000      // сколько сработавший датчик ждёт второго (≈ выдержка PIR ~2 с)

// ---- Тип ленты ----
#define LED_TYPE_NEO (NEO_GRB + NEO_KHZ800)   // WS2811/WS2812: GRB, 800 кГц
// ===================================================================

Adafruit_NeoPixel strip(LED_AMOUNT, DATA_PIN, LED_TYPE_NEO);

// гамма 2.2
const uint8_t gamma8[] PROGMEM = {
    0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   1,
    1,   1,   1,   1,   1,   1,   1,   1,   1,   2,   2,   2,   2,   2,   2,   2,
    3,   3,   3,   3,   3,   4,   4,   4,   4,   5,   5,   5,   5,   6,   6,   6,
    6,   7,   7,   7,   8,   8,   8,   9,   9,   9,  10,  10,  11,  11,  11,  12,
   12,  13,  13,  13,  14,  14,  15,  15,  16,  16,  17,  17,  18,  18,  19,  19,
   20,  20,  21,  22,  22,  23,  23,  24,  25,  25,  26,  26,  27,  28,  28,  29,
   30,  30,  31,  32,  33,  33,  34,  35,  35,  36,  37,  38,  39,  39,  40,  41,
   42,  43,  43,  44,  45,  46,  47,  48,  49,  49,  50,  51,  52,  53,  54,  55,
   56,  57,  58,  59,  60,  61,  62,  63,  64,  65,  66,  67,  68,  69,  70,  71,
   73,  74,  75,  76,  77,  78,  79,  81,  82,  83,  84,  85,  87,  88,  89,  90,
   91,  93,  94,  95,  97,  98,  99, 100, 102, 103, 105, 106, 107, 109, 110, 111,
  113, 114, 116, 117, 119, 120, 121, 123, 124, 126, 127, 129, 130, 132, 133, 135,
  137, 138, 140, 141, 143, 145, 146, 148, 149, 151, 153, 154, 156, 158, 159, 161,
  163, 165, 166, 168, 170, 172, 173, 175, 177, 179, 181, 182, 184, 186, 188, 190,
  192, 194, 196, 197, 199, 201, 203, 205, 207, 209, 211, 213, 215, 217, 219, 221,
  223, 225, 227, 229, 231, 234, 236, 238, 240, 242, 244, 246, 248, 251, 253, 255,
};

enum Phase : uint8_t { PH_OFF, PH_IN, PH_ON, PH_OUT };

Phase    gPhase   = PH_OFF;
int8_t   gLitFrom = 0;              // +1 A, -1 B, 0 — не горит
int8_t   gWaveDir = 1;              // +1 A->B, -1 B->A
uint32_t gHeadQ   = 0;              // фронт волны, 1/256 чипа
uint32_t gLastFrame = 0;
uint8_t  gBright  = MAX_BRIGHT;
bool     gNight   = true;
bool     gRedraw  = true;

uint32_t gLastMotion = 0;          // время последнего движения
uint32_t gLitSince   = 0;          // когда включили (для MIN_ON_MS)
int8_t   gArmed      = 0;          // +1 ждём A, -1 ждём B, 0 — разрешены оба
uint32_t gArmedUntil = 0;          // до какого момента пауза
bool     gPendingDrain = false;    // второй датчик сработал во время волны

const uint32_t HEAD_MAX = ((uint32_t)LED_AMOUNT + FEATHER_PX) << 8;
const uint32_t STEP_Q   = ((uint32_t)LED_AMOUNT + FEATHER_PX) * 256UL * FRAME_MS / WAVE_DURATION_MS;

struct Pir {
  uint8_t  pin;
  bool     invert;
  bool     state;
  bool     raw;
  uint32_t tRaw;
};

Pir gPirA = { PIR_A_PIN, !PIR_A_ACTIVE_HIGH, false, false, 0 };
Pir gPirB = { PIR_B_PIN, !PIR_B_ACTIVE_HIGH, false, false, 0 };

bool pollPir(Pir &p, uint32_t now) {
  bool r = digitalRead(p.pin);
  if (p.invert) r = !r;

  if (r != p.raw) { p.raw = r; p.tRaw = now; }
  if ((now - p.tRaw) >= SENSOR_HOLD_MS && r != p.state) {
    p.state = r;
    return r;
  }
  return false;
}

void pollPhoto(uint32_t now) {
#if AUTO_BRIGHT
  static uint32_t tmr = 0;
  static int smooth = 0;
  if ((now - tmr) < 500) return;
  tmr = now;
  int raw = analogRead(PHOTO_PIN);
  smooth = (smooth == 0) ? raw : (smooth * 3 + raw) / 4;
  bool wasNight = gNight;
  if (!gNight && smooth < (NIGHT_PHOTO_MAX - PHOTO_HYST))      gNight = true;
  else if (gNight && smooth > (NIGHT_PHOTO_MAX + PHOTO_HYST))  gNight = false;
  uint8_t nb = gNight ? MAX_BRIGHT : 0;
  if (nb != gBright) { gBright = nb; gRedraw = true; }
  if (wasNight != gNight) gRedraw = true;
#else
  (void)now;
  gNight  = true;
  gBright = MAX_BRIGHT;
#endif
}

void render() {
  if (gPhase == PH_OFF) {
    uint8_t v = gNight ? NIGHT_LEVEL : 0;
    for (uint16_t i = 0; i < LED_AMOUNT; i++) strip.setPixelColor(i, v, v, v);
    strip.show();
    return;
  }

  for (uint16_t i = 0; i < LED_AMOUNT; i++) {
    int16_t u = (gWaveDir > 0) ? (int16_t)i : (int16_t)(LED_AMOUNT - 1 - i);
    int32_t num = (int32_t)gHeadQ - ((int32_t)u << 8);

    int32_t k;
    if (gPhase == PH_IN)       k = num * 255 / ((int32_t)FEATHER_PX * 256);
    else if (gPhase == PH_OUT) k = 255 - num * 255 / ((int32_t)FEATHER_PX * 256);
    else                       k = 255;
    if (k < 0) k = 0; else if (k > 255) k = 255;

    uint8_t g = pgm_read_byte(&gamma8[(uint8_t)k]);
    uint8_t v = (uint16_t)g * gBright >> 8;

    uint16_t idx = STRIP_REVERSED ? (uint16_t)(LED_AMOUNT - 1 - i) : i;
    strip.setPixelColor(idx, v, v, v);
  }
  strip.show();
}

void onMotion(int8_t from) {
  uint32_t now = millis();

  // пауза истекла — снова разрешаем оба датчика
  if (gArmed != 0 && (int32_t)(now - gArmedUntil) >= 0) gArmed = 0;

  gLastMotion = now;             // любое движение продлевает таймаут

#if DEBUG
  Serial.print(F("motion ")); Serial.print(from > 0 ? F("A") : F("B"));
  Serial.print(F("  phase=")); Serial.println((uint8_t)gPhase);
#endif

  // сработавший датчик ждёт второго: пока он в паузе, ленту не трогает
  if (gArmed != 0 && from != gArmed) {
#if DEBUG
    Serial.print(F("skip ")); Serial.print(from > 0 ? F("A") : F("B"));
    Serial.print(F("  (waiting ")); Serial.print(gArmed > 0 ? F("A") : F("B"));
    Serial.println(F(")"));
#endif
    return;
  }

  switch (gPhase) {
    case PH_OFF:
      gWaveDir = from; gLitFrom = from; gHeadQ = 0; gPhase = PH_IN;
      gLitSince = now;
      gArmed = -from; gArmedUntil = now + PAUSE_MS;
      render();
      break;

    case PH_IN:
      if (OFF_ON_SECOND_SENSOR && from != gLitFrom &&
          (now - gLitSince) >= MIN_ON_MS) {
        gPendingDrain = true;    // погасим сразу, как только волна дойдёт
        gArmed = -from; gArmedUntil = now + PAUSE_MS;
      }
      break;

    case PH_ON:
      if (OFF_ON_SECOND_SENSOR && from != gLitFrom &&
          (now - gLitSince) >= MIN_ON_MS) {
        gPhase = PH_OUT;
        gHeadQ = 0;
        gArmed = -from; gArmedUntil = now + PAUSE_MS;
#if DEBUG
        Serial.println(F(">>> DRAIN"));
#endif
        render();
      }
      break;

    case PH_OUT:
      gWaveDir = from; gLitFrom = from; gHeadQ = 0; gPhase = PH_IN;
      gLitSince = now;
      gArmed = -from; gArmedUntil = now + PAUSE_MS;
      render();
      break;
  }
}

void updateWave(uint32_t now) {
  if ((now - gLastFrame) < FRAME_MS) return;
  gLastFrame = now;

  if (gPhase == PH_IN || gPhase == PH_OUT) {
    gHeadQ += STEP_Q;
    if (gHeadQ >= HEAD_MAX) {
      gHeadQ = 0;
      if (gPhase == PH_IN) {
        if (gPendingDrain) {      // второй датчик сработал во время волны
          gPendingDrain = false;
          gPhase = PH_OUT;
#if DEBUG
          Serial.println(F("phase -> DRAIN (pending)"));
#endif
        } else {
          gPhase = PH_ON;
          gLastMotion = now;
#if DEBUG
          Serial.println(F("phase -> ON"));
#endif
        }
      } else {
        gPhase = PH_OFF;
        gLitFrom = 0;
        gRedraw = true;
#if DEBUG
        Serial.println(F("phase -> OFF"));
#endif
      }
    }
    render();
    return;
  }

  if (gPhase == PH_ON && (now - gLastMotion) >= (uint32_t)TIMEOUT_SEC * 1000UL) {
    gPhase = PH_OUT;
    gHeadQ = 0;
    gArmed = 0;                  // никто не прошёл — оба датчика свободны
#if DEBUG
    Serial.println(F(">>> DRAIN (timeout)"));
#endif
    render();
    return;
  }

  if (gRedraw) { gRedraw = false; render(); }
}

void sensorTest(uint32_t now) {
  static uint32_t tMark = 0;
  static bool lastA = false, lastB = false;

  bool rawA = digitalRead(PIR_A_PIN);
  bool rawB = digitalRead(PIR_B_PIN);
  bool a = (rawA == (PIR_A_ACTIVE_HIGH != 0));
  bool b = (rawB == (PIR_B_ACTIVE_HIGH != 0));

  if (a && !lastA) {
    strip.clear(); strip.setPixelColor(0, 255, 255, 255); strip.show();
    tMark = now; Serial.println(F("! A"));
  }
  if (b && !lastB) {
    strip.clear(); strip.setPixelColor(LED_AMOUNT - 1, 255, 255, 255); strip.show();
    tMark = now; Serial.println(F("! B"));
  }
  lastA = a; lastB = b;
  if (tMark && (now - tMark) > 400) { strip.clear(); strip.show(); tMark = 0; }
}

void setup() {
  pinMode(PIR_A_PIN, INPUT);
  pinMode(PIR_B_PIN, INPUT);
#if DEBUG
  Serial.begin(115200);
  Serial.println(F("walkin_led start"));
#endif
  strip.begin();
  strip.setBrightness(255);
  strip.clear();
  strip.show();
  gBright = MAX_BRIGHT;
  gNight  = true;
  gPhase  = PH_OFF;
  gLitFrom = 0;
  render();
}

void loop() {
  uint32_t now = millis();

#if SENSOR_TEST
  sensorTest(now);
  return;
#endif

  pollPhoto(now);

  if (pollPir(gPirA, now)) onMotion(+1);
  if (pollPir(gPirB, now)) onMotion(-1);

  updateWave(now);

#if DEBUG
  static uint32_t tPins = 0;
  if ((now - tPins) >= 500) {
    tPins = now;
    Serial.print(F("pins A=")); Serial.print(digitalRead(PIR_A_PIN));
    Serial.print(F("  B="));    Serial.println(digitalRead(PIR_B_PIN));
  }
#endif
}