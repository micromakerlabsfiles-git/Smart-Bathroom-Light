/*
 * =============================================================================
 *  Smart Bathroom Light - WCH CH32V006 + 12 V WS2811 strip
 *  Framework: Arduino (PlatformIO)     Flasher: WCH-LinkE (wlink)
 * =============================================================================
 *  Features
 *   - Wasp-in-a-box occupancy logic (door reed switch + microwave radar)
 *   - Day / night auto mode via LDR with hysteresis
 *   - 5 looks: Day, Warm, Night Amber, Spa (4A), Rainbow (4B)
 *   - Non-blocking fade in / fade out, debounced inputs
 *   - Long press = manual bypass (always on, ignores sensors)
 *
 *  Everything is driven by millis(); there are no delay() calls in the loop.
 *  The only blocking code is the WS2811 frame transmit (~0.6 ms per frame),
 *  which runs with interrupts disabled.
 * =============================================================================
 */
#include <Arduino.h>

// ============================== USER CONFIG ==================================
#define NUM_ICS                 20          // WS2811 ICs on the strip (1 IC = 1 pixel)
#define ORDER_RGB               0
#define ORDER_BRG               1
#define ORDER_GRB               2
#define COLOR_ORDER             ORDER_GRB   // set to match your strip (RGB, BRG or GRB)

#define FRAME_MS                20UL        // render period (50 fps)
#define FADE_MS                 1500UL      // fade-in / fade-out duration
#define FADE_STEP               ((255UL * FRAME_MS) / FADE_MS)

#define DOOR_OFF_TIMEOUT_MS     30000UL     // no motion this long -> fade OFF (unless locked)
#define CLOSE_GRACE_MS          10000UL     // motion this soon after door close -> lock ON
#define CLOSE_LOCK_MOTION_ONLY  0           // 1 = lock on close ONLY when motion seen (ignore "light was on")

#define LDR_DAY_HIGH           600          // raw 10-bit ADC above this -> DAY
#define LDR_NIGHT_LOW          400          // raw 10-bit ADC below this -> NIGHT (hysteresis band between)
#define LDR_SCAN_MS            500UL

#define NIGHT_BRIGHT_PCT       30           // Mode 3 brightness (%)
#define BREATH_PERIOD_MS       8000UL       // Spa (4A) breathing cycle
#define RAINBOW_PERIOD_MS      7000UL       // Rainbow (4B) full hue rotation

#define BYPASS_HOLD_MS         2000UL       // long-press threshold
#define DEBOUNCE_MS            30UL         // push-button debounce
#define SENSOR_DEBOUNCE_MS     50UL         // reed switch / radar debounce
#define BLINK_MS               150UL        // bypass confirm blink period

// ============================== PIN MAP ======================================
#define PIN_LED       PC6        // WS2811 data (direct GPIO register write)
#define PIN_MOTION    PC5        // RCWL-0516 OUT (HIGH = motion)
#define PIN_DOOR      PC4        // Reed switch, INPUT_PULLUP (LOW = closed)
#define PIN_PBS       PC7        // Push button, INPUT_PULLUP (LOW = pressed)
#define PIN_LDR       PA2        // LDR voltage divider (ADC)

#define LED_PORT      GPIOC      // GPIO bank of PIN_LED (provided by CH32 core headers)
#define LED_MASK      (1U << 6)  // bit of PIN_LED within LED_PORT

// ====================== WS2811 800 kHz BIT TIMING ============================
// NOP counts for a 48 MHz core (~20.8 ns per instruction). These are starting
// values: calibrate with a logic analyser so that
//   '1' ~ 0.8 us high, ~0.45 us low      '0' ~ 0.4 us high, ~0.85 us low
#define T1H_NOPS   33
#define T1L_NOPS   16
#define T0H_NOPS   14
#define T0L_NOPS   36

// ============================== TYPES & COLOURS ==============================
struct RGB { uint8_t r, g, b; };

enum LightMode : uint8_t {
  MODE_DAY,       // Mode 1: ~6000 K daylight white
  MODE_WARM,      // Mode 2: ~2700 K warm white
  MODE_NIGHT,     // Mode 3: amber, dimmed to NIGHT_BRIGHT_PCT
  MODE_SPA,       // Mode 4A: purple <-> blue breathing
  MODE_RAINBOW,   // Mode 4B: rainbow party
  MODE_COUNT
};

static const RGB COL_DAY   = {255, 249, 253};  // ~6000 K
static const RGB COL_WARM  = {255, 169,  87};  // ~2700 K
static const RGB COL_NIGHT = {255,  90,   0};  // amber
static const RGB COL_SPA_A = { 90,  20, 200};  // purple
static const RGB COL_SPA_B = {  0, 120, 210};  // blue

// ============================== HELPERS ======================================
static inline __attribute__((always_inline)) void wait_nops(uint8_t n) {
  while (n--) __asm__ volatile("nop");
}

static inline uint8_t scale8(uint8_t v, uint8_t s) {
  return (uint16_t)v * s / 255;
}

static inline RGB scaleRGB(RGB c, uint8_t s) {
  return {scale8(c.r, s), scale8(c.g, s), scale8(c.b, s)};
}

static inline uint8_t lerp8(uint8_t a, uint8_t b, uint8_t t) {
  return (uint8_t)(a + ((int16_t)b - a) * t / 255);
}

static RGB lerpRGB(RGB a, RGB b, uint8_t t) {
  return {lerp8(a.r, b.r, t), lerp8(a.g, b.g, t), lerp8(a.b, b.b, t)};
}

// Integer HSV(h, s=255, v=255) -> RGB, h in 0..255
static RGB hueToRGB(uint8_t h) {
  uint8_t region = h / 43;
  uint8_t rem    = (uint8_t)((h - region * 43) * 6);
  uint8_t q      = 255 - rem;
  uint8_t t      = rem;
  switch (region) {
    case 0:  return {255, t, 0};
    case 1:  return {q, 255, 0};
    case 2:  return {0, 255, t};
    case 3:  return {0, q, 255};
    case 4:  return {t, 0, 255};
    default: return {255, 0, q};
  }
}

// Triangle wave 0..255 over 'period' ms (used for breathing)
static uint8_t triangle8(uint32_t now, uint32_t period) {
  uint32_t p    = now % period;
  uint32_t half = period / 2;
  uint32_t v    = (p < half) ? p : (period - p);
  return (uint8_t)(v * 255UL / half);
}

// ============================== WS2811 DRIVER ================================
static uint8_t frameBuf[NUM_ICS * 3];

static void packPixel(uint8_t *p, RGB c) {
#if COLOR_ORDER == ORDER_RGB
  p[0] = c.r; p[1] = c.g; p[2] = c.b;
#elif COLOR_ORDER == ORDER_BRG
  p[0] = c.b; p[1] = c.r; p[2] = c.g;
#else  // ORDER_GRB (most common WS2811 order)
  p[0] = c.g; p[1] = c.r; p[2] = c.b;
#endif
}

// Transmit a byte buffer on PIN_LED. Interrupts are masked for the duration
// of the frame (~0.6 ms for 20 ICs) and restored before the latch delay.
static void ws_send(const uint8_t *buf, uint16_t len) {
  noInterrupts();
  for (uint16_t i = 0; i < len; i++) {
    uint8_t b = buf[i];
    for (int8_t bit = 7; bit >= 0; bit--) {
      LED_PORT->BSHR = LED_MASK;                // line HIGH
      if (b & (1U << bit)) {
        wait_nops(T1H_NOPS);
        LED_PORT->BCR = LED_MASK;               // line LOW
        wait_nops(T1L_NOPS);
      } else {
        wait_nops(T0H_NOPS);
        LED_PORT->BCR = LED_MASK;
        wait_nops(T0L_NOPS);
      }
    }
  }
  interrupts();
  delayMicroseconds(300);                       // latch / reset (>50 us required)
}

// ============================== STATE ========================================
static LightMode mode     = MODE_DAY;   // currently selected look
static bool lightOn       = false;      // logical target: light should be on
static bool bypass        = false;      // manual bypass (sensors ignored)
static bool locked        = false;      // wasp-in-box occupancy lock
static bool doorOpen      = false;
static bool motion        = false;
static bool isDay         = true;       // LDR result with hysteresis
static uint8_t fade       = 0;          // 0..255 current output brightness
static uint32_t lastMotionMs = 0;
static uint32_t closedAtMs   = 0;
static uint32_t lastFrameMs  = 0;
static uint32_t pbsPressMs   = 0;
static bool     longDone     = false;

static uint8_t  blinkToggles = 0;
static bool     blinkOn      = false;
static uint32_t blinkNextMs  = 0;

struct Debounce { bool stable = false; bool last = false; uint32_t since = 0; };
static Debounce dDoor, dMotion, dPbs;

// Returns true when the debounced state changes
static bool debounce(Debounce &d, bool raw, uint32_t now, uint32_t ms) {
  if (raw != d.last) { d.last = raw; d.since = now; }
  if (raw != d.stable && (now - d.since) >= ms) {
    d.stable = raw;
    return true;
  }
  return false;
}

// ============================== LOGIC ========================================
static void startAuto() {
  // Automatic turn-on: Daylight if bright, Night Amber if dark
  mode    = isDay ? MODE_DAY : MODE_NIGHT;
  lightOn = true;
}

static void lockOn() {
  locked = true;
  if (!lightOn) startAuto();
}

static void startBlink(uint8_t times) {
  blinkToggles = times * 2;
  blinkOn      = false;
  blinkNextMs  = millis();
}

static void onDoorOpened(uint32_t now) {
  if (bypass) return;
  locked      = false;               // door opened -> release occupancy lock
  lastMotionMs = now;                // restart the no-motion timer
  if (!lightOn) startAuto();         // door opened -> fade ON
}

static void onDoorClosed(uint32_t now) {
  closedAtMs = now;
  if (bypass) return;
  if (lightOn && !CLOSE_LOCK_MOTION_ONLY) lockOn();
}

static void updateOccupancy(uint32_t now) {
  if (bypass) return;

  if (motion) {
    lastMotionMs = now;
    // Motion while the door is open -> ensure light is ON
    if (doorOpen && !lightOn) startAuto();
    // Motion shortly after the door closed -> lock occupancy ON
    if (!doorOpen && !locked && (now - closedAtMs) <= CLOSE_GRACE_MS) lockOn();
  }

  // No motion for DOOR_OFF_TIMEOUT_MS and not locked -> fade OFF
  if (lightOn && !locked && (now - lastMotionMs) > DOOR_OFF_TIMEOUT_MS) {
    lightOn = false;
  }
}

// Push-button: short press (see README for behaviour summary)
static void onShortPress() {
  if (!lightOn) {                               // OFF -> ON in the remembered mode
    lightOn = true;
    return;
  }
  if (mode == MODE_RAINBOW) {                   // after 4B, press turns OFF (reset to Day)
    lightOn = false;
    mode    = MODE_DAY;
    return;
  }
  mode = (LightMode)(mode + 1);                 // cycle to next look
}

// Push-button: long press (> BYPASS_HOLD_MS) toggles manual bypass
static void onLongPress() {
  bypass = !bypass;
  locked = false;
  if (bypass) {
    lightOn = true;                             // keep current mode permanently ON
  } else {
    lastMotionMs = millis();                    // hand control back; timer restarts
  }
  startBlink(2);                                // confirm: blink twice
}

// LDR sampling with hysteresis (average of 4 reads, every LDR_SCAN_MS)
static void updateDayNight(uint32_t now) {
  static uint32_t lastScan = 0;
  if (now - lastScan < LDR_SCAN_MS) return;
  lastScan = now;

  uint32_t sum = 0;
  for (uint8_t i = 0; i < 4; i++) sum += analogRead(PIN_LDR);
  uint16_t raw = sum / 4;

  if (isDay && raw < LDR_NIGHT_LOW)       isDay = false;
  else if (!isDay && raw > LDR_DAY_HIGH)  isDay = true;
}

// ============================== RENDERING ====================================
static RGB colorFor(LightMode m, uint8_t idx, uint32_t now) {
  switch (m) {
    case MODE_DAY:   return COL_DAY;
    case MODE_WARM:  return COL_WARM;
    case MODE_NIGHT: return COL_NIGHT;
    case MODE_SPA: {
      uint8_t t = triangle8(now, BREATH_PERIOD_MS);      // 0..255 breathing
      RGB c = lerpRGB(COL_SPA_A, COL_SPA_B, t);
      uint8_t intensity = (uint8_t)(60 + (uint16_t)t * 195 / 255);
      return scaleRGB(c, intensity);
    }
    case MODE_RAINBOW: {
      uint32_t base = (now % RAINBOW_PERIOD_MS) * 256UL / RAINBOW_PERIOD_MS;
      uint8_t h = (uint8_t)(base + (uint32_t)idx * 256U / NUM_ICS);
      return hueToRGB(h);
    }
    default: return COL_WARM;
  }
}

static void renderFrame(uint32_t now) {
  // Fade toward target
  if (lightOn) {
    fade = (fade + FADE_STEP > 255) ? 255 : (uint8_t)(fade + FADE_STEP);
  } else {
    fade = (fade > FADE_STEP) ? (uint8_t)(fade - FADE_STEP) : 0;
  }

  bool    blinking = (blinkToggles > 0);
  uint8_t modeScale = (mode == MODE_NIGHT) ? (uint8_t)(NIGHT_BRIGHT_PCT * 255 / 100) : 255;

  for (uint8_t i = 0; i < NUM_ICS; i++) {
    RGB c;
    if (blinking) {
      c = blinkOn ? RGB{160, 160, 160} : RGB{0, 0, 0};
    } else {
      c = scaleRGB(colorFor(mode, i, now), modeScale);
    }
    c = scaleRGB(c, fade);
    packPixel(&frameBuf[i * 3], c);
  }
  ws_send(frameBuf, NUM_ICS * 3);
}

// ============================== ARDUINO ENTRY ================================
void setup() {
  pinMode(PIN_LED, OUTPUT);
  pinMode(PIN_MOTION, INPUT);
  pinMode(PIN_DOOR, INPUT_PULLUP);
  pinMode(PIN_PBS, INPUT_PULLUP);
  // PIN_LDR is an ADC input: no pinMode needed

  uint32_t now = millis();
  closedAtMs   = now - CLOSE_GRACE_MS - 1;   // no "recent close" at boot
  lastFrameMs  = now;
  lastMotionMs = now;

  ws_send(frameBuf, NUM_ICS * 3);            // blank strip
}

void loop() {
  uint32_t now = millis();

  // ---- Door reed switch (LOW = closed, HIGH = open) ----
  if (debounce(dDoor, digitalRead(PIN_DOOR) == HIGH, now, SENSOR_DEBOUNCE_MS)) {
    doorOpen = dDoor.stable;
    if (doorOpen) onDoorOpened(now);
    else          onDoorClosed(now);
  }

  // ---- Microwave radar ----
  debounce(dMotion, digitalRead(PIN_MOTION) == HIGH, now, SENSOR_DEBOUNCE_MS);
  motion = dMotion.stable;

  // ---- Push button: short / long press ----
  bool pbsRaw = (digitalRead(PIN_PBS) == LOW);
  if (debounce(dPbs, pbsRaw, now, DEBOUNCE_MS)) {
    if (dPbs.stable) {                       // pressed
      pbsPressMs = now;
      longDone   = false;
    } else if (!longDone) {                  // released before long-press threshold
      onShortPress();
    }
  }
  if (dPbs.stable && !longDone && (now - pbsPressMs) >= BYPASS_HOLD_MS) {
    longDone = true;
    onLongPress();
  }

  // ---- Logic ----
  updateDayNight(now);
  updateOccupancy(now);

  // ---- Blink timer (bypass confirmation) ----
  if (blinkToggles > 0 && (now - blinkNextMs) < 0x80000000UL && now >= blinkNextMs) {
    blinkOn = !blinkOn;
    blinkToggles--;
    blinkNextMs = now + BLINK_MS;
  }

  // ---- Render at fixed frame rate ----
  if (now - lastFrameMs >= FRAME_MS) {
    lastFrameMs = now;
    renderFrame(now);
  }
}
