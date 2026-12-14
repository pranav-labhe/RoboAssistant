#include <Arduino.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <driver/i2s.h>
#include <time.h>
#include <math.h>
#define LGFX_USE_V1
#include <LovyanGFX.hpp>
#include "pins.h"
#include "certs.h"
#include "robot_secrets.h"
#include "robot_config.h"

// ============================================================================
// Gates 9-12 + Phase 5 VAD: Dual-Core Tabletop Voice Robot (`[env:robot_main]`)
// Build & Upload: pio run -e robot_main -t upload -t monitor
// Architecture:
//   - Core 0 (DisplayTask, priority 1): Non-blocking ~30 FPS LovyanGFX PSRAM eye
//     expression state machine (BOOT, IDLE, LISTENING, THINKING, SPEAKING, ERROR);
//     yields 33 ms per frame so Core 0 Wi-Fi/LwIP tasks run unimpeded.
//   - Core 1 (Arduino loop() — Audio & Network):
//     * Hands-Free Always-Listening Energy VAD (auto-calibrated noise floor,
//       250 ms PSRAM pre-roll ring buffer, 900 ms silence boundary, 8 s cap,
//       and 450 ms post-playback half-duplex echo cooldown + DMA flush)
//     * Push-to-Talk override on GPIO 1 (hold >= 400 ms to talk, quick tap
//       < 350 ms to toggle Hands-Free VAD ON/OFF at runtime)
//     * HTTPS POST to Gateway `/talk`, 400 ms PSRAM playback pre-buffer,
//       1-byte odd-chunk alignment carryover, and stereo [L, L] I2S output.
// ============================================================================

enum RobotState : uint8_t {
    STATE_BOOT = 0,
    STATE_IDLE,
    STATE_LISTENING,
    STATE_THINKING,
    STATE_SPEAKING,
    STATE_ERROR
};

enum RobotExpression : uint8_t {
    EXPR_NEUTRAL = 0,
    EXPR_WAVE,
    EXPR_HAPPY,
    EXPR_SURPRISED,
    EXPR_SAD
};

static volatile RobotState      g_robotState       = STATE_BOOT;
static volatile RobotExpression g_activeExpression = EXPR_NEUTRAL;
static volatile int32_t         g_speechBouncePx   = 0; // 0..18 px vertical bounce during speech
static volatile uint32_t        g_servoWaveStartMs = 0; // Non-blocking servo wave start timestamp (0 = idle)
static volatile bool            g_robotAwake       = true; // false = sleeping, waiting for "Hey Robo"
static volatile bool            g_turnBusy         = false; // bit-flag lock: ignore all new voice input while 1 request is processing
static volatile bool            g_displayReady     = false; // set true by Core 0 DisplayTask after init + 240x240 sprite alloc
static volatile bool            g_noInternetFace   = false; // true while speaking Wi-Fi / internet failure cues
static uint32_t                 g_awakeLastActivityMs = 0;

static constexpr i2s_port_t MIC_I2S_PORT       = I2S_NUM_0;
static constexpr i2s_port_t AMP_I2S_PORT       = I2S_NUM_1;
static constexpr uint32_t   MIC_SAMPLE_RATE    = 16000;
static constexpr uint32_t   TTS_DEFAULT_RATE   = 24000;
static constexpr uint32_t   MAX_RECORD_SECONDS = 8; // Gate 12 guardrail: 8-second cap
static constexpr size_t     MAX_RECORD_SAMPLES = MIC_SAMPLE_RATE * MAX_RECORD_SECONDS; // 128,000 samples (256 KB)
static constexpr size_t     MIN_VALID_SAMPLES  = (MIC_SAMPLE_RATE * 400) / 1000;       // 400 ms min
static constexpr size_t     IO_CHUNK_SAMPLES   = 256;                                  // 16 ms @ 16 kHz
static constexpr int        MIC_BIT_SHIFT      = 11;
static constexpr float      PLAYBACK_VOLUME    = 0.35f;
static constexpr size_t     PREBUFFER_BYTES    = TTS_DEFAULT_RATE * 2 * 400 / 1000;    // 400 ms @ 24 kHz (19.2 KB)

// Hands-Free Half-Duplex VAD Parameters (exact committed HEAD baseline)
static constexpr size_t     VAD_PREROLL_SAMPLES          = (MIC_SAMPLE_RATE * 250) / 1000; // 250 ms pre-roll (4,000 samples)
static constexpr uint32_t   VAD_ONSET_FRAMES_REQUIRED    = 6;                              // 6 x 16 ms = 96 ms speech onset
static constexpr uint32_t   VAD_SILENCE_HANGOVER_MS      = 600;                            // Stop 600 ms after speech ends
static constexpr uint32_t   VAD_POST_PLAYBACK_COOLDOWN_MS = 450;                           // Half-duplex deaf window after TTS
static constexpr int32_t    VAD_MIN_RMS_THRESHOLD        = 1000;
static constexpr int32_t    VAD_MAX_VALID_AMBIENT_RMS    = 6000;

// Wake-word gate (Direct Gemini mode only — Option 2 offline TFLite)
static constexpr uint32_t   WAKE_WINDOW_IDLE_MS          = 120000;                         // 2 min silence -> back to sleep

static bool wakeGateActive() { return g_cfg.mode == "direct" && g_cfg.llm == "gemini"; }

static int16_t* g_recordPsramBuf  = nullptr;
static int16_t* g_prerollPsramBuf = nullptr;
static uint8_t* g_prebufPsram     = nullptr;
static size_t   g_prerollWriteIdx = 0;
static bool     g_prerollFull     = false;
static bool     g_autoVadEnabled  = (ENABLE_AUTO_VAD_DEFAULT != 0);
static int32_t  g_vadThresholdRms = 1200;
static float    g_sleepAmbientRms = 1200.0f;
static uint32_t g_lastVadAdaptMs  = 0;
static uint32_t g_vadOnsetCount   = 0;
static int32_t  g_prevX = 0;
static int32_t  g_prevY = 0;

// ============================================================================
// Core 0: LovyanGFX Display & PSRAM Eye Expression Engine
// ============================================================================

class RobotDisplay : public lgfx::LGFX_Device {
    lgfx::Panel_ST7789 _panel;
    lgfx::Bus_SPI      _bus;
    lgfx::Light_PWM    _light;

public:
    RobotDisplay() {
        {
            auto cfg = _bus.config();
            cfg.spi_host   = SPI2_HOST;
            cfg.spi_mode   = TFT_SPI_MODE;
            cfg.freq_write = 40000000;
            cfg.freq_read  = 16000000;
            cfg.spi_3wire  = true;
            cfg.use_lock   = true;
            cfg.dma_channel = SPI_DMA_CH_AUTO;
            cfg.pin_sclk   = PIN_TFT_SCLK;
            cfg.pin_mosi   = PIN_TFT_MOSI;
            cfg.pin_miso   = -1;
            cfg.pin_dc     = PIN_TFT_DC;
            _bus.config(cfg);
            _panel.setBus(&_bus);
        }
        {
            auto cfg = _panel.config();
            cfg.pin_cs           = PIN_TFT_CS;
            cfg.pin_rst          = PIN_TFT_RST;
            cfg.pin_busy         = -1;
            cfg.panel_width      = 240;
            cfg.panel_height     = 240;
            cfg.offset_x         = 0;
            cfg.offset_y         = 0;
            cfg.offset_rotation  = 0;
            cfg.dummy_read_pixel = 8;
            cfg.dummy_read_bits  = 1;
            cfg.readable         = false;
            cfg.invert           = true;
            cfg.rgb_order        = false;
            cfg.dlen_16bit       = false;
            cfg.bus_shared       = false;
            _panel.config(cfg);
        }
        {
            auto cfg = _light.config();
            cfg.pin_bl      = PIN_TFT_BL;
            cfg.invert      = false;
            cfg.freq        = 12000;
            cfg.pwm_channel = 7;
            _light.config(cfg);
            _panel.setLight(&_light);
        }
        setPanel(&_panel);
    }
};

static RobotDisplay      g_tft;
static lgfx::LGFX_Sprite g_faceSprite(&g_tft);

static constexpr int32_t CLOCK_UTC_OFFSET_SEC = 19800;  // India Standard Time (UTC+5:30) for the sleeping clock
static constexpr int FACE_W  = 240;
static constexpr int FACE_H  = 240;
static constexpr int FACE_CX = 120;
static constexpr int FACE_CY = 120;

// Full-screen (240x240) sleeping analog clock in a single tear-free pass through the 240x240 PSRAM sprite.
static bool g_clockOnScreen = false;

static void drawClockFull(const struct tm& lt) {
    static const char* const kDays[7] = {"SUN", "MON", "TUE", "WED", "THU", "FRI", "SAT"};
    static const char* const kMons[12] = {"JAN", "FEB", "MAR", "APR", "MAY", "JUN",
                                          "JUL", "AUG", "SEP", "OCT", "NOV", "DEC"};
    g_faceSprite.fillScreen(TFT_BLACK);
    const int cx = FACE_CX, cy = FACE_CY;
    const uint16_t dimCyan    = g_tft.color565(0, 110, 130);
    const uint16_t tickBright = g_tft.color565(0, 170, 195);
    const uint16_t secColor   = g_tft.color565(255, 180, 30);

    g_faceSprite.drawCircle(cx, cy, 117, dimCyan);
    for (int i = 0; i < 60; ++i) {
        const float a = i * (PI / 30.0f);
        const bool hourTick = (i % 5) == 0;
        const float r0 = hourTick ? 106.0f : 111.0f;
        g_faceSprite.drawLine(cx + static_cast<int>(r0 * sinf(a)), cy - static_cast<int>(r0 * cosf(a)),
                              cx + static_cast<int>(115.0f * sinf(a)), cy - static_cast<int>(115.0f * cosf(a)),
                              hourTick ? tickBright : dimCyan);
    }

    g_faceSprite.setTextSize(2);
    g_faceSprite.setTextDatum(lgfx::middle_center);
    g_faceSprite.setTextColor(tickBright);
    for (int n = 1; n <= 12; ++n) {
        const float a = n * (PI / 6.0f);
        char numBuf[4];
        snprintf(numBuf, sizeof(numBuf), "%d", n);
        g_faceSprite.drawString(numBuf, cx + static_cast<int>(88.0f * sinf(a)), cy - static_cast<int>(88.0f * cosf(a)));
    }

    // Date window below the centre (drawn before the hands so they pass over it, like a watch)
    char dateBuf[16];
    snprintf(dateBuf, sizeof(dateBuf), "%d %s", lt.tm_mday, kMons[lt.tm_mon % 12]);
    g_faceSprite.setTextColor(dimCyan);
    g_faceSprite.drawString(kDays[lt.tm_wday % 7], cx, cy + 30);
    g_faceSprite.drawString(dateBuf, cx, cy + 48);
    g_faceSprite.setTextDatum(lgfx::top_left);

    const float aHour = ((lt.tm_hour % 12) + lt.tm_min / 60.0f) * (PI / 6.0f);
    const float aMin  = (lt.tm_min + lt.tm_sec / 60.0f) * (PI / 30.0f);
    const float aSec  = lt.tm_sec * (PI / 30.0f);
    g_faceSprite.drawWideLine(cx, cy, cx + 52.0f * sinf(aHour), cy - 52.0f * cosf(aHour), 4.0f, tickBright);
    g_faceSprite.drawWideLine(cx, cy, cx + 78.0f * sinf(aMin), cy - 78.0f * cosf(aMin), 3.0f, tickBright);
    g_faceSprite.drawLine(cx, cy, cx + static_cast<int>(90.0f * sinf(aSec)), cy - static_cast<int>(90.0f * cosf(aSec)), secColor);
    g_faceSprite.fillCircle(cx, cy, 5, secColor);
}

// Helper: draws a sleek 97% (232x232 centered at 120,120) glowing glass robot visor with top-left sheen
static void drawVisorFrame(uint16_t bgCol, uint16_t outerCol, uint16_t midCol, uint16_t innerCol) {
    g_faceSprite.fillRoundRect(4, 4, 232, 232, 48, bgCol);
    g_faceSprite.drawRoundRect(4, 4, 232, 232, 48, outerCol);
    g_faceSprite.drawRoundRect(5, 5, 230, 230, 47, midCol);
    g_faceSprite.drawRoundRect(7, 7, 226, 226, 45, innerCol);
    // Subtle curved glass reflection sheen at top-left of visor
    g_faceSprite.drawArc(54, 54, 40, 38, 195, 255, innerCol);
    g_faceSprite.drawWideLine(56, 15, 112, 15, 2.0f, innerCol);
}

// Helper: draws a 3-layer glossy neon eye (outer glow halo + vibrant iris + gaze pupil + dual white catchlights)
static void drawLivelyEye(int ex, int ey, int ew, int eh, int lookX, int lookY,
                          uint16_t glowCol, uint16_t irisCol, uint16_t pupilCol) {
    int gr = min((ew + 8) / 2, (eh + 8) / 2);
    if (gr > 26) gr = 26;
    g_faceSprite.fillRoundRect(ex - (ew + 8) / 2, ey - (eh + 8) / 2, ew + 8, eh + 8, gr, glowCol);

    int r = min(ew / 2, eh / 2);
    if (r > 23) r = 23;
    g_faceSprite.fillRoundRect(ex - ew / 2, ey - eh / 2, ew, eh, r, irisCol);

    if (eh >= 26) {
        int pw = min(ew - 16, 28);
        int ph = min(eh - 16, 36);
        int px = ex + lookX;
        int py = ey + lookY;
        g_faceSprite.fillRoundRect(px - pw / 2, py - ph / 2, pw, ph, min(pw, ph) / 2, pupilCol);
        // Large primary catchlight + tiny secondary sparkle make the eyes feel genuinely alive
        g_faceSprite.fillCircle(px - pw / 4, py - ph / 4, 7, TFT_WHITE);
        g_faceSprite.fillCircle(px + pw / 4, py + ph / 4, 3, TFT_WHITE);
    }
}

// Helper: draws 2-layer soft glowing cheeks
static void drawCheeks(uint16_t outerBlush, uint16_t innerBlush, int yOff = 0) {
    g_faceSprite.fillEllipse(42, 152 + yOff, 17, 9, outerBlush);
    g_faceSprite.fillEllipse(42, 152 + yOff, 11, 5, innerBlush);
    g_faceSprite.fillEllipse(198, 152 + yOff, 17, 9, outerBlush);
    g_faceSprite.fillEllipse(198, 152 + yOff, 11, 5, innerBlush);
}

// Helper: draws a crisp 4-point twinkling star sparkle
static void drawSparkleStar(int cx, int cy, int r, uint16_t col) {
    if (r < 3) return;
    g_faceSprite.drawWideLine(cx - r, cy, cx + r, cy, 2.0f, col);
    g_faceSprite.drawWideLine(cx, cy - r, cx, cy + r, 2.0f, col);
    g_faceSprite.fillCircle(cx, cy, max(2, r / 3), TFT_WHITE);
}

// Helper: draws a glossy teardrop / sweat-drop at (x, y)
static void drawDrop(int x, int y, int r, uint16_t col) {
    g_faceSprite.fillCircle(x, y, r, col);
    g_faceSprite.fillTriangle(x - r + 1, y - 2, x + r - 1, y - 2, x, y - r * 2, col);
    g_faceSprite.fillCircle(x - r / 3, y - 1, max(1, r / 3), TFT_WHITE);
}

// Helper: draws a glowing crossed-out Wi-Fi icon centered at (cx, cy)
static void drawNoWifiIcon(int cx, int cy, uint16_t col, uint16_t slashCol) {
    g_faceSprite.drawArc(cx, cy + 12, 28, 24, 222, 318, col);
    g_faceSprite.drawArc(cx, cy + 12, 18, 14, 222, 318, col);
    g_faceSprite.fillCircle(cx, cy + 12, 4, col);
    g_faceSprite.drawWideLine(cx - 22, cy - 12, cx + 22, cy + 18, 3.5f, slashCol);
}

static void renderFaceFrame(RobotState state, uint32_t nowMs) {
    // Sleeping + clock synced -> full-screen analog clock (updates once per second)
    const time_t clockNowUtc = time(nullptr);
    if (state == STATE_IDLE && !g_robotAwake && clockNowUtc > 1700000000) {
        static int s_lastSec = -1;
        const time_t nowLocal = clockNowUtc + CLOCK_UTC_OFFSET_SEC;
        struct tm lt;
        gmtime_r(&nowLocal, &lt);
        if (!g_clockOnScreen || lt.tm_sec != s_lastSec) {
            drawClockFull(lt);
            g_faceSprite.pushSprite(0, 0);
            s_lastSec = lt.tm_sec;
            g_clockOnScreen = true;
        }
        return;
    }
    g_clockOnScreen = false;
    g_faceSprite.fillScreen(TFT_BLACK);

    // Rich neon palette tuned for IPS ST7789
    const uint16_t cyanBg      = g_tft.color565(3, 12, 20);
    const uint16_t cyanCol     = g_tft.color565(0, 235, 255);
    const uint16_t cyanGlow    = g_tft.color565(0, 105, 130);
    const uint16_t cyanDim     = g_tft.color565(0, 82, 105);
    const uint16_t cyanDark    = g_tft.color565(0, 38, 52);

    const uint16_t greenBg     = g_tft.color565(3, 16, 10);
    const uint16_t greenCol    = g_tft.color565(45, 255, 150);
    const uint16_t greenGlow   = g_tft.color565(14, 115, 65);
    const uint16_t greenDim    = g_tft.color565(15, 95, 55);
    const uint16_t greenDark   = g_tft.color565(6, 42, 24);

    const uint16_t amberBg     = g_tft.color565(18, 12, 3);
    const uint16_t amberCol    = g_tft.color565(255, 195, 45);
    const uint16_t amberGlow   = g_tft.color565(130, 85, 14);
    const uint16_t amberDim    = g_tft.color565(110, 72, 12);
    const uint16_t amberDark   = g_tft.color565(48, 30, 6);

    const uint16_t redBg       = g_tft.color565(18, 5, 7);
    const uint16_t redCol      = g_tft.color565(255, 80, 95);
    const uint16_t redDim      = g_tft.color565(125, 30, 38);
    const uint16_t redDark     = g_tft.color565(52, 12, 18);

    const uint16_t sadBg       = g_tft.color565(4, 10, 22);
    const uint16_t sadCol      = g_tft.color565(90, 175, 255);
    const uint16_t sadGlow     = g_tft.color565(30, 72, 125);

    const uint16_t blushOuter  = g_tft.color565(120, 32, 65);
    const uint16_t blushInner  = g_tft.color565(255, 105, 155);
    const uint16_t tonguePink  = g_tft.color565(255, 110, 145);
    const uint16_t pupilDark   = g_tft.color565(4, 18, 30);

    // Proportions centered around (120, 120) filling 97% of the 240x240 square screen
    const int bob    = static_cast<int>(2.5f * sinf(nowMs * 0.0025f));
    const int leftX  = 72;
    const int rightX = 168;
    const int eyeY   = 104 + bob;
    int eyeW         = 62;
    int eyeH         = 74;

    switch (state) {
        case STATE_BOOT: {
            drawVisorFrame(amberBg, amberDim, amberGlow, amberDark);
            int openH = 26 + static_cast<int>(8.0f * (0.5f + 0.5f * sinf(nowMs * 0.004f)));
            // Sleepy waking brows + glowing half-open eyes + orbital loading arc
            g_faceSprite.drawArc(leftX, eyeY - 14, 34, 30, 225, 315, amberCol);
            g_faceSprite.drawArc(rightX, eyeY - 14, 34, 30, 225, 315, amberCol);
            drawLivelyEye(leftX, eyeY, 58, openH, 0, 0, amberGlow, amberCol, pupilDark);
            drawLivelyEye(rightX, eyeY, 58, openH, 0, 0, amberGlow, amberCol, pupilDark);
            g_faceSprite.fillCircle(FACE_CX, 166 + bob, 8, amberGlow);
            g_faceSprite.fillCircle(FACE_CX, 166 + bob, 4, amberBg);
            int dot = (nowMs / 240) % 3;
            for (int i = 0; i < 3; ++i) {
                g_faceSprite.fillCircle(96 + i * 24, 196, (i == dot) ? 7 : 4, (i == dot) ? amberCol : amberDim);
            }
            break;
        }
        case STATE_IDLE: {
            if (!g_robotAwake) {
                // Full-screen peaceful sleeping face (fallback when clock isn't synced yet)
                drawVisorFrame(cyanBg, cyanDark, cyanDark, g_tft.color565(0, 20, 28));
                int breathe = static_cast<int>(4.0f * sinf(nowMs * 0.002f));
                g_faceSprite.drawArc(leftX, eyeY + breathe, 32, 25, 18, 162, cyanDim);
                g_faceSprite.drawArc(rightX, eyeY + breathe, 32, 25, 18, 162, cyanDim);
                drawCheeks(g_tft.color565(40, 16, 30), g_tft.color565(75, 28, 50), breathe / 2);
                g_faceSprite.fillCircle(FACE_CX, 168 + breathe / 2, 8, cyanDim);
                g_faceSprite.fillCircle(FACE_CX, 168 + breathe / 2, 4, cyanBg);
                int zPhase = (nowMs / 55) % 44;
                g_faceSprite.setTextColor(cyanDim);
                g_faceSprite.setTextSize(2);
                g_faceSprite.drawString("z", 180 + zPhase / 4, 62 - zPhase / 2);
                g_faceSprite.setTextSize(3);
                g_faceSprite.drawString("Z", 196 + zPhase / 3, 44 - zPhase / 2);
                break;
            }
            // Awake friendly pet-robot face: glossy 3-layer eyes, natural double-blink, gentle glance, rosy cheeks & warm smile
            drawVisorFrame(cyanBg, cyanDim, cyanGlow, cyanDark);
            uint32_t blinkCycle = nowMs % 3800;
            if (blinkCycle < 80) {
                eyeH = 74 - static_cast<int>((blinkCycle * 66) / 80);
            } else if (blinkCycle < 160) {
                eyeH = 8 + static_cast<int>(((blinkCycle - 80) * 66) / 80);
            }
            int lookX = 0;
            int lookY = 0;
            uint32_t phase = (nowMs / 2500) % 4;
            if (phase == 1) { lookX = -7; lookY = -2; }
            if (phase == 3) { lookX = 7;  lookY = -2; }

            // Soft expressive eyebrows
            g_faceSprite.drawArc(leftX + lookX / 2, eyeY - 22, 36, 31, 225, 315, cyanCol);
            g_faceSprite.drawArc(rightX + lookX / 2, eyeY - 22, 36, 31, 225, 315, cyanCol);
            drawLivelyEye(leftX, eyeY, eyeW, eyeH, lookX, lookY, cyanGlow, cyanCol, pupilDark);
            drawLivelyEye(rightX, eyeY, eyeW, eyeH, lookX, lookY, cyanGlow, cyanCol, pupilDark);
            drawCheeks(blushOuter, blushInner, bob / 2);
            // Warm glowing curved smile
            g_faceSprite.drawArc(FACE_CX, 150 + bob / 2, 32, 26, 24, 156, cyanGlow);
            g_faceSprite.drawArc(FACE_CX, 150 + bob / 2, 31, 27, 26, 154, cyanCol);
            break;
        }
        case STATE_LISTENING: {
            // Attentive emerald-mint face: pulsing aura, wide sparkly eyes, raised brows, 7-bar glowing equalizer wave
            drawVisorFrame(greenBg, greenDim, greenGlow, greenDark);
            int pulse = static_cast<int>(4.0f * sinf(nowMs * 0.012f));
            int w = 66 + pulse;
            int h = 78 + pulse;
            g_faceSprite.drawArc(leftX, eyeY - 28, 38, 32, 218, 322, greenCol);
            g_faceSprite.drawArc(rightX, eyeY - 28, 38, 32, 218, 322, greenCol);
            drawLivelyEye(leftX, eyeY - 2, w, h, 0, -2, greenGlow, greenCol, pupilDark);
            drawLivelyEye(rightX, eyeY - 2, w, h, 0, -2, greenGlow, greenCol, pupilDark);
            drawCheeks(greenDark, greenDim, 0);
            // Smooth symmetrical 7-bar glowing audio equalizer
            for (int i = -3; i <= 3; ++i) {
                float env = 1.0f - (fabsf(static_cast<float>(i)) * 0.18f);
                int barH = static_cast<int>((12.0f + 16.0f * fabsf(sinf(nowMs * 0.015f + i * 0.7f))) * env);
                int bx = FACE_CX + i * 14;
                g_faceSprite.fillRoundRect(bx - 5, 178 - barH / 2 - 1, 10, barH + 2, 5, greenGlow);
                g_faceSprite.fillRoundRect(bx - 3, 178 - barH / 2, 6, barH, 3, greenCol);
            }
            break;
        }
        case STATE_THINKING: {
            // Thoughtful golden-amber face: glancing eyes, asymmetric brows, cute thinking mouth + rising thought bubbles
            drawVisorFrame(amberBg, amberDim, amberGlow, amberDark);
            int scanX = static_cast<int>(10.0f * sinf(nowMs * 0.006f));
            g_faceSprite.drawWideLine(leftX - 24, eyeY - 46, leftX + 22, eyeY - 38, 4.5f, amberCol);
            g_faceSprite.drawWideLine(rightX - 22, eyeY - 48, rightX + 24, eyeY - 56, 4.5f, amberCol);
            drawLivelyEye(leftX, eyeY - 4, 58, 56, scanX, -8, amberGlow, amberCol, pupilDark);
            drawLivelyEye(rightX, eyeY - 4, 58, 56, scanX, -8, amberGlow, amberCol, pupilDark);
            // Cute slightly tilted pondering mouth
            g_faceSprite.drawWideLine(FACE_CX - 18, 170, FACE_CX + 18, 166, 5.0f, amberCol);
            // 3 rising pulsing thought bubbles on upper-right temple
            int bPhase = (nowMs / 260) % 3;
            g_faceSprite.fillCircle(198, 62, (bPhase == 0) ? 6 : 4, (bPhase == 0) ? amberCol : amberDim);
            g_faceSprite.fillCircle(208, 48, (bPhase == 1) ? 8 : 5, (bPhase == 1) ? amberCol : amberDim);
            g_faceSprite.fillCircle(196, 32, (bPhase == 2) ? 10 : 6, (bPhase == 2) ? amberCol : amberDim);
            break;
        }
        case STATE_SPEAKING: {
            int bounce = g_speechBouncePx;
            RobotExpression expr = g_activeExpression;
            int y = eyeY - (bounce / 3);

            if (g_noInternetFace) {
                drawVisorFrame(redBg, redDim, amberGlow, redDark);
                g_faceSprite.drawWideLine(leftX - 24, y - 34, leftX + 20, y - 46, 4.5f, amberCol);
                g_faceSprite.drawWideLine(rightX - 20, y - 46, rightX + 24, y - 34, 4.5f, amberCol);
                drawLivelyEye(leftX, y, 54, 48, 0, 5, amberGlow, amberCol, pupilDark);
                drawLivelyEye(rightX, y, 54, 48, 0, 5, amberGlow, amberCol, pupilDark);
                drawNoWifiIcon(FACE_CX, 178, amberCol, redCol);
                break;
            }

            if (expr == EXPR_WAVE || expr == EXPR_HAPPY) {
                // Radiant joyful face: glowing ^ ^ crescent eyes, twinkling stars, rosy cheeks, D-smile with pink tongue
                drawVisorFrame(cyanBg, cyanDim, cyanGlow, cyanDark);
                g_faceSprite.drawArc(leftX, y + 14, 38, 22, 192, 348, cyanGlow);
                g_faceSprite.drawArc(leftX, y + 14, 35, 25, 195, 345, cyanCol);
                g_faceSprite.drawArc(rightX, y + 14, 38, 22, 192, 348, cyanGlow);
                g_faceSprite.drawArc(rightX, y + 14, 35, 25, 195, 345, cyanCol);
                drawCheeks(blushOuter, blushInner, -4);
                // Twinkling star sparkles near upper temples
                int starR = 6 + static_cast<int>(4.0f * fabsf(sinf(nowMs * 0.01f)));
                drawSparkleStar(34, 62, starR, cyanCol);
                drawSparkleStar(206, 56, 11 - starR / 2, amberCol);
                // Open D-shaped happy laughing mouth with pink tongue hint
                int openH = 14 + bounce;
                g_faceSprite.fillEllipse(FACE_CX, 166, 36, openH + 2, cyanGlow);
                g_faceSprite.fillEllipse(FACE_CX, 166, 33, openH, pupilDark);
                g_faceSprite.fillEllipse(FACE_CX, 166 + openH / 2, 18, max(5, openH / 2), tonguePink);
                g_faceSprite.fillRect(FACE_CX - 38, 166 - openH - 4, 76, openH + 2, cyanBg);
                g_faceSprite.drawWideLine(FACE_CX - 33, 164, FACE_CX + 33, 164, 4.0f, cyanCol);
                g_faceSprite.drawArc(FACE_CX, 164, 35, 31, 10, 170, cyanCol);
            } else if (expr == EXPR_SURPRISED) {
                // Electric surprised face: huge glowing circular eyes, high brows, rosy cheeks, double-ring 'O' mouth
                drawVisorFrame(cyanBg, cyanDim, cyanGlow, cyanDark);
                g_faceSprite.drawArc(leftX, y - 36, 36, 30, 210, 330, cyanCol);
                g_faceSprite.drawArc(rightX, y - 36, 36, 30, 210, 330, cyanCol);
                int rad = 32 + (bounce / 4);
                g_faceSprite.fillCircle(leftX, y, rad + 4, cyanGlow);
                g_faceSprite.fillCircle(leftX, y, rad, cyanCol);
                g_faceSprite.fillCircle(leftX, y, 14, pupilDark);
                g_faceSprite.fillCircle(leftX - 5, y - 6, 6, TFT_WHITE);
                g_faceSprite.fillCircle(leftX + 5, y + 5, 2, TFT_WHITE);
                g_faceSprite.fillCircle(rightX, y, rad + 4, cyanGlow);
                g_faceSprite.fillCircle(rightX, y, rad, cyanCol);
                g_faceSprite.fillCircle(rightX, y, 14, pupilDark);
                g_faceSprite.fillCircle(rightX - 5, y - 6, 6, TFT_WHITE);
                g_faceSprite.fillCircle(rightX + 5, y + 5, 2, TFT_WHITE);
                drawCheeks(blushOuter, blushInner, 2);
                int mouthR = 14 + (bounce / 2);
                g_faceSprite.fillCircle(FACE_CX, 176, mouthR + 3, cyanGlow);
                g_faceSprite.fillCircle(FACE_CX, 176, mouthR, cyanCol);
                g_faceSprite.fillCircle(FACE_CX, 176, max(6, mouthR - 5), pupilDark);
            } else if (expr == EXPR_SAD) {
                // Soft periwinkle-blue sad face: sympathetic brows, glossy eyes, glistening teardrop & quivering frown
                drawVisorFrame(sadBg, sadGlow, sadGlow, g_tft.color565(12, 28, 56));
                g_faceSprite.drawWideLine(leftX - 26, y - 30, leftX + 20, y - 46, 4.5f, sadCol);
                g_faceSprite.drawWideLine(rightX - 20, y - 46, rightX + 26, y - 30, 4.5f, sadCol);
                drawLivelyEye(leftX, y + 4, 54, 52, 0, 7, sadGlow, sadCol, pupilDark);
                drawLivelyEye(rightX, y + 4, 54, 52, 0, 7, sadGlow, sadCol, pupilDark);
                int tearY = y + 36 + static_cast<int>(4.0f * sinf(nowMs * 0.008f));
                drawDrop(leftX - 18, tearY, 6, cyanCol);
                g_faceSprite.drawArc(FACE_CX, 194 - (bounce / 4), 28, 22, 205, 335, sadCol);
            } else {
                // EXPR_NEUTRAL: Lively glossy cyan eyes + rosy cheeks + expressive rounded talking mouth
                drawVisorFrame(cyanBg, cyanDim, cyanGlow, cyanDark);
                g_faceSprite.drawArc(leftX, y - 24, 36, 31, 225, 315, cyanCol);
                g_faceSprite.drawArc(rightX, y - 24, 36, 31, 225, 315, cyanCol);
                drawLivelyEye(leftX, y, eyeW, 68 + (bounce / 3), 0, 0, cyanGlow, cyanCol, pupilDark);
                drawLivelyEye(rightX, y, eyeW, 68 + (bounce / 3), 0, 0, cyanGlow, cyanCol, pupilDark);
                drawCheeks(blushOuter, blushInner, 0);
                int mouthW = 46 + bounce * 2;
                int mouthH = 12 + bounce;
                g_faceSprite.fillRoundRect(FACE_CX - mouthW / 2 - 2, 172 - mouthH / 2 - 2,
                                           mouthW + 4, mouthH + 4, (mouthH + 4) / 2, cyanGlow);
                g_faceSprite.fillRoundRect(FACE_CX - mouthW / 2, 172 - mouthH / 2,
                                           mouthW, mouthH, mouthH / 2, cyanCol);
                if (mouthH > 14) {
                    g_faceSprite.fillRoundRect(FACE_CX - mouthW / 2 + 6, 172 - mouthH / 2 + 4,
                                               mouthW - 12, mouthH - 8, (mouthH - 8) / 2, pupilDark);
                }
            }
            break;
        }
        case STATE_ERROR: {
            drawVisorFrame(redBg, redDim, redDim, redDark);
            if (g_noInternetFace) {
                g_faceSprite.drawWideLine(leftX - 24, eyeY - 34, leftX + 20, eyeY - 46, 4.5f, amberCol);
                g_faceSprite.drawWideLine(rightX - 20, eyeY - 46, rightX + 24, eyeY - 34, 4.5f, amberCol);
                drawLivelyEye(leftX, eyeY, 54, 48, 0, 5, amberGlow, amberCol, pupilDark);
                drawLivelyEye(rightX, eyeY, 54, 48, 0, 5, amberGlow, amberCol, pupilDark);
                drawNoWifiIcon(FACE_CX, 178, amberCol, redCol);
            } else {
                // Cute dizzy X_X eyes with outer glow + anime forehead sweat-drop + wavy frown
                g_faceSprite.drawWideLine(leftX - 22, eyeY - 22, leftX + 22, eyeY + 22, 7.0f, redCol);
                g_faceSprite.drawWideLine(leftX + 22, eyeY - 22, leftX - 22, eyeY + 22, 7.0f, redCol);
                g_faceSprite.drawWideLine(rightX - 22, eyeY - 22, rightX + 22, eyeY + 22, 7.0f, redCol);
                g_faceSprite.drawWideLine(rightX + 22, eyeY - 22, rightX - 22, eyeY + 22, 7.0f, redCol);
                drawDrop(196, 56 + bob, 7, cyanCol);
                g_faceSprite.drawArc(FACE_CX, 194, 30, 24, 205, 335, redCol);
            }
            break;
        }
    }

    g_faceSprite.pushSprite(0, 0);
}

// ============================================================================
// Optional Servo Waving Arm Helper (Phase 5 Extra on GPIO 18, Non-Blocking)
// ============================================================================

static void triggerServoWaveIfEnabled() {
    g_servoWaveStartMs = millis() | 1U;
}

static void updateServoWave(uint32_t nowMs) {
#if ENABLE_SERVO_ARM
    static bool s_servoAttached = false;
    uint32_t startMs = g_servoWaveStartMs;
    if (startMs == 0) {
        if (s_servoAttached) {
            ledcDetachPin(PIN_SERVO_PWM);
            s_servoAttached = false;
        }
        return;
    }

    if (!s_servoAttached) {
        ledcSetup(2, 50, 16);
        ledcAttachPin(PIN_SERVO_PWM, 2);
        s_servoAttached = true;
    }

    const uint32_t dutyMin = 3277; // ~1.0 ms (45 deg)
    const uint32_t dutyMax = 6553; // ~2.0 ms (135 deg)
    const uint32_t dutyMid = 4915; // ~1.5 ms (90 deg neutral)
    uint32_t elapsed = nowMs - startMs;

    if (elapsed < 720) {
        uint32_t phase = (elapsed / 180) % 2;
        ledcWrite(2, (phase == 0) ? dutyMin : dutyMax);
    } else if (elapsed < 870) {
        ledcWrite(2, dutyMid);
    } else {
        ledcDetachPin(PIN_SERVO_PWM);
        s_servoAttached = false;
        g_servoWaveStartMs = 0;
    }
#else
    (void)nowMs;
    g_servoWaveStartMs = 0;
#endif
}

static void displayTask(void* param) {
    g_tft.init();
    g_tft.setRotation(0);
    g_tft.setBrightness(220);
    g_tft.fillScreen(TFT_BLACK);

    g_faceSprite.setPsram(true);
    g_faceSprite.setColorDepth(16);
    g_displayReady = (g_faceSprite.createSprite(FACE_W, FACE_H) != nullptr);

    while (true) {
        uint32_t nowMs = millis();
        updateServoWave(nowMs);
        renderFaceFrame(g_robotState, nowMs);
        vTaskDelay(pdMS_TO_TICKS(33)); // ~30 FPS non-blocking on Core 0 (yields to Wi-Fi)
    }
}

// ============================================================================
// Core 1: Pre-Buffered Chunk-Safe I2S PCM Stream Sink
// ============================================================================

class RobotVoiceI2SSink : public Stream {
    uint8_t* _prebuf;
    size_t   _prebufCap;
    size_t   _prebufLen = 0;
    bool     _startedPlayback = false;
    bool     _hasCarry = false;
    uint8_t  _carryByte = 0;
    size_t   _totalPlayedBytes = 0;

    void writeAlignedPcmToI2S(const uint8_t* data, size_t evenLen) {
        const int16_t* samples = reinterpret_cast<const int16_t*>(data);
        size_t sampleCount = evenLen / sizeof(int16_t);
        int16_t stereoBatch[IO_CHUNK_SAMPLES * 2];

        size_t idx = 0;
        while (idx < sampleCount) {
            size_t batch = sampleCount - idx;
            if (batch > IO_CHUNK_SAMPLES) batch = IO_CHUNK_SAMPLES;

            uint64_t sumSq = 0;
            for (size_t i = 0; i < batch; ++i) {
                int16_t scaled = static_cast<int16_t>(samples[idx + i] * PLAYBACK_VOLUME);
                stereoBatch[i * 2]     = scaled;
                stereoBatch[i * 2 + 1] = scaled;
                sumSq += static_cast<uint64_t>( static_cast<int32_t>(scaled) * scaled );
            }

            int32_t rms = static_cast<int32_t>(sqrtf(static_cast<float>(sumSq) / batch));
            int32_t bounce = min<int32_t>(18, rms / 350);
            g_speechBouncePx = bounce;

            size_t bytesWritten = 0;
            i2s_write(AMP_I2S_PORT, stereoBatch, batch * 2 * sizeof(int16_t), &bytesWritten, portMAX_DELAY);
            idx += batch;
        }
        _totalPlayedBytes += evenLen;
    }

public:
    RobotVoiceI2SSink(uint8_t* prebuf, size_t prebufCap)
        : _prebuf(prebuf), _prebufCap(prebufCap) {}

    void reset() {
        _prebufLen = 0;
        _startedPlayback = false;
        _hasCarry = false;
        _carryByte = 0;
        _totalPlayedBytes = 0;
        g_speechBouncePx = 0;
    }

    size_t write(uint8_t b) override {
        return write(&b, 1);
    }

    size_t write(const uint8_t* buffer, size_t size) override {
        if (size == 0) return 0;
        const uint8_t* ptr = buffer;
        size_t remaining = size;

        if (_hasCarry && remaining > 0) {
            uint8_t pair[2] = {_carryByte, ptr[0]};
            _hasCarry = false;
            ptr++;
            remaining--;
            write(pair, 2);
        }

        if ((remaining % 2) != 0) {
            _carryByte = ptr[remaining - 1];
            _hasCarry = true;
            remaining--;
        }

        if (remaining == 0) return size;

        if (!_startedPlayback) {
            size_t space = _prebufCap - _prebufLen;
            size_t toCopy = (remaining < space) ? remaining : space;
            memcpy(_prebuf + _prebufLen, ptr, toCopy);
            _prebufLen += toCopy;
            ptr += toCopy;
            remaining -= toCopy;

            if (_prebufLen >= _prebufCap) {
                _startedPlayback = true;
                g_robotState = STATE_SPEAKING;
                writeAlignedPcmToI2S(_prebuf, _prebufLen);
                _prebufLen = 0;
            }
        }

        if (_startedPlayback && remaining > 0) {
            writeAlignedPcmToI2S(ptr, remaining);
        }

        return size;
    }

    void flushRemaining() {
        if (!_startedPlayback && _prebufLen > 0) {
            _startedPlayback = true;
            g_robotState = STATE_SPEAKING;
            writeAlignedPcmToI2S(_prebuf, _prebufLen);
            _prebufLen = 0;
        }
        g_speechBouncePx = 0;
        i2s_zero_dma_buffer(AMP_I2S_PORT);
    }

    size_t totalPlayedBytes() const { return _totalPlayedBytes; }

    int available() override { return 0; }
    int read() override { return -1; }
    int peek() override { return -1; }
    void flush() override {}
};

// ============================================================================
// Core 1: Audio Hardware & Network Pipeline
// ============================================================================

static void initAudioI2S() {
    i2s_config_t micCfg = {};
    micCfg.mode = static_cast<i2s_mode_t>(I2S_MODE_MASTER | I2S_MODE_RX);
    micCfg.sample_rate = MIC_SAMPLE_RATE;
    micCfg.bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT;
    micCfg.channel_format = I2S_CHANNEL_FMT_ONLY_LEFT;
    micCfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
    micCfg.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
    micCfg.dma_buf_count = 6;
    micCfg.dma_buf_len = IO_CHUNK_SAMPLES;

    i2s_pin_config_t micPins = {};
    micPins.bck_io_num = PIN_MIC_BCLK;
    micPins.ws_io_num = PIN_MIC_WS;
    micPins.data_out_num = I2S_PIN_NO_CHANGE;
    micPins.data_in_num = PIN_MIC_SD;

    ESP_ERROR_CHECK(i2s_driver_install(MIC_I2S_PORT, &micCfg, 0, nullptr));
    ESP_ERROR_CHECK(i2s_set_pin(MIC_I2S_PORT, &micPins));
    i2s_zero_dma_buffer(MIC_I2S_PORT);

    i2s_config_t ampCfg = {};
    ampCfg.mode = static_cast<i2s_mode_t>(I2S_MODE_MASTER | I2S_MODE_TX);
    ampCfg.sample_rate = TTS_DEFAULT_RATE;
    ampCfg.bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT;
    ampCfg.channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT;
    ampCfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
    ampCfg.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
    ampCfg.dma_buf_count = 6;
    ampCfg.dma_buf_len = IO_CHUNK_SAMPLES;
    ampCfg.tx_desc_auto_clear = true;

    i2s_pin_config_t ampPins = {};
    ampPins.bck_io_num = PIN_AMP_BCLK;
    ampPins.ws_io_num = PIN_AMP_LRC;
    ampPins.data_out_num = PIN_AMP_DIN;
    ampPins.data_in_num = I2S_PIN_NO_CHANGE;

    ESP_ERROR_CHECK(i2s_driver_install(AMP_I2S_PORT, &ampCfg, 0, nullptr));
    ESP_ERROR_CHECK(i2s_set_pin(AMP_I2S_PORT, &ampPins));
    i2s_zero_dma_buffer(AMP_I2S_PORT);
}

static bool ensureWiFiAndClock() {
    if (WiFi.status() == WL_CONNECTED && time(nullptr) > 1700000000) {
        return true;
    }

    g_robotState = STATE_BOOT;
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

    uint32_t startMs = millis();
    while (WiFi.status() != WL_CONNECTED && (millis() - startMs < 15000)) {
        delay(250);
    }
    if (WiFi.status() != WL_CONNECTED) {
        g_robotState = STATE_ERROR;
        delay(2000);
        g_robotState = STATE_IDLE;
        return false;
    }

    if (time(nullptr) < 1700000000) {
        configTime(0, 0, "pool.ntp.org", "time.cloudflare.com");
        uint32_t ntpStart = millis();
        while (time(nullptr) < 1700000000 && (millis() - ntpStart < 10000)) {
            delay(200);
        }
    }

    g_robotState = STATE_IDLE;
    return time(nullptr) > 1700000000;
}

static int32_t readAndFilterMicChunk(int16_t* outSamples, size_t maxSamples, size_t& outCount,
                                     int16_t* outWakeSamples = nullptr) {
    int32_t rawBuf[IO_CHUNK_SAMPLES];
    size_t bytesRead = 0;
    outCount = 0;
    if (i2s_read(MIC_I2S_PORT, rawBuf, sizeof(rawBuf), &bytesRead, pdMS_TO_TICKS(50)) != ESP_OK || bytesRead == 0) {
        return 0;
    }
    size_t count = bytesRead / sizeof(int32_t);
    if (count > maxSamples) count = maxSamples;

    uint64_t sumSq = 0;
    for (size_t i = 0; i < count; ++i) {
        int32_t x = rawBuf[i] >> MIC_BIT_SHIFT;
        int32_t y = (x - g_prevX) + ((g_prevY * 255) >> 8);
        g_prevX = x;
        g_prevY = y;
        if (outWakeSamples) {
            int32_t yw = y >> 3; // Unclipped >>14 (+12 dB) clean PCM for microWakeWord
            if (yw > 32767)  yw = 32767;
            if (yw < -32768) yw = -32768;
            outWakeSamples[i] = static_cast<int16_t>(yw);
        }
        if (y > 32767)  y = 32767;
        if (y < -32768) y = -32768;
        int16_t s = static_cast<int16_t>(y);
        outSamples[i] = s;
        sumSq += static_cast<uint64_t>(static_cast<int32_t>(s) * s);
    }
    outCount = count;
    return (count > 0) ? static_cast<int32_t>(sqrtf(static_cast<float>(sumSq) / count)) : 0;
}

static void flushMicAfterPlayback() {
    // Half-duplex echo protection: wait for speaker acoustic decay, flush DMA RX
    // buffers, reset IIR DC-blocker state, and clear the VAD pre-roll ring buffer.
    delay(VAD_POST_PLAYBACK_COOLDOWN_MS);
    i2s_zero_dma_buffer(MIC_I2S_PORT);
    g_prevX = 0;
    g_prevY = 0;
    g_prerollWriteIdx = 0;
    g_prerollFull = false;
    g_vadOnsetCount = 0;

    int16_t dummy[IO_CHUNK_SAMPLES];
    size_t count = 0;
    for (int i = 0; i < 4; ++i) {
        readAndFilterMicChunk(dummy, IO_CHUNK_SAMPLES, count);
    }
}

static void calibrateNoiseFloor() {
    flushMicAfterPlayback();
    int16_t chunk[IO_CHUNK_SAMPLES];
    size_t count = 0;
    int32_t frameRms[30] = {};
    uint32_t frames = 0;

    // Sample ~480 ms (30 frames x 16 ms) and take median so brief bumps don't skew floor
    for (int i = 0; i < 30; ++i) {
        int32_t rms = readAndFilterMicChunk(chunk, IO_CHUNK_SAMPLES, count);
        if (count > 0 && frames < 30) {
            frameRms[frames++] = rms;
        }
    }
    for (uint32_t i = 1; i < frames; ++i) {
        int32_t key = frameRms[i];
        uint32_t j = i;
        while (j > 0 && frameRms[j - 1] > key) {
            frameRms[j] = frameRms[j - 1];
            j--;
        }
        frameRms[j] = key;
    }
    int32_t ambientRms = (frames > 0) ? frameRms[frames / 2] : 0;
    if (ambientRms <= 0) {
        g_autoVadEnabled = false;
        g_cfg.vad = false;
        g_vadThresholdRms = 1500;
        Serial.println("[VAD] Ambient RMS=0 (mic disconnected) -> Auto-VAD disabled; use GPIO 1 PTT.");
        return;
    }
    if (ambientRms > VAD_MAX_VALID_AMBIENT_RMS) {
        Serial.printf("[VAD] High ambient median RMS=%ld > %ld (clamping so wake word & VAD stay active)\n",
                      static_cast<long>(ambientRms), static_cast<long>(VAD_MAX_VALID_AMBIENT_RMS));
        ambientRms = VAD_MAX_VALID_AMBIENT_RMS;
    }

    g_sleepAmbientRms = static_cast<float>(ambientRms);
    g_lastVadAdaptMs = millis();
    g_vadThresholdRms = max<int32_t>(VAD_MIN_RMS_THRESHOLD, ambientRms * 3);
    Serial.printf("[VAD] Calibrated ambient median RMS=%ld -> Speech trigger threshold RMS=%ld\n",
                  static_cast<long>(ambientRms), static_cast<long>(g_vadThresholdRms));
}

// #4 Non-blocking boot hardware self-test (warn-only; never halts boot)
static void runBootSelfTest() {
    uint32_t waitStart = millis();
    while (!g_displayReady && (millis() - waitStart) < 500) {
        delay(10);
    }
    int16_t probe[IO_CHUNK_SAMPLES];
    size_t count = 0;
    int32_t maxRms = 0;
    for (int i = 0; i < 6; ++i) {
        int32_t r = readAndFilterMicChunk(probe, IO_CHUNK_SAMPLES, count);
        if (r > maxRms) maxRms = r;
    }
    const bool micOk = (count > 0 && maxRms > 0);
    const size_t freePsramKb = ESP.getFreePsram() / 1024U;
    Serial.printf("[SELFTEST] Display=%s | Mic=%s(rms=%ld) | Speaker=OK | FreePSRAM=%u KB | FreeHeap=%u B\n",
                  g_displayReady ? "OK" : "WARN",
                  micOk ? "OK" : "WARN(0-energy/loose-pin)",
                  static_cast<long>(maxRms),
                  static_cast<unsigned>(freePsramKb),
                  ESP.getFreeHeap());
}

static size_t capturePttUtterance() {
    g_robotState = STATE_LISTENING;
    size_t recorded = 0;
    g_prevX = 0;
    g_prevY = 0;
    i2s_zero_dma_buffer(MIC_I2S_PORT);

    while (digitalRead(PIN_PTT_BTN) == LOW && recorded < MAX_RECORD_SAMPLES) {
        size_t count = 0;
        size_t space = MAX_RECORD_SAMPLES - recorded;
        size_t req = (space < IO_CHUNK_SAMPLES) ? space : IO_CHUNK_SAMPLES;
        readAndFilterMicChunk(g_recordPsramBuf + recorded, req, count);
        recorded += count;
    }
    return recorded;
}

static size_t captureVadUtteranceFromPreroll() {
    g_robotState = STATE_LISTENING;
    size_t recorded = 0;

    // 1. Prepend the 250 ms circular pre-roll buffer so initial consonant is preserved
    if (g_prerollFull) {
        size_t tailLen = VAD_PREROLL_SAMPLES - g_prerollWriteIdx;
        memcpy(g_recordPsramBuf, g_prerollPsramBuf + g_prerollWriteIdx, tailLen * sizeof(int16_t));
        memcpy(g_recordPsramBuf + tailLen, g_prerollPsramBuf, g_prerollWriteIdx * sizeof(int16_t));
        recorded = VAD_PREROLL_SAMPLES;
    } else if (g_prerollWriteIdx > 0) {
        memcpy(g_recordPsramBuf, g_prerollPsramBuf, g_prerollWriteIdx * sizeof(int16_t));
        recorded = g_prerollWriteIdx;
    }
    g_prerollWriteIdx = 0;
    g_prerollFull = false;

    // 2. Record until 600 ms of trailing silence or MAX_RECORD_SAMPLES (8 s)
    uint32_t lastVoiceMs = millis();
    uint32_t activeVoiceFrames = VAD_ONSET_FRAMES_REQUIRED;
    while (recorded < MAX_RECORD_SAMPLES) {
        size_t count = 0;
        size_t space = MAX_RECORD_SAMPLES - recorded;
        size_t req = (space < IO_CHUNK_SAMPLES) ? space : IO_CHUNK_SAMPLES;
        int32_t rms = readAndFilterMicChunk(g_recordPsramBuf + recorded, req, count);
        recorded += count;

        if (rms >= g_vadThresholdRms) {
            lastVoiceMs = millis();
            activeVoiceFrames++;
        } else if ((millis() - lastVoiceMs) >= VAD_SILENCE_HANGOVER_MS) {
            break;
        }
    }

    // Require at least ~320 ms (20 chunks) of active voice frames above threshold
    if (activeVoiceFrames < 20) {
        return 0;
    }
    return recorded;
}

// Trims leading/trailing quiet frames from g_recordPsramBuf in place while keeping 150 ms
// padding on each side. Safe fallback: returns original sampleCount if nothing can be trimmed.
static size_t trimSilenceFromRecording(int16_t* buf, size_t sampleCount) {
    if (!buf || sampleCount <= MIN_VALID_SAMPLES) {
        return sampleCount;
    }
    const size_t frameLen = IO_CHUNK_SAMPLES; // 256 samples = 16 ms @ 16 kHz
    const size_t padSamples = (MIC_SAMPLE_RATE * 150U) / 1000U; // 150 ms padding each side
    const int32_t trimThresh = max<int32_t>(800, g_vadThresholdRms / 2);

    bool found = false;
    size_t firstActive = 0;
    size_t lastActiveEnd = 0;

    for (size_t pos = 0; pos < sampleCount; pos += frameLen) {
        size_t n = sampleCount - pos;
        if (n > frameLen) n = frameLen;
        uint64_t sumSq = 0;
        for (size_t i = 0; i < n; ++i) {
            int32_t s = buf[pos + i];
            sumSq += static_cast<uint64_t>(s * s);
        }
        int32_t rms = (n > 0) ? static_cast<int32_t>(sqrtf(static_cast<float>(sumSq) / n)) : 0;
        if (rms >= trimThresh) {
            if (!found) {
                firstActive = pos;
                found = true;
            }
            lastActiveEnd = pos + n;
        }
    }
    if (!found) {
        return sampleCount;
    }

    size_t startSample = (firstActive > padSamples) ? (firstActive - padSamples) : 0;
    size_t endSample   = (lastActiveEnd + padSamples < sampleCount) ? (lastActiveEnd + padSamples) : sampleCount;
    if (endSample <= startSample) {
        return sampleCount;
    }
    size_t newCount = endSample - startSample;
    // Only trim if result stays valid and saves at least 100 ms (1600 samples)
    if (newCount < MIN_VALID_SAMPLES || (newCount + 1600U) >= sampleCount) {
        return sampleCount;
    }
    if (startSample > 0) {
        memmove(buf, buf + startSample, newCount * sizeof(int16_t));
    }
    const unsigned oldMs = static_cast<unsigned>(sampleCount / (MIC_SAMPLE_RATE / 1000U));
    const unsigned newMs = static_cast<unsigned>(newCount / (MIC_SAMPLE_RATE / 1000U));
    Serial.printf("[VAD] Trimmed silence: %u ms -> %u ms (saved %u ms)\n", oldMs, newMs, oldMs - newMs);
    return newCount;
}

#include "wake_word.h"
#include "direct_mode.h"

static void processGatewayTurn(size_t sampleCount) {
    if (!ensureWiFiAndClock()) {
        return;
    }

    g_robotState = STATE_THINKING;
    const size_t payloadBytes = sampleCount * sizeof(int16_t);
    String url = g_cfg.gatewayUrl + "/talk";

    HTTPClient http;
    WiFiClient plainClient;
    WiFiClientSecure tlsClient;

    http.setTimeout(30000);
    if (url.startsWith("https://")) {
        tlsClient.setCACert(GATEWAY_ROOT_CA_PEM);
        tlsClient.setTimeout(30);
        http.begin(tlsClient, url);
    } else {
        http.begin(plainClient, url);
    }

    const char* headerKeys[] = {"X-Sample-Rate", "X-Action"};
    http.collectHeaders(headerKeys, 2);
    http.addHeader("Authorization", String("Bearer ") + g_cfg.gatewayToken);
    http.addHeader("X-Session-Id", String("esp32s3-") + String(static_cast<uint32_t>(ESP.getEfuseMac() & 0xFFFFFFFFULL), HEX));
    http.addHeader("Content-Type", "audio/pcm;rate=16000");

    // Zero automatic retries on error so a failure never loops and burns quota
    int status = http.POST(reinterpret_cast<uint8_t*>(g_recordPsramBuf), payloadBytes);
    if (status == 200) {
        uint32_t sampleRate = TTS_DEFAULT_RATE;
        if (http.hasHeader("X-Sample-Rate")) {
            uint32_t parsed = static_cast<uint32_t>(http.header("X-Sample-Rate").toInt());
            if (parsed >= 8000 && parsed <= 48000) {
                sampleRate = parsed;
            }
        }
        ESP_ERROR_CHECK(i2s_set_clk(AMP_I2S_PORT, sampleRate,
                                    I2S_BITS_PER_SAMPLE_16BIT, I2S_CHANNEL_STEREO));

        g_activeExpression = EXPR_NEUTRAL;
        if (http.hasHeader("X-Action")) {
            String act = http.header("X-Action");
            act.trim();
            act.toUpperCase();
            if (act == "WAVE") {
                g_activeExpression = EXPR_WAVE;
                triggerServoWaveIfEnabled();
            } else if (act == "HAPPY") {
                g_activeExpression = EXPR_HAPPY;
            } else if (act == "SURPRISED") {
                g_activeExpression = EXPR_SURPRISED;
            } else if (act == "SAD") {
                g_activeExpression = EXPR_SAD;
            }
        }

        RobotVoiceI2SSink sink(g_prebufPsram, PREBUFFER_BYTES);
        sink.reset();
        http.writeToStream(&sink);
        sink.flushRemaining();

        Serial.printf("[Robot] Turn complete (%u PCM bytes played) | Free Heap: %u\n",
                      static_cast<unsigned>(sink.totalPlayedBytes()), ESP.getFreeHeap());
        g_activeExpression = EXPR_NEUTRAL;
        g_robotState = STATE_IDLE;
    } else if (status == 204) {
        // Silence or empty transcript
        i2s_zero_dma_buffer(AMP_I2S_PORT);
        g_robotState = STATE_IDLE;
    } else {
        i2s_zero_dma_buffer(AMP_I2S_PORT);
        Serial.printf("[ERROR] Gateway /talk returned HTTP %d\n", status);
        g_robotState = STATE_ERROR;
        delay(2500);
        g_robotState = STATE_IDLE;
    }

    http.end();
    flushMicAfterPlayback();
}

static void processTalkTurn(size_t sampleCount) {
    if (g_turnBusy) {
        return;
    }
    g_turnBusy = true;
    sampleCount = trimSilenceFromRecording(g_recordPsramBuf, sampleCount);
    if (g_cfg.mode == "direct") {
        processDirectTurn(sampleCount);
    } else {
        processGatewayTurn(sampleCount);
    }
    g_vadOnsetCount = 0;
    g_prerollWriteIdx = 0;
    g_prerollFull = false;
    g_turnBusy = false;
}

void setup() {
    Serial.begin(115200);
    uint32_t startMs = millis();
    while (!Serial && (millis() - startMs < 3000)) {
        delay(10);
    }

    pinMode(PIN_PTT_BTN, INPUT_PULLUP);
    configLoad();
    g_autoVadEnabled = g_cfg.vad;
    g_robotAwake = !wakeGateActive();
    g_awakeLastActivityMs = millis();

    g_recordPsramBuf  = static_cast<int16_t*>(ps_malloc(MAX_RECORD_SAMPLES * sizeof(int16_t)));
    g_prerollPsramBuf = static_cast<int16_t*>(ps_malloc(VAD_PREROLL_SAMPLES * sizeof(int16_t)));
    g_prebufPsram     = static_cast<uint8_t*>(ps_malloc(PREBUFFER_BYTES));
    if (!g_recordPsramBuf || !g_prerollPsramBuf || !g_prebufPsram || !directModeAllocate()) {
        Serial.println("[FAIL] PSRAM allocation failed in robot_main!");
        while (true) { delay(1000); }
    }

    // Start Core 0 Display Task (priority 1, non-blocking ~30 FPS eye animation;
    // runs separately from Core 1 Arduino loop() so TLS & I2S never freeze the face)
    xTaskCreatePinnedToCore(displayTask, "DisplayTask", 6144, nullptr, 1, nullptr, 0);

    initAudioI2S();
    runBootSelfTest();
    ensureWiFiAndClock();
    {
        int bootRssi = -127;
        uint8_t bootRating = wifiSignalRating(bootRssi);
        Serial.printf("[WIFI] Boot RSSI=%d dBm -> rating %u/5\n", bootRssi, bootRating);
        if (bootRating <= 2) {
            directSpeakWifiStrengthWarning(bootRating);
        }
    }
    configServerBegin();
    const bool wwReady = wakeWordInit();
    if (wakeGateActive() && !wwReady) {
        g_robotAwake = true;
        Serial.println("[WAKE-OFFLINE] Wake word init failed -> staying awake");
    }
    if (g_autoVadEnabled) {
        calibrateNoiseFloor();
        wakeWordReset();
    }
    Serial.printf("[READY] Robot Online | Mode: %s (LLM: %s) | VAD: %s | Config API: http://%s/config\n",
                  g_cfg.mode.c_str(), g_cfg.llm.c_str(), g_autoVadEnabled ? "ON" : "OFF",
                  WiFi.localIP().toString().c_str());
    if (!g_robotAwake) {
        Serial.println("[WAKE-OFFLINE] Sleeping - say 'Hey Robo' offline (0 API calls)");
    }
}

void loop() {
    g_configServer.handleClient();
    if (g_cfgVadChangedPending) {
        g_cfgVadChangedPending = false;
        g_autoVadEnabled = g_cfg.vad;
        if (g_autoVadEnabled) {
            calibrateNoiseFloor();
            wakeWordReset();
        } else {
            flushMicAfterPlayback();
        }
    }
    if (g_cfgSessionResetPending) {
        g_cfgSessionResetPending = false;
        directResetSession("config changed");
    }
    if (!wakeGateActive() || !g_wakeWordReady) {
        if (!g_robotAwake) {
            g_robotAwake = true;
            g_awakeLastActivityMs = millis();
        }
    } else if (g_robotAwake && (millis() - g_awakeLastActivityMs) >= WAKE_WINDOW_IDLE_MS) {
        g_robotAwake = false;
        wakeWordReset();
        directResetSession("2 min idle -> sleep");
        Serial.println("[WAKE-OFFLINE] 2 min idle -> sleeping (say 'Hey Robo')");
    }

    // 0. Single-Request Bit-Flag Lock: drop any new voice/button input while a turn is processing
    if (g_turnBusy) {
        delay(10);
        return;
    }

    // 1. Check GPIO 1 Button: Hold (>= 400 ms) = Push-to-Talk; Quick Tap (< 350 ms) = Toggle Hands-Free VAD
    if (digitalRead(PIN_PTT_BTN) == LOW) {
        delay(30); // 30 ms press debounce
        if (digitalRead(PIN_PTT_BTN) == LOW) {
            uint32_t pressStartMs = millis();
            size_t samples = capturePttUtterance();
            uint32_t heldMs = millis() - pressStartMs;
            while (digitalRead(PIN_PTT_BTN) == LOW) {
                delay(10);
            }
            delay(30); // Release debounce

            if (heldMs < 350 && samples < MIN_VALID_SAMPLES) {
                g_autoVadEnabled = !g_autoVadEnabled;
                g_cfg.vad = g_autoVadEnabled;
                if (g_autoVadEnabled) {
                    calibrateNoiseFloor();
                    wakeWordReset();
                } else {
                    flushMicAfterPlayback();
                }
                g_robotState = STATE_IDLE;
                Serial.printf("[MODE] Hands-Free Always-Listening VAD toggled %s\n",
                              g_autoVadEnabled ? "ON" : "OFF (Push-to-Talk only)");
            } else if (samples >= MIN_VALID_SAMPLES) {
                g_robotAwake = true;
                g_awakeLastActivityMs = millis();
                wakeWordReset();
                processTalkTurn(samples);
            } else {
                flushMicAfterPlayback();
                g_robotState = STATE_IDLE;
            }
            return;
        }
    }

    // 2. Hands-Free Always-Listening Audio Loop:
    //    - Sleeping: 100%-offline TFLite-Micro "Hey Robo" detector (0 cloud calls)
    //    - Awake:    Energy VAD with 250 ms Circular Pre-Roll -> Gemini chat
    if (g_autoVadEnabled) {
        int16_t chunk[IO_CHUNK_SAMPLES];
        int16_t wakeChunk[IO_CHUNK_SAMPLES];
        size_t count = 0;
        int32_t rms = readAndFilterMicChunk(chunk, IO_CHUNK_SAMPLES, count, wakeChunk);
        if (!g_robotAwake && g_wakeWordReady) {
            // #3 Passive VAD noise-floor tracking while sleeping (100% isolated from Colab wake-word model)
            if (rms > 0 && rms < g_vadThresholdRms) {
                g_sleepAmbientRms = g_sleepAmbientRms * 0.992f + static_cast<float>(rms) * 0.008f;
                const uint32_t nowMs = millis();
                if ((nowMs - g_lastVadAdaptMs) >= 15000UL) {
                    g_lastVadAdaptMs = nowMs;
                    int32_t amb = static_cast<int32_t>(g_sleepAmbientRms);
                    if (amb < 400) amb = 400;
                    if (amb > VAD_MAX_VALID_AMBIENT_RMS) amb = VAD_MAX_VALID_AMBIENT_RMS;
                    int32_t nextThresh = max<int32_t>(VAD_MIN_RMS_THRESHOLD, amb * 3);
                    if (abs(nextThresh - g_vadThresholdRms) >= 300) {
                        g_vadThresholdRms = nextThresh;
                        Serial.printf("[VAD] Passive floor adapt -> ambient=%ld, threshold=%ld\n",
                                      static_cast<long>(amb), static_cast<long>(g_vadThresholdRms));
                    }
                }
            }
            float avgProb = 0.0f;
            float maxProb = 0.0f;
            bool woken = wakeWordFeedPcm(wakeChunk, count, avgProb, maxProb);
            static uint32_t s_lastCandLogMs = 0;
            if (maxProb >= 0.25f && (millis() - s_lastCandLogMs) >= 400) {
                s_lastCandLogMs = millis();
                Serial.printf("[WAKE-OFFLINE] Hearing candidate (rms=%d, avg=%.2f, max=%.2f)\n",
                              rms, avgProb, maxProb);
            }
            if (woken) {
                Serial.printf("[WAKE-OFFLINE] 'Hey Robo' detected! (avg=%.2f, max=%.2f) -> awake (2 min chat)\n",
                              avgProb, maxProb);
                g_robotAwake = true;
                g_awakeLastActivityMs = millis();
                directPlayLocalChime(false);
                flushMicAfterPlayback();
                wakeWordReset();
            }
        } else {
            for (size_t i = 0; i < count; ++i) {
                g_prerollPsramBuf[g_prerollWriteIdx++] = chunk[i];
                if (g_prerollWriteIdx >= VAD_PREROLL_SAMPLES) {
                    g_prerollWriteIdx = 0;
                    g_prerollFull = true;
                }
            }

            if (rms >= g_vadThresholdRms) {
                g_vadOnsetCount++;
                if (g_vadOnsetCount >= VAD_ONSET_FRAMES_REQUIRED) {
                    g_vadOnsetCount = 0;
                    size_t vadSamples = captureVadUtteranceFromPreroll();
                    if (vadSamples >= MIN_VALID_SAMPLES) {
                        Serial.printf("[VAD] Captured %u ms utterance -> processing\n",
                                      static_cast<unsigned>(vadSamples / (MIC_SAMPLE_RATE / 1000)));
                        processTalkTurn(vadSamples);
                    } else {
                        flushMicAfterPlayback();
                        g_robotState = STATE_IDLE;
                    }
                }
            } else {
                g_vadOnsetCount = 0;
            }
        }
    } else {
        delay(10);
    }
}
