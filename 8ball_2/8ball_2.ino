#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <LovyanGFX.hpp>
#include <esp_sleep.h>
#include <driver/gpio.h>
#include <math.h>
#include <string.h>

// ============================================================
// USER ORIENTATION, POWER & BATTERY PROTECTION SETTINGS
// ============================================================
// Defaulted true for Waveshare ESP32-S3-Touch-LCD-1.28 QMI8658 orientation
#define SWAP_XY_GRAVITY      true
#define INVERT_GRAV_X        false
#define INVERT_GRAV_Y        false

// Tempest tilt control mode:
// false = 360-deg Tilt-to-Aim (tilt toward any lane, like Tilt Maze)
// true  = Left/Right Tilt-to-Spin (tilt left = CCW, tilt right = CW)
#define TEMPEST_TILT_SPINNER false
#define INVERT_TEMPEST_SPIN  false

// Power-saving & wake behavior
// Set WAKE_ON_TOUCH false for pocket carry so only a deliberate shake wakes it
#define WAKE_ON_TOUCH        true
constexpr unsigned long IDLE_DIM_MS        = 20000;  // Dim (or enter charge dock) after 20s idle
constexpr unsigned long IDLE_SLEEP_MS      = 45000;  // Light sleep on battery after 45s total idle
constexpr uint8_t       BRIGHT_ACTIVE      = 220;    // Normal backlight (0-255)
constexpr uint8_t       BRIGHT_DIM         = 36;     // Dimmed backlight on battery (0-255)
constexpr uint8_t       BRIGHT_CHARGE_DOCK = 55;     // Ambient charging dock screen brightness
constexpr uint32_t      SLEEP_POLL_MS      = 100;    // Accel check interval in light sleep
constexpr float         IDLE_MOTION_G      = 0.14f;  // Motion threshold to reset idle timer
constexpr float         WAKE_SHAKE_G       = 0.45f;  // |totalG - 1.0| needed to shake-wake
constexpr float         WAKE_STEP_G        = 0.55f;  // 100ms jolt delta needed to shake-wake

// Battery ADC & rebound-proof USB charge detection (GPIO1, 200K/100K divider = 3.0x)
constexpr float BAT_DIVIDER_RATIO       = 3.0f;    // Tune slightly if multimeter differs
constexpr float CHARGE_HIGH_V           = 4.22f;   // Above this voltage -> USB power / CV rail
constexpr float CHARGE_CV_V             = 4.21f;   // Charger in constant-voltage top-off above this
constexpr float CHARGE_JUMP_V           = 0.15f;   // Step up (150mV) -> USB plugged in
constexpr float UNPLUG_DROP_V           = 0.14f;   // Step down (140mV) -> USB unplugged
constexpr float CHARGE_HUGE_STEP_V      = 0.25f;   // Instant plug/unplug even during bright fade
constexpr float CHARGE_RISE_V           = 0.030f;  // Sustained 30s rise at full brightness
constexpr float DISCHARGE_DROP_V        = 0.045f;  // Drop from peak while <4.15V -> unplugged
constexpr unsigned long BRIGHT_GUARD_MS = 5000;    // Mask small load rebounds after dimming

// Low-battery warning & deep-sleep cutoff (calibrated for standard 3.7V LiPo/Li-ion)
constexpr float    LOW_BAT_WARN_V          = 3.30f;  // Show red low-battery badge (filtered slow V)
constexpr float    LOW_BAT_CUTOFF_ACTIVE_V = 3.15f;  // Under active load for 3s -> deep sleep
constexpr float    LOW_BAT_CUTOFF_SLEEP_V  = 3.22f;  // Resting in light sleep -> deep sleep
constexpr float    LOW_BAT_RECOVER_V       = 3.60f;  // Voltage needed to exit lockout on USB-C
constexpr uint32_t LOCKOUT_POLL_SEC        = 10;     // Deep-sleep USB check interval (seconds)

// Shake sensitivity while awake (lower = easier to trigger)
constexpr float SHAKE_DELTA_G    = 0.42f;
constexpr float SHAKE_TRIGGER    = 0.50f;

// Accelerating 3-beat heartbeat pre-reveal tuning (scaled for larger center die)
constexpr int   PULSE_COUNT            = 3;      // Number of lub-dub heartbeats before reveal
constexpr float PULSE_START_PERIOD_SEC = 0.74f;  // First beat duration (~81 BPM)
constexpr float PULSE_END_PERIOD_SEC   = 0.44f;  // Final beat duration (~136 BPM)
constexpr float PULSE_MIN_STRENGTH     = 0.60f;  // First beat relative intensity (0.0-1.0)
constexpr float PULSE_MAX_STRENGTH     = 1.00f;  // Final beat relative intensity (0.0-1.0)
constexpr float PULSE_BASE_R           = 56.0f;  // Resting radius between beats (px)
constexpr float PULSE_AMP_R            = 24.0f;  // Max extra radius added on final peak beat (px)

// Tilt deadband (G) below which UI/swipe angle holds steady
constexpr float TILT_LOCK_MIN_G      = 0.22f;  // 8-Ball & Dice modes (~13 deg)
constexpr float MAZE_TILT_LOCK_MIN_G = 0.55f;  // Maze, Tempest, Stir & Buddy (~33 deg)

// Global edge-to-edge swipe thresholds (both vertical mode switch & horizontal option switch)
constexpr float         SWIPE_MIN_PX      = 115.0f; // Must cross ~half the 240px screen
constexpr float         SWIPE_AXIS_RATIO  = 2.20f;  // Must be a clean, straight swipe
constexpr unsigned long SWIPE_MAX_DUR_MS  = 350;    // Must be a brisk flick (<0.35s)
constexpr float         SWIPE_EDGE_OFFSET = 50.0f;  // Must start near rim and swipe across center
constexpr unsigned long DIAG_HOLD_MS      = 1100;   // Tap-then-hold duration to unlock Diagnostics

// NVS flash namespace (max 15 characters)
constexpr const char *NVS_NAMESPACE = "magic8";

// Particle physics & trail sizing (130 particles @ 4px radius around 78px die)
constexpr int   NUM_PARTICLES    = 130;
constexpr int   TRAIL_LEN        = 6;      // 5 trailing line segments per spark
constexpr float PARTICLE_R       = 4.0f;
constexpr float PARTICLE_D       = PARTICLE_R * 2.0f;
constexpr float BOUND_CX         = 120.0f;
constexpr float BOUND_CY         = 120.0f;
constexpr float BOUND_R          = 114.0f;
constexpr float MAX_CENTER_R     = BOUND_R - PARTICLE_R;

// Enlarged center floating die & shared rotating offscreen sprite
constexpr float DIE_TARGET_R     = 78.0f;
constexpr float IDLE_8_R         = 58.0f;
constexpr float TRI_RADIUS       = 74.0f;
constexpr float DICE_POLY_R      = 72.0f;
constexpr int   DIE_SPRITE_SIZE  = 156;
constexpr int   DIE_SPRITE_HALF  = DIE_SPRITE_SIZE / 2;
constexpr uint16_t COL_CHROMA    = 0x0001;  // Unique RGB565 transparency key

// Spatial hash grid (cell size = particle diameter -> 30x30 grid)
constexpr int   CELL_SIZE        = 8;
constexpr int   GRID_W           = 240 / CELL_SIZE;
constexpr int   GRID_H           = 240 / CELL_SIZE;
constexpr int   GRID_CELLS       = GRID_W * GRID_H;

constexpr int   SUBSTEPS         = 2;
constexpr float GRAV_SCALE       = 780.0f;
constexpr float MAX_ACCEL_G      = 3.5f;
constexpr float TOUCH_RADIUS     = 16.0f;

// Concentric Polar Tilt Maze geometry, kill zones & physics
constexpr int   MAZE_MAX_RINGS   = 6;
constexpr int   MAZE_MAX_SECS    = 10;
constexpr int   MAZE_MAX_TRAPS   = 8;
constexpr int   MAZE_TRAIL_LEN   = 8;
constexpr int   MAZE_WIN_SPARKS  = 60;
constexpr int   MAZE_TRAP_SPARKS = 28;
constexpr float MAZE_R_GOAL      = 23.0f;
constexpr float MAZE_R_OUTER     = 113.0f;
constexpr int   MAZE_SUBSTEPS    = 4;
constexpr float MAZE_GRAV_MULT   = 0.95f;
constexpr float MAZE_DAMPING     = 0.986f;
constexpr float MAZE_BOUNCE      = 0.28f;
constexpr float MAZE_MAX_SPEED   = 340.0f;

// Tempest Vector Arcade geometry & tilt tuning
constexpr int   T_LANES           = 12;
constexpr int   T_SHAPES          = 5;
constexpr int   T_MAX_ENEMIES     = 14;
constexpr int   T_MAX_BOLTS       = 12;
constexpr int   T_MAX_ESHOTS      = 8;
constexpr int   T_MAX_SPARKS      = 36;
constexpr float T_RIM_R           = 94.0f;
constexpr float T_PIT_R           = 15.0f;
constexpr float T_TILT_DEADZONE   = 0.14f;  // ~8 deg deadband when held flat
constexpr float T_TILT_AIM_RESP   = 14.0f;  // Tracking speed for 360-deg tilt aim
constexpr float T_TILT_SPIN_SPEED = 14.0f;  // Lanes/sec at full tilt (spinner mode)

// Stir the Pot (Advected Self-Healing Ribbons) tuning
constexpr uint8_t STIR_PAL_COUNT  = 5;
constexpr int     STIR_MAX_NODES  = 220;
constexpr float   STIR_HEAL_SEC   = 5.0f;   // Slow 5.0s self-heal back to pure white
constexpr float   STIR_PUSH_R     = 38.0f;  // Advection / bend radius around finger
constexpr float   STIR_MIN_STEP   = 4.5f;   // Min distance between emitted ribbon nodes

// Pudgy Buddy (Pressurized Spring-Mass Ring + Googly Eyes) tuning
constexpr uint8_t BUDDY_COL_COUNT = 5;
constexpr int     BUDDY_VERTS     = 28;
constexpr float   BUDDY_REST_R    = 55.0f;
constexpr int     BUDDY_SUBSTEPS  = 4;
constexpr float   BUDDY_POKE_R    = 26.0f;

// Mode-switch Xbox-style "Flubber" plasma transition duration
constexpr unsigned long MODE_TRANS_MS = 2000;

// App mode, maze diff, state, pack, die, history & theme constants
constexpr uint8_t MODE_8BALL      = 0;
constexpr uint8_t MODE_DICE       = 1;
constexpr uint8_t MODE_MAZE       = 2;
constexpr uint8_t MODE_TEMPEST    = 3;
constexpr uint8_t MODE_STIR       = 4;
constexpr uint8_t MODE_BUDDY      = 5;
constexpr uint8_t MODE_COUNT      = 6;

constexpr uint8_t MAZE_EASY       = 0;
constexpr uint8_t MAZE_MED        = 1;
constexpr uint8_t MAZE_HARD       = 2;
constexpr uint8_t MAZE_DIFF_COUNT = 3;

constexpr uint8_t DIE_D2          = 0;
constexpr uint8_t DIE_D3          = 1;
constexpr uint8_t DIE_D4          = 2;
constexpr uint8_t DIE_D6          = 3;
constexpr uint8_t DIE_2D6         = 4;
constexpr uint8_t DIE_D8          = 5;
constexpr uint8_t DIE_D10         = 6;
constexpr uint8_t DIE_D12         = 7;
constexpr uint8_t DIE_D20         = 8;
constexpr uint8_t DIE_D100        = 9;
constexpr uint8_t DIE_COUNT       = 10;

constexpr uint8_t ROLL_HIST_SIZE  = 6;

constexpr uint8_t STATE_IDLE_8    = 0;
constexpr uint8_t STATE_SHAKING   = 1;
constexpr uint8_t STATE_PULSING   = 2;
constexpr uint8_t STATE_REVEALING = 3;
constexpr uint8_t STATE_SHOWING   = 4;

constexpr uint8_t PACK_CLASSIC    = 0;
constexpr uint8_t PACK_SARCASTIC  = 1;
constexpr uint8_t PACK_WORKSHOP   = 2;
constexpr uint8_t PACK_DEMONIC    = 3;
constexpr uint8_t PACK_SPICY      = 4;
constexpr uint8_t PACK_COUNT      = 5;

constexpr uint8_t THEME_NEON      = 0;
constexpr uint8_t THEME_SYNTH     = 1;
constexpr uint8_t THEME_CLASSIC   = 2;
constexpr uint8_t THEME_SAND      = 3;
constexpr uint8_t THEME_SPARKS    = 4;
constexpr uint8_t THEME_COUNT     = 5;

constexpr uint8_t SENT_YES        = 0;
constexpr uint8_t SENT_MAYBE      = 1;
constexpr uint8_t SENT_NO         = 2;

// ============================================================
// HARDWARE PIN DEFINITIONS (Waveshare ESP32-S3-Touch-LCD-1.28)
// ============================================================
constexpr int PIN_BAT_ADC  = 1;

constexpr int PIN_LCD_SCLK = 10;
constexpr int PIN_LCD_MOSI = 11;
constexpr int PIN_LCD_CS   = 9;
constexpr int PIN_LCD_DC   = 8;
constexpr int PIN_LCD_RST  = 14;
constexpr int PIN_LCD_BL   = 2;

constexpr int PIN_I2C_SDA  = 6;
constexpr int PIN_I2C_SCL  = 7;
constexpr int PIN_TP_RST   = 13;
constexpr int PIN_TP_INT   = 5;

constexpr uint8_t CST816S_ADDR     = 0x15;
constexpr uint8_t QMI_REG_WHO_AM_I = 0x00;
constexpr uint8_t QMI_REG_CTRL1    = 0x02;
constexpr uint8_t QMI_REG_CTRL2    = 0x03;
constexpr uint8_t QMI_REG_CTRL3    = 0x04;
constexpr uint8_t QMI_REG_CTRL7    = 0x08;
constexpr uint8_t QMI_REG_TEMP_L   = 0x33;
constexpr uint8_t QMI_REG_AX_L     = 0x35;
constexpr float   TEMP_LSB_PER_C   = 256.0f;
constexpr float   ACC_LSB_PER_G    = 8192.0f;  // +/-4g range

// RTC-retained flag for low-voltage deep-sleep lockout
RTC_DATA_ATTR bool lowBatLockout = false;

// ============================================================
// MAZE PRESETS, DICE DEFINITIONS & ANSWER PACKS (5 x 20)
// ============================================================
struct MazeConfig {
  uint8_t     rings;
  uint8_t     secs;
  uint8_t     traps;
  float       ballR;
  float       wallHalf;
  float       trapR;
  const char *banner;
  const char *shortName;
};

const MazeConfig MAZE_CONFIGS[MAZE_DIFF_COUNT] = {
  { 4,  8, 3, 5.0f, 1.2f, 5.6f, "MAZE: EASY",   "EASY" },
  { 5,  9, 5, 4.2f, 1.1f, 4.8f, "MAZE: MEDIUM", "MED"  },
  { 6, 10, 8, 3.8f, 1.0f, 4.2f, "MAZE: HARD",   "HARD" }
};

struct DiceHistoryEntry {
  uint8_t dieType;
  uint8_t total;
  uint8_t subA;
  uint8_t subB;
};

const uint8_t DIE_SIDES[DIE_COUNT] = { 2, 3, 4, 6, 12, 8, 10, 12, 20, 100 };

const char *DIE_BANNERS[DIE_COUNT] = {
  "D2 COIN",
  "D3 DIE",
  "D4 DIE",
  "D6 DIE",
  "2D6 DICE",
  "D8 DIE",
  "D10 DIE",
  "D12 DIE",
  "D20 DIE",
  "D100 DIE"
};

const char *DIE_LABELS[DIE_COUNT] = {
  "D2",
  "D3",
  "D4",
  "D6",
  "2D6",
  "D8",
  "D10",
  "D12",
  "D20",
  "D100"
};

struct EightBallAnswer {
  const char *line1;
  const char *line2;
  const char *line3;
  uint8_t     sentiment;
};

constexpr int ANSWERS_PER_PACK = 20;

const char *PACK_BANNERS[PACK_COUNT] = {
  "CLASSIC PACK",
  "SARCASTIC PACK",
  "WORKSHOP DIY",
  "DEMONIC PACK",
  "AFTER DARK"
};

const char *PACK_BADGE_LABELS[PACK_COUNT] = {
  "CLASSIC",
  "SNARK",
  "WORKSHOP",
  "DEMONIC",
  "SPICY"
};

const char *THEME_BANNERS[THEME_COUNT] = {
  "NEON 8-BALL",
  "SYNTHWAVE",
  "CLASSIC LIQUID",
  "DESERT SAND",
  "SPARKS"
};

const char *THEME_SHORT_NAMES[THEME_COUNT] = {
  "NEON",
  "SYNTH",
  "LIQUID",
  "SAND",
  "SPARKS"
};

const EightBallAnswer PACK_ANSWERS[PACK_COUNT][ANSWERS_PER_PACK] = {
  // ---------------- PACK 0: CLASSIC MAGIC 8-BALL ----------------
  {
    { "IT IS",       "CERTAIN",    "",        SENT_YES   },
    { "IT IS",       "DECIDEDLY",  "SO",      SENT_YES   },
    { "WITHOUT",     "A DOUBT",    "",        SENT_YES   },
    { "YES",         "DEFINITELY", "",        SENT_YES   },
    { "YOU MAY",     "RELY ON",    "IT",      SENT_YES   },
    { "AS I SEE IT", "YES",        "",        SENT_YES   },
    { "MOST",        "LIKELY",     "",        SENT_YES   },
    { "OUTLOOK",     "GOOD",       "",        SENT_YES   },
    { "YES",         "",           "",        SENT_YES   },
    { "SIGNS POINT", "TO YES",     "",        SENT_YES   },
    { "REPLY HAZY",  "TRY AGAIN",  "",        SENT_MAYBE },
    { "ASK AGAIN",   "LATER",      "",        SENT_MAYBE },
    { "BETTER NOT",  "TELL YOU",   "NOW",     SENT_MAYBE },
    { "CANNOT",      "PREDICT",    "NOW",     SENT_MAYBE },
    { "CONCENTRATE", "AND ASK",    "AGAIN",   SENT_MAYBE },
    { "DON'T COUNT", "ON IT",      "",        SENT_NO    },
    { "MY REPLY",    "IS NO",      "",        SENT_NO    },
    { "MY SOURCES",  "SAY NO",     "",        SENT_NO    },
    { "OUTLOOK",     "NOT SO",     "GOOD",    SENT_NO    },
    { "VERY",        "DOUBTFUL",   "",        SENT_NO    }
  },

  // ---------------- PACK 1: SARCASTIC / SNARKY ------------------
  {
    { "OH SURE,",    "WHY NOT",    "",        SENT_YES   },
    { "OBVIOUSLY",   "YES",        "",        SENT_YES   },
    { "DO IT FOR",   "THE PLOT",   "",        SENT_YES   },
    { "EVEN A",      "BROKEN",     "CLOCK",   SENT_YES   },
    { "FINE, HAVE",  "IT YOUR",    "WAY",     SENT_YES   },
    { "SURPRISE:",   "IT WORKS",   "",        SENT_YES   },
    { "YES, DON'T",  "MAKE IT",    "WEIRD",   SENT_YES   },
    { "100% YES",    "(PROBABLY)", "",        SENT_YES   },
    { "FLIP A COIN", "SAME ODDS",  "",        SENT_MAYBE },
    { "ASK ME",      "AFTER",      "COFFEE",  SENT_MAYBE },
    { "EMBRACE",     "THE",        "SUCK",    SENT_MAYBE },
    { "MAYBE...",    "DEFINE",     "\"GOOD\"",SENT_MAYBE },
    { "TURN IT OFF", "THEN ON",    "AGAIN",   SENT_MAYBE },
    { "NOPE.",       "NOT EVEN",   "CLOSE",   SENT_NO    },
    { "HARD",        "PASS",       "",        SENT_NO    },
    { "DID YOU",     "REALLY",     "THINK?",  SENT_NO    },
    { "MY SOURCES",  "JUST",       "LAUGHED", SENT_NO    },
    { "BAD IDEA,",   "GREAT",      "STORY",   SENT_NO    },
    { "ABSOLUTELY",  "NOT",        "",        SENT_NO    },
    { "WALK AWAY",   "SLOWLY",     "",        SENT_NO    }
  },

  // ---------------- PACK 2: WORKSHOP / DIY ----------------------
  {
    { "FULL SEND",   "GO FOR IT",  "",        SENT_YES   },
    { "MEASURE",     "TWICE,",     "CUT ONCE",SENT_YES   },
    { "JUST",        "TEST FIT",   "FIRST",   SENT_YES   },
    { "GRAB THE",    "CALIPERS",   "",        SENT_YES   },
    { "ADD MORE",    "CLAMPS",     "",        SENT_YES   },
    { "SOLDER IT",   "AND TEST",   "",        SENT_YES   },
    { "CLEARANCE",   "LOOKS",      "GOOD",    SENT_YES   },
    { "BUY THE",     "GOOD",       "TOOL",    SENT_YES   },
    { "CHECK THE",   "DATASHEET",  "FIRST",   SENT_MAYBE },
    { "CHECK YOUR",  "GROUND",     "WIRE",    SENT_MAYBE },
    { "TEST WITH",   "A METER",    "FIRST",   SENT_MAYBE },
    { "SLEEP ON",    "THIS",       "DESIGN",  SENT_MAYBE },
    { "MAKE A",      "JIG FOR",    "THAT",    SENT_MAYBE },
    { "STOP AND",    "CHECK",      "WIRING!", SENT_NO    },
    { "MAGIC SMOKE", "INCOMING",   "",        SENT_NO    },
    { "DON'T",       "FORCE IT",   "",        SENT_NO    },
    { "TOO TIGHT",   "ADD 0.2MM",  "GAP",     SENT_NO    },
    { "READ THE",    "MANUAL",     "FIRST",   SENT_NO    },
    { "REBUILD",     "IT FROM",    "SCRATCH", SENT_NO    },
    { "STEP AWAY",   "FROM THE",   "BENCH",   SENT_NO    }
  },

  // ---------------- PACK 3: HORROR / DEMONIC --------------------
  {
    { "THE VOID",    "SAYS YES",   "",        SENT_YES   },
    { "BLOOD",       "SEALS IT",   "",        SENT_YES   },
    { "IT DEMANDS",  "IT",         "",        SENT_YES   },
    { "SOUL",        "CLAIMED",    "",        SENT_YES   },
    { "FEED THE",    "DARKNESS",   "",        SENT_YES   },
    { "YES, IN",     "SHADOW",     "",        SENT_YES   },
    { "THE RITUAL",  "ACCEPTS",    "",        SENT_YES   },
    { "EMBRACE",     "THE DOOM",   "",        SENT_YES   },
    { "DON'T LOOK",  "BEHIND",     "YOU",     SENT_MAYBE },
    { "THE SPIRITS", "WHISPER",    "",        SENT_MAYBE },
    { "WAIT UNTIL",  "MIDNIGHT",   "",        SENT_MAYBE },
    { "OFFER A",     "SACRIFICE",  "",        SENT_MAYBE },
    { "IT WATCHES",  "AND WAITS",  "",        SENT_MAYBE },
    { "DOOM",        "AWAITS",     "",        SENT_NO    },
    { "TURN BACK",   "NOW",        "",        SENT_NO    },
    { "YOUR FATE",   "IS CURSED",  "",        SENT_NO    },
    { "NO ESCAPE",   "FOR YOU",    "",        SENT_NO    },
    { "THE ABYSS",   "REFUSES",    "",        SENT_NO    },
    { "ONLY PAIN",   "LIES AHEAD", "",        SENT_NO    },
    { "NOT A",       "CHANCE,",    "MORTAL",  SENT_NO    }
  },

  // ---------------- PACK 4: SEXY / PROVOCATIVE ------------------
  {
    { "LOCK THE",    "DOOR",       "",        SENT_YES   },
    { "TAKE IT",     "ALL OFF",    "",        SENT_YES   },
    { "YES,",        "HARDER",     "",        SENT_YES   },
    { "DON'T",       "STOP",       "",        SENT_YES   },
    { "ON YOUR",     "KNEES",      "",        SENT_YES   },
    { "WORTH",       "THE RASH",    "",        SENT_YES   },
    { "ALL NIGHT",   "LONG",       "",        SENT_YES   },
    { "GET",         "NAUGHTY",    "",        SENT_YES   },
    { "BEG ME",      "FOR IT",     "",        SENT_MAYBE },
    { "TEASE ME",    "FIRST",      "",        SENT_MAYBE },
    { "KISS AND",    "FIND OUT",   "",        SENT_MAYBE },
    { "ONLY IF",     "YOU BEG",    "",        SENT_MAYBE },
    { "WHISPER",     "IT IN BED",  "",        SENT_MAYBE },
    { "COLD",        "SHOWER",     "",        SENT_NO    },
    { "HANDS OFF",   "FOR NOW",    "",        SENT_NO    },
    { "NOT",         "TONIGHT",    "",        SENT_NO    },
    { "NO, YOU",     "BEHAVE",     "",        SENT_NO    },
    { "TOO HOT",     "TO HANDLE",  "",        SENT_NO    },
    { "YOU CAN'T",   "HANDLE IT",  "",        SENT_NO    },
    { "KEEP YOUR",   "PANTS ON",   "",        SENT_NO    }
  }
};

// ============================================================
// LOVYANGFX DISPLAY CONFIGURATION (GC9A01 240x240)
// ============================================================
class LGFX : public lgfx::LGFX_Device {
  lgfx::Panel_GC9A01 _panel_instance;
  lgfx::Bus_SPI      _bus_instance;
  lgfx::Light_PWM    _light_instance;

public:
  LGFX(void) {
    {
      auto cfg = _bus_instance.config();
      cfg.spi_host    = SPI2_HOST;
      cfg.spi_mode    = 0;
      cfg.freq_write  = 80000000;  // Drop to 40000000 if display glitches
      cfg.freq_read   = 16000000;
      cfg.spi_3wire   = true;
      cfg.use_lock    = true;
      cfg.dma_channel = SPI_DMA_CH_AUTO;
      cfg.pin_sclk    = PIN_LCD_SCLK;
      cfg.pin_mosi    = PIN_LCD_MOSI;
      cfg.pin_miso    = -1;
      cfg.pin_dc      = PIN_LCD_DC;
      _bus_instance.config(cfg);
      _panel_instance.setBus(&_bus_instance);
    }
    {
      auto cfg = _panel_instance.config();
      cfg.pin_cs           = PIN_LCD_CS;
      cfg.pin_rst          = PIN_LCD_RST;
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
      _panel_instance.config(cfg);
    }
    {
      auto cfg = _light_instance.config();
      cfg.pin_bl      = PIN_LCD_BL;
      cfg.invert      = false;
      cfg.freq        = 44100;
      cfg.pwm_channel = 7;
      _light_instance.config(cfg);
      _panel_instance.setLight(&_light_instance);
    }
    setPanel(&_panel_instance);
  }
};

LGFX tft;
LGFX_Sprite canvas(&tft);
LGFX_Sprite dieSprite(&tft);
Preferences prefs;

// ============================================================
// SIMULATION, MAZE, TEMPEST, STIR, BUDDY, 8-BALL & SYSTEM STATE
// ============================================================
float   px[NUM_PARTICLES];
float   py[NUM_PARTICLES];
float   vx[NUM_PARTICLES];
float   vy[NUM_PARTICLES];
uint8_t pShade[NUM_PARTICLES];

uint8_t trailX[NUM_PARTICLES][TRAIL_LEN];
uint8_t trailY[NUM_PARTICLES][TRAIL_LEN];
uint8_t trailHead = 0;

int16_t gridHead[GRID_CELLS];
int16_t gridNext[NUM_PARTICLES];

uint8_t  qmiAddr          = 0x6B;
bool     imuReady         = false;
uint8_t  appMode          = MODE_8BALL;
uint8_t  currentPack      = PACK_CLASSIC;
uint8_t  currentDieType   = DIE_D20;
uint8_t  mazeDiff         = MAZE_EASY;
uint8_t  tempestDiff      = 1;  // 0=Cadet, 1=Arcade, 2=Insane
uint8_t  stirPalette      = 0;  // 0=Rainbow, 1=Neon, 2=Pastel, 3=Fire, 4=Ocean
uint8_t  buddyColor       = 0;  // 0=Slime, 1=Bubblegum, 2=Cyan, 3=Gold, 4=Lava
uint8_t  currentTheme     = THEME_NEON;
uint32_t totalRolls       = 0;
uint32_t mazesSolved      = 0;
uint32_t tempestHighScore = 0;

DiceHistoryEntry rollHistory[ROLL_HIST_SIZE];
uint8_t          rollHistCount = 0;

// Concentric Polar Tilt Maze & Kill Zones state
bool          mazeGenerated = false;
bool          mazeWallIn[MAZE_MAX_RINGS][MAZE_MAX_SECS];
bool          mazeWallCCW[MAZE_MAX_RINGS][MAZE_MAX_SECS];
uint8_t       mazeRings     = 4;
uint8_t       mazeSecs      = 8;
float         mazeTrackW    = 22.5f;
float         mazeBallR     = 5.0f;
float         mazeWallHalf  = 1.2f;
float         mazeTrapR     = 5.6f;
uint8_t       mazeTrapCount = 0;
float         mazeTrapX[MAZE_MAX_TRAPS];
float         mazeTrapY[MAZE_MAX_TRAPS];
float         mazeBallX     = BOUND_CX;
float         mazeBallY     = BOUND_CY;
float         mazeBallVx    = 0.0f;
float         mazeBallVy    = 0.0f;
float         mazeStartX    = BOUND_CX;
float         mazeStartY    = BOUND_CY;
uint8_t       mazeTrailX[MAZE_TRAIL_LEN];
uint8_t       mazeTrailY[MAZE_TRAIL_LEN];
uint8_t       mazeTrailHead = 0;
bool          mazeWon       = false;
bool          mazeDying     = false;
int8_t        mazeKillTrap  = -1;
unsigned long mazeStartMs   = 0;
unsigned long mazeBeaconMs  = 0;
unsigned long mazeWinMs     = 0;
unsigned long mazeDieMs     = 0;
unsigned long mazeShakeGuardUntil = 0;

// Gravity, shake, IMU stats & upright-rotation state
float gravX          = 0.0f;
float gravY          = GRAV_SCALE;
float shakeEnergy    = 0.0f;
float tiltGx         = 0.0f;
float tiltGy         = 1.0f;
bool  tiltInit       = false;
float targetDieAngle = 0.0f;
float dieAngleDeg    = 0.0f;
float levelBiasX     = 0.0f;
float levelBiasY     = 0.0f;
bool          diagLevelZeroed      = false;
unsigned long diagLastTapMs        = 0;

float rawAxG         = 0.0f;
float rawAyG         = 0.0f;
float rawAzG         = 1.0f;
float liveGLoad      = 1.0f;
float diagPeakG      = 1.0f;
float boardTempC     = 25.0f;
bool  tempInit       = false;

// Diagnostics screen & non-blocking slow-screen draw state
bool          inDiagScreen         = false;
uint8_t       diagTftRot           = 0;
bool          diagTouchActive      = false;
bool          diagResetFired       = false;
unsigned long diagTouchDownMs      = 0;
unsigned long diagTouchLastMs      = 0;
unsigned long diagResetBannerUntil = 0;
unsigned long lastSlowDrawMs       = 0;

// Battery ADC, rebound-proof charge detector & cutoff state
bool          batInit            = false;
bool          isCharging         = false;
bool          inChargeDock       = false;
float         batVoltsFast       = 3.90f;
float         batVoltsSlow       = 3.90f;
float         chargePeakVolts    = 3.90f;
float         trendRefVolts      = 3.90f;
unsigned long lastBatPollMs      = 0;
unsigned long trendRefMs         = 0;
unsigned long batTransitionUntil = 0;
unsigned long lowBatSinceMs      = 0;

// Idle power-saving & backlight fade state
unsigned long lastActivityMs    = 0;
unsigned long touchGuardUntil   = 0;
float         idleRefAx         = 0.0f;
float         idleRefAy         = 0.0f;
float         idleRefAz         = 1.0f;
bool          idleRefInit       = false;
float         currentBright     = (float)BRIGHT_ACTIVE;
uint8_t       lastAppliedBright = BRIGHT_ACTIVE;

// Shared 8-Ball / Dice state machine
uint8_t       ballState      = STATE_IDLE_8;
int           currentAnswer  = -1;
int           currentRoll    = 0;
int           currentRollA   = 0;
int           currentRollB   = 0;
unsigned long stateStartMs   = 0;
unsigned long shakeHoldUntil = 0;

// Floating die & heartbeat physics
float dieX        = BOUND_CX;
float dieY        = BOUND_CY;
float dieRadius   = IDLE_8_R;
float dieExpandV  = 0.0f;
float pulseEnv    = 0.0f;
float revealProg  = 0.0f;
float dieBobPhase = 0.0f;

// Touch stirrer, swipe, double-tap, long-press & tap-then-hold state
volatile bool touchIrqFlag     = false;
bool          touchActive      = false;
bool          longPressFired   = false;
bool          secondTapHold    = false;
bool          diagTriggered    = false;
float         touchX           = 120.0f;
float         touchY           = 120.0f;
float         touchVx          = 0.0f;
float         touchVy          = 0.0f;
int16_t       tapStartX        = 0;
int16_t       tapStartY        = 0;
unsigned long tapStartMs       = 0;
unsigned long touchLastMs      = 0;
unsigned long prevTapMs        = 0;
unsigned long swipeCooldownEnd = 0;
bool          hasPrevTap       = false;

// Timing, FPS, toast banner & Flubber mode transition
unsigned long lastStepMicros   = 0;
unsigned long fpsWindowMs      = 0;
uint16_t      fpsFrames        = 0;
uint16_t      simFps           = 0;
char          bannerText[24]   = "";
uint8_t       bannerDotCount   = 0;
uint8_t       bannerActiveDot  = 0;
unsigned long bannerUntil      = 0;
bool          modeTransActive  = false;
unsigned long modeTransStartMs = 0;

// Palettes (RGB565)
uint16_t COL_BG;
uint16_t COL_DIE_WELL;
uint16_t COL_TRI_FILL;
uint16_t COL_GLOW_YES;
uint16_t COL_GLOW_MAYBE;
uint16_t COL_GLOW_NO;
uint16_t COL_GLOW_IDLE;
uint16_t COL_CHG_BOLT;
uint16_t COL_CHG_AMBER;
uint16_t COL_TRAP_RED;
uint16_t COL_TRAP_CORE;
uint16_t COL_DIAG_BG;
uint16_t COL_DIAG_DIM;
uint16_t COL_PALETTE[THEME_COUNT][8];

// Boot splash screen state
bool          inSplashScreen = false;
unsigned long splashStartMs  = 0;
constexpr unsigned long SPLASH_MAX_MS = 4500;  // Auto-dismiss fallback after 4.5s

// Forward declarations across modes
void triggerModeStartupBanner();
void dismissSplashScreen();
void drawSplashScreen();
void spawnParticles();
void drawThickLineCanvas(float x0, float y0, float x1, float y1, float hw, uint16_t col);
void startNewMaze(bool showDiffBanner);
void enterTempestMode();
void startNewTempest(bool showDiffBanner);
void stepTempest(float dt);
void drawTempestFrame();
void tempestTapAction();
void tempestCycleDiff(int dir);
void tempestPostTransition();
const char *tempestDiffName();
void enterStirMode();
void wipeStirPot(bool showWipeBanner);
void stirCyclePalette(int dir);
void stepStir(float dt);
void drawStirFrame();
void stirPostTransition();
const char *stirPaletteName();
void enterBuddyMode();
void buddyCycleColor(int dir);
void buddyHopImpulse();
void stepBuddy(float dt);
void drawBuddyFrame();
void buddyPostTransition();
const char *buddyColorName();
void drawBannerRotated(uint16_t rimGlow);
void drawChargeBadgeTop();
void drawLowBatBadgeTop();

// ============================================================
// SPARK & MAZE TRAIL RING-BUFFER HELPERS
// ============================================================
void resetTrails() {
  for (int i = 0; i < NUM_PARTICLES; i++) {
    uint8_t ix = (uint8_t)constrain((int)lroundf(px[i]), 0, 239);
    uint8_t iy = (uint8_t)constrain((int)lroundf(py[i]), 0, 239);
    for (int t = 0; t < TRAIL_LEN; t++) {
      trailX[i][t] = ix;
      trailY[i][t] = iy;
    }
  }
  trailHead = 0;
}

void recordTrails() {
  trailHead = (uint8_t)((trailHead + 1) % TRAIL_LEN);
  for (int i = 0; i < NUM_PARTICLES; i++) {
    trailX[i][trailHead] = (uint8_t)constrain((int)lroundf(px[i]), 0, 239);
    trailY[i][trailHead] = (uint8_t)constrain((int)lroundf(py[i]), 0, 239);
  }
}

void resetMazeTrail() {
  uint8_t ix = (uint8_t)constrain((int)lroundf(mazeBallX), 0, 239);
  uint8_t iy = (uint8_t)constrain((int)lroundf(mazeBallY), 0, 239);
  for (int t = 0; t < MAZE_TRAIL_LEN; t++) {
    mazeTrailX[t] = ix;
    mazeTrailY[t] = iy;
  }
  mazeTrailHead = 0;
}

void recordMazeTrail() {
  mazeTrailHead = (uint8_t)((mazeTrailHead + 1) % MAZE_TRAIL_LEN);
  mazeTrailX[mazeTrailHead] = (uint8_t)constrain((int)lroundf(mazeBallX), 0, 239);
  mazeTrailY[mazeTrailHead] = (uint8_t)constrain((int)lroundf(mazeBallY), 0, 239);
}

// ============================================================
// NVS FLASH STORAGE (ESP32 PREFERENCES)
// ============================================================
void loadSettingsFromNVS() {
  if (!prefs.begin(NVS_NAMESPACE, false)) return;
  uint8_t  savedMode  = prefs.getUChar("mode",  MODE_8BALL);
  uint8_t  savedPack  = prefs.getUChar("pack",  PACK_CLASSIC);
  uint8_t  savedDie   = prefs.getUChar("die",   DIE_D20);
  uint8_t  savedDiff  = prefs.getUChar("mdiff", MAZE_EASY);
  uint8_t  savedTDiff = prefs.getUChar("tdiff", 1);
  uint8_t  savedSPal  = prefs.getUChar("spal",  0);
  uint8_t  savedBCol  = prefs.getUChar("bcol",  0);
  uint8_t  savedTheme = prefs.getUChar("theme", THEME_NEON);
  uint32_t savedRolls = prefs.getULong("rolls", 0);
  uint32_t savedMazes = prefs.getULong("mclr",  0);
  uint32_t savedTHi   = prefs.getULong("thi",   0);
  uint8_t  savedCnt   = prefs.getUChar("rhcnt", 0);
  float    savedLbx   = prefs.getFloat("lbx", 0.0f);
  float    savedLby   = prefs.getFloat("lby", 0.0f);

  if (savedCnt > ROLL_HIST_SIZE) savedCnt = ROLL_HIST_SIZE;
  size_t gotBytes = prefs.getBytes("rhist", rollHistory, sizeof(rollHistory));
  prefs.end();

  appMode          = (savedMode  < MODE_COUNT)      ? savedMode  : MODE_8BALL;
  currentPack      = (savedPack  < PACK_COUNT)      ? savedPack  : PACK_CLASSIC;
  currentDieType   = (savedDie   < DIE_COUNT)       ? savedDie   : DIE_D20;
  mazeDiff         = (savedDiff  < MAZE_DIFF_COUNT) ? savedDiff  : MAZE_EASY;
  tempestDiff      = (savedTDiff < 3)               ? savedTDiff : 1;
  stirPalette      = (savedSPal  < STIR_PAL_COUNT)  ? savedSPal  : 0;
  buddyColor       = (savedBCol  < BUDDY_COL_COUNT) ? savedBCol  : 0;
  currentTheme     = (savedTheme < THEME_COUNT)     ? savedTheme : THEME_NEON;
  totalRolls       = savedRolls;
  mazesSolved      = savedMazes;
  tempestHighScore = savedTHi;
  levelBiasX       = constrain(savedLbx, -0.5f, 0.5f);
  levelBiasY       = constrain(savedLby, -0.5f, 0.5f);

  if (gotBytes == sizeof(rollHistory)) {
    rollHistCount = 0;
    for (uint8_t i = 0; i < savedCnt; i++) {
      if (rollHistory[i].dieType < DIE_COUNT && rollHistory[i].total > 0) {
        rollHistory[rollHistCount++] = rollHistory[i];
      }
    }
  } else {
    rollHistCount = 0;
  }
}

void saveSettingsToNVS() {
  if (!prefs.begin(NVS_NAMESPACE, false)) return;
  prefs.putUChar("mode",  appMode);
  prefs.putUChar("pack",  currentPack);
  prefs.putUChar("die",   currentDieType);
  prefs.putUChar("mdiff", mazeDiff);
  prefs.putUChar("tdiff", tempestDiff);
  prefs.putUChar("spal",  stirPalette);
  prefs.putUChar("bcol",  buddyColor);
  prefs.putUChar("theme", currentTheme);
  prefs.end();
  lastStepMicros = micros();
}

void saveLevelBiasToNVS() {
  if (!prefs.begin(NVS_NAMESPACE, false)) return;
  prefs.putFloat("lbx", levelBiasX);
  prefs.putFloat("lby", levelBiasY);
  prefs.end();
  lastStepMicros = micros();
}

void saveRollDataToNVS() {
  if (!prefs.begin(NVS_NAMESPACE, false)) return;
  prefs.putULong("rolls", totalRolls);
  prefs.putULong("mclr",  mazesSolved);
  prefs.putULong("thi",   tempestHighScore);
  prefs.putUChar("rhcnt", rollHistCount);
  prefs.putBytes("rhist", rollHistory, sizeof(rollHistory));
  prefs.end();
  lastStepMicros = micros();
}

void pushDiceHistory(uint8_t dieType, uint8_t total, uint8_t subA, uint8_t subB) {
  for (int i = ROLL_HIST_SIZE - 1; i > 0; i--) {
    rollHistory[i] = rollHistory[i - 1];
  }
  rollHistory[0].dieType = dieType;
  rollHistory[0].total   = total;
  rollHistory[0].subA    = subA;
  rollHistory[0].subB    = subB;
  if (rollHistCount < ROLL_HIST_SIZE) {
    rollHistCount++;
  }
}

// ============================================================
// MATH, COLOR & I2C HELPERS
// ============================================================
float wrap180(float angle) {
  while (angle >  180.0f) angle -= 360.0f;
  while (angle < -180.0f) angle += 360.0f;
  return angle;
}

uint16_t lerpColor565(uint16_t c1, uint16_t c2, float t) {
  if (t <= 0.0f) return c1;
  if (t >= 1.0f) return c2;
  int r1 = (c1 >> 11) & 0x1F;
  int g1 = (c1 >> 5)  & 0x3F;
  int b1 =  c1        & 0x1F;
  int r2 = (c2 >> 11) & 0x1F;
  int g2 = (c2 >> 5)  & 0x3F;
  int b2 =  c2        & 0x1F;
  int r  = r1 + (int)lroundf((r2 - r1) * t);
  int g  = g1 + (int)lroundf((g2 - g1) * t);
  int b  = b1 + (int)lroundf((b2 - b1) * t);
  return (uint16_t)((r << 11) | (g << 5) | b);
}

bool i2cWriteByte(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool i2cReadBytes(uint8_t addr, uint8_t reg, uint8_t *buf, size_t len) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)addr, (int)len) != (int)len) return false;
  for (size_t i = 0; i < len; i++) {
    buf[i] = Wire.read();
  }
  return true;
}

int16_t readInt16LE(const uint8_t *buf, int idx) {
  return (int16_t)((uint16_t)buf[idx] | ((uint16_t)buf[idx + 1] << 8));
}

void showBanner(const char *msg, unsigned long durationMs,
                uint8_t dotCount = 0, uint8_t activeDot = 0) {
  strncpy(bannerText, msg, sizeof(bannerText) - 1);
  bannerText[sizeof(bannerText) - 1] = '\0';
  bannerDotCount  = dotCount;
  bannerActiveDot = activeDot;
  bannerUntil     = millis() + durationMs;
}

void noteUserActivity() {
  lastActivityMs = millis();
  if (inChargeDock) {
    inChargeDock   = false;
    lastStepMicros = micros();
    resetTrails();
    resetMazeTrail();
  }
}

void applyBrightness(uint8_t val) {
  if (val != lastAppliedBright) {
    tft.setBrightness(val);
    lastAppliedBright  = val;
    batTransitionUntil = millis() + BRIGHT_GUARD_MS;
  }
}

// ============================================================
// DIAGNOSTICS SCREEN ENTER / EXIT HELPERS
// ============================================================
uint8_t computeSnapRotation() {
  int q = (int)lroundf(dieAngleDeg / 90.0f);
  q = ((q % 4) + 4) % 4;
  return (uint8_t)q;
}

void enterDiagnostics() {
  inDiagScreen    = true;
  inChargeDock    = false;
  modeTransActive = false;
  touchActive     = false;
  longPressFired  = false;
  secondTapHold   = false;
  hasPrevTap      = false;
  diagTouchActive = false;
  diagResetFired  = false;
  lastSlowDrawMs  = 0;
  touchGuardUntil = millis() + 450UL;

  diagTftRot = computeSnapRotation();
  tft.setRotation(diagTftRot);
  noteUserActivity();
}

void exitDiagnostics() {
  if (!inDiagScreen) return;
  inDiagScreen    = false;
  diagTouchActive = false;
  diagResetFired  = false;
  diagTriggered   = false;
  touchActive     = false;
  hasPrevTap      = false;
  touchGuardUntil = millis() + 280UL;

  tft.setRotation(0);
  diagTftRot     = 0;
  lastStepMicros = micros();
  fpsWindowMs    = millis();
  fpsFrames      = 0;
  resetTrails();
  resetMazeTrail();
  noteUserActivity();
}

// ============================================================
// BATTERY ADC, REBOUND-PROOF CHARGE DETECTOR & DEEP-SLEEP CUTOFF
// ============================================================
float readBatteryVoltsRaw() {
  uint32_t mvSum = 0;
  for (int i = 0; i < 8; i++) {
    mvSum += analogReadMilliVolts(PIN_BAT_ADC);
  }
  return (mvSum / 8000.0f) * BAT_DIVIDER_RATIO;
}

int estimateBatteryPercentUnplugged(float v) {
  if (v >= 4.12f) return 100;
  if (v <= 3.20f) return 0;

  if (v >= 3.92f) return 75 + (int)lroundf(((v - 3.92f) / 0.20f) * 25.0f);
  if (v >= 3.74f) return 40 + (int)lroundf(((v - 3.74f) / 0.18f) * 35.0f);
  if (v >= 3.55f) return 15 + (int)lroundf(((v - 3.55f) / 0.19f) * 25.0f);
  return (int)lroundf(((v - 3.20f) / 0.35f) * 15.0f);
}

void enterLowBatteryLockout(bool showWarningScreen) {
  if (inDiagScreen) {
    tft.setRotation(0);
    inDiagScreen = false;
  }

  if (showWarningScreen) {
    canvas.fillSprite(TFT_BLACK);
    canvas.drawCircle(120, 120, 115, COL_GLOW_NO);

    dieSprite.fillSprite(COL_CHROMA);
    dieSprite.drawRoundRect(DIE_SPRITE_HALF - 35, DIE_SPRITE_HALF - 38, 64, 34, 6, COL_GLOW_NO);
    dieSprite.fillRoundRect(DIE_SPRITE_HALF + 29, DIE_SPRITE_HALF - 27, 5, 12, 2, COL_GLOW_NO);
    dieSprite.fillRect(DIE_SPRITE_HALF - 30, DIE_SPRITE_HALF - 33, 8, 24, COL_GLOW_NO);

    dieSprite.setTextDatum(MC_DATUM);
    dieSprite.setFont(&fonts::Font2);
    dieSprite.setTextSize(1);
    dieSprite.setTextColor(COL_GLOW_NO);
    dieSprite.drawString("LOW BATTERY", DIE_SPRITE_HALF, DIE_SPRITE_HALF + 16);
    dieSprite.setTextColor(TFT_LIGHTGREY);
    dieSprite.drawString("PLUG IN USB-C", DIE_SPRITE_HALF, DIE_SPRITE_HALF + 36);

    dieSprite.pushRotateZoomWithAA(&canvas, BOUND_CX, BOUND_CY,
                                   dieAngleDeg, 1.0f, 1.0f, COL_CHROMA);
    canvas.pushSprite(0, 0);

    applyBrightness(140);
    delay(2200);
    for (int b = 140; b >= 0; b -= 7) {
      applyBrightness((uint8_t)b);
      delay(12);
    }
  }

  applyBrightness(0);
  tft.sleep();

  i2cWriteByte(qmiAddr, QMI_REG_CTRL7, 0x00);
  i2cWriteByte(CST816S_ADDR, 0xFE, 0x00);

  gpio_hold_en((gpio_num_t)PIN_LCD_BL);
  gpio_deep_sleep_hold_en();

  lowBatLockout = true;
  esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);
  esp_sleep_enable_timer_wakeup((uint64_t)LOCKOUT_POLL_SEC * 1000000ULL);
  esp_deep_sleep_start();
}

void setChargingState(bool nowCharging, unsigned long nowMs) {
  if (nowCharging == isCharging) return;
  isCharging      = nowCharging;
  batVoltsSlow    = batVoltsFast;
  chargePeakVolts = batVoltsFast;
  trendRefVolts   = batVoltsFast;
  trendRefMs      = nowMs;
  lowBatSinceMs   = 0;

  if (isCharging) {
    noteUserActivity();
    if (!inDiagScreen && !inSplashScreen) showBanner("CHARGING", 1100);
  } else {
    inChargeDock = false;
    noteUserActivity();
  }
}

void updateBatteryAndCharge() {
  unsigned long now = millis();
  if (batInit && (now - lastBatPollMs < 250)) return;
  lastBatPollMs = now;

  float v = readBatteryVoltsRaw();

  if (!batInit) {
    batVoltsFast    = v;
    batVoltsSlow    = v;
    chargePeakVolts = v;
    trendRefVolts   = v;
    trendRefMs      = now;
    batInit         = true;
    isCharging      = (v >= CHARGE_HIGH_V);
    return;
  }

  float prevFast = batVoltsFast;
  batVoltsFast  += 0.35f * (v - batVoltsFast);

  if (now < batTransitionUntil) {
    if (!isCharging && (v - prevFast) >= CHARGE_HUGE_STEP_V) {
      batVoltsFast = v;
      setChargingState(true, now);
      return;
    }
    if (isCharging && (prevFast - v) >= CHARGE_HUGE_STEP_V) {
      batVoltsFast = v;
      setChargingState(false, now);
      return;
    }
    batVoltsSlow    = batVoltsFast;
    trendRefVolts   = batVoltsFast;
    trendRefMs      = now;
    chargePeakVolts = batVoltsFast;
    return;
  }

  batVoltsSlow += 0.03f * (v - batVoltsSlow);

  if (isCharging && batVoltsFast > chargePeakVolts) {
    chargePeakVolts = batVoltsFast;
  }

  if (!isCharging && (batVoltsFast - batVoltsSlow) >= CHARGE_JUMP_V) {
    setChargingState(true, now);
    return;
  }
  if (isCharging && (batVoltsSlow - batVoltsFast) >= UNPLUG_DROP_V) {
    setChargingState(false, now);
    return;
  }

  if (!isCharging && batVoltsFast >= CHARGE_HIGH_V) {
    setChargingState(true, now);
    return;
  }

  if (lastAppliedBright < BRIGHT_ACTIVE && !isCharging) {
    trendRefVolts = batVoltsFast;
    trendRefMs    = now;
  } else if (now - trendRefMs >= 30000UL) {
    if (!isCharging && (batVoltsFast - trendRefVolts) >= CHARGE_RISE_V) {
      setChargingState(true, now);
    } else if (isCharging && batVoltsFast < 4.15f &&
               (chargePeakVolts - batVoltsFast) >= DISCHARGE_DROP_V) {
      setChargingState(false, now);
    } else {
      trendRefVolts = batVoltsFast;
      trendRefMs    = now;
    }
  }

  if (!isCharging && batVoltsFast <= LOW_BAT_CUTOFF_ACTIVE_V) {
    if (lowBatSinceMs == 0) {
      lowBatSinceMs = now;
    } else if (now - lowBatSinceMs >= 3000UL) {
      enterLowBatteryLockout(true);
    }
  } else {
    lowBatSinceMs = 0;
  }
}

// ============================================================
// QMI8658 IMU INIT, TEMP, GRAVITY, SHAKE & UPRIGHT ANGLE
// ============================================================
bool initQMI8658() {
  uint8_t who = 0;
  if (i2cReadBytes(0x6B, QMI_REG_WHO_AM_I, &who, 1) && who == 0x05) {
    qmiAddr = 0x6B;
  } else if (i2cReadBytes(0x6A, QMI_REG_WHO_AM_I, &who, 1) && who == 0x05) {
    qmiAddr = 0x6A;
  } else {
    return false;
  }

  i2cWriteByte(qmiAddr, QMI_REG_CTRL1, 0x40);  // Auto-increment, little-endian
  i2cWriteByte(qmiAddr, QMI_REG_CTRL2, 0x15);  // Accel +/-4g, ~250 Hz
  i2cWriteByte(qmiAddr, QMI_REG_CTRL3, 0x55);  // Gyro +/-512 dps
  i2cWriteByte(qmiAddr, QMI_REG_CTRL7, 0x01);  // Enable Accel (Tilt controls all modes)
  delay(40);
  return true;
}

bool readAccelG(float &ax, float &ay, float &az) {
  uint8_t buf[6];
  if (!i2cReadBytes(qmiAddr, QMI_REG_AX_L, buf, 6)) return false;
  ax = readInt16LE(buf, 0) / ACC_LSB_PER_G;
  ay = readInt16LE(buf, 2) / ACC_LSB_PER_G;
  az = readInt16LE(buf, 4) / ACC_LSB_PER_G;
  return true;
}

bool readTempAndAccel(float &tempC, float &ax, float &ay, float &az) {
  uint8_t buf[8];
  if (!i2cReadBytes(qmiAddr, QMI_REG_TEMP_L, buf, 8)) return false;
  tempC = readInt16LE(buf, 0) / TEMP_LSB_PER_C;
  ax    = readInt16LE(buf, 2) / ACC_LSB_PER_G;
  ay    = readInt16LE(buf, 4) / ACC_LSB_PER_G;
  az    = readInt16LE(buf, 6) / ACC_LSB_PER_G;
  return true;
}

float latestTiltGx = 0.0f;
float latestTiltGy = 1.0f;

void updateIMU(float dt) {
  float rawTemp, ax, ay, az;
  if (!readTempAndAccel(rawTemp, ax, ay, az)) return;

  if (!tempInit) {
    boardTempC = rawTemp;
    tempInit   = true;
  } else {
    boardTempC += 0.03f * (rawTemp - boardTempC);
  }

  rawAxG = ax;
  rawAyG = ay;
  rawAzG = az;

  float totalG = sqrtf(ax * ax + ay * ay + az * az);
  liveGLoad    = totalG;
  if (totalG > diagPeakG) diagPeakG = totalG;
  float dynG = fabsf(totalG - 1.0f);

  if (!idleRefInit) {
    idleRefAx   = ax;
    idleRefAy   = ay;
    idleRefAz   = az;
    idleRefInit = true;
  } else {
    float rdx = ax - idleRefAx;
    float rdy = ay - idleRefAy;
    float rdz = az - idleRefAz;
    float tiltDelta = sqrtf(rdx * rdx + rdy * rdy + rdz * rdz);
    if (dynG > IDLE_MOTION_G || tiltDelta > IDLE_MOTION_G) {
      idleRefAx = ax;
      idleRefAy = ay;
      idleRefAz = az;
      noteUserActivity();
    }
  }

  if (dynG > SHAKE_DELTA_G) {
    shakeEnergy += (dynG - SHAKE_DELTA_G) * dt * 7.5f;
    if (shakeEnergy > 1.8f) shakeEnergy = 1.8f;
  } else {
    shakeEnergy -= dt * 1.45f;
    if (shakeEnergy < 0.0f) shakeEnergy = 0.0f;
  }

  float gx = -ax;
  float gy =  ay;

#if SWAP_XY_GRAVITY
  float tmp = gx;
  gx = gy;
  gy = tmp;
#endif

#if INVERT_GRAV_X
  gx = -gx;
#endif

#if INVERT_GRAV_Y
  gy = -gy;
#endif

  latestTiltGx = gx;
  latestTiltGy = gy;
  gx -= levelBiasX;
  gy -= levelBiasY;

  // In Maze, Tempest, Stir & Buddy, require steeper tilt (>0.55G) before rotating UI/swipe axes
  // so steering tilts don't swing your Up/Down mode-switch axis sideways.
  float tiltMinG = (appMode == MODE_MAZE || appMode == MODE_TEMPEST ||
                    appMode == MODE_STIR || appMode == MODE_BUDDY)
                   ? MAZE_TILT_LOCK_MIN_G : TILT_LOCK_MIN_G;

  if (!tiltInit) {
    tiltGx   = gx;
    tiltGy   = gy;
    tiltInit = true;
    if (sqrtf(tiltGx * tiltGx + tiltGy * tiltGy) > tiltMinG) {
      targetDieAngle = atan2f(-tiltGx, tiltGy) * RAD_TO_DEG;
      dieAngleDeg    = targetDieAngle;
    }
  } else if (dynG < 0.45f) {
    float tAlpha = fminf(1.0f, dt * 8.0f);
    tiltGx += tAlpha * (gx - tiltGx);
    tiltGy += tAlpha * (gy - tiltGy);
    if (sqrtf(tiltGx * tiltGx + tiltGy * tiltGy) > tiltMinG) {
      targetDieAngle = atan2f(-tiltGx, tiltGy) * RAD_TO_DEG;
    }
  }

  float angleErr = wrap180(targetDieAngle - dieAngleDeg);
  dieAngleDeg = wrap180(dieAngleDeg + angleErr * fminf(1.0f, dt * 7.5f));

  float mag2D = sqrtf(gx * gx + gy * gy);
  if (mag2D > MAX_ACCEL_G) {
    float s = MAX_ACCEL_G / mag2D;
    gx *= s;
    gy *= s;
  }

  gravX += 0.45f * (gx * GRAV_SCALE - gravX);
  gravY += 0.45f * (gy * GRAV_SCALE - gravY);
}
// ============================================================
// CONCENTRIC POLAR TILT MAZE: GENERATOR, KILL ZONES & PHYSICS
// ============================================================
void startNewMaze(bool showDiffBanner) {
  const MazeConfig &cfg = MAZE_CONFIGS[mazeDiff];
  mazeRings    = cfg.rings;
  mazeSecs     = cfg.secs;
  mazeTrackW   = (MAZE_R_OUTER - MAZE_R_GOAL) / (float)mazeRings;
  mazeBallR    = cfg.ballR;
  mazeWallHalf = cfg.wallHalf;
  mazeTrapR    = cfg.trapR;

  bool visited[MAZE_MAX_RINGS][MAZE_MAX_SECS];
  for (int r = 0; r < mazeRings; r++) {
    for (int s = 0; s < mazeSecs; s++) {
      mazeWallIn[r][s]  = true;
      mazeWallCCW[r][s] = true;
      visited[r][s]     = false;
    }
  }

  // Open exactly one inner doorway from Ring 0 into the center goal well
  uint8_t goalSec = (uint8_t)(esp_random() % mazeSecs);
  mazeWallIn[0][goalSec] = false;

  // Iterative randomized DFS backtracker carves a guaranteed solvable labyrinth
  uint8_t stackR[MAZE_MAX_RINGS * MAZE_MAX_SECS];
  uint8_t stackS[MAZE_MAX_RINGS * MAZE_MAX_SECS];
  int sp = 0;

  visited[0][goalSec] = true;
  stackR[sp] = 0;
  stackS[sp] = goalSec;
  sp++;

  while (sp > 0) {
    uint8_t cr = stackR[sp - 1];
    uint8_t cs = stackS[sp - 1];

    uint8_t dirs[4] = { 0, 1, 2, 3 };
    for (int i = 3; i > 0; i--) {
      int j = (int)(esp_random() % (i + 1));
      uint8_t tmp = dirs[i];
      dirs[i]     = dirs[j];
      dirs[j]     = tmp;
    }

    bool carved = false;
    for (int k = 0; k < 4; k++) {
      int nr = (int)cr;
      int ns = (int)cs;
      uint8_t d = dirs[k];

      if (d == 0)      nr = (int)cr - 1;
      else if (d == 1) nr = (int)cr + 1;
      else if (d == 2) ns = ((int)cs + mazeSecs - 1) % mazeSecs;
      else             ns = ((int)cs + 1) % mazeSecs;

      if (nr < 0 || nr >= mazeRings) continue;
      if (visited[nr][ns]) continue;

      if (d == 0)      mazeWallIn[cr][cs] = false;
      else if (d == 1) mazeWallIn[nr][ns] = false;
      else if (d == 2) mazeWallCCW[cr][cs] = false;
      else             mazeWallCCW[cr][ns] = false;

      visited[nr][ns] = true;
      stackR[sp] = (uint8_t)nr;
      stackS[sp] = (uint8_t)ns;
      sp++;
      carved = true;
      break;
    }

    if (!carved) sp--;
  }

  // BFS from (0, goalSec) to find farthest outer-ring spawn & trace solution path
  int16_t dist[MAZE_MAX_RINGS][MAZE_MAX_SECS];
  int8_t  parentR[MAZE_MAX_RINGS][MAZE_MAX_SECS];
  int8_t  parentS[MAZE_MAX_RINGS][MAZE_MAX_SECS];
  bool    onPath[MAZE_MAX_RINGS][MAZE_MAX_SECS];

  for (int r = 0; r < mazeRings; r++) {
    for (int s = 0; s < mazeSecs; s++) {
      dist[r][s]    = -1;
      parentR[r][s] = -1;
      parentS[r][s] = -1;
      onPath[r][s]  = false;
    }
  }

  uint8_t qR[MAZE_MAX_RINGS * MAZE_MAX_SECS];
  uint8_t qS[MAZE_MAX_RINGS * MAZE_MAX_SECS];
  int qHead = 0, qTail = 0;

  dist[0][goalSec] = 0;
  qR[qTail] = 0;
  qS[qTail] = goalSec;
  qTail++;

  while (qHead < qTail) {
    uint8_t cr = qR[qHead];
    uint8_t cs = qS[qHead];
    qHead++;
    int16_t nd = dist[cr][cs] + 1;

    if (cr > 0 && !mazeWallIn[cr][cs] && dist[cr - 1][cs] < 0) {
      dist[cr - 1][cs]    = nd;
      parentR[cr - 1][cs] = (int8_t)cr;
      parentS[cr - 1][cs] = (int8_t)cs;
      qR[qTail] = cr - 1; qS[qTail] = cs; qTail++;
    }
    if (cr + 1 < mazeRings && !mazeWallIn[cr + 1][cs] && dist[cr + 1][cs] < 0) {
      dist[cr + 1][cs]    = nd;
      parentR[cr + 1][cs] = (int8_t)cr;
      parentS[cr + 1][cs] = (int8_t)cs;
      qR[qTail] = cr + 1; qS[qTail] = cs; qTail++;
    }
    uint8_t ccwS = (uint8_t)((cs + mazeSecs - 1) % mazeSecs);
    if (!mazeWallCCW[cr][cs] && dist[cr][ccwS] < 0) {
      dist[cr][ccwS]    = nd;
      parentR[cr][ccwS] = (int8_t)cr;
      parentS[cr][ccwS] = (int8_t)cs;
      qR[qTail] = cr; qS[qTail] = ccwS; qTail++;
    }
    uint8_t cwS = (uint8_t)((cs + 1) % mazeSecs);
    if (!mazeWallCCW[cr][cwS] && dist[cr][cwS] < 0) {
      dist[cr][cwS]    = nd;
      parentR[cr][cwS] = (int8_t)cr;
      parentS[cr][cwS] = (int8_t)cs;
      qR[qTail] = cr; qS[qTail] = cwS; qTail++;
    }
  }

  uint8_t startSec = 0;
  int16_t bestDist = -1;
  uint8_t outerR   = mazeRings - 1;
  for (uint8_t s = 0; s < mazeSecs; s++) {
    if (dist[outerR][s] > bestDist) {
      bestDist = dist[outerR][s];
      startSec = s;
    }
  }

  // Trace exact solution path so kill zones NEVER block solvability
  int tr = (int)outerR;
  int ts = (int)startSec;
  int guard = 0;
  while (tr >= 0 && ts >= 0 && guard++ < MAZE_MAX_RINGS * MAZE_MAX_SECS) {
    onPath[tr][ts] = true;
    if (tr == 0 && ts == (int)goalSec) break;
    int pr = parentR[tr][ts];
    int ps = parentS[tr][ts];
    tr = pr;
    ts = ps;
  }

  // Place Kill Zones in off-path cells, prioritizing open-doorway ambush forks
  uint8_t t1R[MAZE_MAX_RINGS * MAZE_MAX_SECS], t1S[MAZE_MAX_RINGS * MAZE_MAX_SECS];
  uint8_t t2R[MAZE_MAX_RINGS * MAZE_MAX_SECS], t2S[MAZE_MAX_RINGS * MAZE_MAX_SECS];
  int t1Count = 0, t2Count = 0;

  for (uint8_t r = 0; r < mazeRings; r++) {
    for (uint8_t s = 0; s < mazeSecs; s++) {
      if (onPath[r][s]) continue;

      bool adjPath  = false;
      bool adjStart = false;
      uint8_t ccwS  = (uint8_t)((s + mazeSecs - 1) % mazeSecs);
      uint8_t cwS   = (uint8_t)((s + 1) % mazeSecs);

      auto checkNbr = [&](uint8_t nr, uint8_t ns) {
        if (nr == outerR && ns == startSec) adjStart = true;
        if (onPath[nr][ns]) adjPath = true;
      };

      if (r > 0 && !mazeWallIn[r][s])               checkNbr(r - 1, s);
      if (r + 1 < mazeRings && !mazeWallIn[r+1][s]) checkNbr(r + 1, s);
      if (!mazeWallCCW[r][s])                       checkNbr(r, ccwS);
      if (!mazeWallCCW[r][cwS])                     checkNbr(r, cwS);

      if (adjStart) continue;
      if (adjPath) {
        t1R[t1Count] = r; t1S[t1Count] = s; t1Count++;
      } else {
        t2R[t2Count] = r; t2S[t2Count] = s; t2Count++;
      }
    }
  }

  auto shufflePairs = [](uint8_t *arrR, uint8_t *arrS, int n) {
    for (int i = n - 1; i > 0; i--) {
      int j = (int)(esp_random() % (i + 1));
      uint8_t tmpR = arrR[i]; arrR[i] = arrR[j]; arrR[j] = tmpR;
      uint8_t tmpS = arrS[i]; arrS[i] = arrS[j]; arrS[j] = tmpS;
    }
  };
  shufflePairs(t1R, t1S, t1Count);
  shufflePairs(t2R, t2S, t2Count);

  float dTheta = TWO_PI / (float)mazeSecs;
  mazeTrapCount = 0;
  uint8_t wantTraps = min((uint8_t)MAZE_MAX_TRAPS, cfg.traps);

  for (int i = 0; i < t1Count && mazeTrapCount < wantTraps; i++) {
    float rMid = MAZE_R_GOAL + ((float)t1R[i] + 0.5f) * mazeTrackW;
    float aMid = ((float)t1S[i] + 0.5f) * dTheta;
    mazeTrapX[mazeTrapCount] = BOUND_CX + cosf(aMid) * rMid;
    mazeTrapY[mazeTrapCount] = BOUND_CY + sinf(aMid) * rMid;
    mazeTrapCount++;
  }
  for (int i = 0; i < t2Count && mazeTrapCount < wantTraps; i++) {
    float rMid = MAZE_R_GOAL + ((float)t2R[i] + 0.5f) * mazeTrackW;
    float aMid = ((float)t2S[i] + 0.5f) * dTheta;
    mazeTrapX[mazeTrapCount] = BOUND_CX + cosf(aMid) * rMid;
    mazeTrapY[mazeTrapCount] = BOUND_CY + sinf(aMid) * rMid;
    mazeTrapCount++;
  }

  float midR = MAZE_R_GOAL + ((float)outerR + 0.5f) * mazeTrackW;
  float midA = ((float)startSec + 0.5f) * dTheta;

  mazeBallX     = BOUND_CX + cosf(midA) * midR;
  mazeBallY     = BOUND_CY + sinf(midA) * midR;
  mazeStartX    = mazeBallX;
  mazeStartY    = mazeBallY;
  mazeBallVx    = 0.0f;
  mazeBallVy    = 0.0f;
  mazeWon       = false;
  mazeDying     = false;
  mazeKillTrap  = -1;
  mazeGenerated = true;
  mazeStartMs   = millis();
  mazeBeaconMs  = mazeStartMs;
  mazeShakeGuardUntil = mazeStartMs + 750UL;
  resetMazeTrail();

  if (showDiffBanner) {
    showBanner(cfg.banner, 1200, MAZE_DIFF_COUNT, mazeDiff);
  }
}

void resolveMazePointCollision(float qx, float qy, float effR) {
  float ex   = mazeBallX - qx;
  float ey   = mazeBallY - qy;
  float dSq  = ex * ex + ey * ey;
  if (dSq < effR * effR && dSq > 1e-6f) {
    float d  = sqrtf(dSq);
    float nx = ex / d;
    float ny = ey / d;
    mazeBallX = qx + nx * effR;
    mazeBallY = qy + ny * effR;

    float vn = mazeBallVx * nx + mazeBallVy * ny;
    if (vn < 0.0f) {
      mazeBallVx -= (1.0f + MAZE_BOUNCE) * vn * nx;
      mazeBallVy -= (1.0f + MAZE_BOUNCE) * vn * ny;
    }
  }
}

void stepMazePhysics(float frameDt) {
  unsigned long now = millis();

  if (shakeEnergy >= SHAKE_TRIGGER && now >= mazeShakeGuardUntil) {
    startNewMaze(false);
    showBanner("NEW MAZE", 950, MAZE_DIFF_COUNT, mazeDiff);
    return;
  }

  if (mazeDying) {
    noteUserActivity();
    if (mazeKillTrap >= 0 && mazeKillTrap < (int8_t)mazeTrapCount) {
      mazeBallX += (mazeTrapX[mazeKillTrap] - mazeBallX) * fminf(1.0f, frameDt * 16.0f);
      mazeBallY += (mazeTrapY[mazeKillTrap] - mazeBallY) * fminf(1.0f, frameDt * 16.0f);
    }

    for (int i = 0; i < MAZE_TRAP_SPARKS; i++) {
      vx[i] *= 0.93f;
      vy[i] *= 0.93f;
      px[i] += vx[i] * frameDt;
      py[i] += vy[i] * frameDt;
    }

    if (now - mazeDieMs >= 750UL) {
      mazeBallX    = mazeStartX;
      mazeBallY    = mazeStartY;
      mazeBallVx   = 0.0f;
      mazeBallVy   = 0.0f;
      mazeDying    = false;
      mazeKillTrap = -1;
      mazeBeaconMs = now;
      resetMazeTrail();
    }
    return;
  }

  if (mazeWon) {
    noteUserActivity();
    mazeBallX += (BOUND_CX - mazeBallX) * fminf(1.0f, frameDt * 12.0f);
    mazeBallY += (BOUND_CY - mazeBallY) * fminf(1.0f, frameDt * 12.0f);

    for (int i = 0; i < MAZE_WIN_SPARKS; i++) {
      vx[i] *= 0.965f;
      vy[i] *= 0.965f;
      px[i] += vx[i] * frameDt;
      py[i] += vy[i] * frameDt;
    }

    if (now - mazeWinMs >= 2200UL) {
      startNewMaze(false);
    }
    return;
  }

  float subDt    = frameDt / (float)MAZE_SUBSTEPS;
  float effR     = mazeBallR + mazeWallHalf;
  float maxOutR  = MAZE_R_OUTER - effR;
  float maxSpdSq = MAZE_MAX_SPEED * MAZE_MAX_SPEED;
  float dTheta   = TWO_PI / (float)mazeSecs;
  float lipR     = mazeTrapR + mazeBallR * 0.75f;
  float lipRSq   = lipR * lipR;
  float killR    = mazeTrapR * 0.88f + 1.2f;
  float killRSq  = killR * killR;

  float cosA[MAZE_MAX_SECS + 1];
  float sinA[MAZE_MAX_SECS + 1];
  for (int s = 0; s <= mazeSecs; s++) {
    float a = (float)s * dTheta;
    cosA[s] = cosf(a);
    sinA[s] = sinf(a);
  }

  for (int step = 0; step < MAZE_SUBSTEPS; step++) {
    mazeBallVx = (mazeBallVx + gravX * MAZE_GRAV_MULT * subDt) * MAZE_DAMPING;
    mazeBallVy = (mazeBallVy + gravY * MAZE_GRAV_MULT * subDt) * MAZE_DAMPING;

    for (uint8_t t = 0; t < mazeTrapCount; t++) {
      float tdx = mazeTrapX[t] - mazeBallX;
      float tdy = mazeTrapY[t] - mazeBallY;
      float dSq = tdx * tdx + tdy * tdy;
      if (dSq < lipRSq && dSq > 0.04f) {
        float d    = sqrtf(dSq);
        float pull = 260.0f * (1.0f - d / lipR);
        mazeBallVx += (tdx / d) * pull * subDt;
        mazeBallVy += (tdy / d) * pull * subDt;
      }
    }

    float spdSq = mazeBallVx * mazeBallVx + mazeBallVy * mazeBallVy;
    if (spdSq > maxSpdSq) {
      float sc = MAZE_MAX_SPEED / sqrtf(spdSq);
      mazeBallVx *= sc;
      mazeBallVy *= sc;
    }

    mazeBallX += mazeBallVx * subDt;
    mazeBallY += mazeBallVy * subDt;

    // 1. Concentric circular arc walls
    for (int r = 0; r < mazeRings; r++) {
      float rArc = MAZE_R_GOAL + (float)r * mazeTrackW;
      float relX = mazeBallX - BOUND_CX;
      float relY = mazeBallY - BOUND_CY;
      float br   = sqrtf(relX * relX + relY * relY);
      if (fabsf(br - rArc) >= effR) continue;

      float ba = atan2f(relY, relX);
      if (ba < 0.0f) ba += TWO_PI;

      for (int s = 0; s < mazeSecs; s++) {
        if (!mazeWallIn[r][s]) continue;

        float a0 = (float)s * dTheta;
        float a1 = (float)(s + 1) * dTheta;
        float qx, qy;

        if (ba >= a0 && ba <= a1 && br > 0.001f) {
          float invBr = 1.0f / br;
          qx = BOUND_CX + rArc * relX * invBr;
          qy = BOUND_CY + rArc * relY * invBr;
        } else {
          float p0x = BOUND_CX + rArc * cosA[s];
          float p0y = BOUND_CY + rArc * sinA[s];
          float p1x = BOUND_CX + rArc * cosA[s + 1];
          float p1y = BOUND_CY + rArc * sinA[s + 1];
          float d0  = (mazeBallX - p0x) * (mazeBallX - p0x) + (mazeBallY - p0y) * (mazeBallY - p0y);
          float d1  = (mazeBallX - p1x) * (mazeBallX - p1x) + (mazeBallY - p1y) * (mazeBallY - p1y);
          if (d0 <= d1) { qx = p0x; qy = p0y; }
          else          { qx = p1x; qy = p1y; }
        }
        resolveMazePointCollision(qx, qy, effR);
      }
    }

    // 2. Radial spoke walls
    for (int r = 0; r < mazeRings; r++) {
      float r0 = MAZE_R_GOAL + (float)r * mazeTrackW;
      float r1 = r0 + mazeTrackW;

      for (int s = 0; s < mazeSecs; s++) {
        if (!mazeWallCCW[r][s]) continue;

        float ux   = cosA[s];
        float uy   = sinA[s];
        float relX = mazeBallX - BOUND_CX;
        float relY = mazeBallY - BOUND_CY;
        float proj = relX * ux + relY * uy;
        if (proj < r0) proj = r0;
        else if (proj > r1) proj = r1;

        float qx = BOUND_CX + proj * ux;
        float qy = BOUND_CY + proj * uy;
        resolveMazePointCollision(qx, qy, effR);
      }
    }

    // 3. Outer circular boundary wall
    float dx  = mazeBallX - BOUND_CX;
    float dy  = mazeBallY - BOUND_CY;
    float dSq = dx * dx + dy * dy;
    if (dSq > maxOutR * maxOutR) {
      float invD = 1.0f / sqrtf(dSq);
      float nx   = dx * invD;
      float ny   = dy * invD;
      mazeBallX  = BOUND_CX + nx * maxOutR;
      mazeBallY  = BOUND_CY + ny * maxOutR;

      float vn = mazeBallVx * nx + mazeBallVy * ny;
      if (vn > 0.0f) {
        mazeBallVx -= (1.0f + MAZE_BOUNCE) * vn * nx;
        mazeBallVy -= (1.0f + MAZE_BOUNCE) * vn * ny;
      }
    }

    // 4. Kill Zone capture check
    for (uint8_t t = 0; t < mazeTrapCount; t++) {
      float tdx = mazeBallX - mazeTrapX[t];
      float tdy = mazeBallY - mazeTrapY[t];
      if (tdx * tdx + tdy * tdy <= killRSq) {
        mazeDying    = true;
        mazeKillTrap = (int8_t)t;
        mazeDieMs    = now;
        showBanner("TRAPPED!", 850);

        for (int i = 0; i < MAZE_TRAP_SPARKS; i++) {
          float ang = ((float)i / (float)MAZE_TRAP_SPARKS) * TWO_PI + ((float)random(-12, 13) * 0.01f);
          float spd = (float)random(45, 165);
          px[i]     = mazeTrapX[t];
          py[i]     = mazeTrapY[t];
          vx[i]     = cosf(ang) * spd;
          vy[i]     = sinf(ang) * spd;
        }
        return;
      }
    }
  }

  recordMazeTrail();

  // Check goal arrival (center well)
  float gdx = mazeBallX - BOUND_CX;
  float gdy = mazeBallY - BOUND_CY;
  if (gdx * gdx + gdy * gdy <= (MAZE_R_GOAL - 3.5f) * (MAZE_R_GOAL - 3.5f)) {
    mazeWon   = true;
    mazeWinMs = now;
    mazesSolved++;
    saveRollDataToNVS();

    float clearSec = (float)(now - mazeStartMs) * 0.001f;
    char winBuf[22];
    snprintf(winBuf, sizeof(winBuf), "CLEAR %.1fs!", clearSec);
    showBanner(winBuf, 2100);

    for (int i = 0; i < MAZE_WIN_SPARKS; i++) {
      float ang = ((float)i / (float)MAZE_WIN_SPARKS) * TWO_PI + ((float)random(-10, 11) * 0.01f);
      float spd = (float)random(65, 225);
      px[i]     = BOUND_CX;
      py[i]     = BOUND_CY;
      vx[i]     = cosf(ang) * spd;
      vy[i]     = sinf(ang) * spd;
      pShade[i] = (uint8_t)random(0, 8);
    }
  }
}

void drawThickLineCanvas(float x0, float y0, float x1, float y1, float hw, uint16_t col) {
  float dx  = x1 - x0;
  float dy  = y1 - y0;
  float len = sqrtf(dx * dx + dy * dy);
  if (len < 0.001f) return;
  float nx = -dy * (hw / len);
  float ny =  dx * (hw / len);

  int ax = (int)lroundf(x0 + nx), ay = (int)lroundf(y0 + ny);
  int bx = (int)lroundf(x0 - nx), by = (int)lroundf(y0 - ny);
  int cx = (int)lroundf(x1 - nx), cy = (int)lroundf(y1 - ny);
  int dxp = (int)lroundf(x1 + nx), dyp = (int)lroundf(y1 + ny);

  canvas.fillTriangle(ax, ay, bx, by, cx, cy, col);
  canvas.fillTriangle(ax, ay, cx, cy, dxp, dyp, col);
}

void getMazePalette(uint16_t &bgCol, uint16_t &wallCol,
                    uint16_t &ballCol, uint16_t &goalCol) {
  if (currentTheme == THEME_SYNTH) {
    bgCol   = canvas.color565(12, 4, 22);
    wallCol = canvas.color565(255, 45, 165);
    ballCol = canvas.color565(45, 235, 255);
    goalCol = canvas.color565(255, 210, 45);
  } else if (currentTheme == THEME_CLASSIC) {
    bgCol   = canvas.color565(4, 10, 24);
    wallCol = canvas.color565(65, 185, 255);
    ballCol = canvas.color565(220, 245, 255);
    goalCol = COL_GLOW_YES;
  } else if (currentTheme == THEME_SAND) {
    bgCol   = canvas.color565(18, 12, 6);
    wallCol = canvas.color565(230, 178, 96);
    ballCol = canvas.color565(45, 235, 195);
    goalCol = canvas.color565(255, 215, 65);
  } else if (currentTheme == THEME_SPARKS) {
    bgCol   = canvas.color565(14, 5, 4);
    wallCol = canvas.color565(255, 145, 30);
    ballCol = canvas.color565(255, 242, 130);
    goalCol = canvas.color565(55, 235, 255);
  } else {
    bgCol   = COL_BG;
    wallCol = canvas.color565(45, 225, 255);
    ballCol = canvas.color565(255, 55, 145);
    goalCol = COL_GLOW_YES;
  }
}

void drawMazeFrame() {
  uint16_t bgCol, wallCol, ballCol, goalCol;
  getMazePalette(bgCol, wallCol, ballCol, goalCol);

  canvas.fillSprite(bgCol);

  unsigned long nowMs = millis();
  float breath    = 0.5f + 0.5f * sinf((float)nowMs * 0.0055f);
  float trapPulse = 0.5f + 0.5f * sinf((float)nowMs * 0.0095f);

  uint16_t trackGuide = lerpColor565(bgCol, wallCol, 0.10f);
  for (int r = 0; r < mazeRings; r++) {
    int midR = (int)lroundf(MAZE_R_GOAL + ((float)r + 0.5f) * mazeTrackW);
    canvas.drawCircle(120, 120, midR, trackGuide);
  }

  // Pulsing center goal portal
  uint16_t wellFill = lerpColor565(bgCol, goalCol, mazeWon ? 0.55f : (0.14f + 0.14f * breath));
  canvas.fillCircle(120, 120, (int)lroundf(MAZE_R_GOAL - 2.0f), wellFill);
  canvas.drawCircle(120, 120, (int)lroundf(MAZE_R_GOAL - 5.0f),
                    lerpColor565(bgCol, goalCol, 0.45f + 0.45f * breath));
  canvas.drawCircle(120, 120, 6 + (int)lroundf(breath * 3.0f), goalCol);
  canvas.fillCircle(120, 120, 2, TFT_WHITE);

  // Pulsing crimson Kill Zones
  int tr = (int)lroundf(mazeTrapR);
  uint16_t trapRim  = lerpColor565(COL_TRAP_RED, COL_GLOW_NO, 0.35f + 0.50f * trapPulse);
  uint16_t trapGlow = lerpColor565(bgCol, COL_TRAP_RED, 0.28f + 0.45f * trapPulse);

  for (uint8_t t = 0; t < mazeTrapCount; t++) {
    int tx = (int)lroundf(mazeTrapX[t]);
    int ty = (int)lroundf(mazeTrapY[t]);
    canvas.drawCircle(tx, ty, tr + 2, trapGlow);
    canvas.fillCircle(tx, ty, tr,     COL_TRAP_CORE);
    canvas.drawCircle(tx, ty, tr,     trapRim);
    int xOff = max(1, tr - 2);
    uint16_t xCol = lerpColor565(COL_TRAP_CORE, COL_TRAP_RED, 0.45f + 0.35f * trapPulse);
    canvas.drawLine(tx - xOff, ty - xOff, tx + xOff, ty + xOff, xCol);
    canvas.drawLine(tx - xOff, ty + xOff, tx + xOff, ty - xOff, xCol);
  }

  unsigned long beaconAge = nowMs - mazeBeaconMs;
  if (!mazeWon && !mazeDying && beaconAge < 1400UL) {
    float fade = 1.0f - (float)beaconAge / 1400.0f;
    int   sr   = (int)lroundf(mazeBallR + 3.0f + (1.0f - fade) * 7.0f);
    canvas.drawCircle((int)lroundf(mazeStartX), (int)lroundf(mazeStartY),
                      sr, lerpColor565(bgCol, ballCol, fade * 0.85f));
  }

  int rOut = (int)lroundf(MAZE_R_OUTER);
  canvas.drawCircle(120, 120, rOut + 1, lerpColor565(bgCol, wallCol, 0.45f));
  canvas.drawCircle(120, 120, rOut,     wallCol);
  canvas.drawCircle(120, 120, rOut - 1, wallCol);

  float dDeg   = 360.0f / (float)mazeSecs;
  float dTheta = TWO_PI / (float)mazeSecs;
  int   capR   = max(1, (int)lroundf(mazeWallHalf));

  for (int r = 0; r < mazeRings; r++) {
    float rArc = MAZE_R_GOAL + (float)r * mazeTrackW;
    int   ri   = (int)lroundf(rArc);

    for (int s = 0; s < mazeSecs; s++) {
      if (mazeWallIn[r][s]) {
        float deg0 = (float)s * dDeg;
        float deg1 = (float)(s + 1) * dDeg;
        canvas.fillArc(120, 120, ri + capR, ri - capR, deg0, deg1, wallCol);

        float a0 = (float)s * dTheta;
        float a1 = (float)(s + 1) * dTheta;
        canvas.fillCircle(120 + (int)lroundf(cosf(a0) * rArc),
                          120 + (int)lroundf(sinf(a0) * rArc), capR, wallCol);
        canvas.fillCircle(120 + (int)lroundf(cosf(a1) * rArc),
                          120 + (int)lroundf(sinf(a1) * rArc), capR, wallCol);
      }

      if (mazeWallCCW[r][s]) {
        float a  = (float)s * dTheta;
        float r1 = rArc + mazeTrackW;
        float x0 = BOUND_CX + cosf(a) * rArc;
        float y0 = BOUND_CY + sinf(a) * rArc;
        float x1 = BOUND_CX + cosf(a) * r1;
        float y1 = BOUND_CY + sinf(a) * r1;
        drawThickLineCanvas(x0, y0, x1, y1, mazeWallHalf, wallCol);
        canvas.fillCircle((int)lroundf(x0), (int)lroundf(y0), capR, wallCol);
        canvas.fillCircle((int)lroundf(x1), (int)lroundf(y1), capR, wallCol);
      }
    }
  }

  if (!mazeWon && !mazeDying) {
    for (int s = 0; s < MAZE_TRAIL_LEN - 1; s++) {
      uint8_t idxA = (uint8_t)((mazeTrailHead + 1 + s) % MAZE_TRAIL_LEN);
      uint8_t idxB = (uint8_t)((mazeTrailHead + 2 + s) % MAZE_TRAIL_LEN);
      int xA = mazeTrailX[idxA], yA = mazeTrailY[idxA];
      int xB = mazeTrailX[idxB], yB = mazeTrailY[idxB];
      if (xA != xB || yA != yB) {
        float t = (float)(s + 1) / (float)(MAZE_TRAIL_LEN - 1);
        canvas.drawLine(xA, yA, xB, yB, lerpColor565(bgCol, ballCol, t * 0.70f));
      }
    }
  }

  if (mazeDying) {
    float fade = 1.0f - fminf(1.0f, (float)(nowMs - mazeDieMs) / 700.0f);
    uint16_t sc = lerpColor565(bgCol, COL_TRAP_RED, fade);
    for (int i = 0; i < MAZE_TRAP_SPARKS; i++) {
      canvas.fillCircle((int)lroundf(px[i]), (int)lroundf(py[i]), 2, sc);
    }
  } else if (mazeWon) {
    float fade = 1.0f - fminf(1.0f, (float)(nowMs - mazeWinMs) / 2000.0f);
    const uint16_t *pal = COL_PALETTE[currentTheme];
    for (int i = 0; i < MAZE_WIN_SPARKS; i++) {
      uint16_t sc = lerpColor565(bgCol, pal[pShade[i]], fade);
      canvas.fillCircle((int)lroundf(px[i]), (int)lroundf(py[i]), 2, sc);
    }
  }

  int bx = (int)lroundf(mazeBallX);
  int by = (int)lroundf(mazeBallY);
  if (mazeDying) {
    float shrink = 1.0f - fminf(1.0f, (float)(nowMs - mazeDieMs) / 480.0f);
    int   br     = (int)lroundf(mazeBallR * shrink);
    if (br > 0) {
      canvas.fillCircle(bx, by, br, lerpColor565(COL_TRAP_RED, ballCol, shrink));
    }
  } else {
    int br = (int)lroundf(mazeBallR);
    canvas.fillCircle(bx, by, br, ballCol);
    canvas.drawCircle(bx, by, br, lerpColor565(ballCol, TFT_WHITE, 0.35f));
    canvas.fillCircle(bx - max(1, br / 3), by - max(1, br / 3), max(1, br / 3), TFT_WHITE);
  }

  if (touchActive && secondTapHold && !diagTriggered) {
    unsigned long held = nowMs - tapStartMs;
    if (held >= 320) {
      float prog = (float)(held - 320) / (float)(DIAG_HOLD_MS - 320);
      if (prog > 1.0f) prog = 1.0f;
      canvas.fillArc((int)lroundf(touchX), (int)lroundf(touchY),
                     22, 19, 0.0f, 360.0f * prog, COL_GLOW_MAYBE);
    }
  }

  // Charge/low-battery badges intentionally omitted in Maze Mode to keep paths clear
  if (nowMs < bannerUntil) {
    uint16_t bCol = mazeDying ? COL_TRAP_RED : (mazeWon ? goalCol : wallCol);
    drawBannerRotated(bCol);
  }

  canvas.pushSprite(0, 0);
}
// ============================================================
// TEMPEST VECTOR ARCADE MODE (12-LANE TUBE + TILT CONTROLS)
// ============================================================
constexpr uint8_t T_PHASE_PLAY     = 0;
constexpr uint8_t T_PHASE_WARP     = 1;
constexpr uint8_t T_PHASE_DYING    = 2;
constexpr uint8_t T_PHASE_GAMEOVER = 3;

constexpr uint8_t T_EN_FLIPPER  = 0;
constexpr uint8_t T_EN_TANKER   = 1;
constexpr uint8_t T_EN_SPIKER   = 2;
constexpr uint8_t T_EN_FUSEBALL = 3;

struct TempestDiffCfg {
  float       speedMult;
  float       spawnRate;
  uint8_t     startLives;
  const char *banner;
  const char *shortName;
};

const TempestDiffCfg T_DIFF_CFGS[3] = {
  { 0.78f, 0.80f, 4, "TEMPEST: CADET",  "CADET"  },
  { 1.00f, 1.00f, 3, "TEMPEST: ARCADE", "ARCADE" },
  { 1.28f, 1.25f, 3, "TEMPEST: INSANE", "INSANE" }
};

struct TEnemy {
  bool    active;
  uint8_t type;
  uint8_t lane;
  int8_t  flipFrom;
  float   flipProg;
  float   z;
  float   speed;
  float   actionTimer;
  float   targetZ;
  bool    retreating;
};

struct TBolt {
  bool    active;
  uint8_t lane;
  float   z;
};

struct TEShot {
  bool    active;
  uint8_t lane;
  float   z;
};

struct TSpark {
  float    x, y, vx, vy, life;
  uint16_t col;
};

bool          tInitialized     = false;
uint8_t       tPhase           = T_PHASE_PLAY;
uint8_t       tWave            = 1;
uint8_t       tLives           = 3;
uint8_t       tZapCharges      = 2;  // 2 = full-web zap ready, 1 = single-target zap
uint32_t      tScore           = 0;
bool          tNewHigh         = false;
float         tPlayerPos       = 0.5f;
float         tFireCooldown    = 0.0f;
float         tSpawnTimer      = 0.6f;
int           tEnemiesToSpawn  = 10;
unsigned long tPhaseStartMs    = 0;
unsigned long tZapFlashUntil   = 0;
unsigned long tShakeGuardUntil = 0;

float tRimX[T_LANES], tRimY[T_LANES];
float tPitX[T_LANES], tPitY[T_LANES];
float tSpikeZ[T_LANES];

TEnemy tEnemies[T_MAX_ENEMIES];
TBolt  tBolts[T_MAX_BOLTS];
TEShot tEShots[T_MAX_ESHOTS];
TSpark tSparks[T_MAX_SPARKS];

const char *tempestDiffName() {
  return T_DIFF_CFGS[tempestDiff % 3].shortName;
}

void tempestPostTransition() {
  tShakeGuardUntil = millis() + 800UL;
}

void buildTempestWeb(uint8_t shapeIdx) {
  shapeIdx %= T_SHAPES;
  for (int i = 0; i < T_LANES; i++) {
    float a     = ((float)i * TWO_PI / (float)T_LANES) - HALF_PI;
    float rMult = 1.0f;

    if (shapeIdx == 1) {
      // Rounded square (3 lanes per flat edge)
      float m = fmaxf(fabsf(cosf(a + 0.785398f)), fabsf(sinf(a + 0.785398f)));
      rMult = 0.76f / fmaxf(0.71f, m);
    } else if (shapeIdx == 2) {
      // Classic 6-point Tempest star
      rMult = (i & 1) ? 0.72f : 1.03f;
    } else if (shapeIdx == 3) {
      // 4-lobe arcade cross / clover
      rMult = 0.85f + 0.17f * cosf(4.0f * a);
    } else if (shapeIdx == 4) {
      // Rounded delta triangle
      rMult = 0.86f + 0.16f * cosf(3.0f * a);
    }

    float rOut = T_RIM_R * rMult;
    float rIn  = T_PIT_R * (0.78f + 0.22f * rMult);
    tRimX[i]   = BOUND_CX + cosf(a) * rOut;
    tRimY[i]   = BOUND_CY + sinf(a) * rOut;
    tPitX[i]   = BOUND_CX + cosf(a) * rIn;
    tPitY[i]   = BOUND_CY + sinf(a) * rIn;
  }
}

void projectTempestLane(int lane, float z, float &cx, float &cy, float &hw) {
  int l0 = ((lane % T_LANES) + T_LANES) % T_LANES;
  int l1 = (l0 + 1) % T_LANES;
  if (z < 0.0f) z = 0.0f;
  if (z > 1.15f) z = 1.15f;

  // Quadratic perspective foreshortening down the tunnel
  float p  = z * z * 0.82f + z * 0.18f;
  float x0 = tPitX[l0] + (tRimX[l0] - tPitX[l0]) * p;
  float y0 = tPitY[l0] + (tRimY[l0] - tPitY[l0]) * p;
  float x1 = tPitX[l1] + (tRimX[l1] - tPitX[l1]) * p;
  float y1 = tPitY[l1] + (tRimY[l1] - tPitY[l1]) * p;

  cx = 0.5f * (x0 + x1);
  cy = 0.5f * (y0 + y1);
  float dx = x1 - x0;
  float dy = y1 - y0;
  hw = 0.5f * sqrtf(dx * dx + dy * dy);
}

void spawnTempestSparks(float x, float y, uint16_t col, int count, float maxSpd = 170.0f) {
  int spawned = 0;
  for (int i = 0; i < T_MAX_SPARKS && spawned < count; i++) {
    if (tSparks[i].life <= 0.0f) {
      float ang = ((float)random(0, 360)) * DEG_TO_RAD;
      float spd = (float)random(35, (int)maxSpd);
      tSparks[i].x    = x;
      tSparks[i].y    = y;
      tSparks[i].vx   = cosf(ang) * spd;
      tSparks[i].vy   = sinf(ang) * spd;
      tSparks[i].life = 0.42f + (float)random(0, 25) * 0.01f;
      tSparks[i].col  = col;
      spawned++;
    }
  }
}

void clearTempestEntities() {
  for (int i = 0; i < T_MAX_ENEMIES; i++) tEnemies[i].active = false;
  for (int i = 0; i < T_MAX_BOLTS;   i++) tBolts[i].active   = false;
  for (int i = 0; i < T_MAX_ESHOTS;  i++) tEShots[i].active  = false;
}

void startTempestWave(uint8_t waveNum) {
  tWave            = waveNum;
  tPhase           = T_PHASE_PLAY;
  tZapCharges      = 2;
  tEnemiesToSpawn  = 8 + (int)waveNum * 3;
  if (tEnemiesToSpawn > 32) tEnemiesToSpawn = 32;
  tSpawnTimer      = 0.55f;
  tFireCooldown    = 0.15f;
  tShakeGuardUntil = millis() + 750UL;

  buildTempestWeb(waveNum - 1);
  clearTempestEntities();
  for (int i = 0; i < T_LANES; i++) tSpikeZ[i] = 0.0f;

  char wBuf[20];
  snprintf(wBuf, sizeof(wBuf), "WAVE %u", (unsigned int)tWave);
  showBanner(wBuf, 1000);
}

void startNewTempest(bool showDiffBanner) {
  const TempestDiffCfg &cfg = T_DIFF_CFGS[tempestDiff % 3];
  tInitialized = true;
  tScore       = 0;
  tNewHigh     = false;
  tLives       = cfg.startLives;
  tPlayerPos   = 0.5f;
  for (int i = 0; i < T_MAX_SPARKS; i++) tSparks[i].life = 0.0f;

  startTempestWave(1);
  if (showDiffBanner) {
    showBanner(cfg.banner, 1200, 3, tempestDiff);
  }
}

void enterTempestMode() {
  if (tInitialized && tScore > tempestHighScore) {
    tempestHighScore = tScore;
    saveRollDataToNVS();
  }
  startNewTempest(false);
}

void tempestCycleDiff(int dir) {
  if (dir >= 0) tempestDiff = (tempestDiff + 1) % 3;
  else          tempestDiff = (tempestDiff + 2) % 3;
  saveSettingsToNVS();
  startNewTempest(true);
}

void tempestFireBolt(int lane) {
  for (int i = 0; i < T_MAX_BOLTS; i++) {
    if (!tBolts[i].active) {
      tBolts[i].active = true;
      tBolts[i].lane   = (uint8_t)lane;
      tBolts[i].z      = 0.98f;
      return;
    }
  }
}

void tempestTapAction() {
  if (tPhase == T_PHASE_GAMEOVER) {
    if (millis() - tPhaseStartMs >= 500UL) {
      startNewTempest(false);
    }
    return;
  }
  if (tPhase == T_PHASE_PLAY) {
    int pLane = ((int)floorf(tPlayerPos) % T_LANES + T_LANES) % T_LANES;
    tempestFireBolt(pLane);
    tFireCooldown = 0.16f;
  }
}

void spawnTempestEnemy(uint8_t type, uint8_t lane, float startZ) {
  const TempestDiffCfg &cfg = T_DIFF_CFGS[tempestDiff % 3];
  for (int i = 0; i < T_MAX_ENEMIES; i++) {
    if (!tEnemies[i].active) {
      TEnemy &e = tEnemies[i];
      e.active      = true;
      e.type        = type;
      e.lane        = lane % T_LANES;
      e.flipFrom    = -1;
      e.flipProg    = 1.0f;
      e.z           = startZ;
      e.retreating  = false;
      e.targetZ     = 0.48f + (float)random(0, 36) * 0.01f;

      float waveScale = (1.0f + (float)(tWave - 1) * 0.10f) * cfg.speedMult;
      if (type == T_EN_FLIPPER) {
        e.speed       = (0.20f + (float)random(0, 6) * 0.01f) * waveScale;
        e.actionTimer = 1.1f + (float)random(0, 90) * 0.01f;
      } else if (type == T_EN_TANKER) {
        e.speed       = 0.15f * waveScale;
        e.actionTimer = 1.8f;
      } else if (type == T_EN_SPIKER) {
        e.speed       = 0.22f * waveScale;
        e.actionTimer = 1.4f;
      } else {
        e.speed       = 0.25f * waveScale;
        e.actionTimer = 0.65f;
      }
      return;
    }
  }
}

void triggerTempestDeath(int playerLane) {
  float pxC, pyC, hw;
  projectTempestLane(playerLane, 1.0f, pxC, pyC, hw);
  spawnTempestSparks(pxC, pyC, COL_CHG_BOLT, 20, 210.0f);
  spawnTempestSparks(pxC, pyC, COL_GLOW_NO,  12, 160.0f);

  tPhase        = T_PHASE_DYING;
  tPhaseStartMs = millis();
  for (int i = 0; i < T_MAX_ESHOTS; i++) tEShots[i].active = false;

  if (tLives > 0) tLives--;

  if (tLives == 0) {
    if (tScore > tempestHighScore) {
      tempestHighScore = tScore;
      tNewHigh         = true;
      saveRollDataToNVS();
    }
  } else {
    // Push remaining enemies partway back down the tunnel for a fair respawn
    for (int i = 0; i < T_MAX_ENEMIES; i++) {
      if (tEnemies[i].active) {
        tEnemies[i].z *= 0.45f;
        tEnemies[i].flipFrom = -1;
        tEnemies[i].flipProg = 1.0f;
      }
    }
  }
}

void triggerSuperzapper() {
  if (tZapCharges == 0 || tPhase != T_PHASE_PLAY) return;

  unsigned long now = millis();
  tShakeGuardUntil  = now + 1100UL;
  tZapFlashUntil    = now + 280UL;

  if (tZapCharges == 2) {
    int killed = 0;
    for (int i = 0; i < T_MAX_ENEMIES; i++) {
      if (tEnemies[i].active) {
        float ex, ey, hw;
        projectTempestLane(tEnemies[i].lane, tEnemies[i].z, ex, ey, hw);
        spawnTempestSparks(ex, ey, COL_GLOW_MAYBE, 8, 175.0f);
        tEnemies[i].active = false;
        tScore += 100;
        killed++;
      }
    }
    for (int i = 0; i < T_MAX_ESHOTS; i++) tEShots[i].active = false;
    tZapCharges = 1;
    showBanner((killed > 0) ? "SUPERZAPPER!" : "ZAP!", 850);
  } else {
    int   bestIdx = -1;
    float bestZ   = -1.0f;
    for (int i = 0; i < T_MAX_ENEMIES; i++) {
      if (tEnemies[i].active && tEnemies[i].z > bestZ) {
        bestZ   = tEnemies[i].z;
        bestIdx = i;
      }
    }
    if (bestIdx >= 0) {
      float ex, ey, hw;
      projectTempestLane(tEnemies[bestIdx].lane, tEnemies[bestIdx].z, ex, ey, hw);
      spawnTempestSparks(ex, ey, COL_GLOW_MAYBE, 12, 185.0f);
      tEnemies[bestIdx].active = false;
      tScore += 100;
    }
    tZapCharges = 0;
    showBanner("MINI-ZAP!", 700);
  }
}

void stepTempest(float dt) {
  if (!tInitialized) startNewTempest(false);
  unsigned long now = millis();

  // Always animate explosion sparks
  for (int i = 0; i < T_MAX_SPARKS; i++) {
    if (tSparks[i].life > 0.0f) {
      tSparks[i].life -= dt;
      tSparks[i].vx   *= 0.94f;
      tSparks[i].vy   *= 0.94f;
      tSparks[i].x    += tSparks[i].vx * dt;
      tSparks[i].y    += tSparks[i].vy * dt;
    }
  }

  // Accelerometer tilt controls blaster position in PLAY and WARP
  if (tPhase == T_PHASE_PLAY || tPhase == T_PHASE_WARP) {
    float gx = gravX / GRAV_SCALE;
    float gy = gravY / GRAV_SCALE;

#if TEMPEST_TILT_SPINNER
    // Left / right tilt relative to current upright reading orientation
    float rad        = dieAngleDeg * DEG_TO_RAD;
    float localTiltX = gx * cosf(rad) + gy * sinf(rad);
    if (fabsf(localTiltX) > T_TILT_DEADZONE) {
      float steer = (localTiltX > 0.0f) ? (localTiltX - T_TILT_DEADZONE)
                                        : (localTiltX + T_TILT_DEADZONE);
#if INVERT_TEMPEST_SPIN
      steer = -steer;
#endif
      tPlayerPos += steer * dt * T_TILT_SPIN_SPEED;
      while (tPlayerPos < 0.0f)            tPlayerPos += (float)T_LANES;
      while (tPlayerPos >= (float)T_LANES) tPlayerPos -= (float)T_LANES;
    }
#else
    // Direct 360-degree tilt aiming toward the downhill lane
    float gMag = sqrtf(gx * gx + gy * gy);
    if (gMag > T_TILT_DEADZONE) {
      float tiltAng = atan2f(gy, gx);
      float relAng  = tiltAng + HALF_PI;
      if (relAng < 0.0f) relAng += TWO_PI;

      float targetPos = (relAng / TWO_PI) * (float)T_LANES;
      float diff      = targetPos - tPlayerPos;
      while (diff >  (float)T_LANES * 0.5f) diff -= (float)T_LANES;
      while (diff < -(float)T_LANES * 0.5f) diff += (float)T_LANES;

      tPlayerPos += diff * fminf(1.0f, dt * T_TILT_AIM_RESP);
      while (tPlayerPos < 0.0f)            tPlayerPos += (float)T_LANES;
      while (tPlayerPos >= (float)T_LANES) tPlayerPos -= (float)T_LANES;
    }
#endif
  }

  int pLane = ((int)floorf(tPlayerPos) % T_LANES + T_LANES) % T_LANES;

  if (tPhase == T_PHASE_GAMEOVER) {
    if (shakeEnergy >= SHAKE_TRIGGER && now >= tShakeGuardUntil) {
      startNewTempest(false);
    }
    return;
  }

  if (tPhase == T_PHASE_DYING) {
    noteUserActivity();
    if (now - tPhaseStartMs >= 1100UL) {
      if (tLives == 0) {
        tPhase           = T_PHASE_GAMEOVER;
        tPhaseStartMs    = now;
        tShakeGuardUntil = now + 700UL;
      } else {
        tPhase           = T_PHASE_PLAY;
        tShakeGuardUntil = now + 600UL;
      }
    }
    return;
  }

  if (tPhase == T_PHASE_WARP) {
    noteUserActivity();
    float wp = (float)(now - tPhaseStartMs) / 1450.0f;
    // Check if player clips a leftover green spike midway through warp
    if (wp >= 0.52f && wp <= 0.78f && tSpikeZ[pLane] > 0.24f) {
      tSpikeZ[pLane] = 0.0f;
      triggerTempestDeath(pLane);
      return;
    }
    if (wp >= 1.0f) {
      tScore += 250 * (uint32_t)tWave;
      startTempestWave(tWave + 1);
    }
    return;
  }

  // ---- T_PHASE_PLAY ----
  if (shakeEnergy >= SHAKE_TRIGGER && now >= tShakeGuardUntil) {
    triggerSuperzapper();
  }

  int activeCount = 0;
  for (int i = 0; i < T_MAX_ENEMIES; i++) {
    if (tEnemies[i].active) activeCount++;
  }

  const TempestDiffCfg &cfg = T_DIFF_CFGS[tempestDiff % 3];
  if (tEnemiesToSpawn > 0) {
    tSpawnTimer -= dt * cfg.spawnRate * (1.0f + (float)(tWave - 1) * 0.08f);
    if (tSpawnTimer <= 0.0f && activeCount < (5 + min((int)tWave, 6))) {
      uint8_t lane = (uint8_t)(esp_random() % T_LANES);
      uint8_t r    = (uint8_t)(esp_random() % 100);
      uint8_t type = T_EN_FLIPPER;

      if (tWave >= 2 && r < 22)      type = T_EN_TANKER;
      else if (tWave >= 2 && r < 40) type = T_EN_SPIKER;
      else if (tWave >= 3 && r < 54) type = T_EN_FUSEBALL;

      spawnTempestEnemy(type, lane, 0.02f);
      tEnemiesToSpawn--;
      tSpawnTimer = 0.72f + (float)random(0, 48) * 0.01f;
    }
  }

  // Steady auto-fire whenever enemies or spikes are present
  bool anySpikes = false;
  for (int i = 0; i < T_LANES; i++) {
    if (tSpikeZ[i] > 0.05f) { anySpikes = true; break; }
  }
  tFireCooldown -= dt;
  if (tFireCooldown <= 0.0f && (activeCount > 0 || anySpikes)) {
    tempestFireBolt(pLane);
    tFireCooldown = 0.22f;
  }

  // Advance player bolts down the tunnel & test collisions
  for (int i = 0; i < T_MAX_BOLTS; i++) {
    if (!tBolts[i].active) continue;
    float prevZ = tBolts[i].z;
    tBolts[i].z -= dt * 1.85f;
    if (tBolts[i].z <= 0.02f) {
      tBolts[i].active = false;
      continue;
    }

    bool hit = false;
    // 1. Bolt vs Enemy
    for (int j = 0; j < T_MAX_ENEMIES; j++) {
      if (!tEnemies[j].active) continue;
      if (tEnemies[j].lane != tBolts[i].lane) continue;
      float ez = tEnemies[j].z;
      if (fabsf(tBolts[i].z - ez) < 0.085f || (prevZ >= ez && tBolts[i].z <= ez)) {
        float ex, ey, hw;
        projectTempestLane(tEnemies[j].lane, ez, ex, ey, hw);

        uint8_t etype = tEnemies[j].type;
        uint8_t elane = tEnemies[j].lane;
        tEnemies[j].active = false;
        tBolts[i].active   = false;
        hit = true;

        if (etype == T_EN_TANKER) {
          tScore += 100;
          spawnTempestSparks(ex, ey, COL_GLOW_IDLE, 10);
          if (ez > 0.14f) {
            spawnTempestEnemy(T_EN_FLIPPER, (elane + T_LANES - 1) % T_LANES, ez);
            spawnTempestEnemy(T_EN_FLIPPER, (elane + 1) % T_LANES, ez);
          }
        } else if (etype == T_EN_SPIKER) {
          tScore += 50;
          spawnTempestSparks(ex, ey, COL_GLOW_YES, 8);
        } else if (etype == T_EN_FUSEBALL) {
          tScore += 250;
          spawnTempestSparks(ex, ey, COL_CHG_BOLT, 12);
        } else {
          tScore += 150;
          spawnTempestSparks(ex, ey, COL_GLOW_NO, 9);
        }
        break;
      }
    }
    if (hit) continue;

    // 2. Bolt vs Enemy Shot
    for (int j = 0; j < T_MAX_ESHOTS; j++) {
      if (!tEShots[j].active || tEShots[j].lane != tBolts[i].lane) continue;
      if (fabsf(tBolts[i].z - tEShots[j].z) < 0.08f) {
        tEShots[j].active = false;
        tBolts[i].active  = false;
        tScore += 10;
        hit = true;
        break;
      }
    }
    if (hit) continue;

    // 3. Bolt vs Spiker Trail
    uint8_t bl = tBolts[i].lane;
    if (tSpikeZ[bl] > 0.04f && tBolts[i].z <= tSpikeZ[bl]) {
      float sx, sy, hw;
      projectTempestLane(bl, tSpikeZ[bl], sx, sy, hw);
      spawnTempestSparks(sx, sy, COL_GLOW_YES, 4, 95.0f);
      tSpikeZ[bl] -= 0.16f;
      if (tSpikeZ[bl] < 0.0f) tSpikeZ[bl] = 0.0f;
      tBolts[i].active = false;
      tScore += 5;
    }
  }

  // Advance Enemy Shots up the tunnel
  for (int i = 0; i < T_MAX_ESHOTS; i++) {
    if (!tEShots[i].active) continue;
    tEShots[i].z += dt * 0.56f * cfg.speedMult;
    if (tEShots[i].z >= 0.96f) {
      if (tEShots[i].lane == (uint8_t)pLane) {
        tEShots[i].active = false;
        triggerTempestDeath(pLane);
        return;
      }
      tEShots[i].active = false;
    }
  }

  // Update Enemies
  activeCount = 0;
  for (int i = 0; i < T_MAX_ENEMIES; i++) {
    TEnemy &e = tEnemies[i];
    if (!e.active) continue;
    activeCount++;

    if (e.flipProg < 1.0f) {
      e.flipProg += dt * 5.2f;
      if (e.flipProg >= 1.0f) {
        e.flipProg = 1.0f;
        e.flipFrom = -1;
      }
    }

    if (e.type == T_EN_SPIKER) {
      if (!e.retreating) {
        e.z += e.speed * dt;
        if (e.z > tSpikeZ[e.lane]) tSpikeZ[e.lane] = fminf(0.86f, e.z);
        if (e.z >= e.targetZ) e.retreating = true;
      } else {
        e.z -= e.speed * 1.15f * dt;
        if (e.z <= 0.02f) {
          e.active = false;
          continue;
        }
      }
    } else {
      if (e.z < 1.0f) {
        e.z += e.speed * dt;
        if (e.z > 1.0f) e.z = 1.0f;
      }
    }

    // Periodic lane flipping & enemy shooting
    e.actionTimer -= dt;
    if (e.actionTimer <= 0.0f) {
      if (e.type == T_EN_FLIPPER && (e.z >= 0.99f || (tWave >= 2 && e.z > 0.35f))) {
        int diff = (pLane - (int)e.lane + T_LANES) % T_LANES;
        int dir  = (diff == 0) ? 0 : ((diff <= T_LANES / 2) ? 1 : -1);
        if (dir != 0) {
          e.flipFrom = (int8_t)e.lane;
          e.lane     = (uint8_t)(((int)e.lane + dir + T_LANES) % T_LANES);
          e.flipProg = 0.0f;
        }
        e.actionTimer = (e.z >= 0.99f) ? 0.58f : 1.05f;
      } else if (e.type == T_EN_FUSEBALL && e.z < 0.95f) {
        int dir    = (esp_random() & 1) ? 1 : -1;
        e.flipFrom = (int8_t)e.lane;
        e.lane     = (uint8_t)(((int)e.lane + dir + T_LANES) % T_LANES);
        e.flipProg = 0.0f;
        e.actionTimer = 0.62f;
      } else {
        e.actionTimer = 1.35f;
      }

      if (e.z > 0.18f && e.z < 0.85f && (esp_random() % 100) < (18 + (int)tWave * 4)) {
        for (int s = 0; s < T_MAX_ESHOTS; s++) {
          if (!tEShots[s].active) {
            tEShots[s].active = true;
            tEShots[s].lane   = e.lane;
            tEShots[s].z      = e.z;
            break;
          }
        }
      }
    }

    if (e.z >= 0.96f && e.lane == (uint8_t)pLane && e.flipProg > 0.65f) {
      triggerTempestDeath(pLane);
      return;
    }

    if (e.type == T_EN_TANKER && e.z >= 0.99f) {
      uint8_t el = e.lane;
      e.active = false;
      spawnTempestEnemy(T_EN_FLIPPER, (el + T_LANES - 1) % T_LANES, 0.98f);
      spawnTempestEnemy(T_EN_FLIPPER, (el + 1) % T_LANES, 0.98f);
    }
  }

  // Wave cleared -> warp tunnel to next web
  if (tEnemiesToSpawn <= 0 && activeCount == 0) {
    tPhase        = T_PHASE_WARP;
    tPhaseStartMs = now;
    for (int i = 0; i < T_MAX_ESHOTS; i++) tEShots[i].active = false;
    showBanner("WARP!", 1100);
  }
}

void getTempestPalette(uint16_t &bgCol, uint16_t &webCol,
                       uint16_t &hiCol, uint16_t &clawCol) {
  if (currentTheme == THEME_SYNTH) {
    bgCol   = canvas.color565(10, 2, 20);
    webCol  = canvas.color565(225, 40, 165);
    hiCol   = canvas.color565(45, 240, 255);
    clawCol = canvas.color565(255, 230, 55);
  } else if (currentTheme == THEME_CLASSIC) {
    bgCol   = canvas.color565(2, 6, 18);
    webCol  = canvas.color565(35, 110, 255);
    hiCol   = canvas.color565(255, 235, 45);
    clawCol = canvas.color565(255, 235, 45);
  } else if (currentTheme == THEME_SAND) {
    bgCol   = canvas.color565(14, 9, 4);
    webCol  = canvas.color565(215, 150, 55);
    hiCol   = canvas.color565(75, 255, 195);
    clawCol = canvas.color565(255, 240, 120);
  } else if (currentTheme == THEME_SPARKS) {
    bgCol   = canvas.color565(14, 4, 2);
    webCol  = canvas.color565(245, 95, 20);
    hiCol   = canvas.color565(255, 240, 100);
    clawCol = canvas.color565(80, 245, 255);
  } else {
    bgCol   = COL_BG;
    webCol  = canvas.color565(35, 145, 255);
    hiCol   = canvas.color565(255, 235, 55);
    clawCol = canvas.color565(255, 235, 55);
  }
}

void drawTempestFrame() {
  uint16_t bgCol, webCol, hiCol, clawCol;
  getTempestPalette(bgCol, webCol, hiCol, clawCol);

  unsigned long nowMs = millis();
  bool zapFlash = (nowMs < tZapFlashUntil);
  if (zapFlash) {
    float zf = (float)(tZapFlashUntil - nowMs) / 280.0f;
    canvas.fillSprite(lerpColor565(bgCol, COL_GLOW_MAYBE, zf * 0.55f));
  } else {
    canvas.fillSprite(bgCol);
  }

  int pLane  = ((int)floorf(tPlayerPos) % T_LANES + T_LANES) % T_LANES;
  int pLane2 = (pLane + 1) % T_LANES;

  uint16_t webDim = lerpColor565(bgCol, webCol, 0.42f);
  uint16_t webRim = zapFlash ? TFT_WHITE : webCol;

  // 1. Warp speed rings or mid-depth reference ring
  if (tPhase == T_PHASE_WARP) {
    float wp = (float)(nowMs - tPhaseStartMs) / 1450.0f;
    for (int r = 0; r < 4; r++) {
      float rz = fmodf(wp * 3.0f + (float)r * 0.25f, 1.0f);
      float p  = rz * rz * 0.82f + rz * 0.18f;
      uint16_t rc = lerpColor565(bgCol, COL_GLOW_MAYBE, rz * 0.9f);
      for (int i = 0; i < T_LANES; i++) {
        int n  = (i + 1) % T_LANES;
        int x0 = (int)lroundf(tPitX[i] + (tRimX[i] - tPitX[i]) * p);
        int y0 = (int)lroundf(tPitY[i] + (tRimY[i] - tPitY[i]) * p);
        int x1 = (int)lroundf(tPitX[n] + (tRimX[n] - tPitX[n]) * p);
        int y1 = (int)lroundf(tPitY[n] + (tRimY[n] - tPitY[n]) * p);
        canvas.drawLine(x0, y0, x1, y1, rc);
      }
    }
  } else {
    float pMid = 0.34f;
    uint16_t midCol = lerpColor565(bgCol, webCol, 0.22f);
    for (int i = 0; i < T_LANES; i++) {
      int n  = (i + 1) % T_LANES;
      int x0 = (int)lroundf(tPitX[i] + (tRimX[i] - tPitX[i]) * pMid);
      int y0 = (int)lroundf(tPitY[i] + (tRimY[i] - tPitY[i]) * pMid);
      int x1 = (int)lroundf(tPitX[n] + (tRimX[n] - tPitX[n]) * pMid);
      int y1 = (int)lroundf(tPitY[n] + (tRimY[n] - tPitY[n]) * pMid);
      canvas.drawLine(x0, y0, x1, y1, midCol);
    }
  }

  // 2. Vector web: pit polygon, radial rails, outer rim
  for (int i = 0; i < T_LANES; i++) {
    int n = (i + 1) % T_LANES;
    canvas.drawLine((int)lroundf(tPitX[i]), (int)lroundf(tPitY[i]),
                    (int)lroundf(tPitX[n]), (int)lroundf(tPitY[n]), webDim);

    bool isHiSpoke = (i == pLane || i == pLane2) && (tPhase != T_PHASE_DYING);
    canvas.drawLine((int)lroundf(tPitX[i]), (int)lroundf(tPitY[i]),
                    (int)lroundf(tRimX[i]), (int)lroundf(tRimY[i]),
                    isHiSpoke ? hiCol : webDim);

    uint16_t segRim = (i == pLane && tPhase != T_PHASE_DYING) ? hiCol : webRim;
    canvas.drawLine((int)lroundf(tRimX[i]), (int)lroundf(tRimY[i]),
                    (int)lroundf(tRimX[n]), (int)lroundf(tRimY[n]), segRim);
  }

  // 3. Green Spiker trails
  for (int i = 0; i < T_LANES; i++) {
    if (tSpikeZ[i] > 0.04f) {
      float sx0, sy0, sx1, sy1, hw;
      projectTempestLane(i, 0.0f,       sx0, sy0, hw);
      projectTempestLane(i, tSpikeZ[i], sx1, sy1, hw);
      canvas.drawLine((int)lroundf(sx0), (int)lroundf(sy0),
                      (int)lroundf(sx1), (int)lroundf(sy1), COL_GLOW_YES);
      canvas.fillCircle((int)lroundf(sx1), (int)lroundf(sy1), 2, TFT_WHITE);
    }
  }

  // 4. Player plasma bolts
  for (int i = 0; i < T_MAX_BOLTS; i++) {
    if (!tBolts[i].active) continue;
    float bx0, by0, bx1, by1, hw;
    projectTempestLane(tBolts[i].lane, tBolts[i].z, bx0, by0, hw);
    projectTempestLane(tBolts[i].lane, fmaxf(0.0f, tBolts[i].z - 0.09f), bx1, by1, hw);
    canvas.drawLine((int)lroundf(bx0), (int)lroundf(by0),
                    (int)lroundf(bx1), (int)lroundf(by1), COL_GLOW_MAYBE);
    canvas.fillCircle((int)lroundf(bx0), (int)lroundf(by0), max(1, (int)(hw * 0.14f)), TFT_WHITE);
  }

  // 5. Enemy shots
  for (int i = 0; i < T_MAX_ESHOTS; i++) {
    if (!tEShots[i].active) continue;
    float sx, sy, hw;
    projectTempestLane(tEShots[i].lane, tEShots[i].z, sx, sy, hw);
    int r = max(2, (int)lroundf(hw * 0.22f));
    canvas.drawCircle((int)lroundf(sx), (int)lroundf(sy), r, COL_CHG_AMBER);
    canvas.fillCircle((int)lroundf(sx), (int)lroundf(sy), max(1, r - 1), TFT_WHITE);
  }

  // 6. Enemies (perspective-scaled vector shapes)
  for (int i = 0; i < T_MAX_ENEMIES; i++) {
    const TEnemy &e = tEnemies[i];
    if (!e.active) continue;

    float ex, ey, hw;
    projectTempestLane(e.lane, e.z, ex, ey, hw);
    if (e.flipFrom >= 0 && e.flipProg < 1.0f) {
      float fx, fy, fhw;
      projectTempestLane(e.flipFrom, e.z, fx, fy, fhw);
      ex = fx + (ex - fx) * e.flipProg;
      ey = fy + (ey - fy) * e.flipProg;
    }

    int ix = (int)lroundf(ex);
    int iy = (int)lroundf(ey);
    int sz = max(3, (int)lroundf(hw * 0.62f));

    if (e.type == T_EN_FLIPPER) {
      canvas.drawLine(ix - sz, iy - sz, ix + sz, iy + sz, COL_TRAP_RED);
      canvas.drawLine(ix - sz, iy + sz, ix + sz, iy - sz, COL_TRAP_RED);
      canvas.drawLine(ix - sz, iy - sz, ix - sz, iy + sz, COL_GLOW_NO);
      canvas.drawLine(ix + sz, iy - sz, ix + sz, iy + sz, COL_GLOW_NO);
    } else if (e.type == T_EN_TANKER) {
      canvas.drawLine(ix, iy - sz, ix + sz, iy, COL_GLOW_IDLE);
      canvas.drawLine(ix + sz, iy, ix, iy + sz, COL_GLOW_IDLE);
      canvas.drawLine(ix, iy + sz, ix - sz, iy, COL_GLOW_IDLE);
      canvas.drawLine(ix - sz, iy, ix, iy - sz, COL_GLOW_IDLE);
      int inS = max(1, sz / 2);
      canvas.drawRect(ix - inS, iy - inS, inS * 2, inS * 2, COL_GLOW_MAYBE);
    } else if (e.type == T_EN_SPIKER) {
      canvas.drawCircle(ix, iy, sz, COL_GLOW_YES);
      float ang = (float)nowMs * 0.012f;
      canvas.drawLine(ix, iy, ix + (int)lroundf(cosf(ang) * sz),
                      iy + (int)lroundf(sinf(ang) * sz), TFT_WHITE);
    } else {
      uint16_t fc = ((nowMs >> 6) & 1) ? COL_CHG_BOLT : COL_GLOW_MAYBE;
      canvas.drawLine(ix - sz, iy, ix + sz, iy, fc);
      canvas.drawLine(ix, iy - sz, ix, iy + sz, COL_GLOW_NO);
      canvas.fillCircle(ix, iy, max(2, sz / 2), TFT_WHITE);
    }
  }

  // 7. Player Claw Blaster straddling active lane rim
  if (tPhase == T_PHASE_PLAY || tPhase == T_PHASE_WARP) {
    float cx, cy, hw;
    projectTempestLane(pLane, 1.0f, cx, cy, hw);
    float rdx  = cx - BOUND_CX;
    float rdy  = cy - BOUND_CY;
    float rLen = fmaxf(1.0f, sqrtf(rdx * rdx + rdy * rdy));
    float nx   = rdx / rLen;
    float ny   = rdy / rLen;

    int xL   = (int)lroundf(tRimX[pLane]),  yL = (int)lroundf(tRimY[pLane]);
    int xR   = (int)lroundf(tRimX[pLane2]), yR = (int)lroundf(tRimY[pLane2]);
    int xOut = (int)lroundf(cx + nx * 10.0f), yOut = (int)lroundf(cy + ny * 10.0f);
    int xIn  = (int)lroundf(cx - nx *  6.0f), yIn  = (int)lroundf(cy - ny *  6.0f);

    canvas.fillTriangle(xL, yL, xOut, yOut, xIn, yIn, clawCol);
    canvas.fillTriangle(xR, yR, xOut, yOut, xIn, yIn, clawCol);
    canvas.drawLine(xL, yL, xOut, yOut, TFT_WHITE);
    canvas.drawLine(xR, yR, xOut, yOut, TFT_WHITE);
  }

  // 8. Explosion sparks
  for (int i = 0; i < T_MAX_SPARKS; i++) {
    if (tSparks[i].life > 0.0f) {
      float f = fminf(1.0f, tSparks[i].life * 2.2f);
      canvas.fillCircle((int)lroundf(tSparks[i].x), (int)lroundf(tSparks[i].y),
                        2, lerpColor565(bgCol, tSparks[i].col, f));
    }
  }

  // 9. Compact top bezel HUD or Game Over overlay
  if (tPhase != T_PHASE_GAMEOVER) {
    dieSprite.fillSprite(COL_CHROMA);
    constexpr int HW = 114;
    constexpr int HH = 16;
    int x0 = DIE_SPRITE_HALF - HW / 2;
    int y0 = DIE_SPRITE_HALF - HH / 2;

    dieSprite.fillRoundRect(x0, y0, HW, HH, 5, TFT_BLACK);
    dieSprite.drawRoundRect(x0, y0, HW, HH, 5, webCol);

    char hudBuf[20];
    snprintf(hudBuf, sizeof(hudBuf), "%05lu W%u", (unsigned long)tScore, (unsigned int)tWave);
    dieSprite.setFont(&fonts::Font0);
    dieSprite.setTextDatum(ML_DATUM);
    dieSprite.setTextSize(1);
    dieSprite.setTextColor(TFT_WHITE);
    dieSprite.drawString(hudBuf, x0 + 6, y0 + 8);

    for (uint8_t l = 0; l < min((uint8_t)4, tLives); l++) {
      dieSprite.fillCircle(x0 + HW - 26 + (int)l * 6, y0 + 8, 2, clawCol);
    }
    if (tZapCharges > 0) {
      dieSprite.fillCircle(x0 + HW - 34, y0 + 8, 2,
                           (tZapCharges == 2) ? COL_GLOW_MAYBE : COL_GLOW_IDLE);
    }

    float rad = dieAngleDeg * DEG_TO_RAD;
    float hx  = BOUND_CX + 104.0f * sinf(rad);
    float hy  = BOUND_CY - 104.0f * cosf(rad);
    dieSprite.pushRotateZoomWithAA(&canvas, hx, hy, dieAngleDeg, 1.0f, 1.0f, COL_CHROMA);
  } else {
    dieSprite.fillSprite(COL_CHROMA);
    dieSprite.fillRoundRect(16, 26, 124, 104, 10, TFT_BLACK);
    dieSprite.drawRoundRect(16, 26, 124, 104, 10, COL_TRAP_RED);
    dieSprite.drawRoundRect(17, 27, 122, 102,  9, COL_TRAP_RED);

    dieSprite.setTextDatum(MC_DATUM);
    dieSprite.setFont(&fonts::Font2);
    dieSprite.setTextSize(1);
    dieSprite.setTextColor(COL_TRAP_RED);
    dieSprite.drawString("GAME OVER", DIE_SPRITE_HALF, 44);

    char sBuf[22];
    snprintf(sBuf, sizeof(sBuf), "SCORE %lu", (unsigned long)tScore);
    dieSprite.setTextColor(TFT_WHITE);
    dieSprite.drawString(sBuf, DIE_SPRITE_HALF, 66);

    snprintf(sBuf, sizeof(sBuf), "%s %lu",
             tNewHigh ? "NEW HI!" : "BEST", (unsigned long)tempestHighScore);
    dieSprite.setTextColor(tNewHigh ? COL_GLOW_YES : COL_GLOW_MAYBE);
    dieSprite.drawString(sBuf, DIE_SPRITE_HALF, 86);

    dieSprite.setFont(&fonts::Font0);
    dieSprite.setTextColor(TFT_LIGHTGREY);
    dieSprite.drawString("TAP OR SHAKE: RETRY", DIE_SPRITE_HALF, 112);

    dieSprite.pushRotateZoomWithAA(&canvas, BOUND_CX, BOUND_CY,
                                   dieAngleDeg, 1.0f, 1.0f, COL_CHROMA);
  }

  if (touchActive && secondTapHold && !diagTriggered) {
    unsigned long held = nowMs - tapStartMs;
    if (held >= 320) {
      float prog = (float)(held - 320) / (float)(DIAG_HOLD_MS - 320);
      if (prog > 1.0f) prog = 1.0f;
      canvas.fillArc((int)lroundf(touchX), (int)lroundf(touchY),
                     22, 19, 0.0f, 360.0f * prog, COL_GLOW_MAYBE);
    }
  }

  if (nowMs < bannerUntil) {
    drawBannerRotated(hiCol);
  }

  canvas.pushSprite(0, 0);
}
// ============================================================
// STIR THE POT MODE (ADVECTED SELF-HEALING COLOR RIBBONS)
// ============================================================
static constexpr uint16_t make565(uint8_t r, uint8_t g, uint8_t b) {
  return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}

struct StirPaletteDef {
  const char *banner;
  const char *shortName;
  uint16_t    cols[6];
};

const StirPaletteDef STIR_PALETTES[STIR_PAL_COUNT] = {
  {
    "STIR: RAINBOW", "RAINBOW",
    {
      make565(235,  30,  55),
      make565(250, 125,  15),
      make565(240, 200,  10),
      make565( 20, 195,  85),
      make565( 15, 165, 245),
      make565(155,  45, 240)
    }
  },
  {
    "STIR: NEON", "NEON",
    {
      make565(255,  20, 145),
      make565(  0, 205, 235),
      make565( 70, 225,  20),
      make565(255, 100,   0),
      make565(165,  30, 255),
      make565(255,  40,  85)
    }
  },
  {
    "STIR: PASTEL", "PASTEL",
    {
      make565(242, 118, 148),
      make565(246, 164, 108),
      make565(235, 198,  92),
      make565( 96, 204, 152),
      make565(104, 174, 242),
      make565(178, 126, 236)
    }
  },
  {
    "STIR: FIRE", "FIRE",
    {
      make565(180,  16,  24),
      make565(235,  45,  20),
      make565(255, 105,  12),
      make565(255, 165,  18),
      make565(245, 208,  32),
      make565(215,  55,  35)
    }
  },
  {
    "STIR: OCEAN", "OCEAN",
    {
      make565( 18,  48, 155),
      make565( 22, 105, 218),
      make565( 14, 168, 225),
      make565( 18, 198, 178),
      make565( 45, 215, 145),
      make565( 48, 130, 238)
    }
  }
};

struct StirNode {
  float    x, y;
  float    vx, vy;
  float    age;
  float    baseR;
  uint16_t col;
  uint16_t strokeId;
  bool     active;
};

StirNode      stirNodes[STIR_MAX_NODES];
int           stirHead            = 0;
uint16_t      stirStrokeId        = 1;
bool          stirWasTouching     = false;
float         stirLastX           = BOUND_CX;
float         stirLastY           = BOUND_CY;
float         stirColorPhase      = 0.0f;
unsigned long stirShakeGuardUntil = 0;

const char *stirPaletteName() {
  return STIR_PALETTES[stirPalette % STIR_PAL_COUNT].shortName;
}

uint16_t sampleStirPalette(float phase) {
  const StirPaletteDef &pal = STIR_PALETTES[stirPalette % STIR_PAL_COUNT];
  float p = fmodf(phase, 6.0f);
  if (p < 0.0f) p += 6.0f;
  int   i0 = (int)floorf(p) % 6;
  int   i1 = (i0 + 1) % 6;
  float f  = p - floorf(p);
  return lerpColor565(pal.cols[i0], pal.cols[i1], f);
}

void wipeStirPot(bool showWipeBanner) {
  for (int i = 0; i < STIR_MAX_NODES; i++) {
    stirNodes[i].active = false;
  }
  stirHead            = 0;
  stirWasTouching     = false;
  stirShakeGuardUntil = millis() + 750UL;
  if (showWipeBanner) {
    showBanner("WIPED CLEAN", 850, STIR_PAL_COUNT, stirPalette);
  }
}

void enterStirMode() {
  wipeStirPot(false);
}

void stirPostTransition() {
  stirShakeGuardUntil = millis() + 800UL;
  stirWasTouching     = false;
}

void stirCyclePalette(int dir) {
  if (dir >= 0) stirPalette = (stirPalette + 1) % STIR_PAL_COUNT;
  else          stirPalette = (stirPalette + STIR_PAL_COUNT - 1) % STIR_PAL_COUNT;
  saveSettingsToNVS();
  showBanner(STIR_PALETTES[stirPalette].banner, 1150, STIR_PAL_COUNT, stirPalette);
}

void emitStirNode(float x, float y, float ivx, float ivy, float speed) {
  StirNode &n = stirNodes[stirHead];
  n.x        = x;
  n.y        = y;
  n.vx       = ivx;
  n.vy       = ivy;
  n.age      = 0.0f;
  n.baseR    = constrain(5.8f + speed * 0.0085f, 5.8f, 10.5f);
  n.col      = sampleStirPalette(stirColorPhase);
  n.strokeId = stirStrokeId;
  n.active   = true;
  stirHead   = (stirHead + 1) % STIR_MAX_NODES;
}

void stepStir(float dt) {
  unsigned long now = millis();

  if (shakeEnergy >= SHAKE_TRIGGER && now >= stirShakeGuardUntil) {
    wipeStirPot(true);
    return;
  }

  bool drawing = touchActive && !longPressFired && !secondTapHold;

  if (drawing) {
    float fSpd = sqrtf(touchVx * touchVx + touchVy * touchVy);

    if (!stirWasTouching) {
      stirStrokeId++;
      if (stirStrokeId == 0) stirStrokeId = 1;
      stirColorPhase = fmodf(stirColorPhase + 1.15f, 6.0f);
      emitStirNode(touchX, touchY, touchVx * 0.14f, touchVy * 0.14f, fSpd);
      stirLastX       = touchX;
      stirLastY       = touchY;
      stirWasTouching = true;
    } else {
      float dx   = touchX - stirLastX;
      float dy   = touchY - stirLastY;
      float dist = sqrtf(dx * dx + dy * dy);

      if (dist >= STIR_MIN_STEP) {
        int steps = min(5, max(1, (int)(dist / STIR_MIN_STEP)));
        for (int s = 1; s <= steps; s++) {
          float frac = (float)s / (float)steps;
          float nx   = stirLastX + dx * frac;
          float ny   = stirLastY + dy * frac;
          stirColorPhase = fmodf(stirColorPhase + (dist / (float)steps) * 0.015f, 6.0f);
          emitStirNode(nx, ny, touchVx * 0.16f, touchVy * 0.16f, fSpd);
        }
        stirLastX = touchX;
        stirLastY = touchY;
      }
    }

    // Advect / bend nearby older ribbons around the moving finger
    float pushRSq = STIR_PUSH_R * STIR_PUSH_R;
    for (int i = 0; i < STIR_MAX_NODES; i++) {
      StirNode &n = stirNodes[i];
      if (!n.active) continue;
      if (n.strokeId == stirStrokeId && n.age < 0.09f) continue;

      float rx  = n.x - touchX;
      float ry  = n.y - touchY;
      float dSq = rx * rx + ry * ry;
      if (dSq < pushRSq && dSq > 0.25f) {
        float d     = sqrtf(dSq);
        float fall  = 1.0f - (d / STIR_PUSH_R);
        float fall2 = fall * fall;
        float nx    = rx / d;
        float ny    = ry / d;

        // Radial parting + fluid swirl drag along finger motion
        float radialPush = 145.0f * fall2;
        n.vx += (nx * radialPush + touchVx * 0.42f * fall) * dt * 6.5f;
        n.vy += (ny * radialPush + touchVy * 0.42f * fall) * dt * 6.5f;
      }
    }
  } else {
    stirWasTouching = false;
  }

  // Integrate ribbon drift, viscous damping & rapid self-heal
  float damp = powf(0.06f, dt);
  for (int i = 0; i < STIR_MAX_NODES; i++) {
    StirNode &n = stirNodes[i];
    if (!n.active) continue;

    n.age += dt;
    if (n.age >= STIR_HEAL_SEC) {
      n.active = false;
      continue;
    }

    n.vx *= damp;
    n.vy *= damp;
    n.x  += n.vx * dt;
    n.y  += n.vy * dt;

    float bx  = n.x - BOUND_CX;
    float by  = n.y - BOUND_CY;
    float dSq = bx * bx + by * by;
    if (dSq > 116.0f * 116.0f) {
      float invD = 116.0f / sqrtf(dSq);
      n.x = BOUND_CX + bx * invD;
      n.y = BOUND_CY + by * invD;
      n.vx *= -0.25f;
      n.vy *= -0.25f;
    }
  }
}

void drawStirFrame() {
  canvas.fillSprite(TFT_WHITE);

  // Render oldest -> newest so fresh paint sits cleanly on top of healing streaks
  for (int step = 0; step < STIR_MAX_NODES; step++) {
    int idx = (stirHead + step) % STIR_MAX_NODES;
    const StirNode &n = stirNodes[idx];
    if (!n.active) continue;

    float u = n.age / STIR_HEAL_SEC;
    if (u >= 0.97f) continue;

    // Smooth rapid heal: shrink width and blend pigment back to pure white
    float colorFade = u * (0.45f + 0.55f * u);
    uint16_t drawCol = lerpColor565(n.col, TFT_WHITE, colorFade);
    float hw = n.baseR * (1.0f - u * 0.84f);
    if (hw < 0.8f) hw = 0.8f;

    int prevIdx = (idx + STIR_MAX_NODES - 1) % STIR_MAX_NODES;
    const StirNode &p = stirNodes[prevIdx];
    bool connected = false;

    if (p.active && p.strokeId == n.strokeId && step > 0) {
      float dx = n.x - p.x;
      float dy = n.y - p.y;
      if (dx * dx + dy * dy < 52.0f * 52.0f) {
        drawThickLineCanvas(p.x, p.y, n.x, n.y, hw, drawCol);
        connected = true;
      }
    }

    int capR = max(1, (int)lroundf(hw));
    canvas.fillCircle((int)lroundf(n.x), (int)lroundf(n.y), capR, drawCol);

    // Soft glossy core on fresh strokes
    if (u < 0.35f && capR >= 4 && connected) {
      uint16_t hiCol = lerpColor565(drawCol, TFT_WHITE, 0.38f);
      canvas.fillCircle((int)lroundf(n.x) - 1, (int)lroundf(n.y) - 1,
                        max(1, capR / 3), hiCol);
    }
  }

  unsigned long nowMs = millis();

  if (touchActive && secondTapHold && !diagTriggered) {
    unsigned long held = nowMs - tapStartMs;
    if (held >= 320) {
      float prog = (float)(held - 320) / (float)(DIAG_HOLD_MS - 320);
      if (prog > 1.0f) prog = 1.0f;
      canvas.fillArc((int)lroundf(touchX), (int)lroundf(touchY),
                     22, 19, 0.0f, 360.0f * prog, COL_GLOW_MAYBE);
    }
  }

  // Charge/low-battery badges intentionally omitted to keep canvas pure white
  if (nowMs < bannerUntil) {
    drawBannerRotated(STIR_PALETTES[stirPalette % STIR_PAL_COUNT].cols[0]);
  }

  canvas.pushSprite(0, 0);
}

// ============================================================
// PUDGY BUDDY MODE (PRESSURIZED SPRING-MASS RING + GOOGLY EYES)
// ============================================================
struct BuddySkinDef {
  const char *banner;
  const char *shortName;
  uint16_t    bodyCol;
  uint16_t    rimCol;
  uint16_t    bellyCol;
  uint16_t    bgTint;
};

const BuddySkinDef BUDDY_SKINS[BUDDY_COL_COUNT] = {
  {
    "BUDDY: SLIME", "SLIME",
    make565( 62, 232,  92),
    make565( 22, 142,  46),
    make565(132, 255, 148),
    make565(  5,  14,   8)
  },
  {
    "BUDDY: BUBBLEGUM", "PINK",
    make565(255,  96, 178),
    make565(178,  34, 108),
    make565(255, 172, 218),
    make565( 16,   6,  12)
  },
  {
    "BUDDY: CYAN", "CYAN",
    make565( 45, 215, 255),
    make565( 16, 118, 175),
    make565(145, 240, 255),
    make565(  4,  11,  18)
  },
  {
    "BUDDY: GOLD", "GOLD",
    make565(255, 198,  45),
    make565(184, 118,  14),
    make565(255, 232, 132),
    make565( 16,  11,   4)
  },
  {
    "BUDDY: LAVA", "LAVA",
    make565(255,  94,  38),
    make565(176,  32,  14),
    make565(255, 170,  96),
    make565( 16,   6,   4)
  }
};

bool          buddyInit           = false;
float         buddyVx[BUDDY_VERTS];
float         buddyVy[BUDDY_VERTS];
float         buddyX[BUDDY_VERTS];
float         buddyY[BUDDY_VERTS];
float         buddyCx             = BOUND_CX;
float         buddyCy             = BOUND_CY;
float         buddyPrevCx         = BOUND_CX;
float         buddyPrevCy         = BOUND_CY;
float         buddyVelCx          = 0.0f;
float         buddyVelCy          = 0.0f;
float         buddyEyeCx          = BOUND_CX;
float         buddyEyeCy          = BOUND_CY;
float         buddyEyeVx          = 0.0f;
float         buddyEyeVy          = 0.0f;
float         buddyPupilX[2]      = { 0.0f, 0.0f };
float         buddyPupilY[2]      = { 0.0f, 0.0f };
float         buddyPupilVx[2]     = { 0.0f, 0.0f };
float         buddyPupilVy[2]     = { 0.0f, 0.0f };
bool          buddyPoked          = false;
float         buddyBlinkTimer     = 2.6f;
float         buddyBlinkProg      = 0.0f;  // 0 = open, >0 animating blink
bool          buddyDoubleBlink    = false;
unsigned long buddySquintUntil    = 0;
unsigned long buddyShakeGuardUntil = 0;

const char *buddyColorName() {
  return BUDDY_SKINS[buddyColor % BUDDY_COL_COUNT].shortName;
}

void resetBuddyRing() {
  float dTheta = TWO_PI / (float)BUDDY_VERTS;
  for (int i = 0; i < BUDDY_VERTS; i++) {
    float a   = (float)i * dTheta;
    buddyX[i] = BOUND_CX + cosf(a) * BUDDY_REST_R;
    buddyY[i] = BOUND_CY + sinf(a) * BUDDY_REST_R;
    buddyVx[i] = 0.0f;
    buddyVy[i] = 0.0f;
  }
  buddyCx         = BOUND_CX;
  buddyCy         = BOUND_CY;
  buddyPrevCx     = BOUND_CX;
  buddyPrevCy     = BOUND_CY;
  buddyVelCx      = 0.0f;
  buddyVelCy      = 0.0f;
  buddyEyeCx      = BOUND_CX;
  buddyEyeCy      = BOUND_CY;
  buddyEyeVx      = 0.0f;
  buddyEyeVy      = 0.0f;
  buddyPupilX[0]  = 0.0f; buddyPupilY[0]  = 0.0f;
  buddyPupilX[1]  = 0.0f; buddyPupilY[1]  = 0.0f;
  buddyPupilVx[0] = 0.0f; buddyPupilVy[0] = 0.0f;
  buddyPupilVx[1] = 0.0f; buddyPupilVy[1] = 0.0f;
  buddyPoked      = false;
  buddyBlinkTimer = 2.4f;
  buddyBlinkProg  = 0.0f;
  buddyDoubleBlink = false;
  buddySquintUntil = 0;
  buddyInit       = true;
}

void enterBuddyMode() {
  resetBuddyRing();
  buddyShakeGuardUntil = millis() + 800UL;
}

void buddyPostTransition() {
  buddyShakeGuardUntil = millis() + 800UL;
}

void buddyCycleColor(int dir) {
  if (dir >= 0) buddyColor = (buddyColor + 1) % BUDDY_COL_COUNT;
  else          buddyColor = (buddyColor + BUDDY_COL_COUNT - 1) % BUDDY_COL_COUNT;
  saveSettingsToNVS();
  showBanner(BUDDY_SKINS[buddyColor].banner, 1150, BUDDY_COL_COUNT, buddyColor);
}

void buddyHopImpulse() {
  unsigned long now = millis();
  buddyShakeGuardUntil = now + 550UL;
  buddySquintUntil     = now + 480UL;

  // Give Buddy a lively jelly squish + rattle his googly pupils
  float kickAng = ((float)random(0, 360)) * DEG_TO_RAD;
  float kx      = cosf(kickAng) * 140.0f;
  float ky      = sinf(kickAng) * 140.0f;
  for (int i = 0; i < BUDDY_VERTS; i++) {
    float dx = buddyX[i] - buddyCx;
    float dy = buddyY[i] - buddyCy;
    float d  = fmaxf(1.0f, sqrtf(dx * dx + dy * dy));
    float mode2 = cosf(2.0f * (float)i * TWO_PI / (float)BUDDY_VERTS);
    buddyVx[i] += kx + (dx / d) * mode2 * 135.0f;
    buddyVy[i] += ky + (dy / d) * mode2 * 135.0f;
  }
  for (int e = 0; e < 2; e++) {
    float pa = ((float)random(0, 360)) * DEG_TO_RAD;
    buddyPupilVx[e] += cosf(pa) * 95.0f;
    buddyPupilVy[e] += sinf(pa) * 95.0f;
  }
}

void stepBuddy(float frameDt) {
  if (!buddyInit) resetBuddyRing();
  unsigned long now = millis();

  if (shakeEnergy >= SHAKE_TRIGGER && now >= buddyShakeGuardUntil) {
    buddyHopImpulse();
  }

  // Geometry constants for a 28-node pressurized jelly ring
  static const float dTheta    = TWO_PI / (float)BUDDY_VERTS;
  static const float restEdge1 = 2.0f * BUDDY_REST_R * sinf(0.5f * dTheta);
  static const float restEdge2 = 2.0f * BUDDY_REST_R * sinf(dTheta);
  static const float restArea  = 0.5f * (float)BUDDY_VERTS * BUDDY_REST_R * BUDDY_REST_R * sinf(dTheta);

  constexpr float kEdge1    = 265.0f;
  constexpr float kEdge2    = 72.0f;
  constexpr float kRadial   = 22.0f;
  constexpr float kPressure = 58.0f;
  constexpr float wallR     = BOUND_R - 2.0f;
  constexpr float wallRSq   = wallR * wallR;
  constexpr float maxSpd    = 520.0f;
  constexpr float maxSpdSq  = maxSpd * maxSpd;

  float subDt    = frameDt / (float)BUDDY_SUBSTEPS;
  bool  poking   = touchActive && !longPressFired && !secondTapHold;
  float pokeRSq  = BUDDY_POKE_R * BUDDY_POKE_R;
  bool  anyPoke  = false;

  for (int step = 0; step < BUDDY_SUBSTEPS; step++) {
    // 1. Compute centroid & signed polygon area
    float cx = 0.0f, cy = 0.0f;
    float signedArea = 0.0f;
    for (int i = 0; i < BUDDY_VERTS; i++) {
      int nxt = (i + 1) % BUDDY_VERTS;
      cx += buddyX[i];
      cy += buddyY[i];
      signedArea += (buddyX[i] * buddyY[nxt] - buddyX[nxt] * buddyY[i]);
    }
    cx /= (float)BUDDY_VERTS;
    cy /= (float)BUDDY_VERTS;
    signedArea *= 0.5f;

    float fx[BUDDY_VERTS];
    float fy[BUDDY_VERTS];

    // 2. Gravity (tilt flow) + gentle radial shape-keeping around centroid
    for (int i = 0; i < BUDDY_VERTS; i++) {
      fx[i] = gravX * 1.25f;
      fy[i] = gravY * 1.25f;

      float dx = buddyX[i] - cx;
      float dy = buddyY[i] - cy;
      float d  = sqrtf(dx * dx + dy * dy);
      if (d > 0.5f) {
        float diff = BUDDY_REST_R - d;
        fx[i] += (dx / d) * diff * kRadial;
        fy[i] += (dy / d) * diff * kRadial;
      }
    }

    // 3. Perimeter springs (1-hop) & bending springs (2-hop)
    for (int i = 0; i < BUDDY_VERTS; i++) {
      int j1 = (i + 1) % BUDDY_VERTS;
      float dx1 = buddyX[j1] - buddyX[i];
      float dy1 = buddyY[j1] - buddyY[i];
      float d1  = sqrtf(dx1 * dx1 + dy1 * dy1);
      if (d1 > 0.01f) {
        float f1 = (d1 - restEdge1) * kEdge1 / d1;
        fx[i]  += dx1 * f1; fy[i]  += dy1 * f1;
        fx[j1] -= dx1 * f1; fy[j1] -= dy1 * f1;
      }

      int j2 = (i + 2) % BUDDY_VERTS;
      float dx2 = buddyX[j2] - buddyX[i];
      float dy2 = buddyY[j2] - buddyY[i];
      float d2  = sqrtf(dx2 * dx2 + dy2 * dy2);
      if (d2 > 0.01f) {
        float f2 = (d2 - restEdge2) * kEdge2 / d2;
        fx[i]  += dx2 * f2; fy[i]  += dy2 * f2;
        fx[j2] -= dx2 * f2; fy[j2] -= dy2 * f2;
      }
    }

    // 4. Internal jelly pressure (area preservation -> bulging sides when squished!)
    float areaErr = (restArea - signedArea) / restArea;
    areaErr = constrain(areaErr, -0.65f, 1.35f);
    float press = areaErr * kPressure;

    for (int i = 0; i < BUDDY_VERTS; i++) {
      int nxt = (i + 1) % BUDDY_VERTS;
      float ex = buddyX[nxt] - buddyX[i];
      float ey = buddyY[nxt] - buddyY[i];
      // Outward normal for CW screen winding is (ey, -ex)
      float pxF =  ey * press;
      float pyF = -ex * press;
      fx[i]   += pxF; fy[i]   += pyF;
      fx[nxt] += pxF; fy[nxt] += pyF;
    }

    // 5. Integrate, apply finger poke repulsion & clamp against round glass wall
    for (int i = 0; i < BUDDY_VERTS; i++) {
      buddyVx[i] = (buddyVx[i] + fx[i] * subDt) * 0.986f;
      buddyVy[i] = (buddyVy[i] + fy[i] * subDt) * 0.986f;

      float spdSq = buddyVx[i] * buddyVx[i] + buddyVy[i] * buddyVy[i];
      if (spdSq > maxSpdSq) {
        float sc = maxSpd / sqrtf(spdSq);
        buddyVx[i] *= sc;
        buddyVy[i] *= sc;
      }

      buddyX[i] += buddyVx[i] * subDt;
      buddyY[i] += buddyVy[i] * subDt;

      // Finger poke pushes ring edges outward with squishy velocity transfer
      if (poking) {
        float pdx = buddyX[i] - touchX;
        float pdy = buddyY[i] - touchY;
        float pdSq = pdx * pdx + pdy * pdy;
        if (pdSq < pokeRSq) {
          anyPoke = true;
          float pd = (pdSq > 0.04f) ? sqrtf(pdSq) : 0.2f;
          float nx = pdx / pd;
          float ny = pdy / pd;
          buddyX[i]  = touchX + nx * BUDDY_POKE_R;
          buddyY[i]  = touchY + ny * BUDDY_POKE_R;
          buddyVx[i] = buddyVx[i] * 0.50f + touchVx * 0.45f + nx * 85.0f;
          buddyVy[i] = buddyVy[i] * 0.50f + touchVy * 0.45f + ny * 85.0f;
        }
      }

      // Circular outer wall collision with smooth slide & bounce
      float wx  = buddyX[i] - BOUND_CX;
      float wy  = buddyY[i] - BOUND_CY;
      float wSq = wx * wx + wy * wy;
      if (wSq > wallRSq) {
        float invW = 1.0f / sqrtf(wSq);
        float nx   = wx * invW;
        float ny   = wy * invW;
        buddyX[i]  = BOUND_CX + nx * wallR;
        buddyY[i]  = BOUND_CY + ny * wallR;

        float vn = buddyVx[i] * nx + buddyVy[i] * ny;
        if (vn > 0.0f) {
          buddyVx[i] -= 1.35f * vn * nx;
          buddyVy[i] -= 1.35f * vn * ny;
        }
        // Subtle tangential grip so he rolls/slumps naturally
        float tx = -ny;
        float ty =  nx;
        float vt = buddyVx[i] * tx + buddyVy[i] * ty;
        buddyVx[i] -= vt * 0.04f * tx;
        buddyVy[i] -= vt * 0.04f * ty;
      }
    }

    // Emergency self-healing guard if ever crushed near zero area
    if (signedArea < restArea * 0.18f) {
      for (int i = 0; i < BUDDY_VERTS; i++) {
        float a = (float)i * dTheta;
        buddyX[i] += (cx + cosf(a) * BUDDY_REST_R - buddyX[i]) * 0.25f;
        buddyY[i] += (cy + sinf(a) * BUDDY_REST_R - buddyY[i]) * 0.25f;
      }
    }
  }

  // Update body centroid & inertial acceleration for googly eye jiggle
  float newCx = 0.0f, newCy = 0.0f;
  for (int i = 0; i < BUDDY_VERTS; i++) {
    newCx += buddyX[i];
    newCy += buddyY[i];
  }
  newCx /= (float)BUDDY_VERTS;
  newCy /= (float)BUDDY_VERTS;

  float instVx  = (newCx - buddyPrevCx) / frameDt;
  float instVy  = (newCy - buddyPrevCy) / frameDt;
  float accelCx = (instVx - buddyVelCx) / frameDt;
  float accelCy = (instVy - buddyVelCy) / frameDt;
  buddyVelCx    = instVx;
  buddyVelCy    = instVy;
  buddyPrevCx   = newCx;
  buddyPrevCy   = newCy;
  buddyCx       = newCx;
  buddyCy       = newCy;

  // Detect poking directly inside his belly too
  if (poking) {
    float cdx = touchX - buddyCx;
    float cdy = touchY - buddyCy;
    if (cdx * cdx + cdy * cdy < (BUDDY_REST_R + 10.0f) * (BUDDY_REST_R + 10.0f)) {
      anyPoke = true;
      // Gently nudge whole body away if finger lands dead-center
      float fSpdSq = touchVx * touchVx + touchVy * touchVy;
      if (cdx * cdx + cdy * cdy < 18.0f * 18.0f && fSpdSq > 45000.0f) {
        buddySquintUntil = now + 260UL;
      }
    }
  }
  buddyPoked = anyPoke;

  // Spring-lagged face anchor rides smoothly inside Buddy's body
  float eyeAx = (buddyCx - buddyEyeCx) * 120.0f;
  float eyeAy = (buddyCy - buddyEyeCy) * 120.0f;
  buddyEyeVx  = (buddyEyeVx + eyeAx * frameDt) * 0.80f;
  buddyEyeVy  = (buddyEyeVy + eyeAy * frameDt) * 0.80f;
  buddyEyeCx += buddyEyeVx * frameDt;
  buddyEyeCy += buddyEyeVy * frameDt;

  float edx = buddyEyeCx - buddyCx;
  float edy = buddyEyeCy - buddyCy;
  float ed  = sqrtf(edx * edx + edy * edy);
  if (ed > 14.0f) {
    buddyEyeCx = buddyCx + (edx / ed) * 14.0f;
    buddyEyeCy = buddyCy + (edy / ed) * 14.0f;
  }

  // Upright basis vectors for eye placement
  float rad = dieAngleDeg * DEG_TO_RAD;
  float rx  =  cosf(rad);
  float ry  =  sinf(rad);
  float ux  =  sinf(rad);
  float uy  = -cosf(rad);

  constexpr float maxPupilOff = 4.6f;

  // Googly eye pupils: always look toward your finger when touching;
  // free gravity + inertial googly wobble when idle!
  for (int e = 0; e < 2; e++) {
    float side = (e == 0) ? -12.5f : 12.5f;
    float ex   = buddyEyeCx + rx * side + ux * 6.0f;
    float ey   = buddyEyeCy + ry * side + uy * 6.0f;

    if (touchActive) {
      float tdx = touchX - ex;
      float tdy = touchY - ey;
      float td  = sqrtf(tdx * tdx + tdy * tdy);
      float targetOff = (td > 2.0f) ? fminf(maxPupilOff, td * 0.16f) : 0.0f;
      float txOff = (td > 2.0f) ? (tdx / td) * targetOff : 0.0f;
      float tyOff = (td > 2.0f) ? (tdy / td) * targetOff : 0.0f;

      buddyPupilVx[e] = (buddyPupilVx[e] + (txOff - buddyPupilX[e]) * 260.0f * frameDt) * 0.72f;
      buddyPupilVy[e] = (buddyPupilVy[e] + (tyOff - buddyPupilY[e]) * 260.0f * frameDt) * 0.72f;
    } else {
      float pAx = (gravX * 0.045f) - constrain(accelCx, -900.0f, 900.0f) * 0.032f;
      float pAy = (gravY * 0.045f) - constrain(accelCy, -900.0f, 900.0f) * 0.032f;
      // Subtle centering drift so pupils stay expressive even when held flat
      pAx -= buddyPupilX[e] * 5.0f;
      pAy -= buddyPupilY[e] * 5.0f;

      buddyPupilVx[e] = (buddyPupilVx[e] + pAx * frameDt) * 0.90f;
      buddyPupilVy[e] = (buddyPupilVy[e] + pAy * frameDt) * 0.90f;
    }

    buddyPupilX[e] += buddyPupilVx[e] * frameDt;
    buddyPupilY[e] += buddyPupilVy[e] * frameDt;

    float pd = sqrtf(buddyPupilX[e] * buddyPupilX[e] + buddyPupilY[e] * buddyPupilY[e]);
    if (pd > maxPupilOff) {
      float nx = buddyPupilX[e] / pd;
      float ny = buddyPupilY[e] / pd;
      buddyPupilX[e] = nx * maxPupilOff;
      buddyPupilY[e] = ny * maxPupilOff;
      float vn = buddyPupilVx[e] * nx + buddyPupilVy[e] * ny;
      if (vn > 0.0f) {
        buddyPupilVx[e] -= 1.55f * vn * nx;
        buddyPupilVy[e] -= 1.55f * vn * ny;
      }
    }
  }

  // Natural randomized blinking (with occasional double-blinks)
  if (buddyBlinkProg > 0.0f) {
    buddyBlinkProg += frameDt * 6.2f;
    if (buddyBlinkProg >= 1.0f) {
      buddyBlinkProg = 0.0f;
      if (buddyDoubleBlink) {
        buddyDoubleBlink = false;
        buddyBlinkTimer  = 0.14f;
      } else {
        buddyBlinkTimer  = 2.3f + (float)random(0, 340) * 0.01f;
        buddyDoubleBlink = (random(0, 100) < 18);
      }
    }
  } else {
    buddyBlinkTimer -= frameDt;
    if (buddyBlinkTimer <= 0.0f) {
      buddyBlinkProg = 0.001f;
    }
  }
}

void drawBuddyFrame() {
  const BuddySkinDef &skin = BUDDY_SKINS[buddyColor % BUDDY_COL_COUNT];
  unsigned long nowMs = millis();

  canvas.fillSprite(skin.bgTint);
  canvas.drawCircle(120, 120, (int)BOUND_R + 2,
                    lerpColor565(skin.bgTint, skin.rimCol, 0.35f));

  int cxI = (int)lroundf(buddyCx);
  int cyI = (int)lroundf(buddyCy);

  // 1. Filled bouncy jelly polygon (outer body + soft inner belly highlight)
  for (int i = 0; i < BUDDY_VERTS; i++) {
    int nxt = (i + 1) % BUDDY_VERTS;
    int x0  = (int)lroundf(buddyX[i]);
    int y0  = (int)lroundf(buddyY[i]);
    int x1  = (int)lroundf(buddyX[nxt]);
    int y1  = (int)lroundf(buddyY[nxt]);
    canvas.fillTriangle(cxI, cyI, x0, y0, x1, y1, skin.bodyCol);
  }

  for (int i = 0; i < BUDDY_VERTS; i++) {
    int nxt = (i + 1) % BUDDY_VERTS;
    int ix0 = (int)lroundf(buddyCx + (buddyX[i]   - buddyCx) * 0.72f);
    int iy0 = (int)lroundf(buddyCy + (buddyY[i]   - buddyCy) * 0.72f);
    int ix1 = (int)lroundf(buddyCx + (buddyX[nxt] - buddyCx) * 0.72f);
    int iy1 = (int)lroundf(buddyCy + (buddyY[nxt] - buddyCy) * 0.72f);
    canvas.fillTriangle(cxI, cyI, ix0, iy0, ix1, iy1,
                        lerpColor565(skin.bodyCol, skin.bellyCol, 0.35f));
  }

  // 2. Crisp razor-sharp jelly outline
  for (int i = 0; i < BUDDY_VERTS; i++) {
    int nxt = (i + 1) % BUDDY_VERTS;
    drawThickLineCanvas(buddyX[i], buddyY[i], buddyX[nxt], buddyY[nxt], 1.5f, skin.rimCol);
  }

  // 3. Glossy top-left highlight blob (rotates with upright angle)
  float rad = dieAngleDeg * DEG_TO_RAD;
  float rx  =  cosf(rad);
  float ry  =  sinf(rad);
  float ux  =  sinf(rad);
  float uy  = -cosf(rad);

  int hx = (int)lroundf(buddyEyeCx - rx * 17.0f + ux * 24.0f);
  int hy = (int)lroundf(buddyEyeCy - ry * 17.0f + uy * 24.0f);
  canvas.fillCircle(hx, hy, 5, lerpColor565(skin.bellyCol, TFT_WHITE, 0.65f));
  int hx2 = (int)lroundf(buddyEyeCx - rx * 23.0f + ux * 17.0f);
  int hy2 = (int)lroundf(buddyEyeCy - ry * 23.0f + uy * 17.0f);
  canvas.fillCircle(hx2, hy2, 2, lerpColor565(skin.bellyCol, TFT_WHITE, 0.55f));

  // 4. Expressive mouth (surprised "o" when poked or shook, cute smile otherwise)
  bool squinting = (nowMs < buddySquintUntil);
  float mx = buddyEyeCx - ux * 12.0f;
  float my = buddyEyeCy - uy * 12.0f;

  if (buddyPoked || squinting) {
    canvas.fillCircle((int)lroundf(mx), (int)lroundf(my), 4, skin.rimCol);
    canvas.fillCircle((int)lroundf(mx), (int)lroundf(my), 2, TFT_BLACK);
  } else {
    float mlX = mx - rx * 6.0f + ux * 2.0f;
    float mlY = my - ry * 6.0f + uy * 2.0f;
    float mcX = mx - ux * 2.0f;
    float mcY = my - uy * 2.0f;
    float mrX = mx + rx * 6.0f + ux * 2.0f;
    float mrY = my + ry * 6.0f + uy * 2.0f;
    drawThickLineCanvas(mlX, mlY, mcX, mcY, 1.1f, skin.rimCol);
    drawThickLineCanvas(mcX, mcY, mrX, mrY, 1.1f, skin.rimCol);
  }

  // 5. Two blinking, finger-tracking googly eyes
  float eyeR = buddyPoked ? 11.0f : 9.8f;
  float blinkClosed = (buddyBlinkProg > 0.0f) ? sinf(buddyBlinkProg * PI) : 0.0f;

  for (int e = 0; e < 2; e++) {
    float side = (e == 0) ? -12.5f : 12.5f;
    float ex   = buddyEyeCx + rx * side + ux * 6.0f;
    float ey   = buddyEyeCy + ry * side + uy * 6.0f;
    int   exI  = (int)lroundf(ex);
    int   eyI  = (int)lroundf(ey);
    int   rI   = (int)lroundf(eyeR);

    if (squinting) {
      // Cute > < squint lines on shake or hard poke
      float dir = (e == 0) ? 1.0f : -1.0f;
      float tipX = ex + rx * (dir * 5.0f);
      float tipY = ey + ry * (dir * 5.0f);
      float topX = ex - rx * (dir * 4.5f) + ux * 5.0f;
      float topY = ey - ry * (dir * 4.5f) + uy * 5.0f;
      float botX = ex - rx * (dir * 4.5f) - ux * 5.0f;
      float botY = ey - ry * (dir * 4.5f) - uy * 5.0f;
      drawThickLineCanvas(topX, topY, tipX, tipY, 1.4f, TFT_BLACK);
      drawThickLineCanvas(tipX, tipY, botX, botY, 1.4f, TFT_BLACK);
      continue;
    }

    if (blinkClosed > 0.78f) {
      // Closed curved blink line
      float lx0 = ex - rx * (eyeR * 0.85f);
      float ly0 = ey - ry * (eyeR * 0.85f);
      float lx1 = ex + rx * (eyeR * 0.85f);
      float ly1 = ey + ry * (eyeR * 0.85f);
      drawThickLineCanvas(lx0, ly0, lx1, ly1, 1.3f, skin.rimCol);
      continue;
    }

    // White sclera + subtle dark rim
    canvas.fillCircle(exI, eyI, rI, TFT_WHITE);
    canvas.drawCircle(exI, eyI, rI, skin.rimCol);

    // Googly pupil + glossy catchlight
    int pxI = (int)lroundf(ex + buddyPupilX[e]);
    int pyI = (int)lroundf(ey + buddyPupilY[e]);
    canvas.fillCircle(pxI, pyI, 4, TFT_BLACK);
    canvas.fillCircle(pxI - 1, pyI - 1, 1, TFT_WHITE);

    // Animated upper eyelid sweep during mid-blink
    if (blinkClosed > 0.08f) {
      float lidDepth = blinkClosed * eyeR * 1.65f;
      float lx0 = ex - rx * eyeR + ux * (eyeR - lidDepth);
      float ly0 = ey - ry * eyeR + uy * (eyeR - lidDepth);
      float lx1 = ex + rx * eyeR + ux * (eyeR - lidDepth);
      float ly1 = ey + ry * eyeR + uy * (eyeR - lidDepth);
      float tx0 = ex - rx * eyeR + ux * (eyeR + 1.5f);
      float ty0 = ey - ry * eyeR + uy * (eyeR + 1.5f);
      float tx1 = ex + rx * eyeR + ux * (eyeR + 1.5f);
      float ty1 = ey + ry * eyeR + uy * (eyeR + 1.5f);
      canvas.fillTriangle((int)lroundf(tx0), (int)lroundf(ty0),
                          (int)lroundf(tx1), (int)lroundf(ty1),
                          (int)lroundf(lx1), (int)lroundf(ly1), skin.bodyCol);
      canvas.fillTriangle((int)lroundf(tx0), (int)lroundf(ty0),
                          (int)lroundf(lx1), (int)lroundf(ly1),
                          (int)lroundf(lx0), (int)lroundf(ly0), skin.bodyCol);
      drawThickLineCanvas(lx0, ly0, lx1, ly1, 1.0f, skin.rimCol);
    }
  }

  if (touchActive && secondTapHold && !diagTriggered) {
    unsigned long held = nowMs - tapStartMs;
    if (held >= 320) {
      float prog = (float)(held - 320) / (float)(DIAG_HOLD_MS - 320);
      if (prog > 1.0f) prog = 1.0f;
      canvas.fillArc((int)lroundf(touchX), (int)lroundf(touchY),
                     22, 19, 0.0f, 360.0f * prog, COL_GLOW_MAYBE);
    }
  }

  // Charge/low-battery badges intentionally omitted for a clean canvas
  if (nowMs < bannerUntil) {
    drawBannerRotated(skin.bodyCol);
  }

  canvas.pushSprite(0, 0);
}
// ============================================================
// SHARED 8-BALL / DICE STATE MACHINE (3-BEAT HEARTBEAT)
// ============================================================
void triggerShakeRoll(bool virtualImpulse) {
  unsigned long now = millis();
  ballState      = STATE_SHAKING;
  stateStartMs   = now;
  shakeHoldUntil = now + (virtualImpulse ? 850UL : 600UL);
  pulseEnv       = 0.0f;
  revealProg     = 0.0f;
  noteUserActivity();

  if (virtualImpulse) {
    float boost = (currentTheme == THEME_SPARKS) ? 1.35f : 1.0f;
    for (int i = 0; i < NUM_PARTICLES; i++) {
      float dx = px[i] - BOUND_CX;
      float dy = py[i] - BOUND_CY;
      float d  = sqrtf(dx * dx + dy * dy);
      if (d < 1.0f) d = 1.0f;
      float rx = dx / d;
      float ry = dy / d;
      float tx = -ry;
      float ty =  rx;
      float kick  = (float)random(160, 320) * boost;
      float swirl = (float)random(-260, 261) * boost;
      vx[i] += rx * kick + tx * swirl;
      vy[i] += ry * kick + ty * swirl;
    }
  }
}

void pickNextResult() {
  if (appMode == MODE_DICE) {
    if (currentDieType == DIE_2D6) {
      currentRollA = 1 + (int)(esp_random() % 6);
      currentRollB = 1 + (int)(esp_random() % 6);
      currentRoll  = currentRollA + currentRollB;
    } else {
      currentRollA = 0;
      currentRollB = 0;
      currentRoll  = 1 + (int)(esp_random() % DIE_SIDES[currentDieType]);
    }
    pushDiceHistory(currentDieType, (uint8_t)currentRoll,
                    (uint8_t)currentRollA, (uint8_t)currentRollB);
  } else {
    int nextIdx = (int)(esp_random() % ANSWERS_PER_PACK);
    if (nextIdx == currentAnswer) {
      nextIdx = (nextIdx + 1 + (int)(esp_random() % (ANSWERS_PER_PACK - 1))) % ANSWERS_PER_PACK;
    }
    currentAnswer = nextIdx;
  }
  totalRolls++;
  saveRollDataToNVS();
}

void updateEightBallState(float dt) {
  unsigned long now = millis();
  dieBobPhase += dt * 2.1f;

  if (ballState == STATE_SHAKING ||
      ballState == STATE_PULSING ||
      ballState == STATE_REVEALING) {
    noteUserActivity();
  }

  if (shakeEnergy >= SHAKE_TRIGGER) {
    if (ballState != STATE_SHAKING) {
      triggerShakeRoll(false);
    } else {
      shakeHoldUntil = now + 450UL;
    }
  }

  float prevRadius = dieRadius;

  if (ballState == STATE_IDLE_8) {
    pulseEnv   = 0.0f;
    dieRadius += (IDLE_8_R - dieRadius) * fminf(1.0f, dt * 8.0f);

  } else if (ballState == STATE_SHAKING) {
    pulseEnv   = 0.0f;
    dieRadius -= dt * 280.0f;
    if (dieRadius < 0.0f) dieRadius = 0.0f;

    if (now >= shakeHoldUntil && shakeEnergy < 0.18f) {
      pickNextResult();
      dieAngleDeg  = targetDieAngle;
      ballState    = STATE_PULSING;
      stateStartMs = now;
      pulseEnv     = 0.0f;
      revealProg   = 0.0f;
    }

  } else if (ballState == STATE_PULSING) {
    float elapsedSec = (float)(now - stateStartMs) * 0.001f;
    float accumSec   = 0.0f;
    bool  foundBeat  = false;

    for (int b = 0; b < PULSE_COUNT; b++) {
      float frac   = (PULSE_COUNT > 1) ? ((float)b / (float)(PULSE_COUNT - 1)) : 1.0f;
      float period = PULSE_START_PERIOD_SEC +
                     (PULSE_END_PERIOD_SEC - PULSE_START_PERIOD_SEC) * frac;

      if (elapsedSec < accumSec + period) {
        float u        = (elapsedSec - accumSec) / period;
        float strength = PULSE_MIN_STRENGTH +
                         (PULSE_MAX_STRENGTH - PULSE_MIN_STRENGTH) * frac;

        float d1  = (u - 0.20f) / 0.075f;
        float d2  = (u - 0.44f) / 0.065f;
        float lub = expf(-d1 * d1);
        float dub = 0.68f * expf(-d2 * d2);
        pulseEnv  = fminf(1.0f, lub + dub) * strength;

        float entryT    = fminf(1.0f, elapsedSec / 0.14f);
        float entryEase = 1.0f - (1.0f - entryT) * (1.0f - entryT);

        dieRadius = (PULSE_BASE_R + PULSE_AMP_R * pulseEnv) * entryEase;
        foundBeat = true;
        break;
      }
      accumSec += period;
    }

    if (!foundBeat) {
      pulseEnv     = 0.0f;
      ballState    = STATE_REVEALING;
      stateStartMs = now;
      revealProg   = 0.0f;
    }

  } else if (ballState == STATE_REVEALING) {
    constexpr float REVEAL_SEC = 0.48f;
    pulseEnv   = 0.0f;
    revealProg = (float)(now - stateStartMs) / (REVEAL_SEC * 1000.0f);

    if (revealProg >= 1.0f) {
      revealProg = 1.0f;
      ballState  = STATE_SHOWING;
      dieRadius  = DIE_TARGET_R;
    } else {
      float inv   = 1.0f - revealProg;
      float eased = 1.0f - inv * inv * inv;
      dieRadius   = PULSE_BASE_R + (DIE_TARGET_R - PULSE_BASE_R) * eased;
    }

  } else {
    pulseEnv  = 0.0f;
    dieRadius = DIE_TARGET_R;
  }

  dieExpandV = (dt > 0.0001f) ? (dieRadius - prevRadius) / dt : 0.0f;
  if (dieExpandV < 0.0f) dieExpandV = 0.0f;

  float targetX = BOUND_CX + sinf(dieBobPhase) * 1.8f
                  - constrain(gravX / GRAV_SCALE, -1.0f, 1.0f) * 2.5f;
  float targetY = BOUND_CY + cosf(dieBobPhase * 0.83f) * 1.8f
                  - constrain(gravY / GRAV_SCALE, -1.0f, 1.0f) * 2.5f;
  dieX += (targetX - dieX) * fminf(1.0f, dt * 5.0f);
  dieY += (targetY - dieY) * fminf(1.0f, dt * 5.0f);
}

// ============================================================
// CST816S TOUCH: HARDWARE WAKE RESET + HIGH-RESPONSE SWIPES
// ============================================================
void IRAM_ATTR onTouchISR() {
  touchIrqFlag = true;
}

bool configureTouchActive() {
  return i2cWriteByte(CST816S_ADDR, 0xFE, 0x01) &&
         i2cWriteByte(CST816S_ADDR, 0xFA, 0x70);
}

void resetAndConfigureTouch() {
  digitalWrite(PIN_TP_RST, LOW);
  delay(10);
  digitalWrite(PIN_TP_RST, HIGH);
  delay(50);

  for (int attempt = 0; attempt < 5; attempt++) {
    if (configureTouchActive()) break;
    delay(10);
  }
}

void initTouch() {
  pinMode(PIN_TP_RST, OUTPUT);
  pinMode(PIN_TP_INT, INPUT_PULLUP);
  resetAndConfigureTouch();

  uint8_t dummy[6];
  i2cReadBytes(CST816S_ADDR, 0x01, dummy, 6);
  touchIrqFlag = false;
  attachInterrupt(digitalPinToInterrupt(PIN_TP_INT), onTouchISR, FALLING);
}

void wakeTouchController(bool wokeByTouch) {
  bool ok = false;

  if (wokeByTouch) {
    ok = configureTouchActive();
  }

  if (!ok) {
    resetAndConfigureTouch();
  }

  uint8_t dummy[6];
  i2cReadBytes(CST816S_ADDR, 0x01, dummy, 6);
  touchIrqFlag = false;
  attachInterrupt(digitalPinToInterrupt(PIN_TP_INT), onTouchISR, FALLING);
}

void cycleAppMode(int dir) {
  uint8_t prevMode = appMode;
  if (dir >= 0) {
    appMode = (appMode + 1) % MODE_COUNT;
  } else {
    appMode = (appMode + MODE_COUNT - 1) % MODE_COUNT;
  }

  currentAnswer = -1;
  currentRoll   = 0;
  currentRollA  = 0;
  currentRollB  = 0;
  ballState     = STATE_IDLE_8;
  pulseEnv      = 0.0f;
  revealProg    = 0.0f;

  bool prevParticle = (prevMode == MODE_8BALL || prevMode == MODE_DICE);
  bool nextParticle = (appMode  == MODE_8BALL || appMode  == MODE_DICE);
  if (!prevParticle && nextParticle) {
    spawnParticles();
  }

  saveSettingsToNVS();

  if (appMode == MODE_MAZE) {
    if (!mazeGenerated || mazeWon) {
      startNewMaze(false);
    } else {
      mazeDying    = false;
      mazeKillTrap = -1;
      resetMazeTrail();
    }
  } else if (appMode == MODE_TEMPEST) {
    enterTempestMode();
  } else if (appMode == MODE_STIR) {
    enterStirMode();
  } else if (appMode == MODE_BUDDY) {
    enterBuddyMode();
  }

  // Launch 2-second Xbox-style "Flubber" plasma transition
  bannerUntil      = 0;
  modeTransActive  = true;
  modeTransStartMs = millis();
}

void cycleHorizontalOption(int dir) {
  if (appMode == MODE_STIR) {
    stirCyclePalette(dir);
    return;
  }

  if (appMode == MODE_BUDDY) {
    buddyCycleColor(dir);
    return;
  }

  if (appMode == MODE_TEMPEST) {
    tempestCycleDiff(dir);
    return;
  }

  if (appMode == MODE_MAZE) {
    if (dir >= 0) {
      mazeDiff = (mazeDiff + 1) % MAZE_DIFF_COUNT;
    } else {
      mazeDiff = (mazeDiff + MAZE_DIFF_COUNT - 1) % MAZE_DIFF_COUNT;
    }
    saveSettingsToNVS();
    startNewMaze(true);
    return;
  }

  currentAnswer = -1;
  currentRoll   = 0;
  currentRollA  = 0;
  currentRollB  = 0;
  ballState     = STATE_IDLE_8;
  pulseEnv      = 0.0f;
  revealProg    = 0.0f;

  if (appMode == MODE_DICE) {
    if (dir >= 0) {
      currentDieType = (currentDieType + 1) % DIE_COUNT;
    } else {
      currentDieType = (currentDieType + DIE_COUNT - 1) % DIE_COUNT;
    }
    saveSettingsToNVS();
    showBanner(DIE_BANNERS[currentDieType], 1250, DIE_COUNT, currentDieType);
  } else {
    if (dir >= 0) {
      currentPack = (currentPack + 1) % PACK_COUNT;
    } else {
      currentPack = (currentPack + PACK_COUNT - 1) % PACK_COUNT;
    }
    saveSettingsToNVS();
    showBanner(PACK_BANNERS[currentPack], 1300, PACK_COUNT, currentPack);
  }
}

void cycleTheme() {
  currentTheme = (currentTheme + 1) % THEME_COUNT;
  saveSettingsToNVS();
  showBanner(THEME_BANNERS[currentTheme], 1050);

  if (appMode == MODE_8BALL || appMode == MODE_DICE) {
    if (currentTheme == THEME_SPARKS) {
      resetTrails();
      for (int i = 0; i < NUM_PARTICLES; i++) {
        vx[i] += (float)random(-190, 191);
        vy[i] += (float)random(-190, 191);
      }
    } else if (currentTheme == THEME_NEON || currentTheme == THEME_SYNTH) {
      for (int i = 0; i < NUM_PARTICLES; i++) {
        vx[i] += (float)random(-70, 71);
        vy[i] += (float)random(-70, 71);
      }
    }
  }
}

void handleTouchRelease(unsigned long now) {
  touchActive = false;
  touchVx     = 0.0f;
  touchVy     = 0.0f;

  if (diagTriggered) {
    diagTriggered = false;
    secondTapHold = false;
    hasPrevTap    = false;
    return;
  }

  if (longPressFired) {
    longPressFired = false;
    secondTapHold  = false;
    hasPrevTap     = false;
    return;
  }

  float rawDx = touchX - (float)tapStartX;
  float rawDy = touchY - (float)tapStartY;
  unsigned long dur = now - tapStartMs;

  if (secondTapHold) {
    secondTapHold = false;
    hasPrevTap    = false;
    if (fabsf(rawDx) <= 22.0f && fabsf(rawDy) <= 22.0f && dur <= 320) {
      if (appMode == MODE_MAZE) {
        startNewMaze(false);
        showBanner("NEW MAZE", 950, MAZE_DIFF_COUNT, mazeDiff);
      } else if (appMode == MODE_TEMPEST) {
        tempestTapAction();
      } else if (appMode == MODE_STIR) {
        wipeStirPot(true);
      } else if (appMode == MODE_BUDDY) {
        buddyHopImpulse();
      } else {
        triggerShakeRoll(true);
      }
    }
    return;
  }

  // Project drag vector & start position into current upright reading frame
  float rad         = dieAngleDeg * DEG_TO_RAD;
  float cosA        = cosf(rad);
  float sinA        = sinf(rad);
  float localDx     =  rawDx * cosA + rawDy * sinA;
  float localDy     = -rawDx * sinA + rawDy * cosA;
  float sOffX       = (float)tapStartX - BOUND_CX;
  float sOffY       = (float)tapStartY - BOUND_CY;
  float startLocalX =  sOffX * cosA + sOffY * sinA;
  float startLocalY = -sOffX * sinA + sOffY * cosA;

  if (dur <= SWIPE_MAX_DUR_MS && now >= swipeCooldownEnd) {
    // Horizontal edge-to-edge flick -> cycle pack / die / diff / palette / Buddy color
    bool fromEdgeX = (localDx * startLocalX < 0.0f) &&
                     (fabsf(startLocalX) >= SWIPE_EDGE_OFFSET);
    if (fromEdgeX &&
        fabsf(localDx) >= SWIPE_MIN_PX &&
        fabsf(localDx) >= fabsf(localDy) * SWIPE_AXIS_RATIO) {
      hasPrevTap       = false;
      swipeCooldownEnd = now + 320;
      cycleHorizontalOption((localDx < 0.0f) ? 1 : -1);
      return;
    }

    // Vertical edge-to-edge flick -> cycle between all 6 modes
    bool fromEdgeY = (localDy * startLocalY < 0.0f) &&
                     (fabsf(startLocalY) >= SWIPE_EDGE_OFFSET);
    if (fromEdgeY &&
        fabsf(localDy) >= SWIPE_MIN_PX &&
        fabsf(localDy) >= fabsf(localDx) * SWIPE_AXIS_RATIO) {
      hasPrevTap       = false;
      swipeCooldownEnd = now + 350;
      cycleAppMode((localDy < 0.0f) ? 1 : -1);
      return;
    }
  }

  if (fabsf(rawDx) <= 22.0f && fabsf(rawDy) <= 22.0f && dur <= 320) {
    hasPrevTap = true;
    prevTapMs  = now;
    if (appMode == MODE_TEMPEST) {
      tempestTapAction();
    }
  }
}

void pollTouch() {
  unsigned long now = millis();

  // ---- DIAGNOSTICS SCREEN TOUCH HANDLER ----
  if (inDiagScreen) {
    bool shouldRead = touchIrqFlag ||
                      (digitalRead(PIN_TP_INT) == LOW) ||
                      (diagTouchActive && (now - diagTouchLastMs >= 15));

    if (shouldRead) {
      touchIrqFlag = false;
      uint8_t buf[6];
      if (i2cReadBytes(CST816S_ADDR, 0x01, buf, 6)) {
        uint8_t fingers = buf[1];
        if (fingers > 0) {
          if (now >= touchGuardUntil) {
            noteUserActivity();
            if (!diagTouchActive) {
              diagTouchActive = true;
              diagResetFired  = false;
              diagTouchDownMs = now;
            }
          }
          diagTouchLastMs = now;
        } else if (diagTouchActive) {
          diagTouchActive = false;
          if (!diagResetFired) {
            exitDiagnostics();
            return;
          }
        }
      }
    }

    if (diagTouchActive && !diagResetFired && (now - diagTouchDownMs >= 900)) {
      if (fabsf(latestTiltGx) < 0.015f && fabsf(latestTiltGy) < 0.015f) {
        levelBiasX = 0.0f;
        levelBiasY = 0.0f;
      } else {
        levelBiasX = constrain(latestTiltGx, -0.5f, 0.5f);
        levelBiasY = constrain(latestTiltGy, -0.5f, 0.5f);
      }
      saveLevelBiasToNVS();
      diagPeakG            = liveGLoad;
      rollHistCount        = 0;
      saveRollDataToNVS();
      diagResetFired       = true;
      diagLevelZeroed      = true;
      diagResetBannerUntil = now + 950UL;
      noteUserActivity();
    }

    if (diagTouchActive && (now - diagTouchLastMs > 120)) {
      diagTouchActive = false;
      if (!diagResetFired) {
        exitDiagnostics();
        return;
      }
    }
    return;
  }

  // ---- BOOT SPLASH SCREEN TOUCH HANDLER ----
  if (inSplashScreen) {
    bool shouldRead = touchIrqFlag || (digitalRead(PIN_TP_INT) == LOW);
    if (shouldRead) {
      touchIrqFlag = false;
      uint8_t buf[6];
      if (i2cReadBytes(CST816S_ADDR, 0x01, buf, 6)) {
        if (now >= touchGuardUntil && buf[1] > 0) {
          dismissSplashScreen();
          return;
        }
      }
    }
    return;
  }

  // ---- NORMAL 6-MODE TOUCH HANDLER ----
  bool shouldRead = touchIrqFlag ||
                    (digitalRead(PIN_TP_INT) == LOW) ||
                    (touchActive && (now - touchLastMs >= 10));

  if (shouldRead) {
    touchIrqFlag = false;
    uint8_t buf[6];
    if (i2cReadBytes(CST816S_ADDR, 0x01, buf, 6)) {
      if (now < touchGuardUntil) return;

      uint8_t fingers = buf[1];
      int16_t tx = (int16_t)(((buf[2] & 0x0F) << 8) | buf[3]);
      int16_t ty = (int16_t)(((buf[4] & 0x0F) << 8) | buf[5]);

      if (fingers > 0) {
        if (inChargeDock) {
          noteUserActivity();
          touchGuardUntil = now + 260UL;
          return;
        }
        noteUserActivity();
        if (!touchActive) {
          touchActive    = true;
          longPressFired = false;
          diagTriggered  = false;
          secondTapHold  = (hasPrevTap && (now - prevTapMs <= 380));
          tapStartX      = tx;
          tapStartY      = ty;
          tapStartMs     = now;
          touchX         = (float)tx;
          touchY         = (float)ty;
          touchVx        = 0.0f;
          touchVy        = 0.0f;
        } else {
          unsigned long dtMs = now - touchLastMs;
          if (dtMs < 4) dtMs = 4;
          float dtSec  = dtMs * 0.001f;
          float instVx = constrain(((float)tx - touchX) / dtSec, -550.0f, 550.0f);
          float instVy = constrain(((float)ty - touchY) / dtSec, -550.0f, 550.0f);
          touchVx += 0.55f * (instVx - touchVx);
          touchVy += 0.55f * (instVy - touchVy);
          touchX = (float)tx;
          touchY = (float)ty;

          if (secondTapHold &&
              (abs((int)lroundf(touchX) - (int)tapStartX) > 20 ||
               abs((int)lroundf(touchY) - (int)tapStartY) > 20)) {
            secondTapHold = false;
            hasPrevTap    = false;
          }
        }
        touchLastMs = now;
      } else if (touchActive) {
        // Capture final finger-lift coordinate so fast flicks aren't clipped short
        if ((tx > 0 || ty > 0) && tx < 240 && ty < 240) {
          touchX = (float)tx;
          touchY = (float)ty;
        }
        noteUserActivity();
        handleTouchRelease(now);
      }
    }
  }

  // Secret Tap-then-Hold (1.1s) -> open Diagnostics screen
  if (touchActive && secondTapHold && !diagTriggered &&
      (now - tapStartMs >= DIAG_HOLD_MS)) {
    diagTriggered = true;
    enterDiagnostics();
    return;
  }

  // Normal single Long-Press (0.7s) -> cycle ball behavior / theme (disabled in Stir & Buddy)
  if (appMode != MODE_STIR && appMode != MODE_BUDDY &&
      touchActive && !secondTapHold && !longPressFired &&
      (now - tapStartMs >= 700)) {
    int dx = abs((int)lroundf(touchX) - (int)tapStartX);
    int dy = abs((int)lroundf(touchY) - (int)tapStartY);
    if (dx <= 18 && dy <= 18) {
      longPressFired = true;
      cycleTheme();
    }
  }

  if (touchActive && (now - touchLastMs > 120)) {
    handleTouchRelease(now);
  }
}

// ============================================================
// POWER MANAGER: CHARGE DOCK, AUTO-DIM & REBOUND-SAFE SLEEP
// ============================================================
void enterLightSleep() {
  if (inDiagScreen) {
    exitDiagnostics();
  }
  modeTransActive = false;

  for (int b = (int)lastAppliedBright; b >= 0; b -= 6) {
    if (touchIrqFlag || digitalRead(PIN_TP_INT) == LOW) {
      noteUserActivity();
      return;
    }
    applyBrightness((uint8_t)b);
    delay(10);
  }
  applyBrightness(0);
  currentBright = 0.0f;

  tft.sleep();
  i2cWriteByte(qmiAddr, QMI_REG_CTRL2, 0x17);  // QMI8658 62.5 Hz low-power poll
  i2cWriteByte(CST816S_ADDR, 0xFE, 0x00);      // CST816S auto-sleep

  detachInterrupt(digitalPinToInterrupt(PIN_TP_INT));
  touchIrqFlag   = false;
  touchActive    = false;
  longPressFired = false;
  secondTapHold  = false;
  hasPrevTap     = false;

  float prevAx = 0.0f, prevAy = 0.0f, prevAz = 1.0f;
  readAccelG(prevAx, prevAy, prevAz);

  uint32_t sleepTicks        = 0;
  bool     batBaselineArmed  = false;
  float    settledBaseV      = 3.90f;
  float    prev1sBatV        = 3.90f;
  uint8_t  sleepLowBatCount  = 0;

  bool wokeByShake       = false;
  bool wokeByTouch       = false;
  bool wokeByCharge      = false;
  bool needLowBatLockout = false;

  while (!wokeByShake && !wokeByTouch && !wokeByCharge && !needLowBatLockout) {
    esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);
    esp_sleep_enable_timer_wakeup((uint64_t)SLEEP_POLL_MS * 1000ULL);

#if WAKE_ON_TOUCH
    if (digitalRead(PIN_TP_INT) == LOW) {
      wokeByTouch = true;
      break;
    }
    gpio_wakeup_enable((gpio_num_t)PIN_TP_INT, GPIO_INTR_LOW_LEVEL);
    esp_sleep_enable_gpio_wakeup();
#endif

    esp_light_sleep_start();

    esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();
#if WAKE_ON_TOUCH
    gpio_wakeup_disable((gpio_num_t)PIN_TP_INT);
    if (cause == ESP_SLEEP_WAKEUP_GPIO) {
      wokeByTouch = true;
      break;
    }
#endif

    sleepTicks++;

    float ax, ay, az;
    if (readAccelG(ax, ay, az)) {
      float totalG = sqrtf(ax * ax + ay * ay + az * az);
      float dynG   = fabsf(totalG - 1.0f);
      float ddx    = ax - prevAx;
      float ddy    = ay - prevAy;
      float ddz    = az - prevAz;
      float stepG  = sqrtf(ddx * ddx + ddy * ddy + ddz * ddz);

      prevAx = ax;
      prevAy = ay;
      prevAz = az;

      if (dynG >= WAKE_SHAKE_G || stepG >= WAKE_STEP_G) {
        wokeByShake = true;
        break;
      }
    }

    if (!batBaselineArmed) {
      if (sleepTicks >= 50) {
        settledBaseV     = readBatteryVoltsRaw();
        prev1sBatV       = settledBaseV;
        batBaselineArmed = true;
      }
    } else if ((sleepTicks % 10) == 0) {
      float vNow = readBatteryVoltsRaw();

      if ((vNow - prev1sBatV) >= UNPLUG_DROP_V || (vNow - settledBaseV) >= 0.20f) {
        batVoltsFast    = vNow;
        batVoltsSlow    = vNow;
        chargePeakVolts = vNow;
        trendRefVolts   = vNow;
        wokeByCharge    = true;
        break;
      }

      if (vNow <= LOW_BAT_CUTOFF_SLEEP_V) {
        sleepLowBatCount++;
        if (sleepLowBatCount >= 3) {
          needLowBatLockout = true;
          break;
        }
      } else {
        sleepLowBatCount = 0;
      }

      prev1sBatV    = vNow;
      settledBaseV += 0.02f * (vNow - settledBaseV);
    }
  }

  if (needLowBatLockout) {
    enterLowBatteryLockout(false);
    return;
  }

  i2cWriteByte(qmiAddr, QMI_REG_CTRL2, 0x15);
  wakeTouchController(wokeByTouch);
  tft.wakeup();

  unsigned long nowMs = millis();
  lastStepMicros     = micros();
  lastActivityMs     = nowMs;
  trendRefMs         = nowMs;
  batTransitionUntil = nowMs + BRIGHT_GUARD_MS;
  touchGuardUntil    = nowMs + (wokeByTouch ? 280UL : 80UL);
  idleRefInit        = false;
  shakeEnergy        = 0.0f;
  lowBatSinceMs      = 0;
  resetTrails();
  resetMazeTrail();

  if (wokeByCharge) {
    isCharging = true;
    showBanner("CHARGING", 1200);
  } else if (wokeByShake) {
    if (appMode == MODE_MAZE) {
      startNewMaze(false);
      showBanner("NEW MAZE", 950, MAZE_DIFF_COUNT, mazeDiff);
    } else if (appMode == MODE_TEMPEST) {
      tempestPostTransition();
    } else if (appMode == MODE_STIR) {
      wipeStirPot(false);
      stirPostTransition();
    } else if (appMode == MODE_BUDDY) {
      buddyPostTransition();
      buddyHopImpulse();
    } else {
      triggerShakeRoll(true);
    }
  }
}

void updatePowerManagement(float dt) {
  unsigned long idleMs = millis() - lastActivityMs;

  if (isCharging) {
    if (inDiagScreen || inSplashScreen) {
      currentBright = fminf((float)BRIGHT_ACTIVE, currentBright + 520.0f * dt);
      applyBrightness((uint8_t)lroundf(currentBright));
      return;
    }

    bool wantDock = (idleMs >= IDLE_DIM_MS);
    if (wantDock && !inChargeDock) {
      lastSlowDrawMs = 0;
    }
    inChargeDock = wantDock;

    float targetBright = inChargeDock ? (float)BRIGHT_CHARGE_DOCK : (float)BRIGHT_ACTIVE;
    float rampRate     = (targetBright > currentBright) ? 520.0f : 220.0f;
    float step         = rampRate * dt;

    if (currentBright < targetBright) {
      currentBright = fminf(targetBright, currentBright + step);
    } else if (currentBright > targetBright) {
      currentBright = fmaxf(targetBright, currentBright - step);
    }
    applyBrightness((uint8_t)lroundf(currentBright));
    return;
  }

  inChargeDock = false;

  if (idleMs >= IDLE_SLEEP_MS) {
    enterLightSleep();
    return;
  }

  float targetBright = (idleMs >= IDLE_DIM_MS)
                       ? (float)BRIGHT_DIM
                       : (float)BRIGHT_ACTIVE;

  float rampRate = (targetBright > currentBright) ? 520.0f : 260.0f;
  float step     = rampRate * dt;

  if (currentBright < targetBright) {
    currentBright = fminf(targetBright, currentBright + step);
  } else if (currentBright > targetBright) {
    currentBright = fmaxf(targetBright, currentBright - step);
  }

  applyBrightness((uint8_t)lroundf(currentBright));
}

// ============================================================
// PARTICLE SPAWN & MULTI-BEHAVIOR SPATIAL-HASH SOLVER
// ============================================================
void spawnParticles() {
  int count = 0;
  constexpr float SPACING  = PARTICLE_D + 3.0f;
  constexpr float MIN_R_SQ = (IDLE_8_R + 7.0f) * (IDLE_8_R + 7.0f);
  constexpr float MAX_R_SQ = 106.0f * 106.0f;

  for (int row = -12; row <= 12 && count < NUM_PARTICLES; row++) {
    float y    = BOUND_CY + row * SPACING;
    float xOff = (row & 1) ? (SPACING * 0.5f) : 0.0f;
    for (int col = -12; col <= 12 && count < NUM_PARTICLES; col++) {
      float x  = BOUND_CX + col * SPACING + xOff;
      float dx = x - BOUND_CX;
      float dy = y - BOUND_CY;
      float d2 = dx * dx + dy * dy;
      if (d2 > MIN_R_SQ && d2 < MAX_R_SQ) {
        px[count]     = x;
        py[count]     = y;
        vx[count]     = (float)random(-70, 71);
        vy[count]     = (float)random(-70, 71);
        pShade[count] = (uint8_t)random(0, 8);
        count++;
      }
    }
  }

  while (count < NUM_PARTICLES) {
    float ang     = (float)count * 2.39996f;
    px[count]     = BOUND_CX + cosf(ang) * 86.0f;
    py[count]     = BOUND_CY + sinf(ang) * 86.0f;
    vx[count]     = (float)random(-70, 71);
    vy[count]     = (float)random(-70, 71);
    pShade[count] = (uint8_t)random(0, 8);
    count++;
  }

  resetTrails();
}

void stepPhysics(float frameDt) {
  float damping, restitution, friction, wallBounce, wallFriction, stiffness, viscosity, maxSpd;
  bool  sandSleep = false;

  if (currentTheme == THEME_CLASSIC) {
    damping      = 0.997f;
    restitution  = 0.14f;
    friction     = 0.015f;
    wallBounce   = 0.25f;
    wallFriction = 0.02f;
    stiffness    = 0.44f;
    viscosity    = 0.035f;
    maxSpd       = 460.0f;
  } else if (currentTheme == THEME_SAND) {
    damping      = 0.985f;
    restitution  = 0.02f;
    friction     = 0.50f;
    wallBounce   = 0.04f;
    wallFriction = 0.32f;
    stiffness    = 0.49f;
    viscosity    = 0.0f;
    maxSpd       = 440.0f;
    sandSleep    = true;
  } else if (currentTheme == THEME_SPARKS) {
    damping      = 0.9992f;
    restitution  = 0.90f;
    friction     = 0.0f;
    wallBounce   = 0.92f;
    wallFriction = 0.0f;
    stiffness    = 0.50f;
    viscosity    = 0.0f;
    maxSpd       = 580.0f;
  } else {
    damping      = 0.9985f;
    restitution  = 0.85f;
    friction     = 0.0f;
    wallBounce   = 0.88f;
    wallFriction = 0.0f;
    stiffness    = 0.50f;
    viscosity    = 0.0f;
    maxSpd       = 500.0f;
  }

  float subDt     = frameDt / (float)SUBSTEPS;
  float minDistSq = PARTICLE_D * PARTICLE_D;
  float maxRSq    = MAX_CENTER_R * MAX_CENTER_R;
  float maxSpdSq  = maxSpd * maxSpd;
  float touchSumR = TOUCH_RADIUS + PARTICLE_R;
  float touchRSq  = touchSumR * touchSumR;

  bool  dieSolid  = (dieRadius > 2.0f);
  float dieSumR   = dieRadius + PARTICLE_R;
  float dieSumRSq = dieSumR * dieSumR;

  for (int s = 0; s < SUBSTEPS; s++) {
    for (int i = 0; i < NUM_PARTICLES; i++) {
      vx[i] = (vx[i] + gravX * subDt) * damping;
      vy[i] = (vy[i] + gravY * subDt) * damping;

      float spdSq = vx[i] * vx[i] + vy[i] * vy[i];
      if (spdSq > maxSpdSq) {
        float scale = maxSpd / sqrtf(spdSq);
        vx[i] *= scale;
        vy[i] *= scale;
      } else if (sandSleep && spdSq < 16.0f) {
        vx[i] *= 0.80f;
        vy[i] *= 0.80f;
      }

      px[i] += vx[i] * subDt;
      py[i] += vy[i] * subDt;

      if (touchActive && !longPressFired && !secondTapHold) {
        float tdx  = px[i] - touchX;
        float tdy  = py[i] - touchY;
        float tdSq = tdx * tdx + tdy * tdy;
        if (tdSq < touchRSq) {
          float td = (tdSq > 0.01f) ? sqrtf(tdSq) : 0.1f;
          float nx = tdx / td;
          float ny = tdy / td;
          px[i] = touchX + nx * touchSumR;
          py[i] = touchY + ny * touchSumR;
          float kick = (currentTheme == THEME_SPARKS) ? 95.0f : 60.0f;
          vx[i] = vx[i] * 0.45f + touchVx * 0.70f + nx * kick;
          vy[i] = vy[i] * 0.45f + touchVy * 0.70f + ny * kick;
        }
      }
    }

    memset(gridHead, -1, sizeof(gridHead));
    for (int i = 0; i < NUM_PARTICLES; i++) {
      int cx = (int)(px[i] * (1.0f / CELL_SIZE));
      int cy = (int)(py[i] * (1.0f / CELL_SIZE));
      if (cx < 0) cx = 0; else if (cx >= GRID_W) cx = GRID_W - 1;
      if (cy < 0) cy = 0; else if (cy >= GRID_H) cy = GRID_H - 1;
      int cell = cy * GRID_W + cx;
      gridNext[i] = gridHead[cell];
      gridHead[cell] = (int16_t)i;
    }

    for (int i = 0; i < NUM_PARTICLES; i++) {
      int cx = (int)(px[i] * (1.0f / CELL_SIZE));
      int cy = (int)(py[i] * (1.0f / CELL_SIZE));
      if (cx < 0) cx = 0; else if (cx >= GRID_W) cx = GRID_W - 1;
      if (cy < 0) cy = 0; else if (cy >= GRID_H) cy = GRID_H - 1;

      int xMin = (cx > 0) ? cx - 1 : 0;
      int xMax = (cx < GRID_W - 1) ? cx + 1 : GRID_W - 1;
      int yMin = (cy > 0) ? cy - 1 : 0;
      int yMax = (cy < GRID_H - 1) ? cy + 1 : GRID_H - 1;

      for (int nyCell = yMin; nyCell <= yMax; nyCell++) {
        int rowBase = nyCell * GRID_W;
        for (int nxCell = xMin; nxCell <= xMax; nxCell++) {
          int16_t j = gridHead[rowBase + nxCell];
          while (j != -1) {
            if (j > i) {
              float rx = px[j] - px[i];
              float ry = py[j] - py[i];
              float distSq = rx * rx + ry * ry;

              if (distSq < minDistSq) {
                float dist, nx, ny;
                if (distSq < 0.0004f) {
                  dist = 0.02f;
                  nx   = (i & 1) ? 1.0f : -1.0f;
                  ny   = 0.0f;
                } else {
                  dist = sqrtf(distSq);
                  float invD = 1.0f / dist;
                  nx = rx * invD;
                  ny = ry * invD;
                }

                float push = (PARTICLE_D - dist) * stiffness;
                px[i] -= nx * push;
                py[i] -= ny * push;
                px[j] += nx * push;
                py[j] += ny * push;

                float rvx = vx[j] - vx[i];
                float rvy = vy[j] - vy[i];
                float vn  = rvx * nx + rvy * ny;
                if (vn < 0.0f) {
                  float jn = -(1.0f + restitution) * vn * 0.5f;
                  vx[i] -= jn * nx;
                  vy[i] -= jn * ny;
                  vx[j] += jn * nx;
                  vy[j] += jn * ny;

                  if (friction > 0.0f) {
                    float tx = -ny;
                    float ty =  nx;
                    float vt = rvx * tx + rvy * ty;
                    float jt = -vt * 0.5f * friction;
                    vx[i] -= jt * tx;
                    vy[i] -= jt * ty;
                    vx[j] += jt * tx;
                    vy[j] += jt * ty;
                  }
                }

                if (viscosity > 0.0f) {
                  float blendX = (vx[j] - vx[i]) * viscosity;
                  float blendY = (vy[j] - vy[i]) * viscosity;
                  vx[i] += blendX;
                  vy[i] += blendY;
                  vx[j] -= blendX;
                  vy[j] -= blendY;
                }
              }
            }
            j = gridNext[j];
          }
        }
      }
    }

    for (int i = 0; i < NUM_PARTICLES; i++) {
      if (dieSolid) {
        float ddx = px[i] - dieX;
        float ddy = py[i] - dieY;
        float ddSq = ddx * ddx + ddy * ddy;
        if (ddSq < dieSumRSq) {
          float nx, ny;
          if (ddSq < 0.01f) {
            float ang = i * 2.39996f;
            nx = cosf(ang);
            ny = sinf(ang);
          } else {
            float invD = 1.0f / sqrtf(ddSq);
            nx = ddx * invD;
            ny = ddy * invD;
          }

          px[i] = dieX + nx * dieSumR;
          py[i] = dieY + ny * dieSumR;

          float vn = vx[i] * nx + vy[i] * ny;
          if (vn < dieExpandV) {
            float expandMult = (currentTheme == THEME_SPARKS) ? 1.45f : 1.15f;
            float targetVn   = (vn < 0.0f) ? (-vn * wallBounce + dieExpandV * expandMult)
                                           : (dieExpandV * expandMult);
            float dv = targetVn - vn;
            vx[i] += dv * nx;
            vy[i] += dv * ny;
          }
          if (wallFriction > 0.0f) {
            float tx = -ny;
            float ty =  nx;
            float vt = vx[i] * tx + vy[i] * ty;
            vx[i] -= vt * wallFriction * tx;
            vy[i] -= vt * wallFriction * ty;
          }
        }
      }

      float dx = px[i] - BOUND_CX;
      float dy = py[i] - BOUND_CY;
      float distSq = dx * dx + dy * dy;
      if (distSq > maxRSq) {
        float invD = 1.0f / sqrtf(distSq);
        float nx   = dx * invD;
        float ny   = dy * invD;

        px[i] = BOUND_CX + nx * MAX_CENTER_R;
        py[i] = BOUND_CY + ny * MAX_CENTER_R;

        float vn = vx[i] * nx + vy[i] * ny;
        if (vn > 0.0f) {
          vx[i] -= (1.0f + wallBounce) * vn * nx;
          vy[i] -= (1.0f + wallBounce) * vn * ny;
        }
        if (wallFriction > 0.0f) {
          float tx = -ny;
          float ty =  nx;
          float vt = vx[i] * tx + vy[i] * ty;
          vx[i] -= vt * wallFriction * tx;
          vy[i] -= vt * wallFriction * ty;
        }
      }
    }
  }
}

// ============================================================
// RENDERING: DIAGNOSTICS SCREEN WITH DICE LOG, MAZE & TEMPEST
// ============================================================
void drawDiagRollRow(int startIdx, int count, int yPos) {
  char line[40] = "";
  int  pos      = 0;
  for (int i = 0; i < count; i++) {
    const DiceHistoryEntry &e = rollHistory[startIdx + i];
    if (e.dieType >= DIE_COUNT) continue;
    int n = snprintf(line + pos, sizeof(line) - pos, "%s%s:%u",
                     (i > 0) ? "  " : "", DIE_LABELS[e.dieType],
                     (unsigned int)e.total);
    if (n > 0 && pos + n < (int)sizeof(line)) pos += n;
  }
  canvas.drawString(line, 120, yPos);
}

void drawDiagnosticsScreen() {
  uint8_t wantRot = computeSnapRotation();
  if (wantRot != diagTftRot) {
    diagTftRot = wantRot;
    tft.setRotation(diagTftRot);
  }

  canvas.fillSprite(COL_DIAG_BG);
  canvas.drawCircle(120, 120, 116, COL_GLOW_MAYBE);
  canvas.drawCircle(120, 120, 115, lerpColor565(COL_DIAG_BG, COL_GLOW_MAYBE, 0.35f));

  canvas.setFont(&fonts::Font0);
  canvas.setTextDatum(MC_DATUM);
  canvas.setTextSize(1);

  canvas.setTextColor(COL_GLOW_MAYBE);
  canvas.drawString("SYSTEM STATS", 120, 20);

  // Power & temperature block
  char buf[40];
  if (isCharging) {
    canvas.setTextColor(COL_GLOW_YES);
    snprintf(buf, sizeof(buf), "BAT %.2fV  %s",
             batVoltsFast, (batVoltsFast >= CHARGE_CV_V) ? "CV" : "CHG");
  } else {
    int pct = estimateBatteryPercentUnplugged(batVoltsFast);
    uint16_t batCol = COL_GLOW_YES;
    if (batVoltsSlow <= LOW_BAT_WARN_V) batCol = COL_GLOW_NO;
    else if (pct <= 40)                 batCol = COL_CHG_AMBER;
    canvas.setTextColor(batCol);
    snprintf(buf, sizeof(buf), "BAT %.2fV %3d%% DIS", batVoltsFast, pct);
  }
  canvas.drawString(buf, 120, 34);

  int dvMv = (int)lroundf((batVoltsFast - batVoltsSlow) * 1000.0f);
  snprintf(buf, sizeof(buf), "dV:%+04dmV  TMP:%.1fC", dvMv, boardTempC);
  canvas.setTextColor(TFT_LIGHTGREY);
  canvas.drawString(buf, 120, 47);

  canvas.drawFastHLine(36, 56, 168, TFT_DARKGREY);

  // IMU telemetry block
  snprintf(buf, sizeof(buf), "ACC %+5.2f %+5.2f %+5.2f", rawAxG, rawAyG, rawAzG);
  canvas.setTextColor(TFT_WHITE);
  canvas.drawString(buf, 120, 66);

  snprintf(buf, sizeof(buf), "G:%.2f PK:%.2f SHK:%.2f",
           liveGLoad, diagPeakG, shakeEnergy);
  canvas.setTextColor((liveGLoad >= 1.8f) ? COL_CHG_AMBER : TFT_LIGHTGREY);
  canvas.drawString(buf, 120, 79);

  snprintf(buf, sizeof(buf), "TILT:%+04d  SWAP:%s",
           (int)lroundf(dieAngleDeg), SWAP_XY_GRAVITY ? "ON" : "OFF");
  canvas.setTextColor(COL_DIAG_DIM);
  canvas.drawString(buf, 120, 92);

  snprintf(buf, sizeof(buf), "BIAS X:%+04d Y:%+04d",
           (int)lroundf(levelBiasX * 1000.0f),
           (int)lroundf(levelBiasY * 1000.0f));
  canvas.setTextColor(COL_DIAG_DIM);
  canvas.drawString(buf, 120, 99);

  canvas.drawFastHLine(18, 106, 204, TFT_DARKGREY);

  // Active mode & system block
  if (appMode == MODE_STIR) {
    snprintf(buf, sizeof(buf), "STIR:%s  HEAL:%.1fs", stirPaletteName(), STIR_HEAL_SEC);
  } else if (appMode == MODE_BUDDY) {
    snprintf(buf, sizeof(buf), "BUDDY:%s  RING:%d", buddyColorName(), BUDDY_VERTS);
  } else if (appMode == MODE_TEMPEST) {
    snprintf(buf, sizeof(buf), "TMPST:%s HI:%lu",
             tempestDiffName(), (unsigned long)tempestHighScore);
  } else if (appMode == MODE_MAZE) {
    snprintf(buf, sizeof(buf), "MAZE:%s  THM:%s",
             MAZE_CONFIGS[mazeDiff].shortName, THEME_SHORT_NAMES[currentTheme]);
  } else if (appMode == MODE_DICE) {
    snprintf(buf, sizeof(buf), "DICE:%s  THM:%s",
             DIE_LABELS[currentDieType], THEME_SHORT_NAMES[currentTheme]);
  } else {
    snprintf(buf, sizeof(buf), "PK:%s  THM:%s",
             PACK_BADGE_LABELS[currentPack], THEME_SHORT_NAMES[currentTheme]);
  }
  canvas.setTextColor(COL_GLOW_IDLE);
  canvas.drawString(buf, 120, 111);

  unsigned int  freeKb   = (unsigned int)(ESP.getFreeHeap() / 1024UL);
  unsigned long totalSec = millis() / 1000UL;
  unsigned long mins     = (totalSec / 60UL) % 100UL;
  unsigned long secs     = totalSec % 60UL;
  snprintf(buf, sizeof(buf), "FPS:%-2u RAM:%uK UP:%02lu:%02lu",
           (unsigned int)simFps, freeKb, mins, secs);
  canvas.setTextColor(TFT_WHITE);
  canvas.drawString(buf, 120, 124);

  canvas.drawFastHLine(18, 133, 204, TFT_DARKGREY);

  // Persistent dice roll history & maze clears block
  snprintf(buf, sizeof(buf), "LOG (R:%lu M:%lu)",
           (unsigned long)totalRolls, (unsigned long)mazesSolved);
  canvas.setTextColor(COL_GLOW_MAYBE);
  canvas.drawString(buf, 120, 143);

  if (rollHistCount == 0) {
    canvas.setTextColor(COL_DIAG_DIM);
    canvas.drawString("NO DICE ROLLS YET", 120, 163);
  } else {
    int row1Cnt = min((int)rollHistCount, 3);
    canvas.setTextColor(TFT_WHITE);
    drawDiagRollRow(0, row1Cnt, 157);

    if (rollHistCount > 3) {
      int row2Cnt = min((int)rollHistCount - 3, 3);
      canvas.setTextColor(TFT_LIGHTGREY);
      drawDiagRollRow(3, row2Cnt, 171);
    }
  }

  // Footer pill
  if (millis() < diagResetBannerUntil) {
    canvas.fillRoundRect(50, 186, 140, 18, 5, TFT_BLACK);
    canvas.drawRoundRect(50, 186, 140, 18, 5, COL_GLOW_YES);
    canvas.setTextColor(COL_GLOW_YES);
    canvas.drawString("LVL ZERO & RST", 120, 195);
  } else {
    diagLevelZeroed = false;
    canvas.fillRoundRect(58, 186, 124, 18, 5, TFT_BLACK);
    canvas.drawRoundRect(58, 186, 124, 18, 5, TFT_DARKGREY);
    canvas.setTextColor(COL_DIAG_DIM);
    canvas.drawString("TAP:EXIT  HOLD:LVL+RST", 120, 195);
  }

  canvas.pushSprite(0, 0);
}

// ============================================================
// RENDERING: 10 POLYHEDRAL DICE SHAPES, 8-BALL & CHARGING UI
// ============================================================
void drawLightningBoltOnDie(int cx, int cy, int halfH, uint16_t col) {
  int halfW = max(3, halfH / 2);
  dieSprite.fillTriangle(cx + 1, cy - halfH,
                         cx - halfW, cy + 1,
                         cx + 1, cy + 1, col);
  dieSprite.fillTriangle(cx - 1, cy - 1,
                         cx + halfW, cy - 1,
                         cx - 1, cy + halfH, col);
}

void drawTriAnswerLine(const char *txt, int cy, bool singleWord) {
  dieSprite.setTextDatum(MC_DATUM);

  if (singleWord) {
    dieSprite.setFont(&fonts::Font4);
    dieSprite.setTextSize(1);
    dieSprite.drawString(txt, DIE_SPRITE_HALF, cy);
    return;
  }

  float dyBot  = (float)(cy - DIE_SPRITE_HALF) + 6.5f;
  float availW = 1.1547f * (TRI_RADIUS - dyBot) - 10.0f;

  dieSprite.setFont(&fonts::Font2);
  dieSprite.setTextSize(1);
  if ((float)dieSprite.textWidth(txt) <= availW) {
    dieSprite.drawString(txt, DIE_SPRITE_HALF, cy);
    return;
  }

  dieSprite.setFont(&fonts::DejaVu12);
  if ((float)dieSprite.textWidth(txt) <= availW) {
    dieSprite.drawString(txt, DIE_SPRITE_HALF, cy);
    return;
  }

  dieSprite.setFont(&fonts::Font0);
  dieSprite.drawString(txt, DIE_SPRITE_HALF, cy);
}

void drawConvexPolyOutline(const int *vx, const int *vy, int n, uint16_t col) {
  for (int i = 0; i < n; i++) {
    int nxt = (i + 1) % n;
    dieSprite.drawLine(vx[i], vy[i], vx[nxt], vy[nxt], col);
  }
}

void fillConvexPoly(const int *vx, const int *vy, int n, uint16_t col) {
  for (int i = 1; i < n - 1; i++) {
    dieSprite.fillTriangle(vx[0], vy[0], vx[i], vy[i], vx[i + 1], vy[i + 1], col);
  }
}

void drawDicePolygon(uint8_t dieType, float r, uint16_t fillCol,
                     uint16_t rimCol, uint16_t facetCol,
                     bool doFill, bool boldRim) {
  const int H = DIE_SPRITE_HALF;

  if (dieType == DIE_D2) {
    int rOut = (int)lroundf(r * 0.92f);
    int rIn  = (int)lroundf(r * 0.78f);

    if (doFill) {
      dieSprite.fillCircle(H, H, rOut, fillCol);
      dieSprite.drawCircle(H, H, rIn, facetCol);
      for (int i = 0; i < 8; i++) {
        float a  = (45.0f * (float)i) * DEG_TO_RAD;
        int   x1 = H + (int)lroundf(cosf(a) * (float)rIn);
        int   y1 = H + (int)lroundf(sinf(a) * (float)rIn);
        int   x2 = H + (int)lroundf(cosf(a) * (float)rOut);
        int   y2 = H + (int)lroundf(sinf(a) * (float)rOut);
        dieSprite.drawLine(x1, y1, x2, y2, facetCol);
      }
    }

    dieSprite.drawCircle(H, H, rOut, rimCol);
    if (boldRim && rOut > 2) {
      dieSprite.drawCircle(H, H, rOut - 1, rimCol);
    }
    return;
  }

  if (dieType == DIE_D3) {
    static constexpr float ANG[6] = { -108.0f, -72.0f, 12.0f, 48.0f, 132.0f, 168.0f };
    int vx[6], vy[6];
    for (int i = 0; i < 6; i++) {
      float a = ANG[i] * DEG_TO_RAD;
      vx[i] = H + (int)lroundf(cosf(a) * r);
      vy[i] = H + (int)lroundf(sinf(a) * r);
    }

    if (doFill) {
      fillConvexPoly(vx, vy, 6, fillCol);
      float rIn = r * 0.82f;
      int ix[6], iy[6];
      for (int i = 0; i < 6; i++) {
        float a = ANG[i] * DEG_TO_RAD;
        ix[i] = H + (int)lroundf(cosf(a) * rIn);
        iy[i] = H + (int)lroundf(sinf(a) * rIn);
        dieSprite.drawLine(vx[i], vy[i], ix[i], iy[i], facetCol);
      }
      drawConvexPolyOutline(ix, iy, 6, facetCol);
    }

    drawConvexPolyOutline(vx, vy, 6, rimCol);
    if (boldRim) {
      float rB = r - 1.5f;
      int bx[6], by[6];
      for (int i = 0; i < 6; i++) {
        float a = ANG[i] * DEG_TO_RAD;
        bx[i] = H + (int)lroundf(cosf(a) * rB);
        by[i] = H + (int)lroundf(sinf(a) * rB);
      }
      drawConvexPolyOutline(bx, by, 6, rimCol);
    }
    return;
  }

  if (dieType == DIE_D4) {
    float cyShift = r * 0.17f;
    float rTri    = r * 0.97f;
    int   cy      = H + (int)lroundf(cyShift);
    int   vx[3], vy[3];
    for (int i = 0; i < 3; i++) {
      float a = (-90.0f + 120.0f * (float)i) * DEG_TO_RAD;
      vx[i] = H  + (int)lroundf(cosf(a) * rTri);
      vy[i] = cy + (int)lroundf(sinf(a) * rTri);
    }

    if (doFill) {
      dieSprite.fillTriangle(vx[0], vy[0], vx[1], vy[1], vx[2], vy[2], fillCol);
      float rIn = rTri * 0.78f;
      int ix[3], iy[3];
      for (int i = 0; i < 3; i++) {
        float a = (-90.0f + 120.0f * (float)i) * DEG_TO_RAD;
        ix[i] = H  + (int)lroundf(cosf(a) * rIn);
        iy[i] = cy + (int)lroundf(sinf(a) * rIn);
        dieSprite.drawLine(vx[i], vy[i], ix[i], iy[i], facetCol);
      }
      dieSprite.drawTriangle(ix[0], iy[0], ix[1], iy[1], ix[2], iy[2], facetCol);
    }

    dieSprite.drawTriangle(vx[0], vy[0], vx[1], vy[1], vx[2], vy[2], rimCol);
    if (boldRim) {
      float rB = rTri - 1.8f;
      int bx[3], by[3];
      for (int i = 0; i < 3; i++) {
        float a = (-90.0f + 120.0f * (float)i) * DEG_TO_RAD;
        bx[i] = H  + (int)lroundf(cosf(a) * rB);
        by[i] = cy + (int)lroundf(sinf(a) * rB);
      }
      dieSprite.drawTriangle(bx[0], by[0], bx[1], by[1], bx[2], by[2], rimCol);
    }
    return;
  }

  if (dieType == DIE_D6) {
    int half = (int)lroundf(r * 0.72f);
    int rad  = max(4, (int)lroundf(r * 0.21f));
    int x0   = H - half;
    int y0   = H - half;
    int sz   = half * 2;

    if (doFill) {
      dieSprite.fillRoundRect(x0, y0, sz, sz, rad, fillCol);
      int inset = max(3, (int)lroundf(r * 0.08f));
      dieSprite.drawRoundRect(x0 + inset, y0 + inset,
                              sz - inset * 2, sz - inset * 2,
                              max(2, rad - 3), facetCol);
    }
    dieSprite.drawRoundRect(x0, y0, sz, sz, rad, rimCol);
    if (boldRim) {
      dieSprite.drawRoundRect(x0 + 1, y0 + 1, sz - 2, sz - 2, max(2, rad - 1), rimCol);
    }
    return;
  }

  if (dieType == DIE_2D6) {
    int halfW = (int)lroundf(r * 0.82f);
    int halfH = (int)lroundf(r * 0.66f);
    int rad   = max(5, (int)lroundf(r * 0.20f));
    int x0    = H - halfW;
    int y0    = H - halfH;
    int w     = halfW * 2;
    int h     = halfH * 2;

    if (doFill) {
      dieSprite.fillRoundRect(x0, y0, w, h, rad, fillCol);
      int inset = max(3, (int)lroundf(r * 0.08f));
      dieSprite.drawRoundRect(x0 + inset, y0 + inset,
                              w - inset * 2, h - inset * 2,
                              max(2, rad - 3), facetCol);
      int notch = max(4, (int)lroundf(r * 0.13f));
      dieSprite.drawFastVLine(H, y0 + 2, notch, facetCol);
      dieSprite.drawFastVLine(H, y0 + h - 2 - notch, notch, facetCol);
    }

    dieSprite.drawRoundRect(x0, y0, w, h, rad, rimCol);
    if (boldRim) {
      dieSprite.drawRoundRect(x0 + 1, y0 + 1, w - 2, h - 2, max(2, rad - 1), rimCol);
    }
    return;
  }

  if (dieType == DIE_D8) {
    int vx[4] = { H, H + (int)lroundf(r * 0.92f), H, H - (int)lroundf(r * 0.92f) };
    int vy[4] = { H - (int)lroundf(r), H, H + (int)lroundf(r), H };

    if (doFill) {
      fillConvexPoly(vx, vy, 4, fillCol);
      float rIn = r * 0.78f;
      int ix[4] = { H, H + (int)lroundf(rIn * 0.92f), H, H - (int)lroundf(rIn * 0.92f) };
      int iy[4] = { H - (int)lroundf(rIn), H, H + (int)lroundf(rIn), H };
      drawConvexPolyOutline(ix, iy, 4, facetCol);
      for (int i = 0; i < 4; i++) {
        dieSprite.drawLine(vx[i], vy[i], ix[i], iy[i], facetCol);
      }
    }

    drawConvexPolyOutline(vx, vy, 4, rimCol);
    if (boldRim) {
      float rB = r - 1.5f;
      int bx[4] = { H, H + (int)lroundf(rB * 0.92f), H, H - (int)lroundf(rB * 0.92f) };
      int by[4] = { H - (int)lroundf(rB), H, H + (int)lroundf(rB), H };
      drawConvexPolyOutline(bx, by, 4, rimCol);
    }
    return;
  }

  if (dieType == DIE_D10) {
    int vx[4] = { H, H + (int)lroundf(r * 0.87f), H, H - (int)lroundf(r * 0.87f) };
    int vy[4] = { H - (int)lroundf(r), H - (int)lroundf(r * 0.08f),
                  H + (int)lroundf(r), H - (int)lroundf(r * 0.08f) };

    if (doFill) {
      fillConvexPoly(vx, vy, 4, fillCol);
      int inLx = H - (int)lroundf(r * 0.50f);
      int inRx = H + (int)lroundf(r * 0.50f);
      int inY  = H + (int)lroundf(r * 0.08f);
      dieSprite.drawLine(vx[0], vy[0], inLx, inY, facetCol);
      dieSprite.drawLine(vx[0], vy[0], inRx, inY, facetCol);
      dieSprite.drawLine(vx[3], vy[3], inLx, inY, facetCol);
      dieSprite.drawLine(vx[1], vy[1], inRx, inY, facetCol);
      dieSprite.drawLine(vx[2], vy[2], inLx, inY, facetCol);
      dieSprite.drawLine(vx[2], vy[2], inRx, inY, facetCol);
    }

    drawConvexPolyOutline(vx, vy, 4, rimCol);
    if (boldRim) {
      float rB = r - 1.5f;
      int bx[4] = { H, H + (int)lroundf(rB * 0.87f), H, H - (int)lroundf(rB * 0.87f) };
      int by[4] = { H - (int)lroundf(rB), H - (int)lroundf(rB * 0.08f),
                    H + (int)lroundf(rB), H - (int)lroundf(rB * 0.08f) };
      drawConvexPolyOutline(bx, by, 4, rimCol);
    }
    return;
  }

  if (dieType == DIE_D12) {
    int vx[10], vy[10];
    for (int i = 0; i < 10; i++) {
      float a = (-90.0f + 36.0f * (float)i) * DEG_TO_RAD;
      vx[i] = H + (int)lroundf(cosf(a) * r);
      vy[i] = H + (int)lroundf(sinf(a) * r);
    }

    if (doFill) {
      fillConvexPoly(vx, vy, 10, fillCol);
      float rIn = r * 0.72f;
      int pxIn[5], pyIn[5];
      for (int k = 0; k < 5; k++) {
        float a = (-90.0f + 72.0f * (float)k) * DEG_TO_RAD;
        pxIn[k] = H + (int)lroundf(cosf(a) * rIn);
        pyIn[k] = H + (int)lroundf(sinf(a) * rIn);
        dieSprite.drawLine(pxIn[k], pyIn[k], vx[k * 2], vy[k * 2], facetCol);
      }
      drawConvexPolyOutline(pxIn, pyIn, 5, facetCol);
    }

    drawConvexPolyOutline(vx, vy, 10, rimCol);
    if (boldRim) {
      float rB = r - 1.5f;
      int bx[10], by[10];
      for (int i = 0; i < 10; i++) {
        float a = (-90.0f + 36.0f * (float)i) * DEG_TO_RAD;
        bx[i] = H + (int)lroundf(cosf(a) * rB);
        by[i] = H + (int)lroundf(sinf(a) * rB);
      }
      drawConvexPolyOutline(bx, by, 10, rimCol);
    }
    return;
  }

  if (dieType == DIE_D100) {
    int vx[12], vy[12];
    for (int i = 0; i < 12; i++) {
      float a = (-90.0f + 30.0f * (float)i) * DEG_TO_RAD;
      vx[i] = H + (int)lroundf(cosf(a) * r);
      vy[i] = H + (int)lroundf(sinf(a) * r);
    }

    if (doFill) {
      fillConvexPoly(vx, vy, 12, fillCol);
      float rIn = r * 0.84f;
      int ix[12], iy[12];
      for (int i = 0; i < 12; i++) {
        float a = (-90.0f + 30.0f * (float)i) * DEG_TO_RAD;
        ix[i] = H + (int)lroundf(cosf(a) * rIn);
        iy[i] = H + (int)lroundf(sinf(a) * rIn);
        dieSprite.drawLine(vx[i], vy[i], ix[i], iy[i], facetCol);
      }
      drawConvexPolyOutline(ix, iy, 12, facetCol);
    }

    drawConvexPolyOutline(vx, vy, 12, rimCol);
    if (boldRim) {
      float rB = r - 1.5f;
      int bx[12], by[12];
      for (int i = 0; i < 12; i++) {
        float a = (-90.0f + 30.0f * (float)i) * DEG_TO_RAD;
        bx[i] = H + (int)lroundf(cosf(a) * rB);
        by[i] = H + (int)lroundf(sinf(a) * rB);
      }
      drawConvexPolyOutline(bx, by, 12, rimCol);
    }
    return;
  }

  // DIE_D20: Point-top hexagon with subtle icosahedron facet lines
  int vx[6], vy[6];
  for (int i = 0; i < 6; i++) {
    float a = (-90.0f + 60.0f * (float)i) * DEG_TO_RAD;
    vx[i] = H + (int)lroundf(cosf(a) * r);
    vy[i] = H + (int)lroundf(sinf(a) * r);
  }

  if (doFill) {
    fillConvexPoly(vx, vy, 6, fillCol);

    float rIn = r * 0.62f;
    int ix[3], iy[3];
    for (int k = 0; k < 3; k++) {
      float a = (-90.0f + 120.0f * (float)k) * DEG_TO_RAD;
      ix[k] = H + (int)lroundf(cosf(a) * rIn);
      iy[k] = H + (int)lroundf(sinf(a) * rIn);
    }
    dieSprite.drawTriangle(ix[0], iy[0], ix[1], iy[1], ix[2], iy[2], facetCol);
    dieSprite.drawLine(vx[0], vy[0], ix[0], iy[0], facetCol);
    dieSprite.drawLine(vx[1], vy[1], ix[0], iy[0], facetCol);
    dieSprite.drawLine(vx[1], vy[1], ix[1], iy[1], facetCol);
    dieSprite.drawLine(vx[2], vy[2], ix[1], iy[1], facetCol);
    dieSprite.drawLine(vx[3], vy[3], ix[1], iy[1], facetCol);
    dieSprite.drawLine(vx[3], vy[3], ix[2], iy[2], facetCol);
    dieSprite.drawLine(vx[4], vy[4], ix[2], iy[2], facetCol);
    dieSprite.drawLine(vx[5], vy[5], ix[2], iy[2], facetCol);
    dieSprite.drawLine(vx[5], vy[5], ix[0], iy[0], facetCol);
  }

  drawConvexPolyOutline(vx, vy, 6, rimCol);
  if (boldRim) {
    float rB = r - 1.5f;
    int bx[6], by[6];
    for (int i = 0; i < 6; i++) {
      float a = (-90.0f + 60.0f * (float)i) * DEG_TO_RAD;
      bx[i] = H + (int)lroundf(cosf(a) * rB);
      by[i] = H + (int)lroundf(sinf(a) * rB);
    }
    drawConvexPolyOutline(bx, by, 6, rimCol);
  }
}

void drawChargeBadgeTop() {
  bool     inCV    = (batVoltsFast >= CHARGE_CV_V);
  float    breath  = 0.5f + 0.5f * sinf((float)millis() * 0.005f);
  uint16_t fillCol = COL_GLOW_YES;
  uint16_t rimCol  = lerpColor565(TFT_DARKGREY, fillCol, 0.35f + 0.65f * breath);

  dieSprite.fillSprite(COL_CHROMA);

  constexpr int X0 = DIE_SPRITE_HALF - 31;
  constexpr int Y0 = DIE_SPRITE_HALF - 9;

  dieSprite.fillRoundRect(X0, Y0, 62, 18, 6, TFT_BLACK);
  dieSprite.drawRoundRect(X0, Y0, 62, 18, 6, rimCol);

  dieSprite.drawRoundRect(X0 + 5, Y0 + 4, 18, 10, 2, TFT_LIGHTGREY);
  dieSprite.fillRect(X0 + 23, Y0 + 7, 2, 4, TFT_LIGHTGREY);

  int fillW = inCV ? 14 : (2 + (int)((millis() / 140UL) % 13UL));
  dieSprite.fillRect(X0 + 7, Y0 + 6, fillW, 6, fillCol);

  drawLightningBoltOnDie(X0 + 14, Y0 + 9, 4, COL_CHG_BOLT);

  char vBuf[10];
  snprintf(vBuf, sizeof(vBuf), "%.2fV", batVoltsFast);
  dieSprite.setFont(&fonts::Font0);
  dieSprite.setTextDatum(MC_DATUM);
  dieSprite.setTextSize(1);
  dieSprite.setTextColor(TFT_WHITE);
  dieSprite.drawString(vBuf, X0 + 44, Y0 + 9);

  float rad = dieAngleDeg * DEG_TO_RAD;
  float bx  = BOUND_CX + 97.0f * sinf(rad);
  float by  = BOUND_CY - 97.0f * cosf(rad);
  dieSprite.pushRotateZoomWithAA(&canvas, bx, by, dieAngleDeg, 1.0f, 1.0f, COL_CHROMA);
}

void drawLowBatBadgeTop() {
  float    blink  = 0.5f + 0.5f * sinf((float)millis() * 0.008f);
  uint16_t warnC  = lerpColor565(COL_CHG_AMBER, COL_GLOW_NO, 0.55f + 0.45f * blink);
  uint16_t rimCol = lerpColor565(TFT_DARKGREY, warnC, 0.30f + 0.70f * blink);

  dieSprite.fillSprite(COL_CHROMA);

  constexpr int X0 = DIE_SPRITE_HALF - 31;
  constexpr int Y0 = DIE_SPRITE_HALF - 9;

  dieSprite.fillRoundRect(X0, Y0, 62, 18, 6, TFT_BLACK);
  dieSprite.drawRoundRect(X0, Y0, 62, 18, 6, rimCol);

  dieSprite.drawRoundRect(X0 + 5, Y0 + 4, 18, 10, 2, warnC);
  dieSprite.fillRect(X0 + 23, Y0 + 7, 2, 4, warnC);
  if (blink > 0.35f) {
    dieSprite.fillRect(X0 + 7, Y0 + 6, 4, 6, warnC);
  }

  char vBuf[10];
  snprintf(vBuf, sizeof(vBuf), "%.2fV", batVoltsSlow);
  dieSprite.setFont(&fonts::Font0);
  dieSprite.setTextDatum(MC_DATUM);
  dieSprite.setTextSize(1);
  dieSprite.setTextColor(warnC);
  dieSprite.drawString(vBuf, X0 + 44, Y0 + 9);

  float rad = dieAngleDeg * DEG_TO_RAD;
  float bx  = BOUND_CX + 97.0f * sinf(rad);
  float by  = BOUND_CY - 97.0f * cosf(rad);
  dieSprite.pushRotateZoomWithAA(&canvas, bx, by, dieAngleDeg, 1.0f, 1.0f, COL_CHROMA);
}

void drawBannerRotated(uint16_t rimGlow) {
  constexpr int BOX_W = 112;
  bool showDots = (bannerDotCount > 1);
  int  boxH     = showDots ? 28 : 20;
  int  x0       = DIE_SPRITE_HALF - BOX_W / 2;
  int  y0       = DIE_SPRITE_HALF - boxH / 2;

  dieSprite.fillSprite(COL_CHROMA);
  dieSprite.fillRoundRect(x0, y0, BOX_W, boxH, 6, TFT_BLACK);
  dieSprite.drawRoundRect(x0, y0, BOX_W, boxH, 6, rimGlow);
  dieSprite.setFont(&fonts::Font0);
  dieSprite.setTextDatum(MC_DATUM);
  dieSprite.setTextSize(1);
  dieSprite.setTextColor(TFT_WHITE);
  dieSprite.drawString(bannerText, DIE_SPRITE_HALF, y0 + 10);

  if (showDots) {
    int spacing = (bannerDotCount > 7) ? 8 : 10;
    int startX  = DIE_SPRITE_HALF - ((int)(bannerDotCount - 1) * spacing) / 2;
    for (uint8_t i = 0; i < bannerDotCount; i++) {
      int dx = startX + (int)i * spacing;
      if (i == bannerActiveDot) {
        dieSprite.fillCircle(dx, y0 + 21, 3, rimGlow);
      } else {
        dieSprite.fillCircle(dx, y0 + 21, 2, TFT_DARKGREY);
      }
    }
  }

  float rad = dieAngleDeg * DEG_TO_RAD;
  float bx  = BOUND_CX + 86.0f * sinf(rad);
  float by  = BOUND_CY - 86.0f * cosf(rad);
  dieSprite.pushRotateZoomWithAA(&canvas, bx, by, dieAngleDeg, 1.0f, 1.0f, COL_CHROMA);
}

void drawChargeDockScreen() {
  bool     inCV    = (batVoltsFast >= CHARGE_CV_V);
  float    breath  = 0.5f + 0.5f * sinf((float)millis() * 0.0028f);
  uint16_t mainCol = COL_GLOW_YES;

  canvas.fillSprite(TFT_BLACK);

  uint16_t ringCol = lerpColor565(TFT_BLACK, mainCol, 0.25f + 0.65f * breath);
  canvas.drawCircle(120, 120, 115, ringCol);
  canvas.drawCircle(120, 120, 114, lerpColor565(TFT_BLACK, mainCol, 0.15f + 0.30f * breath));

  dieSprite.fillSprite(COL_CHROMA);

  constexpr int BX = DIE_SPRITE_HALF - 45;
  constexpr int BY = DIE_SPRITE_HALF - 38;

  dieSprite.drawRoundRect(BX, BY, 84, 46, 7, TFT_LIGHTGREY);
  dieSprite.drawRoundRect(BX + 1, BY + 1, 82, 44, 6, TFT_LIGHTGREY);
  dieSprite.fillRoundRect(BX + 84, BY + 15, 6, 16, 2, TFT_LIGHTGREY);

  int innerMaxW = 74;
  int drawW     = innerMaxW;
  if (!inCV) {
    float wave = fmodf((float)millis() * 0.00050f, 1.0f);
    drawW = 8 + (int)lroundf((innerMaxW - 8) * wave);
  }
  dieSprite.fillRoundRect(BX + 5, BY + 5, drawW, 36, 4,
                          lerpColor565(TFT_BLACK, mainCol, 0.55f + 0.35f * breath));

  drawLightningBoltOnDie(BX + 42, BY + 23, 16, TFT_BLACK);
  drawLightningBoltOnDie(BX + 42, BY + 23, 14, lerpColor565(COL_CHG_BOLT, TFT_WHITE, breath * 0.45f));

  dieSprite.setFont(&fonts::Font2);
  dieSprite.setTextDatum(MC_DATUM);
  dieSprite.setTextSize(1);
  dieSprite.setTextColor(TFT_WHITE);
  dieSprite.drawString(inCV ? "TOP-OFF" : "CHARGING", DIE_SPRITE_HALF, DIE_SPRITE_HALF + 24);

  char line2[16];
  snprintf(line2, sizeof(line2), "%.2fV", batVoltsFast);
  dieSprite.setTextColor(TFT_LIGHTGREY);
  dieSprite.drawString(line2, DIE_SPRITE_HALF, DIE_SPRITE_HALF + 44);

  dieSprite.pushRotateZoomWithAA(&canvas, BOUND_CX, BOUND_CY,
                                 dieAngleDeg, 1.0f, 1.0f, COL_CHROMA);
  canvas.pushSprite(0, 0);
}

uint16_t getResultGlowColor() {
  if (appMode == MODE_DICE) {
    if (currentRoll <= 0) return COL_GLOW_IDLE;
    int minVal = (currentDieType == DIE_2D6) ? 2 : 1;
    int maxVal = DIE_SIDES[currentDieType];
    if (currentRoll == maxVal) return COL_GLOW_YES;
    if (currentRoll == minVal) return COL_GLOW_NO;
    return COL_GLOW_MAYBE;
  }

  if (currentAnswer < 0) return COL_GLOW_IDLE;
  uint8_t s = PACK_ANSWERS[currentPack][currentAnswer].sentiment;
  if (s == SENT_YES)   return COL_GLOW_YES;
  if (s == SENT_MAYBE) return COL_GLOW_MAYBE;
  return COL_GLOW_NO;
}

uint16_t getActiveGlowColor() {
  if (ballState == STATE_IDLE_8 || ballState == STATE_SHAKING) {
    return COL_GLOW_IDLE;
  }
  if (ballState == STATE_PULSING) {
    return lerpColor565(COL_GLOW_IDLE, TFT_WHITE, pulseEnv * 0.55f);
  }
  uint16_t resCol = getResultGlowColor();
  if (ballState == STATE_REVEALING) {
    return lerpColor565(COL_GLOW_IDLE, resCol, revealProg);
  }
  return resCol;
}

void drawCenterDie() {
  if (dieRadius < 4.0f) return;

  int   cx          = (int)lroundf(dieX);
  int   cy          = (int)lroundf(dieY);
  int   r           = (int)lroundf(dieRadius);
  float wobbleDeg   = sinf(dieBobPhase * 0.7f) * 3.0f;
  float renderAngle = dieAngleDeg + wobbleDeg;

  if (ballState == STATE_SHAKING) {
    canvas.fillCircle(cx, cy, r, COL_DIE_WELL);
    canvas.drawCircle(cx, cy, r, lerpColor565(COL_BG, COL_GLOW_IDLE, 0.5f));
    return;
  }

  if (ballState == STATE_IDLE_8) {
    canvas.fillCircle(cx, cy, r, (appMode == MODE_DICE) ? COL_DIE_WELL : TFT_BLACK);
    canvas.drawCircle(cx, cy, r, COL_GLOW_IDLE);
    if (r > 2) {
      canvas.drawCircle(cx, cy, r - 1, lerpColor565(TFT_BLACK, COL_GLOW_IDLE, 0.45f));
    }

    float scale = dieRadius / IDLE_8_R;
    if (scale >= 0.08f) {
      dieSprite.fillSprite(COL_CHROMA);

      if (appMode == MODE_DICE) {
        uint16_t idleFacet = lerpColor565(COL_TRI_FILL, COL_GLOW_IDLE, 0.30f);
        drawDicePolygon(currentDieType, 51.0f, COL_TRI_FILL,
                        COL_GLOW_IDLE, idleFacet, true, true);

        int labelY = (currentDieType == DIE_D4) ? (DIE_SPRITE_HALF + 4)  : (DIE_SPRITE_HALF - 5);
        int shakeY = (currentDieType == DIE_D4) ? (DIE_SPRITE_HALF + 24) : (DIE_SPRITE_HALF + 20);

        dieSprite.setFont(&fonts::Font4);
        dieSprite.setTextDatum(MC_DATUM);
        dieSprite.setTextSize(1);
        dieSprite.setTextColor(TFT_WHITE);
        dieSprite.drawString(DIE_LABELS[currentDieType], DIE_SPRITE_HALF, labelY);

        dieSprite.setFont(&fonts::Font0);
        dieSprite.setTextColor(COL_GLOW_MAYBE);
        dieSprite.drawString("SHAKE", DIE_SPRITE_HALF, shakeY);
      } else {
        dieSprite.fillCircle(DIE_SPRITE_HALF, DIE_SPRITE_HALF - 9, 26, TFT_WHITE);

        dieSprite.setFont(&fonts::Font4);
        dieSprite.setTextDatum(MC_DATUM);
        dieSprite.setTextColor(TFT_BLACK);
        dieSprite.setTextSize(1.35f);
        dieSprite.drawString("8", DIE_SPRITE_HALF, DIE_SPRITE_HALF - 8);

        dieSprite.setFont(&fonts::Font2);
        dieSprite.setTextSize(1);
        dieSprite.setTextColor(COL_GLOW_IDLE);
        dieSprite.drawString(PACK_BADGE_LABELS[currentPack],
                             DIE_SPRITE_HALF, DIE_SPRITE_HALF + 31);
      }

      dieSprite.pushRotateZoomWithAA(&canvas, dieX, dieY, renderAngle,
                                     scale, scale, COL_CHROMA);
    }
    return;
  }

  uint16_t glowCol = getActiveGlowColor();
  uint16_t rimCol;
  uint16_t rimDim;
  uint16_t polyFill;

  if (ballState == STATE_PULSING) {
    float b  = 0.42f + 0.58f * pulseEnv;
    rimCol   = lerpColor565(COL_BG, glowCol, b);
    rimDim   = lerpColor565(COL_BG, glowCol, b * 0.45f);
    polyFill = lerpColor565(COL_TRI_FILL, glowCol, pulseEnv * 0.32f);

    if (pulseEnv > 0.08f) {
      int haloR = r + 2 + (int)lroundf(pulseEnv * 7.0f);
      canvas.drawCircle(cx, cy, haloR, lerpColor565(COL_BG, glowCol, pulseEnv * 0.72f));
    }
  } else {
    float rLevel = (ballState == STATE_REVEALING) ? (0.65f + 0.35f * revealProg) : 1.0f;
    rimCol   = lerpColor565(COL_BG, glowCol, rLevel);
    rimDim   = lerpColor565(COL_BG, glowCol, rLevel * 0.38f);
    polyFill = COL_TRI_FILL;
  }

  canvas.fillCircle(cx, cy, r, COL_DIE_WELL);
  canvas.drawCircle(cx, cy, r, rimCol);
  if (r > 2) canvas.drawCircle(cx, cy, r - 1, rimCol);
  if (r > 3) canvas.drawCircle(cx, cy, r - 2, rimDim);

  float scale = dieRadius / DIE_TARGET_R;
  if (scale < 0.08f) return;

  dieSprite.fillSprite(COL_CHROMA);

  if (appMode == MODE_DICE) {
    uint16_t facetCol = lerpColor565(polyFill, rimCol, 0.28f);
    drawDicePolygon(currentDieType, DICE_POLY_R, polyFill, rimCol, facetCol, true, true);

    if (ballState == STATE_PULSING && pulseEnv > 0.12f) {
      float echoR = DICE_POLY_R * (0.42f + 0.40f * pulseEnv);
      uint16_t echoCol = lerpColor565(polyFill, rimCol, pulseEnv * 0.80f);
      drawDicePolygon(currentDieType, echoR, 0, echoCol, 0, false, false);
    }

    if (currentRoll > 0 &&
        (ballState == STATE_SHOWING || (ballState == STATE_REVEALING && revealProg > 0.15f))) {
      float textT      = (ballState == STATE_SHOWING) ? 1.0f : ((revealProg - 0.15f) / 0.85f);
      uint16_t txtTint = lerpColor565(TFT_WHITE, glowCol, 0.15f);
      uint16_t txtCol  = lerpColor565(polyFill, txtTint, textT);

      char numBuf[8];
      snprintf(numBuf, sizeof(numBuf), "%d", currentRoll);

      int numY = (currentDieType == DIE_D4) ? (DIE_SPRITE_HALF + 4)  : (DIE_SPRITE_HALF - 5);
      int subY = (currentDieType == DIE_D4) ? (DIE_SPRITE_HALF + 36) : (DIE_SPRITE_HALF + 31);

      dieSprite.setFont(&fonts::Font6);
      dieSprite.setTextDatum(MC_DATUM);
      dieSprite.setTextSize(1);
      dieSprite.setTextColor(txtCol);
      dieSprite.drawString(numBuf, DIE_SPRITE_HALF, numY);

      char     subBuf[16];
      uint16_t subCol = lerpColor565(polyFill, glowCol, 0.75f * textT);

      if (currentDieType == DIE_D2) {
        snprintf(subBuf, sizeof(subBuf), "%s", (currentRoll == 2) ? "HEADS" : "TAILS");
        subCol = lerpColor565(polyFill, (currentRoll == 2) ? COL_GLOW_YES : COL_GLOW_NO, textT);
      } else if (currentDieType == DIE_2D6) {
        if (currentRoll == 12) {
          snprintf(subBuf, sizeof(subBuf), "6+6 MAX!");
          subCol = lerpColor565(polyFill, COL_GLOW_YES, textT);
        } else if (currentRoll == 2) {
          snprintf(subBuf, sizeof(subBuf), "1+1 LOW");
          subCol = lerpColor565(polyFill, COL_GLOW_NO, textT);
        } else {
          snprintf(subBuf, sizeof(subBuf), "%d + %d", currentRollA, currentRollB);
        }
      } else if (currentRoll == DIE_SIDES[currentDieType]) {
        snprintf(subBuf, sizeof(subBuf), "%s", (currentDieType == DIE_D20) ? "CRIT!" : "MAX!");
        subCol = lerpColor565(polyFill, COL_GLOW_YES, textT);
      } else if (currentRoll == 1) {
        snprintf(subBuf, sizeof(subBuf), "%s", (currentDieType == DIE_D20) ? "NAT 1" : "LOW");
        subCol = lerpColor565(polyFill, COL_GLOW_NO, textT);
      } else {
        snprintf(subBuf, sizeof(subBuf), "%s", DIE_LABELS[currentDieType]);
      }

      dieSprite.setFont(&fonts::Font2);
      dieSprite.setTextSize(1);
      dieSprite.setTextColor(subCol);
      dieSprite.drawString(subBuf, DIE_SPRITE_HALF, subY);
    }
  } else {
    const int x1 = DIE_SPRITE_HALF + (int)lroundf(cosf(-150.0f * DEG_TO_RAD) * TRI_RADIUS);
    const int y1 = DIE_SPRITE_HALF + (int)lroundf(sinf(-150.0f * DEG_TO_RAD) * TRI_RADIUS);
    const int x2 = DIE_SPRITE_HALF + (int)lroundf(cosf( -30.0f * DEG_TO_RAD) * TRI_RADIUS);
    const int y2 = DIE_SPRITE_HALF + (int)lroundf(sinf( -30.0f * DEG_TO_RAD) * TRI_RADIUS);
    const int x3 = DIE_SPRITE_HALF;
    const int y3 = DIE_SPRITE_HALF + (int)lroundf(TRI_RADIUS);

    dieSprite.fillTriangle(x1, y1, x2, y2, x3, y3, polyFill);
    dieSprite.drawTriangle(x1, y1, x2, y2, x3, y3, rimCol);

    constexpr float TRI_R_IN = TRI_RADIUS - 1.5f;
    const int bx1 = DIE_SPRITE_HALF + (int)lroundf(cosf(-150.0f * DEG_TO_RAD) * TRI_R_IN);
    const int by1 = DIE_SPRITE_HALF + (int)lroundf(sinf(-150.0f * DEG_TO_RAD) * TRI_R_IN);
    const int bx2 = DIE_SPRITE_HALF + (int)lroundf(cosf( -30.0f * DEG_TO_RAD) * TRI_R_IN);
    const int by2 = DIE_SPRITE_HALF + (int)lroundf(sinf( -30.0f * DEG_TO_RAD) * TRI_R_IN);
    const int bx3 = DIE_SPRITE_HALF;
    const int by3 = DIE_SPRITE_HALF + (int)lroundf(TRI_R_IN);
    dieSprite.drawTriangle(bx1, by1, bx2, by2, bx3, by3, rimCol);

    if (ballState == STATE_PULSING && pulseEnv > 0.12f) {
      float innerR = TRI_RADIUS * (0.42f + 0.40f * pulseEnv);
      int ix1 = DIE_SPRITE_HALF + (int)lroundf(cosf(-150.0f * DEG_TO_RAD) * innerR);
      int iy1 = DIE_SPRITE_HALF + (int)lroundf(sinf(-150.0f * DEG_TO_RAD) * innerR);
      int ix2 = DIE_SPRITE_HALF + (int)lroundf(cosf( -30.0f * DEG_TO_RAD) * innerR);
      int iy2 = DIE_SPRITE_HALF + (int)lroundf(sinf( -30.0f * DEG_TO_RAD) * innerR);
      int ix3 = DIE_SPRITE_HALF;
      int iy3 = DIE_SPRITE_HALF + (int)lroundf(innerR);
      dieSprite.drawTriangle(ix1, iy1, ix2, iy2, ix3, iy3,
                             lerpColor565(polyFill, rimCol, pulseEnv * 0.80f));
    }

    if (currentAnswer >= 0 &&
        (ballState == STATE_SHOWING || (ballState == STATE_REVEALING && revealProg > 0.15f))) {
      float textT      = (ballState == STATE_SHOWING) ? 1.0f : ((revealProg - 0.15f) / 0.85f);
      uint16_t txtTint = lerpColor565(TFT_WHITE, glowCol, 0.18f);
      uint16_t txtCol  = lerpColor565(polyFill, txtTint, textT);

      const EightBallAnswer &ans = PACK_ANSWERS[currentPack][currentAnswer];
      dieSprite.setTextColor(txtCol);

      bool hasL2 = (ans.line2[0] != '\0');
      bool hasL3 = (ans.line3[0] != '\0');

      if (!hasL2 && !hasL3) {
        drawTriAnswerLine(ans.line1, DIE_SPRITE_HALF - 11, true);
      } else if (!hasL3) {
        drawTriAnswerLine(ans.line1, DIE_SPRITE_HALF - 22, false);
        drawTriAnswerLine(ans.line2, DIE_SPRITE_HALF - 3,  false);
      } else {
        drawTriAnswerLine(ans.line1, DIE_SPRITE_HALF - 25, false);
        drawTriAnswerLine(ans.line2, DIE_SPRITE_HALF - 8,  false);
        drawTriAnswerLine(ans.line3, DIE_SPRITE_HALF + 9,  false);
      }
    }
  }

  dieSprite.pushRotateZoomWithAA(&canvas, dieX, dieY, renderAngle,
                                 scale, scale, COL_CHROMA);
}

void drawParticles() {
  const uint16_t *pal = COL_PALETTE[currentTheme];

  if (currentTheme == THEME_SAND) {
    for (int i = 0; i < NUM_PARTICLES; i++) {
      int ix = (int)lroundf(px[i]);
      int iy = (int)lroundf(py[i]);
      canvas.fillCircle(ix, iy, 4, pal[pShade[i]]);
    }
    return;
  }

  if (currentTheme == THEME_CLASSIC) {
    for (int i = 0; i < NUM_PARTICLES; i++) {
      int ix = (int)lroundf(px[i]);
      int iy = (int)lroundf(py[i]);
      float spdSq = vx[i] * vx[i] + vy[i] * vy[i];
      int idx = (int)(spdSq * (1.0f / 4200.0f));
      if (idx > 7) idx = 7;
      canvas.fillCircle(ix, iy, 4, pal[idx]);
      canvas.drawPixel(ix - 1, iy - 2, TFT_WHITE);
    }
    return;
  }

  if (currentTheme == THEME_SPARKS) {
    uint8_t twinkle = (uint8_t)((millis() >> 6) & 0x07);

    for (int i = 0; i < NUM_PARTICLES; i++) {
      float spdSq = vx[i] * vx[i] + vy[i] * vy[i];
      int   heat  = 1 + (int)(spdSq * (1.0f / 4800.0f));
      if (heat > 7) heat = 7;

      if (heat <= 2 && (((pShade[i] + twinkle) & 0x03) == 0)) {
        heat++;
      }

      for (int s = 0; s < TRAIL_LEN - 1; s++) {
        uint8_t idxA = (uint8_t)((trailHead + 1 + s) % TRAIL_LEN);
        uint8_t idxB = (uint8_t)((trailHead + 2 + s) % TRAIL_LEN);
        int xA = trailX[i][idxA];
        int yA = trailY[i][idxA];
        int xB = trailX[i][idxB];
        int yB = trailY[i][idxB];
        if (xA != xB || yA != yB) {
          int segCol = (heat * (s + 1)) / (TRAIL_LEN - 1);
          canvas.drawLine(xA, yA, xB, yB, pal[segCol]);
        }
      }

      int ix = trailX[i][trailHead];
      int iy = trailY[i][trailHead];
      canvas.fillCircle(ix, iy, 3, pal[heat]);
      if (heat >= 5) {
        canvas.fillCircle(ix, iy, 1, TFT_WHITE);
      } else {
        canvas.drawPixel(ix, iy, pal[min(7, heat + 2)]);
      }
    }
    return;
  }

  for (int i = 0; i < NUM_PARTICLES; i++) {
    int ix = (int)lroundf(px[i]);
    int iy = (int)lroundf(py[i]);
    canvas.fillCircle(ix, iy, 4, pal[pShade[i]]);
    canvas.drawPixel(ix - 1, iy - 1, TFT_WHITE);
  }
}

void drawFrame() {
  canvas.fillSprite(COL_BG);

  uint16_t rimGlow = getActiveGlowColor();
  float rimBright  = 0.45f;
  if (ballState == STATE_SHAKING) {
    rimBright = 0.85f;
  } else if (ballState == STATE_PULSING) {
    rimBright = 0.35f + 0.65f * pulseEnv;
  }
  canvas.drawCircle(120, 120, 116, lerpColor565(COL_BG, rimGlow, rimBright));
  canvas.drawCircle(120, 120, 115, lerpColor565(COL_BG, rimGlow, rimBright * 0.4f));

  drawParticles();
  drawCenterDie();

  if (touchActive && secondTapHold && !diagTriggered) {
    unsigned long held = millis() - tapStartMs;
    if (held >= 320) {
      float prog = (float)(held - 320) / (float)(DIAG_HOLD_MS - 320);
      if (prog > 1.0f) prog = 1.0f;
      canvas.fillArc((int)lroundf(touchX), (int)lroundf(touchY),
                     22, 19, 0.0f, 360.0f * prog, COL_GLOW_MAYBE);
    }
  } else if (touchActive && !longPressFired) {
    canvas.drawCircle((int)lroundf(touchX), (int)lroundf(touchY),
                      (int)TOUCH_RADIUS, TFT_DARKGREY);
  }

  if (millis() < bannerUntil) {
    drawBannerRotated(rimGlow);
  } else if (isCharging) {
    drawChargeBadgeTop();
  } else if (batVoltsSlow <= LOW_BAT_WARN_V) {
    drawLowBatBadgeTop();
  }

  canvas.pushSprite(0, 0);
}

// ============================================================
// 2-SECOND XBOX-STYLE "FLUBBER" PLASMA MODE TRANSITION
// ============================================================
void drawModeTransition() {
  unsigned long nowMs   = millis();
  unsigned long elapsed = nowMs - modeTransStartMs;

  if (elapsed >= MODE_TRANS_MS) {
    modeTransActive     = false;
    lastStepMicros      = micros();
    mazeStartMs         = nowMs;
    mazeBeaconMs        = nowMs;
    mazeShakeGuardUntil = nowMs + 600UL;
    resetTrails();
    resetMazeTrail();
    tempestPostTransition();
    stirPostTransition();
    buddyPostTransition();
    return;
  }

  // Build 32-step radioactive Xbox plasma color ramp once
  static uint16_t flubberLut[32];
  static bool lutInit = false;
  if (!lutInit) {
    uint16_t c0 = canvas.color565(  0,  28,   6);
    uint16_t c1 = canvas.color565( 16, 175,  24);
    uint16_t c2 = canvas.color565(105, 255,  42);
    uint16_t c3 = canvas.color565(215, 255, 165);
    for (int i = 0; i < 32; i++) {
      if (i < 8)       flubberLut[i] = lerpColor565(TFT_BLACK, c0, (float)i / 7.0f);
      else if (i < 16) flubberLut[i] = lerpColor565(c0, c1, (float)(i - 8) / 7.0f);
      else if (i < 24) flubberLut[i] = lerpColor565(c1, c2, (float)(i - 16) / 7.0f);
      else if (i < 29) flubberLut[i] = lerpColor565(c2, c3, (float)(i - 24) / 4.0f);
      else             flubberLut[i] = lerpColor565(c3, TFT_WHITE, (float)(i - 29) / 2.0f);
    }
    lutInit = true;
  }

  float u = (float)elapsed / (float)MODE_TRANS_MS;  // 0.0 -> 1.0 over 2.0s
  float t = u * 2.0f;

  // Spread envelope: erupt outward -> organic swirling -> snap inward at end
  float spread;
  if (u < 0.22f) {
    spread = 0.15f + 0.85f * sinf((u / 0.22f) * HALF_PI);
  } else if (u < 0.76f) {
    spread = 1.0f + 0.12f * sinf((u - 0.22f) * 16.0f);
  } else {
    spread = cosf(((u - 0.76f) / 0.24f) * HALF_PI);
  }

  // Energy envelope: rapid swell -> surge during pinch -> dissolve out
  float energy = 1.0f;
  if (u < 0.14f)      energy = u / 0.14f;
  else if (u > 0.84f) energy = (1.0f - u) / 0.16f;
  else if (u > 0.72f) energy = 1.0f + 0.40f * sinf(((u - 0.72f) / 0.12f) * PI);

  // 6 organic morphing metaballs with incommensurate Lissajous orbits
  constexpr int NB = 6;
  float bx[NB], by[NB], bStr[NB];

  bx[0]   = BOUND_CX + sinf(t * 4.2f) * 15.0f * spread;
  by[0]   = BOUND_CY + cosf(t * 3.5f) * 15.0f * spread;
  bStr[0] = 640.0f * energy;

  static constexpr float ORBIT_R[5]  = { 44.0f, 56.0f, 64.0f, 48.0f, 68.0f };
  static constexpr float FREQ_A[5]   = {  2.8f, -3.4f,  4.1f, -2.5f,  3.7f };
  static constexpr float FREQ_B[5]   = {  4.7f,  3.1f, -2.9f,  5.2f, -4.3f };
  static constexpr float STR_BASE[5] = { 340.0f, 300.0f, 260.0f, 310.0f, 240.0f };

  for (int k = 0; k < 5; k++) {
    float ph  = (float)k * 1.2566f;
    float rad = ORBIT_R[k] * spread * (0.78f + 0.26f * sinf(t * FREQ_B[k] + ph));
    float ang = t * FREQ_A[k] + ph + 0.55f * sinf(t * 2.3f + ph);
    bx[k + 1]   = BOUND_CX + cosf(ang) * rad;
    by[k + 1]   = BOUND_CY + sinf(ang) * rad;
    bStr[k + 1] = STR_BASE[k] * energy;
  }

  canvas.fillSprite(TFT_BLACK);

  // Render liquid metaball field in 3x3 blocks (skips empty space for ~50+ FPS)
  constexpr int STEP = 3;
  for (int y = 0; y < 240; y += STEP) {
    float fy  = (float)y + 1.5f;
    float ry  = fy - BOUND_CY;
    float ry2 = ry * ry;

    for (int x = 0; x < 240; x += STEP) {
      float fx = (float)x + 1.5f;
      float rx = fx - BOUND_CX;
      if (rx * rx + ry2 > 117.0f * 117.0f) continue;

      float field = 0.0f;
      for (int k = 0; k < NB; k++) {
        float dx = fx - bx[k];
        float dy = fy - by[k];
        field += bStr[k] / (dx * dx + dy * dy + 42.0f);
      }

      if (field > 0.52f) {
        int idx = (int)((field - 0.52f) * 14.5f);
        if (idx > 31) idx = 31;
        canvas.fillRect(x, y, STEP, STEP, flubberLut[idx]);
      }
    }
  }

  // Final Xbox-style shockwave ring during the collapse flash
  if (u > 0.72f && u < 0.97f) {
    float su = (u - 0.72f) / 0.25f;
    int   sr = 16 + (int)lroundf(su * 102.0f);
    uint16_t sCol = lerpColor565(TFT_WHITE, flubberLut[20], su);
    sCol = lerpColor565(TFT_BLACK, sCol, 1.0f - su * 0.85f);
    canvas.drawCircle(120, 120, sr, sCol);
    if (sr > 2) canvas.drawCircle(120, 120, sr - 1, sCol);
  }

  // Rotated target-mode title floating over the plasma
  if (u > 0.10f && u < 0.96f) {
    float textFade = 1.0f;
    if (u < 0.24f)      textFade = (u - 0.10f) / 0.14f;
    else if (u > 0.82f) textFade = (0.96f - u) / 0.14f;

    const char *title = "8-BALL";
    const char *sub   = PACK_BADGE_LABELS[currentPack];
    if (appMode == MODE_DICE) {
      title = "DICE";
      sub   = DIE_LABELS[currentDieType];
    } else if (appMode == MODE_MAZE) {
      title = "TILT MAZE";
      sub   = MAZE_CONFIGS[mazeDiff].shortName;
    } else if (appMode == MODE_TEMPEST) {
      title = "TEMPEST";
      sub   = tempestDiffName();
    } else if (appMode == MODE_STIR) {
      title = "STIR THE POT";
      sub   = stirPaletteName();
    } else if (appMode == MODE_BUDDY) {
      title = "PUDGY BUDDY";
      sub   = buddyColorName();
    }

    dieSprite.fillSprite(COL_CHROMA);
    dieSprite.setTextDatum(MC_DATUM);

    // Drop shadow for readability against bright plasma core (auto-fit long titles)
    dieSprite.setFont(&fonts::Font4);
    dieSprite.setTextSize(1);
    float titleScale = 1.0f;
    int   tw         = dieSprite.textWidth(title);
    if (tw > 144) {
      titleScale = 144.0f / (float)tw;
    }
    dieSprite.setTextSize(titleScale);
    dieSprite.setTextColor(TFT_BLACK);
    dieSprite.drawString(title, DIE_SPRITE_HALF + 2, DIE_SPRITE_HALF - 7);
    dieSprite.setTextColor(lerpColor565(flubberLut[18], TFT_WHITE, textFade));
    dieSprite.drawString(title, DIE_SPRITE_HALF, DIE_SPRITE_HALF - 9);

    dieSprite.setFont(&fonts::Font2);
    dieSprite.setTextSize(1);
    dieSprite.setTextColor(TFT_BLACK);
    dieSprite.drawString(sub, DIE_SPRITE_HALF + 1, DIE_SPRITE_HALF + 19);
    dieSprite.setTextColor(lerpColor565(TFT_BLACK, flubberLut[26], textFade));
    dieSprite.drawString(sub, DIE_SPRITE_HALF, DIE_SPRITE_HALF + 18);

    float zoom = 0.88f + 0.14f * sinf(u * PI);
    dieSprite.pushRotateZoomWithAA(&canvas, BOUND_CX, BOUND_CY,
                                   dieAngleDeg, zoom, zoom, COL_CHROMA);
  }

  canvas.pushSprite(0, 0);
}

// ============================================================
// BOOT SPLASH SCREEN (ROTATED TO HOLDING ANGLE, TAP TO DISMISS)
// ============================================================
void triggerModeStartupBanner() {
  if (appMode == MODE_STIR) {
    showBanner(STIR_PALETTES[stirPalette % STIR_PAL_COUNT].banner,
               1100, STIR_PAL_COUNT, stirPalette);
  } else if (appMode == MODE_BUDDY) {
    showBanner(BUDDY_SKINS[buddyColor % BUDDY_COL_COUNT].banner,
               1100, BUDDY_COL_COUNT, buddyColor);
  } else if (appMode == MODE_TEMPEST) {
    showBanner(T_DIFF_CFGS[tempestDiff % 3].banner, 1200, 3, tempestDiff);
  } else if (appMode == MODE_MAZE) {
    showBanner(MAZE_CONFIGS[mazeDiff].banner, 1200, MAZE_DIFF_COUNT, mazeDiff);
  } else if (appMode == MODE_DICE) {
    showBanner(DIE_BANNERS[currentDieType], 1100, DIE_COUNT, currentDieType);
  } else {
    showBanner(PACK_BANNERS[currentPack], 1100, PACK_COUNT, currentPack);
  }
}

void dismissSplashScreen() {
  if (!inSplashScreen) return;
  inSplashScreen  = false;
  touchActive     = false;
  hasPrevTap      = false;
  touchGuardUntil = millis() + 260UL;
  lastStepMicros  = micros();
  fpsWindowMs     = millis();
  fpsFrames       = 0;
  resetTrails();
  resetMazeTrail();
  noteUserActivity();
  triggerModeStartupBanner();
}

void drawSplashScreen() {
  unsigned long nowMs   = millis();
  unsigned long elapsed = nowMs - splashStartMs;

  if (elapsed >= SPLASH_MAX_MS) {
    dismissSplashScreen();
    return;
  }

  float t      = (float)elapsed * 0.001f;
  float breath = 0.5f + 0.5f * sinf(t * 4.2f);
  float blink  = 0.5f + 0.5f * sinf(t * 5.5f);

  canvas.fillSprite(COL_BG);

  // Outer double neon bezel ring
  uint16_t outerCol = lerpColor565(COL_BG, COL_GLOW_IDLE, 0.55f + 0.45f * breath);
  uint16_t innerCol = lerpColor565(COL_BG, COL_GLOW_MAYBE, 0.30f + 0.35f * breath);
  canvas.drawCircle(120, 120, 116, outerCol);
  canvas.drawCircle(120, 120, 115, outerCol);
  canvas.drawCircle(120, 120, 110, innerCol);

  // 8 orbiting neon sparks around the perimeter
  const uint16_t *pal = COL_PALETTE[currentTheme];
  for (int i = 0; i < 8; i++) {
    float ang = t * 1.15f + (float)i * (TWO_PI / 8.0f);
    int   sx  = 120 + (int)lroundf(cosf(ang) * 101.0f);
    int   sy  = 120 + (int)lroundf(sinf(ang) * 101.0f);
    canvas.fillCircle(sx, sy, 3, pal[i]);
    canvas.drawPixel(sx - 1, sy - 1, TFT_WHITE);
  }

  // Rotated center emblem + title card
  dieSprite.fillSprite(COL_CHROMA);
  dieSprite.setTextDatum(MC_DATUM);

  // Glossy white "8" badge circle at top of emblem
  int badgeY = DIE_SPRITE_HALF - 34;
  dieSprite.fillCircle(DIE_SPRITE_HALF, badgeY, 21, TFT_WHITE);
  dieSprite.drawCircle(DIE_SPRITE_HALF, badgeY, 22, COL_GLOW_IDLE);
  dieSprite.setFont(&fonts::Font4);
  dieSprite.setTextColor(TFT_BLACK);
  dieSprite.setTextSize(1.15f);
  dieSprite.drawString("8", DIE_SPRITE_HALF, badgeY + 1);

  // Main title
  dieSprite.setFont(&fonts::Font4);
  dieSprite.setTextSize(0.88f);
  dieSprite.setTextColor(TFT_WHITE);
  dieSprite.drawString("MAGIC 8-BALL", DIE_SPRITE_HALF, DIE_SPRITE_HALF + 4);

  // Quick gesture reminder
  dieSprite.setFont(&fonts::Font0);
  dieSprite.setTextSize(1);
  dieSprite.setTextColor(COL_GLOW_MAYBE);
  dieSprite.drawString("SWIPE: MODES & PACKS", DIE_SPRITE_HALF, DIE_SPRITE_HALF + 25);

  // Pulsing "TAP TO START" prompt
  uint16_t tapCol = lerpColor565(COL_DIAG_DIM, COL_GLOW_YES, 0.35f + 0.65f * blink);
  dieSprite.setTextColor(tapCol);
  dieSprite.drawString("TAP TO START", DIE_SPRITE_HALF, DIE_SPRITE_HALF + 42);

  dieSprite.pushRotateZoomWithAA(&canvas, BOUND_CX, BOUND_CY,
                                 dieAngleDeg, 1.0f, 1.0f, COL_CHROMA);

  if (isCharging) {
    drawChargeBadgeTop();
  } else if (batVoltsSlow <= LOW_BAT_WARN_V) {
    drawLowBatBadgeTop();
  }

  canvas.pushSprite(0, 0);
}

// ============================================================
// SETUP & MAIN LOOP
// ============================================================
void setup() {
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_BAT_ADC, ADC_11db);

  // Fast deep-sleep lockout check BEFORE initializing LCD or IMU
  bool wokeFromLockout = false;
  if (lowBatLockout && esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_TIMER) {
    float vCheck = readBatteryVoltsRaw();
    if (vCheck < LOW_BAT_RECOVER_V) {
      esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);
      esp_sleep_enable_timer_wakeup((uint64_t)LOCKOUT_POLL_SEC * 1000000ULL);
      esp_deep_sleep_start();
    }
    lowBatLockout   = false;
    wokeFromLockout = true;
  } else {
    lowBatLockout = false;
  }

  gpio_deep_sleep_hold_dis();
  gpio_hold_dis((gpio_num_t)PIN_LCD_BL);

  Serial.begin(115200);
  randomSeed(esp_random());

  tft.init();
  tft.setRotation(0);
  tft.setBrightness(BRIGHT_ACTIVE);
  lastAppliedBright = BRIGHT_ACTIVE;
  currentBright     = (float)BRIGHT_ACTIVE;

  canvas.setColorDepth(16);
  canvas.setPsram(false);
  canvas.createSprite(240, 240);

  dieSprite.setColorDepth(16);
  dieSprite.setPsram(false);
  dieSprite.createSprite(DIE_SPRITE_SIZE, DIE_SPRITE_SIZE);
  dieSprite.setPivot((float)DIE_SPRITE_HALF, (float)DIE_SPRITE_HALF);

  // Core colors
  COL_BG         = canvas.color565(6, 5, 14);
  COL_DIE_WELL   = canvas.color565(8, 10, 24);
  COL_TRI_FILL   = canvas.color565(16, 28, 86);
  COL_GLOW_YES   = canvas.color565(75, 255, 130);
  COL_GLOW_MAYBE = canvas.color565(55, 225, 255);
  COL_GLOW_NO    = canvas.color565(255, 55, 135);
  COL_GLOW_IDLE  = canvas.color565(175, 90, 255);
  COL_CHG_BOLT   = canvas.color565(255, 230, 50);
  COL_CHG_AMBER  = canvas.color565(255, 165, 35);
  COL_TRAP_RED   = canvas.color565(255, 28, 48);
  COL_TRAP_CORE  = canvas.color565(24, 2, 8);
  COL_DIAG_BG    = canvas.color565(12, 16, 22);
  COL_DIAG_DIM   = canvas.color565(135, 148, 165);

  // Theme 0: NEON
  COL_PALETTE[THEME_NEON][0] = canvas.color565(255,  45, 125);
  COL_PALETTE[THEME_NEON][1] = canvas.color565( 40, 235, 255);
  COL_PALETTE[THEME_NEON][2] = canvas.color565(110, 255,  60);
  COL_PALETTE[THEME_NEON][3] = canvas.color565(255, 210,  25);
  COL_PALETTE[THEME_NEON][4] = canvas.color565(185,  70, 255);
  COL_PALETTE[THEME_NEON][5] = canvas.color565(255, 115,  30);
  COL_PALETTE[THEME_NEON][6] = canvas.color565( 45, 255, 170);
  COL_PALETTE[THEME_NEON][7] = canvas.color565(255,  80, 220);

  // Theme 1: SYNTHWAVE
  COL_PALETTE[THEME_SYNTH][0] = canvas.color565(255,  30, 140);
  COL_PALETTE[THEME_SYNTH][1] = canvas.color565(255,  80, 185);
  COL_PALETTE[THEME_SYNTH][2] = canvas.color565(165,  55, 255);
  COL_PALETTE[THEME_SYNTH][3] = canvas.color565( 35, 230, 255);
  COL_PALETTE[THEME_SYNTH][4] = canvas.color565( 85, 185, 255);
  COL_PALETTE[THEME_SYNTH][5] = canvas.color565(255, 175,  45);
  COL_PALETTE[THEME_SYNTH][6] = canvas.color565(255,  95, 115);
  COL_PALETTE[THEME_SYNTH][7] = canvas.color565(120,  90, 255);

  // Theme 2: CLASSIC LIQUID (speed-ordered: deep cobalt -> bright aqua -> splash foam)
  COL_PALETTE[THEME_CLASSIC][0] = canvas.color565( 14,  68, 185);
  COL_PALETTE[THEME_CLASSIC][1] = canvas.color565( 20,  98, 215);
  COL_PALETTE[THEME_CLASSIC][2] = canvas.color565( 28, 128, 232);
  COL_PALETTE[THEME_CLASSIC][3] = canvas.color565( 45, 160, 245);
  COL_PALETTE[THEME_CLASSIC][4] = canvas.color565( 80, 192, 250);
  COL_PALETTE[THEME_CLASSIC][5] = canvas.color565(128, 218, 255);
  COL_PALETTE[THEME_CLASSIC][6] = canvas.color565(185, 238, 255);
  COL_PALETTE[THEME_CLASSIC][7] = canvas.color565(235, 250, 255);

  // Theme 3: DESERT SAND (warm ochre, sandstone & gold tones)
  COL_PALETTE[THEME_SAND][0] = canvas.color565(214, 168,  92);
  COL_PALETTE[THEME_SAND][1] = canvas.color565(232, 186, 108);
  COL_PALETTE[THEME_SAND][2] = canvas.color565(194, 146,  74);
  COL_PALETTE[THEME_SAND][3] = canvas.color565(242, 202, 128);
  COL_PALETTE[THEME_SAND][4] = canvas.color565(178, 128,  64);
  COL_PALETTE[THEME_SAND][5] = canvas.color565(224, 174,  96);
  COL_PALETTE[THEME_SAND][6] = canvas.color565(204, 152,  82);
  COL_PALETTE[THEME_SAND][7] = canvas.color565(246, 214, 145);

  // Theme 4: SPARKS (heat-ordered: deep ember -> crimson -> orange -> gold -> white-hot)
  COL_PALETTE[THEME_SPARKS][0] = canvas.color565( 95,  14,   6);
  COL_PALETTE[THEME_SPARKS][1] = canvas.color565(165,  28,   8);
  COL_PALETTE[THEME_SPARKS][2] = canvas.color565(225,  65,  10);
  COL_PALETTE[THEME_SPARKS][3] = canvas.color565(255, 115,  16);
  COL_PALETTE[THEME_SPARKS][4] = canvas.color565(255, 168,  28);
  COL_PALETTE[THEME_SPARKS][5] = canvas.color565(255, 214,  65);
  COL_PALETTE[THEME_SPARKS][6] = canvas.color565(255, 240, 150);
  COL_PALETTE[THEME_SPARKS][7] = canvas.color565(255, 252, 235);

  loadSettingsFromNVS();

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 400000);
  initTouch();
  imuReady = initQMI8658();

  if (!imuReady) {
    canvas.fillSprite(TFT_BLACK);
    canvas.setTextDatum(MC_DATUM);
    canvas.setTextColor(TFT_RED);
    canvas.drawString("QMI8658 IMU NOT FOUND", 120, 120);
    canvas.pushSprite(0, 0);
    return;
  }

  updateBatteryAndCharge();
  spawnParticles();

  if (wokeFromLockout) {
    isCharging = true;
    showBanner("CHARGING", 1200);
  } else {
    if (appMode == MODE_STIR) {
      enterStirMode();
    } else if (appMode == MODE_BUDDY) {
      enterBuddyMode();
    } else if (appMode == MODE_TEMPEST) {
      startNewTempest(false);
    } else if (appMode == MODE_MAZE) {
      startNewMaze(false);
    }
    inSplashScreen  = true;
    splashStartMs   = millis();
    touchGuardUntil = splashStartMs + 220UL;
  }

  lastStepMicros = micros();
  lastActivityMs = millis();
  fpsWindowMs    = millis();
}

void loop() {
  if (!imuReady) return;

  unsigned long nowUs = micros();
  float dt = (nowUs - lastStepMicros) * 1e-6f;
  lastStepMicros = nowUs;
  if (dt < 0.004f) dt = 0.004f;
  if (dt > 0.028f) dt = 0.028f;

  updateIMU(dt);
  pollTouch();
  updateBatteryAndCharge();
  updatePowerManagement(dt);

  if (inDiagScreen) {
    if (millis() - lastSlowDrawMs >= 50) {
      lastSlowDrawMs = millis();
      drawDiagnosticsScreen();
    }
    delay(4);
    return;
  }

  if (inChargeDock) {
    if (millis() - lastSlowDrawMs >= 40) {
      lastSlowDrawMs = millis();
      drawChargeDockScreen();
    }
    delay(4);
    return;
  }

  if (inSplashScreen) {
    drawSplashScreen();
    return;
  }

  if (modeTransActive) {
    noteUserActivity();
    drawModeTransition();
    return;
  }

  if (appMode == MODE_MAZE) {
    if (!mazeGenerated) startNewMaze(false);
    stepMazePhysics(dt);
    drawMazeFrame();
  } else if (appMode == MODE_TEMPEST) {
    stepTempest(dt);
    drawTempestFrame();
  } else if (appMode == MODE_STIR) {
    stepStir(dt);
    drawStirFrame();
  } else if (appMode == MODE_BUDDY) {
    stepBuddy(dt);
    drawBuddyFrame();
  } else {
    updateEightBallState(dt);
    stepPhysics(dt);
    if (currentTheme == THEME_SPARKS) {
      recordTrails();
    }
    drawFrame();
  }

  fpsFrames++;
  unsigned long nowMs = millis();
  if (nowMs - fpsWindowMs >= 500) {
    simFps      = (uint16_t)((fpsFrames * 1000UL) / (nowMs - fpsWindowMs));
    fpsFrames   = 0;
    fpsWindowMs = nowMs;
  }
}