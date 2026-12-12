/*
  ============================================================================
  ESP32 CONSOLE HUB - Handheld Console & IoT Smart Hub
  ============================================================================
  Target board : ESP32 DevKit / WROOM-32
  Framework    : Arduino for ESP32 (core 2.x and 3.x compatible)
  Display      : ST7735 1.77" 160x128 SPI
  Storage      : Micro SD (shared SPI bus)
  Controls     : XY joystick + two mechanical switches
  Outputs      : Yellow LED (PWM), passive buzzer (v7 motorsuz board)
  Connectivity : Wi-Fi AP + STA, embedded web dashboard, HTTPS AI calls
  ============================================================================
  IMPORTANT HARDWARE NOTES
  - GPIO5 (SD_CS) is a boot-strapping pin. Fit a 10K pull-up resistor to
    3.3V on that line. GPIO16 (TFT_CS) is a normal output on the final v7
    schematic. The firmware drives both CS lines HIGH at boot.
  - The TFT and SD card share SCK/MOSI. Every library call is protected by
    its own chip-select transaction. This sketch additionally releases both
    CS lines after SD operations and before display operations.
  - SD module (Robo90 HW-125): the vendor lists VCC as 3.3 V to 5 V; the v11
    schematic uses VIN (5 V). Follow the labels on the module header: CS, SCK,
    MOSI, MISO, VCC, GND. The card must be FAT32 (MBR); exFAT and NTFS cannot
    be mounted by the ESP32 SD library. When mounting fails, the firmware
    probes the card over SPI and prints the reason on serial and CARD INFO.
  - The vibration motor must be driven through the specified 2N2222 stage
    and a 1N4007 flyback diode. Do not drive the motor directly from GPIO27.
  - The 5V passive buzzer is driven by a PWM signal from GPIO26.
  ============================================================================
  FEATURES
  - Settings > CALIBRATE JOYSTICK runs a five-step on-device wizard:
    centre first, then left, right, up and down. It stores per-axis
    min/centre/max and inversion flags in NVS and applies them immediately.
  - The SD card gets /retro_go (and everything under it) plus the legacy
    /games folder at mount time. RETRO GAMES > RETRO GO (or
    Settings > ROM LIBRARY) opens the Retro-Go collection: /retro_go/roms/*
    first, then the legacy /games/gb and /games/gbc folders.
    The Retro-Go collection also owns the on-card documents:
    SOHBET_GECMISI.md, GELISTIRICI_NOTLARI.md, YAPILACAKLAR.md and
    EKSTRA_PROJELER/ (notes, extra developer projects, todo list).
    - Game Boy / Game Boy Color games run ON THE DEVICE through the
      tvecera gbc-rtc-fix Peanut-GB core (full-colour GBC, MIT licence,
      no PSRAM required). ROM files stay on the SD card and are
      streamed in 16 KB banks. Plain Game Boy cartridges play in
      classic green, Game Boy Color cartridges play in full colour.
    Controls: joystick = D-pad, S1 = A, S2 = B, joystick click =
    START, S1+S2 = SELECT, hold START 1.5 s = save and exit.
    MBC3 clock cartridges (Pokemon Gold/Silver/Crystal) keep time in a
    .rtc file next to the ROM.
    Game Boy Advance is NOT supported: the ESP32 WROOM-32 cannot
    emulate GBA and no GBA core is included. The old /games/gba folder is
    no longer scanned; /games/gbc is the Game Boy Color folder.
  ============================================================================
*/

#include <WiFi.h>
#include <WebServer.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include <time.h>
#include <SPI.h>
#include <SD.h>
#include <errno.h>
#if __has_include(<rom/miniz.h>)
#include <rom/miniz.h>
#else
#include <miniz.h>
#endif
#include <Preferences.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>
#include <ArduinoJson.h>

// Peanut-GB is a single-file Game Boy / Game Boy Color emulator.
void audio_write(uint16_t address, uint8_t value);
uint8_t audio_read(uint16_t address);
extern bool gbRunning;
uint8_t gbAudioRegisters[0x30] = {};
uint16_t gbAudioToneHz = 0;
uint32_t gbAudioToneUntil = 0;

#define ENABLE_SOUND 1
//
// The bundled peanut_gb.h is the tvecera gbc-rtc-fix fork (the code behind
// upstream PR #93): full Game Boy Color support, MBC RTC ticking, correct
// CGB sprite priority and double-speed serial timing.
//
// Two compile-time switches tune it for this board:
//  - PEANUT_FULL_GBC_SUPPORT 1: enables the CGB core (extra 32K WRAM +
//    8K VRAM inside the context, palette registers, HDMA). Without it,
//    CGB-only cartridges cannot run at all.
//  - PEANUT_GB_HIGH_LCD_ACCURACY 0: uses the fast scanline renderer.
//    Accuracy mode costs ~25% more CPU per frame.
#define PEANUT_FULL_GBC_SUPPORT 1
#define PEANUT_GB_HIGH_LCD_ACCURACY 0
#include "peanut_gb.h"

#ifndef ESP_ARDUINO_VERSION_MAJOR
#define ESP_ARDUINO_VERSION_MAJOR 2
#endif

#ifndef TFT_INIT_MODE
// Most 1.77" 160x128 ST7735 modules use the black-tab initialisation.
// Change this single define to INITR_GREENTAB if your module has a green tab.
#define TFT_INIT_MODE INITR_BLACKTAB
#endif

// ---------------------------------------------------------------------------
// PIN MAP - matched to devre-semasi-FINAL-v7 (motorsuz)
// ---------------------------------------------------------------------------
// TFT chip select is GPIO16 on the final schematic. GPIO15 is a strapping
// pin and is deliberately left unconnected there, so it must not be driven.
constexpr uint8_t PIN_TFT_CS   = 16;
constexpr uint8_t PIN_TFT_DC   = 2;
constexpr uint8_t PIN_TFT_RST  = 4;

constexpr uint8_t PIN_SD_CS    = 5;
constexpr uint8_t PIN_SPI_MOSI = 23;
constexpr uint8_t PIN_SPI_MISO = 19;
constexpr uint8_t PIN_SPI_SCK  = 18;

constexpr uint8_t PIN_JOY_X    = 34;
constexpr uint8_t PIN_JOY_Y    = 35;
constexpr uint8_t PIN_JOY_SW   = 32;

constexpr uint8_t PIN_SW1      = 33;
constexpr uint8_t PIN_SW2      = 14;

constexpr uint8_t PIN_LED      = 25;
constexpr uint8_t PIN_BUZZER   = 26;
// The motor-less board has no vibration motor: GPIO27 is left free.
// Haptics are routed to the buzzer so feedback still reaches the player.

// Joystick direction detection. Values are percentages of the calibrated
// travel on each side of the centre position.
constexpr uint8_t JOY_TRIGGER_PCT = 40;
constexpr uint8_t JOY_RELEASE_PCT = 20;

// ---------------------------------------------------------------------------
// PWM / LEDC
// ---------------------------------------------------------------------------
constexpr uint8_t  LED_LEDC_CHANNEL    = 0;
constexpr uint8_t  BUZZER_LEDC_CHANNEL = 1;
constexpr uint32_t LED_PWM_FREQ        = 5000;
constexpr uint8_t  LED_PWM_BITS        = 8;
constexpr uint32_t BUZZER_PWM_FREQ     = 2000;
constexpr uint8_t  BUZZER_PWM_BITS     = 10;

// ---------------------------------------------------------------------------
// NETWORK / APPLICATION
// ---------------------------------------------------------------------------
const char* AP_SSID = "ESP32_Console_Hub";
const char* FW_VERSION = "7.6.0";
constexpr char AP_PASSWORD_CHARS[] =
    "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789";

constexpr uint16_t WEB_PORT = 80;
constexpr uint32_t WIFI_RETRY_MS = 30000;
constexpr uint32_t WIFI_CONNECT_TIMEOUT_MS = 15000;
constexpr uint8_t WIFI_SAVED_MAX = 5;

constexpr uint8_t MSG_SLOTS = 10;
constexpr uint8_t MSG_MAX_LEN = 120;
constexpr uint8_t MSG_VISIBLE = 5;

constexpr int AI_RESPONSE_MAX = 3800;
// The ST7735 default font is 6 px wide: 26 characters fit across 160 px.
constexpr int AI_LINE_MAX = 160;
constexpr int AI_LINE_WIDTH = 27;
constexpr int AI_VISIBLE_LINES = 10;

constexpr uint32_t AI_LOG_ROTATE_BYTES = 262144;
const char* AI_LOG_PATH = "/ai_logs.txt";
const char* AI_LOG_OLD_PATH = "/ai_logs.old";

// 10 MHz keeps 16 KB ROM bank reads short enough for smooth emulation.
// initSdCard() falls back to 4 MHz if the card will not mount this fast.
constexpr uint32_t SD_SPI_HZ = 10000000;

// SD layout for game ROMs.
// Retro-Go collection (v3.0.0) lives in /retro_go and is the primary
// location; the legacy /games tree is kept working for existing cards.
// The game-kind enum and state must live near the top: Arduino compiles
// top-to-bottom and generates prototypes only for functions — never for
// variables or enums used in parameters.
enum RetroGameKind : uint8_t {
  RG_KIND_GB = 0,     // Game Boy / Game Boy Color ROM on the SD card
  RG_KIND_SNAKE,
  RG_KIND_2048,
  RG_KIND_BREAKER
};

const char* RETRO_GO_DIR = "/retro_go";
const char* RETRO_GO_ROMS_DIR = "/retro_go/roms";
const char* RETRO_GO_GB_DIR = "/retro_go/roms/gb";
const char* RETRO_GO_GBC_DIR = "/retro_go/roms/gbc";
const char* RETRO_GO_EXTRA_DIR = "/retro_go/ekstra_projeler";

const char* GAMES_DIR = "/games";
const char* ROM_DIR_GB = "/games/gb";
const char* ROM_DIR_GBC = "/games/gbc";

// ---------------------------------------------------------------------------
// COLOURS (RGB565)
// ---------------------------------------------------------------------------
#define C_BG       0x0000
#define C_HEADER   0x10A2
#define C_PANEL    0x18E3
#define C_PANEL2   0x2104
#define C_ACCENT   0x07FF
#define C_ACCENT2  0xFD20
#define C_GREEN    0x07E0
#define C_RED      0xF800
#define C_YELLOW   0xFFE0
#define C_TEXT     0xFFFF
#define C_MUTED    0x8410
#define C_GAME_BG  0x0208

// ---------------------------------------------------------------------------
// GLOBAL OBJECTS
// ---------------------------------------------------------------------------
// Forward declarations for the Retro-Go entry points. The real definitions
// sit later in the file (next to the Retro-Go code); declaring them here
// lets handleGamesMenuInput() call them even though it is defined earlier.
// Ardunio generates prototypes for free functions automatically, so these
// are only a belt-and-braces for readability.
void openRomLibrary();
void openGbcLibrary();
void startRetroGoMenu();
void openBooksLibrary();
void drawBooksScreen();
void drawEbookReaderScreen();
void handleBooksInput();
void handleEbookReaderInput();
bool loadPdfTextPage(uint16_t page);
void scanBooks();
void drawStockGamesScreen();
void handleStockGamesInput();
void startMazeGame();
void drawMazeScreen();
void handleMazeInput();
void drawStockArcadeScreen();
void handleStockArcadeInput();
void updateStockArcadeGame();
void doomDumpDebug();
void startDoomGame();
void drawDoomScreen();
void handleDoomInput();
void updateDoomGame();
void doomShot();
void doomDamage();

Adafruit_ST7735 tft(PIN_TFT_CS, PIN_TFT_DC, PIN_TFT_RST);
WebServer server(WEB_PORT);
Preferences prefs;
bool prefsReady = false;

// ---------------------------------------------------------------------------
// APPLICATION STATE
// ---------------------------------------------------------------------------
enum Screen : uint8_t {
  SCREEN_MENU = 0,
  SCREEN_GAME,
  SCREEN_MESSAGES,
  SCREEN_MESSAGE_DETAIL,
  SCREEN_LIGHT,
  SCREEN_AI,
  SCREEN_SETTINGS,
  SCREEN_JOY_CAL,
  SCREEN_ROM_LIBRARY,
  SCREEN_EMULATOR,
  SCREEN_GAMES_MENU,
  SCREEN_RETRO_GAMES,
  SCREEN_RETRO_RUN,
  SCREEN_STOCK_GAMES,
  SCREEN_STOCK_ARCADE,
  SCREEN_STOCK_DOOM,
  SCREEN_STOCK_MAZE,
  SCREEN_KEYBOARD,
  SCREEN_BOOKS,
  SCREEN_EBOOK_READER
};

// Calibration wizard states. Declared early so the Arduino prototype
// generator can resolve the type used by startCalStep().
enum CalStep : uint8_t {
  CAL_INTRO = 0,
  CAL_CENTER,
  CAL_LEFT,
  CAL_RIGHT,
  CAL_UP,
  CAL_DOWN,
  CAL_DONE,
  CAL_FAIL
};

Screen currentScreen = SCREEN_MENU;
bool forceRedraw = true;
uint32_t rebootAt = 0;
uint32_t lastSettingsRefresh = 0;

const char* menuItems[6] = {
  "RETRO GAMES",
  "MESSAGES",
  "LIGHT & POWER",
  "AI DEV CONSOLE",
  "SETTINGS",
  "E-READER"
};
uint8_t menuIndex = 0;

constexpr uint8_t SETTINGS_ROWS = 3;
const char* settingsLabels[SETTINGS_ROWS] = {
  "CALIBRATE JOYSTICK",
  "RESET JOY CAL",
  "ROM LIBRARY"
};
uint8_t settingsRow = 0;

// ---------------------------------------------------------------------------
// ROM LIBRARY
// ---------------------------------------------------------------------------
constexpr uint8_t ROM_MAX_ENTRIES = 128;
constexpr uint8_t ROM_VISIBLE_ROWS = 8;
// Long ROM names used to be cut to 39 characters and the cut name was then
// used as the SD path. Opening such a file failed with "ROM dosyasi
// acilamadi". Keep the complete name and path here; only the label drawn on
// the 160 px screen is shortened.
constexpr uint16_t ROM_PATH_MAX = 160;

struct RomEntry {
  char name[96];
  char path[ROM_PATH_MAX];
  uint32_t size;
  bool gbc;   // header asked for colour (0x80/0xC0): plays in full CGB colour
};

RomEntry romEntries[ROM_MAX_ENTRIES];
uint8_t romCount = 0;
uint8_t romIndex = 0;

// ---------------------------------------------------------------------------
// PERSISTENT / OUTPUT STATE
// ---------------------------------------------------------------------------
bool ledOn = false;
uint8_t ledBrightness = 128;
bool ecoMode = false;

// 2048 / Breaker best-score boot values, read from NVS in loadSettings().
// The real game globals are defined late in the file; the games copy these
// into tgBest/brBest when they start.
uint32_t tgBestBoot = 0;
uint32_t brBestBoot = 0;

bool hapticActive = false;
uint32_t hapticEndAt = 0;

bool buzzerActive = false;
uint32_t buzzerEndAt = 0;

// ---------------------------------------------------------------------------
// MESSAGES
// ---------------------------------------------------------------------------
struct MessageRecord {
  char text[MSG_MAX_LEN + 1];
  uint32_t uptimeMs;
};

MessageRecord messages[MSG_SLOTS];
uint8_t msgCount = 0;
uint8_t msgNext = 0;
uint8_t messageIndex = 0;

bool popupActive = false;
bool popupDirty = false;
uint32_t popupUntil = 0;
char popupTitle[20] = "NEW MESSAGE";
char popupText[MSG_MAX_LEN + 1];

char detailText[MSG_MAX_LEN + 1];
int detailScroll = 0;

// ---------------------------------------------------------------------------
// ON-SCREEN VIRTUAL KEYBOARD (Message & Developer / AI Terminal)
// ---------------------------------------------------------------------------
enum KeyboardTarget : uint8_t {
  KB_TARGET_MESSAGE = 0,
  KB_TARGET_DEV_AI = 1
};

KeyboardTarget kbTarget = KB_TARGET_MESSAGE;
char kbBuffer[80] = "";
uint8_t kbBufferLen = 0;
int8_t kbRow = 0;
int8_t kbCol = 0;

const char* const KB_KEYS[5][10] = {
  {"A", "B", "C", "D", "E", "F", "G", "H", "I", "J"},
  {"K", "L", "M", "N", "O", "P", "Q", "R", "S", "T"},
  {"U", "V", "W", "X", "Y", "Z", "0", "1", "2", "3"},
  {"4", "5", "6", "7", "8", "9", ".", ",", "?", "!"},
  {"SPC", "SPC", "_", "-", ":", "/", "@", "#", "SIL", "OK"}
};

void openKeyboard(KeyboardTarget target);
void drawKeyboardScreen();

// ---------------------------------------------------------------------------
// ADVANCED CUSTOMIZATION, REMINDERS & GAME MAKER
// ---------------------------------------------------------------------------
uint8_t currentTheme = 1;
uint16_t themeAccent = 0x07FF;
uint16_t themeAccent2 = 0xFD20;

void applyTheme(uint8_t t) {
  if (t < 1 || t > 5) t = 1;
  currentTheme = t;
  switch (t) {
    case 1: themeAccent = 0x07FF; themeAccent2 = 0xFD20; break; // Cyberpunk Cyan
    case 2: themeAccent = 0x07E0; themeAccent2 = 0xFFE0; break; // Matrix Green
    case 3: themeAccent = 0xFD20; themeAccent2 = 0xFFE0; break; // Retro Amber
    case 4: themeAccent = 0xF81F; themeAccent2 = 0x07FF; break; // Synthwave Purple/Cyan
    case 5: themeAccent = 0xFFFF; themeAccent2 = 0x8410; break; // Monochrome Classic
    default: themeAccent = 0x07FF; themeAccent2 = 0xFD20; break;
  }
  if (prefsReady) {
    Preferences p;
    if (p.begin("console", false)) {
      p.putUChar("theme", currentTheme);
      p.end();
    }
  }
}

struct ReminderItem {
  bool active;
  uint32_t triggerAtMillis;
  uint32_t dueEpoch;
  uint16_t durationMins;
  bool epochBased;
  char text[36];
};

ReminderItem reminders[4] = {
  {false, 0, 0, 0, false, ""},
  {false, 0, 0, 0, false, ""},
  {false, 0, 0, 0, false, ""},
  {false, 0, 0, 0, false, ""}
};

void checkReminders();
int8_t scheduleReminder(uint16_t minutes, const String& text);
String fetchWeather(const String& city, String& error);
void handleWeatherPost();
void handleTodosGet();
void handleTodosPost();

char customGameName[24] = "OZEL OYUN";
uint8_t customGameTemplate = 1; // SHOOTER default
bool customGameActive = false;

void handleKeyboardInput();
void sendKeyboardText();
String defaultModelFor(const String& provider);


// ---------------------------------------------------------------------------
// AI CONSOLE
// ---------------------------------------------------------------------------
String lastAiResponse;
String lastAiPrompt;
String lastAiProvider;
String lastAiModel;
String lastAiError;
bool aiHasResponse = false;
bool aiBusy = false;
bool aiLinesDirty = true;
int lastAiHttpCode = 0;

char aiLines[AI_LINE_MAX][AI_LINE_WIDTH];
int aiLineCount = 0;
int aiScroll = 0;
char asciiScratch[AI_RESPONSE_MAX + 128];

// ---------------------------------------------------------------------------
// WIFI / SD
// ---------------------------------------------------------------------------
char staSsid[33] = {0};
char staPass[65] = {0};
char savedWifiSsids[WIFI_SAVED_MAX][33] = {};
char savedWifiPasswords[WIFI_SAVED_MAX][65] = {};
uint8_t savedWifiCount = 0;
uint8_t wifiAttemptIndex = 0;
bool staConnecting = false;
uint32_t lastStaAttempt = 0;

bool sdReady = false;
uint32_t lastSdTry = 0;
// Filled in by the raw SPI probe after a failed mount.  Two short ASCII lines
// that fit the 160 px display: the CARD INFO screen and /status print them so
// "SD not detected" says *why* instead of leaving the card unplugged forever.
const char* sdDiagLine1 = "SD kart okunamadi";
const char* sdDiagLine2 = "15 sn'de bir tekrar dener";
File romUploadFile;
String romUploadTarget;
String romUploadTempTarget;
uint32_t romUploadBytes = 0;
bool romUploadFailed = false;
String romUploadError;

constexpr uint8_t BOOK_MAX_ENTRIES = 32;
constexpr uint8_t BOOK_VISIBLE_ROWS = 8;
constexpr uint16_t BOOK_PATH_MAX = 128;
constexpr size_t PDF_STREAM_MAX = 16384;
constexpr size_t PDF_TEXT_MAX = 2048;
struct BookEntry {
  char name[96];
  char path[BOOK_PATH_MAX];
  uint32_t size;
};
BookEntry bookEntries[BOOK_MAX_ENTRIES];
uint8_t bookCount = 0;
uint8_t bookIndex = 0;
uint16_t ebookPage = 0;
uint16_t ebookScroll = 0;
char ebookPageText[PDF_TEXT_MAX];
char ebookLines[AI_LINE_MAX][AI_LINE_WIDTH];
char ebookCandidate[PDF_TEXT_MAX];
char ebookResult[PDF_TEXT_MAX];
char ebookAscii[PDF_TEXT_MAX];
int ebookLineCount = 0;
File bookUploadFile;
String bookUploadTarget;
String bookUploadTempTarget;
uint32_t bookUploadBytes = 0;
bool bookUploadFailed = false;
String bookUploadError;
bool bookUploadHeaderChecked = false;
uint8_t bookUploadHeader[5] = {};
uint8_t bookUploadHeaderLength = 0;
char ebookError[64] = {0};

// ---------------------------------------------------------------------------
// LIGHT SCREEN
// ---------------------------------------------------------------------------
uint8_t lightRow = 0;

// ---------------------------------------------------------------------------
// SNAKE GAME
// ---------------------------------------------------------------------------
constexpr int SNAKE_COLS = 20;
constexpr int SNAKE_ROWS = 13;
constexpr int SNAKE_CELL = 8;
constexpr int SNAKE_PLAY_Y = 14;
constexpr int SNAKE_MAX = SNAKE_COLS * SNAKE_ROWS;

int snakeX[SNAKE_MAX];
int snakeY[SNAKE_MAX];
int snakeLen = 0;
int snakeDirX = 1;
int snakeDirY = 0;
int snakeNextDirX = 1;
int snakeNextDirY = 0;
int foodX = 0;
int foodY = 0;
int snakeScore = 0;
int snakeHighScore = 0;
bool snakeGameOver = false;
bool snakePaused = false;
uint32_t snakeLastMove = 0;
Screen snakeReturnScreen = SCREEN_MENU;

enum StockArcadeKind : uint8_t {
  STOCK_ARCADE_FLAPPY = 0,
  STOCK_ARCADE_DASH
};
constexpr uint8_t STOCK_GAMES_ROWS = 5;
uint8_t stockGamesIndex = 0;
StockArcadeKind stockArcadeKind = STOCK_ARCADE_FLAPPY;
int16_t stockPlayerY = 58;
int16_t stockPlayerVelocity = 0;
int16_t stockObstacleX = 160;
int16_t stockObstacleGapY = 59;
int16_t stockObstacleWidth = 19;
uint16_t stockArcadeScore = 0;
uint32_t stockArcadeLastFrame = 0;
bool stockArcadeGameOver = false;
bool stockArcadeJumpQueued = false;

// ---------------------------------------------------------------------------
// STOCK GAMES > DOOM (raycaster, no extra RAM or ROM file needed)
// ---------------------------------------------------------------------------
// The full Doom engine (doomgeneric) needs PSRAM and a 4 MB WAD, neither of
// which this board has: 4 MB flash is already ~90 % used and there is no
// external RAM.  What runs here is a Doom-style raycaster rendered on the
// ST7735: the automap from E1M1's start room, the same key/exit goal, and
// hand-drawn sprite textures, all computed from code (no PROGMEM arrays).
constexpr uint8_t DOOM_MAP_W = 24;
constexpr uint8_t DOOM_MAP_H = 24;
constexpr uint8_t DOOM_VIEW_H = 96;          // 3D viewport: y 14..109
constexpr uint8_t DOOM_TEX = 32;             // texture size, power of two
constexpr uint8_t DOOM_WEAPON_H = 24;
constexpr int16_t DOOM_MOVE_STEP = 20;       // milli-units per frame (5 units/s)
constexpr int16_t DOOM_MOVE_SIDE = 14;
constexpr uint16_t DOOM_TURN_STEP = 8;       // degrees per frame
constexpr uint16_t DOOM_HALF_FOV = 32;       // 64 degree field of view
constexpr uint16_t DOOM_MAX_DIST = 700;
constexpr uint8_t DOOM_SHADES = 16;          // distance bands before fog
constexpr uint8_t DOOM_TARGETS = 3;
constexpr int16_t DOOM_HIT_RADIUS = 4500;    // shot range, milli-units (4.5 cells)
constexpr uint8_t DOOM_AMMO_START = 40;

// 0 = empty, 1..5 = walls.  A long corridor with three rooms is what the
// renderer handles best on this panel: the wall painter and the collision
// test stay exact, and every room is reachable from the start.
const uint8_t doomMap[DOOM_MAP_H][DOOM_MAP_W] = {
  {1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1},
  {1,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,1},
  {1,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,1},
  {1,0,0,1,1,1,1,1,1,0,0,0,0,0,0,1,1,1,1,1,1,0,0,1},
  {1,0,0,1,0,0,0,0,1,0,0,0,0,0,0,1,0,0,0,0,1,0,0,1},
  {1,0,0,1,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,1,0,0,1},
  {1,0,0,1,0,0,0,0,1,0,0,0,0,0,0,1,0,0,0,0,1,0,0,1},
  {1,0,0,1,1,1,0,1,1,0,0,0,0,0,0,1,1,0,1,1,1,0,0,1},
  {1,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,1},
  {1,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,1},
  {1,0,0,1,1,1,1,1,1,0,0,0,0,0,0,1,1,1,1,1,1,0,0,1},
  {1,0,0,1,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,1,0,0,1},
  {1,0,0,1,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,1,0,0,1},
  {1,0,0,1,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,1,0,0,1},
  {1,0,0,1,1,1,1,1,1,0,0,0,0,0,0,1,1,1,1,1,1,0,0,1},
  {1,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,1},
  {1,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,1},
  {1,0,0,1,1,1,1,1,1,0,0,0,0,0,0,1,1,1,1,1,1,0,0,1},
  {1,0,0,1,0,0,0,0,1,0,0,0,0,0,0,1,0,0,0,0,1,0,0,1},
  {1,0,0,1,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,1,0,0,1},
  {1,0,0,1,0,0,0,0,1,0,0,0,0,0,0,1,0,0,0,0,1,0,0,1},
  {1,0,0,1,1,1,1,1,1,0,0,0,0,0,0,1,1,1,1,1,1,0,0,1},
  {1,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,1},
  {1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1}
};

// Coordinates are milli-units: 1000 = one map cell.  The player starts in the
// north-west room facing east, like the E1M1 start.
int32_t doomPX = 12500;
int32_t doomPY = 2500;
uint16_t doomAngle = 0;            // 0 = east, 90 = south, clockwise
uint8_t doomAmmo = DOOM_AMMO_START;
uint8_t doomKills = 0;
bool doomGameOver = false;
bool doomWon = false;
bool doomFiring = false;
uint8_t doomMuzzle = 0;            // frames left of the muzzle flash
uint8_t doomHurt = 0;              // frames left of the red damage flash
int16_t doomBobPhase = 0;
uint32_t doomLastFrame = 0;
uint32_t doomLastHitAt = 0;
int16_t doomDepth[160];
uint8_t doomHitFlash[DOOM_TARGETS];

struct DoomTarget {
  int16_t x;
  int16_t y;
  uint8_t hp;
  bool alive;
};

// Three fixed targets in the corridor, each with its own wall texture, so the
// whole 3D view is procedural: the wall painter draws them where they stand.
DoomTarget doomTargets[DOOM_TARGETS] = {
  {12500, 7500, 3, true},
  {10500, 14000, 3, true},
  {14500, 20000, 3, true}
};

// Ammo pickups scattered in the corridor.
struct DoomPickup {
  int16_t x;
  int16_t y;
  bool alive;
};

DoomPickup doomAmmoBoxes[2] = {
  {7000, 8500, true},
  {17000, 15000, true}
};

// ---------------------------------------------------------------------------
// INPUT DEVICES
// ---------------------------------------------------------------------------
struct DebouncedButton {
  uint8_t pin;
  bool stableState;
  bool lastReading;
  uint32_t lastChange;
  bool pressEvent;

  void begin(uint8_t p) {
    pin = p;
    pinMode(pin, INPUT_PULLUP);
    stableState = HIGH;
    lastReading = HIGH;
    lastChange = millis();
    pressEvent = false;
  }

  void update() {
    bool reading = digitalRead(pin);
    if (reading != lastReading) {
      lastReading = reading;
      lastChange = millis();
    }
    if ((millis() - lastChange) >= 25 && reading != stableState) {
      stableState = reading;
      if (stableState == LOW) {
        pressEvent = true;
      }
    }
  }

  bool takePress() {
    if (pressEvent) {
      pressEvent = false;
      return true;
    }
    return false;
  }
};

DebouncedButton btnSelect;
DebouncedButton btnBack;
DebouncedButton btnJoy;

struct JoystickState {
  int x;
  int y;
  bool upHeld;
  bool downHeld;
  bool leftHeld;
  bool rightHeld;
  bool upEvent;
  bool downEvent;
  bool leftEvent;
  bool rightEvent;

  // Calibration is stored as raw 12-bit ADC counts. min/max are the observed
  // mechanical limits on each side of the centre, so a cheap stick with a
  // short travel still reaches 100% at its own edge.
  int16_t centerX;
  int16_t centerY;
  int16_t minX;
  int16_t maxX;
  int16_t minY;
  int16_t maxY;
  bool invertX;
  bool invertY;
  bool calibrated;

  JoystickState() {
    x = 2048;
    y = 2048;
    upHeld = downHeld = leftHeld = rightHeld = false;
    upEvent = downEvent = leftEvent = rightEvent = false;
    resetCalibration();
  }

  void begin() {
    pinMode(PIN_JOY_SW, INPUT_PULLUP);
    analogReadResolution(12);
    x = analogRead(PIN_JOY_X);
    y = analogRead(PIN_JOY_Y);
    upHeld = downHeld = leftHeld = rightHeld = false;
    upEvent = downEvent = leftEvent = rightEvent = false;
  }

  // Wiring defaults for this console (devre-semasi-FINAL-v7): the stick's
  // two potentiometers are mounted rotated, so a raw X maximum is physically
  // DOWN, not right, and a raw Y maximum is physically RIGHT, not down.
  // Both axes therefore start out inverted; the calibration wizard can still
  // flip them if the stick is rewired.
  void resetCalibration() {
    centerX = 2048;
    centerY = 2048;
    minX = 200;
    maxX = 3900;
    minY = 200;
    maxY = 3900;
    invertX = true;
    invertY = true;
    calibrated = false;
  }

  void setCalibration(int16_t cx, int16_t cy, int16_t x0, int16_t x1,
                      int16_t y0, int16_t y1, bool invX, bool invY) {
    centerX = constrain(cx, 100, 3995);
    centerY = constrain(cy, 100, 3995);
    minX = constrain(x0, 0, (int)centerX - 100);
    maxX = constrain(x1, (int)centerX + 100, 4095);
    minY = constrain(y0, 0, (int)centerY - 100);
    maxY = constrain(y1, (int)centerY + 100, 4095);
    invertX = invX;
    invertY = invY;
    calibrated = true;
  }

  // Returns -100..100. Positive means the raw value is above the centre.
  int axisPercent(int raw, int16_t c, int16_t lo, int16_t hi) const {
    if (raw >= c) {
      int span = (int)hi - (int)c;
      if (span < 100) span = 100;
      int p = ((raw - c) * 100) / span;
      if (p > 100) p = 100;
      return p;
    }
    int span = (int)c - (int)lo;
    if (span < 100) span = 100;
    int p = ((c - raw) * 100) / span;
    if (p > 100) p = 100;
    return -p;
  }

  // Physical horizontal position: positive = RIGHT.
  int percentX() const {
    int p = axisPercent(x, centerX, minX, maxX);
    return invertX ? -p : p;
  }

  // Physical vertical position: positive = DOWN.
  int percentY() const {
    int p = axisPercent(y, centerY, minY, maxY);
    return invertY ? -p : p;
  }

  void update() {
    int rawX = analogRead(PIN_JOY_X);
    int rawY = analogRead(PIN_JOY_Y);
    x = (x * 3 + rawX) / 4;
    y = (y * 3 + rawY) / 4;

    int px = percentX();
    int py = percentY();

    // Hysteresis: a direction starts at 40% travel and only releases when the
    // stick returns inside 20%, which prevents jitter at the threshold.
    // Raw X drives the vertical axis and raw Y the horizontal one on this
    // stick; the signs are already flipped by invertX/invertY above, so
    // positive px means RIGHT and positive py means DOWN.
    bool right = rightHeld ? (px >= (int)JOY_RELEASE_PCT) : (px >= (int)JOY_TRIGGER_PCT);
    bool left = leftHeld ? (px <= -(int)JOY_RELEASE_PCT) : (px <= -(int)JOY_TRIGGER_PCT);
    bool down = downHeld ? (py >= (int)JOY_RELEASE_PCT) : (py >= (int)JOY_TRIGGER_PCT);
    bool up = upHeld ? (py <= -(int)JOY_RELEASE_PCT) : (py <= -(int)JOY_TRIGGER_PCT);

    if (up && !upHeld) upEvent = true;
    if (down && !downHeld) downEvent = true;
    if (left && !leftHeld) leftEvent = true;
    if (right && !rightHeld) rightEvent = true;

    upHeld = up;
    downHeld = down;
    leftHeld = left;
    rightHeld = right;
  }

  bool takeUp() {
    bool e = upEvent;
    upEvent = false;
    return e;
  }
  bool takeDown() {
    bool e = downEvent;
    downEvent = false;
    return e;
  }
  bool takeLeft() {
    bool e = leftEvent;
    leftEvent = false;
    return e;
  }
  bool takeRight() {
    bool e = rightEvent;
    rightEvent = false;
    return e;
  }
  void clearEdges() {
    upEvent = downEvent = leftEvent = rightEvent = false;
  }
};

JoystickState joystick;

// ---- generated prototypes ----
void openRomLibrary();
void drawGamesMenuScreen();
void drawRetroRunScreen();
void startRetroGame(RetroGameKind kind);
void updateRetroGame();
void leaveRetroRun();
void handleRetroRunInput();
void drawRetroMenuScreen();
void drawRetroLibScreen();
void startRetroLib();
void handleRetroLibInput();
void drawRetroGamesScreen();
void drawRetroCardInfo();
void start2048Game();
void handle2048Swipe(int8_t dx, int8_t dy);
void update2048Game();
void draw2048Screen();
void startBreakerGame();
void updateBreakerGame();
void drawBreakerScreen();
void startSnakeGame();
void drawSnakeScreen();
void updateSnakeGame();
void safeChipSelects();
void releaseSpiBus();
int imin(int a, int b);
int imax(int a, int b);
void formatUptime(uint32_t milliseconds, char* out, size_t outSize);
void sanitizeAscii(const char* input, char* output, size_t outSize);
int wrapText(const char* src, int maxChars, char* out, int stride, int maxLines);
void oneLineCopy(const char* src, char* out, size_t outSize, size_t maxChars);
void loadSettings();
void saveJoystickCalibration();
void saveLedSettings();
void applyLedOutput();
void initPwmOutputs();
void buzzerTone(uint16_t frequency);
void buzzerOff();
void startBeep(uint16_t frequency, uint16_t durationMs);
void handleInputs();
void handleInputsCalibrate();
void handleBeepPost();
void updateBuzzer();
void hapticPulse(uint16_t durationMs);
void hapticOff();
void updateHaptic();
void setLedState(bool on, bool persist);
void setLedBrightness(uint8_t brightness, bool persist);
void setEcoMode(bool enabled, bool persist);
void bootSdPump(uint8_t notes);
void writeIfMissing(const char* path, const char* const* lines, uint8_t count);
void ensureRetroGoFolders();
void ensureGameFolders();
bool initSdCard();
void maintainSdCard();
void checkReminders();
bool appendAiLog(const String& provider, const String& model,
                 const String& prompt, const String& content,
                 bool success, int httpCode);
bool addMessage(const String& incoming);
uint32_t getMessageAge(uint8_t index);
bool notifyIncomingMessage(const String& text);
void clearMessages();
void startStaConnection(const String& ssid, const String& password, bool save);
void forgetStaConnection();
void setupWifi();
void maintainWifi();
void drawHeader(const char* title, uint16_t accent);
void drawFooter(const char* text);
void drawMenuScreen();
void drawMessagesScreen();
void drawMessageDetailScreen();
void drawLightScreen();
void drawAiScreen();
void drawSettingsScreen();
void startCalStep(CalStep step);
void beginJoystickCalibration();
void calFail(const char* message);
void drawCalProgressBar(uint32_t elapsed, uint32_t total);
void drawJoyCalScreen();
int calExcursion(int16_t lo, int16_t hi, int16_t center);
void finishJoystickCalibration();
void updateCalibration();
void resetJoystickCalibration();
bool endsWithNoCase(const char* text, const char* suffix);
bool isRomFileName(const char* name);
int romNameCompare(const char* a, const char* b);
bool buildRomPath(char* out, size_t outSize, const char* dir, const char* name);
int scanRomsIn(const char* path, uint8_t& count, uint8_t depth);
void sortRomEntries();
void scanRoms();
void drawRomLibraryScreen();
void handleGamesMenuInput();
void startRetroGoMenu();
void enterRetroMenuItem();
void handleRetroMenuInput();
void tgPlaceRandomTile();
void tgSaveBest();
bool tgMoveLine(uint8_t* line, uint8_t len);
bool tgCanMove();
void brSaveBest();
void brResetBall();
void brErasePrevFrame();
void brDrawBricks();
void brHitBrickAt(int px, int py);
uint16_t miniRandom();
int16_t miniRandRange(int16_t lo, int16_t hi);
void miniBeepOK();
void miniBeepBad();
void miniBeepWin();
void miniHeader(const char* title);
void miniFooter(const char* text);
void miniReset();
void miniSaveBest();
uint16_t miniSpeed(uint8_t index);
void miniPaddleUpdate(uint8_t index);
void miniPaddleDraw(uint8_t index);
void miniShooterUpdate(uint8_t index);
void miniShooterDraw(uint8_t index);
void miniMazeUpdate(uint8_t index);
void miniMazeDraw(uint8_t index);
void miniGridLogicUpdate(uint8_t index);
void miniGridLogicDraw(uint8_t index);
void miniMemoryUpdate(uint8_t index);
void miniMemoryDraw(uint8_t index);
void miniReflexUpdate(uint8_t index);
void miniReflexDraw(uint8_t index);
void miniLuckUpdate(uint8_t index);
void miniLuckDraw(uint8_t index);
void miniPairsUpdate(uint8_t index);
void miniPairsDraw(uint8_t index);
void miniRunnerUpdate(uint8_t index);
void miniRunnerDraw(uint8_t index);
void miniAimUpdate(uint8_t index);
void miniAimDraw(uint8_t index);
void miniSetupBoard(uint8_t index);
void miniExitToList();
void showNotice(const char* title, const char* text);
int gbLoadRomBank(uint32_t key);
uint8_t gbReadRom(struct gb_s* gb, const uint_fast32_t addr);
uint8_t gbReadCartRam(struct gb_s* gb, const uint_fast32_t addr);
void gbWriteCartRam(struct gb_s* gb, const uint_fast32_t addr, const uint8_t val);
void gbErrorHandler(struct gb_s* gb, const enum gb_error_e err, const uint16_t addr);
void gbLcdLine(struct gb_s* gb, const uint8_t* pixels, const uint_fast8_t line);
void gbMakeSavePath(const char* romPath, char* out, size_t outSize);
void gbMakeRtcPath(const char* romPath, char* out, size_t outSize);
void gbSaveRtc();
void gbLoadRtc();
void stopGameBoy(bool save);
bool startGameBoy(const char* path, const char* title);
uint8_t gbReadJoypad();
void drawGameBoyFrame();
void runGameBoyFrame();
void drawEmulatorScreen();
void drawPopup();
void drawCurrentScreen();
bool snakeContains(int x, int y, int count);
void saveSnakeHighScore();
void placeFood();
bool consumeSelect();
bool consumeBack();
void enterMenuItem(uint8_t index);
void handleMenuInput();
void handleMessagesInput();
void handleMessageDetailInput();
void handleLightInput();
void handleAiInput();
void handleSettingsInput();
void handleJoyCalInput();
void handleRomLibraryInput();
void handleGameInput();
void handleScreenInput();
void drawMazeScreen();
void handleMazeInput();
bool performAiRequest(const String& provider, const String& key,
                      const String& prompt, const String& model,
                      String& response, String& error, int& httpCode);
void sendErrorJson(int code, const String& message);
void handleRoot();
void handleNotFound();
void handleStatus();
void handleMessagePost();
void handleLedPost();
void handlePowerPost();
void handleNetworkPost();
void handleAiLast();
void handleAiPost();
void handleClearMessages();
void handleReboot();
void bootShowBegin();
void bootLedRaw(uint8_t duty);
void bootStep();
void bootShowEnd();
void drawSplashScreen();
void splashStatus(const char* text);
void registerRoutes();
void setup();
void loop();

void safeChipSelects() {
  digitalWrite(PIN_TFT_CS, HIGH);
  pinMode(PIN_TFT_CS, OUTPUT);
  digitalWrite(PIN_SD_CS, HIGH);
  pinMode(PIN_SD_CS, OUTPUT);
}

void releaseSpiBus() {
  digitalWrite(PIN_TFT_CS, HIGH);
  digitalWrite(PIN_SD_CS, HIGH);
}

int imin(int a, int b) {
  return (a < b) ? a : b;
}

int imax(int a, int b) {
  return (a > b) ? a : b;
}

void formatUptime(uint32_t milliseconds, char* out, size_t outSize) {
  uint32_t total = milliseconds / 1000UL;
  uint32_t hours = total / 3600UL;
  uint32_t minutes = (total / 60UL) % 60UL;
  uint32_t seconds = total % 60UL;
  snprintf(out, outSize, "%02lu:%02lu:%02lu",
           (unsigned long)hours, (unsigned long)minutes, (unsigned long)seconds);
}

String humanBytes(uint64_t bytes) {
  if (bytes >= (1024ULL * 1024ULL * 1024ULL)) {
    return String((double)bytes / 1073741824.0, 2) + " GB";
  }
  if (bytes >= (1024ULL * 1024ULL)) {
    return String((double)bytes / 1048576.0, 1) + " MB";
  }
  if (bytes >= 1024ULL) {
    return String((double)bytes / 1024.0, 1) + " KB";
  }
  return String((unsigned long)bytes) + " B";
}

// Convert UTF-8 text to the printable ASCII subset of the ST7735 font.
// Common Turkish characters are transliterated so messages remain readable.
void sanitizeAscii(const char* input, char* output, size_t outSize) {
  if (outSize == 0) return;
  size_t o = 0;
  size_t i = 0;
  while (input[i] != '\0' && o + 1 < outSize) {
    uint8_t c = (uint8_t)input[i];
    if (c < 0x80) {
      if (c == '\r') {
        i++;
        continue;
      }
      if (c == '\n' || c == '\t') {
        output[o++] = (c == '\n') ? '\n' : ' ';
      } else if (c < 32) {
        output[o++] = ' ';
      } else {
        output[o++] = (char)c;
      }
      i++;
      continue;
    }

    char mapped = '?';
    if (c == 0xC3 && input[i + 1] != '\0') {
      uint8_t n = (uint8_t)input[i + 1];
      switch (n) {
        case 0xA7: mapped = 'c'; break;  // ç
        case 0x87: mapped = 'C'; break;  // Ç
        case 0xB6: mapped = 'o'; break;  // ö
        case 0x96: mapped = 'O'; break;  // Ö
        case 0xBC: mapped = 'u'; break;  // ü
        case 0x9C: mapped = 'U'; break;  // Ü
        case 0xA2: mapped = 'a'; break;  // â
        case 0x82: mapped = 'A'; break;  // Â
        case 0xA9: mapped = 'e'; break;  // é
        case 0x89: mapped = 'E'; break;  // É
        case 0xAE: mapped = 'i'; break;  // î
        case 0x8E: mapped = 'I'; break;  // Î
        case 0xB4: mapped = 'o'; break;  // ô
        default: break;
      }
      i += 2;
    } else if (c == 0xC4 && input[i + 1] != '\0') {
      uint8_t n = (uint8_t)input[i + 1];
      switch (n) {
        case 0x9F: mapped = 'g'; break;  // ğ
        case 0x9E: mapped = 'G'; break;  // Ğ
        case 0xB1: mapped = 'i'; break;  // ı
        case 0xB0: mapped = 'I'; break;  // İ
        default: break;
      }
      i += 2;
    } else if (c == 0xC5 && input[i + 1] != '\0') {
      uint8_t n = (uint8_t)input[i + 1];
      switch (n) {
        case 0x9F: mapped = 's'; break;  // ş
        case 0x9E: mapped = 'S'; break;  // Ş
        default: break;
      }
      i += 2;
    } else {
      i++;
      while (input[i] != '\0' && (((uint8_t)input[i]) & 0xC0) == 0x80) {
        i++;
      }
    }
    output[o++] = mapped;
  }
  output[o] = '\0';
}

// Word-wrap sanitised text into a fixed-stride line buffer.
// Returns the number of lines produced.
int wrapText(const char* src, int maxChars, char* out, int stride, int maxLines) {
  if (maxChars < 1) maxChars = 1;
  if (maxChars >= stride) maxChars = stride - 1;
  if (maxLines < 1) return 0;

  int lineCount = 0;
  int len = 0;
  const char* p = src;

  auto flushLine = [&]() {
    if (lineCount < maxLines) {
      out[lineCount * stride + len] = '\0';
      lineCount++;
    }
    len = 0;
  };

  while (*p != '\0' && lineCount < maxLines) {
    if (*p == '\n') {
      flushLine();
      p++;
      continue;
    }
    while (*p == ' ' || *p == '\t' || *p == '\r') p++;
    if (*p == '\0') break;
    if (*p == '\n') {
      flushLine();
      p++;
      continue;
    }

    const char* word = p;
    while (*p != '\0' && *p != ' ' && *p != '\t' && *p != '\n' && *p != '\r') p++;
    int wordLen = (int)(p - word);

    if (len > 0 && (len + 1 + wordLen) > maxChars) {
      flushLine();
    }

    while (wordLen > 0 && lineCount < maxLines) {
      if (len > 0) {
        if ((len + 1) >= maxChars) {
          flushLine();
        } else {
          out[lineCount * stride + len] = ' ';
          len++;
        }
      }
      int available = maxChars - len;
      if (available <= 0) {
        flushLine();
        continue;
      }
      int take = (wordLen < available) ? wordLen : available;
      memcpy(out + lineCount * stride + len, word, take);
      len += take;
      word += take;
      wordLen -= take;
      if (wordLen > 0) {
        flushLine();
      }
    }
  }

  if (len > 0 && lineCount < maxLines) {
    flushLine();
  }
  return lineCount;
}

void oneLineCopy(const char* src, char* out, size_t outSize, size_t maxChars) {
  if (outSize == 0) return;
  sanitizeAscii(src, asciiScratch, sizeof(asciiScratch));
  size_t j = 0;
  for (size_t i = 0; asciiScratch[i] != '\0' && j < maxChars && j + 1 < outSize; i++) {
    char c = asciiScratch[i];
    if (c == '\n' || c == '\r') c = ' ';
    out[j++] = c;
  }
  while (j > 0 && out[j - 1] == ' ') j--;
  out[j] = '\0';
}

// ===========================================================================
// PERSISTENT SETTINGS
// ===========================================================================
bool clockIsSynchronized() {
  return time(nullptr) >= 1760000000;
}

void saveReminder(uint8_t index) {
  if (!prefsReady || index >= 4) return;
  String prefix = String("todo") + index;
  if (reminders[index].active && reminders[index].epochBased) {
    prefs.putBool((prefix + "on").c_str(), true);
    prefs.putUInt((prefix + "due").c_str(), reminders[index].dueEpoch);
    prefs.putString((prefix + "txt").c_str(), reminders[index].text);
  } else {
    prefs.remove((prefix + "on").c_str());
    prefs.remove((prefix + "due").c_str());
    prefs.remove((prefix + "txt").c_str());
  }
}

void loadSettings() {
  joystick.resetCalibration();
  prefsReady = prefs.begin("console", false);
  if (!prefsReady) {
    Serial.println("[NVS] Preferences unavailable, using defaults");
    return;
  }

  ledOn = prefs.getBool("led", false);
  uint8_t savedTheme = prefs.getUChar("theme", 1);
  applyTheme(savedTheme);
  ledBrightness = prefs.getUChar("bright", 128);
  ecoMode = prefs.getBool("eco", false);
  snakeHighScore = prefs.getUShort("hiscore", 0);
  tgBestBoot = prefs.getUInt("best2048", 0);
  brBestBoot = prefs.getUInt("bestbrk", 0);

  // Joystick wiring changed in firmware 6.2 (the two pots are mounted
  // rotated, so both axes are inverted by default). Any calibration saved by
  // an older build carries the old axis mapping and has to be dropped once.
  const uint8_t JOY_SCHEMA = 2;
  if (prefs.getUChar("joyver", 1) < JOY_SCHEMA) {
    prefs.remove("jCal");
    prefs.putUChar("joyver", JOY_SCHEMA);
    Serial.println("[NVS] Old joystick calibration discarded (new axis mapping)");
  }

  if (prefs.isKey("jCal")) {
    joystick.setCalibration(prefs.getUShort("jxC", 2048),
                            prefs.getUShort("jyC", 2048),
                            prefs.getUShort("jxMin", 200),
                            prefs.getUShort("jxMax", 3900),
                            prefs.getUShort("jyMin", 200),
                            prefs.getUShort("jyMax", 3900),
                            prefs.getBool("jInvX", false),
                            prefs.getBool("jInvY", false));
    joystick.calibrated = prefs.getBool("jCal", false);
  }

  for (uint8_t i = 0; i < WIFI_SAVED_MAX; i++) {
    String ssid = prefs.getString((String("ssid") + i).c_str(), "");
    String password = prefs.getString((String("pass") + i).c_str(), "");
    if (ssid.length() == 0) continue;
    ssid.toCharArray(savedWifiSsids[savedWifiCount],
                     sizeof(savedWifiSsids[savedWifiCount]));
    password.toCharArray(savedWifiPasswords[savedWifiCount],
                         sizeof(savedWifiPasswords[savedWifiCount]));
    savedWifiCount++;
  }

  // Migrate the single-network settings written by older firmware.
  if (savedWifiCount == 0) {
    String ssid = prefs.getString("ssid", "");
    if (ssid.length() > 0) {
      ssid.toCharArray(savedWifiSsids[0], sizeof(savedWifiSsids[0]));
      String password = prefs.getString("pass", "");
      password.toCharArray(savedWifiPasswords[0],
                           sizeof(savedWifiPasswords[0]));
      savedWifiCount = 1;
      prefs.putString("ssid0", ssid);
      prefs.putString("pass0", password);
    }
  }
  if (savedWifiCount > 0) {
    strncpy(staSsid, savedWifiSsids[0], sizeof(staSsid) - 1);
    strncpy(staPass, savedWifiPasswords[0], sizeof(staPass) - 1);
  }

  for (uint8_t i = 0; i < 4; i++) {
    String prefix = String("todo") + i;
    if (!prefs.getBool((prefix + "on").c_str(), false)) continue;
    reminders[i].active = true;
    reminders[i].epochBased = true;
    reminders[i].dueEpoch = prefs.getUInt((prefix + "due").c_str(), 0);
    reminders[i].triggerAtMillis = 0;
    reminders[i].text[0] = '\0';
    String savedText = prefs.getString((prefix + "txt").c_str(), "Hatirlatici");
    savedText.toCharArray(reminders[i].text, sizeof(reminders[i].text));
    if (reminders[i].dueEpoch == 0) {
      reminders[i].active = false;
      saveReminder(i);
    }
  }

  Serial.print("[NVS] LED=");
  Serial.print(ledOn ? "ON" : "OFF");
  Serial.print(" brightness=");
  Serial.print(ledBrightness);
  Serial.print(" eco=");
  Serial.print(ecoMode ? "ON" : "OFF");
  Serial.print(" STA networks=");
  Serial.print(savedWifiCount);
  Serial.print(" first=");
  Serial.print(staSsid[0] ? staSsid : "(not configured)");
  Serial.print(" JOY=");
  Serial.println(joystick.calibrated ? "CALIBRATED" : "DEFAULT");
}

void saveJoystickCalibration() {
  if (!prefsReady) return;
  prefs.putUShort("jxC", (uint16_t)joystick.centerX);
  prefs.putUShort("jyC", (uint16_t)joystick.centerY);
  prefs.putUShort("jxMin", (uint16_t)joystick.minX);
  prefs.putUShort("jxMax", (uint16_t)joystick.maxX);
  prefs.putUShort("jyMin", (uint16_t)joystick.minY);
  prefs.putUShort("jyMax", (uint16_t)joystick.maxY);
  prefs.putBool("jInvX", joystick.invertX);
  prefs.putBool("jInvY", joystick.invertY);
  prefs.putBool("jCal", joystick.calibrated);
}

void saveLedSettings() {
  if (!prefsReady) return;
  prefs.putBool("led", ledOn);
  prefs.putUChar("bright", ledBrightness);
}

// ===========================================================================
// PWM / HAPTIC / LED / POWER
// ===========================================================================
void applyLedOutput() {
  uint16_t duty = 0;
  if (ledOn) {
    uint32_t value = ledBrightness;
    if (ecoMode) value = (value * 25UL) / 100UL;
    duty = (uint16_t)value;
  }
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PIN_LED, duty);
#else
  ledcWrite(LED_LEDC_CHANNEL, duty);
#endif
}

void initPwmOutputs() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PIN_LED, LED_PWM_FREQ, LED_PWM_BITS);
  ledcAttach(PIN_BUZZER, BUZZER_PWM_FREQ, BUZZER_PWM_BITS);
#else
  ledcSetup(LED_LEDC_CHANNEL, LED_PWM_FREQ, LED_PWM_BITS);
  ledcAttachPin(PIN_LED, LED_LEDC_CHANNEL);
  ledcSetup(BUZZER_LEDC_CHANNEL, BUZZER_PWM_FREQ, BUZZER_PWM_BITS);
  ledcAttachPin(PIN_BUZZER, BUZZER_LEDC_CHANNEL);
#endif
  applyLedOutput();
  buzzerActive = false;
}

void buzzerTone(uint16_t frequency) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWriteTone(PIN_BUZZER, frequency);
#else
  ledcWriteTone(BUZZER_LEDC_CHANNEL, frequency);
#endif
}

uint8_t audio_read(uint16_t address) {
  if (address < 0xFF10 || address > 0xFF3F) return 0xFF;
  static const uint8_t readMask[0x30] = {
    0x80, 0x3F, 0x00, 0xFF, 0xBF,
    0xFF, 0x3F, 0x00, 0xFF, 0xBF,
    0x7F, 0xFF, 0x9F, 0xFF, 0xBF,
    0xFF, 0xFF, 0x00, 0x00, 0xBF,
    0x00, 0x00, 0x70,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
  };
  uint8_t index = (uint8_t)(address - 0xFF10);
  return gbAudioRegisters[index] | readMask[index];
}

void audio_write(uint16_t address, uint8_t value) {
  if (address < 0xFF10 || address > 0xFF3F) return;
  uint8_t index = (uint8_t)(address - 0xFF10);
  gbAudioRegisters[index] = value;

  if (index == 0x16 && !(value & 0x80)) {
    memset(gbAudioRegisters, 0, 0x16);
    gbAudioToneHz = 0;
    gbAudioToneUntil = 0;
    return;
  }

  uint8_t highRegister;
  uint8_t lowRegister;
  uint8_t envelopeRegister;
  uint8_t routeBit;
  if (index == 0x04 && (value & 0x80)) {
    highRegister = 0x04;
    lowRegister = 0x03;
    envelopeRegister = 0x02;
    routeBit = 0x01;
  } else if (index == 0x09 && (value & 0x80)) {
    highRegister = 0x09;
    lowRegister = 0x08;
    envelopeRegister = 0x07;
    routeBit = 0x02;
  } else {
    return;
  }

  uint8_t master = gbAudioRegisters[0x16];
  uint8_t route = gbAudioRegisters[0x15];
  uint8_t envelope = gbAudioRegisters[envelopeRegister];
  if (!(master & 0x80) || !(envelope & 0xF8) ||
      !(route & (routeBit | (routeBit << 4))) ||
      !(gbAudioRegisters[0x14] & 0x77)) {
    return;
  }

  uint16_t period = (uint16_t)(((uint16_t)(gbAudioRegisters[highRegister] & 7)
                                 << 8) |
                                gbAudioRegisters[lowRegister]);
  if (period >= 2048) return;
  uint32_t frequency = 131072UL / (2048UL - period);
  if (frequency < 100) frequency = 100;
  if (frequency > 5000) frequency = 5000;
  gbAudioToneHz = (uint16_t)frequency;
  gbAudioToneUntil = millis() + 85;
}

void updateGameBoyBuzzer() {
  if (!gbRunning || buzzerActive) return;
  if (gbAudioToneHz &&
      (int32_t)(millis() - gbAudioToneUntil) < 0) {
    buzzerTone(gbAudioToneHz);
  } else {
    gbAudioToneHz = 0;
    buzzerOff();
  }
}

void buzzerOff() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWriteTone(PIN_BUZZER, 0);
  ledcWrite(PIN_BUZZER, 0);
#else
  ledcWriteTone(BUZZER_LEDC_CHANNEL, 0);
  ledcWrite(BUZZER_LEDC_CHANNEL, 0);
#endif
  buzzerActive = false;
}

void startBeep(uint16_t frequency, uint16_t durationMs) {
  if (durationMs == 0) {
    buzzerOff();
    return;
  }
  buzzerTone(frequency);
  buzzerActive = true;
  buzzerEndAt = millis() + durationMs;
}

void updateBuzzer() {
  if (buzzerActive && (int32_t)(millis() - buzzerEndAt) >= 0) {
    buzzerOff();
  }
}

void hapticPulse(uint16_t durationMs) {
  // No vibration motor on this board (motor-less schematic): give a short
  // audible tick instead so the feedback still reaches the player.
  if (durationMs > 0) {
    startBeep(1500, (uint16_t)(durationMs > 40 ? 40 : durationMs));
  }
  hapticActive = false;
}

void hapticOff() {
  hapticActive = false;
}

void updateHaptic() {
  if (hapticActive && (int32_t)(millis() - hapticEndAt) >= 0) {
    hapticOff();
  }
}

void setLedState(bool on, bool persist) {
  ledOn = on;
  applyLedOutput();
  if (persist) saveLedSettings();
  if (currentScreen == SCREEN_LIGHT) forceRedraw = true;
}

void setLedBrightness(uint8_t brightness, bool persist) {
  ledBrightness = brightness;
  applyLedOutput();
  if (persist) saveLedSettings();
  if (currentScreen == SCREEN_LIGHT) forceRedraw = true;
}

void setEcoMode(bool enabled, bool persist) {
  ecoMode = enabled;
  setCpuFrequencyMhz(ecoMode ? 80 : 240);
  WiFi.setSleep(ecoMode);
  WiFi.setTxPower(ecoMode ? WIFI_POWER_8_5dBm : WIFI_POWER_19_5dBm);
  applyLedOutput();
  hapticOff();
  buzzerOff();
  if (persist && prefsReady) {
    prefs.putBool("eco", ecoMode);
  }
  forceRedraw = true;
  Serial.print("[POWER] Mode=");
  Serial.print(ecoMode ? "ECO" : "FULL");
  Serial.print(" CPU=");
  Serial.print(getCpuFrequencyMhz());
  Serial.println("MHz");
}

// ===========================================================================
// SD CARD
// ===========================================================================
// The boot melody keeps playing while the card is probed. The SD library
// blocks, so pump a few notes between the two mount attempts instead of
// letting the tune stutter.
void bootSdPump(uint8_t notes) {
  for (uint8_t i = 0; i < notes; i++) {
    bootStep();
    delay(38);
  }
}

// Writes a file to the SD card unless it already exists. The Retro-Go
// documents are seeded on first boot and never overwritten afterwards, so
// user edits survive a reflash.
void writeIfMissing(const char* path, const char* const* lines, uint8_t count) {
  if (SD.exists(path)) return;
  File file = SD.open(path, FILE_WRITE);
  if (!file) {
    Serial.print("[SD] Could not create ");
    Serial.println(path);
    return;
  }
  for (uint8_t i = 0; i < count; i++) {
    file.println(lines[i]);
  }
  file.close();
  Serial.print("[SD] Created ");
  Serial.println(path);
}

void ensureRetroGoFolders() {
  // Retro-Go collection: ROMs first, so the device menu has one obvious place.
  if (!SD.exists(RETRO_GO_DIR)) SD.mkdir(RETRO_GO_DIR);
  if (!SD.exists(RETRO_GO_ROMS_DIR)) SD.mkdir(RETRO_GO_ROMS_DIR);
  if (!SD.exists(RETRO_GO_GB_DIR)) SD.mkdir(RETRO_GO_GB_DIR);
  if (!SD.exists(RETRO_GO_GBC_DIR)) SD.mkdir(RETRO_GO_GBC_DIR);
  if (!SD.exists(RETRO_GO_EXTRA_DIR)) SD.mkdir(RETRO_GO_EXTRA_DIR);

  static const char* const retroReadme[] = {
    "RETRO GO - ESP32 Console Hub",
    "===========================",
    "",
    "roms/gb    .gb          -> playable in classic green",
    "roms/gbc   .gbc         -> playable in full colour",
    "ekstra_projeler         -> extra developer projects",
    "",
    "Documents in this folder:",
    "  SOHBET_GECMISI.md      chat history",
    "  GELISTIRICI_NOTLARI.md developer notes",
    "  YAPILACAKLAR.md        todo list",
    "",
    "Open it on the console: RETRO GAMES > RETRO GO",
    "Legacy /games/gb and /games/gbc also work."
  };
  writeIfMissing("/retro_go/README.txt", retroReadme,
                 (uint8_t)(sizeof(retroReadme) / sizeof(retroReadme[0])));

  static const char* const extraReadme[] = {
    "EKSTRA GELISTIRICI PROJELERI",
    "============================",
    "",
    "Put extra projects, snippets and experiments here.",
    "Suggested layout:",
    "  ekstra_projeler/led_blink/",
    "  ekstra_projeler/sensor_test/",
    "  ekstra_projeler/kutu_kontrol/",
    "",
    "Each project folder keeps its own notes.txt so the",
    "console and your PC stay in sync."
  };
  writeIfMissing("/retro_go/ekstra_projeler/README.txt", extraReadme,
                 (uint8_t)(sizeof(extraReadme) / sizeof(extraReadme[0])));

  static const char* const chatHistory[] = {
    "# Sohbet Gecmisi (Retro-Go)",
    "",
    "Bu dosya SD kartta tutulur: /retro_go/SOHBET_GECMISI.md",
    "Uzun gecmis icin: /retro_go/GAMES_CHAT_HISTORY.md",
    "",
    "## v3.0.0 - Retro-Go menusu",
    "Kullanici: Oyunlar kismindan RETRO GO diyerek oyunlara girilsin.",
    "Yapilan: RETRO GAMES > RETRO GO eklendi.",
    "",
    "## v7.1.0 - Game Boy Color",
    "GBA kaldirildi; /games/gbc ve roms/gbc eklendi.",
    "Uzun ROM dosya adlari artik dogru aciliyor.",
    "",
    "## Notlar",
    "- Retro-Go bu kartta ayri bir firmware olarak degil, cihaz ici",
    "  oyun koleksiyonu olarak calisir (Peanut-GB + dahili oyunlar).",
    "- Tum oyunlar SD kart olmadan da oynanabilir."
  };
  writeIfMissing("/retro_go/SOHBET_GECMISI.md", chatHistory,
                 (uint8_t)(sizeof(chatHistory) / sizeof(chatHistory[0])));

  static const char* const devNotes[] = {
    "# Gelistirici Notlari",
    "",
    "Klasor yapisi:",
    "  /retro_go/roms/gb         GB ROM",
    "  /retro_go/roms/gbc        GBC ROM (tam renkli)",
    "  /retro_go/ekstra_projeler ek projeler",
    "",
    "Menu: RETRO GAMES > RETRO GO",
    "Oyunlar: SD ROMS, GBC ROMS, SNAKE, 2048, BREAKER, CARD INFO",
    "",
    "Kontroller (oyun icinde):",
    "  Stik        hareket / secim",
    "  S1          aksiyon (at, baslat, duraklat)",
    "  S2          oyundan cik",
    "  Cikip tekrar girmek icin S1."
  };
  writeIfMissing("/retro_go/GELISTIRICI_NOTLARI.md", devNotes,
                 (uint8_t)(sizeof(devNotes) / sizeof(devNotes[0])));

  static const char* const todo[] = {
    "# Yapilacaklar",
    "",
    "- [x] Retro Games > RETRO GO menusu",
    "- [x] /retro_go klasor yapisi (romlar + belgeler)",
    "- [x] Dahili oyunlar: SNAKE, 2048, BREAKER",
    "- [x] ROM'lari /retro_go/roms/gb altindan oynatma",
    "- [x] Game Boy Color: /retro_go/roms/gbc, tam renkli",
    "- [ ] Gercek kartta FPS ve renk testi",
    "- [ ] Ek oyun fikirleri: Tetris, Pong, Mines"
  };
  writeIfMissing("/retro_go/YAPILACAKLAR.md", todo,
                 (uint8_t)(sizeof(todo) / sizeof(todo[0])));

  releaseSpiBus();
}

void ensureGameFolders() {
  if (!sdReady) return;
  releaseSpiBus();

  ensureRetroGoFolders();

  if (!SD.exists(GAMES_DIR)) SD.mkdir(GAMES_DIR);
  if (!SD.exists(ROM_DIR_GB)) SD.mkdir(ROM_DIR_GB);
  if (!SD.exists(ROM_DIR_GBC)) SD.mkdir(ROM_DIR_GBC);

  if (!SD.exists("/games/README.txt")) {
    File readme = SD.open("/games/README.txt", FILE_WRITE);
    if (readme) {
      readme.println("ESP32 Console Hub - ROM folders");
      readme.println("");
      readme.println("GB  : /games/gb    (.gb, classic green)");
      readme.println("GBC : /games/gbc   (.gbc, full colour)");
      readme.println("");
      readme.println("Copy legally owned ROM files here.");
      readme.println("Settings > ROM LIBRARY, select a .gb or");
      readme.println(".gbc file and press S1 to play.");
      readme.println("");
      readme.println("In game: joystick = D-pad, S1 = A,");
      readme.println("S2 = B, joystick click = START,");
      readme.println("S1+S2 = SELECT.");
      readme.println("Hold START (click) 1.5 s to save and exit.");
      readme.println("Save files are written next to the ROM.");
      readme.println("");
      readme.println("GBA is not supported on this board.");
      readme.close();
    }
  }
  releaseSpiBus();
}

// ===========================================================================
// RAW SD PROBE - explains a failed mount
// ===========================================================================
// SDFS::begin() only returns true/false, so a card that is present but cannot
// be mounted looks exactly like a card that is not there.  This probe talks to
// the card through the same SPI bus at 400 kHz (CMD0, CMD8, ACMD41, CMD58 and
// CMD17 for block 0) and inspects the boot sector.  That separates:
//   * no answer at all        -> supply, wiring, chip select or a dead card
//   * answers, cannot mount   -> exFAT / NTFS / unformatted card (FATFS in the
//                                ESP32 core reads FAT12/16/32 only)
// The probe only runs when a mount failed, it never writes to the card, and
// it leaves CS high with the SPI transaction closed.
enum SdProbeState : uint8_t {
  SD_PROBE_NOT_RUN = 0,
  SD_PROBE_OK,
  SD_PROBE_NO_CARD,
  SD_PROBE_INIT_FAIL,
  SD_PROBE_READ_FAIL
};

// SD test codes for the CARD INFO screen.  The card is probed at 400 kHz,
// then at 4 MHz and 10 MHz, and MISO is sampled with CS released: a module
// that answers at 400 kHz but not at 10 MHz is a wiring/supply problem, while
// a module that never answers is unpowered or disconnected.
enum SdTestCode : uint8_t {
  SD_TEST_NONE = 0,
  SD_TEST_OK_400K,
  SD_TEST_OK_4M,
  SD_TEST_OK_10M,
  SD_TEST_NO_ANSWER,
  SD_TEST_INIT_FAIL,
  SD_TEST_NO_FS,
  SD_TEST_MISO_HIGH,
  SD_TEST_MISO_LOW
};
uint8_t sdTestCode = SD_TEST_NONE;

enum SdFsKind : uint8_t {
  SD_FS_UNKNOWN = 0,
  SD_FS_FAT12,
  SD_FS_FAT16,
  SD_FS_FAT32,
  SD_FS_EXFAT,
  SD_FS_NTFS,
  SD_FS_OTHER,
  SD_FS_RAW
};

uint8_t sdProbeState = SD_PROBE_NOT_RUN;
uint8_t sdProbeFs = SD_FS_UNKNOWN;
bool sdProbeHighCapacity = false;
bool sdProbeDone = false;
// What the probe found, in words for the CARD INFO screen and the serial log.
// A test entry ("MT", "TP") is offered as well, so the module, the wiring and
// the card can be separated without a multimeter.
char sdDiagDetail[24] = "no probe yet";

static uint8_t sdProbeXfer(uint8_t value) {
  return (uint8_t)SPI.transfer(value);
}

// Sends one command and returns R1 (0xFF when the card stays silent).
// The card stays selected for commands that have a data phase (CMD17).
static uint8_t sdProbeCommand(uint8_t command, uint32_t argument, uint8_t crc,
                              uint8_t* extra, uint8_t extraLen) {
  digitalWrite(PIN_SD_CS, HIGH);
  sdProbeXfer(0xFF);
  digitalWrite(PIN_SD_CS, LOW);
  sdProbeXfer(0xFF);
  sdProbeXfer((uint8_t)(0x40 | command));
  sdProbeXfer((uint8_t)(argument >> 24));
  sdProbeXfer((uint8_t)(argument >> 16));
  sdProbeXfer((uint8_t)(argument >> 8));
  sdProbeXfer((uint8_t)argument);
  sdProbeXfer(crc);

  uint8_t r1 = 0xFF;
  for (uint8_t i = 0; i < 8; i++) {
    r1 = sdProbeXfer(0xFF);
    if (r1 != 0xFF) break;      // NCR is at most 8 bytes
  }
  for (uint8_t i = 0; i < extraLen; i++) {
    extra[i] = sdProbeXfer(0xFF);
  }
  return r1;
}

static bool sdProbeReadBlock0(uint8_t* block) {
  if (sdProbeCommand(17, 0, 0x01, NULL, 0) != 0x00) {
    digitalWrite(PIN_SD_CS, HIGH);
    return false;
  }

  uint8_t token = 0xFF;
  uint32_t start = millis();
  while ((uint32_t)(millis() - start) < 200UL) {
    token = sdProbeXfer(0xFF);
    if (token == 0xFE) break;
    if (token != 0xFF) {           // data error token
      digitalWrite(PIN_SD_CS, HIGH);
      return false;
    }
  }
  if (token != 0xFE) {
    digitalWrite(PIN_SD_CS, HIGH);
    return false;
  }

  for (uint16_t i = 0; i < 512; i++) {
    block[i] = sdProbeXfer(0xFF);
  }
  sdProbeXfer(0xFF);
  sdProbeXfer(0xFF);
  digitalWrite(PIN_SD_CS, HIGH);
  sdProbeXfer(0xFF);
  return true;
}

// Returns an SdProbeState value and stores the filesystem found in *fsKind.
static uint8_t sdProbeCard(uint8_t* fsKind) {
  *fsKind = SD_FS_UNKNOWN;
  static uint8_t block[512];

  ensureSpiBus();
  // The ESP32 SPI driver refuses beginTransaction() while another transaction
  // is still open, so make sure the bus is idle before taking it.
  SPI.endTransaction();
  SPI.beginTransaction(SPISettings(400000, MSBFIRST, SPI_MODE0));
  digitalWrite(PIN_TFT_CS, HIGH);
  digitalWrite(PIN_SD_CS, HIGH);
  for (uint8_t i = 0; i < 10; i++) {
    sdProbeXfer(0xFF);              // >= 74 clocks with CS high
  }

  // CMD0: soft reset into SPI mode.  Like ESP-IDF, retry a few times: some
  // cards swallow the first command while their supply is still rising.
  uint8_t r1 = 0xFF;
  for (uint8_t attempt = 0; attempt < 4; attempt++) {
    r1 = sdProbeCommand(0, 0, 0x95, NULL, 0);
    digitalWrite(PIN_SD_CS, HIGH);
    sdProbeXfer(0xFF);
    if (r1 == 0x01) break;
    delay(20);
  }
  if (r1 != 0x01) {
    SPI.endTransaction();
    return SD_PROBE_NO_CARD;
  }

  // CMD8: SD version 2 and newer answer 0x01 and echo 0x1AA.
  uint8_t r7[4] = {0, 0, 0, 0};
  bool isV2 = (sdProbeCommand(8, 0x1AAUL, 0x87, r7, 4) == 0x01);
  digitalWrite(PIN_SD_CS, HIGH);
  sdProbeXfer(0xFF);

  // ACMD41: wait for the card to leave the idle state (~1 s is enough).
  uint32_t acmd41Arg = isV2 ? 0x40000000UL : 0UL;   // HCS only for SD v2+
  uint32_t start = millis();
  r1 = 0x01;
  while ((uint32_t)(millis() - start) < 1500UL) {
    sdProbeCommand(55, 0, 0x01, NULL, 0);
    digitalWrite(PIN_SD_CS, HIGH);
    r1 = sdProbeCommand(41, acmd41Arg, 0x01, NULL, 0);
    digitalWrite(PIN_SD_CS, HIGH);
    sdProbeXfer(0xFF);
    if (r1 == 0x00) break;
    delay(10);
  }
  if (r1 != 0x00) {
    SPI.endTransaction();
    return SD_PROBE_INIT_FAIL;
  }

  // CMD58: OCR bit 30 tells SDHC/SDXC (block addressing) from SDSC.
  uint8_t ocr[4] = {0, 0, 0, 0};
  if (sdProbeCommand(58, 0, 0x01, ocr, 4) == 0x00) {
    sdProbeHighCapacity = (ocr[0] & 0x40) != 0;
  }
  digitalWrite(PIN_SD_CS, HIGH);
  sdProbeXfer(0xFF);

  bool readOk = sdProbeReadBlock0(block);
  SPI.endTransaction();
  if (!readOk) return SD_PROBE_READ_FAIL;

  if (memcmp(block + 3, "EXFAT   ", 8) == 0) {
    *fsKind = SD_FS_EXFAT;
  } else if (memcmp(block + 3, "NTFS    ", 8) == 0) {
    *fsKind = SD_FS_NTFS;
  } else if (memcmp(block + 82, "FAT32   ", 8) == 0) {
    *fsKind = SD_FS_FAT32;
  } else if (memcmp(block + 54, "FAT16   ", 8) == 0) {
    *fsKind = SD_FS_FAT16;
  } else if (memcmp(block + 54, "FAT12   ", 8) == 0) {
    *fsKind = SD_FS_FAT12;
  } else if (block[510] == 0x55 && block[511] == 0xAA) {
    *fsKind = SD_FS_OTHER;
  } else {
    *fsKind = SD_FS_RAW;
  }
  return SD_PROBE_OK;
}

static const char* sdFsName(uint8_t fs) {
  switch (fs) {
    case SD_FS_FAT12: return "FAT12";
    case SD_FS_FAT16: return "FAT16";
    case SD_FS_FAT32: return "FAT32";
    case SD_FS_EXFAT: return "exFAT";
    case SD_FS_NTFS:  return "NTFS";
    case SD_FS_OTHER: return "unknown";
    case SD_FS_RAW:   return "unformatted";
    default:          return "unknown";
  }
}

// Runs the probe once after a failed mount and logs one actionable line.
static void sdDiagnoseFailure() {
  uint8_t fs = SD_FS_UNKNOWN;
  sdProbeState = sdProbeCard(&fs);
  sdProbeFs = fs;

  snprintf(sdDiagDetail, sizeof(sdDiagDetail), "state=%u fs=%u", sdProbeState, fs);
  switch (sdProbeState) {
    case SD_PROBE_NO_CARD:
      sdDiagLine1 = "SD kart yanit vermiyor";
      sdDiagLine2 = "VCC=3.3-5V, GND, CS";
      break;
    case SD_PROBE_INIT_FAIL:
      sdDiagLine1 = "Kart baslatilamiyor";
      sdDiagLine2 = "Besleme veya kart bozuk";
      break;
    case SD_PROBE_READ_FAIL:
      sdDiagLine1 = "Sektor 0 okunamadi";
      sdDiagLine2 = "Kart bozuk olabilir";
      break;
    case SD_PROBE_OK:
    default:
      switch (fs) {
        case SD_FS_EXFAT:
          sdDiagLine1 = "Kart exFAT - desteklenmez";
          sdDiagLine2 = "FAT32 olarak bicimlendir";
          break;
        case SD_FS_NTFS:
          sdDiagLine1 = "Kart NTFS - desteklenmez";
          sdDiagLine2 = "FAT32 olarak bicimlendir";
          break;
        case SD_FS_FAT32:
          sdDiagLine1 = "Mount hatasi (FAT32)";
          sdDiagLine2 = "Karti tekrar takin";
          break;
        case SD_FS_FAT12:
        case SD_FS_FAT16:
          sdDiagLine1 = "Mount hatasi (FAT)";
          sdDiagLine2 = "Karti tekrar takin";
          break;
        default:
          sdDiagLine1 = "Kart FAT32 degil";
          sdDiagLine2 = "FAT32 olarak bicimlendir";
          break;
      }
      break;
  }

  // Pick the test code the CARD INFO screen shows.
  if (sdProbeState == SD_PROBE_NO_CARD) {
    sdTestCode = digitalRead(PIN_SPI_MISO) ? SD_TEST_MISO_HIGH : SD_TEST_MISO_LOW;
  } else if (sdProbeState == SD_PROBE_INIT_FAIL) {
    sdTestCode = SD_TEST_INIT_FAIL;
  } else if (sdProbeState == SD_PROBE_READ_FAIL) {
    sdTestCode = SD_TEST_NO_FS;
  } else {
    sdTestCode = SD_TEST_OK_400K;   // the probe itself always runs at 400 kHz
  }

  Serial.printf("[SD] Probe: state=%u fs=%s%s\n", (unsigned)sdProbeState,
                sdFsName(fs),
                sdProbeHighCapacity ? " (SDHC/SDXC, block addressing)" : "");
  Serial.printf("[SD] Probe hint: %s / %s\n", sdDiagLine1, sdDiagLine2);
  if (sdProbeState == SD_PROBE_NO_CARD) {
    Serial.println("[SD] Probe: no response - check module header labels "
                   "CS/SCK/MOSI/MISO/VCC/GND; connect to GPIO5/18/23/19, "
                   "VCC=3.3-5V, common GND.");
  }
}

// The shared SPI bus must be fully initialised before the first card access.
// SD.begin() calls SPI.begin() itself, but only when the bus has not been
// started yet; after SD.end() the driver tears it down again.  Running it
// explicitly with the schematic's pins (SCK 18, MISO 19, MOSI 23) keeps the
// first mount on the same wiring every retry uses.
static void ensureSpiBus() {
  static bool spiStarted = false;
  if (spiStarted) return;
  SPI.begin(PIN_SPI_SCK, PIN_SPI_MISO, PIN_SPI_MOSI, PIN_TFT_CS);
  spiStarted = true;
}

bool initSdCard() {
  if (sdReady) return true;
  lastSdTry = millis();

  ensureSpiBus();
  releaseSpiBus();
  pinMode(PIN_SD_CS, OUTPUT);
  digitalWrite(PIN_SD_CS, HIGH);
  delay(20);

  // Let the SD module's onboard regulator settle on cold boot. The 15 s retry
  // must not stall the main loop.
  static bool sdColdBootSettled = false;
  if (!sdColdBootSettled) {
    sdColdBootSettled = true;
    delay(250);
  }

  bootStep();
  const uint32_t sdSpeeds[] = {SD_SPI_HZ, 4000000, 1000000, 400000};
  constexpr uint8_t SD_SPEED_COUNT =
      (uint8_t)(sizeof(sdSpeeds) / sizeof(sdSpeeds[0]));
  bool ok = false;
  for (uint8_t attempt = 0; attempt < SD_SPEED_COUNT; attempt++) {
    if (attempt > 0) {
      SD.end();
      digitalWrite(PIN_TFT_CS, HIGH);
      digitalWrite(PIN_SD_CS, HIGH);
      delay(80);
    }

    Serial.printf("[SD] Mount attempt %u/%u at %lu Hz (CS=%u CLK=%u MISO=%u MOSI=%u)\n",
                  attempt + 1, SD_SPEED_COUNT,
                  (unsigned long)sdSpeeds[attempt], PIN_SD_CS,
                  PIN_SPI_SCK, PIN_SPI_MISO, PIN_SPI_MOSI);
    ok = SD.begin(PIN_SD_CS, SPI, sdSpeeds[attempt]);
    releaseSpiBus();

    // A card can answer the SPI handshake and still fail to give up its FAT
    // (damaged card, half-seated contact, wrong sector size).  SD.begin() then
    // reports success with no usable volume, so also require a card type.
    if (ok && SD.cardType() == CARD_NONE) {
      Serial.println("[SD] Mount reported OK but the card has no type; retrying");
      SD.end();
      ok = false;
    }

    if (ok) {
      Serial.printf("[SD] Card initialized at %lu Hz\n",
                    (unsigned long)sdSpeeds[attempt]);
      break;
    }
    bootSdPump(2);
  }

  if (!ok) {
    sdReady = false;
    Serial.printf("[SD] Mount failed at all speeds; MISO=%s CS=%s\n",
                  digitalRead(PIN_SPI_MISO) ? "HIGH" : "LOW",
                  digitalRead(PIN_SD_CS) ? "HIGH" : "LOW");
    // MISO carries the module's own 10K pull-up on the v11 board, so it reads
    // HIGH even with the module unplugged.  A card that is fitted and powered
    // drives MISO low while CMD0 is clocked out, so a HIGH pin here means the
    // module or its wiring, never the card's filesystem.
    Serial.println("[SD] If MISO reads HIGH the module is unpowered or "
                   "disconnected; a fitted card pulls it LOW during CMD0.");
    // SD.begin() only says "no".  Probe the card once so the serial log and the
    // CARD INFO screen can tell a missing / underpowered card apart from an
    // exFAT or NTFS card, which the ESP32 core can never mount.
    if (!sdProbeDone) {
      sdProbeDone = true;
      sdDiagnoseFailure();
    }
    return false;
  }

  sdReady = true;
  ensureGameFolders();
  Serial.print("[SD] Mounted, card type=");
  Serial.print((int)SD.cardType());
  Serial.print(" size=");
  Serial.println(humanBytes(SD.totalBytes()));
  scanRoms();
  Serial.printf("[ROM] Startup scan found %u compatible ROM(s)\n", romCount);
  for (uint8_t i = 0; i < romCount; i++) {
    Serial.printf("[ROM] %s (%s)\n", romEntries[i].path,
                  romEntries[i].gbc ? "GBC" : "GB");
  }
  return true;
}

void maintainSdCard() {
  if (sdReady) return;
  if (millis() - lastSdTry < 15000) return;
  initSdCard();
}

bool appendAiLog(const String& provider, const String& model,
                 const String& prompt, const String& content,
                 bool success, int httpCode) {
  if (!sdReady) return false;

  releaseSpiBus();

  File oldFile = SD.open(AI_LOG_PATH, FILE_READ);
  if (oldFile) {
    size_t size = oldFile.size();
    oldFile.close();
    if (size > AI_LOG_ROTATE_BYTES) {
      SD.remove(AI_LOG_OLD_PATH);
      SD.rename(AI_LOG_PATH, AI_LOG_OLD_PATH);
    }
  }

  File file = SD.open(AI_LOG_PATH, FILE_APPEND);
  if (!file) {
    // The card may have been removed while mounted. Drop the mount so the
    // periodic maintenance routine can try a clean re-initialisation.
    SD.end();
    sdReady = false;
    lastSdTry = millis();
    releaseSpiBus();
    return false;
  }

  char stamp[16];
  formatUptime(millis(), stamp, sizeof(stamp));
  file.print("\n============================================================\n");
  file.print("UPTIME  : ");
  file.println(stamp);
  file.print("PROVIDER: ");
  file.println(provider);
  file.print("MODEL   : ");
  file.println(model);
  file.print("STATUS  : ");
  file.print(success ? "OK" : "ERROR");
  file.print("  HTTP=");
  file.println(httpCode);
  file.println("PROMPT:");
  file.println(prompt);
  file.println("RESPONSE:");
  file.println(content);
  file.println("============================================================");
  file.close();

  releaseSpiBus();
  return true;
}

// ===========================================================================
// MESSAGE RING BUFFER
// ===========================================================================
bool addMessage(const String& incoming) {
  String clean = incoming;
  clean.trim();
  clean.replace("\r", " ");
  clean.replace("\n", " ");
  clean.replace("\t", " ");
  while (clean.indexOf("  ") >= 0) {
    clean.replace("  ", " ");
  }
  if (clean.length() == 0) return false;
  if (clean.length() > MSG_MAX_LEN) {
    clean = clean.substring(0, MSG_MAX_LEN);
  }

  MessageRecord& record = messages[msgNext];
  clean.toCharArray(record.text, sizeof(record.text));
  record.uptimeMs = millis();

  msgNext = (uint8_t)((msgNext + 1) % MSG_SLOTS);
  if (msgCount < MSG_SLOTS) msgCount++;
  return true;
}

const char* getMessageText(uint8_t index) {
  if (index >= msgCount) return "";
  int idx = (int)msgNext - 1 - (int)index;
  while (idx < 0) idx += MSG_SLOTS;
  return messages[idx].text;
}

uint32_t getMessageAge(uint8_t index) {
  if (index >= msgCount) return 0;
  int idx = (int)msgNext - 1 - (int)index;
  while (idx < 0) idx += MSG_SLOTS;
  return millis() - messages[idx].uptimeMs;
}

bool notifyIncomingMessage(const String& text) {
  if (!addMessage(text)) return false;

  const char* latest = getMessageText(0);
  strncpy(popupTitle, "NEW MESSAGE", sizeof(popupTitle) - 1);
  popupTitle[sizeof(popupTitle) - 1] = '\0';
  strncpy(popupText, latest, MSG_MAX_LEN);
  popupText[MSG_MAX_LEN] = '\0';
  popupActive = true;
  popupDirty = true;
  popupUntil = millis() + 4500;

  messageIndex = 0;
  hapticPulse(100);
  startBeep(2200, 110);
  Serial.print("[MSG] ");
  Serial.println(latest);
  return true;
}

void clearMessages() {
  msgCount = 0;
  msgNext = 0;
  messageIndex = 0;
  popupActive = false;
  popupDirty = false;
  detailScroll = 0;
  if (currentScreen == SCREEN_MESSAGE_DETAIL) currentScreen = SCREEN_MESSAGES;
  forceRedraw = true;
}

int8_t scheduleReminder(uint16_t minutes, const String& text) {
  if (minutes == 0 || minutes > 10080 || text.length() == 0) return -1;
  int slot = -1;
  for (int i = 0; i < 4; i++) {
    if (!reminders[i].active) {
      slot = i;
      break;
    }
  }
  if (slot < 0) return -1;

  reminders[slot].active = true;
  reminders[slot].durationMins = minutes;
  reminders[slot].epochBased = clockIsSynchronized();
  reminders[slot].dueEpoch = reminders[slot].epochBased
      ? (uint32_t)time(nullptr) + (uint32_t)minutes * 60UL
      : 0;
  reminders[slot].triggerAtMillis = millis() + (uint32_t)minutes * 60000UL;
  String cleanText = text;
  cleanText.trim();
  if (cleanText.length() > sizeof(reminders[slot].text) - 1)
    cleanText = cleanText.substring(0, sizeof(reminders[slot].text) - 1);
  cleanText.toCharArray(reminders[slot].text, sizeof(reminders[slot].text));
  saveReminder((uint8_t)slot);
  return (int8_t)slot;
}

void checkReminders() {
  uint32_t now = millis();
  bool synced = clockIsSynchronized();
  for (uint8_t i = 0; i < 4; i++) {
    bool due = false;
    if (reminders[i].active) {
      if (reminders[i].epochBased) {
        due = synced && (int32_t)((uint32_t)time(nullptr) -
                                  reminders[i].dueEpoch) >= 0;
      } else {
        due = (int32_t)(now - reminders[i].triggerAtMillis) >= 0;
      }
    }
    if (due) {
      reminders[i].active = false;
      saveReminder(i);
      strncpy(popupTitle, "HATIRLATICI!", sizeof(popupTitle) - 1);
      popupTitle[sizeof(popupTitle) - 1] = '\0';
      strncpy(popupText, reminders[i].text, sizeof(popupText) - 1);
      popupText[sizeof(popupText) - 1] = '\0';
      popupActive = true;
      popupDirty = true;
      popupUntil = now + 8000;
      hapticPulse(300);
      startBeep(2800, 250);
      setLedState(true, false);
      addMessage(String("[HATIRLATMA] ") + reminders[i].text);
      Serial.printf("[REMINDER TRIGGERED] %s\n", reminders[i].text);
    }
  }
}



// ===========================================================================
// WIFI
// ===========================================================================
String staStatusText() {
  if (staSsid[0] == '\0') return "NOT SET";
  if (WiFi.status() == WL_CONNECTED) return WiFi.localIP().toString();
  if (staConnecting) return "CONNECTING";
  return "OFFLINE";
}

String staRssiText() {
  if (WiFi.status() != WL_CONNECTED) return "--";
  return String(WiFi.RSSI()) + " dBm";
}

void saveWifiNetworks() {
  if (!prefsReady) return;
  for (uint8_t i = 0; i < WIFI_SAVED_MAX; i++) {
    String ssidKey = String("ssid") + i;
    String passKey = String("pass") + i;
    if (i < savedWifiCount) {
      prefs.putString(ssidKey.c_str(), savedWifiSsids[i]);
      prefs.putString(passKey.c_str(), savedWifiPasswords[i]);
    } else {
      prefs.remove(ssidKey.c_str());
      prefs.remove(passKey.c_str());
    }
  }
  prefs.remove("ssid");
  prefs.remove("pass");
}

void rememberWifiNetwork(const String& ssid, const String& password) {
  int existing = -1;
  for (uint8_t i = 0; i < savedWifiCount; i++) {
    if (ssid.equals(savedWifiSsids[i])) {
      existing = i;
      break;
    }
  }

  uint8_t last = savedWifiCount < WIFI_SAVED_MAX
                     ? savedWifiCount
                     : (WIFI_SAVED_MAX - 1);
  if (existing < 0 && savedWifiCount < WIFI_SAVED_MAX) savedWifiCount++;
  if (existing >= 0) last = (uint8_t)existing;

  for (int i = (int)last; i > 0; i--) {
    memcpy(savedWifiSsids[i], savedWifiSsids[i - 1],
           sizeof(savedWifiSsids[i]));
    memcpy(savedWifiPasswords[i], savedWifiPasswords[i - 1],
           sizeof(savedWifiPasswords[i]));
  }
  ssid.toCharArray(savedWifiSsids[0], sizeof(savedWifiSsids[0]));
  password.toCharArray(savedWifiPasswords[0],
                       sizeof(savedWifiPasswords[0]));
  saveWifiNetworks();
}

void beginWifiAttempt(uint8_t index) {
  if (savedWifiCount == 0) {
    staSsid[0] = '\0';
    staPass[0] = '\0';
    staConnecting = false;
    return;
  }
  wifiAttemptIndex = index % savedWifiCount;
  strncpy(staSsid, savedWifiSsids[wifiAttemptIndex], sizeof(staSsid) - 1);
  staSsid[sizeof(staSsid) - 1] = '\0';
  strncpy(staPass, savedWifiPasswords[wifiAttemptIndex], sizeof(staPass) - 1);
  staPass[sizeof(staPass) - 1] = '\0';

  WiFi.disconnect(false, false);
  delay(30);
  WiFi.begin(staSsid, staPass);
  staConnecting = true;
  lastStaAttempt = millis();
  Serial.print("[WIFI] Connecting to saved network ");
  Serial.print(wifiAttemptIndex + 1);
  Serial.print("/");
  Serial.print(savedWifiCount);
  Serial.print(": ");
  Serial.println(staSsid);
}

void startStaConnection(const String& ssid, const String& password, bool save) {
  String s = ssid;
  String p = password;
  s.trim();
  if (s.length() == 0 || s.length() > 32) return;

  if (save) {
    rememberWifiNetwork(s, p);
    beginWifiAttempt(0);
  } else {
    s.toCharArray(staSsid, sizeof(staSsid));
    p.toCharArray(staPass, sizeof(staPass));
    WiFi.disconnect(false, false);
    delay(30);
    WiFi.begin(staSsid, staPass);
    staConnecting = true;
    lastStaAttempt = millis();
  }
}

void forgetStaConnection() {
  WiFi.disconnect(false, false);
  staSsid[0] = '\0';
  staPass[0] = '\0';
  savedWifiCount = 0;
  memset(savedWifiSsids, 0, sizeof(savedWifiSsids));
  memset(savedWifiPasswords, 0, sizeof(savedWifiPasswords));
  staConnecting = false;
  lastStaAttempt = millis();
  if (prefsReady) {
    saveWifiNetworks();
  }
  Serial.println("[WIFI] STA credentials removed");
}

String loadOrCreateApPassword() {
  if (prefsReady) {
    String savedPassword = prefs.getString("apPass", "");
    if (savedPassword.length() >= 8 && savedPassword.length() <= 63) {
      return savedPassword;
    }
  }

  char password[13];
  for (size_t i = 0; i < sizeof(password) - 1; i++) {
    password[i] = AP_PASSWORD_CHARS[
        esp_random() % (sizeof(AP_PASSWORD_CHARS) - 1)];
  }
  password[sizeof(password) - 1] = '\0';

  if (prefsReady && prefs.putString("apPass", password) != sizeof(password) - 1) {
    Serial.println("[WIFI] Failed to save generated AP password; it may change after reboot");
  }
  return String(password);
}

void setupWifi() {
  WiFi.persistent(false);
  WiFi.mode(WIFI_AP_STA);
  WiFi.setAutoReconnect(false);

  IPAddress apIp(192, 168, 4, 1);
  IPAddress gateway(192, 168, 4, 1);
  IPAddress subnet(255, 255, 255, 0);
  WiFi.softAPConfig(apIp, gateway, subnet);

  String apPassword = loadOrCreateApPassword();
  bool apOk = WiFi.softAP(AP_SSID, apPassword.c_str());
  configTime(0, 0, "pool.ntp.org", "time.cloudflare.com");
  Serial.print("[WIFI] AP ");
  Serial.print(AP_SSID);
  Serial.print(" -> ");
  Serial.print(WiFi.softAPIP());
  Serial.println(apOk ? " OK" : " FAILED");
  Serial.print("[WIFI] AP password: ");
  Serial.println(apPassword);

  if (savedWifiCount > 0) {
    beginWifiAttempt(0);
  }
}

void maintainWifi() {
  if (savedWifiCount == 0) {
    staConnecting = false;
    return;
  }

  if (WiFi.status() == WL_CONNECTED) {
    if (staConnecting) {
      Serial.print("[WIFI] STA connected: ");
      Serial.println(WiFi.localIP());
    }
    staConnecting = false;
    return;
  }

  uint32_t elapsed = millis() - lastStaAttempt;
  if (staConnecting && elapsed > WIFI_CONNECT_TIMEOUT_MS) {
    if (wifiAttemptIndex + 1 < savedWifiCount) {
      beginWifiAttempt((uint8_t)(wifiAttemptIndex + 1));
    } else {
      staConnecting = false;
      WiFi.disconnect(false, false);
      lastStaAttempt = millis();
    }
  }
  if (!staConnecting && elapsed > WIFI_RETRY_MS) {
    beginWifiAttempt(0);
    Serial.println("[WIFI] STA retry");
  }
}

// ===========================================================================
// TFT HELPERS
// ===========================================================================
void drawHeader(const char* title, uint16_t accent) {
  tft.fillRect(0, 0, 160, 14, C_HEADER);
  tft.drawFastHLine(0, 13, 160, accent);

  tft.setTextSize(1);
  tft.setTextColor(accent);
  tft.setCursor(4, 3);
  tft.print(title);

  if (ecoMode) {
    tft.fillRect(130, 3, 26, 9, C_YELLOW);
    tft.setTextColor(C_BG);
    tft.setCursor(134, 4);
    tft.print("ECO");
  } else {
    tft.setTextColor(C_MUTED);
    tft.setCursor(130, 4);
    tft.print(WiFi.status() == WL_CONNECTED ? "STA" : "AP");
  }
}

void drawFooter(const char* text) {
  tft.fillRect(0, 118, 160, 10, C_HEADER);
  tft.setTextSize(1);
  tft.setTextColor(C_MUTED);
  tft.setCursor(3, 120);
  tft.print(text);
}

void drawMenuScreen() {
  releaseSpiBus();
  tft.fillScreen(C_BG);
  drawHeader("ESP32 HUB", C_ACCENT);

  for (uint8_t i = 0; i < 6; i++) {
    int y = 17 + (int)i * 16;
    bool selected = (i == menuIndex);
    if (selected) {
      tft.fillRect(2, y, 156, 15, C_ACCENT);
      tft.setTextColor(C_BG);
    } else {
      tft.fillRect(2, y, 156, 15, (i % 2 == 0) ? C_PANEL : C_BG);
      tft.setTextColor(C_TEXT);
    }

    tft.setTextSize(1);
    tft.setCursor(7, y + 4);
    tft.print(i + 1);
    tft.setCursor(22, y + 4);
    tft.print(menuItems[i]);

    if (selected) {
      tft.setCursor(148, y + 4);
      tft.print(">");
    }
  }

  drawFooter("JOY:NAV  S1:OK  S2:BACK");
}


void openKeyboard(KeyboardTarget target) {
  kbTarget = target;
  kbBuffer[0] = '\0';
  kbBufferLen = 0;
  kbRow = 0;
  kbCol = 0;
  currentScreen = SCREEN_KEYBOARD;
  forceRedraw = true;
  startBeep(2200, 30);
}

String encodeUrlQuery(const String& input) {
  const char hex[] = "0123456789ABCDEF";
  String encoded;
  encoded.reserve(input.length() * 3);
  for (size_t i = 0; i < input.length(); i++) {
    uint8_t c = (uint8_t)input[i];
    if ((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
        (c >= '0' && c <= '9') || c == '-' || c == '_' ||
        c == '.' || c == '~') {
      encoded += (char)c;
    } else {
      encoded += '%';
      encoded += hex[c >> 4];
      encoded += hex[c & 0x0F];
    }
  }
  return encoded;
}

bool getWeatherJson(const String& url, DynamicJsonDocument& document,
                    String& error) {
  WiFiClientSecure secureClient;
  secureClient.setInsecure();
  HTTPClient http;
  http.setConnectTimeout(10000);
  http.setTimeout(12000);
  http.setReuse(false);
  if (!http.begin(secureClient, url)) {
    error = "Hava durumu HTTPS oturumu acilamadi.";
    secureClient.stop();
    return false;
  }
  http.addHeader("Accept", "application/json");
  int code = http.GET();
  if (code != HTTP_CODE_OK) {
    error = code > 0
        ? "Hava durumu servisi HTTP " + String(code)
        : "Hava durumu baglanti hatasi: " + HTTPClient::errorToString(code);
    http.end();
    secureClient.stop();
    return false;
  }
  DeserializationError parseError = deserializeJson(document, http.getStream());
  http.end();
  secureClient.stop();
  if (parseError) {
    error = String("Hava durumu yaniti okunamadi: ") + parseError.c_str();
    return false;
  }
  return true;
}

const char* weatherDescription(int code) {
  if (code == 0) return "Acik";
  if (code == 1) return "Cogunlukla acik";
  if (code == 2) return "Parcali bulutlu";
  if (code == 3) return "Bulutlu";
  if (code == 45 || code == 48) return "Sisli";
  if (code >= 51 && code <= 57) return "Ciseleme";
  if (code >= 61 && code <= 67) return "Yagmurlu";
  if (code >= 71 && code <= 77) return "Karli";
  if (code >= 80 && code <= 82) return "Sagank";
  if (code == 85 || code == 86) return "Kar saganagi";
  if (code >= 95) return "Gok gurultulu";
  return "Degisken";
}

String fetchWeather(const String& requestedCity, String& error) {
  error = "";
  if (WiFi.status() != WL_CONNECTED) {
    error = "Internet yok. Once internetli bir Wi-Fi agina baglanin.";
    return "";
  }
  String city = requestedCity;
  city.trim();
  if (city.length() == 0 || city.length() > 48) {
    error = "Sehir adi 1-48 karakter olmali.";
    return "";
  }

  DynamicJsonDocument geocoding(4096);
  String geocodeUrl =
      "https://geocoding-api.open-meteo.com/v1/search?name=" +
      encodeUrlQuery(city) + "&count=1&language=tr&format=json";
  if (!getWeatherJson(geocodeUrl, geocoding, error)) return "";
  JsonArray results = geocoding["results"].as<JsonArray>();
  if (results.isNull() || results.size() == 0) {
    error = "Sehir bulunamadi: " + city;
    return "";
  }
  JsonObject place = results[0];
  if (place["latitude"].isNull() || place["longitude"].isNull()) {
    error = "Sehir konumu servis yanitinda bulunamadi.";
    return "";
  }

  String latitude = String(place["latitude"].as<float>(), 4);
  String longitude = String(place["longitude"].as<float>(), 4);
  String forecastUrl =
      "https://api.open-meteo.com/v1/forecast?latitude=" + latitude +
      "&longitude=" + longitude +
      "&current=temperature_2m,relative_humidity_2m,apparent_temperature,"
      "weather_code,wind_speed_10m&timezone=auto";
  DynamicJsonDocument forecast(4096);
  if (!getWeatherJson(forecastUrl, forecast, error)) return "";
  JsonObject current = forecast["current"];
  if (current.isNull() || current["temperature_2m"].isNull()) {
    error = "Guncel hava bilgisi bulunamadi.";
    return "";
  }

  String resolvedCity = place["name"] | city;
  String country = place["country"] | "";
  String result = resolvedCity;
  if (country.length()) result += ", " + country;
  result += "\n" + String(weatherDescription(current["weather_code"] | -1));
  result += "\nSicaklik: " +
      String(current["temperature_2m"].as<float>(), 1) + " C";
  result += "\nHissedilen: " +
      String(current["apparent_temperature"].as<float>(), 1) + " C";
  result += "\nNem: " +
      String(current["relative_humidity_2m"] | 0) + "%";
  result += "\nRuzgar: " +
      String(current["wind_speed_10m"].as<float>(), 1) + " km/s";
  result += "\nKaynak: Open-Meteo";
  if (prefsReady) prefs.putString("weatherCity", city);
  return result;
}

void sendKeyboardText() {
  if (kbBufferLen == 0) return;
  String text = String(kbBuffer);
  text.trim();
  if (text.length() == 0) return;

  if (kbTarget == KB_TARGET_MESSAGE) {
    notifyIncomingMessage(text);
    currentScreen = SCREEN_MESSAGES;
    strncpy(popupTitle, "MESAJ GONDERILDI", sizeof(popupTitle) - 1);
    popupTitle[sizeof(popupTitle) - 1] = '\0';
    strncpy(popupText, text.c_str(), sizeof(popupText) - 1);
    popupText[sizeof(popupText) - 1] = '\0';
    popupActive = true;
    popupDirty = true;
    popupUntil = millis() + 2500;
    startBeep(2500, 60);
  } else {
    // KB_TARGET_DEV_AI
    currentScreen = SCREEN_AI;
    lastAiPrompt = text;
    String upper = text;
    upper.toUpperCase();

    // --- WEATHER LOOKUP ---
    if (upper.startsWith("HAVA ") || upper.startsWith("WEATHER ")) {
      uint8_t prefixLen = upper.startsWith("HAVA ") ? 5 : 8;
      String city = text.substring(prefixLen);
      String error;
      String weather = fetchWeather(city, error);
      if (weather.length()) {
        lastAiResponse = weather;
        lastAiError = "";
      } else {
        lastAiResponse = "";
        lastAiError = error;
      }
      aiHasResponse = true;
      aiLinesDirty = true;
    }
    // --- REMINDERS / TIMED TO-DO ---
    else if (upper.startsWith("HATIRLAT") || upper.startsWith("REMIND") ||
             upper.startsWith("ALARM") || upper.startsWith("TODO ") ||
             upper.startsWith("GOREV ")) {
      int prefixLen = 8;
      if (upper.startsWith("REMIND")) prefixLen = 6;
      else if (upper.startsWith("ALARM")) prefixLen = 5;
      else if (upper.startsWith("TODO ")) prefixLen = 5;
      else if (upper.startsWith("GOREV ")) prefixLen = 6;

      String rem = text.substring(prefixLen);
      rem.trim();
      int spaceIdx = rem.indexOf(' ');
      int mins = 0;
      String msg = rem;

      if (spaceIdx > 0) {
        int parsed = rem.substring(0, spaceIdx).toInt();
        if (parsed > 0) {
          mins = parsed;
          msg = rem.substring(spaceIdx + 1);
          msg.trim();
        }
      } else {
        int parsed = rem.toInt();
        if (parsed > 0) {
          mins = parsed;
          msg = "Zaman doldu!";
        }
      }
      if (msg.length() == 0) msg = "Hatirlatma zamani!";
      if (msg.length() > 34) msg = msg.substring(0, 34);

      if (mins < 1 || mins > 10080) {
        lastAiResponse = "";
        lastAiError = "Ornek: TODO 10 KAHVE (1-10080 dakika)";
      } else if (scheduleReminder((uint16_t)mins, msg) >= 0) {
        lastAiResponse = "GOREV ZAMANLANDI\n\nSure: " +
            String(mins) + " dk\nMesaj: " + msg +
            "\nZamaninda ekran bildirimi ve buzzer calar.";
        if (!clockIsSynchronized())
          lastAiResponse += "\nInternet saati yok: gorev yalnizca cihaz acikken sayar.";
        lastAiError = "";
      } else {
        lastAiResponse = "";
        lastAiError = "En fazla 4 aktif hatirlatici olabilir; once YAPILACAKLAR yazin.";
      }
      aiHasResponse = true;
      aiLinesDirty = true;
    }
    // --- LIST TIMED TO-DO ITEMS ---
    else if (upper == "ALARMLAR" || upper == "REMINDERS" ||
             upper == "LISTE" || upper == "YAPILACAKLAR" ||
             upper == "TODOS") {
      String out = "ZAMANLANMIS GOREVLER:\n";
      int count = 0;
      uint32_t now = millis();
      for (int i = 0; i < 4; i++) {
        if (reminders[i].active) {
          count++;
          int32_t remMs;
          if (reminders[i].epochBased && clockIsSynchronized()) {
            remMs = ((int32_t)reminders[i].dueEpoch -
                     (int32_t)time(nullptr)) * 1000L;
          } else {
            remMs = (int32_t)(reminders[i].triggerAtMillis - now);
          }
          int remSec = remMs > 0 ? (remMs / 1000) : 0;
          int remMin = remSec / 60;
          out += String(count) + ") " + String(remMin) + "dk " + String(remSec % 60) + "s: " + String(reminders[i].text) + "\n";
        }
      }
      if (count == 0) out += "Aktif gorev yok.\nOrnek: TODO 10 KAHVE";
      lastAiResponse = out;
      lastAiError = "";
      aiHasResponse = true;
      aiLinesDirty = true;
    }
    // --- 3. THEME CUSTOMIZATION ---
    else if (upper.startsWith("TEMA") || upper.startsWith("THEME")) {
      int pLen = upper.startsWith("TEMA") ? 4 : 5;
      String tStr = upper.substring(pLen);
      tStr.trim();
      int t = tStr.toInt();
      if (t < 1 || t > 5) t = (currentTheme % 5) + 1;
      applyTheme((uint8_t)t);
      const char* tNames[5] = {"SIBER MAVI", "MATRIX YESIL", "RETRO AMBER", "SYNTHWAVE", "MONOKROM"};
      lastAiResponse = "TEMA AYARLANDI!\n\nTema #" + String(t) + ": " + String(tNames[t - 1]) + "\nRenk paleti kaydedildi.";
      lastAiError = "";
      aiHasResponse = true;
      aiLinesDirty = true;
    }
    // --- 4. GAME MAKER / OYUN YAP ---
    else if (upper.startsWith("OYUN YAP") || upper.startsWith("NEW GAME") || upper.startsWith("OYUN ")) {
      int pLen = upper.startsWith("OYUN YAP") ? 8 : (upper.startsWith("NEW GAME") ? 8 : 5);
      String gname = text.substring(pLen);
      gname.trim();
      if (gname.length() == 0) gname = "OZEL OYUN";
      if (gname.length() > 16) gname = gname.substring(0, 16);
      gname.toUpperCase();

      uint8_t t = 1; // SHOOTER default
      if (gname.indexOf("RAKET") >= 0 || gname.indexOf("PADDLE") >= 0 || gname.indexOf("TOP") >= 0) t = 0;
      else if (gname.indexOf("LABIRENT") >= 0 || gname.indexOf("MAZE") >= 0) t = 2;
      else if (gname.indexOf("KARE") >= 0 || gname.indexOf("GRID") >= 0) t = 3;
      else if (gname.indexOf("HAFIZA") >= 0 || gname.indexOf("MEMORY") >= 0) t = 4;
      else if (gname.indexOf("REFLEKS") >= 0 || gname.indexOf("REFLEX") >= 0) t = 5;
      else if (gname.indexOf("ZAR") >= 0 || gname.indexOf("LUCK") >= 0) t = 6;
      else if (gname.indexOf("KART") >= 0 || gname.indexOf("PAIR") >= 0) t = 7;
      else if (gname.indexOf("KOSU") >= 0 || gname.indexOf("RUN") >= 0) t = 8;
      else if (gname.indexOf("NISAN") >= 0 || gname.indexOf("AIM") >= 0) t = 9;
      else {
        uint8_t h = 0;
        for (int i = 0; i < gname.length(); i++) h += (uint8_t)gname[i];
        t = (uint8_t)(h % 10);
      }

      strncpy(customGameName, gname.c_str(), sizeof(customGameName) - 1);
      customGameName[sizeof(customGameName) - 1] = '\0';
      customGameTemplate = t;
      customGameActive = true;
      // custom game handled dynamically

      const char* tNames[10] = {"PADDLE", "SHOOTER", "MAZE", "GRID", "MEMORY", "REFLEX", "LUCK", "PAIRS", "RUNNER", "AIM"};
      lastAiResponse = "YENI OYUN URETILDI!\n\nIsim: " + String(customGameName) + "\nMotor: " + String(tNames[t]) + "\n\nOynamak icin:\nGAMES > STOCK GAMES menusunu acin.";
      lastAiError = "";
      aiHasResponse = true;
      aiLinesDirty = true;
      startBeep(2400, 100);
    }
    // --- 5. HELP / YARDIM ---
    else if (upper == "HELP" || upper == "YARDIM" || upper == "?") {
      lastAiResponse = "GELISTIRICI KOMUTLARI:\n"
                       "- HATIRLAT <dk> <mesaj>\n"
                       "- TODO <dk> <gorev>\n"
                       "- YAPILACAKLAR (Aktif liste)\n"
                       "- HAVA <sehir> (Internet hava durumu)\n"
                       "- OYUN YAP <isim>\n"
                       "- TEMA <1-5> (Renk paleti)\n"
                       "- LED ON / LED OFF\n"
                       "- BEEP (Ses testi)\n"
                       "- STATUS (Sistem durumu)\n"
                       "- REBOOT (Yeniden baslat)\n"
                       "- Diger her sey -> AI'a sorulur!";
      lastAiError = "";
      aiHasResponse = true;
      aiLinesDirty = true;
    }
    else if (upper == "LED ON" || upper == "ISIK AC") {
      setLedState(true, true);
      lastAiResponse = "KOMUT BASARILI:\nLED ACIK (GPIO25)";
      lastAiError = "";
      aiHasResponse = true;
      aiLinesDirty = true;
    } else if (upper == "LED OFF" || upper == "ISIK KAPAT") {
      setLedState(false, true);
      lastAiResponse = "KOMUT BASARILI:\nLED KAPALI";
      lastAiError = "";
      aiHasResponse = true;
      aiLinesDirty = true;
    } else if (upper == "BEEP" || upper == "DIT") {
      startBeep(2000, 300);
      lastAiResponse = "KOMUT BASARILI:\nBUZZER CALINDI (2000Hz)";
      lastAiError = "";
      aiHasResponse = true;
      aiLinesDirty = true;
    } else if (upper == "REBOOT" || upper == "YENIDEN BASLAT") {
      lastAiResponse = "YENIDEN BASLATILIYOR...";
      lastAiError = "";
      aiHasResponse = true;
      aiLinesDirty = true;
      rebootAt = millis() + 1200;
    } else if (upper == "STATUS" || upper == "DURUM") {
      lastAiResponse = "SISTEM DURUMU:\nAP: 192.168.4.1\nWiFi: " + 
        String(WiFi.status() == WL_CONNECTED ? "BAGLI (" + WiFi.localIP().toString() + ")" : "BAGLI DEGIL") + 
        "\nSD: " + String(sdReady ? "HAZIR" : "YOK") + "\nFW: 5.1.0";
      lastAiError = "";
      aiHasResponse = true;
      aiLinesDirty = true;
    } else {
      // Send as AI prompt
      String provider = lastAiProvider.length() > 0 ? lastAiProvider : "groq";
      String model = lastAiModel.length() > 0 ? lastAiModel : defaultModelFor(provider);
      String key = "";
      if (prefsReady) {
        Preferences p;
        if (p.begin("console", true)) {
          key = p.getString("ai_key", "");
          p.end();
        }
      }
      if (key.length() < 10) {
        lastAiResponse = "API KEY GEREKLI\n\nCihaz AI sorgusu icin\nweb paneline girin:\n192.168.4.1\nDeveloper sekmesinden\nbir kez key girin.";
        lastAiError = "API key required";
        aiHasResponse = false;
        aiLinesDirty = true;
      } else {
        aiBusy = true;
        aiLinesDirty = true;
        drawAiScreen();
        String response;
        String aiError;
        int httpCode = 0;
        bool ok = performAiRequest(provider, key, text, model, response, aiError, httpCode);
        aiBusy = false;
        if (ok) {
          lastAiResponse = response;
          lastAiError = "";
          aiHasResponse = true;
        } else {
          lastAiError = aiError;
          lastAiResponse = "AI HATA (HTTP " + String(httpCode) + "):\n" + aiError;
          aiHasResponse = false;
        }
        aiLinesDirty = true;
      }
    }
    startBeep(2500, 60);
  }
  forceRedraw = true;
}

void drawKeyboardScreen() {
  releaseSpiBus();
  tft.fillScreen(C_BG);
  drawHeader(kbTarget == KB_TARGET_MESSAGE ? "MESAJ YAZ" : "DEV / AI TERMINAL", 
             kbTarget == KB_TARGET_MESSAGE ? C_ACCENT2 : C_GREEN);

  // Input Box (Y = 16 to 39)
  tft.fillRect(2, 16, 156, 23, C_PANEL);
  tft.drawRect(2, 16, 156, 23, kbTarget == KB_TARGET_MESSAGE ? C_ACCENT2 : C_GREEN);

  tft.setTextSize(1);
  if (kbBufferLen == 0) {
    tft.setTextColor(C_MUTED);
    tft.setCursor(6, 24);
    tft.print(kbTarget == KB_TARGET_MESSAGE ? "Mesaj yazin..." : "Komut / AI prompt...");
  } else {
    tft.setTextColor(C_TEXT);
    if (kbBufferLen <= 23) {
      tft.setCursor(6, 24);
      tft.print(kbBuffer);
      tft.setTextColor(C_YELLOW);
      tft.print("_");
    } else {
      char line1[25];
      strncpy(line1, kbBuffer, 23);
      line1[23] = '\0';
      tft.setCursor(6, 19);
      tft.print(line1);
      tft.setCursor(6, 29);
      tft.print(kbBuffer + 23);
      tft.setTextColor(C_YELLOW);
      tft.print("_");
    }
  }

  // Keyboard Matrix (5 rows x 10 cols)
  // Rows: Y = 41, 55, 69, 83, 97 (Height 13)
  for (int r = 0; r < 5; r++) {
    int ky = 41 + r * 14;
    for (int c = 0; c < 10; c++) {
      // Space special handling on row 4
      if (r == 4 && c == 1) continue; // merged with col 0

      int kx = 4 + c * 15;
      int kw = 14;
      int kh = 12;

      bool isSpace = (r == 4 && c == 0);
      if (isSpace) {
        kw = 29; // covers col 0 and 1
      }

      bool isSelected = false;
      if (isSpace) {
        isSelected = (kbRow == 4 && (kbCol == 0 || kbCol == 1));
      } else {
        isSelected = (kbRow == r && kbCol == c);
      }

      uint16_t boxBg = C_PANEL2;
      uint16_t txtColor = C_TEXT;

      if (r == 4 && c == 8) { // SIL
        txtColor = C_RED;
      } else if (r == 4 && c == 9) { // OK
        txtColor = C_GREEN;
      } else if (isSpace) {
        txtColor = C_ACCENT;
      }

      if (isSelected) {
        if (r == 4 && c == 8) {
          boxBg = C_RED;
          txtColor = C_TEXT;
        } else if (r == 4 && c == 9) {
          boxBg = C_GREEN;
          txtColor = C_BG;
        } else {
          boxBg = C_YELLOW;
          txtColor = C_BG;
        }
      }

      tft.fillRect(kx, ky, kw, kh, boxBg);
      tft.drawRect(kx, ky, kw, kh, isSelected ? C_TEXT : C_PANEL);

      tft.setTextColor(txtColor);
      tft.setTextSize(1);
      if (isSpace) {
        tft.setCursor(kx + 3, ky + 2);
        tft.print("SPACE");
      } else if (r == 4 && c == 8) {
        tft.setCursor(kx + 1, ky + 2);
        tft.print("SIL");
      } else if (r == 4 && c == 9) {
        tft.setCursor(kx + 2, ky + 2);
        tft.print("OK");
      } else {
        tft.setCursor(kx + 4, ky + 2);
        tft.print(KB_KEYS[r][c]);
      }
    }
  }

  drawFooter("JOY:SEC  S1:GONDER  S2:SIL");
}

void drawMessagesScreen() {
  releaseSpiBus();
  tft.fillScreen(C_BG);
  drawHeader("MESSAGES", C_ACCENT2);

  if (msgCount == 0) {
    tft.setTextColor(C_MUTED);
    tft.setTextSize(1);
    tft.setCursor(12, 32);
    tft.print("Henuz mesaj yok.");
    tft.setCursor(12, 48);
    tft.setTextColor(C_GREEN);
    tft.print("JOY TIKLA: MESAJ YAZ");
    tft.setCursor(12, 64);
    tft.setTextColor(C_MUTED);
    tft.print("Veya web'den gonder.");
  } else {
    uint8_t visible = msgCount;
    if (visible > MSG_VISIBLE) visible = MSG_VISIBLE;
    if (messageIndex >= visible) messageIndex = visible - 1;

    for (uint8_t i = 0; i < visible; i++) {
      int y = 17 + (int)i * 18;
      bool selected = (i == messageIndex);
      if (selected) {
        tft.fillRect(2, y, 156, 16, C_ACCENT2);
        tft.setTextColor(C_BG);
      } else {
        tft.fillRect(2, y, 156, 16, (i % 2 == 0) ? C_PANEL : C_BG);
        tft.setTextColor(C_TEXT);
      }

      char line[30];
      oneLineCopy(getMessageText(i), line, sizeof(line), 24);
      tft.setTextSize(1);
      tft.setCursor(5, y + 5);
      tft.print(i + 1);
      tft.setCursor(15, y + 5);
      tft.print(line);
    }
  }

  drawFooter("JOY:YAZ  S1:AC  S2:GERI");
}

void drawMessageDetailScreen() {
  releaseSpiBus();
  tft.fillScreen(C_BG);
  drawHeader("MESSAGE", C_ACCENT2);

  char lines[12][27];
  sanitizeAscii(detailText, asciiScratch, sizeof(asciiScratch));
  int count = wrapText(asciiScratch, 25, &lines[0][0], 27, 12);

  int maxScroll = imax(0, count - 10);
  if (detailScroll > maxScroll) detailScroll = maxScroll;
  if (detailScroll < 0) detailScroll = 0;

  tft.setTextColor(C_TEXT);
  tft.setTextSize(1);
  for (int i = 0; i < 10; i++) {
    int idx = detailScroll + i;
    if (idx >= count) break;
    tft.setCursor(4, 17 + i * 10);
    tft.print(lines[idx]);
  }

  drawFooter("JOY:YAZ  UP/DN:KAY  S2:GERI");
}

void drawLightScreen() {
  releaseSpiBus();
  tft.fillScreen(C_BG);
  drawHeader("LIGHT & POWER", C_YELLOW);

  const int rowY[3] = {18, 40, 62};
  for (uint8_t i = 0; i < 3; i++) {
    int y = rowY[i];
    bool selected = (i == lightRow);
    if (selected) {
      tft.fillRect(2, y, 156, 18, C_PANEL2);
      tft.fillRect(2, y, 3, 18, C_YELLOW);
      tft.setTextColor(C_YELLOW);
    } else {
      tft.fillRect(2, y, 156, 18, C_BG);
      tft.setTextColor(C_TEXT);
    }
    tft.setTextSize(1);
    tft.setCursor(9, y + 6);
    if (i == 0) tft.print("LED OUTPUT");
    else if (i == 1) tft.print("BRIGHTNESS");
    else tft.print("POWER MODE");
  }

  tft.setTextSize(1);
  tft.setTextColor(ledOn ? C_GREEN : C_MUTED);
  tft.setCursor(105, 24);
  tft.print(ledOn ? "ON" : "OFF");

  tft.setTextColor(C_TEXT);
  tft.setCursor(105, 46);
  tft.print(ledBrightness);

  tft.drawRect(105, 56, 48, 4, C_MUTED);
  int bar = (int)((ledBrightness * 46UL) / 255UL);
  if (bar > 0) tft.fillRect(106, 57, bar, 2, C_YELLOW);

  tft.setTextColor(ecoMode ? C_GREEN : C_ACCENT);
  tft.setCursor(85, 68);
  tft.print(ecoMode ? "ECO 25%" : "FULL 100%");

  tft.setTextColor(C_MUTED);
  tft.setCursor(6, 88);
  tft.print("CPU ");
  tft.print(getCpuFrequencyMhz());
  tft.print("MHz  WIFI ");
  tft.print(ecoMode ? "SLEEP" : "FULL");

  tft.setCursor(6, 99);
  tft.print("LED OUT ");
  int outPercent = ecoMode ? 25 : 100;
  tft.print(outPercent);
  tft.print("% of set");

  tft.fillRect(0, 108, 160, 20, C_HEADER);
  tft.setTextColor(C_MUTED);
  tft.setCursor(3, 110);
  tft.print("L/R:BRIGHT  S1:TOGGLE");
  tft.setCursor(3, 120);
  tft.print("S2:BACK");
}

void drawAiScreen() {
  releaseSpiBus();
  tft.fillScreen(C_BG);
  drawHeader("AI CONSOLE", C_GREEN);

  if (aiBusy) {
    tft.setTextColor(C_ACCENT);
    tft.setCursor(8, 36);
    tft.print("AI REQUEST IN PROGRESS");
    tft.setTextColor(C_MUTED);
    tft.setCursor(8, 50);
    tft.print("HTTPS / TLS...");
  } else {
    if (aiLinesDirty) {
      sanitizeAscii(lastAiResponse.c_str(), asciiScratch, sizeof(asciiScratch));
      aiLineCount = wrapText(asciiScratch, 26, &aiLines[0][0], AI_LINE_WIDTH, AI_LINE_MAX);
      if (aiLineCount == 0) {
        const char* hint = "No AI response yet.\nOpen the web panel,\ngo to Developer and\nsend a prompt.";
        sanitizeAscii(hint, asciiScratch, sizeof(asciiScratch));
        aiLineCount = wrapText(asciiScratch, 26, &aiLines[0][0], AI_LINE_WIDTH, AI_LINE_MAX);
      }
      aiLinesDirty = false;
    }

    int maxScroll = imax(0, aiLineCount - AI_VISIBLE_LINES);
    if (aiScroll > maxScroll) aiScroll = maxScroll;
    if (aiScroll < 0) aiScroll = 0;

    tft.setTextColor(lastAiError.length() > 0 ? C_RED : C_TEXT);
    tft.setTextSize(1);
    for (int i = 0; i < AI_VISIBLE_LINES; i++) {
      int idx = aiScroll + i;
      if (idx >= aiLineCount) break;
      tft.setCursor(3, 17 + i * 10);
      tft.print(aiLines[idx]);
    }
  }

  drawFooter("UP/DN SCROLL  S2:BACK");
}

void drawSettingsScreen() {
  releaseSpiBus();
  tft.fillScreen(C_BG);
  drawHeader("SETTINGS", C_ACCENT);

  char uptime[16];
  formatUptime(millis(), uptime, sizeof(uptime));

  tft.setTextSize(1);

  tft.setTextColor(C_MUTED);
  tft.setCursor(4, 17);
  tft.print("AP ");
  tft.setTextColor(C_TEXT);
  tft.print("192.168.4.1");
  tft.setTextColor(C_MUTED);
  tft.print(" STA ");
  tft.setTextColor(WiFi.status() == WL_CONNECTED ? C_GREEN : C_MUTED);
  tft.print(WiFi.status() == WL_CONNECTED ? "OK" : "--");

  tft.setCursor(4, 28);
  tft.setTextColor(C_MUTED);
  tft.print("SD ");
  if (sdReady) {
    tft.setTextColor(C_GREEN);
    tft.print("OK ");
    tft.print(humanBytes(SD.totalBytes()));
  } else {
    tft.setTextColor(C_RED);
    tft.print("NOT FOUND");
  }

  tft.setCursor(4, 39);
  tft.setTextColor(C_MUTED);
  tft.print("HEAP ");
  tft.setTextColor(C_TEXT);
  tft.print(ESP.getFreeHeap() / 1024);
  tft.print("KB  CPU ");
  tft.print(getCpuFrequencyMhz());
  tft.print("MHz");

  tft.setCursor(4, 50);
  tft.setTextColor(C_MUTED);
  tft.print("UPTIME ");
  tft.setTextColor(C_TEXT);
  tft.print(uptime);

  tft.setCursor(4, 61);
  tft.setTextColor(C_MUTED);
  tft.print("MODE ");
  tft.setTextColor(ecoMode ? C_GREEN : C_ACCENT);
  tft.print(ecoMode ? "ECO 25%" : "FULL 100%");
  tft.setTextColor(C_MUTED);
  tft.print(" FW ");
  tft.setTextColor(C_TEXT);
  tft.print(FW_VERSION);

  tft.setCursor(4, 72);
  tft.setTextColor(C_MUTED);
  tft.print("JOY ");
  tft.setTextColor(C_TEXT);
  tft.print(joystick.centerX);
  tft.print("/");
  tft.print(joystick.centerY);
  tft.setTextColor(joystick.calibrated ? C_GREEN : C_YELLOW);
  tft.print(joystick.calibrated ? " CAL" : " RAW");

  for (uint8_t i = 0; i < SETTINGS_ROWS; i++) {
    int y = 84 + (int)i * 11;
    bool selected = (i == settingsRow);
    if (selected) {
      tft.fillRect(2, y - 1, 156, 11, C_PANEL2);
    }
    tft.setTextColor(selected ? C_ACCENT : C_TEXT);
    tft.setCursor(5, y);
    tft.print(selected ? "> " : "  ");
    tft.print(settingsLabels[i]);
  }

  drawFooter("UP/DN  S1:OK  S2:BACK");
  lastSettingsRefresh = millis();
}

// ===========================================================================
// JOYSTICK CALIBRATION WIZARD
// ===========================================================================
constexpr uint32_t JOY_CAL_SETTLE_MS = 700;
constexpr uint32_t JOY_CAL_CENTER_MS = 1200;
constexpr uint32_t JOY_CAL_SAMPLE_MS = 1200;
constexpr int16_t  JOY_CAL_MIN_TRAVEL = 500;
constexpr int16_t  JOY_CAL_MIN_SPAN = 600;

CalStep calStep = CAL_INTRO;
uint32_t calStepStart = 0;
uint32_t calLastDraw = 0;
uint32_t calSumX = 0;
uint32_t calSumY = 0;
uint16_t calSamples = 0;
int16_t calMinX = 4095;
int16_t calMaxX = 0;
int16_t calMinY = 4095;
int16_t calMaxY = 0;
int16_t calCenterX = 2048;
int16_t calCenterY = 2048;
int16_t calLeftMin = 0, calLeftMax = 0;
int16_t calRightMin = 0, calRightMax = 0;
int16_t calUpMin = 0, calUpMax = 0;
int16_t calDownMin = 0, calDownMax = 0;
char calMessage[42];

void startCalStep(CalStep step) {
  calStep = step;
  calStepStart = millis();
  calLastDraw = 0;
  calSumX = 0;
  calSumY = 0;
  calSamples = 0;
  calMinX = 4095;
  calMaxX = 0;
  calMinY = 4095;
  calMaxY = 0;
  forceRedraw = true;
}

void beginJoystickCalibration() {
  calMessage[0] = '\0';
  currentScreen = SCREEN_JOY_CAL;
  startCalStep(CAL_INTRO);
  startBeep(1800, 30);
}

void calFail(const char* message) {
  snprintf(calMessage, sizeof(calMessage), "%s", message);
  calStep = CAL_FAIL;
  forceRedraw = true;
  startBeep(700, 120);
}

void drawCalProgressBar(uint32_t elapsed, uint32_t total) {
  if (elapsed > total) elapsed = total;
  tft.drawRect(10, 94, 140, 10, C_MUTED);
  int w = (int)((elapsed * 138UL) / total);
  uint16_t color = (elapsed < JOY_CAL_SETTLE_MS) ? C_YELLOW : C_GREEN;
  if (w > 0) tft.fillRect(11, 95, w, 8, color);
}

void drawJoyCalScreen() {
  releaseSpiBus();
  tft.fillScreen(C_BG);
  drawHeader("JOY CALIBRATION", C_ACCENT2);
  tft.setTextSize(1);

  if (calStep == CAL_INTRO) {
    tft.setTextColor(C_TEXT);
    tft.setCursor(6, 22);
    tft.print("Leave the stick centered.");
    tft.setCursor(6, 36);
    tft.print("You will push LEFT, RIGHT,");
    tft.setCursor(6, 48);
    tft.print("UP and DOWN when asked.");
    tft.setTextColor(C_MUTED);
    tft.setCursor(6, 64);
    tft.print("Keep holding until the bar");
    tft.setCursor(6, 76);
    tft.print("is full.");
    tft.setTextColor(C_GREEN);
    tft.setCursor(6, 96);
    tft.print("S1: START   S2: CANCEL");
    return;
  }

  if (calStep == CAL_DONE) {
    tft.setTextColor(C_GREEN);
    tft.setCursor(6, 20);
    tft.print(prefsReady ? "CALIBRATION SAVED" : "CALIBRATION APPLIED");
    tft.setTextColor(C_TEXT);
    tft.setCursor(6, 36);
    tft.print("CENTER ");
    tft.print(calCenterX);
    tft.print(",");
    tft.print(calCenterY);
    tft.setCursor(6, 48);
    tft.print("X ");
    tft.print(joystick.minX);
    tft.print("..");
    tft.print(joystick.maxX);
    tft.setCursor(6, 60);
    tft.print("Y ");
    tft.print(joystick.minY);
    tft.print("..");
    tft.print(joystick.maxY);
    tft.setCursor(6, 72);
    tft.setTextColor(C_MUTED);
    tft.print(joystick.invertX ? "X INVERTED" : "X NORMAL");
    tft.print("  ");
    tft.print(joystick.invertY ? "Y INVERTED" : "Y NORMAL");
    if (!prefsReady) {
      tft.setTextColor(C_RED);
      tft.setCursor(6, 84);
      tft.print("NVS WRITE FAILED");
    }
    tft.setTextColor(C_GREEN);
    tft.setCursor(6, 96);
    tft.print("S1/S2: BACK");
    return;
  }

  if (calStep == CAL_FAIL) {
    tft.setTextColor(C_RED);
    tft.setCursor(6, 20);
    tft.print("CALIBRATION FAILED");
    tft.setTextColor(C_TEXT);
    tft.setCursor(6, 36);
    tft.print(calMessage);
    tft.setTextColor(C_MUTED);
    tft.setCursor(6, 60);
    tft.print("Check wiring and push the");
    tft.setCursor(6, 72);
    tft.print("stick fully each way.");
    tft.setTextColor(C_GREEN);
    tft.setCursor(6, 96);
    tft.print("S1: RETRY   S2: CANCEL");
    return;
  }

  uint8_t stepNo = 1;
  const char* prompt = "";
  const char* hint = "";
  switch (calStep) {
    case CAL_CENTER:
      stepNo = 1;
      prompt = "HOLD STILL";
      hint = "Sampling center...";
      break;
    case CAL_LEFT:
      stepNo = 2;
      prompt = "PUSH LEFT";
      hint = "Hold until bar is full";
      break;
    case CAL_RIGHT:
      stepNo = 3;
      prompt = "PUSH RIGHT";
      hint = "Hold until bar is full";
      break;
    case CAL_UP:
      stepNo = 4;
      prompt = "PUSH UP";
      hint = "Hold until bar is full";
      break;
    case CAL_DOWN:
      stepNo = 5;
      prompt = "PUSH DOWN";
      hint = "Hold until bar is full";
      break;
    default:
      break;
  }

  tft.setTextColor(C_MUTED);
  tft.setCursor(4, 17);
  tft.print("STEP ");
  tft.print(stepNo);
  tft.print("/5");

  tft.setTextSize(2);
  tft.setTextColor(C_TEXT);
  tft.setCursor(6, 31);
  tft.print(prompt);

  tft.setTextSize(1);
  tft.setTextColor(C_MUTED);
  tft.setCursor(6, 54);
  tft.print(hint);

  tft.setCursor(6, 70);
  tft.setTextColor(C_TEXT);
  tft.print("RAW X");
  tft.print(joystick.x);
  tft.print(" Y");
  tft.print(joystick.y);

  tft.setCursor(6, 82);
  tft.print("POS ");
  int px = joystick.percentX();
  int py = joystick.percentY();
  if (px >= 0) tft.print("+");
  tft.print(px);
  tft.print("%  ");
  if (py >= 0) tft.print("+");
  tft.print(py);
  tft.print("%");

  uint32_t sampleMs = (calStep == CAL_CENTER) ? JOY_CAL_CENTER_MS : JOY_CAL_SAMPLE_MS;
  drawCalProgressBar(millis() - calStepStart, JOY_CAL_SETTLE_MS + sampleMs);

  drawFooter("S2: CANCEL");
}

int calExcursion(int16_t lo, int16_t hi, int16_t center) {
  int dLo = (int)lo - (int)center;
  int dHi = (int)hi - (int)center;
  return (abs(dLo) > abs(dHi)) ? dLo : dHi;
}

void finishJoystickCalibration() {
  int dxL = calExcursion(calLeftMin, calLeftMax, calCenterX);
  int dxR = calExcursion(calRightMin, calRightMax, calCenterX);
  int dyU = calExcursion(calUpMin, calUpMax, calCenterY);
  int dyD = calExcursion(calDownMin, calDownMax, calCenterY);

  if (abs(dxL) < JOY_CAL_MIN_TRAVEL || abs(dxR) < JOY_CAL_MIN_TRAVEL ||
      (dxL > 0) == (dxR > 0)) {
    calFail("X AXIS RANGE TOO SMALL");
    return;
  }
  if (abs(dyU) < JOY_CAL_MIN_TRAVEL || abs(dyD) < JOY_CAL_MIN_TRAVEL ||
      (dyU > 0) == (dyD > 0)) {
    calFail("Y AXIS RANGE TOO SMALL");
    return;
  }

  // A stick may be wired so that LEFT/UP produce a higher ADC value.
  bool invX = dxL > 0;
  bool invY = dyU > 0;

  int16_t x0, x1, y0, y1;
  if (invX) {
    x1 = calLeftMax;
    x0 = calRightMin;
  } else {
    x0 = calLeftMin;
    x1 = calRightMax;
  }
  if (invY) {
    y1 = calUpMax;
    y0 = calDownMin;
  } else {
    y0 = calUpMin;
    y1 = calDownMax;
  }

  // Guarantee a usable span even when the stick was not pushed to its limit.
  if ((int)calCenterX - x0 < JOY_CAL_MIN_SPAN) x0 = calCenterX - JOY_CAL_MIN_SPAN;
  if (x0 < 0) x0 = 0;
  if (x1 - (int)calCenterX < JOY_CAL_MIN_SPAN) x1 = calCenterX + JOY_CAL_MIN_SPAN;
  if (x1 > 4095) x1 = 4095;
  if ((int)calCenterY - y0 < JOY_CAL_MIN_SPAN) y0 = calCenterY - JOY_CAL_MIN_SPAN;
  if (y0 < 0) y0 = 0;
  if (y1 - (int)calCenterY < JOY_CAL_MIN_SPAN) y1 = calCenterY + JOY_CAL_MIN_SPAN;
  if (y1 > 4095) y1 = 4095;

  joystick.setCalibration(calCenterX, calCenterY, x0, x1, y0, y1, invX, invY);
  saveJoystickCalibration();

  calStep = CAL_DONE;
  forceRedraw = true;
  startBeep(2400, 60);
}

void updateCalibration() {
  if (calStep < CAL_CENTER || calStep > CAL_DOWN) return;

  uint32_t elapsed = millis() - calStepStart;
  uint32_t sampleMs = (calStep == CAL_CENTER) ? JOY_CAL_CENTER_MS : JOY_CAL_SAMPLE_MS;
  uint32_t total = JOY_CAL_SETTLE_MS + sampleMs;

  if (elapsed >= JOY_CAL_SETTLE_MS && elapsed < total) {
    calSumX += (uint16_t)joystick.x;
    calSumY += (uint16_t)joystick.y;
    calSamples++;
    if (joystick.x < calMinX) calMinX = joystick.x;
    if (joystick.x > calMaxX) calMaxX = joystick.x;
    if (joystick.y < calMinY) calMinY = joystick.y;
    if (joystick.y > calMaxY) calMaxY = joystick.y;
  }

  if (elapsed >= total) {
    if (calSamples < 10) {
      calFail("NO ADC SAMPLES");
      return;
    }

    int16_t avgX = (int16_t)(calSumX / calSamples);
    int16_t avgY = (int16_t)(calSumY / calSamples);

    if (calStep == CAL_CENTER) {
      if ((calMaxX - calMinX) > 700 || (calMaxY - calMinY) > 700) {
        calFail("STICK MOVED - HOLD STILL");
        return;
      }
      calCenterX = avgX;
      calCenterY = avgY;
      startCalStep(CAL_LEFT);
      startBeep(1800, 20);
      return;
    }

    if (calStep == CAL_LEFT) {
      if (abs(calExcursion(calMinX, calMaxX, calCenterX)) < JOY_CAL_MIN_TRAVEL) {
        calFail("PUSH LEFT FURTHER");
        return;
      }
      calLeftMin = calMinX;
      calLeftMax = calMaxX;
      startCalStep(CAL_RIGHT);
    } else if (calStep == CAL_RIGHT) {
      if (abs(calExcursion(calMinX, calMaxX, calCenterX)) < JOY_CAL_MIN_TRAVEL) {
        calFail("PUSH RIGHT FURTHER");
        return;
      }
      calRightMin = calMinX;
      calRightMax = calMaxX;
      startCalStep(CAL_UP);
    } else if (calStep == CAL_UP) {
      if (abs(calExcursion(calMinY, calMaxY, calCenterY)) < JOY_CAL_MIN_TRAVEL) {
        calFail("PUSH UP FURTHER");
        return;
      }
      calUpMin = calMinY;
      calUpMax = calMaxY;
      startCalStep(CAL_DOWN);
    } else if (calStep == CAL_DOWN) {
      if (abs(calExcursion(calMinY, calMaxY, calCenterY)) < JOY_CAL_MIN_TRAVEL) {
        calFail("PUSH DOWN FURTHER");
        return;
      }
      calDownMin = calMinY;
      calDownMax = calMaxY;
      finishJoystickCalibration();
      return;
    }
    startBeep(2000, 15);
  }

  if (millis() - calLastDraw >= 120) {
    calLastDraw = millis();
    forceRedraw = true;
  }
}

void resetJoystickCalibration() {
  joystick.resetCalibration();
  saveJoystickCalibration();
  startBeep(1200, 40);
  forceRedraw = true;
}

// ===========================================================================
// SD ROM LIBRARY
// ===========================================================================
bool endsWithNoCase(const char* text, const char* suffix) {
  size_t textLen = strlen(text);
  size_t suffixLen = strlen(suffix);
  if (suffixLen > textLen) return false;
  for (size_t i = 0; i < suffixLen; i++) {
    char a = text[textLen - suffixLen + i];
    char b = suffix[i];
    if (a >= 'A' && a <= 'Z') a = (char)(a - 'A' + 'a');
    if (b >= 'A' && b <= 'Z') b = (char)(b - 'A' + 'a');
    if (a != b) return false;
  }
  return true;
}

bool isRomFileName(const char* name) {
  // .gba files are deliberately ignored: this board has no GBA core and the
  // old GBA folder has been replaced by /games/gbc.
  return endsWithNoCase(name, ".gb") || endsWithNoCase(name, ".gbc");
}

int romNameCompare(const char* a, const char* b) {
  while (*a && *b) {
    char ca = *a;
    char cb = *b;
    if (ca >= 'A' && ca <= 'Z') ca = (char)(ca - 'A' + 'a');
    if (cb >= 'A' && cb <= 'Z') cb = (char)(cb - 'A' + 'a');
    if (ca != cb) return (int)ca - (int)cb;
    a++;
    b++;
  }
  return (int)(unsigned char)*a - (int)(unsigned char)*b;
}

bool buildRomPath(char* out, size_t outSize, const char* dir, const char* name) {
  if (outSize == 0) return false;
  int written = snprintf(out, outSize, "%s/%s", dir, name);
  return written > 0 && (size_t)written < outSize;
}

// Walks one directory and its immediate sub-folders. The ROM library used
// to look only at the top level, which is why a card whose files sat one
// folder deeper reported "no ROM files found".
int scanRomsIn(const char* path, uint8_t& count, uint8_t depth) {
  if (depth > 2) return 0;

  File dir = SD.open(path);
  if (!dir || !dir.isDirectory()) {
    if (dir) dir.close();
    return 0;
  }

  int found = 0;
  File entry = dir.openNextFile();
  while (entry) {
    if (count >= ROM_MAX_ENTRIES) {
      entry.close();
      break;
    }

    if (entry.isDirectory()) {
      char child[ROM_PATH_MAX];
      const char* childName = entry.name();
      if (childName != nullptr && childName[0] != '\0' && childName[0] != '.') {
        int childLen = snprintf(child, sizeof(child), "%s/%s", path, childName);
        if (childLen > 0 && (size_t)childLen < sizeof(child)) {
          entry.close();
          found += scanRomsIn(child, count, (uint8_t)(depth + 1));
          entry = dir.openNextFile();
          continue;
        }
      }
    } else {
      // Some SD libraries return the full path from name(); keep only the
      // last component so the label and the built path stay clean.
      const char* rawName = entry.name();
      const char* slash = strrchr(rawName, '/');
      const char* baseName = slash ? slash + 1 : rawName;

      if (isRomFileName(baseName)) {
        // Build the path from the complete directory entry name, never from
        // the shortened display label. If the path would not fit, skip the
        // entry instead of storing a path that can never be opened.
        if (buildRomPath(romEntries[count].path, sizeof(romEntries[count].path),
                         path, baseName)) {
          strncpy(romEntries[count].name, baseName, sizeof(romEntries[count].name) - 1);
          romEntries[count].name[sizeof(romEntries[count].name) - 1] = '\0';
          romEntries[count].size = entry.size();
          // Peek at header byte 0x0143: bit 7 set (0x80/0xC0) means the
          // cartridge boots in Game Boy Color mode on the new core.
          romEntries[count].gbc = false;
          if (entry.size() > 0x0143) {
            releaseSpiBus();
            File probe = SD.open(romEntries[count].path, FILE_READ);
            if (probe) {
              if (probe.seek(0x0143)) {
                int flag = probe.read();
                if (flag >= 0 && (flag & 0x80)) romEntries[count].gbc = true;
              }
              probe.close();
            }
          }
          count++;
          found++;
        }
      }
    }

    entry.close();
    entry = dir.openNextFile();
  }
  dir.close();
  return found;
}

// Directories scanned for ROMs. The Retro-Go collection comes first, then
// the legacy /games tree so cards prepared for older firmware keep working.
// The old /games/gba folder is intentionally not scanned.
const char* const ROM_SCAN_DIRS[] = {
  RETRO_GO_GB_DIR,
  RETRO_GO_GBC_DIR,
  RETRO_GO_ROMS_DIR,
  ROM_DIR_GB,
  ROM_DIR_GBC,
  GAMES_DIR
};
constexpr uint8_t ROM_SCAN_DIR_COUNT =
    (uint8_t)(sizeof(ROM_SCAN_DIRS) / sizeof(ROM_SCAN_DIRS[0]));

void sortRomEntries() {
  for (uint8_t i = 1; i < romCount; i++) {
    RomEntry key = romEntries[i];
    int j = (int)i - 1;
    while (j >= 0 && romNameCompare(romEntries[j].name, key.name) > 0) {
      romEntries[j + 1] = romEntries[j];
      j--;
    }
    romEntries[j + 1] = key;
  }
}

// When true, scanRoms() keeps .gbc files and .gb cartridges whose header
// declares Game Boy Color support (CGB flag 0x80/0xC0).
bool romGbcOnly = false;

void scanRoms() {
  romCount = 0;
  if (!sdReady) {
    romIndex = 0;
    return;
  }

  releaseSpiBus();
  for (uint8_t d = 0; d < ROM_SCAN_DIR_COUNT && romCount < ROM_MAX_ENTRIES; d++) {
    uint8_t before = romCount;
    scanRomsIn(ROM_SCAN_DIRS[d], romCount, 0);
    if (romGbcOnly) {
      // Some colour-capable cartridges use the .gb extension. Classify them
      // by the cartridge header, not just the filename suffix.
      uint8_t keep = before;
      for (uint8_t i = before; i < romCount; i++) {
        if (endsWithNoCase(romEntries[i].path, ".gbc") ||
            romEntries[i].gbc) {
          romEntries[keep++] = romEntries[i];
        }
      }
      romCount = keep;
    }
    releaseSpiBus();
  }
  // The same ROM reachable from two folders must not be played twice.
  for (uint8_t i = 0; i < romCount; i++) {
    for (uint8_t j = (uint8_t)(i + 1); j < romCount;) {
      if (strcmp(romEntries[i].path, romEntries[j].path) == 0) {
        for (uint8_t k = j; k + 1 < romCount; k++) romEntries[k] = romEntries[k + 1];
        romCount--;
      } else {
        j++;
      }
    }
  }
  sortRomEntries();
  releaseSpiBus();

  if (romIndex >= romCount) romIndex = 0;
}

// GBC ROMS: list only the Game Boy Color files. They are played with the
// full-colour Peanut-GB CGB core, exactly like the .gbc files in the main
// ROM Library.
void openGbcLibrary() {
  romGbcOnly = true;
  romIndex = 0;
  scanRoms();
  romGbcOnly = false;
  currentScreen = SCREEN_ROM_LIBRARY;
  forceRedraw = true;
  startBeep(2000, 25);
}

void openRomLibrary() {
  romIndex = 0;
  scanRoms();
  currentScreen = SCREEN_ROM_LIBRARY;
  forceRedraw = true;
  startBeep(2000, 25);
}

void drawRomLibraryScreen() {
  releaseSpiBus();
  tft.fillScreen(C_BG);
  drawHeader("ROM LIBRARY", C_ACCENT2);
  tft.setTextSize(1);

  uint8_t gbCount = 0;
  uint8_t gbcCount = 0;
  for (uint8_t i = 0; i < romCount; i++) {
    if (romEntries[i].gbc) gbcCount++;
    else gbCount++;
  }

  tft.setTextColor(C_MUTED);
  tft.setCursor(4, 16);
  tft.print("GB ");
  tft.setTextColor(C_GREEN);
  tft.print(gbCount);
  tft.setTextColor(C_MUTED);
  tft.print(" GBC ");
  tft.setTextColor(C_YELLOW);
  tft.print(gbcCount);
  tft.setTextColor(C_MUTED);
  tft.print(" FILES");
  tft.setCursor(4, 26);
  tft.setTextColor(C_MUTED);
  tft.print("B=GB C=GBC");

  if (!sdReady) {
    tft.setTextColor(C_RED);
    tft.setCursor(6, 42);
    tft.print("SD CARD NOT MOUNTED");
    drawFooter("S2: BACK");
    return;
  }

  if (romCount == 0) {
    tft.setTextColor(C_TEXT);
    tft.setCursor(6, 38);
    tft.print("No ROM files found.");
    tft.setTextColor(C_MUTED);
    tft.setCursor(6, 54);
    tft.print("Copy .gb files to");
    tft.setCursor(6, 66);
    tft.print("/games/gb");
    tft.setCursor(6, 82);
    tft.print("Copy .gbc files to");
    tft.setCursor(6, 94);
    tft.print("/games/gbc");
    drawFooter("S1: RESCAN  S2: BACK");
    return;
  }

  uint8_t first = 0;
  if (romIndex >= ROM_VISIBLE_ROWS) first = romIndex - ROM_VISIBLE_ROWS + 1;

  for (uint8_t i = 0; i < ROM_VISIBLE_ROWS; i++) {
    uint8_t idx = first + i;
    if (idx >= romCount) break;
    int y = 27 + (int)i * 10;
    bool selected = (idx == romIndex);
    if (selected) {
      tft.fillRect(2, y - 1, 156, 10, C_PANEL2);
    }
    tft.setTextColor(selected ? C_TEXT : (romEntries[idx].gbc ? C_YELLOW : C_GREEN));
    tft.setCursor(4, y);
    tft.print(romEntries[idx].gbc ? "C " : "B ");
    char label[23];
    strncpy(label, romEntries[idx].name, 22);
    label[22] = '\0';
    tft.print(label);
  }

  tft.setTextColor(C_MUTED);
  tft.setCursor(4, 106);
  tft.print(humanBytes(romEntries[romIndex].size));
  tft.print("  ");
  tft.print(romEntries[romIndex].gbc ? "GAME BOY COLOR" : "GAME BOY");

  drawFooter("S1: PLAY  S2: BACK");
}

// ===========================================================================
// RETRO GAMES MENU
// ===========================================================================
constexpr uint8_t GAMES_MENU_ROWS = 3;
const char* gamesMenuLabels[GAMES_MENU_ROWS] = {
  "STOCK GAMES",
  "RETRO GO",
  "GB / GBC ROMS"
};
uint8_t gamesMenuRow = 0;
Screen romLibraryReturnScreen = SCREEN_SETTINGS;

void drawGamesMenuScreen() {
  releaseSpiBus();
  tft.fillScreen(C_BG);
  drawHeader("RETRO GAMES", C_ACCENT);
  tft.setTextSize(1);

  for (uint8_t i = 0; i < GAMES_MENU_ROWS; i++) {
    int y = 18 + (int)i * 22;
    bool selected = (i == gamesMenuRow);
    if (selected) {
      tft.fillRect(2, y, 156, 19, C_ACCENT);
      tft.setTextColor(C_BG);
    } else {
      tft.fillRect(2, y, 156, 19, C_PANEL);
      tft.setTextColor(C_TEXT);
    }
    tft.setCursor(8, y + 6);
    tft.print(gamesMenuLabels[i]);
  }

  tft.setTextColor(C_MUTED);
  tft.setCursor(4, 88);
  tft.print("Snake / Flappy / Dash");
  tft.setCursor(4, 98);
  tft.print("Retro-Go: GB/GBC, Snake, 2048");

  drawFooter("UP/DN  S1:OK  S2:BACK");
}

void handleGamesMenuInput() {
  bool moved = false;
  if (joystick.takeUp()) {
    gamesMenuRow = (gamesMenuRow == 0) ? (GAMES_MENU_ROWS - 1) : (gamesMenuRow - 1);
    moved = true;
  }
  if (joystick.takeDown()) {
    gamesMenuRow = (gamesMenuRow + 1) % GAMES_MENU_ROWS;
    moved = true;
  }
  if (moved) {
    forceRedraw = true;
    startBeep(1800, 15);
  }

  if (consumeSelect()) {
    if (gamesMenuRow == 0) {
      stockGamesIndex = 0;
      currentScreen = SCREEN_STOCK_GAMES;
      forceRedraw = true;
    } else if (gamesMenuRow == 1) {
      startRetroGoMenu();
    } else {
      romLibraryReturnScreen = SCREEN_GAMES_MENU;
      openRomLibrary();
    }
  }

  if (consumeBack()) {
    currentScreen = SCREEN_MENU;
    forceRedraw = true;
  }
}

// ===========================================================================
// RETRO GO  (RETRO GAMES > RETRO GO)
// ===========================================================================
// Retro-Go on this board is a *collection*, not a second firmware:
//   - it owns the /retro_go tree on the SD card (ROMs + documents),
//   - its games are played with the on-device cores (Peanut-GB, Snake,
//     2048, Breaker),
//   - it is entered from the device menu with RETRO GAMES > RETRO GO.
// Every game below is self-contained in this file, so all of them are
// playable without an SD card and without a ROM file.

constexpr uint8_t RETRO_ROWS = 5;
// The in-game grid has one extra row: CARD INFO. It is not part of the
// Retro-Go launcher menu, so it gets its own label table below.
constexpr uint8_t RETRO_GAME_COUNT = 6;

// Retro-Go runtime state. The definitions live late in the sketch (with the
// Retro-Go code); they are declared extern here so handleGamesMenuInput()
// and other early functions compile top-to-bottom. Arduino only generates
// prototypes for *functions*, never for variables.
extern uint8_t retroMenuIndex;
extern uint8_t retroGamesIndex;
extern bool retroLibActive;
extern bool retroShowCardInfo;
extern bool retroRunDirty;
extern Screen gbReturnScreen;
extern bool retroRunInput;
// Set while a built-in Retro-Go game ran this iteration, so the main loop
// does not clear joystick edges the game still has to read.

void drawRetroRunScreen();
void startRetroGame(RetroGameKind kind);
void updateRetroGame();
void leaveRetroRun();
void handleRetroRunInput();
// Built-in stock games are opened from RETRO GAMES > STOCK GAMES.

// Entry point used by the RETRO GAMES menu. Defined here next to the state.
void startRetroGoMenu() {
  retroMenuIndex = 0;
  retroGamesIndex = 0;
  retroLibActive = false;
  retroShowCardInfo = false;
  retroRunDirty = true;
  scanRoms();
  currentScreen = SCREEN_GAMES_MENU;
  forceRedraw = true;
  startBeep(2000, 25);
}

// 2048 state. Defined late (with the 2048 code); extern here so the
// launcher compiles top-to-bottom. Only non-constexpr globals get extern:
// constexpr values are compile-time constants and need no declaration.
extern uint16_t tgBoard[];
extern uint32_t tgScore;
extern uint32_t tgBest;
extern bool tgGameOver;
extern bool tgWon;

// Breaker state, same reason as above.
extern uint8_t brBricks[];
extern int brPaddleX;
extern int brPrevPaddleX;
extern int brBallX;
extern int brBallY;
extern int brBallDX;
extern int brBallDY;
extern int brPrevBallX;
extern int brPrevBallY;
extern bool brLaunched;
extern bool brGameOver;
extern bool brCleared;
extern uint32_t brScore;
extern uint32_t brBest;
extern uint32_t brLastMove;

// Retro-Go runtime state. The DEFINITIONS live here; the extern block
// above only lets earlier functions see them. Arduino compiles
// top-to-bottom and generates prototypes solely for functions.
uint8_t retroMenuIndex = 0;
uint8_t retroGamesIndex = 0;
bool retroLibActive = false;
bool retroShowCardInfo = false;
bool retroRunDirty = true;
Screen gbReturnScreen = SCREEN_ROM_LIBRARY;
bool retroRunInput = false;

// 2048 state.
constexpr uint8_t TG_BOARD = 4;
uint16_t tgBoard[TG_BOARD * TG_BOARD];
uint32_t tgScore = 0;
uint32_t tgBest = 0;
bool tgGameOver = false;
bool tgWon = false;

// Breaker state.
constexpr int BR_COLS = 8;
constexpr int BR_ROWS = 5;
uint8_t brBricks[BR_COLS * BR_ROWS];
int brPaddleX = 62;
int brPrevPaddleX = 62;
int brBallX = 80;
int brBallY = 90;
int brBallDX = 3;
int brBallDY = -3;
int brPrevBallX = 80;
int brPrevBallY = 90;
bool brLaunched = false;
bool brGameOver = false;
bool brCleared = false;
uint32_t brScore = 0;
uint32_t brBest = 0;
uint32_t brLastMove = 0;

struct RetroMenuItem {
  const char* name;
  const char* info;
  RetroGameKind kind;
};

// The first RETRO_ROWS entries are the launcher menu; the grid also uses
// the last entry, CARD INFO, so the array is RETRO_GAME_COUNT long.
const RetroMenuItem retroMenu[RETRO_GAME_COUNT] = {
  {"SD ROMS",     "SD + retro_go", RG_KIND_GB},
  {"GBC ROMS",    "gbc + roms",    RG_KIND_GB},
  {"SNAKE",       "arcade",        RG_KIND_SNAKE},
  {"2048",        "puzzle",        RG_KIND_2048},
  {"BREAKER",     "brick game",    RG_KIND_BREAKER},
  {"CARD INFO",   "card info",     RG_KIND_GB}
};

// ---------------------------------------------------------------------------
// Retro-Go menu screens
// ---------------------------------------------------------------------------
void drawRetroMenuScreen() {
  releaseSpiBus();
  tft.fillScreen(C_BG);
  drawHeader("RETRO GO", C_GREEN);
  tft.setTextSize(1);

  for (uint8_t i = 0; i < RETRO_ROWS; i++) {
    int y = 17 + (int)i * 18;
    bool selected = (i == retroMenuIndex);
    if (selected) {
      tft.fillRect(2, y, 156, 16, C_GREEN);
      tft.setTextColor(C_BG);
    } else {
      tft.fillRect(2, y, 156, 16, (i % 2 == 0) ? C_PANEL : C_BG);
      tft.setTextColor(C_TEXT);
    }
    tft.setCursor(6, y + 4);
    tft.print(retroMenu[i].name);
    if (selected) {
      tft.setCursor(146, y + 4);
      tft.print(">");
    }
  }

  tft.setTextColor(C_MUTED);
  tft.setCursor(4, 108);
  tft.print(retroMenu[retroMenuIndex].info);
  drawFooter("UP/DN  S1:OK  S2:BACK");
}

void enterRetroMenuItem() {
  switch (retroMenuIndex) {
    case 0:
      // Everything the card offers: /retro_go/roms + /games (.gb/.gbc).
      retroGamesIndex = 0;
      currentScreen = SCREEN_RETRO_RUN;
      startRetroGame(RG_KIND_GB);
      break;
    case 1:
      // Game Boy Color folder only - the .gbc files uploaded from the web panel.
      romLibraryReturnScreen = SCREEN_RETRO_GAMES;
      openGbcLibrary();
      break;
    case 2:
      retroGamesIndex = 2;
      currentScreen = SCREEN_RETRO_RUN;
      startRetroGame(RG_KIND_SNAKE);
      break;
    case 3:
      retroGamesIndex = 3;
      currentScreen = SCREEN_RETRO_RUN;
      startRetroGame(RG_KIND_2048);
      break;
    case 4:
      retroGamesIndex = 4;
      currentScreen = SCREEN_RETRO_RUN;
      startRetroGame(RG_KIND_BREAKER);
      break;
    default:
      retroGamesIndex = 0;
      currentScreen = SCREEN_RETRO_RUN;
      startRetroGame(RG_KIND_GB);
      break;
  }
}

void handleRetroMenuInput() {
  bool moved = false;
  if (joystick.takeUp()) {
    retroMenuIndex = (retroMenuIndex == 0) ? (RETRO_ROWS - 1) : (retroMenuIndex - 1);
    moved = true;
  }
  if (joystick.takeDown()) {
    retroMenuIndex = (retroMenuIndex + 1) % RETRO_ROWS;
    moved = true;
  }
  if (moved) {
    forceRedraw = true;
    startBeep(1800, 15);
  }

  if (consumeSelect()) {
    enterRetroMenuItem();
  }

  if (consumeBack()) {
    currentScreen = SCREEN_GAMES_MENU;
    gamesMenuRow = 0;
    forceRedraw = true;
  }
}

// ===========================================================================
// GAME BOY / GAME BOY COLOR EMULATOR (Peanut-GB)
// ===========================================================================
void drawRetroLibScreen() {
  releaseSpiBus();
  tft.fillScreen(C_BG);
  drawHeader("RETRO GO - ROMS", C_GREEN);
  tft.setTextSize(1);

  uint8_t gbCount = 0;
  uint8_t gbcCount = 0;
  for (uint8_t i = 0; i < romCount; i++) {
    if (romEntries[i].gbc) gbcCount++;
    else gbCount++;
  }

  tft.setCursor(4, 16);
  tft.setTextColor(C_MUTED);
  tft.print("GB ");
  tft.setTextColor(C_GREEN);
  tft.print(gbCount);
  tft.setTextColor(C_MUTED);
  tft.print(" GBC ");
  tft.setTextColor(C_YELLOW);
  tft.print(gbcCount);
  tft.setCursor(4, 26);
  tft.setTextColor(C_MUTED);
  tft.print("B=GB C=GBC");

  if (!sdReady) {
    tft.setTextColor(C_RED);
    tft.setCursor(6, 42);
    tft.print("SD CARD NOT MOUNTED");
    drawFooter("S1: RESCAN  S2: BACK");
    return;
  }

  if (romCount == 0) {
    tft.setTextColor(C_TEXT);
    tft.setCursor(6, 36);
    tft.print("No ROM files found.");
    tft.setTextColor(C_MUTED);
    tft.setCursor(6, 52);
    tft.print("GB  -> /retro_go/roms/gb");
    tft.setCursor(6, 64);
    tft.print("GBC -> /retro_go/roms/gbc");
    tft.setCursor(6, 80);
    tft.print("Old /games/gb + gbc OK.");
    drawFooter("S1: RESCAN  S2: BACK");
    return;
  }

  uint8_t first = 0;
  if (romIndex >= ROM_VISIBLE_ROWS) first = romIndex - ROM_VISIBLE_ROWS + 1;

  for (uint8_t i = 0; i < ROM_VISIBLE_ROWS; i++) {
    uint8_t idx = first + i;
    if (idx >= romCount) break;
    int y = 27 + (int)i * 10;
    bool selected = (idx == romIndex);
    if (selected) {
      tft.fillRect(2, y - 1, 156, 10, C_PANEL2);
    }
    tft.setTextColor(selected ? C_TEXT : (romEntries[idx].gbc ? C_YELLOW : C_GREEN));
    tft.setCursor(4, y);
    tft.print(romEntries[idx].gbc ? "C " : "B ");
    char label[23];
    strncpy(label, romEntries[idx].name, 22);
    label[22] = '\0';
    tft.print(label);
  }

  tft.setTextColor(C_MUTED);
  tft.setCursor(4, 106);
  tft.print(humanBytes(romEntries[romIndex].size));
  tft.print("  ");
  tft.print(romEntries[romIndex].gbc ? "GAME BOY COLOR" : "GAME BOY");

  drawFooter("S1: PLAY  S2: BACK");
}

void startRetroLib() {
  romIndex = 0;
  scanRoms();
  retroGamesIndex = 0;
  retroLibActive = true;
  retroRunDirty = true;
  startBeep(2000, 25);
}

void handleRetroLibInput() {
  bool moved = false;
  if (joystick.takeUp() && romIndex > 0) {
    romIndex--;
    moved = true;
  }
  if (joystick.takeDown() && (uint16_t)(romIndex + 1) < romCount) {
    romIndex++;
    moved = true;
  }
  if (moved) {
    retroRunDirty = true;
    startBeep(1800, 15);
  }

  if (consumeSelect()) {
    if (romCount == 0) {
      scanRoms();
      retroRunDirty = true;
      startBeep(2000, 25);
      return;
    }

    char title[24];
    strncpy(title, romEntries[romIndex].name, sizeof(title) - 1);
    title[sizeof(title) - 1] = '\0';
    char* dot = strrchr(title, '.');
    if (dot) *dot = '\0';

    if (startGameBoy(romEntries[romIndex].path, title)) {
      // The emulator took over; the return path is the Retro-Go library.
      gbReturnScreen = SCREEN_RETRO_RUN;
      retroRunDirty = false;
    } else {
      retroRunDirty = true;
    }
    return;
  }

  if (consumeBack()) {
    retroLibActive = false;
    currentScreen = SCREEN_RETRO_GAMES;
    forceRedraw = true;
  }
}

// ===========================================================================
// RETRO GO - in-game launcher (game grid + card info + dispatcher)
// ===========================================================================
void drawRetroGamesScreen() {
  releaseSpiBus();
  tft.fillScreen(C_BG);
  drawHeader("RETRO GO", C_GREEN);
  tft.setTextSize(1);

  for (uint8_t i = 0; i < RETRO_GAME_COUNT; i++) {
    // Six rows must fit above the footer line at y = 106.
    int y = 14 + (int)i * 14;
    bool selected = (i == retroGamesIndex);
    if (selected) {
      tft.fillRect(2, y, 156, 13, C_GREEN);
      tft.setTextColor(C_BG);
    } else {
      tft.fillRect(2, y, 156, 13, (i % 2 == 0) ? C_PANEL : C_BG);
      tft.setTextColor(C_TEXT);
    }
    tft.setCursor(6, y + 3);
    tft.print(i + 1);
    tft.setCursor(18, y + 3);
    tft.print(retroMenu[i].name);
    tft.setCursor(92, y + 3);
    if (i == 0) {
      tft.print(romCount);
      tft.print(" ROM");
    } else {
      tft.print(retroMenu[i].info);
    }
  }

  tft.setTextColor(C_MUTED);
  tft.setCursor(4, 106);
  tft.print("Every game here is playable.");
  drawFooter("UP/DN  S1:OK  S2:BACK");
}

void drawRetroCardInfo() {
  releaseSpiBus();
  tft.fillScreen(C_BG);
  drawHeader("RETRO GO - CARD", C_GREEN);
  tft.setTextSize(1);

  tft.setTextColor(C_MUTED);
  tft.setCursor(4, 17);
  tft.print("SD ");
  tft.setTextColor(sdReady ? C_GREEN : C_RED);
  tft.print(sdReady ? "OK" : "NOT MOUNTED");
  if (sdReady) {
    tft.setTextColor(C_MUTED);
    tft.print("  ");
    tft.setTextColor(C_TEXT);
    tft.print(humanBytes(SD.totalBytes()));
  }

  tft.setTextColor(C_MUTED);
  tft.setCursor(4, 29);
  tft.print("ROMS FOUND ");
  tft.setTextColor(C_TEXT);
  tft.print(romCount);
  tft.setTextColor(C_MUTED);
  tft.print("  (gb ");
  uint8_t gbCount = 0;
  uint8_t gbcCount = 0;
  for (uint8_t i = 0; i < romCount; i++) {
    if (romEntries[i].gbc) gbcCount++;
    else gbCount++;
  }
  tft.print(gbCount);
  tft.print(" / gbc ");
  tft.print(gbcCount);
  tft.print(")");

  if (sdReady) {
    tft.setTextColor(C_MUTED);
    tft.setCursor(4, 47);
    tft.print("ON THE SD CARD:");
    tft.setTextColor(C_TEXT);
    tft.setCursor(4, 59);
    tft.print("/retro_go/roms/gb");
    tft.setCursor(4, 69);
    tft.print("/retro_go/roms/gbc");
    tft.setCursor(4, 79);
    tft.print("/retro_go/ekstra_projeler");
    tft.setCursor(4, 89);
    tft.print("/retro_go/*.md");
    tft.setTextColor(C_MUTED);
    tft.setCursor(4, 101);
    tft.print("Docs: sohbet, notlar, todo");
  } else {
    // The mount failed: show what the SPI probe found instead of the folder
    // list, so the card can be fixed without a serial console.
    tft.setTextColor(C_YELLOW);
    tft.setCursor(4, 47);
    tft.print(sdDiagLine1);
    tft.setTextColor(C_TEXT);
    tft.setCursor(4, 59);
    tft.print(sdDiagLine2);
    tft.setTextColor(C_ACCENT);
    tft.setCursor(4, 71);
    switch (sdTestCode) {
      case SD_TEST_OK_400K: tft.print("TEST: ok @400kHz"); break;
      case SD_TEST_OK_4M:   tft.print("TEST: ok @4MHz"); break;
      case SD_TEST_OK_10M:  tft.print("TEST: ok @10MHz"); break;
      case SD_TEST_NO_ANSWER:tft.print("TEST: no answer"); break;
      case SD_TEST_INIT_FAIL:tft.print("TEST: init fail"); break;
      case SD_TEST_NO_FS:   tft.print("TEST: no filesystem"); break;
      case SD_TEST_MISO_HIGH: tft.print("TEST: MISO HIGH"); break;
      case SD_TEST_MISO_LOW:  tft.print("TEST: MISO LOW"); break;
      default:              tft.print("TEST: not run"); break;
    }
    tft.setTextColor(C_MUTED);
    tft.setCursor(4, 81);
    tft.print("CS5 SCK18 MOSI23 MISO19");
    tft.setCursor(4, 91);
    tft.print("VCC 3.3-5V; GND common");
    tft.setCursor(4, 101);
    tft.print("FAT32/MBR; retry 15s");
  }

  drawFooter("S1/S2: BACK");
}

void startRetroGame(RetroGameKind kind) {
  retroRunDirty = true;
  retroLibActive = false;
  retroShowCardInfo = false;
  // Keep the grid cursor on the launched game: every branch below indexes
  // retroMenu[retroGamesIndex], so the cursor must match the kind.
  switch (kind) {
    case RG_KIND_SNAKE:   retroGamesIndex = 2; break;
    case RG_KIND_2048:    retroGamesIndex = 3; break;
    case RG_KIND_BREAKER: retroGamesIndex = 4; break;
    default:              retroGamesIndex = 0; break;
  }
  switch (kind) {
    case RG_KIND_SNAKE:
      startSnakeGame();
      startBeep(2000, 25);
      break;
    case RG_KIND_2048:
      start2048Game();
      startBeep(2000, 25);
      break;
    case RG_KIND_BREAKER:
      startBreakerGame();
      startBeep(2000, 25);
      break;
    default:
      startRetroLib();
      break;
  }
}

void updateRetroGame() {
  switch (retroMenu[retroGamesIndex].kind) {
    case RG_KIND_SNAKE:
      updateSnakeGame();
      break;
    case RG_KIND_2048:
      update2048Game();
      break;
    case RG_KIND_BREAKER:
      updateBreakerGame();
      break;
    default:
      break;
  }
}

// Draw only the screen that is showing right now. Redrawing the whole grid
// on every tick would make the menu flicker.
void drawRetroRunScreen() {
  if (retroLibActive) {
    drawRetroLibScreen();
    return;
  }
  if (retroShowCardInfo) {
    drawRetroCardInfo();
    retroRunDirty = false;
    return;
  }
  if (retroMenu[retroGamesIndex].kind == RG_KIND_GB) {
    drawRetroGamesScreen();
    return;
  }
  switch (retroMenu[retroGamesIndex].kind) {
    case RG_KIND_SNAKE:
      drawSnakeScreen();
      break;
    case RG_KIND_2048:
      draw2048Screen();
      break;
    case RG_KIND_BREAKER:
      drawBreakerScreen();
      break;
    default:
      drawRetroGamesScreen();
      break;
  }
  retroRunDirty = false;
}

void leaveRetroRun() {
  retroLibActive = false;
  retroShowCardInfo = false;
  retroRunDirty = true;
  currentScreen = SCREEN_RETRO_GAMES;
  forceRedraw = true;
  startBeep(1200, 30);
}

void handleRetroRunInput() {
  // ROM library screen of the Retro-Go collection owns its own input.
  if (retroLibActive) {
    handleRetroLibInput();
    return;
  }

  // Card-info is an overlay on the grid: any keypress exits it first so
  // the grid cursor behind it cannot move while it is showing.
  if (retroShowCardInfo) {
    if (consumeSelect() || consumeBack() || joystick.takeUp() ||
        joystick.takeDown() || joystick.takeLeft() || joystick.takeRight()) {
      retroShowCardInfo = false;
      retroRunDirty = true;
      startBeep(1200, 25);
    }
    return;
  }

  const RetroGameKind kind = retroMenu[retroGamesIndex].kind;
  bool up = joystick.takeUp();
  bool down = joystick.takeDown();
  bool left = joystick.takeLeft();
  bool right = joystick.takeRight();
  bool select = consumeSelect();
  bool back = consumeBack();

  // Selection grid: shown for ROMS/CARD INFO.
  if (kind == RG_KIND_GB) {
    if (up) {
      retroGamesIndex = (retroGamesIndex == 0) ? (uint8_t)(RETRO_GAME_COUNT - 1)
                                              : (uint8_t)(retroGamesIndex - 1);
      startBeep(1800, 15);
      retroRunDirty = true;
    }
    if (down) {
      retroGamesIndex = (uint8_t)((retroGamesIndex + 1) % RETRO_GAME_COUNT);
      startBeep(1800, 15);
      retroRunDirty = true;
    }
    if (select) {
      // Row 0 is the ROM library, row 1 is GBC-only, row 5 is card info.
      if (retroGamesIndex == 0) {
        startRetroLib();
        return;
      }
      if (retroGamesIndex == 1) {
        romLibraryReturnScreen = SCREEN_RETRO_RUN;
        openGbcLibrary();
        return;
      }
      if (retroGamesIndex == RETRO_GAME_COUNT - 1) {
        retroShowCardInfo = true;
        retroRunDirty = true;
        startBeep(2000, 20);
        return;
      }
      // Rows 2..4 map to SNAKE / 2048 / BREAKER in retroMenu.
      startRetroGame(retroMenu[retroGamesIndex].kind);
      return;
    }
    if (back) {
      leaveRetroRun();
      return;
    }
    return;
  }

  switch (kind) {
    case RG_KIND_SNAKE:
      // Snake steers itself, so the stick is not used for selection here.
      if (select) {
        if (snakeGameOver) {
          startSnakeGame();
        } else {
          snakePaused = !snakePaused;
          startBeep(snakePaused ? 900 : 1800, 25);
        }
      }
      if (snakePaused || snakeGameOver) {
        if (up) retroGamesIndex = (retroGamesIndex + RETRO_GAME_COUNT - 1) % RETRO_GAME_COUNT;
        if (down) retroGamesIndex = (retroGamesIndex + 1) % RETRO_GAME_COUNT;
        if (up || down) {
          startBeep(1800, 15);
          startRetroGame(retroMenu[retroGamesIndex].kind);
          return;
        }
      } else {
        if (up && snakeDirY == 0) { snakeNextDirX = 0; snakeNextDirY = -1; }
        if (down && snakeDirY == 0) { snakeNextDirX = 0; snakeNextDirY = 1; }
        if (left && snakeDirX == 0) { snakeNextDirX = -1; snakeNextDirY = 0; }
        if (right && snakeDirX == 0) { snakeNextDirX = 1; snakeNextDirY = 0; }
        select = false;
      }
      break;

    case RG_KIND_2048:
      if (tgGameOver) {
        if (left) retroGamesIndex = (retroGamesIndex + RETRO_GAME_COUNT - 1) % RETRO_GAME_COUNT;
        if (right) retroGamesIndex = (retroGamesIndex + 1) % RETRO_GAME_COUNT;
        if (left || right) {
          startBeep(1800, 15);
          startRetroGame(retroMenu[retroGamesIndex].kind);
          return;
        }
        if (select) start2048Game();
      } else {
        if (up) handle2048Swipe(0, -1);
        if (down) handle2048Swipe(0, 1);
        if (left) handle2048Swipe(-1, 0);
        if (right) handle2048Swipe(1, 0);
      }
      break;

    case RG_KIND_BREAKER:
      if (brGameOver || brCleared) {
        if (left) retroGamesIndex = (retroGamesIndex + RETRO_GAME_COUNT - 1) % RETRO_GAME_COUNT;
        if (right) retroGamesIndex = (retroGamesIndex + 1) % RETRO_GAME_COUNT;
        if (left || right) {
          startBeep(1800, 15);
          startRetroGame(retroMenu[retroGamesIndex].kind);
          return;
        }
      }
      // Breaker steers with the live stick position, so only S1 is used here.
      if (select) {
        if (brGameOver || brCleared) {
          startBreakerGame();
        } else {
          brLaunched = !brLaunched;
          startBeep(1800, 20);
          retroRunDirty = true;
        }
      }
      break;

    default:
      break;
  }

  if (back) {
    leaveRetroRun();
  }
}

// ===========================================================================
// BUILT-IN GAME 2: 2048
// ===========================================================================
constexpr int TG_CELL = 32;
constexpr int TG_X = 0;
constexpr int TG_Y = 14;

// Tile colours indexed by the exponent (0 = empty, 1 = 2, ... 11 = 2048).
const uint16_t TG_COLORS[12] = {
  C_GAME_BG, 0x18E3, 0x2965, 0x4208, 0x6310,
  0x7BCF, 0xFD20, 0xFB80, 0xF800, 0xC800,
  0x07E0, 0xFFE0
};

void tgPlaceRandomTile() {
  uint8_t freeCells[TG_BOARD * TG_BOARD];
  uint8_t freeCount = 0;
  for (uint8_t i = 0; i < TG_BOARD * TG_BOARD; i++) {
    if (tgBoard[i] == 0) freeCells[freeCount++] = i;
  }
  if (freeCount == 0) return;
  uint8_t pick = freeCells[random(0, freeCount)];
  tgBoard[pick] = (random(0, 10) == 0) ? 2 : 1;
}

void tgSaveBest() {
  if (tgScore > tgBest) {
    tgBest = tgScore;
    tgBestBoot = tgScore;
    if (prefsReady) prefs.putUInt("best2048", tgBest);
  }
}

void start2048Game() {
  for (uint8_t i = 0; i < TG_BOARD * TG_BOARD; i++) tgBoard[i] = 0;
  tgScore = 0;
  tgBest = tgBestBoot;
  tgGameOver = false;
  tgWon = false;
  tgPlaceRandomTile();
  tgPlaceRandomTile();
  retroRunDirty = true;
}

// Returns false when the swipe could not move anything.
// Packs one row/column toward index 0, merging equal neighbours once.
// Returns true when the line actually changed, so a useless swipe does
// not spawn a random tile. Compares against the entry content.
bool tgMoveLine(uint8_t* line, uint8_t len) {
  uint8_t before[TG_BOARD];
  for (uint8_t i = 0; i < len; i++) before[i] = line[i];

  uint16_t merged[TG_BOARD];
  int write = 0;
  for (uint8_t i = 0; i < len; i++) {
    if (line[i] != 0) merged[write++] = line[i];
  }
  for (uint8_t i = 0; i < len; i++) line[i] = 0;

  uint8_t out = 0;
  uint8_t i = 0;
  while (i < write) {
    if (i + 1 < write && merged[i] == merged[i + 1] && merged[i] < 11) {
      uint16_t value = (uint16_t)(merged[i] + 1);
      line[out++] = (uint8_t)value;
      tgScore += ((uint32_t)1 << value);
      if (value >= 11) tgWon = true;
      i += 2;
    } else {
      line[out++] = (uint8_t)merged[i];
      i++;
    }
  }

  for (uint8_t k = 0; k < len; k++) {
    if (line[k] != before[k]) return true;
  }
  return false;
}

bool tgCanMove() {
  for (uint8_t y = 0; y < TG_BOARD; y++) {
    for (uint8_t x = 0; x < TG_BOARD; x++) {
      uint8_t idx = (uint8_t)(y * TG_BOARD + x);
      if (tgBoard[idx] == 0) return true;
      if (x + 1 < TG_BOARD && tgBoard[idx] == tgBoard[idx + 1]) return true;
      if (y + 1 < TG_BOARD && tgBoard[idx] == tgBoard[idx + TG_BOARD]) return true;
    }
  }
  return false;
}

void handle2048Swipe(int8_t dx, int8_t dy) {
  if (tgGameOver) return;

  bool anyChange = false;
  uint16_t snapshot[TG_BOARD * TG_BOARD];
  memcpy(snapshot, tgBoard, sizeof(snapshot));

  for (uint8_t lineNo = 0; lineNo < TG_BOARD; lineNo++) {
    uint16_t line[TG_BOARD];
    for (uint8_t i = 0; i < TG_BOARD; i++) {
      uint8_t x = 0;
      uint8_t y = 0;
      if (dx != 0) {
        x = (uint8_t)((dx > 0) ? (TG_BOARD - 1 - i) : i);
        y = lineNo;
      } else {
        y = (uint8_t)((dy > 0) ? (TG_BOARD - 1 - i) : i);
        x = lineNo;
      }
      line[i] = (uint16_t)tgBoard[y * TG_BOARD + x];
    }

    uint8_t bytes[TG_BOARD];
    for (uint8_t i = 0; i < TG_BOARD; i++) bytes[i] = (uint8_t)line[i];
    if (tgMoveLine(bytes, TG_BOARD)) anyChange = true;

    for (uint8_t i = 0; i < TG_BOARD; i++) {
      uint8_t x = 0;
      uint8_t y = 0;
      if (dx != 0) {
        x = (uint8_t)((dx > 0) ? (TG_BOARD - 1 - i) : i);
        y = lineNo;
      } else {
        y = (uint8_t)((dy > 0) ? (TG_BOARD - 1 - i) : i);
        x = lineNo;
      }
      tgBoard[y * TG_BOARD + x] = bytes[i];
    }
  }

  if (!anyChange) {
    memcpy(tgBoard, snapshot, sizeof(snapshot));
    retroRunDirty = true;
    return;
  }

  tgPlaceRandomTile();
  if (!tgCanMove()) {
    tgGameOver = true;
    tgSaveBest();
    hapticPulse(160);
    startBeep(300, 240);
  } else {
    startBeep(2200, 18);
  }
  retroRunDirty = true;
}

void update2048Game() {
  if (retroRunDirty) draw2048Screen();
}

void draw2048Screen() {
  releaseSpiBus();
  tft.fillRect(0, 0, 160, 128, C_BG);
  tft.fillRect(0, 0, 160, 13, C_HEADER);
  tft.drawFastHLine(0, 13, 160, C_ACCENT2);
  tft.setTextSize(1);
  tft.setTextColor(C_ACCENT2);
  tft.setCursor(3, 3);
  tft.print("2048");
  tft.setTextColor(C_TEXT);
  tft.setCursor(88, 3);
  tft.print(tgScore);
  tft.setTextColor(C_MUTED);
  tft.setCursor(124, 3);
  tft.print("HI ");
  tft.print(tgBest > 9999 ? 9999 : tgBest);

  for (uint8_t y = 0; y < TG_BOARD; y++) {
    for (uint8_t x = 0; x < TG_BOARD; x++) {
      uint8_t exp = (uint8_t)tgBoard[y * TG_BOARD + x];
      if (exp > 11) exp = 11;
      int px = TG_X + (int)x * TG_CELL;
      int py = TG_Y + (int)y * TG_CELL;
      tft.fillRect(px + 1, py + 1, TG_CELL - 2, TG_CELL - 2, TG_COLORS[exp]);
      if (exp == 0) continue;

      uint32_t value = (uint32_t)1 << exp;
      char label[6];
      snprintf(label, sizeof(label), "%lu", (unsigned long)value);
      tft.setTextColor(exp >= 6 ? C_BG : C_TEXT);
      uint8_t len = (uint8_t)strlen(label);
      int cx = px + (TG_CELL - (int)len * 6) / 2;
      int cy = py + (TG_CELL - 7) / 2;
      tft.setCursor(cx, cy);
      tft.print(label);
    }
  }

  if (tgGameOver) {
    tft.fillRoundRect(18, 50, 124, 32, 4, C_PANEL2);
    tft.drawRoundRect(18, 50, 124, 32, 4, C_RED);
    tft.setTextColor(C_RED);
    tft.setCursor(48, 55);
    tft.print("GAME OVER");
    tft.setTextColor(C_TEXT);
    tft.setCursor(30, 68);
    tft.print("S1: RETRY  S2: MENU");
  } else if (tgWon) {
    tft.fillRoundRect(24, 50, 112, 22, 4, C_PANEL2);
    tft.drawRoundRect(24, 50, 112, 22, 4, C_GREEN);
    tft.setTextColor(C_GREEN);
    tft.setCursor(36, 58);
    tft.print("2048 REACHED!");
  }

  tft.fillRect(0, 118, 160, 10, C_HEADER);
  tft.setTextColor(C_MUTED);
  tft.setCursor(3, 120);
  tft.print("JOY:SLIDE S2:EXIT");
  retroRunDirty = false;
}

// ===========================================================================
// BUILT-IN GAME 3: BREAKER
// ===========================================================================
constexpr int BR_BRICK_W = 20;
constexpr int BR_BRICK_H = 7;
constexpr int BR_Y = 18;
constexpr int BR_PADDLE_W = 36;
constexpr int BR_PADDLE_H = 5;
constexpr int BR_PADDLE_Y = 118;
constexpr int BR_BALL = 3;
constexpr int BR_FIELD_BOTTOM = 116;

void brSaveBest() {
  if (brScore > brBest) {
    brBest = brScore;
    brBestBoot = brScore;
    if (prefsReady) prefs.putUInt("bestbrk", brBest);
  }
}

void brResetBall() {
  brPaddleX = (160 - BR_PADDLE_W) / 2;
  brPrevPaddleX = brPaddleX;
  brBallX = 80;
  brBallY = 96;
  brPrevBallX = brBallX;
  brPrevBallY = brBallY;
  brBallDX = (random(0, 2) == 0) ? 3 : -3;
  brBallDY = -3;
  brLaunched = false;
}

void startBreakerGame() {
  for (uint8_t i = 0; i < BR_COLS * BR_ROWS; i++) {
    brBricks[i] = 3;   // three hits per brick
  }
  brScore = 0;
  brBest = brBestBoot;
  brGameOver = false;
  brCleared = false;
  brResetBall();
  brLastMove = millis();
  retroRunDirty = true;
}

// Erases the previous frame from the brick area with small rectangles only:
// a full fillRect per frame would flicker badly on the ST7735.
void brErasePrevFrame() {
  tft.fillRect(brPrevBallX - 1, brPrevBallY - 1, BR_BALL + 2, BR_BALL + 2, C_GAME_BG);
  tft.fillRect(brPrevPaddleX, BR_PADDLE_Y, BR_PADDLE_W, BR_PADDLE_H, C_GAME_BG);
}

void brDrawBricks() {
  const uint16_t colours[4] = {C_GAME_BG, 0x7BCF, C_ACCENT2, C_GREEN};
  for (uint8_t y = 0; y < BR_ROWS; y++) {
    for (uint8_t x = 0; x < BR_COLS; x++) {
      uint8_t hits = brBricks[y * BR_COLS + x];
      uint16_t colour = colours[hits & 0x03];
      tft.fillRect(x * BR_BRICK_W + 1, BR_Y + y * BR_BRICK_H + 1,
                   BR_BRICK_W - 2, BR_BRICK_H - 2, colour);
    }
  }
}

void brHitBrickAt(int px, int py) {
  int col = (px - 1) / BR_BRICK_W;
  int row = (py - BR_Y) / BR_BRICK_H;
  if (col < 0 || col >= BR_COLS || row < 0 || row >= BR_ROWS) return;
  uint8_t idx = (uint8_t)(row * BR_COLS + col);
  if (brBricks[idx] == 0) return;

  brBricks[idx]--;
  brScore += 10;
  startBeep((uint16_t)(1600 + brScore), 12);

  uint16_t colour = (brBricks[idx] == 0) ? C_GAME_BG
                    : (brBricks[idx] == 1) ? 0x7BCF
                    : (brBricks[idx] == 2) ? 0xFB80
                                           : C_GREEN;
  tft.fillRect(col * BR_BRICK_W + 1, BR_Y + row * BR_BRICK_H + 1,
               BR_BRICK_W - 2, BR_BRICK_H - 2, colour);

  for (uint8_t i = 0; i < BR_COLS * BR_ROWS; i++) {
    if (brBricks[i] != 0) return;
  }
  brCleared = true;
  brSaveBest();
  startBeep(2600, 200);
}

void updateBreakerGame() {
  if (brGameOver || brCleared) {
    brLastMove = millis();
    return;
  }

  uint32_t interval = ecoMode ? 32 : 20;
  if (millis() - brLastMove < interval) return;
  brLastMove = millis();

  // The paddle follows the stick directly and falls back to the buttons.
  if (joystick.percentX() > 25) {
    brPaddleX += ecoMode ? 5 : 7;
  } else if (joystick.percentX() < -25) {
    brPaddleX -= ecoMode ? 5 : 7;
  }
  if (btnSelect.stableState == LOW) brPaddleX -= 6;
  if (btnBack.stableState == LOW) brPaddleX += 6;
  if (brPaddleX < 0) brPaddleX = 0;
  if (brPaddleX > 160 - BR_PADDLE_W) brPaddleX = 160 - BR_PADDLE_W;

  brErasePrevFrame();

  if (!brLaunched) {
    brBallX = brPaddleX + BR_PADDLE_W / 2 - BR_BALL / 2;
    brBallY = BR_PADDLE_Y - BR_BALL - 1;
  } else {
    brBallX += brBallDX;
    brBallY += brBallDY;

    if (brBallX <= 0) {
      brBallX = 0;
      brBallDX = -brBallDX;
      startBeep(1200, 10);
    }
    if (brBallX + BR_BALL >= 160) {
      brBallX = 160 - BR_BALL;
      brBallDX = -brBallDX;
      startBeep(1200, 10);
    }
    if (brBallY <= BR_Y - 2) {
      brBallY = BR_Y - 2;
      brBallDY = -brBallDY;
      startBeep(1400, 10);
    }

    brHitBrickAt(brBallX + BR_BALL / 2, brBallY);
    brHitBrickAt(brBallX + BR_BALL / 2, brBallY + BR_BALL);

    if (brBallY + BR_BALL >= BR_PADDLE_Y && brBallY + BR_BALL <= BR_PADDLE_Y + BR_PADDLE_H) {
      if (brBallX + BR_BALL >= brPaddleX && brBallX <= brPaddleX + BR_PADDLE_W) {
        brBallY = BR_PADDLE_Y - BR_BALL;
        brBallDY = -abs(brBallDY);
        int offset = (brBallX + BR_BALL / 2) - (brPaddleX + BR_PADDLE_W / 2);
        brBallDX = offset / 6;
        // A dead-centre hit must still move sideways, otherwise the ball
        // bounces vertically forever.
        if (brBallDX == 0) brBallDX = (offset < 0) ? -1 : 1;
        if (brBallDX > 4) brBallDX = 4;
        if (brBallDX < -4) brBallDX = -4;
        startBeep(1800, 14);
      }
    }

    if (brBallY > BR_FIELD_BOTTOM) {
      brGameOver = true;
      brSaveBest();
      hapticPulse(140);
      startBeep(300, 260);
    }
  }

  if (retroRunDirty) {
    drawBreakerScreen();
    return;
  }

  // Draw the moving objects only.
  tft.fillRect(brPaddleX, BR_PADDLE_Y, BR_PADDLE_W, BR_PADDLE_H, C_ACCENT);
  tft.fillRect(brBallX, brBallY, BR_BALL, BR_BALL, C_YELLOW);

  brPrevBallX = brBallX;
  brPrevBallY = brBallY;
  brPrevPaddleX = brPaddleX;

  if (brGameOver || brCleared) {
    drawBreakerScreen();
  }
}

void drawBreakerScreen() {
  releaseSpiBus();
  tft.fillRect(0, 0, 160, 128, C_GAME_BG);
  tft.fillRect(0, 0, 160, 13, C_HEADER);
  tft.drawFastHLine(0, 13, 160, C_GREEN);
  tft.setTextSize(1);
  tft.setTextColor(C_GREEN);
  tft.setCursor(3, 3);
  tft.print("BREAKER");
  tft.setTextColor(C_TEXT);
  tft.setCursor(96, 3);
  tft.print(brScore);
  tft.setTextColor(C_MUTED);
  tft.setCursor(134, 3);
  tft.print("HI ");
  tft.print(brBest > 999 ? 999 : brBest);

  brDrawBricks();
  tft.fillRect(brPaddleX, BR_PADDLE_Y, BR_PADDLE_W, BR_PADDLE_H, C_ACCENT);
  tft.fillRect(brBallX, brBallY, BR_BALL, BR_BALL, C_YELLOW);

  if (brGameOver || brCleared) {
    tft.fillRoundRect(18, 46, 124, 34, 4, C_PANEL2);
    tft.drawRoundRect(18, 46, 124, 34, 4, brCleared ? C_GREEN : C_RED);
    tft.setTextColor(brCleared ? C_GREEN : C_RED);
    tft.setCursor(brCleared ? 50 : 46, 52);
    tft.print(brCleared ? "CLEARED!" : "GAME OVER");
    tft.setTextColor(C_TEXT);
    tft.setCursor(34, 66);
    tft.print("S1: RETRY  S2: MENU");
  } else if (!brLaunched) {
    tft.setTextColor(C_YELLOW);
    tft.setCursor(28, 100);
    tft.print("S1 TO LAUNCH");
  }

  tft.fillRect(0, 118, 160, 10, C_HEADER);
  tft.setTextColor(C_MUTED);
  tft.setCursor(3, 120);
  tft.print("JOY:MOVE S1:LAUNCH S2:EXIT");

  brPrevBallX = brBallX;
  brPrevBallY = brBallY;
  brPrevPaddleX = brPaddleX;
  retroRunDirty = false;
}

// ===========================================================================
// GAME BOY / GAME BOY COLOR EMULATOR (Peanut-GB)
// ===========================================================================
constexpr uint16_t GB_ROM_BANK_SIZE = 16384;
constexpr uint16_t GB_LCD_WIDTH     = 160;
constexpr uint16_t GB_LCD_HEIGHT    = 144;
constexpr uint16_t GB_VIEW_HEIGHT   = 128;
// Hold START (joystick click) this long to leave the game. Holding B is a
// normal game action (run, charge, etc.) and must never quit the emulator.
constexpr uint32_t GB_EXIT_HOLD_MS  = 1500;
constexpr uint32_t GB_FRAME_US      = 16743;   // 59.7 frames per second

// Classic DMG green palette, light to dark, RGB565 (DMG games only).
const uint16_t GB_PALETTE[4] = {0x9DE1, 0x8D61, 0x3306, 0x09C1};

struct gb_s* gbCtx = nullptr;
File gbRomFile;
uint8_t* gbRomCache = nullptr;
uint32_t gbRomCacheKey[2] = {0xFFFFFFFF, 0xFFFFFFFF};
uint8_t* gbCartRam = nullptr;
uint32_t gbCartRamSize = 0;
uint16_t* gbFrame = nullptr;
char gbRomPath[ROM_PATH_MAX] = {0};
char gbSavePath[ROM_PATH_MAX + 8] = {0};
char gbRtcPath[ROM_PATH_MAX + 8] = {0};   // MBC3 clock file next to the ROM
char gbTitle[24] = {0};
bool gbRunning = false;
bool gbCgbWanted = false;   // header asked for GBC mode (flag 0x80/0xC0)
uint32_t gbExitHeldSince = 0;
uint32_t gbFrameCounter = 0;
uint32_t gbFpsStart = 0;
uint16_t gbFps = 0;
uint32_t gbNextFrameUs = 0;

void showNotice(const char* title, const char* text) {
  strncpy(popupTitle, title, sizeof(popupTitle) - 1);
  popupTitle[sizeof(popupTitle) - 1] = '\0';
  strncpy(popupText, text, MSG_MAX_LEN);
  popupText[MSG_MAX_LEN] = '\0';
  popupActive = true;
  popupDirty = true;
  popupUntil = millis() + 5000;
}

// The ROM stays on the SD card. Two 16 KB banks are cached in internal RAM:
// slot 0 permanently holds bank 0 (reset vectors, interrupt handlers) and
// slot 1 holds whichever bank the cartridge has selected. A Game Boy only
// ever sees those two windows at once, so a bank switch costs one SD read.
int gbLoadRomBank(uint32_t key) {
  if (!gbRomFile || !gbRomCache) return -1;
  uint8_t slot = (key == 0) ? 0 : 1;
  uint8_t* dst = gbRomCache + (uint32_t)slot * GB_ROM_BANK_SIZE;
  releaseSpiBus();
  if (!gbRomFile.seek(key)) {
    gbRomCacheKey[slot] = 0xFFFFFFFF;
    return -1;
  }
  size_t got = gbRomFile.read(dst, GB_ROM_BANK_SIZE);
  if (got < GB_ROM_BANK_SIZE) {
    memset(dst + got, 0xFF, GB_ROM_BANK_SIZE - got);
  }
  gbRomCacheKey[slot] = key;
  return slot;
}

uint8_t gbReadRom(struct gb_s* gb, const uint_fast32_t addr) {
  (void)gb;
  if (!gbRomCache) return 0xFF;

  uint32_t a = (uint32_t)addr;
  uint32_t key = a & ~((uint32_t)GB_ROM_BANK_SIZE - 1);
  uint16_t off = (uint16_t)(a & ((uint32_t)GB_ROM_BANK_SIZE - 1));

  if (gbRomCacheKey[0] == key) return gbRomCache[off];
  if (gbRomCacheKey[1] == key) return gbRomCache[GB_ROM_BANK_SIZE + off];

  int slot = gbLoadRomBank(key);
  if (slot < 0) return 0xFF;
  return gbRomCache[(uint32_t)slot * GB_ROM_BANK_SIZE + off];
}

uint8_t gbReadCartRam(struct gb_s* gb, const uint_fast32_t addr) {
  (void)gb;
  if (!gbCartRam || addr >= gbCartRamSize) return 0xFF;
  return gbCartRam[addr];
}

void gbWriteCartRam(struct gb_s* gb, const uint_fast32_t addr, const uint8_t val) {
  (void)gb;
  if (!gbCartRam || addr >= gbCartRamSize) return;
  gbCartRam[addr] = val;
}

void gbErrorHandler(struct gb_s* gb, const enum gb_error_e err, const uint16_t addr) {
  (void)gb;
  Serial.printf("[GB] error=%d addr=%04X\n", (int)err, (unsigned)addr);
}

void gbLcdLine(struct gb_s* gb, const uint8_t* pixels, const uint_fast8_t line) {
  if (!gbFrame || !pixels) return;

  // The Game Boy screen is 160x144, the ST7735 panel is 160x128. Lines are
  // mapped with a nearest-neighbour vertical scale so no part of the game
  // (including top status bars) is cropped away.
  uint16_t y = (uint16_t)(((uint32_t)line * GB_VIEW_HEIGHT) / GB_LCD_HEIGHT);
  if (y >= GB_VIEW_HEIGHT) y = GB_VIEW_HEIGHT - 1;

  uint16_t* dst = gbFrame + (uint32_t)y * GB_LCD_WIDTH;

  // GBC mode: each pixel already carries its palette entry (0-31 = BG,
  // 32-63 = OBJ). The CGB core converts its 15-bit colours to the TFT's
  // RGB565 inside gb->cgb.fixPalette, so render from that live table.
  if (gb != nullptr && gb->cgb.cgbMode) {
    for (uint16_t x = 0; x < GB_LCD_WIDTH; x++) {
      dst[x] = gb->cgb.fixPalette[pixels[x] & 0x3F];
    }
    return;
  }

  // DMG mode: classic 4-shade green palette, exactly as before.
  for (uint16_t x = 0; x < GB_LCD_WIDTH; x++) {
    dst[x] = GB_PALETTE[pixels[x] & 0x03];
  }
}

void gbMakeSavePath(const char* romPath, char* out, size_t outSize) {
  strncpy(out, romPath, outSize - 1);
  out[outSize - 1] = '\0';

  char* dot = strrchr(out, '.');
  char* slash = strrchr(out, '/');
  if (dot != nullptr && (slash == nullptr || dot > slash)) *dot = '\0';

  size_t used = strlen(out);
  if (used + 5 <= outSize) {
    strncat(out, ".sav", outSize - used - 1);
  }
}

void gbMakeRtcPath(const char* romPath, char* out, size_t outSize) {
  strncpy(out, romPath, outSize - 1);
  out[outSize - 1] = '\0';

  char* dot = strrchr(out, '.');
  char* slash = strrchr(out, '/');
  if (dot != nullptr && (slash == nullptr || dot > slash)) *dot = '\0';

  size_t used = strlen(out);
  if (used + 5 <= outSize) {
    strncat(out, ".rtc", outSize - used - 1);
  }
}

// MBC3 real-time clock: 5 bytes persisted next to the ROM so Pokemon
// Gold/Silver/Crystal keep their clock across power cycles.
void gbSaveRtc() {
  if (!gbRunning || gbCtx == nullptr || gbRtcPath[0] == '\0') return;
  releaseSpiBus();
  File rtc = SD.open(gbRtcPath, FILE_WRITE);
  if (rtc) {
    rtc.write(gbCtx->cart_rtc, sizeof(gbCtx->cart_rtc));
    rtc.close();
  }
  releaseSpiBus();
}

void gbLoadRtc() {
  if (gbCtx == nullptr || gbRtcPath[0] == '\0') return;
  releaseSpiBus();
  File rtc = SD.open(gbRtcPath, FILE_READ);
  if (rtc) {
    size_t got = rtc.read(gbCtx->cart_rtc, sizeof(gbCtx->cart_rtc));
    rtc.close();
    if (got == sizeof(gbCtx->cart_rtc)) {
      Serial.println("[GB] RTC loaded");
    }
  }
  releaseSpiBus();
}

void stopGameBoy(bool save) {
  if (gbRunning) {
    // Cheap enough to do every second: the MBC3 clock file is 5 bytes and
    // the SD write is skipped entirely unless a game is loaded.
    gbSaveRtc();
  }
  if (save && gbRunning && gbCartRam && gbCartRamSize > 0 && gbSavePath[0]) {
    releaseSpiBus();
    File sav = SD.open(gbSavePath, FILE_WRITE);
    if (sav) {
      size_t written = sav.write(gbCartRam, gbCartRamSize);
      sav.close();
      if (written == gbCartRamSize) {
        Serial.printf("[GB] save written: %s (%u bytes)\n", gbSavePath,
                      (unsigned)gbCartRamSize);
      } else {
        Serial.printf("[GB] save short write: %u/%u bytes\n",
                      (unsigned)written, (unsigned)gbCartRamSize);
      }
    } else {
      Serial.println("[GB] save write failed");
    }
  }

  if (gbRomFile) gbRomFile.close();
  free(gbCtx);
  gbCtx = nullptr;
  free(gbRomCache);
  gbRomCache = nullptr;
  free(gbFrame);
  gbFrame = nullptr;
  free(gbCartRam);
  gbCartRam = nullptr;
  gbCartRamSize = 0;
  gbRomCacheKey[0] = gbRomCacheKey[1] = 0xFFFFFFFF;
  gbRunning = false;
  gbAudioToneHz = 0;
  gbAudioToneUntil = 0;
  buzzerOff();
  setCpuFrequencyMhz(ecoMode ? 80 : 240);
}

bool startGameBoy(const char* path, const char* title) {
  if (gbRunning) stopGameBoy(true);
  memset(gbAudioRegisters, 0, sizeof(gbAudioRegisters));
  gbAudioToneHz = 0;
  gbAudioToneUntil = 0;

  strncpy(gbRomPath, path, sizeof(gbRomPath) - 1);
  gbRomPath[sizeof(gbRomPath) - 1] = '\0';
  strncpy(gbTitle, title, sizeof(gbTitle) - 1);
  gbTitle[sizeof(gbTitle) - 1] = '\0';
  gbMakeSavePath(gbRomPath, gbSavePath, sizeof(gbSavePath));
  gbMakeRtcPath(gbRomPath, gbRtcPath, sizeof(gbRtcPath));

  releaseSpiBus();
  gbRomFile = SD.open(gbRomPath, FILE_READ);
  if (!gbRomFile) {
    Serial.printf("[GB] open failed: '%s' exists=%d\n", gbRomPath,
                  (int)SD.exists(gbRomPath));
    showNotice("ROM LIBRARY", "ROM dosyasi acilamadi.");
    return false;
  }
  Serial.printf("[GB] opened: '%s'\n", gbRomPath);

  gbRomCache = (uint8_t*)malloc((size_t)2 * GB_ROM_BANK_SIZE);
  gbFrame = (uint16_t*)malloc((size_t)GB_LCD_WIDTH * GB_VIEW_HEIGHT * sizeof(uint16_t));
  gbCtx = (struct gb_s*)calloc(1, sizeof(struct gb_s));
  if (!gbRomCache || !gbFrame || !gbCtx) {
    stopGameBoy(false);
    showNotice("ROM LIBRARY", "Bellek yetersiz.");
    return false;
  }

  gbRomCacheKey[0] = gbRomCacheKey[1] = 0xFFFFFFFF;

  // Validate the two header bytes Peanut-GB uses as table indexes before
  // handing the ROM to it. Corrupt headers must not index past those tables.
  const uint8_t romSizeCode = gbReadRom(nullptr, 0x0148);
  const uint8_t ramSizeCode = gbReadRom(nullptr, 0x0149);
  const uint8_t cgbFlag = gbReadRom(nullptr, 0x0143);

  if (romSizeCode > 8 || ramSizeCode > 5) {
    stopGameBoy(false);
    showNotice("ROM LIBRARY", "ROM basligi gecersiz.");
    return false;
  }

  // Any cartridge whose CGB flag has bit 7 set (0x80 = CGB-enhanced,
  // 0xC0 = CGB-only) boots in Game Boy Color mode on the new core.
  // No title is rejected for its CGB flag any more.
  gbCgbWanted = ((cgbFlag & 0x80) != 0);

  enum gb_init_error_e initErr = gb_init(gbCtx, gbReadRom, gbReadCartRam,
                                          gbWriteCartRam, gbErrorHandler, nullptr);
  if (initErr != GB_INIT_NO_ERROR) {
    stopGameBoy(false);
    if (initErr == GB_INIT_INVALID_CHECKSUM) {
      showNotice("ROM LIBRARY", "ROM checksum hatasi.");
    } else {
      showNotice("ROM LIBRARY", "ROM desteklenmiyor.");
    }
    return false;
  }

  // Peanut-GB clears cart_ram when the header reports zero RAM banks, which
  // is the normal header value for MBC2 even though MBC2 always has 512
  // half-bytes of built-in RAM. Restore it so MBC2 saves work.
  if (gbCtx->mbc == 2) {
    gbCtx->cart_ram = 1;
    gbCtx->num_ram_banks = 1;
  }

  size_t ramSize = 0;
  // The pico flavour only ships gb_get_save_size() (no _s variant).
  ramSize = (size_t)gb_get_save_size(gbCtx);
  if (ramSize > 131072) ramSize = 0;
  if (ramSize > 0) {
    gbCartRam = (uint8_t*)calloc(1, ramSize);
    if (!gbCartRam) {
      stopGameBoy(false);
      showNotice("ROM LIBRARY", "Kayit RAM'i icin bellek yetersiz.");
      return false;
    }
    gbCartRamSize = (uint32_t)ramSize;
  }

  if (gbCartRam && gbCartRamSize > 0) {
    releaseSpiBus();
    File sav = SD.open(gbSavePath, FILE_READ);
    if (sav) {
      size_t got = sav.read(gbCartRam, gbCartRamSize);
      sav.close();
      Serial.printf("[GB] save loaded: %u/%u bytes\n", (unsigned)got,
                    (unsigned)gbCartRamSize);
    }
  }

  // MBC3 cartridges with a clock: restore the saved time, if any.
  gbLoadRtc();

  gb_init_lcd(gbCtx, gbLcdLine);
  gbCtx->direct.joypad = 0xFF;

  // Emulation needs the full 240 MHz even when eco mode is enabled.
  if (getCpuFrequencyMhz() < 240) {
    setCpuFrequencyMhz(240);
  }

  gbRunning = true;
  gbExitHeldSince = 0;
  gbFrameCounter = 0;
  gbFps = 0;
  gbFpsStart = millis();
  gbNextFrameUs = micros();

  currentScreen = SCREEN_EMULATOR;
  forceRedraw = false;
  popupActive = false;
  btnSelect.takePress();
  btnBack.takePress();
  btnJoy.takePress();
  joystick.clearEdges();

  Serial.printf("[GB] start: %s (title='%s')\n", gbRomPath, gbTitle);
  Serial.printf("[GB] mode: %s\n", gbCgbWanted ? "CGB colour" : "DMG green");
  startBeep(2200, 40);
  return true;
}

// Joypad buttons (the pico-peanutGB flavour of the core dropped these
// defines; kept here so gbReadJoypad() compiles unchanged).
#define JOYPAD_A            0x01
#define JOYPAD_B            0x02
#define JOYPAD_SELECT       0x04
#define JOYPAD_START        0x08
#define JOYPAD_RIGHT        0x10
#define JOYPAD_LEFT         0x20
#define JOYPAD_UP           0x40
#define JOYPAD_DOWN         0x80

uint8_t gbReadJoypad() {
  uint8_t pad = 0xFF;

  if (joystick.upHeld)    pad &= ~JOYPAD_UP;
  if (joystick.downHeld)  pad &= ~JOYPAD_DOWN;
  if (joystick.leftHeld)  pad &= ~JOYPAD_LEFT;
  if (joystick.rightHeld) pad &= ~JOYPAD_RIGHT;

  bool s1 = (btnSelect.stableState == LOW);
  bool s2 = (btnBack.stableState == LOW);

  if (s1) pad &= ~JOYPAD_A;
  if (s2) pad &= ~JOYPAD_B;
  if (btnJoy.stableState == LOW) pad &= ~JOYPAD_START;
  if (s1 && s2) pad &= ~JOYPAD_SELECT;

  return pad;
}

void drawGameBoyFrame() {
  releaseSpiBus();
  tft.startWrite();
  tft.setAddrWindow(0, 0, GB_LCD_WIDTH, GB_VIEW_HEIGHT);
  tft.writePixels(gbFrame, (uint32_t)GB_LCD_WIDTH * GB_VIEW_HEIGHT);
  tft.endWrite();
}

void runGameBoyFrame() {
  if (!gbRunning || !gbCtx || !gbFrame) return;

  // The CGB core ticks the MBC3 clock on its own; persist it once a second
  // so Pokemon Gold/Silver/Crystal keep time without stalling the frame.
  static uint32_t gbRtcLastSave = 0;
  if (millis() - gbRtcLastSave >= 1000) {
    gbRtcLastSave = millis();
    gbSaveRtc();
  }

  // Hold START (joystick click) for 1.5 seconds to leave the game. B is a
  // gameplay button (run/charge), so it must not be the exit gesture. The
  // save file is written to the SD card before returning to the library.
  if (btnJoy.stableState == LOW) {
    if (gbExitHeldSince == 0) {
      gbExitHeldSince = millis();
    } else if (millis() - gbExitHeldSince >= GB_EXIT_HOLD_MS) {
      stopGameBoy(true);
      // Return to wherever the game was launched from (Retro-Go grid or
      // the legacy ROM Library), and redraw that screen.
      currentScreen = gbReturnScreen;
      if (gbReturnScreen == SCREEN_RETRO_RUN) {
        retroLibActive = true;
        retroShowCardInfo = false;
        retroRunDirty = true;
      } else {
        scanRoms();
        forceRedraw = true;
      }
      btnSelect.takePress();
      btnBack.takePress();
      btnJoy.takePress();
      startBeep(1000, 60);
      return;
    }
  } else {
    gbExitHeldSince = 0;
  }

  gbCtx->direct.joypad = gbReadJoypad();
  gb_run_frame(gbCtx);
  updateGameBoyBuzzer();
  drawGameBoyFrame();

  gbFrameCounter++;
  if (millis() - gbFpsStart >= 1000) {
    gbFps = (uint16_t)gbFrameCounter;
    gbFrameCounter = 0;
    gbFpsStart = millis();
  }

  // Pace the emulator to the real Game Boy refresh rate.
  gbNextFrameUs += GB_FRAME_US;
  int32_t waitUs = (int32_t)(gbNextFrameUs - micros());
  if (waitUs > 0) {
    delayMicroseconds((uint32_t)waitUs);
  } else if (waitUs < -100000) {
    gbNextFrameUs = micros();
  }
}

void drawEmulatorScreen() {
  releaseSpiBus();
  tft.fillScreen(C_BG);
  drawHeader(gbCgbWanted ? "GAME BOY COLOR" : "GAME BOY", gbCgbWanted ? C_YELLOW : C_GREEN);
  tft.setTextSize(1);
  tft.setTextColor(C_TEXT);
  tft.setCursor(6, 40);
  tft.print(gbTitle[0] ? gbTitle : "Running...");
  drawFooter("HOLD START: EXIT");
}

void drawPopup() {
  releaseSpiBus();
  tft.fillRoundRect(5, 30, 150, 72, 5, C_PANEL2);
  tft.drawRoundRect(5, 30, 150, 72, 5, C_ACCENT2);
  tft.fillRect(6, 31, 148, 13, C_ACCENT2);

  tft.setTextSize(1);
  tft.setTextColor(C_BG);
  tft.setCursor(10, 34);
  tft.print(popupTitle);

  char lines[3][23];
  sanitizeAscii(popupText, asciiScratch, sizeof(asciiScratch));
  int count = wrapText(asciiScratch, 22, &lines[0][0], 23, 3);

  tft.setTextColor(C_TEXT);
  for (int i = 0; i < count; i++) {
    tft.setCursor(10, 49 + i * 10);
    tft.print(lines[i]);
  }

  tft.setTextColor(C_MUTED);
  tft.setCursor(10, 88);
  tft.print("S1: CLOSE");

  popupDirty = false;
}

void drawCurrentScreen() {
  releaseSpiBus();
  switch (currentScreen) {
    case SCREEN_MENU:
      drawMenuScreen();
      break;
    case SCREEN_GAME:
      drawSnakeScreen();
      break;
    case SCREEN_MESSAGES:
      drawMessagesScreen();
      break;
    case SCREEN_KEYBOARD:
      drawKeyboardScreen();
      break;
    case SCREEN_MESSAGE_DETAIL:
      drawMessageDetailScreen();
      break;
    case SCREEN_LIGHT:
      drawLightScreen();
      break;
    case SCREEN_AI:
      drawAiScreen();
      break;
    case SCREEN_SETTINGS:
      drawSettingsScreen();
      break;
    case SCREEN_JOY_CAL:
      drawJoyCalScreen();
      break;
    case SCREEN_ROM_LIBRARY:
      drawRomLibraryScreen();
      break;
    case SCREEN_EMULATOR:
      drawEmulatorScreen();
      break;
    case SCREEN_GAMES_MENU:
      drawGamesMenuScreen();
      break;
    case SCREEN_RETRO_GAMES:
      drawRetroMenuScreen();
      break;
    case SCREEN_RETRO_RUN:
      drawRetroRunScreen();
      break;
    case SCREEN_STOCK_GAMES:
      drawStockGamesScreen();
      break;
    case SCREEN_STOCK_ARCADE:
      drawStockArcadeScreen();
      break;
    case SCREEN_STOCK_DOOM:
      drawDoomScreen();
      break;
    case SCREEN_STOCK_MAZE:
      drawMazeScreen();
      break;
    case SCREEN_BOOKS:
      drawBooksScreen();
      break;
    case SCREEN_EBOOK_READER:
      drawEbookReaderScreen();
      break;
  }
}

// ===========================================================================
// SNAKE GAME
// ===========================================================================
bool snakeContains(int x, int y, int count) {
  for (int i = 0; i < count; i++) {
    if (snakeX[i] == x && snakeY[i] == y) return true;
  }
  return false;
}

void saveSnakeHighScore() {
  if (snakeScore > snakeHighScore) {
    snakeHighScore = snakeScore;
    if (prefsReady) prefs.putUShort("hiscore", snakeHighScore);
  }
}

void placeFood() {
  if (snakeLen >= SNAKE_MAX) {
    saveSnakeHighScore();
    snakeGameOver = true;
    return;
  }
  for (int attempt = 0; attempt < 800; attempt++) {
    int fx = random(0, SNAKE_COLS);
    int fy = random(0, SNAKE_ROWS);
    if (!snakeContains(fx, fy, snakeLen)) {
      foodX = fx;
      foodY = fy;
      return;
    }
  }
  for (int y = 0; y < SNAKE_ROWS; y++) {
    for (int x = 0; x < SNAKE_COLS; x++) {
      if (!snakeContains(x, y, snakeLen)) {
        foodX = x;
        foodY = y;
        return;
      }
    }
  }
  saveSnakeHighScore();
  snakeGameOver = true;
}

void startSnakeGame() {
  snakeLen = 4;
  int headX = SNAKE_COLS / 2;
  int headY = SNAKE_ROWS / 2;
  for (int i = 0; i < snakeLen; i++) {
    snakeX[i] = headX - i;
    snakeY[i] = headY;
  }
  snakeDirX = 1;
  snakeDirY = 0;
  snakeNextDirX = 1;
  snakeNextDirY = 0;
  snakeScore = 0;
  snakeGameOver = false;
  snakePaused = false;
  snakeLastMove = millis();
  placeFood();
  forceRedraw = true;
}

void drawSnakeScreen() {
  releaseSpiBus();
  tft.fillScreen(C_BG);
  tft.fillRect(0, 0, 160, 14, C_HEADER);
  tft.drawFastHLine(0, 13, 160, C_GREEN);

  tft.setTextSize(1);
  tft.setTextColor(C_GREEN);
  tft.setCursor(4, 3);
  tft.print("SNAKE");
  tft.setTextColor(C_TEXT);
  tft.setCursor(78, 3);
  tft.print("S:");
  tft.print(snakeScore);
  tft.print(" HI:");
  tft.print(snakeHighScore);

  tft.fillRect(0, SNAKE_PLAY_Y, 160, SNAKE_ROWS * SNAKE_CELL, C_GAME_BG);
  tft.drawRect(0, SNAKE_PLAY_Y, 160, SNAKE_ROWS * SNAKE_CELL, 0x0320);

  for (int i = snakeLen - 1; i >= 0; i--) {
    int px = snakeX[i] * SNAKE_CELL + 1;
    int py = SNAKE_PLAY_Y + snakeY[i] * SNAKE_CELL + 1;
    uint16_t colour = (i == 0) ? C_GREEN : 0x03E0;
    tft.fillRect(px, py, SNAKE_CELL - 2, SNAKE_CELL - 2, colour);
  }

  int fx = foodX * SNAKE_CELL + 1;
  int fy = SNAKE_PLAY_Y + foodY * SNAKE_CELL + 1;
  tft.fillRect(fx, fy, SNAKE_CELL - 2, SNAKE_CELL - 2, C_RED);

  if (snakeGameOver || snakePaused) {
    tft.fillRoundRect(18, 42, 124, 48, 4, C_PANEL2);
    tft.drawRoundRect(18, 42, 124, 48, 4, C_ACCENT2);
    tft.setTextColor(snakeGameOver ? C_RED : C_YELLOW);
    tft.setCursor(46, 48);
    tft.print(snakeGameOver ? "GAME OVER" : "PAUSED");
    tft.setTextColor(C_TEXT);
    tft.setCursor(52, 62);
    tft.print("SCORE ");
    tft.print(snakeScore);
    tft.setTextColor(C_MUTED);
    tft.setCursor(30, 76);
    tft.print(snakeGameOver ? "S1:RETRY  S2:MENU" : "S1:RESUME S2:MENU");
  }

  tft.fillRect(0, 118, 160, 10, C_HEADER);
  tft.setTextColor(C_MUTED);
  tft.setCursor(3, 120);
  tft.print("JOY:MOVE S1:PAUSE S2:EXIT");
}

void updateSnakeGame() {
  if (snakeGameOver || snakePaused) return;

  uint32_t interval = ecoMode ? 260 : 155;
  if ((millis() - snakeLastMove) < interval) return;
  snakeLastMove = millis();

  snakeDirX = snakeNextDirX;
  snakeDirY = snakeNextDirY;

  int newX = snakeX[0] + snakeDirX;
  int newY = snakeY[0] + snakeDirY;

  if (newX < 0 || newX >= SNAKE_COLS || newY < 0 || newY >= SNAKE_ROWS) {
    snakeGameOver = true;
    saveSnakeHighScore();
    hapticPulse(180);
    startBeep(300, 260);
    forceRedraw = true;
    return;
  }

  bool grow = (newX == foodX && newY == foodY);
  int checkLen = grow ? snakeLen : (snakeLen - 1);
  if (snakeContains(newX, newY, checkLen)) {
    snakeGameOver = true;
    saveSnakeHighScore();
    hapticPulse(180);
    startBeep(300, 260);
    forceRedraw = true;
    return;
  }

  if (grow) {
    for (int i = snakeLen; i > 0; i--) {
      snakeX[i] = snakeX[i - 1];
      snakeY[i] = snakeY[i - 1];
    }
    snakeLen++;
    snakeScore++;
    startBeep(2600, 35);
    hapticPulse(35);
    placeFood();
  } else {
    for (int i = snakeLen - 1; i > 0; i--) {
      snakeX[i] = snakeX[i - 1];
      snakeY[i] = snakeY[i - 1];
    }
  }

  snakeX[0] = newX;
  snakeY[0] = newY;
  drawSnakeScreen();
}

// ===========================================================================
// INPUT HANDLING
// ===========================================================================
bool consumeSelect() {
  bool a = btnSelect.takePress();
  bool b = btnJoy.takePress();
  return a || b;
}

bool consumeBack() {
  return btnBack.takePress();
}

void enterMenuItem(uint8_t index) {
  switch (index) {
    case 0:
      gamesMenuRow = 0;
      currentScreen = SCREEN_GAMES_MENU;
      break;
    // v3.0.0: Retro-Go is reachable from RETRO GAMES > RETRO GO.
    case 1:
      messageIndex = 0;
      currentScreen = SCREEN_MESSAGES;
      break;
    case 2:
      lightRow = 0;
      currentScreen = SCREEN_LIGHT;
      break;
    case 3:
      aiScroll = 0;
      aiLinesDirty = true;
      currentScreen = SCREEN_AI;
      break;
    case 4:
      currentScreen = SCREEN_SETTINGS;
      lastSettingsRefresh = 0;
      break;
    case 5:
      openBooksLibrary();
      break;
    default:
      break;
  }
  forceRedraw = true;
  startBeep(2000, 25);
}

void handleMenuInput() {
  bool moved = false;
  if (joystick.takeUp()) {
    menuIndex = (menuIndex == 0) ? 5 : (menuIndex - 1);
    moved = true;
  }
  if (joystick.takeDown()) {
    menuIndex = (menuIndex == 5) ? 0 : (menuIndex + 1);
    moved = true;
  }
  if (moved) {
    forceRedraw = true;
    startBeep(1800, 18);
  }
  if (consumeSelect()) {
    enterMenuItem(menuIndex);
  }
  if (consumeBack()) {
    startBeep(1200, 25);
  }
}


void handleKeyboardInput() {
  bool moved = false;
  if (joystick.takeLeft()) {
    kbCol = (kbCol == 0) ? 9 : (kbCol - 1);
    moved = true;
  }
  if (joystick.takeRight()) {
    kbCol = (kbCol == 9) ? 0 : (kbCol + 1);
    moved = true;
  }
  if (joystick.takeUp()) {
    kbRow = (kbRow == 0) ? 4 : (kbRow - 1);
    moved = true;
  }
  if (joystick.takeDown()) {
    kbRow = (kbRow == 4) ? 0 : (kbRow + 1);
    moved = true;
  }
  if (moved) {
    forceRedraw = true;
    startBeep(1800, 10);
  }

  // Joystick Click: add character under cursor
  if (btnJoy.takePress()) {
    if (kbRow == 4 && (kbCol == 0 || kbCol == 1)) {
      if (kbBufferLen < sizeof(kbBuffer) - 1) {
        kbBuffer[kbBufferLen++] = ' ';
        kbBuffer[kbBufferLen] = '\0';
      }
    } else if (kbRow == 4 && kbCol == 8) {
      // SIL / Delete
      if (kbBufferLen > 0) {
        kbBuffer[--kbBufferLen] = '\0';
      }
    } else if (kbRow == 4 && kbCol == 9) {
      // OK / Send
      sendKeyboardText();
      return;
    } else {
      const char* key = KB_KEYS[kbRow][kbCol];
      if (key && key[0] != '\0' && kbBufferLen < sizeof(kbBuffer) - 1) {
        kbBuffer[kbBufferLen++] = key[0];
        kbBuffer[kbBufferLen] = '\0';
      }
    }
    forceRedraw = true;
    startBeep(2400, 15);
  }

  // S1 Button: Send
  if (btnSelect.takePress()) {
    sendKeyboardText();
  }

  // S2 Button: Delete last character (Backspace), or exit if empty
  if (btnBack.takePress()) {
    if (kbBufferLen > 0) {
      kbBuffer[--kbBufferLen] = '\0';
      startBeep(1200, 20);
      forceRedraw = true;
    } else {
      currentScreen = (kbTarget == KB_TARGET_MESSAGE) ? SCREEN_MESSAGES : SCREEN_AI;
      forceRedraw = true;
      startBeep(1000, 30);
    }
  }
}

void handleMessagesInput() {
  if (btnJoy.takePress()) {
    openKeyboard(KB_TARGET_MESSAGE);
    return;
  }

  if (msgCount == 0) {
    if (consumeSelect()) {
      openKeyboard(KB_TARGET_MESSAGE);
      return;
    }
    if (consumeBack()) {
      currentScreen = SCREEN_MENU;
      forceRedraw = true;
    }
    return;
  }

  uint8_t visible = (msgCount > MSG_VISIBLE) ? MSG_VISIBLE : msgCount;
  bool moved = false;
  if (joystick.takeUp() && messageIndex > 0) {
    messageIndex--;
    moved = true;
  }
  if (joystick.takeDown() && messageIndex + 1 < visible) {
    messageIndex++;
    moved = true;
  }
  if (moved) {
    forceRedraw = true;
    startBeep(1800, 15);
  }
  if (consumeSelect()) {
    strncpy(detailText, getMessageText(messageIndex), MSG_MAX_LEN);
    detailText[MSG_MAX_LEN] = '\0';
    detailScroll = 0;
    currentScreen = SCREEN_MESSAGE_DETAIL;
    forceRedraw = true;
  }
  if (consumeBack()) {
    currentScreen = SCREEN_MENU;
    forceRedraw = true;
  }
}

void handleMessageDetailInput() {
  bool moved = false;
  if (joystick.takeUp() && detailScroll > 0) {
    detailScroll--;
    moved = true;
  }
  if (joystick.takeDown()) {
    detailScroll++;
    moved = true;
  }
  if (moved) {
    forceRedraw = true;
  }
  if (consumeSelect()) {
    currentScreen = SCREEN_MESSAGES;
    forceRedraw = true;
  }
  if (consumeBack()) {
    currentScreen = SCREEN_MESSAGES;
    forceRedraw = true;
  }
}

void handleLightInput() {
  bool changed = false;
  if (joystick.takeUp()) {
    lightRow = (lightRow == 0) ? 2 : (lightRow - 1);
    changed = true;
  }
  if (joystick.takeDown()) {
    lightRow = (lightRow == 2) ? 0 : (lightRow + 1);
    changed = true;
  }

  if (lightRow == 1) {
    if (joystick.takeLeft()) {
      int value = (int)ledBrightness - 16;
      if (value < 0) value = 0;
      setLedBrightness((uint8_t)value, true);
      changed = true;
    }
    if (joystick.takeRight()) {
      int value = (int)ledBrightness + 16;
      if (value > 255) value = 255;
      setLedBrightness((uint8_t)value, true);
      changed = true;
    }
  }

  if (consumeSelect()) {
    if (lightRow == 0) {
      setLedState(!ledOn, true);
      startBeep(2000, 30);
    } else if (lightRow == 1) {
      int value = (int)ledBrightness + 32;
      if (value > 255) value = 0;
      setLedBrightness((uint8_t)value, true);
      startBeep(2000, 20);
    } else {
      setEcoMode(!ecoMode, true);
      startBeep(ecoMode ? 1400 : 2400, 40);
    }
    changed = true;
  }

  if (changed) {
    forceRedraw = true;
  }
  if (consumeBack()) {
    currentScreen = SCREEN_MENU;
    forceRedraw = true;
  }
}

void handleAiInput() {
  if (btnJoy.takePress() || btnSelect.takePress()) {
    openKeyboard(KB_TARGET_DEV_AI);
    return;
  }
  bool changed = false;
  if (joystick.takeUp() && aiScroll > 0) {
    aiScroll--;
    changed = true;
  }
  if (joystick.takeDown()) {
    aiScroll++;
    changed = true;
  }
  if (consumeSelect()) {
    aiScroll += AI_VISIBLE_LINES;
    changed = true;
  }
  if (changed) {
    forceRedraw = true;
  }
  if (consumeBack()) {
    currentScreen = SCREEN_MENU;
    forceRedraw = true;
  }
}

void handleSettingsInput() {
  bool moved = false;
  if (joystick.takeUp()) {
    settingsRow = (settingsRow == 0) ? (SETTINGS_ROWS - 1) : (settingsRow - 1);
    moved = true;
  }
  if (joystick.takeDown()) {
    settingsRow = (settingsRow + 1) % SETTINGS_ROWS;
    moved = true;
  }
  if (moved) {
    forceRedraw = true;
    startBeep(1800, 15);
  }

  if (consumeSelect()) {
    if (settingsRow == 0) {
      beginJoystickCalibration();
    } else if (settingsRow == 1) {
      resetJoystickCalibration();
    } else if (settingsRow == 2) {
      romLibraryReturnScreen = SCREEN_SETTINGS;
      openRomLibrary();
    }
  }

  if (consumeBack()) {
    currentScreen = SCREEN_MENU;
    forceRedraw = true;
  }
}

void handleJoyCalInput() {
  if (calStep == CAL_INTRO) {
    if (consumeSelect()) {
      startCalStep(CAL_CENTER);
      startBeep(1800, 20);
    } else if (consumeBack()) {
      currentScreen = SCREEN_SETTINGS;
      forceRedraw = true;
    }
    return;
  }

  if (calStep == CAL_DONE) {
    if (consumeSelect() || consumeBack()) {
      currentScreen = SCREEN_SETTINGS;
      forceRedraw = true;
    }
    return;
  }

  if (calStep == CAL_FAIL) {
    if (consumeSelect()) {
      startCalStep(CAL_CENTER);
      startBeep(1800, 20);
    } else if (consumeBack()) {
      currentScreen = SCREEN_SETTINGS;
      forceRedraw = true;
    }
    return;
  }

  bool back = consumeBack();
  // S1 has no function while a step is sampling; consume it so it cannot
  // leak into the next screen as a stale press.
  consumeSelect();
  if (back) {
    currentScreen = SCREEN_SETTINGS;
    forceRedraw = true;
    startBeep(1000, 40);
  }
}

void handleRomLibraryInput() {
  bool moved = false;
  if (joystick.takeUp() && romIndex > 0) {
    romIndex--;
    moved = true;
  }
  if (joystick.takeDown() && romIndex + 1 < romCount) {
    romIndex++;
    moved = true;
  }
  if (moved) {
    forceRedraw = true;
    startBeep(1800, 15);
  }

  if (consumeSelect()) {
    if (romCount == 0) {
      // No files yet: S1 rescans so a freshly copied ROM is picked up.
      scanRoms();
      forceRedraw = true;
      startBeep(2000, 25);
    } else {
      // Launch the exact path that was scanned, wherever it lives.
      char title[24];
      strncpy(title, romEntries[romIndex].name, sizeof(title) - 1);
      title[sizeof(title) - 1] = '\0';
      char* dot = strrchr(title, '.');
      if (dot) *dot = '\0';

      if (!startGameBoy(romEntries[romIndex].path, title)) {
        forceRedraw = true;
      }
      // Never fall through to the BACK handler after launching a game or
      // raising an error popup: S2 may still be held from the previous press.
      return;
    }
  }

  if (consumeBack()) {
    currentScreen = romLibraryReturnScreen;
    forceRedraw = true;
  }
}

void handleBooksInput() {
  if (joystick.takeUp() && bookIndex > 0) {
    bookIndex--;
    forceRedraw = true;
  }
  if (joystick.takeDown() && bookIndex + 1 < bookCount) {
    bookIndex++;
    forceRedraw = true;
  }
  if (consumeSelect()) {
    if (bookCount == 0) {
      scanBooks();
      forceRedraw = true;
      return;
    }
    ebookPage = 0;
    ebookScroll = 0;
    ebookLineCount = 0;
    ebookError[0] = '\0';
    currentScreen = SCREEN_EBOOK_READER;
    if (!loadPdfTextPage(ebookPage)) {
      snprintf(ebookError, sizeof(ebookError), "No readable PDF text");
      forceRedraw = true;
    }
  }
  if (consumeBack()) {
    currentScreen = SCREEN_MENU;
    forceRedraw = true;
  }
}

void handleEbookReaderInput() {
  if (btnJoy.takePress()) {
    currentScreen = SCREEN_BOOKS;
    forceRedraw = true;
    startBeep(1200, 25);
    return;
  }
  if (btnSelect.takePress()) {
    if (ebookPage < UINT16_MAX && loadPdfTextPage((uint16_t)(ebookPage + 1))) {
      ebookPage++;
      ebookScroll = 0;
      ebookError[0] = '\0';
    } else {
      snprintf(ebookError, sizeof(ebookError), "End / unsupported page");
    }
    forceRedraw = true;
    return;
  }
  if (btnBack.takePress()) {
    if (ebookPage > 0 && loadPdfTextPage((uint16_t)(ebookPage - 1))) {
      ebookPage--;
      ebookScroll = 0;
      ebookError[0] = '\0';
    } else {
      snprintf(ebookError, sizeof(ebookError), "First page");
    }
    forceRedraw = true;
    return;
  }
  bool moved = false;
  if (joystick.takeUp() && ebookScroll > 0) {
    ebookScroll--;
    moved = true;
  }
  if (joystick.takeDown() && ebookScroll + 9 < ebookLineCount) {
    ebookScroll++;
    moved = true;
  }
  if (moved) forceRedraw = true;
}

void drawStockGamesScreen() {
  static const char* const names[] = {
    "SNAKE", "FLAPPY BIRD", "GEOMETRY DASH", "DOOM", "MAZE"
  };
  static const char* const hints[] = {
    "Joystick steers, S1 pauses",
    "S1 flap to stay airborne",
    "S1 jumps over blocks",
    "S1 shoot, click open door",
    "Reach the exit square"
  };
  releaseSpiBus();
  tft.fillScreen(C_BG);
  drawHeader("STOCK GAMES", C_ACCENT);
  for (uint8_t row = 0; row < STOCK_GAMES_ROWS; row++) {
    int y = 20 + row * 22;
    bool selected = row == stockGamesIndex;
    if (selected) tft.fillRoundRect(3, y, 154, 20, 3, C_PANEL2);
    tft.setTextColor(selected ? C_ACCENT : C_TEXT);
    tft.setCursor(8, y + 2);
    tft.print(selected ? ">" : " ");
    tft.print(names[row]);
    tft.setTextColor(C_MUTED);
    tft.setCursor(17, y + 11);
    tft.print(hints[row]);
  }
  drawFooter("JOY:NAV S1:PLAY S2:BACK");
}

void startStockArcade(uint8_t kind) {
  stockArcadeKind = static_cast<StockArcadeKind>(kind);
  stockPlayerY = 58;
  stockPlayerVelocity = 0;
  stockObstacleX = 160;
  stockObstacleGapY = 58 + (int16_t)(esp_random() % 35) - 17;
  stockArcadeScore = 0;
  stockArcadeLastFrame = millis();
  stockArcadeGameOver = false;
  stockArcadeJumpQueued = false;
  currentScreen = SCREEN_STOCK_ARCADE;
  forceRedraw = true;
  startBeep(2000, 25);
}

void handleStockGamesInput() {
  if (joystick.takeUp()) {
    stockGamesIndex = (stockGamesIndex == 0)
        ? (STOCK_GAMES_ROWS - 1) : (stockGamesIndex - 1);
    forceRedraw = true;
  }
  if (joystick.takeDown()) {
    stockGamesIndex = (stockGamesIndex + 1) % STOCK_GAMES_ROWS;
    forceRedraw = true;
  }
  if (consumeSelect()) {
    if (stockGamesIndex == 0) {
      snakeReturnScreen = SCREEN_STOCK_GAMES;
      startSnakeGame();
      currentScreen = SCREEN_GAME;
    } else if (stockGamesIndex == 3) {
      startDoomGame();
    } else if (stockGamesIndex == 4) {
      startMazeGame();
    } else {
      startStockArcade(stockGamesIndex == 1
          ? STOCK_ARCADE_FLAPPY : STOCK_ARCADE_DASH);
    }
    return;
  }
  if (consumeBack()) {
    currentScreen = SCREEN_GAMES_MENU;
    forceRedraw = true;
  }
}

void drawStockArcadeScreen() {
  releaseSpiBus();
  tft.fillScreen(stockArcadeKind == STOCK_ARCADE_FLAPPY ? 0x4D7F : C_BG);
  drawHeader(stockArcadeKind == STOCK_ARCADE_FLAPPY ? "FLAPPY BIRD" : "GEOMETRY DASH",
             stockArcadeKind == STOCK_ARCADE_FLAPPY ? C_YELLOW : C_ACCENT2);
  tft.setTextSize(1);
  tft.setTextColor(C_TEXT);
  tft.setCursor(104, 17);
  tft.print("S:");
  tft.print(stockArcadeScore);

  const int16_t groundY = 109;
  if (stockArcadeKind == STOCK_ARCADE_FLAPPY) {
    int16_t gapTop = stockObstacleGapY - 19;
    int16_t gapBottom = stockObstacleGapY + 19;
    tft.fillRect(stockObstacleX, 15, stockObstacleWidth,
                 gapTop > 15 ? gapTop - 15 : 0, C_GREEN);
    tft.fillRect(stockObstacleX, gapBottom, stockObstacleWidth,
                 groundY - gapBottom, C_GREEN);
    tft.fillRect(33, stockPlayerY, 10, 8, C_YELLOW);
    tft.fillTriangle(42, stockPlayerY + 2, 47, stockPlayerY + 4,
                     42, stockPlayerY + 6, C_ACCENT2);
  } else {
    tft.drawFastHLine(0, groundY, 160, C_MUTED);
    tft.fillRect(27, stockPlayerY, 11, 11, C_ACCENT);
    tft.fillTriangle(stockObstacleX, groundY, stockObstacleX + 9, groundY,
                     stockObstacleX + 5, groundY - 12, C_RED);
  }

  tft.drawFastHLine(0, groundY, 160, C_TEXT);
  if (stockArcadeGameOver) {
    tft.fillRoundRect(17, 43, 126, 40, 4, C_PANEL2);
    tft.drawRoundRect(17, 43, 126, 40, 4, C_ACCENT2);
    tft.setTextColor(C_RED);
    tft.setCursor(53, 49);
    tft.print("GAME OVER");
    tft.setTextColor(C_TEXT);
    tft.setCursor(26, 64);
    tft.print("SCORE ");
    tft.print(stockArcadeScore);
    tft.setTextColor(C_MUTED);
    tft.setCursor(25, 75);
    tft.print("S1:RETRY  S2:MENU");
  }
  drawFooter(stockArcadeKind == STOCK_ARCADE_FLAPPY
      ? "S1:FLAP  S2:EXIT" : "S1:JUMP  S2:EXIT");
}

void updateStockArcadeGame() {
  if (stockArcadeGameOver || millis() - stockArcadeLastFrame < 35) return;
  stockArcadeLastFrame = millis();

  if (stockArcadeKind == STOCK_ARCADE_FLAPPY) {
    if (stockArcadeJumpQueued) stockPlayerVelocity = -5;
    stockArcadeJumpQueued = false;
    stockPlayerVelocity += 1;
    stockPlayerY += stockPlayerVelocity;
    stockObstacleX -= 2;
    if (stockObstacleX + stockObstacleWidth < 0) {
      stockObstacleX = 160;
      stockObstacleGapY = 58 + (int16_t)(esp_random() % 35) - 17;
      stockArcadeScore++;
      startBeep(2100, 15);
    }
    bool birdHitsPipe =
        stockObstacleX < 43 && stockObstacleX + stockObstacleWidth > 33 &&
        (stockPlayerY < stockObstacleGapY - 19 ||
         stockPlayerY + 8 > stockObstacleGapY + 19);
    if (stockPlayerY < 15 || stockPlayerY + 8 >= 109 || birdHitsPipe) {
      stockArcadeGameOver = true;
    }
  } else {
    if (stockArcadeJumpQueued && stockPlayerY >= 95)
      stockPlayerVelocity = -8;
    stockArcadeJumpQueued = false;
    stockPlayerVelocity += 1;
    stockPlayerY += stockPlayerVelocity;
    if (stockPlayerY > 98) {
      stockPlayerY = 98;
      stockPlayerVelocity = 0;
    }
    stockObstacleX -= 3;
    if (stockObstacleX < -10) {
      stockObstacleX = 160;
      stockArcadeScore++;
      startBeep(2100, 15);
    }
    bool playerHitsBlock = stockObstacleX < 38 && stockObstacleX + 9 > 27 &&
        stockPlayerY + 11 > 98;
    if (playerHitsBlock) stockArcadeGameOver = true;
  }
  if (stockArcadeGameOver) startBeep(350, 180);
  forceRedraw = true;
}

void handleStockArcadeInput() {
  if (btnBack.takePress()) {
    currentScreen = SCREEN_STOCK_GAMES;
    forceRedraw = true;
    startBeep(1200, 25);
    return;
  }
  if (btnSelect.takePress()) {
    if (stockArcadeGameOver) {
      startStockArcade(stockArcadeKind);
    } else {
      stockArcadeJumpQueued = true;
    }
  }
}

// ===========================================================================
// STOCK GAMES > DOOM  (Doom-style raycaster, E1M1-inspired layout)
// ===========================================================================
// Why not the real thing: doomgeneric needs PSRAM plus a 4 MB IWAD, and this
// WROOM-32 has neither.  This is a raycaster on the ST7735: the map, the
// textures and the sprites are all generated from code, so the game costs no
// extra flash for assets and no RAM beyond the depth buffer below.
static const uint16_t DOOM_FOG = 0x2945;       // far walls fade into this

static inline int16_t doomAbs16(int16_t v) { return v < 0 ? (int16_t)-v : v; }

static inline uint16_t doomRgb(uint8_t r, uint8_t g, uint8_t b) {
  return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}

// 4x4 ordered dither: cheap shading that keeps the 8 MHz SPI fast enough.
static inline uint8_t doomBayer4(uint8_t x, uint8_t y) {
  static const uint8_t matrix[4][4] = {
    { 0,  8,  2, 10},
    {12,  4, 14,  6},
    { 3, 11,  1,  9},
    {15,  7, 13,  5}
  };
  return matrix[y & 3][x & 3];
}

// Procedural wall texture: tx/ty in 0..31.  The colours are *not* baked into a
// table: they are computed per texel and per shade, so a wall costs nothing in
// flash.  A small hash gives the grain that a real texture has.
static uint16_t doomWallTexel(uint8_t kind, uint8_t tx, uint8_t ty) {
  uint8_t grain = (uint8_t)((tx * 7u + ty * 13u + kind * 29u) & 0x0F);
  uint8_t r = 90, g = 90, b = 90;

  // Targets: three guard textures, drawn where the target stands.  The
  // silhouette (head, torso, arms, legs) is what makes them read as enemies
  // at a distance; the shading pass then fogs them like a wall.
  if (kind >= 3) {
    uint8_t t = (uint8_t)(kind - 3);
    bool head = (tx >= 11 && tx <= 20 && ty >= 2 && ty <= 10);
    bool torso = (tx >= 8 && tx <= 23 && ty >= 11 && ty <= 23);
    bool arms = ((tx >= 4 && tx <= 7) || (tx >= 24 && tx <= 27)) &&
                ty >= 12 && ty <= 22;
    bool legs = (ty >= 24) && ((tx >= 9 && tx <= 14) || (tx >= 17 && tx <= 22));
    bool eyes = head && ty >= 5 && ty <= 6 && (tx == 13 || tx == 18);

    if (eyes) return doomRgb(255, 224, 60);
    if (head) return t == 1 ? doomRgb(150, 140, 120) : doomRgb(186, 152, 120);
    if (torso || arms) {
      if (t == 0) return doomRgb(140, 78, 44);
      if (t == 1) return doomRgb(96, 104, 112);
      return doomRgb(150, 44, 44);
    }
    if (legs) return t == 1 ? doomRgb(60, 64, 72) : doomRgb(84, 52, 30);
    return doomRgb(24, 24, 24);              // the dark around the silhouette
  }

  switch (kind) {
    case 1:                                    // grey-brown tech wall
      r = 104; g = 96; b = 84;
      if (tx < 2 || ty < 2) { r = 62; g = 58; b = 52; }        // mortar lines
      if (ty > 26 && ty < 31 && tx > 7 && tx < 25) {           // panel vent
        r = 74; g = 70; b = 64;
      }
      if ((tx == 16 || ty == 16) && tx < 3) { r = 78; g = 74; b = 66; }
      break;
    case 2:                                    // brown brick
      r = 124; g = 82; b = 52;
      if ((ty % 8) < 2 || ((tx + ((ty / 8) & 1) * 8) % 16) < 2) {
        r = 58; g = 38; b = 26;
      }
      break;
    case 3:                                    // green tech wall
      r = 66; g = 112; b = 74;
      if (tx < 2 || ty < 2) { r = 38; g = 70; b = 46; }
      if (ty > 8 && ty < 14 && tx > 6 && tx < 26) { r = 118; g = 190; b = 118; }
      break;
    case 4:                                    // marble with a blue stripe
      r = 118; g = 118; b = 132;
      if (tx < 2 || ty < 2) { r = 74; g = 74; b = 86; }
      if (tx > 13 && tx < 19) { r = 54; g = 90; b = 170; }
      break;
    case 5:                                    // metal / crate
      r = 92; g = 92; b = 100;
      if (tx < 3 || ty < 3 || tx > 28 || ty > 28) { r = 56; g = 56; b = 64; }
      if (tx == 16 || ty == 16) { r = 132; g = 132; b = 140; }
      break;
    case 6:                                    // door: bright metal frame
      r = 132; g = 112; b = 60;
      if (tx < 3 || ty < 3 || tx > 28 || ty > 28) { r = 88; g = 72; b = 34; }
      if (ty > 12 && ty < 20 && tx > 12 && tx < 20) { r = 210; g = 180; b = 70; }
      break;
    case 7:                                    // exit switch: red panel
      r = 148; g = 56; b = 56;
      if (tx < 3 || ty < 3 || tx > 28 || ty > 28) { r = 84; g = 30; b = 30; }
      if (ty > 11 && ty < 21 && tx > 11 && tx < 21) { r = 236; g = 92; b = 82; }
      break;
    default:
      break;
  }

  // Grain, applied with a signed bias so the average colour stays put.
  int16_t delta = (int16_t)grain - 8;
  int16_t rr = (int16_t)r + delta;
  int16_t gg = (int16_t)g + delta;
  int16_t bb = (int16_t)b + delta;
  return doomRgb((uint8_t)(rr < 0 ? 0 : (rr > 255 ? 255 : rr)),
                 (uint8_t)(gg < 0 ? 0 : (gg > 255 ? 255 : gg)),
                 (uint8_t)(bb < 0 ? 0 : (bb > 255 ? 255 : bb)));
}

// 0..255 factor -> keep the texture colour, scaled toward the fog colour.
static uint16_t doomShade(uint16_t colour, uint8_t factor) {
  if (factor >= 248) return colour;
  uint16_t r = (uint16_t)(((colour >> 11) & 0x1F) * 8u);
  uint16_t g = (uint16_t)(((colour >> 5) & 0x3F) * 4u);
  uint16_t b = (uint16_t)((colour & 0x1F) * 8u);
  uint16_t fr = (uint16_t)(((DOOM_FOG >> 11) & 0x1F) * 8u);
  uint16_t fg = (uint16_t)(((DOOM_FOG >> 5) & 0x3F) * 4u);
  uint16_t fb = (uint16_t)((DOOM_FOG & 0x1F) * 8u);
  r = (uint16_t)((r * factor + fr * (255u - factor)) / 255u);
  g = (uint16_t)((g * factor + fg * (255u - factor)) / 255u);
  b = (uint16_t)((b * factor + fb * (255u - factor)) / 255u);
  return doomRgb((uint8_t)r, (uint8_t)g, (uint8_t)b);
}

// Index of the live target standing in this cell, or -1.  They are drawn by
// the wall painter, so a shot must be stopped by them too.
static int8_t doomTargetAtCell(uint8_t mx, uint8_t my) {
  for (uint8_t i = 0; i < DOOM_TARGETS; i++) {
    if (!doomTargets[i].alive) continue;
    if ((uint8_t)(doomTargets[i].x / 1000) == mx &&
        (uint8_t)(doomTargets[i].y / 1000) == my) return (int8_t)i;
  }
  return -1;
}

// What the wall painter should draw for a cell: 1..5 walls, 100+ a target,
// 0 empty.
static uint8_t doomPaintCell(uint8_t mx, uint8_t my) {
  int8_t t = doomTargetAtCell(mx, my);
  if (t >= 0) return (uint8_t)(100 + t);
  return doomMap[my][mx];
}

static inline uint8_t doomCellAt(int32_t x, int32_t y) {
  if (x < 0 || y < 0) return 1;
  uint8_t mx = (uint8_t)(x / 1000);
  uint8_t my = (uint8_t)(y / 1000);
  if (mx >= DOOM_MAP_W || my >= DOOM_MAP_H) return 1;
  return doomMap[my][mx];
}

// Only empty cells can be walked on; every wall number is solid.
static inline bool doomWalkable(int32_t x, int32_t y) {
  return doomCellAt(x, y) == 0;
}


// Slide along a blocked axis instead of stopping dead: it feels far better
// with an analog stick and avoids getting caught on corners.
static void doomTryMove(int32_t dx, int32_t dy) {
  if (doomWalkable(doomPX + dx, doomPY)) doomPX += dx;
  if (doomWalkable(doomPX, doomPY + dy)) doomPY += dy;
}

void startDoomGame() {
  doomPX = 12500;
  doomPY = 2500;
  doomAngle = 0;
  doomAmmo = DOOM_AMMO_START;
  doomKills = 0;
  doomGameOver = false;
  doomWon = false;
  doomFiring = false;
  doomMuzzle = 0;
  doomHurt = 0;
  doomBobPhase = 0;
  doomLastFrame = millis();
  doomLastHitAt = millis() - 5000;   // grace period at the start
  doomTargets[0] = {12500, 7500, 3, true};
  doomTargets[1] = {10500, 14000, 3, true};
  doomTargets[2] = {14500, 20000, 3, true};
  doomAmmoBoxes[0] = {7000, 8500, true};
  doomAmmoBoxes[1] = {17000, 15000, true};
  for (uint8_t i = 0; i < DOOM_TARGETS; i++) doomHitFlash[i] = 0;
  currentScreen = SCREEN_STOCK_DOOM;
  forceRedraw = true;
  startBeep(1200, 40);
}

// Fires along the view direction.  Walls stop the shot; the nearest live
// target inside the hit radius takes the damage.
void doomShot() {
  if (doomGameOver || doomWon || doomAmmo == 0) return;
  doomAmmo--;
  doomMuzzle = 3;
  startBeep(700, 45);

  float rad = doomAngle * 0.01745329f;
  int32_t dirX = (int32_t)(cos(rad) * 1000.0f);
  int32_t dirY = (int32_t)(sin(rad) * 1000.0f);
  if (dirX == 0 && dirY == 0) dirX = 1000;

  // Walk the ray in short steps.  A target is hit when its cell is reached;
  // a wall cell stops the shot first, so cover works.
  for (int16_t step = 100; step <= DOOM_HIT_RADIUS; step += 100) {
    int32_t sx = doomPX + (int32_t)((dirX * step) / 1000);
    int32_t sy = doomPY + (int32_t)((dirY * step) / 1000);
    uint8_t cell = doomCellAt(sx, sy);
    if (cell != 0) {
      int8_t hit = doomTargetAtCell((uint8_t)(sx / 1000), (uint8_t)(sy / 1000));
      if (hit >= 0) {
        doomTargets[hit].hp--;
        doomHitFlash[hit] = 6;
        if (doomTargets[hit].hp == 0) {
          doomTargets[hit].alive = false;
          doomKills++;
          startBeep(260, 120);
        }
      }
      return;                                  // the wall absorbs the rest
    }
    int8_t hit = doomTargetAtCell((uint8_t)(sx / 1000), (uint8_t)(sy / 1000));
    if (hit >= 0) {
      doomTargets[hit].hp--;
      doomHitFlash[hit] = 6;
      if (doomTargets[hit].hp == 0) {
        doomTargets[hit].alive = false;
        doomKills++;
        startBeep(260, 120);
      }
      return;
    }
  }
}

// The guards are simple: they always know where the player is, and they hit
// harder the closer the player stands.
void doomDamage() {
  doomHurt = 8;
  startBeep(200, 90);
  forceRedraw = true;
}

void handleDoomInput() {
  if (btnBack.takePress()) {
    currentScreen = SCREEN_STOCK_GAMES;
    forceRedraw = true;
    startBeep(1200, 25);
    return;
  }
  if (btnSelect.takePress()) {
    if (doomGameOver || doomWon) {
      startDoomGame();
    } else if (doomAmmo == 0) {
      startBeep(400, 60);            // empty: the shot costs nothing
    } else {
      doomShot();
    }
    forceRedraw = true;
    return;
  }
}

void updateDoomGame() {
  uint32_t now = millis();
  if (now - doomLastFrame < 30) return;        // ~33 FPS: SPI is the limit
  doomLastFrame = now;

  if (doomMuzzle > 0) doomMuzzle--;
  if (doomHurt > 0) doomHurt--;
  for (uint8_t i = 0; i < DOOM_TARGETS; i++) {
    if (doomHitFlash[i] > 0) doomHitFlash[i]--;
  }

  // The stick reports percentages that are already calibration- and
  // inversion-corrected: percentX() > 0 is RIGHT, percentY() > 0 is DOWN.
  int px = joystick.percentX();
  int py = joystick.percentY();
  int16_t turn = 0;
  int16_t walk = 0;
  if (px > 35) turn = 1;
  else if (px < -35) turn = -1;
  if (py < -35) walk = 1;          // stick up = forward
  else if (py > 35) walk = -1;     // stick down = back

  if (!doomGameOver && !doomWon) {
    if (turn != 0) {
      int16_t angle = (int16_t)doomAngle + turn * (int16_t)DOOM_TURN_STEP;
      while (angle < 0) angle += 360;
      while (angle >= 360) angle -= 360;
      doomAngle = (uint16_t)angle;
    }
    if (walk != 0) {
      float rad = doomAngle * 0.01745329f;
      int32_t dx = (int32_t)(cos(rad) * DOOM_MOVE_STEP * walk);
      int32_t dy = (int32_t)(sin(rad) * DOOM_MOVE_STEP * walk);
      doomTryMove(dx, dy);
      doomBobPhase = (int16_t)((doomBobPhase + 3) & 0xFF);
    }

    // Ammo pickups.
    for (uint8_t i = 0; i < 2; i++) {
      if (!doomAmmoBoxes[i].alive) continue;
      if (doomAbs16((int16_t)(doomAmmoBoxes[i].x - doomPX)) < 400 &&
          doomAbs16((int16_t)(doomAmmoBoxes[i].y - doomPY)) < 400) {
        doomAmmoBoxes[i].alive = false;
        doomAmmo = (uint8_t)(doomAmmo + 15 > 99 ? 99 : doomAmmo + 15);
        startBeep(1700, 90);
      }
    }

    // Reaching the end of the corridor (the last room) wins the level.
    if (doomPY / 1000 >= DOOM_MAP_H - 3) {
      doomWon = true;
      startBeep(2400, 200);
    }

    // Guards: fire at the player when they are in the same room and close.
    for (uint8_t i = 0; i < DOOM_TARGETS; i++) {
      if (!doomTargets[i].alive) continue;
      int16_t ddx = doomAbs16((int16_t)(doomTargets[i].x - doomPX));
      int16_t ddy = doomAbs16((int16_t)(doomTargets[i].y - doomPY));
      // Point blank (within 1.5 cells on both axes) is fatal; anything
      // further only stings.  The cooldown is time based, so it does not
      // depend on how often the loop happens to pass here.
      if (ddx < 3500 && ddy < 3500 && !doomGameOver && !doomWon &&
          (uint32_t)(now - doomLastHitAt) > 1400UL) {
        doomLastHitAt = now;
        doomDamage();
        if (ddx < 1500 && ddy < 1500) doomGameOver = true;
      }
    }
  }

  forceRedraw = true;
}

// Renders one frame.  Column by column: a DDA raycast per screen column
// (160 of them) and a vertical texture strip for whatever that ray hit --
// a wall, or a guard, which is painted with its own texture so the depth
// test against walls stays exact.  Ammo boxes are the only free-standing
// sprites and are drawn after the walls, far to near.
void drawDoomScreen() {
  releaseSpiBus();

  const int16_t viewTop = 15;
  const int16_t viewBottom = 110;
  const int16_t horizon = viewTop + (viewBottom - viewTop) / 2;

  // Ceiling and floor.
  tft.fillRect(0, viewTop, 160, horizon - viewTop, 0x18C3);
  tft.fillRect(0, horizon, 160, viewBottom - horizon, 0x3186);

  const uint16_t projPlane = 80;              // ~64 degree field of view

  // Camera basis for this frame.
  float rad = doomAngle * 0.01745329f;
  int16_t dirX = (int16_t)(cos(rad) * 1000.0f);
  int16_t dirY = (int16_t)(sin(rad) * 1000.0f);
  int16_t planeX = (int16_t)(-dirY * (int32_t)projPlane / 1000);
  int16_t planeY = (int16_t)(dirX * (int32_t)projPlane / 1000);

  for (int16_t x = 0; x < 160; x++) {
    int16_t cameraX = (int16_t)((x * 2 - 159) * 256 / 160);
    int32_t rayX = dirX + (int32_t)(planeX * cameraX) / 256;
    int32_t rayY = dirY + (int32_t)(planeY * cameraX) / 256;
    if (rayX == 0 && rayY == 0) rayX = 1;

    uint8_t mapX = (uint8_t)(doomPX / 1000);
    uint8_t mapY = (uint8_t)(doomPY / 1000);
    int32_t deltaX = rayX == 0 ? 0x3FFFFFFF : (int32_t)((1000L * 1000L) / (rayX < 0 ? -rayX : rayX));
    int32_t deltaY = rayY == 0 ? 0x3FFFFFFF : (int32_t)((1000L * 1000L) / (rayY < 0 ? -rayY : rayY));
    int32_t sideDistX;
    int32_t sideDistY;
    int8_t stepX;
    int8_t stepY;

    if (rayX < 0) {
      stepX = -1;
      sideDistX = (int32_t)(((doomPX % 1000) * (deltaX)) / 1000);
    } else {
      stepX = 1;
      sideDistX = (int32_t)(((1000 - (doomPX % 1000)) * deltaX) / 1000);
    }
    if (rayY < 0) {
      stepY = -1;
      sideDistY = (int32_t)(((doomPY % 1000) * (deltaY)) / 1000);
    } else {
      stepY = 1;
      sideDistY = (int32_t)(((1000 - (doomPY % 1000)) * deltaY) / 1000);
    }

    uint8_t cell = 0;
    uint8_t side = 0;
    uint8_t guard = 0;
    int32_t dist = 0;
    while (cell == 0 && guard++ < 40) {
      if (sideDistX < sideDistY) {
        dist = sideDistX;
        sideDistX += deltaX;
        mapX = (uint8_t)(mapX + stepX);
        side = 0;
      } else {
        dist = sideDistY;
        sideDistY += deltaY;
        mapY = (uint8_t)(mapY + stepY);
        side = 1;
      }
      if (mapX >= DOOM_MAP_W || mapY >= DOOM_MAP_H) {
        cell = 1;
        break;
      }
      cell = doomPaintCell(mapX, mapY);
    }
    if (cell == 0) cell = 1;
    if (dist < 1) dist = 1;
    doomDepth[x] = (int16_t)(dist > 32000 ? 32000 : dist);

    // dist is already the perpendicular distance: the camera basis vectors
    // are unit-length per 1000 (dirX/dirY from cos/sin, plane scaled to 1000),
    // which is what keeps walls flat instead of bowed.
    int32_t corrected = dist < 60 ? 60 : dist;
    uint16_t lineH = (uint16_t)((1000UL * 320UL) / (uint32_t)corrected);
    if (lineH > 240) lineH = 240;
    int16_t top = (int16_t)(horizon - (int16_t)(lineH / 2));
    int16_t bottom = (int16_t)(top + lineH);

    // Shade by distance; the two axis directions differ so corners show.
    // A plain multiply keeps the look smooth; the ordered dither is left for
    // the sprite pass where it hides the low colour depth better.
    uint32_t band = (uint32_t)(corrected / 60);
    uint8_t factor = band >= DOOM_SHADES ? 18
        : (uint8_t)(240 - (band * 222) / DOOM_SHADES);
    if (side == 1) factor = (uint8_t)((factor * 3) / 4);

    // Texture column.  A target cell paints with its own texture index so the
    // silhouette lines up with the wall strip exactly.
    uint8_t texKind = cell;
    if (texKind >= 100) texKind = (uint8_t)(3 + (texKind - 100));
    int32_t wallX;
    if (side == 0) wallX = doomPY + (int32_t)(((int64_t)dist * rayY) / 1000);
    else wallX = doomPX + (int32_t)(((int64_t)dist * rayX) / 1000);
    uint8_t texX = (uint8_t)((wallX < 0 ? 0 : wallX) / 31 & (DOOM_TEX - 1));

    for (int16_t y = top; y < bottom; y++) {
      int16_t screenY = y;
      if (screenY < viewTop || screenY >= viewBottom) continue;
      uint8_t texY = (uint8_t)(((uint32_t)(y - top) * DOOM_TEX) / lineH);
      tft.drawPixel(x, screenY, doomShade(doomWallTexel(texKind, texX, texY), factor));
    }
  }

  // Sprites: guards, key, armour and ammo box.
  // Squared distance in the same milli-unit scale as the rays.
  struct DoomSprite {
    int32_t dist;
    int16_t sx;
    int16_t sy;
    uint8_t kind;     // 0 guard, 1 red key, 2 armour, 3 ammo
    uint8_t index;
  };
  DoomSprite sprites[DOOM_TARGETS + 2];
  uint8_t count = 0;
  for (uint8_t i = 0; i < 2; i++) {
    if (!doomAmmoBoxes[i].alive) continue;
    int32_t ddx = doomAmmoBoxes[i].x - doomPX;
    int32_t ddy = doomAmmoBoxes[i].y - doomPY;
    sprites[count].dist = ddx * ddx + ddy * ddy;
    sprites[count].sx = doomAmmoBoxes[i].x;
    sprites[count].sy = doomAmmoBoxes[i].y;
    sprites[count].kind = 3;
    sprites[count].index = 0;
    count++;
  }

  // Far to near, so the nearest sprite is drawn last.
  for (uint8_t i = 1; i < count; i++) {
    DoomSprite key = sprites[i];
    int8_t j = (int8_t)(i - 1);
    while (j >= 0 && sprites[j].dist < key.dist) {
      sprites[j + 1] = sprites[j];
      j--;
    }
    sprites[j + 1] = key;
  }

  for (uint8_t s = 0; s < count; s++) {
    int32_t relX = sprites[s].sx - doomPX;
    int32_t relY = sprites[s].sy - doomPY;
    // Project onto the camera basis (same units as the rays).
    int32_t camX = (int32_t)(((int64_t)relX * dirX + (int64_t)relY * dirY) / 1000);
    int32_t camY = (int32_t)(((int64_t)relX * planeX + (int64_t)relY * planeY) / 1000);
    if (camX <= 120) continue;                 // behind the player

    int16_t screenX = (int16_t)(80 + (camY * 80) / camX);
    uint16_t spriteH = (uint16_t)((1000UL * 300UL) / (uint32_t)camX);
    if (spriteH > 200) spriteH = 200;
    uint16_t spriteW = spriteH;
    int16_t left = (int16_t)(screenX - spriteW / 2);
    int16_t top = (int16_t)(horizon - (int16_t)(spriteH * 3 / 4));
    if (spriteH < 3) continue;

    uint8_t factor = camX > 18000 ? 40
        : (uint8_t)(230 - (uint8_t)((camX * 190) / 18000));

    for (int16_t x = left; x < left + (int16_t)spriteW; x++) {
      if (x < 0 || x >= 160) continue;
      if (doomDepth[x] * 1000 < camX) continue;   // behind a wall
      uint8_t u = (uint8_t)(((x - left) * 16) / (spriteW > 0 ? spriteW : 1));

      for (int16_t y = top; y < top + (int16_t)spriteH; y++) {
        if (y < viewTop || y >= viewBottom) continue;
        uint8_t v = (uint8_t)(((y - top) * 16) / (spriteH > 0 ? spriteH : 1));
        uint16_t colour;
        bool draw = true;

        switch (sprites[s].kind) {
          case 0: {                              // imp / guard, 16x16 sprite
            // Head, shoulders, arms and legs as simple blocks.
            bool head = (u >= 6 && u <= 9 && v >= 1 && v <= 4);
            bool body = (u >= 4 && u <= 11 && v >= 5 && v <= 11);
            bool arms = ((u >= 2 && u <= 3) || (u >= 12 && u <= 13)) && v >= 5 && v <= 10;
            bool legs = (v >= 12) && ((u >= 5 && u <= 7) || (u >= 8 && u <= 10));
            bool eyes = head && (v == 2) && (u == 7 || u == 8);
            if (eyes) colour = 0xFFE0;
            else if (head) colour = doomRgb(0xB9, 0xA0, 0x80);
            else if (body || arms) colour = doomRgb(0x8C, 0x4A, 0x2A);
            else if (legs) colour = doomRgb(0x6E, 0x3A, 0x20);
            else draw = false;
            if (doomHitFlash[sprites[s].index] > 0 && draw) colour = 0xF800;
            break;
          }
          default: {                             // ammo box
            bool box = (u >= 3 && u <= 12 && v >= 7 && v <= 11);
            bool lid = (u >= 3 && u <= 12 && v == 6);
            if (lid) colour = 0x8410;
            else if (box) colour = 0x6B4D;
            else draw = false;
            break;
          }
        }
        if (!draw) continue;
        tft.drawPixel(x, y, doomShade(colour, factor));
      }
    }
  }

  // ---- HUD ----
  tft.fillRect(0, 0, 160, 15, 0x0000);
  tft.drawFastHLine(0, 14, 160, 0xC000);
  tft.setTextSize(1);
  tft.setTextColor(0xF800);
  tft.setCursor(3, 4);
  tft.print("DOOM");
  tft.setTextColor(0xFFFF);
  tft.setCursor(34, 4);
  tft.print("K:");
  tft.print(doomKills);
  tft.print("/");
  tft.print(DOOM_TARGETS);
  tft.setCursor(84, 4);
  tft.print("A:");
  tft.print(doomAmmo);
  // Distance to the end of the corridor, in cells.
  tft.setTextColor(0x8410);
  tft.setCursor(126, 4);
  tft.print((DOOM_MAP_H - 3) - (int)(doomPY / 1000));

  // Weapon at the bottom, with muzzle flash and a bobbing walk cycle.
  int16_t bob = (int16_t)((doomBobPhase / 8) % 3);
  int16_t gunY = (int16_t)(viewBottom - DOOM_WEAPON_H + bob);
  tft.fillRect(0, viewBottom, 160, 128 - viewBottom, 0x0000);
  tft.fillRect(66, gunY + 8, 28, DOOM_WEAPON_H - 8, 0x6320);
  tft.fillRect(72, gunY + 2, 16, 8, 0x8C40);
  tft.fillRect(76, gunY, 8, 4, 0x9C60);
  if (doomMuzzle > 0) {
    tft.fillRect(70, gunY - 6, 20, 8, 0xFFE0);
    tft.fillRect(76, gunY - 10, 8, 6, 0xFFE0);
  }

  // Damage flash.
  if (doomHurt > 0) {
    tft.drawRect(0, 15, 160, 96, 0xF800);
    tft.drawRect(1, 16, 158, 94, 0xF800);
  }

  if (doomGameOver || doomWon) {
    tft.fillRoundRect(12, 44, 136, 48, 4, 0x0000);
    tft.drawRoundRect(12, 44, 136, 48, 4, doomWon ? 0x07E0 : 0xF800);
    tft.setTextSize(1);
    tft.setTextColor(doomWon ? 0x07E0 : 0xF800);
    tft.setCursor(doomWon ? 30 : 44, 52);
    tft.print(doomWon ? "LEVEL COMPLETE" : "YOU DIED");
    tft.setTextColor(0xFFFF);
    tft.setCursor(20, 66);
    tft.print("KILLS ");
    tft.print(doomKills);
    tft.print("/");
    tft.print(DOOM_TARGETS);
    tft.setTextColor(0x8410);
    tft.setCursor(18, 78);
    tft.print("S1:RETRY  S2:MENU");
  }

  drawFooter(doomWon || doomGameOver ? "S1:RETRY S2:MENU"
                                     : "S1:FIRE S2:EXIT CLICK:DOOR");
}

// Serial diagnostics: map sanity plus the centre ray of the current view.
// Only runs once per boot, and only while DOOM is open.
void doomDumpDebug() {
  Serial.printf("[DOOM] pos=(%ld,%ld) cell=(%ld,%ld) angle=%u ammo=%u kills=%u "
                "won=%d\n",
                (long)doomPX, (long)doomPY, (long)(doomPX / 1000),
                (long)(doomPY / 1000), doomAngle, doomAmmo, doomKills,
                (int)doomWon);
  float rad = doomAngle * 0.01745329f;
  int32_t dirX = (int32_t)(cos(rad) * 1000.0f);
  int32_t dirY = (int32_t)(sin(rad) * 1000.0f);
  int32_t mx = doomPX / 1000;
  int32_t my = doomPY / 1000;
  int32_t dX = dirX == 0 ? 0x3FFFFFFF : (int32_t)(1000000L / (dirX < 0 ? -dirX : dirX));
  int32_t dY = dirY == 0 ? 0x3FFFFFFF : (int32_t)(1000000L / (dirY < 0 ? -dirY : dirY));
  int32_t sX = dirX < 0 ? ((doomPX % 1000) * dX) / 1000
                        : ((1000 - (doomPX % 1000)) * dX) / 1000;
  int32_t sY = dirY < 0 ? ((doomPY % 1000) * dY) / 1000
                        : ((1000 - (doomPY % 1000)) * dY) / 1000;
  int8_t stX = dirX < 0 ? -1 : 1;
  int8_t stY = dirY < 0 ? -1 : 1;
  uint8_t cell = 0;
  int32_t dist = 0;
  for (uint8_t i = 0; i < 40 && cell == 0; i++) {
    if (sX < sY) { dist = sX; sX += dX; mx += stX; }
    else         { dist = sY; sY += dY; my += stY; }
    if (mx < 0 || my < 0 || mx >= DOOM_MAP_W || my >= DOOM_MAP_H) { cell = 1; break; }
    cell = doomMap[my][mx];
  }
  Serial.printf("[DOOM] centre ray hits cell %u at map (%ld,%ld) dist=%ld "
                "columnHeight=%lu\n", cell, (long)mx, (long)my, (long)dist,
                (unsigned long)(1000UL * 320UL / (unsigned long)(dist < 60 ? 60 : dist)));
  Serial.printf("[DOOM] targets alive: %d %d %d\n", doomTargets[0].alive,
                doomTargets[1].alive, doomTargets[2].alive);
}

// ===========================================================================
// STOCK GAMES > MAZE  (procedurally carved, three levels per run)
// ===========================================================================
// The maze is carved at start with a depth-first search over an odd-sized
// grid, so every run is different and no map table costs flash.  The player
// sees a scrolling window around itself, which keeps the cells big enough to
// read on the 160x128 panel.
constexpr uint8_t MAZE_W = 21;               // odd: walls sit on even indices
constexpr uint8_t MAZE_H = 21;
constexpr uint8_t MAZE_CELL = 7;             // pixels per cell
constexpr uint8_t MAZE_VIEW_W = 21;          // cells visible across
constexpr uint8_t MAZE_VIEW_H = 13;          // cells visible down
constexpr uint8_t MAZE_TOP = 15;

uint8_t mazeGrid[MAZE_H][MAZE_W];            // 1 = wall, 0 = floor
uint8_t mazePX = 1;
uint8_t mazePY = 1;
uint8_t mazeExitX = MAZE_W - 2;
uint8_t mazeExitY = MAZE_H - 2;
uint8_t mazeLevel = 1;
uint16_t mazeSteps = 0;
bool mazeWon = false;
bool mazeGameOver = false;
uint32_t mazeLastMove = 0;

static void mazeCarve(uint8_t x, uint8_t y) {
  mazeGrid[y][x] = 0;
  // Four directions in a fixed order; the walk is randomised by swapping.
  int8_t dirs[4][2] = {{2, 0}, {-2, 0}, {0, 2}, {0, -2}};
  for (uint8_t i = 3; i > 0; i--) {
    uint8_t j = (uint8_t)(esp_random() % (i + 1));
    int8_t tx = dirs[i][0];
    int8_t ty = dirs[i][1];
    dirs[i][0] = dirs[j][0];
    dirs[i][1] = dirs[j][1];
    dirs[j][0] = tx;
    dirs[j][1] = ty;
  }
  for (uint8_t d = 0; d < 4; d++) {
    int8_t nx = (int8_t)((int8_t)x + dirs[d][0]);
    int8_t ny = (int8_t)((int8_t)y + dirs[d][1]);
    if (nx <= 0 || ny <= 0 || nx >= (int8_t)MAZE_W - 1 ||
        ny >= (int8_t)MAZE_H - 1) continue;
    if (mazeGrid[ny][nx] == 0) continue;
    mazeGrid[(y + ny) / 2][(x + nx) / 2] = 0;   // knock out the wall between
    mazeCarve((uint8_t)nx, (uint8_t)ny);
  }
}

// Opens the exit into the corridor that leads to it: the cell before the
// corner is always carved by the DFS, so the exit is always reachable.
static void mazeOpenExit() {
  mazeGrid[mazeExitY][mazeExitX] = 0;
  mazeGrid[mazeExitY][mazeExitX - 1] = 0;
  mazeGrid[mazeExitY - 1][mazeExitX] = 0;
}

static void mazeNewBoard() {
  mazePX = 1;
  mazePY = 1;
  for (uint8_t y = 0; y < MAZE_H; y++) {
    for (uint8_t x = 0; x < MAZE_W; x++) mazeGrid[y][x] = 1;
  }
  mazeCarve(1, 1);
  mazeOpenExit();
}

void startMazeGame() {
  mazeLevel = 1;
  mazeSteps = 0;
  mazeWon = false;
  mazeGameOver = false;
  mazeExitX = MAZE_W - 2;
  mazeExitY = MAZE_H - 2;
  mazeNewBoard();
  mazeLastMove = millis();
  currentScreen = SCREEN_STOCK_MAZE;
  forceRedraw = true;
  startBeep(1500, 30);
}

void drawMazeScreen() {
  releaseSpiBus();
  tft.fillScreen(C_BG);
  drawHeader("MAZE", C_ACCENT2);
  tft.setTextSize(1);
  tft.setTextColor(C_TEXT);
  tft.setCursor(120, 4);
  tft.print("L");
  tft.print(mazeLevel);

  // Scrolling window centred on the player, clamped to the grid.
  int16_t camX = (int16_t)mazePX - MAZE_VIEW_W / 2;
  int16_t camY = (int16_t)mazePY - MAZE_VIEW_H / 2;
  if (camX < 0) camX = 0;
  if (camY < 0) camY = 0;
  if (camX > (int16_t)(MAZE_W - MAZE_VIEW_W)) camX = MAZE_W - MAZE_VIEW_W;
  if (camY > (int16_t)(MAZE_H - MAZE_VIEW_H)) camY = MAZE_H - MAZE_VIEW_H;

  for (uint8_t vy = 0; vy < MAZE_VIEW_H; vy++) {
    for (uint8_t vx = 0; vx < MAZE_VIEW_W; vx++) {
      uint8_t mx = (uint8_t)(camX + vx);
      uint8_t my = (uint8_t)(camY + vy);
      int16_t px = (int16_t)(vx * MAZE_CELL);
      int16_t py = (int16_t)(MAZE_TOP + vy * MAZE_CELL);
      uint16_t colour = mazeGrid[my][mx] ? 0x2104 : C_BG;
      tft.fillRect(px, py, MAZE_CELL, MAZE_CELL, colour);
    }
  }

  // Exit and player.
  int16_t exitPx = (int16_t)((mazeExitX - camX) * MAZE_CELL);
  int16_t exitPy = (int16_t)(MAZE_TOP + (mazeExitY - camY) * MAZE_CELL);
  tft.fillRect(exitPx + 1, exitPy + 1, MAZE_CELL - 2, MAZE_CELL - 2, C_GREEN);
  int16_t px = (int16_t)((mazePX - camX) * MAZE_CELL);
  int16_t py = (int16_t)(MAZE_TOP + (mazePY - camY) * MAZE_CELL);
  tft.fillRect(px + 1, py + 1, MAZE_CELL - 2, MAZE_CELL - 2, C_YELLOW);

  if (mazeGameOver) {
    tft.fillRoundRect(14, 44, 132, 44, 4, C_PANEL2);
    tft.drawRoundRect(14, 44, 132, 44, 4, C_RED);
    tft.setTextColor(C_RED);
    tft.setCursor(52, 51);
    tft.print("OUT OF TIME");
    tft.setTextColor(C_MUTED);
    tft.setCursor(22, 68);
    tft.print("S1:RETRY  S2:MENU");
  }
  drawFooter(mazeWon ? "S1: NEXT LEVEL" : "JOY: MOVE  S2: EXIT");
}

void handleMazeInput() {
  if (btnBack.takePress()) {
    currentScreen = SCREEN_STOCK_GAMES;
    forceRedraw = true;
    startBeep(1200, 25);
    return;
  }
  if (btnSelect.takePress()) {
    if (mazeGameOver) {
      startMazeGame();
    } else if (mazeWon) {
      mazeLevel++;
      mazeWon = false;
      mazeSteps = 0;
      mazeNewBoard();
      mazeLastMove = millis();
      startBeep(2000, 40);
      forceRedraw = true;
    }
    return;
  }
  if (mazeGameOver || mazeWon) return;
  if (millis() - mazeLastMove < 90) return;     // one step per 90 ms

  int8_t dx = 0;
  int8_t dy = 0;
  int px = joystick.percentX();
  int py = joystick.percentY();
  if (px > 40) dx = 1;
  else if (px < -40) dx = -1;
  else if (py > 40) dy = 1;
  else if (py < -40) dy = -1;
  else return;

  int8_t nx = (int8_t)((int8_t)mazePX + dx);
  int8_t ny = (int8_t)((int8_t)mazePY + dy);
  if (nx < 0 || ny < 0 || nx >= (int8_t)MAZE_W || ny >= (int8_t)MAZE_H) return;
  if (mazeGrid[ny][nx]) return;                 // wall
  mazePX = (uint8_t)nx;
  mazePY = (uint8_t)ny;
  mazeSteps++;
  mazeLastMove = millis();
  forceRedraw = true;

  if (mazePX == mazeExitX && mazePY == mazeExitY) {
    mazeWon = true;
    startBeep(2400, 150);
  }
  if (mazeSteps > 400) mazeGameOver = true;
}

void handleGameInput() {
  if (snakeGameOver) {
    saveSnakeHighScore();
    if (consumeSelect()) {
      startSnakeGame();
      currentScreen = SCREEN_GAME;
      return;
    }
    if (consumeBack()) {
      currentScreen = snakeReturnScreen;
      forceRedraw = true;
    }
    return;
  }

  if (consumeBack()) {
    saveSnakeHighScore();
    currentScreen = snakeReturnScreen;
    forceRedraw = true;
    return;
  }

  if (consumeSelect()) {
    snakePaused = !snakePaused;
    forceRedraw = true;
    startBeep(snakePaused ? 900 : 1800, 30);
  }

  if (snakePaused) return;

  if (joystick.takeUp() && snakeDirY == 0) {
    snakeNextDirX = 0;
    snakeNextDirY = -1;
  }
  if (joystick.takeDown() && snakeDirY == 0) {
    snakeNextDirX = 0;
    snakeNextDirY = 1;
  }
  if (joystick.takeLeft() && snakeDirX == 0) {
    snakeNextDirX = -1;
    snakeNextDirY = 0;
  }
  if (joystick.takeRight() && snakeDirX == 0) {
    snakeNextDirX = 1;
    snakeNextDirY = 0;
  }
}

void handleScreenInput() {
  switch (currentScreen) {
    case SCREEN_MENU:
      handleMenuInput();
      break;
    case SCREEN_MESSAGES:
      handleMessagesInput();
      break;
    case SCREEN_KEYBOARD:
      handleKeyboardInput();
      break;
    case SCREEN_MESSAGE_DETAIL:
      handleMessageDetailInput();
      break;
    case SCREEN_LIGHT:
      handleLightInput();
      break;
    case SCREEN_AI:
      handleAiInput();
      break;
    case SCREEN_SETTINGS:
      handleSettingsInput();
      break;
    case SCREEN_JOY_CAL:
      handleJoyCalInput();
      break;
    case SCREEN_ROM_LIBRARY:
      handleRomLibraryInput();
      break;
    case SCREEN_STOCK_GAMES:
      handleStockGamesInput();
      break;
    case SCREEN_STOCK_ARCADE:
      handleStockArcadeInput();
      break;
    case SCREEN_STOCK_DOOM:
      handleDoomInput();
      break;
    case SCREEN_STOCK_MAZE:
      handleMazeInput();
      break;
    case SCREEN_BOOKS:
      handleBooksInput();
      break;
    case SCREEN_EBOOK_READER:
      handleEbookReaderInput();
      break;
    case SCREEN_GAMES_MENU:
      handleGamesMenuInput();
      break;
    case SCREEN_RETRO_GAMES:
      handleRetroMenuInput();
      break;
    case SCREEN_RETRO_RUN:
      handleRetroRunInput();
      break;
    case SCREEN_EMULATOR:
    case SCREEN_GAME:
      // Owned by their update loops, never by the generic input switch.
      break;
    default:
      break;
  }
}

// ===========================================================================
// AI HTTPS CLIENT
// ===========================================================================
String defaultModelFor(const String& provider) {
  if (provider == "openrouter") return "openai/gpt-4o-mini";
  return "llama-3.3-70b-versatile";
}

bool performAiRequest(const String& provider, const String& key,
                      const String& prompt, const String& model,
                      String& response, String& error, int& httpCode) {
  httpCode = 0;
  response = "";
  error = "";

  if (WiFi.status() != WL_CONNECTED) {
    error = "Internet unavailable. Configure STA Wi-Fi from the Network tab.";
    return false;
  }
  if (key.length() < 10) {
    error = "API key is too short.";
    return false;
  }
  if (prompt.length() == 0) {
    error = "Prompt is empty.";
    return false;
  }

  String url;
  if (provider == "openrouter") {
    url = "https://openrouter.ai/api/v1/chat/completions";
  } else {
    url = "https://api.groq.com/openai/v1/chat/completions";
  }

  DynamicJsonDocument requestDoc(4096);
  requestDoc["model"] = model;
  JsonArray messagesArray = requestDoc.createNestedArray("messages");
  JsonObject systemMessage = messagesArray.createNestedObject();
  systemMessage["role"] = "system";
  systemMessage["content"] = "You are the AI assistant inside a handheld ESP32 console. Answer concisely in the user's language. Keep the answer under 1200 characters.";
  JsonObject userMessage = messagesArray.createNestedObject();
  userMessage["role"] = "user";
  userMessage["content"] = prompt;
  requestDoc["temperature"] = 0.6;
  requestDoc["max_tokens"] = 700;

  String payload;
  payload.reserve(2048);
  serializeJson(requestDoc, payload);

  WiFiClientSecure secureClient;
  secureClient.setInsecure();  // The ESP32 has no bundled CA store; TLS encryption remains active.
  HTTPClient http;
  http.setConnectTimeout(12000);
  http.setTimeout(25000);
  http.setReuse(false);

  if (!http.begin(secureClient, url)) {
    error = "Could not open HTTPS session.";
    secureClient.stop();
    return false;
  }

  http.addHeader("Content-Type", "application/json");
  http.addHeader("Accept", "application/json");
  http.addHeader("Authorization", "Bearer " + key);
  if (provider == "openrouter") {
    http.addHeader("HTTP-Referer", "http://192.168.4.1");
    http.addHeader("X-Title", "ESP32 Console Hub");
  }

  int code = http.POST(payload);
  httpCode = code;

  if (code <= 0) {
    error = "HTTPS error: " + HTTPClient::errorToString(code);
    http.end();
    secureClient.stop();
    return false;
  }

  String body = http.getString();
  http.end();
  secureClient.stop();

  DynamicJsonDocument responseDoc(16384);
  DeserializationError jsonError = deserializeJson(responseDoc, body);

  if (code < 200 || code >= 300) {
    String apiError;
    if (!jsonError) {
      if (responseDoc["error"].is<JsonObject>()) {
        apiError = responseDoc["error"]["message"].as<String>();
      } else if (responseDoc["error"].is<const char*>()) {
        apiError = responseDoc["error"].as<String>();
      }
    }
    if (apiError.length() == 0) {
      apiError = body.substring(0, 180);
    }
    error = "API HTTP " + String(code) + ": " + apiError;
    return false;
  }

  if (jsonError) {
    error = "Response JSON error: " + String(jsonError.c_str());
    return false;
  }

  JsonVariant content = responseDoc["choices"][0]["message"]["content"];
  if (content.is<const char*>()) {
    response = content.as<const char*>();
  } else if (content.is<JsonArray>()) {
    JsonArray parts = content.as<JsonArray>();
    for (JsonObject part : parts) {
      const char* piece = part["text"] | "";
      response += piece;
    }
  }

  response.trim();
  if (response.length() == 0) {
    error = "API returned an empty response.";
    return false;
  }

  if (response.length() > AI_RESPONSE_MAX) {
    int cut = AI_RESPONSE_MAX - 18;
    // Do not split a UTF-8 sequence: JSON and the TFT both need valid text.
    while (cut > 0 && (((uint8_t)response[cut]) & 0xC0) == 0x80) {
      cut--;
    }
    response = response.substring(0, cut) + "\n...[truncated]";
  }
  return true;
}

// ===========================================================================
// EMBEDDED WEB DASHBOARD
// ===========================================================================
static const char INDEX_HTML[] PROGMEM = R"HTML(
<!DOCTYPE html>
<html lang="tr">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>ESP32 Console Hub</title>
<style>
:root{
  --bg:#060a11; --panel:#0d1522; --panel2:#111d2e; --line:#1e3650;
  --text:#e8f7ff; --muted:#7f9bb3; --cyan:#29e7ff; --green:#45ff9a;
  --yellow:#ffd447; --red:#ff5577; --violet:#9b8cff;
}
*{box-sizing:border-box}
html,body{margin:0;min-height:100%}
body{
  font-family:ui-sans-serif,system-ui,-apple-system,"Segoe UI",Roboto,Arial,sans-serif;
  color:var(--text);
  background:
    radial-gradient(circle at 15% 0%,rgba(41,231,255,.14),transparent 32rem),
    radial-gradient(circle at 88% 8%,rgba(155,140,255,.13),transparent 28rem),
    linear-gradient(180deg,#07101b 0%,var(--bg) 60%);
  min-height:100vh;
}
.app{max-width:1160px;margin:0 auto;padding:22px 16px 42px}
header.top{display:flex;gap:18px;justify-content:space-between;align-items:center;flex-wrap:wrap;margin-bottom:18px}
.brand{display:flex;align-items:center;gap:13px}
.logo{
  width:48px;height:48px;border-radius:14px;display:grid;place-items:center;
  background:linear-gradient(145deg,var(--cyan),#087cff);color:#001018;
  font-size:25px;font-weight:900;box-shadow:0 0 28px rgba(41,231,255,.32)
}
h1{font-size:clamp(20px,3vw,28px);line-height:1.05;margin:0;letter-spacing:.2px}
.brand p{margin:5px 0 0;color:var(--muted);font-size:12px;letter-spacing:1.5px;text-transform:uppercase}
.chips{display:flex;gap:8px;flex-wrap:wrap}
.chip{
  border:1px solid var(--line);background:rgba(13,21,34,.8);border-radius:999px;
  padding:7px 11px;font-size:12px;color:var(--muted);white-space:nowrap
}
.chip b{color:var(--text);font-weight:650}
.chip.ok{border-color:rgba(69,255,154,.35);color:var(--green)}
.chip.warn{border-color:rgba(255,212,71,.35);color:var(--yellow)}
nav.tabs{display:flex;gap:6px;overflow:auto;padding:5px;background:rgba(13,21,34,.72);border:1px solid var(--line);border-radius:14px;margin-bottom:18px}
.tabbtn{
  appearance:none;border:0;background:transparent;color:var(--muted);padding:10px 15px;
  border-radius:10px;font-size:13px;font-weight:650;cursor:pointer;white-space:nowrap
}
.tabbtn:hover{color:var(--text);background:rgba(255,255,255,.04)}
.tabbtn.active{color:#001018;background:linear-gradient(135deg,var(--cyan),#56b8ff);box-shadow:0 0 18px rgba(41,231,255,.18)}
main{display:block}
.tab{display:none;animation:fade .18s ease}
.tab.active{display:block}
@keyframes fade{from{opacity:.2;transform:translateY(3px)}to{opacity:1;transform:none}}
.grid{display:grid;grid-template-columns:repeat(12,1fr);gap:14px}
.card{
  background:linear-gradient(180deg,rgba(17,29,46,.95),rgba(11,18,30,.95));
  border:1px solid var(--line);border-radius:16px;padding:17px;
  box-shadow:0 12px 30px rgba(0,0,0,.18)
}
.card.span8{grid-column:span 8}
.card.span7{grid-column:span 7}
.card.span6{grid-column:span 6}
.card.span5{grid-column:span 5}
.card.span4{grid-column:span 4}
.card.span12{grid-column:span 12}
.card h2{margin:0 0 12px;font-size:14px;letter-spacing:1.1px;text-transform:uppercase;color:var(--cyan)}
.card h2 .sub{color:var(--muted);text-transform:none;letter-spacing:0;font-weight:400;font-size:12px}
.row{display:flex;gap:10px;align-items:center;flex-wrap:wrap}
.row.between{justify-content:space-between}
label{font-size:12px;color:var(--muted);display:block;margin:9px 0 5px}
input[type=text],input[type=password],textarea,select{
  width:100%;border:1px solid var(--line);border-radius:10px;background:#08111c;color:var(--text);
  padding:10px 11px;font:inherit;font-size:13px;outline:none
}
input:focus,textarea:focus,select:focus{border-color:rgba(41,231,255,.65);box-shadow:0 0 0 3px rgba(41,231,255,.09)}
textarea{resize:vertical;min-height:82px;line-height:1.45}
button.primary,button.ghost,button.danger{
  appearance:none;border:1px solid transparent;border-radius:10px;padding:10px 14px;font:inherit;
  font-size:13px;font-weight:700;cursor:pointer;transition:.15s
}
button.primary{background:linear-gradient(135deg,var(--cyan),#2d9dff);color:#001018}
button.primary:hover{filter:brightness(1.08);transform:translateY(-1px)}
button.ghost{background:transparent;border-color:var(--line);color:var(--text)}
button.ghost:hover{border-color:var(--cyan);color:var(--cyan)}
button.danger{background:rgba(255,85,119,.1);border-color:rgba(255,85,119,.4);color:var(--red)}
button:disabled{opacity:.5;cursor:wait;transform:none}
.hint{font-size:12px;color:var(--muted);line-height:1.5}
.mono{font-family:ui-monospace,SFMono-Regular,Consolas,"Liberation Mono",monospace}
.msglist{display:flex;flex-direction:column;gap:8px;max-height:330px;overflow:auto}
.msg{border:1px solid var(--line);border-left:3px solid var(--cyan);border-radius:10px;padding:10px 11px;background:#08111c}
.msg .txt{font-size:13px;line-height:1.45;white-space:pre-wrap;word-break:break-word}
.msg .meta{font-size:11px;color:var(--muted);margin-top:5px}
.empty{font-size:13px;color:var(--muted);padding:12px;border:1px dashed var(--line);border-radius:10px}
.switch{display:flex;align-items:center;gap:10px;cursor:pointer;user-select:none}
.switch input{display:none}
.track{width:46px;height:26px;border-radius:999px;background:#1a2b3e;border:1px solid var(--line);position:relative;transition:.2s}
.track::after{content:"";position:absolute;width:18px;height:18px;border-radius:50%;background:#6f8aa2;top:3px;left:3px;transition:.2s}
.switch input:checked + .track{background:rgba(41,231,255,.25);border-color:var(--cyan)}
.switch input:checked + .track::after{left:23px;background:var(--cyan);box-shadow:0 0 12px rgba(41,231,255,.6)}
.switch .label{font-size:13px}
.meter{height:8px;border-radius:99px;background:#0a1623;border:1px solid var(--line);overflow:hidden;margin-top:10px}
.meter > i{display:block;height:100%;width:0;background:linear-gradient(90deg,var(--yellow),#ff9f1c);transition:width .15s}
.bigvalue{font-size:26px;font-weight:800;letter-spacing:.3px}
.small{font-size:11px;color:var(--muted)}
.kv{display:grid;grid-template-columns:1fr auto;gap:8px 14px;font-size:13px}
.kv .k{color:var(--muted)}
.kv .v{text-align:right;word-break:break-word}
pre.response{
  white-space:pre-wrap;word-break:break-word;background:#07101a;border:1px solid var(--line);
  border-radius:12px;padding:14px;min-height:130px;max-height:430px;overflow:auto;
  font:12px/1.55 ui-monospace,SFMono-Regular,Consolas,monospace;color:#c9f8ff;margin:12px 0 0
}
.aihead{display:flex;justify-content:space-between;gap:10px;align-items:center;flex-wrap:wrap}
.badge{font-size:11px;border:1px solid var(--line);border-radius:999px;padding:5px 9px;color:var(--muted)}
.badge.ok{color:var(--green);border-color:rgba(69,255,154,.35)}
.badge.err{color:var(--red);border-color:rgba(255,85,119,.4)}
.notice{border:1px solid rgba(255,212,71,.25);background:rgba(255,212,71,.06);border-radius:10px;padding:10px 12px;font-size:12px;color:#ffe89a;line-height:1.5}
footer.foot{margin-top:18px;color:var(--muted);font-size:11px;text-align:center;letter-spacing:.4px}
#toast{
  position:fixed;right:18px;bottom:18px;z-index:50;background:#0b1725;border:1px solid var(--cyan);
  color:var(--text);padding:11px 14px;border-radius:11px;font-size:13px;box-shadow:0 12px 34px rgba(0,0,0,.4);
  opacity:0;transform:translateY(8px);pointer-events:none;transition:.2s;max-width:min(360px,calc(100vw - 36px))
}
#toast.show{opacity:1;transform:none}
#toast.err{border-color:var(--red)}
@media(max-width:820px){
  .card.span8,.card.span7,.card.span6,.card.span5,.card.span4{grid-column:span 12}
  .app{padding-top:14px}
  .chip{font-size:11px}
}
</style>
</head>
<body>
<div class="app">
  <header class="top">
    <div class="brand">
      <div class="logo">&#9654;</div>
      <div>
        <h1>ESP32 Console Hub</h1>
        <p>Handheld Console &amp; IoT Smart Hub</p>
      </div>
    </div>
    <div class="chips">
      <span class="chip" id="chipWifi">Wi-Fi: <b>...</b></span>
      <span class="chip" id="chipMode">Mode: <b>...</b></span>
      <span class="chip" id="chipSd">SD: <b>...</b></span>
      <span class="chip" id="chipHeap">Heap: <b>...</b></span>
    </div>
  </header>

  <nav class="tabs">
    <button class="tabbtn active" data-tab="dashboard">Dashboard</button>
    <button class="tabbtn" data-tab="oyunlar">🕹️ Oyunlar</button>
    <button class="tabbtn" data-tab="inputs">🎮 Tuş &amp; Joystick</button>
    <button class="tabbtn" data-tab="sdgames">SD Oyunlar</button>
    <button class="tabbtn" data-tab="books">E-Reader</button>
    <button class="tabbtn" data-tab="developer">Developer / AI</button>
    <button class="tabbtn" data-tab="network">Network</button>
    <button class="tabbtn" data-tab="system">System</button>
  </nav>

  <main>
    <section class="tab active" id="tab-dashboard">
      <div class="grid">
        <article class="card span8">
          <h2>Mesaj Paneli <span class="sub">TFT bildirimi + titreşim + buzzer</span></h2>
          <form id="msgForm">
            <textarea id="msgText" maxlength="120" placeholder="ESP32 ekranına gönderilecek mesajı yazın..."></textarea>
            <div class="row between" style="margin-top:10px">
              <span class="hint">Mesaj anında ekranda pop-up olarak açılır. Motor 100 ms çalışır.</span>
              <button class="primary" type="submit" id="msgSend">Gönder</button>
            </div>
          </form>
        </article>

        <article class="card span4">
          <h2>Sarı LED</h2>
          <div class="row between">
            <label class="switch" style="margin:0">
              <input type="checkbox" id="ledToggle">
              <span class="track"></span>
              <span class="label">GPIO25 çıkışı</span>
            </label>
            <span class="bigvalue" id="ledPercent">0%</span>
          </div>
          <label for="ledRange">Parlaklık</label>
          <input type="range" id="ledRange" min="0" max="255" value="128" style="width:100%;accent-color:#ffd447">
          <div class="meter"><i id="ledMeter"></i></div>
          <p class="hint" id="ledEcoHint">Bu ayar GPIO25 LED çıkışıdır. TFT arka ışığı kartta doğrudan 3.3 V'a bağlıdır ve yazılımla kısılamaz.</p>
        </article>

        <article class="card span12">
          <h2>Güç Yönetimi <span class="sub">CPU 240 MHz &harr; 80 MHz</span></h2>
          <div class="row between">
            <div>
              <div class="bigvalue" id="powerMode">FULL</div>
              <div class="hint" id="powerDetail">CPU 240 MHz &middot; Wi-Fi tam güç</div>
            </div>
            <label class="switch">
              <input type="checkbox" id="ecoSwitch">
              <span class="track"></span>
              <span class="label">Low Power / ECO %25</span>
            </label>
          </div>
          <div class="notice" style="margin-top:12px">
            ECO modunda CPU 80 MHz'e düşer, Wi-Fi modem uykusu ve düşük TX gücü devreye girer,
            LED çıkışı %25'e ölçeklenir. Mesaj titreşimi ve buzzer bildirimleri çalışmaya devam eder.
          </div>
        </article>

        <article class="card span6">
          <h2>Hava Durumu <span class="sub">Open-Meteo · internet gerekir</span></h2>
          <label for="weatherCity">Şehir</label>
          <div class="row">
            <input id="weatherCity" maxlength="48" placeholder="Örn. Istanbul" style="flex:1">
            <button class="primary" id="weatherBtn" type="button">Göster</button>
          </div>
          <pre id="weatherResult" class="hint" style="white-space:pre-wrap;min-height:44px">Şehir girip hava durumunu sorgulayın.</pre>
        </article>

        <article class="card span6">
          <h2>Zamanlı Yapılacaklar <span class="sub">en fazla 4 görev</span></h2>
          <div class="row">
            <input id="todoMinutes" type="number" min="1" max="10080" value="10" aria-label="Dakika" style="width:92px">
            <input id="todoText" maxlength="35" placeholder="Ne yapacaksınız?" style="flex:1">
            <button class="primary" id="todoAdd" type="button">Ekle</button>
          </div>
          <div class="row between" style="margin-top:8px">
            <span class="hint" id="todoClock">Cihaz saati bekleniyor...</span>
            <button class="ghost" id="todoClear" type="button">Tümünü sil</button>
          </div>
          <div class="msglist" id="todoList"></div>
        </article>

        <article class="card span12">
          <div class="row between" style="margin-bottom:10px">
            <h2 style="margin:0">Son Mesajlar</h2>
            <button class="ghost" id="clearMsgs" type="button">Geçmişi temizle</button>
          </div>
          <div class="msglist" id="msgList"></div>
        </article>
      </div>
    </section>

    <section class="tab" id="tab-sdgames">
      <div class="grid">
        <article class="card span12">
          <h2>SD Karta Oyun Yükle <span class="sub">.gbc / .gb</span></h2>
          <p class="hint" style="margin-top:0">
            Dosyayı seçin; <b>.gbc</b> oyunları <b>/games/gbc/</b>, <b>.gb</b> oyunları
            <b>/games/gb/</b> klasörüne yazılır. Konsolda
            <b>RETRO GAMES &rarr; RETRO GO &rarr; GBC ROMS</b> veya
            <b>SETTINGS &rarr; ROM LIBRARY</b> altında görünür.
            Telefonun tarayıcısıyla da yükleyebilirsiniz; ROM akışı RAM'i doldurmadan doğrudan karta yazılır.
          </p>
          <input type="file" id="sdFile" accept=".gbc,.gb" style="margin-top:10px">
          <div class="row between" style="margin-top:12px">
            <span class="hint" id="sdUpStatus">Dosya seçilmedi.</span>
            <button class="primary" id="sdUploadBtn" type="button" disabled>Karta Yükle</button>
          </div>
          <div class="meter"><i id="sdUpMeter"></i></div>
        </article>

        <article class="card span12">
          <div class="row between" style="margin-bottom:10px">
            <h2 style="margin:0">Karttaki Oyunlar</h2>
            <button class="ghost" id="sdRefresh" type="button">Yenile</button>
          </div>
          <div class="msglist" id="sdList"></div>
        </article>
      </div>
    </section>

    <section class="tab" id="tab-books">
      <div class="grid">
        <article class="card span12">
          <h2>PDF Kitap Yükle <span class="sub">en fazla 8 MB</span></h2>
          <p class="hint" style="margin-top:0">
            PDF dosyası SD karttaki <b>/books</b> klasörüne kaydedilir.
            Konsolda ana menüden <b>E-READER</b> uygulamasını açın.
            Okuyucu metin tabanlı PDF sayfalarını gösterir; taranmış/görüntü PDF'lerinde metin çıkarılamaz.
          </p>
          <input type="file" id="bookFile" accept=".pdf,application/pdf" style="margin-top:10px">
          <div class="row between" style="margin-top:12px">
            <span class="hint" id="bookUpStatus">PDF seçilmedi.</span>
            <button class="primary" id="bookUploadBtn" type="button" disabled>Karta Yükle</button>
          </div>
          <div class="meter"><i id="bookUpMeter"></i></div>
        </article>
        <article class="card span12">
          <div class="row between" style="margin-bottom:10px">
            <h2 style="margin:0">Karttaki Kitaplar</h2>
            <button class="ghost" id="bookRefresh" type="button">Yenile</button>
          </div>
          <div class="msglist" id="bookList"></div>
        </article>
      </div>
    </section>

    <section class="tab" id="tab-developer">
      <div class="grid">
        <article class="card span5">
          <h2>Developer App / AI Terminal</h2>
          <label for="provider">Sağlayıcı</label>
          <select id="provider">
            <option value="groq">Groq &mdash; api.groq.com</option>
            <option value="openrouter">OpenRouter &mdash; openrouter.ai</option>
          </select>
          <label for="apiKey">API Key <span class="small">(yalnızca RAM'de tutulur)</span></label>
          <input type="password" id="apiKey" autocomplete="off" placeholder="gsk_... veya sk-or-v1-...">
          <label for="model">Model</label>
          <input type="text" id="model" value="llama-3.3-70b-versatile">
          <label for="prompt">Prompt</label>
          <textarea id="prompt" maxlength="1200" placeholder="ESP32 hakkında kısa bir soru sorun..."></textarea>
          <div class="row between" style="margin-top:11px">
            <span class="hint">Yanıt TFT ekranında kaydırılabilir ve SD karta kaydedilir.</span>
            <button class="primary" id="runAi" type="button">AI'ya Gönder</button>
          </div>
        </article>

        <article class="card span7">
          <div class="aihead">
            <h2 style="margin:0">AI Yanıtı</h2>
            <span class="badge" id="aiBadge">HAZIR</span>
          </div>
          <div class="hint" id="aiMeta" style="margin-top:6px">Henüz istek gönderilmedi.</div>
          <pre class="response" id="aiResponse">AI yanıtı burada görünecek.</pre>
        </article>

        <article class="card span12">
          <h2>SD Log</h2>
          <div class="kv">
            <span class="k">Kayıt dosyası</span><span class="v mono">/ai_logs.txt</span>
            <span class="k">Rotasyon</span><span class="v">256 KB üzerinde /ai_logs.old</span>
            <span class="k">Son HTTP kodu</span><span class="v" id="lastHttp">-</span>
          </div>
        </article>
      </div>
    </section>

    <section class="tab" id="tab-network">
      <div class="grid">
        <article class="card span5">
          <h2>Access Point</h2>
          <div class="kv">
            <span class="k">SSID</span><span class="v mono" id="apSsid">ESP32_Console_Hub</span>
            <span class="k">Şifre</span><span class="v mono">Başlangıçta Seri Monitör'de gösterilir</span>
            <span class="k">IP</span><span class="v mono" id="apIp">192.168.4.1</span>
          </div>
          <p class="hint" style="margin-top:12px">AP her zaman açıktır. Telefon veya bilgisayarı bu ağa bağlayıp
          <b>http://192.168.4.1</b> adresini açın.</p>
        </article>

        <article class="card span7">
          <h2>Station (İnternet)</h2>
          <div class="kv">
            <span class="k">Durum</span><span class="v" id="staState">-</span>
            <span class="k">IP / RSSI</span><span class="v mono" id="staIp">-</span>
          </div>
          <form id="netForm" style="margin-top:8px">
            <label for="ssid">Wi-Fi SSID</label>
            <input type="text" id="ssid" maxlength="32" autocomplete="off" placeholder="Ev / ofis ağı">
            <label for="password">Wi-Fi Şifresi</label>
            <input type="password" id="password" maxlength="64" autocomplete="off" placeholder="Açık ağ için boş bırakın">
            <div class="row between" style="margin-top:11px">
              <button class="ghost" id="forgetWifi" type="button">Kayıtlı ağı unut</button>
              <button class="primary" type="submit">Bağlan ve kaydet</button>
            </div>
          </form>
          <div class="hint" id="savedWifiList" style="margin-top:10px">Kayıtlı ağ yok.</div>
          <p class="hint" style="margin-top:10px">En son eklenen ağa önce bağlanır; bağlanamazsa kayıtlı diğer ağlar denenir. AI HTTPS istekleri için STA bağlantısı gerekir. AP + STA aynı anda çalışır.</p>
        </article>
      </div>
    </section>

    <section class="tab" id="tab-system">
      <div class="grid">
        <article class="card span6">
          <h2>Donanım Durumu</h2>
          <div class="kv">
            <span class="k">Firmware</span><span class="v" id="sysFw">7.1.0</span>
            <span class="k">CPU</span><span class="v" id="sysCpu">-</span>
            <span class="k">Boş heap</span><span class="v" id="sysHeap">-</span>
            <span class="k">Minimum heap</span><span class="v" id="sysMinHeap">-</span>
            <span class="k">SD kart</span><span class="v" id="sysSd">-</span>
            <span class="k">SD alan</span><span class="v" id="sysSdSpace">-</span>
            <span class="k">Uptime</span><span class="v mono" id="sysUptime">-</span>
            <span class="k">Snake rekoru</span><span class="v" id="sysHigh">-</span>
            <span class="k">Joystick</span><span class="v" id="sysJoy">-</span>
            <span class="k">GB / GBC</span><span class="v">Peanut-GB CGB (renkli)</span>
            <span class="k">GBC klasörü</span><span class="v mono">/games/gbc</span>
          </div>
        </article>

        <article class="card span6">
          <h2>Sistem İşlemleri</h2>
          <div class="row">
            <button class="ghost" id="refreshBtn" type="button">Durumu yenile</button>
            <button class="danger" id="rebootBtn" type="button">ESP32'yi yeniden başlat</button>
          </div>
          <p class="hint" style="margin-top:12px">Yeniden başlatma mevcut ayarları ve kayıtlı Wi-Fi bilgisini korur.</p>
          <div class="notice" style="margin-top:14px">
            Boot kararlılığı: GPIO16 (TFT CS) ve GPIO5 (SD CS) yazılım tarafından
            ilk anda HIGH sürülür. GPIO5 strapping pini olduğu için donanımda
            10K pull-up kullanılması önerilir.
          </div>
        </article>
      </div>
    </section>

    <section class="tab" id="tab-inputs">
      <div class="grid">
        <article class="card span6">
          <h2>Fiziksel Buton Durumu <span class="sub">Canlı GPIO Okuması</span></h2>
          <p class="hint">Butonlara bastığınızda ilgili kutucuk anında parlar ve durum değişir.</p>
          <div style="display:grid;grid-template-columns:1fr 1fr 1fr;gap:12px;margin:18px 0;">
            <div id="cardS1" style="border:1px solid var(--line);border-radius:12px;padding:16px 10px;text-align:center;background:#091422;transition:all .12s;">
              <div style="font-size:11px;color:var(--muted);text-transform:uppercase;">Buton 1 (S1)</div>
              <div style="font-size:17px;font-weight:800;margin:6px 0;" id="badgeS1">GPIO33</div>
              <div id="stateS1" style="font-size:11px;padding:4px 6px;border-radius:99px;background:#132338;color:var(--muted);font-weight:600;">AÇIK (HIGH)</div>
            </div>
            <div id="cardS2" style="border:1px solid var(--line);border-radius:12px;padding:16px 10px;text-align:center;background:#091422;transition:all .12s;">
              <div style="font-size:11px;color:var(--muted);text-transform:uppercase;">Buton 2 (S2)</div>
              <div style="font-size:17px;font-weight:800;margin:6px 0;" id="badgeS2">GPIO14</div>
              <div id="stateS2" style="font-size:11px;padding:4px 6px;border-radius:99px;background:#132338;color:var(--muted);font-weight:600;">AÇIK (HIGH)</div>
            </div>
            <div id="cardSW" style="border:1px solid var(--line);border-radius:12px;padding:16px 10px;text-align:center;background:#091422;transition:all .12s;">
              <div style="font-size:11px;color:var(--muted);text-transform:uppercase;">Stik Tık (SW)</div>
              <div style="font-size:17px;font-weight:800;margin:6px 0;" id="badgeSW">GPIO32</div>
              <div id="stateSW" style="font-size:11px;padding:4px 6px;border-radius:99px;background:#132338;color:var(--muted);font-weight:600;">AÇIK (HIGH)</div>
            </div>
          </div>
          <div class="row" style="margin-top:14px;">
            <button class="ghost" id="testBeepBtn" type="button" style="width:100%;">🔊 Buzzer Testi (100ms Bip Sesi)</button>
          </div>
        </article>

        <article class="card span6">
          <h2>Analog Joystick (XY) <span class="sub">VRx: GPIO34 &middot; VRy: GPIO35</span></h2>
          <div style="display:flex;gap:20px;align-items:center;flex-wrap:wrap;margin:12px 0;">
            <div style="position:relative;width:150px;height:150px;border-radius:50%;background:#091422;border:2px solid var(--line);display:grid;place-items:center;box-shadow:inset 0 0 20px rgba(0,0,0,.5);margin:0 auto;flex-shrink:0;">
              <div style="position:absolute;width:100%;height:1px;background:rgba(30,54,80,.8);"></div>
              <div style="position:absolute;height:100%;width:1px;background:rgba(30,54,80,.8);"></div>
              <span id="dUp" style="position:absolute;top:6px;font-size:11px;font-weight:bold;color:var(--muted);">▲</span>
              <span id="dDn" style="position:absolute;bottom:6px;font-size:11px;font-weight:bold;color:var(--muted);">▼</span>
              <span id="dLt" style="position:absolute;left:8px;font-size:11px;font-weight:bold;color:var(--muted);">◀</span>
              <span id="dRt" style="position:absolute;right:8px;font-size:11px;font-weight:bold;color:var(--muted);">▶</span>
              <div id="joyDot" style="position:absolute;width:24px;height:24px;border-radius:50%;background:linear-gradient(135deg,var(--cyan),#087cff);box-shadow:0 0 16px var(--cyan);top:63px;left:63px;transition:all 50ms ease-out;pointer-events:none;"></div>
            </div>

            <div style="flex:1;min-width:160px;" class="kv">
              <span class="k">Algılanan Yön</span><span class="v mono" id="liveJoyDir" style="font-weight:bold;color:var(--cyan);font-size:15px;">CENTER</span>
              <span class="k">X (VRx ADC)</span><span class="v mono" id="liveJoyX">2048 (0%)</span>
              <span class="k">Y (VRy ADC)</span><span class="v mono" id="liveJoyY">2048 (0%)</span>
              <span class="k">Kalibrasyon</span><span class="v" id="liveJoyCal">-</span>
              <span class="k">Kayıtlı Merkez</span><span class="v mono" id="liveJoyCenter">-</span>
            </div>
          </div>
          <div class="row" style="margin-top:14px;">
            <button class="primary" id="calCenterBtn" type="button" style="width:100%;">🎯 Mevcut Konumu Merkez Olarak Kaydet</button>
          </div>
        </article>
      </div>
    </section>

    <section class="tab" id="tab-oyunlar">
      <div class="grid">
        <article class="card span12">
          <div style="display:flex;align-items:center;gap:16px;flex-wrap:wrap;margin-bottom:18px;">
            <h2 style="margin:0">🎮 SD Kart Oyunları <span class="sub">/games/gb · /games/gbc</span></h2>
            <input id="gameSearch" type="search" placeholder="Oyun ara..." style="flex:1;min-width:160px;max-width:320px;padding:8px 14px;border-radius:10px;border:1px solid var(--line);background:#091422;color:var(--text);font-size:13px;outline:none;">
            <span id="gameCount" style="font-size:12px;color:var(--muted);">100 oyun</span>
          </div>
          <p class="hint" style="margin-bottom:16px;">Karttaki Game Boy ve Game Boy Color oyunları. Yeni oyun eklemek için <b>SD Karta Oyun Yükle</b> bölümünü kullanın. Oyuna tıklayın → <b>Cihazda Başlat</b>.</p>
          <div id="gameSelectedInfo" style="display:none;background:rgba(0,229,255,.08);border:1px solid var(--cyan);border-radius:12px;padding:14px 18px;margin-bottom:16px;display:flex;align-items:center;gap:16px;flex-wrap:wrap;">
            <div style="flex:1;">
              <div style="font-size:11px;color:var(--muted);text-transform:uppercase;margin-bottom:4px;">Seçili Oyun</div>
              <div id="selGameName" style="font-size:17px;font-weight:800;color:var(--cyan);">-</div>
              <div id="selGameKind" style="font-size:11px;color:var(--muted);margin-top:4px;"></div>
            </div>
            <button id="launchGameBtn" class="primary" type="button" style="padding:10px 24px;font-size:14px;">▶ Cihazda Başlat</button>
          </div>
          <div id="gameGrid" style="display:grid;grid-template-columns:repeat(auto-fill,minmax(148px,1fr));gap:8px;"></div>
        </article>
      </div>
    </section>
  </main>

  <footer class="foot">ESP32 Console Hub &middot; AP 192.168.4.1 &middot; TFT 160x128 &middot; Groq / OpenRouter</footer>
</div>
<div id="toast"></div>

<script>
const $ = (id) => document.getElementById(id);
const defaultModels = {
  groq: "llama-3.3-70b-versatile",
  openrouter: "openai/gpt-4o-mini"
};
let toastTimer = 0;
let aiRunning = false;

  const toast = (message, isError) => {
  const el = $("toast");
  el.textContent = message;
  el.className = "show" + (isError ? " err" : "");
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => { el.className = ""; }, 3200);
}

  const api = async (path, data) => {
  const options = { method: data ? "POST" : "GET", headers: {} };
  if (data) {
    options.headers["Content-Type"] = "application/json";
    options.body = JSON.stringify(data);
  }
  const response = await fetch(path, options);
  const text = await response.text();
  let json = {};
  try { json = text ? JSON.parse(text) : {}; } catch (_) {}
  if (!response.ok || json.ok === false) {
    throw new Error(json.error || ("HTTP " + response.status));
  }
  return json;
}

  let inputPollTimer = null;
  const pollInputs = async () => {
    try {
      const data = await api("/api/inputs");
      const c1 = $("cardS1"), s1 = $("stateS1");
      if (c1 && s1) {
        if (data.s1) {
          c1.style.borderColor = "var(--green)";
          c1.style.background = "rgba(69,255,154,.18)";
          s1.style.background = "var(--green)";
          s1.style.color = "#001018";
          s1.textContent = "BASILI (LOW)";
        } else {
          c1.style.borderColor = "var(--line)";
          c1.style.background = "#091422";
          s1.style.background = "#132338";
          s1.style.color = "var(--muted)";
          s1.textContent = "AÇIK (HIGH)";
        }
      }
      const c2 = $("cardS2"), s2 = $("stateS2");
      if (c2 && s2) {
        if (data.s2) {
          c2.style.borderColor = "var(--cyan)";
          c2.style.background = "rgba(41,231,255,.18)";
          s2.style.background = "var(--cyan)";
          s2.style.color = "#001018";
          s2.textContent = "BASILI (LOW)";
        } else {
          c2.style.borderColor = "var(--line)";
          c2.style.background = "#091422";
          s2.style.background = "#132338";
          s2.style.color = "var(--muted)";
          s2.textContent = "AÇIK (HIGH)";
        }
      }
      const cW = $("cardSW"), sW = $("stateSW");
      if (cW && sW) {
        if (data.sw) {
          cW.style.borderColor = "var(--violet)";
          cW.style.background = "rgba(155,140,255,.25)";
          sW.style.background = "var(--violet)";
          sW.style.color = "#001018";
          sW.textContent = "TIKLANDI (LOW)";
        } else {
          cW.style.borderColor = "var(--line)";
          cW.style.background = "#091422";
          sW.style.background = "#132338";
          sW.style.color = "var(--muted)";
          sW.textContent = "AÇIK (HIGH)";
        }
      }
      if ($("joyDot")) {
        const radius = 50;
        const px = 63 + (data.pct_x / 100) * radius;
        const py = 63 + (data.pct_y / 100) * radius;
        $("joyDot").style.left = Math.round(px) + "px";
        $("joyDot").style.top = Math.round(py) + "px";
      }
      if ($("liveJoyDir")) $("liveJoyDir").textContent = data.dir || "CENTER";
      if ($("liveJoyX")) $("liveJoyX").textContent = data.raw_x + " (" + data.pct_x + "%)";
      if ($("liveJoyY")) $("liveJoyY").textContent = data.raw_y + " (" + data.pct_y + "%)";
      if ($("liveJoyCal")) {
        $("liveJoyCal").textContent = data.cal ? "Kalibre" : "Varsayılan";
        $("liveJoyCal").style.color = data.cal ? "var(--green)" : "var(--yellow)";
      }
      if ($("liveJoyCenter")) $("liveJoyCenter").textContent = data.cen_x + " / " + data.cen_y;
      if ($("dUp")) $("dUp").style.color = (data.dir === "UP") ? "var(--cyan)" : "var(--muted)";
      if ($("dDn")) $("dDn").style.color = (data.dir === "DOWN") ? "var(--cyan)" : "var(--muted)";
      if ($("dLt")) $("dLt").style.color = (data.dir === "LEFT") ? "var(--cyan)" : "var(--muted)";
      if ($("dRt")) $("dRt").style.color = (data.dir === "RIGHT") ? "var(--cyan)" : "var(--muted)";
    } catch (_) {}
  };

  const updateInputPolling = () => {
    const isInputs = $("tab-inputs") && $("tab-inputs").classList.contains("active");
    clearInterval(inputPollTimer);
    if (isInputs) {
      pollInputs();
      inputPollTimer = setInterval(pollInputs, 120);
    } else {
      inputPollTimer = setInterval(pollInputs, 2000);
    }
  };

  const setTab = (name) => {
  document.querySelectorAll(".tabbtn").forEach(btn => {
    btn.classList.toggle("active", btn.dataset.tab === name);
  });
  document.querySelectorAll(".tab").forEach(panel => {
    panel.classList.toggle("active", panel.id === "tab-" + name);
  });
  updateInputPolling();
}

document.querySelectorAll(".tabbtn").forEach(btn => {
  btn.addEventListener("click", () => {
    setTab(btn.dataset.tab);
    if (btn.dataset.tab === "sdgames" && typeof loadSdList === "function") loadSdList();
  });
});

  const ageText = (ms) => {
  const sec = Math.max(0, Math.floor(ms / 1000));
  if (sec < 5) return "az önce";
  if (sec < 60) return sec + " sn önce";
  const min = Math.floor(sec / 60);
  if (min < 60) return min + " dk önce";
  const hour = Math.floor(min / 60);
  return hour + " saat önce";
}

  const renderMessages = (messages) => {
  const list = $("msgList");
  list.innerHTML = "";
  if (!messages || messages.length === 0) {
    const empty = document.createElement("div");
    empty.className = "empty";
    empty.textContent = "Henüz mesaj yok. Yukarıdaki panelden ilk mesajı gönderin.";
    list.appendChild(empty);
    return;
  }
  messages.forEach((msg, index) => {
    const item = document.createElement("div");
    item.className = "msg";
    const text = document.createElement("div");
    text.className = "txt";
    text.textContent = msg.text;
    const meta = document.createElement("div");
    meta.className = "meta";
    meta.textContent = "#" + (index + 1) + " · " + ageText(msg.age_ms);
    item.appendChild(text);
    item.appendChild(meta);
    list.appendChild(item);
  });
}

  const applyStatus = (status) => {
  $("chipWifi").innerHTML = "Wi-Fi: <b>" + (status.wifi_connected ? "STA + AP" : "AP") + "</b>";
  $("chipMode").innerHTML = "Mode: <b>" + (status.eco ? "ECO 25%" : "FULL") + "</b>";
  $("chipSd").innerHTML = "SD: <b>" + (status.sd ? "OK" : "YOK") + "</b>";
  $("chipHeap").innerHTML = "Heap: <b>" + Math.round(status.heap / 1024) + " KB</b>";
  $("chipWifi").className = "chip " + (status.wifi_connected ? "ok" : "");
  $("chipMode").className = "chip " + (status.eco ? "warn" : "ok");
  $("chipSd").className = "chip " + (status.sd ? "ok" : "warn");

  if (document.activeElement !== $("ledToggle")) $("ledToggle").checked = !!status.led;
  if (document.activeElement !== $("ledRange")) $("ledRange").value = status.brightness;
  $("ledPercent").textContent = Math.round(status.brightness / 2.55) + "%";
  $("ledMeter").style.width = Math.round(status.brightness / 2.55) + "%";
  $("ledEcoHint").textContent = status.eco
    ? "ECO aktif: gerçek LED çıkışı ayarlanan değerin %25'i."
    : "ECO modunda çıkış otomatik olarak %25'e ölçeklenir.";
  if (document.activeElement !== $("ecoSwitch")) $("ecoSwitch").checked = !!status.eco;
  $("powerMode").textContent = status.eco ? "ECO 25%" : "FULL 100%";
  $("powerDetail").textContent = "CPU " + status.cpu_mhz + " MHz · " + (status.eco ? "Wi-Fi modem sleep + düşük TX" : "Wi-Fi tam güç");

  $("apSsid").textContent = status.ap_ssid || "ESP32_Console_Hub";
  $("apIp").textContent = status.ap_ip || "192.168.4.1";
  $("staState").textContent = status.wifi_connected ? "Bağlı" : (status.sta_ssid ? "Bağlanıyor / çevrimdışı" : "Yapılandırılmadı");
  $("staIp").textContent = status.wifi_connected ? (status.sta_ip + " · " + status.rssi + " dBm") : (status.sta_ssid || "-");
  const savedWifiList = $("savedWifiList");
  if (savedWifiList) {
    const networks = status.saved_wifi || [];
    savedWifiList.textContent = networks.length
      ? "Kayıtlı ağlar: " + networks.join(", ")
      : "Kayıtlı ağ yok.";
  }

  $("sysFw").textContent = status.fw || "7.1.0";
  $("sysCpu").textContent = status.cpu_mhz + " MHz";
  $("sysHeap").textContent = Math.round(status.heap / 1024) + " KB";
  $("sysMinHeap").textContent = Math.round(status.min_heap / 1024) + " KB";
  $("sysSd").textContent = status.sd ? "Bağlı" : "Bulunamadı";
  $("sysSdSpace").textContent = status.sd
    ? (Math.round(status.sd_used / 1048576) + " MB / " + Math.round(status.sd_total / 1048576) + " MB")
    : "-";
  $("sysUptime").textContent = status.uptime_text || "-";
  $("sysHigh").textContent = status.high_score || 0;
  $("sysJoy").textContent = status.joy_cal
    ? ("Kalibre " + (status.joy_center || ""))
    : "Varsayılan";

  $("lastHttp").textContent = status.last_http || "-";
  renderMessages(status.messages || []);
}

  const refreshStatus = async () => {
  if (document.hidden) return;
  try {
    const status = await api("/api/status");
    applyStatus(status);
  } catch (error) {
    $("chipWifi").innerHTML = "Wi-Fi: <b>bağlantı yok</b>";
    $("chipWifi").className = "chip warn";
  }
}

$("msgForm").addEventListener("submit", async (event) => {
  event.preventDefault();
  const text = $("msgText").value.trim();
  if (!text) { toast("Mesaj boş olamaz.", true); return; }
  const button = $("msgSend");
  button.disabled = true;
  try {
    await api("/api/message", { text });
    $("msgText").value = "";
    toast("Mesaj ESP32 ekranına gönderildi.");
    await refreshStatus();
  } catch (error) {
    toast(error.message, true);
  } finally {
    button.disabled = false;
  }
});

const refreshTodos = async () => {
  const list = $("todoList");
  if (!list) return;
  try {
    const data = await api("/api/todos");
    list.replaceChildren();
    const allTodosPersistent = data.todos.every((todo) => todo.persistent);
    $("todoClock").textContent = data.clock_synced
      ? "Internet saati eşitlendi."
      : (allTodosPersistent
        ? "Kayıtlı görevler internet saati eşitlenince devam eder."
        : "Saat eşitlenmedi; cihaz kapanırsa sayaç durur.");
    if (!data.todos.length) {
      const empty = document.createElement("div");
      empty.className = "empty";
      empty.textContent = "Zamanlanmış görev yok.";
      list.appendChild(empty);
      return;
    }
    data.todos.forEach((todo) => {
      const row = document.createElement("div");
      row.className = "msg";
      const text = document.createElement("div");
      text.className = "txt";
      text.textContent = todo.text;
      const meta = document.createElement("div");
      meta.className = "meta";
      meta.textContent = todo.remaining_seconds == null
        ? "Saat eşitlenmesi bekleniyor"
        : Math.floor(todo.remaining_seconds / 60) + " dk " +
          (todo.remaining_seconds % 60) + " sn kaldı";
      row.append(text, meta);
      list.appendChild(row);
    });
  } catch (error) {
    $("todoClock").textContent = "Görev listesi alınamadı: " + error.message;
  }
}

$("weatherBtn").addEventListener("click", async () => {
  const button = $("weatherBtn");
  button.disabled = true;
  $("weatherResult").textContent = "Hava durumu alınıyor...";
  try {
    const result = await api("/api/weather", { city: $("weatherCity").value.trim() });
    $("weatherCity").value = result.city;
    $("weatherResult").textContent = result.report;
  } catch (error) {
    $("weatherResult").textContent = error.message;
    toast(error.message, true);
  } finally {
    button.disabled = false;
  }
});

$("todoAdd").addEventListener("click", async () => {
  const minutes = Number($("todoMinutes").value);
  const text = $("todoText").value.trim();
  if (!Number.isInteger(minutes) || minutes < 1 || minutes > 10080 ||
      !text || text.length > 35) {
    toast("1-10080 dakika ve 1-35 karakter görev girin.", true);
    return;
  }
  try {
    const result = await api("/api/todos", { minutes, text });
    $("todoText").value = "";
    toast(result.persistent
      ? "Görev kaydedildi; internet saatiyle yeniden başlatmada da korunur."
      : "Görev kaydedildi; cihaz kapanırsa zamanlayıcı devam edemez.");
    await refreshTodos();
  } catch (error) {
    toast(error.message, true);
  }
});

$("todoClear").addEventListener("click", async () => {
  if (!confirm("Zamanlanmış tüm görevler silinsin mi?")) return;
  try {
    await api("/api/todos", { action: "clear" });
    await refreshTodos();
    toast("Tüm zamanlanmış görevler silindi.");
  } catch (error) {
    toast(error.message, true);
  }
});

api("/api/weather").then((result) => {
  if (result.city) $("weatherCity").value = result.city;
}).catch((error) => {
  $("weatherResult").textContent = "Kaydedilmiş şehir alınamadı: " + error.message;
});
refreshTodos();
setInterval(refreshTodos, 15000);

  const updateLed = async () => {
  try {
    await api("/api/led", {
      on: $("ledToggle").checked,
      brightness: Number($("ledRange").value)
    });
    await refreshStatus();
  } catch (error) {
    toast(error.message, true);
  }
}

$("ledToggle").addEventListener("change", updateLed);
$("ledRange").addEventListener("input", () => {
  $("ledPercent").textContent = Math.round(Number($("ledRange").value) / 2.55) + "%";
  $("ledMeter").style.width = Math.round(Number($("ledRange").value) / 2.55) + "%";
});
$("ledRange").addEventListener("change", updateLed);

$("ecoSwitch").addEventListener("change", async () => {
  try {
    const result = await api("/api/power", { eco: $("ecoSwitch").checked });
    toast(result.eco ? "ECO %25 modu aktif." : "Tam güç modu aktif.");
    await refreshStatus();
  } catch (error) {
    toast(error.message, true);
    await refreshStatus();
  }
});

$("clearMsgs").addEventListener("click", async () => {
  try {
    await api("/api/messages/clear", {});
    toast("Mesaj geçmişi temizlendi.");
    await refreshStatus();
  } catch (error) {
    toast(error.message, true);
  }
});

$("provider").addEventListener("change", () => {
  $("model").value = defaultModels[$("provider").value];
});

$("runAi").addEventListener("click", async () => {
  if (aiRunning) return;
  const key = $("apiKey").value.trim();
  const prompt = $("prompt").value.trim();
  if (!key) { toast("API key gerekli.", true); return; }
  if (!prompt) { toast("Prompt gerekli.", true); return; }

  aiRunning = true;
  $("runAi").disabled = true;
  $("aiBadge").textContent = "ÇALIŞIYOR";
  $("aiBadge").className = "badge";
  $("aiResponse").textContent = "HTTPS isteği gönderiliyor...\nBu işlem 25 saniye kadar sürebilir.";
  $("aiMeta").textContent = $("provider").value.toUpperCase() + " · " + $("model").value;

  try {
    const result = await api("/api/ai", {
      provider: $("provider").value,
      key,
      prompt,
      model: $("model").value.trim()
    });
    $("aiResponse").textContent = result.response;
    $("aiMeta").textContent = result.provider.toUpperCase() + " · " + result.model + " · HTTP " + result.http_code + (result.logged ? " · SD'ye kaydedildi" : " · SD kaydı yok");
    $("aiBadge").textContent = "BAŞARILI";
    $("aiBadge").className = "badge ok";
    $("lastHttp").textContent = result.http_code;
    toast("AI yanıtı alındı.");
  } catch (error) {
    $("aiResponse").textContent = "HATA:\n" + error.message;
    $("aiBadge").textContent = "HATA";
    $("aiBadge").className = "badge err";
    toast(error.message, true);
  } finally {
    aiRunning = false;
    $("runAi").disabled = false;
    refreshStatus();
  }
});

  const loadLastAi = async () => {
  try {
    const result = await api("/api/ai/last");
    if (result.response) {
      $("aiResponse").textContent = result.response;
      $("aiMeta").textContent = (result.provider || "AI") + " · " + (result.model || "-") + " · HTTP " + (result.http_code || "-");
      $("aiBadge").textContent = result.has_response ? "SON YANIT" : "HATA";
      $("aiBadge").className = "badge " + (result.has_response ? "ok" : "err");
    }
  } catch (_) {}
}

$("netForm").addEventListener("submit", async (event) => {
  event.preventDefault();
  const ssid = $("ssid").value.trim();
  if (!ssid) { toast("SSID gerekli.", true); return; }
  try {
    await api("/api/network", {
      action: "connect",
      ssid,
      password: $("password").value
    });
    toast("Bağlantı başlatıldı. Birkaç saniye içinde kontrol edin.");
    setTimeout(refreshStatus, 2500);
  } catch (error) {
    toast(error.message, true);
  }
});

$("forgetWifi").addEventListener("click", async () => {
  try {
    await api("/api/network", { action: "forget" });
    toast("Tüm kayıtlı Wi-Fi ağları silindi.");
    $("password").value = "";
    await refreshStatus();
  } catch (error) {
    toast(error.message, true);
  }
});

$("refreshBtn").addEventListener("click", async () => {
  await refreshStatus();
  toast("Durum güncellendi.");
});

$("rebootBtn").addEventListener("click", async () => {
  if (!confirm("ESP32 yeniden başlatılsın mı?")) return;
  try {
    await api("/api/reboot", {});
    toast("Yeniden başlatma komutu gönderildi.");
  } catch (error) {
    toast(error.message, true);
  }
});

// --- SD game upload -------------------------------------------------------
const sdFile = $("sdFile");
const sdBtn = $("sdUploadBtn");
const sdStatus = $("sdUpStatus");
const sdMeter = $("sdUpMeter");

if (sdFile) {
  sdFile.addEventListener("change", () => {
    const f = sdFile.files && sdFile.files[0];
    sdBtn.disabled = !f;
    sdStatus.textContent = f
      ? (f.name + " · " + (f.size / 1048576).toFixed(2) + " MB")
      : "Dosya seçilmedi.";
  });
}

if (sdBtn) {
  sdBtn.addEventListener("click", async () => {
    const f = sdFile.files && sdFile.files[0];
    if (!f) return;
    if (f.size > 8388608) {
      toast("ROM dosyası 8 MB sınırını aşıyor.", true);
      return;
    }
    if (f.size < 32768 || f.size % 16384 !== 0) {
      toast("ROM boyutu 32 KB veya 16 KB katı olmalıdır.", true);
      return;
    }
    sdBtn.disabled = true;
    sdStatus.textContent = "Yükleniyor...";
    sdMeter.style.width = "0%";

    try {
      const form = new FormData();
      form.append("rom", f, f.name);
      const result = await new Promise((resolve, reject) => {
        const request = new XMLHttpRequest();
        request.open("POST", "/api/sd/upload");
        request.upload.onprogress = (event) => {
          if (!event.lengthComputable) return;
          const percent = Math.round((event.loaded / event.total) * 100);
          sdMeter.style.width = percent + "%";
          sdStatus.textContent = "Yükleniyor: " + percent + "% · " +
            Math.round(event.loaded / 1024) + " / " +
            Math.round(event.total / 1024) + " KB";
        };
        request.onerror = () => reject(new Error("Ağ hatası; ROM yüklemesi kesildi."));
        request.onload = () => {
          let json = {};
          try { json = JSON.parse(request.responseText); } catch (_) {}
          if (request.status < 200 || request.status >= 300 || json.ok === false) {
            reject(new Error(json.error || ("HTTP " + request.status)));
            return;
          }
          resolve(json);
        };
        request.send(form);
      });
      if (!result.complete || result.bytes !== f.size) {
        throw new Error("ROM yüklemesi tamamlanmadı veya boyut doğrulanamadı.");
      }
      sdStatus.textContent = "Kaydedildi: " + result.file + " (" +
        Math.round(result.bytes / 1024) + " KB)";
      toast("Oyun karta yüklendi.");
      loadSdList();
    } catch (e) {
      sdMeter.style.width = "0%";
      sdStatus.textContent = "Hata: " + e.message;
      toast(e.message, true);
    } finally {
      sdBtn.disabled = false;
    }
  });
}

const loadSdList = async () => {
  const box = $("sdList");
  if (!box) return;
  try {
    const res = await api("/api/sd/list");
    box.innerHTML = "";
    if (!res.sd) {
      box.innerHTML = '<div class="empty">SD kart takılı değil.</div>';
      return;
    }
    if (!res.files || res.files.length === 0) {
      box.innerHTML = '<div class="empty">Kartta oyun dosyası yok. Yukarıdan yükleyin.</div>';
      return;
    }
    res.files.forEach((f, i) => {
      const item = document.createElement("div");
      item.className = "msg";
      const tag = f.gbc ? "GBC" : "GB";
      item.innerHTML = '<div class="txt">' + (i + 1) + ". " + f.name +
        '</div><div class="meta">' + tag + " · " +
        (f.size / 1024).toFixed(0) + " KB · " + f.path + "</div>";
      box.appendChild(item);
    });
  } catch (e) {
    box.innerHTML = '<div class="empty">Liste alınamadı: ' + e.message + "</div>";
  }
};

const sdRefreshBtn = $("sdRefresh");
if (sdRefreshBtn) sdRefreshBtn.addEventListener("click", loadSdList);

const bookFile = $("bookFile");
const bookBtn = $("bookUploadBtn");
const bookStatus = $("bookUpStatus");
const bookMeter = $("bookUpMeter");
if (bookFile) {
  bookFile.addEventListener("change", () => {
    const f = bookFile.files && bookFile.files[0];
    bookBtn.disabled = !f;
    bookStatus.textContent = f
      ? (f.name + " · " + (f.size / 1048576).toFixed(2) + " MB")
      : "PDF seçilmedi.";
  });
}

if (bookBtn) {
  bookBtn.addEventListener("click", async () => {
    const f = bookFile.files && bookFile.files[0];
    if (!f) return;
    if (f.size > 8388608) {
      toast("PDF dosyası 8 MB sınırını aşıyor.", true);
      return;
    }
    if (f.size < 16 || !f.name.toLowerCase().endsWith(".pdf")) {
      toast("Geçerli bir .pdf dosyası seçin.", true);
      return;
    }
    bookBtn.disabled = true;
    bookStatus.textContent = "Yükleniyor...";
    bookMeter.style.width = "0%";
    try {
      const form = new FormData();
      form.append("book", f, f.name);
      const result = await new Promise((resolve, reject) => {
        const request = new XMLHttpRequest();
        request.open("POST", "/api/books/upload");
        request.upload.onprogress = (event) => {
          if (!event.lengthComputable) return;
          const percent = Math.round(event.loaded * 100 / event.total);
          bookMeter.style.width = percent + "%";
          bookStatus.textContent = "Yükleniyor: " + percent + "%";
        };
        request.onerror = () => reject(new Error("Ağ hatası; PDF aktarımı kesildi."));
        request.onload = () => {
          let json = {};
          try { json = JSON.parse(request.responseText); } catch (_) {}
          if (request.status < 200 || request.status >= 300 || json.ok === false) {
            reject(new Error(json.error || ("HTTP " + request.status)));
            return;
          }
          resolve(json);
        };
        request.send(form);
      });
      if (!result.complete || result.bytes !== f.size) {
        throw new Error("PDF aktarımı tamamlanmadı veya boyutu doğrulanamadı.");
      }
      bookStatus.textContent = "Kaydedildi: " + result.file;
      toast("PDF kitap karta yüklendi.");
      loadBooksList();
    } catch (error) {
      bookMeter.style.width = "0%";
      bookStatus.textContent = "Hata: " + error.message;
      toast(error.message, true);
    } finally {
      bookBtn.disabled = false;
    }
  });
}

const loadBooksList = async () => {
  const box = $("bookList");
  if (!box) return;
  try {
    const res = await api("/api/books/list");
    box.innerHTML = "";
    if (!res.sd) {
      box.innerHTML = '<div class="empty">SD kart bağlı değil.</div>';
      return;
    }
    if (!res.files || !res.files.length) {
      box.innerHTML = '<div class="empty">Kitap bulunamadı. Yukarıdan PDF yükleyin.</div>';
      return;
    }
    res.files.forEach((file, index) => {
      const item = document.createElement("div");
      item.className = "msg";
      const title = document.createElement("div");
      title.className = "txt";
      title.textContent = (index + 1) + ". " + file.name;
      const meta = document.createElement("div");
      meta.className = "meta";
      meta.textContent = (file.size / 1024).toFixed(0) + " KB · " + file.path;
      item.append(title, meta);
      box.appendChild(item);
    });
  } catch (error) {
    box.innerHTML = '<div class="empty">Kitap listesi alınamadı: ' +
      error.message + "</div>";
  }
};

const bookRefreshBtn = $("bookRefresh");
if (bookRefreshBtn) bookRefreshBtn.addEventListener("click", loadBooksList);
loadBooksList();

setInterval(refreshStatus, 3000);

// ---------------------------------------------------------------------------
// OYUNLAR SEKMESI
// ---------------------------------------------------------------------------
const templateTR = {
  "PADDLE":"Raket","SHOOTER":"Nişancı","MAZE":"Labirent",
  "GRID":"Izgara","MEMORY":"Hafıza","REFLEX":"Refleks",
  "LUCK":"Şans","PAIRS":"Eşleştirme","RUNNER":"Koşucu","AIM":"Hedef"
};
let allGames = [];
let selectedGameIdx = -1;

function buildGameGrid(list) {
  const grid = $("gameGrid");
  if (!grid) return;
  grid.innerHTML = "";
  list.forEach(g => {
    const card = document.createElement("div");
    card.id = "gc" + g.no;
    card.style.cssText = "cursor:pointer;border:1px solid var(--line);border-radius:10px;padding:10px 12px;background:#091422;transition:all .12s;user-select:none;";
    const num = document.createElement("div");
    num.style.cssText = "font-size:10px;color:var(--muted);margin-bottom:3px;";
    const kind = g.template || (g.gbc ? "GBC" : "GB");
    num.textContent = "#" + String(g.no).padStart(3,"0") + " · " + (templateTR[kind] || kind);
    const name = document.createElement("div");
    name.style.cssText = "font-size:13px;font-weight:700;color:var(--text);line-height:1.25;";
    name.textContent = g.name;
    card.appendChild(num);
    card.appendChild(name);
    card.addEventListener("click", () => selectGame(g));
    grid.appendChild(card);
  });
  $("gameCount").textContent = list.length + " oyun";
}

function selectGame(g) {
  selectedGameIdx = g.no - 1;
  allGames.forEach(ag => {
    const c = $("gc" + ag.no);
    if (c) { c.style.borderColor = (ag.no === g.no) ? "var(--cyan)" : "var(--line)"; c.style.background = (ag.no === g.no) ? "rgba(0,229,255,.12)" : "#091422"; }
  });
  const info = $("gameSelectedInfo");
  if (info) { info.style.display = "flex"; }
  if ($("selGameName")) $("selGameName").textContent = g.name;
  if ($("selGameKind")) $("selGameKind").textContent = "Şablon: " + (templateTR[g.template] || g.template) + (g.story ? " · Hikayeli" : "");
}

async function loadGameList() {
  try {
    const res = await api("/api/sd/list");
    const files = (res.files || []).map((f, i) => ({ no: i + 1, name: f.name, template: f.gbc ? "GBC" : "GB", story: false, path: f.path }));
    allGames = files;
    buildGameGrid(files);
    return;
    allGames = res.games || [];
    buildGameGrid(allGames);
  } catch (e) { console.warn("Oyun listesi yüklenemedi:", e); }
}

const gameSearchEl = $("gameSearch");
if (gameSearchEl) {
  gameSearchEl.addEventListener("input", () => {
    const q = gameSearchEl.value.trim().toLowerCase();
    const filtered = q ? allGames.filter(g => g.name.toLowerCase().includes(q) || (templateTR[g.template]||g.template).toLowerCase().includes(q)) : allGames;
    buildGameGrid(filtered);
  });
}

const launchBtn = $("launchGameBtn");
if (launchBtn) {
  launchBtn.addEventListener("click", async () => {
    if (selectedGameIdx < 0) { toast("Önce bir oyun seçin.", true); return; }
    launchBtn.disabled = true;
    try {
      toast("Oyun konsolda RETRO GAMES menüsünden açılır.");
      return;
      toast("✅ " + res.name + " cihazda başlatıldı!");
    } catch (e) {
      toast(e.message, true);
    } finally {
      launchBtn.disabled = false;
    }
  });
}

window.addEventListener("load", () => {
  refreshStatus();
  loadLastAi();
  updateInputPolling();
  loadGameList();
  $("testBeepBtn")?.addEventListener("click", async () => {
    try {
      await api("/api/beep", {});
      toast("Buzzer test sesi gönderildi.");
    } catch (e) {
      toast(e.message, true);
    }
  });
  $("calCenterBtn")?.addEventListener("click", async () => {
    try {
      const res = await api("/api/inputs/calibrate", {});
      toast("Merkez konumu kaydedildi: " + res.cen_x + " / " + res.cen_y);
      pollInputs();
    } catch (e) {
      toast(e.message, true);
    }
  });
});
</script>
</body>
</html>
)HTML";

// ===========================================================================
// WEB HELPERS
// ===========================================================================
void sendErrorJson(int code, const String& message) {
  DynamicJsonDocument doc(512);
  doc["ok"] = false;
  doc["error"] = message;
  String out;
  serializeJson(doc, out);
  server.send(code, "application/json; charset=utf-8", out);
}

void handleRoot() {
  server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
  server.send_P(200, "text/html; charset=utf-8", INDEX_HTML);
}

void handleNotFound() {
  sendErrorJson(404, "Endpoint not found");
}

void handleWeatherPost() {
  if (!server.hasArg("plain")) {
    sendErrorJson(400, "JSON body required: {\"city\":\"Istanbul\"}");
    return;
  }
  DynamicJsonDocument request(512);
  DeserializationError parseError = deserializeJson(request, server.arg("plain"));
  if (parseError) {
    sendErrorJson(400, String("Invalid JSON: ") + parseError.c_str());
    return;
  }
  String city = request["city"] | "";
  if (city.length() == 0 && prefsReady)
    city = prefs.getString("weatherCity", "");

  String error;
  String weather = fetchWeather(city, error);
  if (weather.length() == 0) {
    sendErrorJson(502, error);
    return;
  }

  DynamicJsonDocument response(1024);
  response["ok"] = true;
  response["city"] = prefsReady ? prefs.getString("weatherCity", city) : city;
  response["report"] = weather;
  String out;
  serializeJson(response, out);
  server.send(200, "application/json; charset=utf-8", out);
}

void handleWeatherGet() {
  DynamicJsonDocument response(256);
  response["ok"] = true;
  response["city"] = prefsReady ? prefs.getString("weatherCity", "") : "";
  String out;
  serializeJson(response, out);
  server.send(200, "application/json; charset=utf-8", out);
}

void handleTodosGet() {
  DynamicJsonDocument response(2048);
  response["ok"] = true;
  response["clock_synced"] = clockIsSynchronized();
  JsonArray items = response.createNestedArray("todos");
  uint32_t nowMs = millis();
  uint32_t nowEpoch = (uint32_t)time(nullptr);
  for (uint8_t i = 0; i < 4; i++) {
    if (!reminders[i].active) continue;
    JsonObject item = items.createNestedObject();
    item["slot"] = i;
    item["text"] = reminders[i].text;
    if (reminders[i].epochBased) {
      if (clockIsSynchronized()) {
        uint32_t remaining = reminders[i].dueEpoch > nowEpoch
            ? reminders[i].dueEpoch - nowEpoch : 0;
        item["remaining_seconds"] = remaining;
      } else {
        item["remaining_seconds"] = nullptr;
        item["waiting_for_clock"] = true;
      }
      item["persistent"] = true;
    } else {
      int32_t remaining = (int32_t)(reminders[i].triggerAtMillis - nowMs);
      item["remaining_seconds"] =
          remaining > 0 ? (uint32_t)remaining / 1000UL : 0;
      item["persistent"] = false;
    }
  }
  String out;
  serializeJson(response, out);
  server.send(200, "application/json; charset=utf-8", out);
}

void handleTodosPost() {
  if (!server.hasArg("plain")) {
    sendErrorJson(400, "JSON body required");
    return;
  }
  DynamicJsonDocument request(768);
  DeserializationError parseError = deserializeJson(request, server.arg("plain"));
  if (parseError) {
    sendErrorJson(400, String("Invalid JSON: ") + parseError.c_str());
    return;
  }
  String action = request["action"] | "add";
  action.toLowerCase();
  if (action == "clear") {
    for (uint8_t i = 0; i < 4; i++) {
      reminders[i].active = false;
      saveReminder(i);
    }
    server.send(200, "application/json; charset=utf-8",
                "{\"ok\":true,\"cleared\":true}");
    return;
  }

  uint32_t requestedMinutes = request["minutes"] | 0UL;
  String text = request["text"] | "";
  text.trim();
  if (requestedMinutes == 0 || requestedMinutes > 10080) {
    sendErrorJson(400, "minutes must be between 1 and 10080");
    return;
  }
  uint16_t minutes = (uint16_t)requestedMinutes;
  if (text.length() == 0 || text.length() > 35) {
    sendErrorJson(400, "text must be 1-35 characters");
    return;
  }
  int8_t slot = scheduleReminder(minutes, text);
  if (slot < 0) {
    sendErrorJson(409, "All four reminder slots are in use");
    return;
  }

  DynamicJsonDocument response(512);
  response["ok"] = true;
  response["minutes"] = minutes;
  response["text"] = text;
  response["persistent"] = reminders[(uint8_t)slot].epochBased;
  response["clock_synced"] = clockIsSynchronized();
  response["note"] = clockIsSynchronized()
      ? "Due time is synchronized and survives reboot."
      : "Without network time, this reminder counts only while powered.";
  String out;
  serializeJson(response, out);
  server.send(201, "application/json; charset=utf-8", out);
}

// ===========================================================================
// WEB API
// ===========================================================================
void handleStatus() {
  DynamicJsonDocument doc(8192);

  doc["ok"] = true;
  doc["fw"] = FW_VERSION;
  doc["joy_cal"] = joystick.calibrated;
  doc["joy_center"] = String(joystick.centerX) + "/" + String(joystick.centerY);
  doc["uptime_ms"] = millis();
  char uptimeText[16];
  formatUptime(millis(), uptimeText, sizeof(uptimeText));
  doc["uptime_text"] = uptimeText;

  doc["wifi_connected"] = (WiFi.status() == WL_CONNECTED);
  doc["ap_ssid"] = AP_SSID;
  doc["ap_ip"] = WiFi.softAPIP().toString();
  doc["sta_ssid"] = staSsid;
  doc["sta_ip"] = WiFi.localIP().toString();
  doc["rssi"] = WiFi.status() == WL_CONNECTED ? WiFi.RSSI() : 0;
  JsonArray savedWifi = doc.createNestedArray("saved_wifi");
  for (uint8_t i = 0; i < savedWifiCount; i++) {
    savedWifi.add(savedWifiSsids[i]);
  }

  doc["sd"] = sdReady;
  doc["sd_total"] = sdReady ? SD.totalBytes() : 0;
  doc["sd_used"] = sdReady ? SD.usedBytes() : 0;
  // Only meaningful while the card is missing: the probe result stored by
  // initSdCard() (exFAT / no answer / ...).
  if (!sdReady) {
    doc["sd_hint"] = String(sdDiagLine1) + " / " + sdDiagLine2;
  }

  doc["heap"] = ESP.getFreeHeap();
  doc["min_heap"] = ESP.getMinFreeHeap();
  doc["cpu_mhz"] = getCpuFrequencyMhz();
  doc["eco"] = ecoMode;
  doc["led"] = ledOn;
  doc["brightness"] = ledBrightness;
  doc["high_score"] = snakeHighScore;
  doc["message_count"] = msgCount;
  doc["ai_has_response"] = aiHasResponse;
  doc["ai_provider"] = lastAiProvider;
  doc["ai_model"] = lastAiModel;
  doc["last_http"] = lastAiHttpCode;

  JsonArray arr = doc.createNestedArray("messages");
  uint8_t count = (msgCount > MSG_VISIBLE) ? MSG_VISIBLE : msgCount;
  for (uint8_t i = 0; i < count; i++) {
    JsonObject item = arr.createNestedObject();
    item["text"] = getMessageText(i);
    item["age_ms"] = getMessageAge(i);
  }

  String out;
  serializeJson(doc, out);
  server.send(200, "application/json; charset=utf-8", out);
}

// ---------------------------------------------------------------------------
// SD upload: POST /api/sd/upload?name=game.gbc with the raw file as body.
// Files land in /games/gbc/ (or /games/gb/ for .gb) so they show up under
// RETRO GAMES > RETRO GO > GBC ROMS or SETTINGS > ROM LIBRARY.
// ---------------------------------------------------------------------------
void failRomUpload(const String& error) {
  romUploadFailed = true;
  romUploadError = error;
  if (romUploadFile) romUploadFile.close();
  if (romUploadTempTarget.length() && SD.exists(romUploadTempTarget)) {
    releaseSpiBus();
    SD.remove(romUploadTempTarget);
    releaseSpiBus();
  }
}

bool openRomUploadTempFile() {
  for (uint8_t attempt = 0; attempt < 2; attempt++) {
    errno = 0;
    releaseSpiBus();
    romUploadFile = SD.open(romUploadTempTarget, FILE_WRITE);
    releaseSpiBus();
    if (romUploadFile) return true;

    int openError = errno;
    Serial.printf("[SD] Cannot create upload temp file %s (errno=%d)\n",
                  romUploadTempTarget.c_str(), openError);
    if (attempt != 0) break;

    Serial.println("[SD] Remounting card once and retrying ROM upload open");
    sdReady = false;
    SD.end();
    releaseSpiBus();
    if (!initSdCard()) break;
  }
  return false;
}

bool ensureRomUploadDirectory(const char* path, int& lastError) {
  for (uint8_t attempt = 0; attempt < 2; attempt++) {
    errno = 0;
    releaseSpiBus();
    bool alreadyPresent = SD.exists(path);
    int statError = errno;
    if (alreadyPresent) {
      releaseSpiBus();
      return true;
    }

    errno = 0;
    bool created = SD.mkdir(path);
    int mkdirError = errno;
    releaseSpiBus();
    if (created) return true;

    errno = 0;
    releaseSpiBus();
    bool presentAfterCreate = SD.exists(path);
    int verifyError = errno;
    releaseSpiBus();
    if (presentAfterCreate) return true;

    lastError = mkdirError ? mkdirError : (verifyError ? verifyError : statError);
    Serial.printf("[SD] mkdir(%s) failed (errno=%d, stat=%d, verify=%d)\n",
                  path, mkdirError, statError, verifyError);
    if (attempt != 0) break;

    Serial.println("[SD] Remounting card once and retrying directory creation");
    sdReady = false;
    SD.end();
    releaseSpiBus();
    if (!initSdCard()) break;
  }
  return false;
}

void handleSdUploadChunk() {
  HTTPUpload& upload = server.upload();
  constexpr uint32_t ROM_MAX_BYTES = 8UL * 1024UL * 1024UL;

  if (upload.status == UPLOAD_FILE_START) {
    if (romUploadFile) romUploadFile.close();
    romUploadTarget = "";
    romUploadTempTarget = "";
    romUploadBytes = 0;
    romUploadFailed = false;
    romUploadError = "";
    if (!sdReady) {
      failRomUpload("SD card not mounted");
      return;
    }

    String rawName = upload.filename;
    int slash = rawName.lastIndexOf('/');
    if (slash >= 0) rawName = rawName.substring(slash + 1);
    slash = rawName.lastIndexOf('\\');
    if (slash >= 0) rawName = rawName.substring(slash + 1);
    rawName.trim();
    if (rawName.length() == 0 || rawName.length() > 95) {
      failRomUpload("invalid ROM filename");
      return;
    }
    for (size_t i = 0; i < rawName.length(); i++) {
      char c = rawName[i];
      if (c == ' ') {
        rawName.setCharAt(i, '_');
        continue;
      }
      bool allowed = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
                     (c >= '0' && c <= '9') || c == '.' || c == '_' ||
                     c == '-';
      if (!allowed) {
        failRomUpload("filename contains unsupported characters");
        return;
      }
    }
    rawName.toLowerCase();
    if (!rawName.endsWith(".gbc") && !rawName.endsWith(".gb")) {
      failRomUpload("only .gbc / .gb files are accepted");
      return;
    }

    const char* dir = rawName.endsWith(".gbc") ? ROM_DIR_GBC : ROM_DIR_GB;
    int mkdirError = 0;
    if (!ensureRomUploadDirectory(GAMES_DIR, mkdirError)) {
      failRomUpload(String("could not create /games directory on SD card (errno=") +
                    mkdirError + ")");
      return;
    }
    if (!ensureRomUploadDirectory(dir, mkdirError)) {
      failRomUpload(String("could not create ") + dir +
                    " directory on SD card (errno=" + mkdirError + ")");
      return;
    }
    if (!SD.exists(dir)) {
      failRomUpload(String("SD directory is unavailable: ") + dir);
      return;
    }

    romUploadTarget = String(dir) + "/" + rawName;
    romUploadTempTarget = romUploadTarget + ".part";
    releaseSpiBus();
    if (SD.exists(romUploadTempTarget) && !SD.remove(romUploadTempTarget)) {
      releaseSpiBus();
      failRomUpload("could not clear stale partial upload");
      return;
    }
    if (!openRomUploadTempFile()) {
      failRomUpload("could not open temporary ROM file; check SD card write access");
    }
    return;
  }

  if (upload.status == UPLOAD_FILE_WRITE) {
    if (romUploadFailed) return;
    uint32_t received = (uint32_t)upload.totalSize + upload.currentSize;
    if (received > ROM_MAX_BYTES) {
      failRomUpload("ROM exceeds 8 MB limit");
      return;
    }
    size_t written = romUploadFile.write(upload.buf, upload.currentSize);
    if (written != upload.currentSize) {
      failRomUpload("short write while saving ROM");
      return;
    }
    romUploadBytes = received;
    return;
  }

  if (upload.status == UPLOAD_FILE_END) {
    if (romUploadFailed) return;
    uint32_t total = (uint32_t)upload.totalSize;
    if (total < 32768 || total > ROM_MAX_BYTES || total % 16384 != 0 ||
        total != romUploadBytes) {
      failRomUpload("ROM size is invalid or upload is incomplete");
      return;
    }
    romUploadFile.close();
    releaseSpiBus();
    File verify = SD.open(romUploadTempTarget, FILE_READ);
    bool validSize = verify && verify.size() == total;
    if (verify) verify.close();
    if (!validSize) {
      failRomUpload("ROM size verification failed");
      return;
    }
    if (SD.exists(romUploadTarget) && !SD.remove(romUploadTarget)) {
      failRomUpload("could not replace existing ROM");
      return;
    }
    bool renamed = SD.rename(romUploadTempTarget, romUploadTarget);
    releaseSpiBus();
    if (!renamed) failRomUpload("could not finalize uploaded ROM");
  } else if (upload.status == UPLOAD_FILE_ABORTED) {
    failRomUpload("ROM upload was interrupted");
  }
}

void handleSdUpload() {
  if (romUploadFailed) {
    sendErrorJson(romUploadError == "SD card not mounted" ? 503 : 400,
                  romUploadError);
    return;
  }
  if (romUploadTarget.length() == 0 || !SD.exists(romUploadTarget)) {
    sendErrorJson(400, "no completed ROM upload found");
    return;
  }
  releaseSpiBus();
  File rom = SD.open(romUploadTarget, FILE_READ);
  if (!rom) {
    releaseSpiBus();
    sendErrorJson(500, "uploaded ROM could not be reopened");
    return;
  }
  uint32_t size = rom.size();
  rom.close();
  releaseSpiBus();

  DynamicJsonDocument response(384);
  response["ok"] = true;
  response["file"] = romUploadTarget;
  response["bytes"] = size;
  response["complete"] = true;
  String json;
  serializeJson(response, json);
  server.send(201, "application/json; charset=utf-8", json);
  Serial.printf("[SD] uploaded ROM %s (%u bytes)\n",
                romUploadTarget.c_str(), (unsigned)size);
}

// GET /api/sd/list - what is on the card right now
void handleSdList() {
  // Long ROM names and /retro_go/roms/... paths no longer fit in 4 KB.
  // 40 entries keep the document under 16 KB while leaving enough JSON
  // headroom for every field.
  DynamicJsonDocument doc(16384);
  doc["ok"] = true;
  doc["sd"] = sdReady;
  JsonArray arr = doc.createNestedArray("files");
  if (sdReady) {
    romIndex = 0;
    scanRoms();
    for (uint8_t i = 0; i < romCount && i < 40; i++) {
      JsonObject f = arr.createNestedObject();
      f["name"] = romEntries[i].name;
      f["path"] = romEntries[i].path;
      f["size"] = romEntries[i].size;
      f["gbc"] = romEntries[i].gbc;
    }
  }
  String out;
  serializeJson(doc, out);
  server.send(200, "application/json; charset=utf-8", out);
}

void scanBooks() {
  bookCount = 0;
  bookIndex = 0;
  if (!sdReady) return;

  releaseSpiBus();
  File dir = SD.open("/books");
  if (!dir || !dir.isDirectory()) {
    if (dir) dir.close();
    releaseSpiBus();
    return;
  }

  while (bookCount < BOOK_MAX_ENTRIES) {
    File entry = dir.openNextFile();
    if (!entry) break;
    if (!entry.isDirectory()) {
      const char* name = entry.name();
      const char* baseName = strrchr(name, '/');
      baseName = baseName ? baseName + 1 : name;
      size_t nameLen = strlen(baseName);
      bool isPdf = nameLen > 4 &&
          (baseName[nameLen - 4] == '.') &&
          (tolower((unsigned char)baseName[nameLen - 3]) == 'p') &&
          (tolower((unsigned char)baseName[nameLen - 2]) == 'd') &&
          (tolower((unsigned char)baseName[nameLen - 1]) == 'f');
      if (isPdf && nameLen < sizeof(bookEntries[bookCount].name)) {
        BookEntry& book = bookEntries[bookCount++];
        snprintf(book.name, sizeof(book.name), "%s", baseName);
        snprintf(book.path, sizeof(book.path), "/books/%s", baseName);
        book.size = entry.size();
      }
    }
    entry.close();
  }
  dir.close();
  releaseSpiBus();
}

void drawBooksScreen() {
  releaseSpiBus();
  tft.fillScreen(C_BG);
  drawHeader("E-READER / BOOKS", C_ACCENT2);
  tft.setTextSize(1);
  if (!sdReady) {
    tft.setTextColor(C_RED);
    tft.setCursor(5, 28);
    tft.print("SD card not mounted");
    tft.setTextColor(C_MUTED);
    tft.setCursor(5, 42);
    tft.print("Upload a PDF on Wi-Fi");
  } else if (bookCount == 0) {
    tft.setTextColor(C_MUTED);
    tft.setCursor(5, 29);
    tft.print("No PDF books found.");
    tft.setCursor(5, 43);
    tft.print("Upload from Wi-Fi panel.");
  } else {
    uint8_t first = bookIndex >= BOOK_VISIBLE_ROWS
        ? (uint8_t)(bookIndex - BOOK_VISIBLE_ROWS + 1) : 0;
    for (uint8_t row = 0; row < BOOK_VISIBLE_ROWS; row++) {
      uint8_t idx = first + row;
      if (idx >= bookCount) break;
      int y = 18 + row * 12;
      bool selected = idx == bookIndex;
      if (selected) tft.fillRect(1, y - 1, 158, 11, C_PANEL2);
      tft.setTextColor(selected ? C_ACCENT : C_TEXT);
      tft.setCursor(4, y);
      char shortName[24];
      oneLineCopy(bookEntries[idx].name, shortName, sizeof(shortName), 22);
      tft.print(selected ? ">" : " ");
      tft.print(shortName);
      tft.setTextColor(C_MUTED);
      tft.setCursor(119, y);
      tft.print(humanBytes(bookEntries[idx].size));
    }
  }
  drawFooter("JOY:NAV S1:OPEN S2:BACK");
}

void drawEbookReaderScreen() {
  releaseSpiBus();
  tft.fillScreen(C_BG);
  const char* title = bookCount && bookIndex < bookCount
      ? bookEntries[bookIndex].name : "PDF";
  char shortTitle[23];
  oneLineCopy(title, shortTitle, sizeof(shortTitle), 21);
  drawHeader(shortTitle, C_ACCENT2);
  tft.setTextSize(1);
  tft.setTextColor(C_MUTED);
  tft.setCursor(4, 16);
  tft.print("PAGE ");
  tft.print((unsigned)ebookPage + 1);
  if (ebookError[0]) {
    tft.setTextColor(C_YELLOW);
    tft.setCursor(4, 36);
    tft.print(ebookError);
  }
  if (ebookLineCount == 0 && !ebookError[0]) {
    tft.setTextColor(C_MUTED);
    tft.setCursor(4, 36);
    tft.print("No extractable text");
  }
  for (int row = 0; row < 9; row++) {
    int line = (int)ebookScroll + row;
    if (line >= ebookLineCount) break;
    tft.setTextColor(C_TEXT);
    tft.setCursor(3, 27 + row * 10);
    tft.print(ebookLines[line]);
  }
  drawFooter("S1:NEXT S2:PREV JOY:EXIT");
}

static bool pdfTextAppend(char* out, size_t cap, size_t& used, char value) {
  if (used + 1 >= cap) return false;
  out[used++] = value;
  out[used] = '\0';
  return true;
}

static bool extractPdfText(const uint8_t* data, size_t length,
                           char* out, size_t outCap) {
  size_t used = 0;
  bool inText = false;
  for (size_t i = 0; i < length && used + 2 < outCap; i++) {
    if (data[i] == 'B' && i + 1 < length && data[i + 1] == 'T' &&
        (i == 0 || isspace(data[i - 1])) &&
        (i + 2 == length || isspace(data[i + 2]))) {
      inText = true;
      i++;
      continue;
    }
    if (data[i] == 'E' && i + 1 < length && data[i + 1] == 'T' &&
        (i == 0 || isspace(data[i - 1])) &&
        (i + 2 == length || isspace(data[i + 2]))) {
      inText = false;
      i++;
      continue;
    }
    if (inText && data[i] == '<' && i + 1 < length && data[i + 1] != '<') {
      int highNibble = -1;
      i++;
      while (i < length && data[i] != '>') {
        uint8_t c = data[i++];
        if (isspace(c)) continue;
        int nibble = isdigit(c) ? c - '0'
            : (tolower(c) >= 'a' && tolower(c) <= 'f'
                ? tolower(c) - 'a' + 10 : -1);
        if (nibble < 0) continue;
        if (highNibble < 0) {
          highNibble = nibble;
        } else {
          uint8_t decodedChar = (uint8_t)((highNibble << 4) | nibble);
          if (decodedChar >= 32 && decodedChar <= 126)
            pdfTextAppend(out, outCap, used, (char)decodedChar);
          highNibble = -1;
        }
      }
      if (used && out[used - 1] != '\n')
        pdfTextAppend(out, outCap, used, '\n');
      continue;
    }
    if (!inText || data[i] != '(') continue;

    uint16_t nesting = 1;
    i++;
    while (i < length && nesting && used + 2 < outCap) {
      uint8_t c = data[i++];
      if (c == '\\' && i < length) {
        c = data[i++];
        if (c == '\r' || c == '\n') {
          if (c == '\r' && i < length && data[i] == '\n') i++;
          continue;
        }
        if (c >= '0' && c <= '7') {
          uint16_t octal = (uint16_t)(c - '0');
          uint8_t digits = 1;
          while (digits < 3 && i < length &&
                 data[i] >= '0' && data[i] <= '7') {
            octal = (uint16_t)((octal << 3) | (data[i++] - '0'));
            digits++;
          }
          c = (uint8_t)octal;
        } else if (c == 'n') c = '\n';
        else if (c == 'r') c = '\r';
        else if (c == 't') c = '\t';
        else if (c == 'b' || c == 'f') c = ' ';
      } else if (c == '(') {
        nesting++;
      } else if (c == ')') {
        nesting--;
        if (!nesting) break;
      }

      if (c == '\r' || c == '\n') {
        if (used && out[used - 1] != '\n')
          pdfTextAppend(out, outCap, used, '\n');
      } else if (c >= 32 && c <= 126) {
        pdfTextAppend(out, outCap, used, (char)c);
      }
    }
    if (used && out[used - 1] != '\n') pdfTextAppend(out, outCap, used, '\n');
  }
  while (used && (out[used - 1] == '\n' || out[used - 1] == ' '))
    out[--used] = '\0';
  return used != 0;
}

static size_t pdfDirectStreamLength(const char* header) {
  const char* token = strstr(header, "/Length");
  if (!token || !isspace((unsigned char)token[7])) return 0;
  token += 7;
  while (*token && isspace((unsigned char)*token)) token++;
  if (!isdigit((unsigned char)*token)) return 0;
  char* end = nullptr;
  unsigned long value = strtoul(token, &end, 10);
  if (end == token || (*end && !isspace((unsigned char)*end))) return 0;
  while (*end && isspace((unsigned char)*end)) end++;
  if (isdigit((unsigned char)*end)) return 0;
  return value;
}

bool loadPdfTextPage(uint16_t requestedPage) {
  if (!sdReady || !bookCount || bookIndex >= bookCount) return false;
  releaseSpiBus();
  File pdf = SD.open(bookEntries[bookIndex].path, FILE_READ);
  releaseSpiBus();
  if (!pdf) {
    snprintf(ebookError, sizeof(ebookError), "Cannot open PDF");
    return false;
  }

  uint8_t* compressed = (uint8_t*)malloc(PDF_STREAM_MAX);
  uint8_t* decoded = (uint8_t*)malloc(PDF_TEXT_MAX * 8);
  tinfl_decompressor* inflater =
      (tinfl_decompressor*)malloc(sizeof(tinfl_decompressor));
  if (!compressed || !decoded || !inflater) {
    free(compressed);
    free(decoded);
    free(inflater);
    pdf.close();
    releaseSpiBus();
    snprintf(ebookError, sizeof(ebookError), "Not enough memory");
    return false;
  }

  bool found = false;
  uint16_t textPage = 0;
  char recent[6] = {};
  uint8_t recentCount = 0;
  char headerRing[320] = {};
  size_t headerPos = 0;
  size_t scanned = 0;

  while (pdf.available() && !found) {
    int next = pdf.read();
    if (next < 0) break;
    char c = (char)next;
    if (recentCount < sizeof(recent)) recent[recentCount++] = c;
    else {
      memmove(recent, recent + 1, sizeof(recent) - 1);
      recent[sizeof(recent) - 1] = c;
    }
    headerRing[headerPos] = c;
    headerPos = (headerPos + 1) % sizeof(headerRing);
    if (++scanned % 4096 == 0) delay(0);
    if (recentCount != sizeof(recent) ||
        memcmp(recent, "stream", sizeof(recent)) != 0) continue;

    char header[sizeof(headerRing) + 1];
    for (size_t i = 0; i < sizeof(headerRing); i++)
      header[i] = headerRing[(headerPos + i) % sizeof(headerRing)];
    header[sizeof(headerRing)] = '\0';
    char* streamToken = strstr(header, "stream");
    if (!streamToken) continue;
    *streamToken = '\0';
    bool flate = strstr(header, "/FlateDecode") != nullptr;
    size_t declaredLength = pdfDirectStreamLength(header);

    int eol = pdf.read();
    if (eol == '\r') {
      if (pdf.peek() == '\n') pdf.read();
    } else if (eol != '\n' && eol >= 0) {
      pdf.seek(pdf.position() - 1);
    }

    size_t streamSize = 0;
    bool complete = true;
    if (declaredLength > 0) {
      if (declaredLength > PDF_STREAM_MAX) {
        pdf.seek(pdf.position() + declaredLength);
        complete = false;
      } else {
        while (streamSize < declaredLength && pdf.available())
          compressed[streamSize++] = (uint8_t)pdf.read();
        complete = streamSize == declaredLength;
      }
    } else {
      complete = false;
      static const char endMarker[] = "endstream";
      uint8_t tail[sizeof(endMarker) - 1] = {};
      size_t tailCount = 0;
      while (pdf.available() && streamSize < PDF_STREAM_MAX) {
        int b = pdf.read();
        if (b < 0) break;
        compressed[streamSize++] = (uint8_t)b;
        if (tailCount < sizeof(tail)) tail[tailCount++] = (uint8_t)b;
        else {
          memmove(tail, tail + 1, sizeof(tail) - 1);
          tail[sizeof(tail) - 1] = (uint8_t)b;
        }
        if (tailCount == sizeof(tail) &&
            memcmp(tail, endMarker, sizeof(tail)) == 0) {
          streamSize -= sizeof(tail);
          while (streamSize && (compressed[streamSize - 1] == '\r' ||
                                compressed[streamSize - 1] == '\n'))
            streamSize--;
          complete = true;
          break;
        }
      }
    }

    if (complete && streamSize) {
      const uint8_t* content = compressed;
      size_t contentSize = streamSize;
      bool decodedOk = true;
      if (flate) {
        tinfl_init(inflater);
        size_t inRemaining = streamSize;
        size_t outRemaining = PDF_TEXT_MAX * 8;
        tinfl_status status = tinfl_decompress(
            inflater, compressed, &inRemaining, decoded, decoded,
            &outRemaining, TINFL_FLAG_PARSE_ZLIB_HEADER |
            TINFL_FLAG_USING_NON_WRAPPING_OUTPUT_BUF);
        decodedOk = status == TINFL_STATUS_DONE;
        content = decoded;
        contentSize = outRemaining;
      }
      if (decodedOk && extractPdfText(content, contentSize,
                                      ebookCandidate, sizeof(ebookCandidate))) {
        if (textPage == requestedPage) {
          snprintf(ebookResult, sizeof(ebookResult), "%s", ebookCandidate);
          found = true;
        }
        textPage++;
      }
    }
    recentCount = 0;
    memset(headerRing, 0, sizeof(headerRing));
    headerPos = 0;
  }

  pdf.close();
  free(compressed);
  free(decoded);
  free(inflater);
  releaseSpiBus();
  if (!found) {
    ebookLineCount = 0;
    ebookScroll = 0;
    snprintf(ebookError, sizeof(ebookError), "No text / end of PDF");
    return false;
  }
  snprintf(ebookPageText, sizeof(ebookPageText), "%s", ebookResult);
  sanitizeAscii(ebookPageText, ebookAscii, sizeof(ebookAscii));
  ebookLineCount = wrapText(ebookAscii, AI_LINE_WIDTH - 1,
                            &ebookLines[0][0], AI_LINE_WIDTH,
                            AI_LINE_MAX);
  ebookScroll = 0;
  return ebookLineCount > 0;
}

void failBookUpload(const String& error) {
  bookUploadFailed = true;
  bookUploadError = error;
  if (bookUploadFile) bookUploadFile.close();
  if (bookUploadTempTarget.length() && sdReady &&
      SD.exists(bookUploadTempTarget)) {
    releaseSpiBus();
    SD.remove(bookUploadTempTarget);
    releaseSpiBus();
  }
}

void handleBookUploadChunk() {
  HTTPUpload& upload = server.upload();
  constexpr uint32_t BOOK_MAX_BYTES = 8UL * 1024UL * 1024UL;

  if (upload.status == UPLOAD_FILE_START) {
    if (bookUploadFile) bookUploadFile.close();
    bookUploadTarget = "";
    bookUploadTempTarget = "";
    bookUploadBytes = 0;
    bookUploadFailed = false;
    bookUploadError = "";
    bookUploadHeaderChecked = false;
    bookUploadHeaderLength = 0;
    if (!sdReady) {
      failBookUpload("SD card not mounted");
      return;
    }

    String name = upload.filename;
    int slash = name.lastIndexOf('/');
    if (slash >= 0) name = name.substring(slash + 1);
    slash = name.lastIndexOf('\\');
    if (slash >= 0) name = name.substring(slash + 1);
    name.trim();
    if (name.length() < 5 || name.length() > 90) {
      failBookUpload("invalid PDF filename");
      return;
    }
    for (size_t i = 0; i < name.length(); i++) {
      char c = name[i];
      if (c == ' ') {
        name.setCharAt(i, '_');
        continue;
      }
      bool allowed = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
                     (c >= '0' && c <= '9') || c == '.' || c == '_' ||
                     c == '-';
      if (!allowed) {
        failBookUpload("PDF filename has unsupported characters");
        return;
      }
    }
    if (!name.endsWith(".pdf") && !name.endsWith(".PDF")) {
      failBookUpload("only .pdf files are accepted");
      return;
    }
    int booksDirError = 0;
    if (!ensureRomUploadDirectory("/books", booksDirError)) {
      failBookUpload("could not create /books on SD card");
      return;
    }

    name.toLowerCase();
    bookUploadTarget = "/books/" + name;
    bookUploadTempTarget = bookUploadTarget + ".part";
    releaseSpiBus();
    if (SD.exists(bookUploadTempTarget) && !SD.remove(bookUploadTempTarget)) {
      releaseSpiBus();
      failBookUpload("could not clear incomplete PDF upload");
      return;
    }
    bookUploadFile = SD.open(bookUploadTempTarget, FILE_WRITE);
    releaseSpiBus();
    if (!bookUploadFile) failBookUpload("could not create PDF on SD card");
    return;
  }

  if (upload.status == UPLOAD_FILE_WRITE) {
    if (bookUploadFailed) return;
    uint32_t received = (uint32_t)upload.totalSize + upload.currentSize;
    if (received > BOOK_MAX_BYTES) {
      failBookUpload("PDF exceeds 8 MB limit");
      return;
    }
    if (!bookUploadHeaderChecked) {
      size_t prefixSize = 5 - bookUploadHeaderLength;
      if (prefixSize > upload.currentSize) prefixSize = upload.currentSize;
      if (prefixSize) {
        memcpy(bookUploadHeader + bookUploadHeaderLength,
               upload.buf, prefixSize);
        bookUploadHeaderLength += (uint8_t)prefixSize;
      }
      if (bookUploadHeaderLength == sizeof(bookUploadHeader) &&
          memcmp(bookUploadHeader, "%PDF-", sizeof(bookUploadHeader)) != 0) {
        failBookUpload("file is not a PDF document");
        return;
      }
      bookUploadHeaderChecked = bookUploadHeaderLength == sizeof(bookUploadHeader);
    }
    size_t written = bookUploadFile.write(upload.buf, upload.currentSize);
    if (written != upload.currentSize) {
      failBookUpload("short write while saving PDF");
      return;
    }
    bookUploadBytes = received;
    return;
  }

  if (upload.status == UPLOAD_FILE_END) {
    if (bookUploadFailed) return;
    if (!bookUploadHeaderChecked || bookUploadBytes < 16 ||
        bookUploadBytes != (uint32_t)upload.totalSize) {
      failBookUpload("PDF upload is incomplete or invalid");
      return;
    }
    bookUploadFile.close();
    releaseSpiBus();
    File verify = SD.open(bookUploadTempTarget, FILE_READ);
    bool validSize = verify && verify.size() == bookUploadBytes;
    if (verify) verify.close();
    if (!validSize) {
      failBookUpload("PDF size verification failed");
      return;
    }
    if (SD.exists(bookUploadTarget) && !SD.remove(bookUploadTarget)) {
      failBookUpload("could not replace existing PDF");
      return;
    }
    if (!SD.rename(bookUploadTempTarget, bookUploadTarget)) {
      failBookUpload("could not finalize PDF upload");
      return;
    }
    releaseSpiBus();
  } else if (upload.status == UPLOAD_FILE_ABORTED) {
    failBookUpload("PDF upload was interrupted");
  }
}

void handleBookUpload() {
  if (bookUploadFailed) {
    sendErrorJson(bookUploadError == "SD card not mounted" ? 503 : 400,
                  bookUploadError);
    return;
  }
  releaseSpiBus();
  File pdf = bookUploadTarget.length() ? SD.open(bookUploadTarget, FILE_READ) : File();
  if (!pdf) {
    releaseSpiBus();
    sendErrorJson(400, "no completed PDF upload found");
    return;
  }
  uint32_t size = pdf.size();
  pdf.close();
  releaseSpiBus();

  DynamicJsonDocument doc(384);
  doc["ok"] = true;
  doc["file"] = bookUploadTarget;
  doc["bytes"] = size;
  doc["complete"] = true;
  String out;
  serializeJson(doc, out);
  server.send(201, "application/json; charset=utf-8", out);
  Serial.printf("[BOOK] uploaded %s (%u bytes)\n",
                bookUploadTarget.c_str(), (unsigned)size);
}

void handleBooksList() {
  DynamicJsonDocument doc(4096);
  doc["ok"] = true;
  doc["sd"] = sdReady;
  JsonArray files = doc.createNestedArray("files");
  if (sdReady) {
    scanBooks();
    for (uint8_t i = 0; i < bookCount; i++) {
      JsonObject item = files.createNestedObject();
      item["name"] = bookEntries[i].name;
      item["path"] = bookEntries[i].path;
      item["size"] = bookEntries[i].size;
    }
  }
  String out;
  serializeJson(doc, out);
  server.send(200, "application/json; charset=utf-8", out);
}

void openBooksLibrary() {
  scanBooks();
  currentScreen = SCREEN_BOOKS;
  forceRedraw = true;
  startBeep(2000, 25);
}


void handleInputs() {
  DynamicJsonDocument doc(512);
  doc["ok"] = true;
  doc["s1"] = (digitalRead(PIN_SW1) == LOW);
  doc["s2"] = (digitalRead(PIN_SW2) == LOW);
  doc["sw"] = (digitalRead(PIN_JOY_SW) == LOW);
  doc["raw_x"] = joystick.x;
  doc["raw_y"] = joystick.y;
  doc["pct_x"] = joystick.percentX();
  doc["pct_y"] = joystick.percentY();
  doc["cen_x"] = joystick.centerX;
  doc["cen_y"] = joystick.centerY;
  doc["cal"] = joystick.calibrated;
  const char* dirStr = "CENTER";
  if (joystick.upHeld) dirStr = "UP";
  else if (joystick.downHeld) dirStr = "DOWN";
  else if (joystick.leftHeld) dirStr = "LEFT";
  else if (joystick.rightHeld) dirStr = "RIGHT";
  doc["dir"] = dirStr;
  doc["kb_active"] = (currentScreen == SCREEN_KEYBOARD);
  doc["kb_text"] = kbBuffer;
  doc["kb_target"] = (kbTarget == KB_TARGET_MESSAGE ? "MESSAGE" : "DEV_AI");

  String out;
  serializeJson(doc, out);
  server.send(200, "application/json; charset=utf-8", out);
}

void handleInputsCalibrate() {
  joystick.centerX = joystick.x;
  joystick.centerY = joystick.y;
  if (!joystick.calibrated) {
    joystick.minX = 0;
    joystick.maxX = 4095;
    joystick.minY = 0;
    joystick.maxY = 4095;
    joystick.invertX = false;
    joystick.invertY = false;
    joystick.calibrated = true;
  }
  saveJoystickCalibration();
  startBeep(2200, 60);

  DynamicJsonDocument doc(256);
  doc["ok"] = true;
  doc["cen_x"] = joystick.centerX;
  doc["cen_y"] = joystick.centerY;
  String out;
  serializeJson(doc, out);
  server.send(200, "application/json; charset=utf-8", out);
}

void handleBeepPost() {
  startBeep(2000, 100);
  DynamicJsonDocument doc(128);
  doc["ok"] = true;
  String out;
  serializeJson(doc, out);
  server.send(200, "application/json; charset=utf-8", out);
}

void handleMessagePost() {
  if (!server.hasArg("plain")) {
    sendErrorJson(400, "JSON body required");
    return;
  }
  DynamicJsonDocument doc(2048);
  DeserializationError error = deserializeJson(doc, server.arg("plain"));
  if (error) {
    sendErrorJson(400, String("Invalid JSON: ") + error.c_str());
    return;
  }

  String text = doc["text"].as<String>();
  text.trim();
  if (text.length() == 0) {
    sendErrorJson(400, "Message text is empty");
    return;
  }
  if (text.length() > MSG_MAX_LEN) {
    text = text.substring(0, MSG_MAX_LEN);
  }

  if (!notifyIncomingMessage(text)) {
    sendErrorJson(400, "Message could not be stored");
    return;
  }

  DynamicJsonDocument response(512);
  response["ok"] = true;
  response["message"] = "Message delivered";
  response["count"] = msgCount;
  String out;
  serializeJson(response, out);
  server.send(200, "application/json; charset=utf-8", out);
}

void handleLedPost() {
  if (!server.hasArg("plain")) {
    sendErrorJson(400, "JSON body required");
    return;
  }
  DynamicJsonDocument doc(1024);
  DeserializationError error = deserializeJson(doc, server.arg("plain"));
  if (error) {
    sendErrorJson(400, String("Invalid JSON: ") + error.c_str());
    return;
  }

  if (!doc["on"].isNull()) {
    ledOn = doc["on"].as<bool>();
  }
  if (!doc["brightness"].isNull()) {
    int value = doc["brightness"].as<int>();
    if (value < 0) value = 0;
    if (value > 255) value = 255;
    ledBrightness = (uint8_t)value;
  }
  applyLedOutput();
  saveLedSettings();
  if (currentScreen == SCREEN_LIGHT) forceRedraw = true;

  DynamicJsonDocument response(512);
  response["ok"] = true;
  response["led"] = ledOn;
  response["brightness"] = ledBrightness;
  response["eco"] = ecoMode;
  String out;
  serializeJson(response, out);
  server.send(200, "application/json; charset=utf-8", out);
}

void handlePowerPost() {
  if (!server.hasArg("plain")) {
    sendErrorJson(400, "JSON body required");
    return;
  }
  DynamicJsonDocument doc(1024);
  DeserializationError error = deserializeJson(doc, server.arg("plain"));
  if (error) {
    sendErrorJson(400, String("Invalid JSON: ") + error.c_str());
    return;
  }

  if (!doc["eco"].isNull()) {
    setEcoMode(doc["eco"].as<bool>(), true);
  }

  DynamicJsonDocument response(512);
  response["ok"] = true;
  response["eco"] = ecoMode;
  response["cpu_mhz"] = getCpuFrequencyMhz();
  response["led"] = ledOn;
  response["brightness"] = ledBrightness;
  String out;
  serializeJson(response, out);
  server.send(200, "application/json; charset=utf-8", out);
}

void handleNetworkPost() {
  if (!server.hasArg("plain")) {
    sendErrorJson(400, "JSON body required");
    return;
  }
  DynamicJsonDocument doc(2048);
  DeserializationError error = deserializeJson(doc, server.arg("plain"));
  if (error) {
    sendErrorJson(400, String("Invalid JSON: ") + error.c_str());
    return;
  }

  String action = doc["action"] | "connect";
  action.toLowerCase();

  if (action == "forget" || action == "disconnect") {
    forgetStaConnection();
    DynamicJsonDocument response(512);
    response["ok"] = true;
    response["message"] = "STA credentials removed";
    String out;
    serializeJson(response, out);
    server.send(200, "application/json; charset=utf-8", out);
    return;
  }

  String ssid = doc["ssid"].as<String>();
  String password = doc["password"].as<String>();
  ssid.trim();
  if (ssid.length() == 0 || ssid.length() > 32) {
    sendErrorJson(400, "SSID must be 1-32 characters");
    return;
  }
  if (password.length() > 64) {
    sendErrorJson(400, "Password must be 0-64 characters");
    return;
  }
  if (password.length() > 0 && password.length() < 8) {
    sendErrorJson(400, "WPA password must be at least 8 characters");
    return;
  }

  startStaConnection(ssid, password, true);
  if (currentScreen == SCREEN_SETTINGS) forceRedraw = true;

  DynamicJsonDocument response(512);
  response["ok"] = true;
  response["message"] = "Connection started";
  response["ssid"] = ssid;
  String out;
  serializeJson(response, out);
  server.send(200, "application/json; charset=utf-8", out);
}

void handleAiLast() {
  DynamicJsonDocument doc(10240);
  doc["ok"] = true;
  doc["response"] = lastAiResponse;
  doc["prompt"] = lastAiPrompt;
  doc["provider"] = lastAiProvider;
  doc["model"] = lastAiModel;
  doc["error"] = lastAiError;
  doc["has_response"] = aiHasResponse;
  doc["http_code"] = lastAiHttpCode;
  String out;
  serializeJson(doc, out);
  server.send(200, "application/json; charset=utf-8", out);
}

void handleAiPost() {
  if (!server.hasArg("plain")) {
    sendErrorJson(400, "JSON body required");
    return;
  }
  DynamicJsonDocument doc(8192);
  DeserializationError error = deserializeJson(doc, server.arg("plain"));
  if (error) {
    sendErrorJson(400, String("Invalid JSON: ") + error.c_str());
    return;
  }

  String provider = doc["provider"] | "groq";
  provider.toLowerCase();
  if (provider != "groq" && provider != "openrouter") {
    sendErrorJson(400, "Provider must be groq or openrouter");
    return;
  }

  String key = doc["key"].as<String>();
  String prompt = doc["prompt"].as<String>();
  String model = doc["model"].as<String>();
  key.trim();
  prompt.trim();
  model.trim();

  if (key.length() < 10) {
    sendErrorJson(400, "API key is required");
    return;
  }
  if (prompt.length() == 0) {
    sendErrorJson(400, "Prompt is required");
    return;
  }
  if (prompt.length() > 1200) {
    sendErrorJson(400, "Prompt is limited to 1200 characters");
    return;
  }
  if (model.length() == 0) {
    model = defaultModelFor(provider);
  }
  if (model.length() > 80) {
    sendErrorJson(400, "Model name is too long");
    return;
  }

  aiBusy = true;
  aiLinesDirty = true;
  forceRedraw = true;
  // The HTTPS call blocks the main loop; stop any notification outputs first
  // so the motor and buzzer cannot stay energised during the request.
  buzzerOff();
  hapticOff();
  if (currentScreen == SCREEN_AI) {
    drawAiScreen();
  }

  String response;
  String aiError;
  int httpCode = 0;
  if (prefsReady && key.length() >= 10) {
    Preferences p;
    if (p.begin("console", false)) {
      p.putString("ai_key", key);
      p.putString("ai_prov", provider);
      p.putString("ai_model", model);
      p.end();
    }
  }
  bool success = performAiRequest(provider, key, prompt, model, response, aiError, httpCode);

  aiBusy = false;
  lastAiHttpCode = httpCode;
  lastAiPrompt = prompt;
  lastAiProvider = provider;
  lastAiModel = model;

  if (success) {
    lastAiResponse = response;
    lastAiError = "";
    aiHasResponse = true;
  } else {
    lastAiError = aiError;
    lastAiResponse = "AI ERROR\n" + aiError;
    aiHasResponse = false;
  }

  bool logged = appendAiLog(provider, model, prompt,
                            success ? response : aiError,
                            success, httpCode);

  aiLinesDirty = true;
  forceRedraw = true;

  DynamicJsonDocument result(8192);
  result["ok"] = success;
  result["provider"] = provider;
  result["model"] = model;
  result["http_code"] = httpCode;
  result["logged"] = logged;
  if (success) {
    result["response"] = response;
  } else {
    result["error"] = aiError;
  }
  String out;
  serializeJson(result, out);
  server.send(success ? 200 : 502, "application/json; charset=utf-8", out);
}

void handleClearMessages() {
  clearMessages();
  DynamicJsonDocument response(256);
  response["ok"] = true;
  String out;
  serializeJson(response, out);
  server.send(200, "application/json; charset=utf-8", out);
}

void handleReboot() {
  DynamicJsonDocument response(256);
  response["ok"] = true;
  response["message"] = "Rebooting";
  String out;
  serializeJson(response, out);
  server.send(200, "application/json; charset=utf-8", out);
  rebootAt = millis() + 1500;
}

// ===========================================================================
// SETUP
// ===========================================================================
// ---------------------------------------------------------------------------
// Boot show: buzzer melody + blinking yellow LED while the OS comes up
// ---------------------------------------------------------------------------
// Both outputs sit on exactly the schematic's pins: buzzer on GPIO26
// (through the 820R resistor) and the yellow LED on GPIO25 (through 220R).
// The melody is non-blocking: bootStep() is pumped from the retry loops so
// the SD mount and the Wi-Fi start still run on time.

struct BootNote {
  uint16_t freq;    // 0 = rest
  uint16_t ms;
};

const BootNote BOOT_TUNE[] = {
  {523, 90},   // C5
  {659, 90},   // E5
  {784, 90},   // G5
  {1047, 160}, // C6
  {0, 60},
  {784, 90},
  {1047, 260},
  {0, 40},
  {1319, 140}, // E6
  {1047, 120},
  {1568, 220}  // G6  (ready)
};
constexpr uint8_t BOOT_TUNE_LEN =
    (uint8_t)(sizeof(BOOT_TUNE) / sizeof(BOOT_TUNE[0]));

uint8_t  bootNoteIndex = 0;
uint32_t bootNoteStart = 0;
bool     bootTuneActive = false;
uint32_t bootLedStart = 0;
bool     bootShowActive = false;
uint8_t  bootLedPhase = 0;
uint8_t  bootSavedBrightness = 0;
bool     bootBuzzerChecked = false;

// Buzzer check first: if the board has a passive buzzer the boot melody is
// audible; if it is an active (self-oscillating) type the tone pin does
// nothing, so the LED blink still gives visible start-up feedback.
void bootShowBegin() {
  bootShowActive = true;
  bootTuneActive = true;
  bootNoteIndex = 0;
  bootNoteStart = millis();
  bootLedStart = millis();
  bootLedPhase = 0;
  bootSavedBrightness = ledBrightness;
  if (BOOT_TUNE[0].freq) buzzerTone(BOOT_TUNE[0].freq);
  Serial.println("[BOOT] start-up tune + LED blink");
}

// Drive the LED to a raw duty independent of the saved brightness setting.
void bootLedRaw(uint8_t duty) {
  uint32_t value = duty;
  if (ecoMode) value = (value * 25UL) / 100UL;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PIN_LED, (uint16_t)value);
#else
  ledcWrite(LED_LEDC_CHANNEL, (uint16_t)value);
#endif
}

// Call often: advances the melody and the LED blink. Returns immediately if
// the show has finished, so it stays cheap inside loops.
void bootStep() {
  if (!bootShowActive) return;
  uint32_t now = millis();

  // --- melody -------------------------------------------------------------
  if (bootTuneActive) {
    const BootNote& note = BOOT_TUNE[bootNoteIndex];
    if (now - bootNoteStart >= note.ms) {
      bootNoteIndex++;
      bootNoteStart = now;
      if (bootNoteIndex >= BOOT_TUNE_LEN) {
        bootTuneActive = false;
        buzzerOff();
      } else if (BOOT_TUNE[bootNoteIndex].freq) {
        buzzerTone(BOOT_TUNE[bootNoteIndex].freq);
      } else {
        buzzerOff();
      }
    }
  }

  // --- LED blink: 3 quick flashes, then a heartbeat -----------------------
  uint32_t elapsed = now - bootLedStart;
  if (elapsed < 1800) {
    uint8_t phase = (uint8_t)((elapsed / 150) & 0x03);
    if (phase != bootLedPhase) {
      bootLedPhase = phase;
      bootLedRaw((phase == 0 || phase == 2) ? 255 : 0);
    }
  } else {
    // Slow pulse until bootShowEnd(): looks alive, costs nothing.
    uint8_t duty = (uint8_t)((sin((now % 2000) * 0.00314159f) + 1.0f) * 110.0f);
    bootLedRaw(duty);
  }
}

void bootShowEnd() {
  bootShowActive = false;
  bootTuneActive = false;
  buzzerOff();
  // Three short confirm blips, then hand the LED back to the saved setting.
  for (uint8_t i = 0; i < 3; i++) {
    buzzerTone(1800);
    bootLedRaw(255);
    delay(45);
    buzzerOff();
    bootLedRaw(0);
    delay(45);
  }
  ledBrightness = bootSavedBrightness;
  applyLedOutput();   // restores the user's LED state/brightness
  Serial.println("[BOOT] show complete");
}

void drawSplashScreen() {
  releaseSpiBus();
  tft.fillScreen(C_BG);
  tft.drawRoundRect(8, 8, 144, 112, 7, C_ACCENT);
  tft.setTextSize(2);
  tft.setTextColor(C_ACCENT);
  tft.setCursor(24, 23);
  tft.print("ESP32");
  tft.setTextColor(C_TEXT);
  tft.setCursor(24, 43);
  tft.print("CONSOLE");
  tft.setTextSize(1);
  tft.setTextColor(C_MUTED);
  tft.setCursor(24, 68);
  tft.print("HANDHELD / IOT HUB");
  tft.setTextColor(C_GREEN);
  tft.setCursor(24, 84);
  tft.print("Booting...");
}

void splashStatus(const char* text) {
  tft.fillRect(20, 102, 120, 10, C_BG);
  tft.setTextSize(1);
  tft.setTextColor(C_YELLOW);
  tft.setCursor(24, 103);
  tft.print(text);
}

void registerRoutes() {
  server.on("/", HTTP_GET, handleRoot);
  server.on("/api/status", HTTP_GET, handleStatus);
  server.on("/api/message", HTTP_POST, handleMessagePost);
  server.on("/api/led", HTTP_POST, handleLedPost);
  server.on("/api/power", HTTP_POST, handlePowerPost);
  server.on("/api/network", HTTP_POST, handleNetworkPost);
  server.on("/api/weather", HTTP_GET, handleWeatherGet);
  server.on("/api/weather", HTTP_POST, handleWeatherPost);
  server.on("/api/todos", HTTP_GET, handleTodosGet);
  server.on("/api/todos", HTTP_POST, handleTodosPost);
  server.on("/api/ai", HTTP_POST, handleAiPost);
  server.on("/api/ai/last", HTTP_GET, handleAiLast);
  server.on("/api/messages/clear", HTTP_POST, handleClearMessages);
  server.on("/api/reboot", HTTP_POST, handleReboot);
  server.on("/api/inputs", HTTP_GET, handleInputs);
  server.on("/api/inputs/calibrate", HTTP_POST, handleInputsCalibrate);
  server.on("/api/beep", HTTP_POST, handleBeepPost);
  // Multipart upload callback streams ROM bytes directly to the SD card.
  server.enableCORS(true);
  server.on("/api/sd/upload", HTTP_POST, handleSdUpload, handleSdUploadChunk);
  server.on("/api/sd/list", HTTP_GET, handleSdList);
  server.on("/api/books/upload", HTTP_POST, handleBookUpload, handleBookUploadChunk);
  server.on("/api/books/list", HTTP_GET, handleBooksList);
  server.onNotFound(handleNotFound);
}

void setup() {
  // -----------------------------------------------------------------------
  // BOOT-SAFE FIRST INSTRUCTIONS: keep both shared SPI devices deselected.
  // The output latch is set HIGH before the pin becomes an output so the
  // chip-select lines never glitch low during boot.
  // -----------------------------------------------------------------------
  digitalWrite(PIN_TFT_CS, HIGH);
  pinMode(PIN_TFT_CS, OUTPUT);
  digitalWrite(PIN_SD_CS, HIGH);
  pinMode(PIN_SD_CS, OUTPUT);

  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, HIGH);   // LED lights the instant power is applied

  Serial.begin(115200);
  delay(120);
  Serial.println();
  Serial.println("==============================================");
  Serial.println(" ESP32 Console Hub - Handheld & IoT Smart Hub");
  Serial.print(" Firmware ");
  Serial.println(FW_VERSION);
  Serial.println("==============================================");

  btnSelect.begin(PIN_SW1);
  btnBack.begin(PIN_SW2);
  btnJoy.begin(PIN_JOY_SW);
  joystick.begin();

  loadSettings();
  lastAiResponse.reserve(AI_RESPONSE_MAX + 64);
  lastAiPrompt.reserve(1280);
  lastAiError.reserve(512);

  initPwmOutputs();
  setCpuFrequencyMhz(ecoMode ? 80 : 240);
  applyLedOutput();
  // Start-up feedback: melody on the buzzer (GPIO26) and a blinking LED
  // (GPIO25). Runs in the background so SD/Wi-Fi still boot on time.
  bootShowBegin();

  SPI.begin(PIN_SPI_SCK, PIN_SPI_MISO, PIN_SPI_MOSI, PIN_TFT_CS);

  tft.initR(TFT_INIT_MODE);
  tft.setRotation(1);
  tft.setTextWrap(false);
  tft.fillScreen(C_BG);
  drawSplashScreen();
  delay(250);

  bootStep();
  splashStatus("Mounting SD card...");
  initSdCard();
  bootStep();

  splashStatus("Starting Wi-Fi...");
  setupWifi();
  bootStep();
  // Apply the saved power profile after the radio has been started.
  WiFi.setSleep(ecoMode);
  WiFi.setTxPower(ecoMode ? WIFI_POWER_8_5dBm : WIFI_POWER_19_5dBm);

  splashStatus("Starting web server...");
  registerRoutes();
  server.begin();
  Serial.print("[WEB] Dashboard: http://");
  Serial.println(WiFi.softAPIP());

  randomSeed(esp_random());
  splashStatus("Ready.");
  bootShowEnd();
  delay(200);

  currentScreen = SCREEN_MENU;
  menuIndex = 0;
  forceRedraw = false;
  drawMenuScreen();

  Serial.println("[READY] Joystick + switches active");
  Serial.println("[READY] AP active; password is shown in startup log");
}

// ===========================================================================
// MAIN LOOP
// ===========================================================================
void loop() {
  server.handleClient();
  updateBuzzer();
  updateHaptic();
  maintainWifi();
  maintainSdCard();
  checkReminders();

  if (rebootAt != 0 && (int32_t)(millis() - rebootAt) >= 0) {
    Serial.println("[SYS] Rebooting...");
    delay(100);
    ESP.restart();
  }

  btnSelect.update();
  btnBack.update();
  btnJoy.update();
  joystick.update();

  // The emulator owns the display while it runs. Wi-Fi, web server, buzzer
  // and SD maintenance above keep running between frames.
  if (currentScreen == SCREEN_EMULATOR) {
    runGameBoyFrame();
    delay(0);
    return;
  }

  if (popupActive) {
    if ((int32_t)(millis() - popupUntil) >= 0) {
      popupActive = false;
      forceRedraw = true;
      joystick.clearEdges();
    } else {
      bool closePopup = consumeSelect();
      if (consumeBack()) closePopup = true;
      if (closePopup) {
        popupActive = false;
        forceRedraw = true;
        joystick.clearEdges();
      }
    }

    if (popupActive) {
      if (popupDirty) {
        drawPopup();
      }
      delay(1);
      return;
    }
  }

  if (forceRedraw) {
    drawCurrentScreen();
    forceRedraw = false;
  }

  if (currentScreen == SCREEN_JOY_CAL) {
    updateCalibration();
  }

  if (currentScreen == SCREEN_GAME) {
    handleGameInput();
    if (currentScreen == SCREEN_GAME) {
      updateSnakeGame();
    }
  } else if (currentScreen == SCREEN_RETRO_RUN) {
    // Built-in Retro-Go games own the input: they run at their own frame
    // rate, so they must not depend on the generic polling below.
    handleRetroRunInput();
    if (currentScreen == SCREEN_RETRO_RUN) {
      updateRetroGame();
      retroRunInput = true;
    }
  } else if (currentScreen == SCREEN_STOCK_ARCADE) {
    handleStockArcadeInput();
    if (currentScreen == SCREEN_STOCK_ARCADE) updateStockArcadeGame();
    retroRunInput = true;
  } else if (currentScreen == SCREEN_STOCK_MAZE) {
    handleMazeInput();
    retroRunInput = true;
  } else if (currentScreen == SCREEN_STOCK_DOOM) {
    handleDoomInput();
    if (currentScreen == SCREEN_STOCK_DOOM) updateDoomGame();
    // A serial dump of the raycast lets the map and the math be checked
    // without looking at the screen (115200 baud, one frame only).
    static bool doomDumped = false;
    if (!doomDumped && millis() > 3000) {
      doomDumped = true;
      doomDumpDebug();
    }
    retroRunInput = true;
  } else {
    handleScreenInput();
  }

  if (forceRedraw) {
    drawCurrentScreen();
    forceRedraw = false;
  }

  // do not clear the edge flags a game still has to read this iteration
  if (!retroRunInput) joystick.clearEdges();
  retroRunInput = false;

  if (currentScreen == SCREEN_SETTINGS && !popupActive &&
      (millis() - lastSettingsRefresh) > 2500) {
    drawSettingsScreen();
  }

  // Yield to the Wi-Fi/IDLE tasks and avoid a hot spin when the UI is idle.
  delay(1);
}
