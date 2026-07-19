// ============================================================================
// ApexTrail — ESP32 Hiking Navigation Firmware v1.7 (Wireless Wi-Fi Sync Ready)
// ============================================================================

#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <TFT_eSPI.h>
#include <TinyGPSPlus.h>
#include <Adafruit_BMP280.h>
#include <SD.h>
#include <FS.h>
#include <WiFi.h>
#include <WebServer.h>

// ─── Pin Configuration ──────────────────────────────────────────────────────
#define SD_CS            5     // SD Card chip select
#define GPS_RX          16     // GPS module TX -> ESP32 RX2
#define GPS_TX          17     // GPS module RX -> ESP32 TX2
#define BTN_MODE        34     // Toggle Navigation <-> Menu
#define BTN_TAG         35     // Quick-tag "Rawan Sesat" (emergency)

// ─── Timing Constants (milliseconds) ────────────────────────────────────────
#define LOG_INTERVAL_MS      10000   // Auto-log setiap 10 detik
#define SENSOR_READ_MS        1000   // Baca sensor setiap 1 detik
#define DISPLAY_REFRESH_MS     500   // Refresh tampilan setiap 500ms
#define DEBOUNCE_MS            200   // Debounce tombol fisik
#define TAG_CONFIRM_MS        2000   // Durasi layar konfirmasi tag
#define SPLASH_DURATION_MS    2500   // Durasi splash screen
#define TOUCH_THRESHOLD        600   // Sensitivitas sentuhan XPT2046

// ─── Timezone ───────────────────────────────────────────────────────────────
#define UTC_OFFSET_HOURS  7   // WIB (Waktu Indonesia Barat = UTC+7)

// ─── GPS Simulation Mode ───────────────────────────────────────────────────
#define SIMULATE_GPS      1   // Set ke 1 untuk simulasi koordinat GPS (berguna jika hardware GPS rusak/tidak dipasang)

// ─── Color Palette ──────────────────────────────────────────────────────────
#define COL_BG          0x0000   // Hitam
#define COL_CARD        0x18C3   // Abu gelap
#define COL_CARD_EDGE   0x2945   // Abu sedikit terang
#define COL_ACCENT      0xCFE0   // Lime neon #CCFF00
#define COL_TEXT        0xFFFF   // Putih
#define COL_DIM         0x7BEF   // Abu medium
#define COL_RED         0xF800   // Merah — Rawan Sesat
#define COL_BLUE        0x04DF   // Biru — Sumber Air
#define COL_GREEN       0x07E0   // Hijau — Camp
#define COL_YELLOW      0xFFE0   // Kuning — Puncak
#define COL_OK          0x47E0   // Hijau terang

// ─── Label Definitions ──────────────────────────────────────────────────────
enum PointLabel : uint8_t {
  LABEL_NAV_LOG = 0,
  LABEL_RAWAN_SESAT,
  LABEL_SUMBER_AIR,
  LABEL_CAMP,
  LABEL_PUNCAK
};

const char* const LABEL_CSV[] = { "NAV_LOG", "RAWAN_SESAT", "SUMBER_AIR", "CAMP", "PUNCAK" };
const char* const LABEL_TFT[] = { "Auto Log", "Rawan Sesat", "Sumber Air", "Camp", "Puncak" };
const char* const LABEL_NOTE[] = { "Auto Log", "Manual Tag via TFT", "Manual Tag via TFT", "Manual Tag via TFT", "Manual Tag via TFT" };
const uint16_t LABEL_COLOR[] = { COL_ACCENT, COL_RED, COL_BLUE, COL_GREEN, COL_YELLOW };

// ─── State Machine ──────────────────────────────────────────────────────────
enum AppState : uint8_t {
  STATE_SPLASH,
  STATE_NAVIGATION,
  STATE_MENU,
  STATE_TAG_CONFIRM,
  STATE_SYNC_WIFI
};

struct TaggedPoint {
  double   lat;
  double   lon;
  float    alt;
  PointLabel label;
};

#define MAX_TAGGED_POINTS  100

// ─── Global Objects ─────────────────────────────────────────────────────────
TFT_eSPI       tft = TFT_eSPI();
TinyGPSPlus    gps;
HardwareSerial gpsSerial(2);
Adafruit_BMP280 bmp;
WebServer      server(80);           // Web Server lokal untuk sync nirkabel

// ─── Runtime State ──────────────────────────────────────────────────────────
AppState  currentState  = STATE_SPLASH;

double  curLat       = 0.0;
double  curLon       = 0.0;
float   curAlt       = 0.0;
float   curTemp      = 0.0;
float   curSpeed     = 0.0;
float   curCourse    = 0.0;
int     curSats      = 0;
bool    gpsFix       = false;
bool    bmpOK        = false;
bool    sdOK         = false;

int gpsY = 0, gpsMo = 0, gpsD = 0;
int gpsH = 0, gpsMi = 0, gpsS = 0;

TaggedPoint  tagged[MAX_TAGGED_POINTS];
int          tagCount       = 0;
float        nearDist       = -1.0f;
float        nearBearing    = 0.0f;
int          nearIdx        = -1;

int          logCount       = 0;
String       csvFileName    = "";

unsigned long tLastLog      = 0;
unsigned long tLastSensor   = 0;
unsigned long tLastDisplay  = 0;
unsigned long tSplashStart  = 0;
unsigned long tTagConfirm   = 0;

unsigned long tBtnMode      = 0;
unsigned long tBtnTag       = 0;
bool          btnModePrev   = HIGH;
bool          btnTagPrev    = HIGH;

PointLabel    lastTagLabel   = LABEL_NAV_LOG;
bool          fullRedraw     = true;
uint16_t touchCal[5] = { 350, 3500, 250, 3550, 1 };

// ─── Forward Declarations ───────────────────────────────────────────────────
void stateSplash();
void stateNavigation();
void stateMenu();
void stateTagConfirm();
void stateSyncWifi();

void startWifiSync();
void stopWifiSync();
void handleSync();

void feedGPS();
void readSensors();
void screenSplash();
void screenNav();
void screenMenu();
void screenTagOK(PointLabel lbl);
void drawHeader(const char* title);
void drawStatusBadges();
void sdInit();
String sdMakeFileName();
void sdWriteHeader();
void sdLogRow(PointLabel lbl, const char* note);
void doTag(PointLabel lbl, const char* note);
float geoDistance(double lat1, double lon1, double lat2, double lon2);
float geoBearing(double lat1, double lon1, double lat2, double lon2);
void updateNearest();
const char* compassDir(float deg);
void pollButtons();
bool pollTouch(uint16_t &x, uint16_t &y);
int touchToCell(uint16_t x, uint16_t y);
String isoTimestamp();

// ════════════════════════════════════════════════════════════════════════════
//  setup()
// ════════════════════════════════════════════════════════════════════════════
void setup() {
  Serial.begin(115200);
  Serial.println(F("\n══════════════════════════════════"));
  Serial.println(F("  ApexTrail Firmware v1.7"));
  Serial.println(F("══════════════════════════════════"));

  pinMode(15, OUTPUT);     // TFT_CS
  pinMode(5,  OUTPUT);     // SD_CS
  pinMode(27, OUTPUT);     // TOUCH_CS

  digitalWrite(15, HIGH);
  digitalWrite(5,  HIGH);
  digitalWrite(27, HIGH);

  sdInit();
  delay(100);

  pinMode(BTN_MODE, INPUT);
  pinMode(BTN_TAG,  INPUT);

  if (bmp.begin(0x76) || bmp.begin(0x77)) {
    bmpOK = true;
    bmp.setSampling(
      Adafruit_BMP280::MODE_NORMAL,
      Adafruit_BMP280::SAMPLING_X2,
      Adafruit_BMP280::SAMPLING_X16,
      Adafruit_BMP280::FILTER_X16,
      Adafruit_BMP280::STANDBY_MS_500
    );
    Serial.println(F("[BMP280] Sensor ready (I2C)"));
  } else {
    Serial.println(F("[BMP280] WARNING — sensor tidak terdeteksi!"));
  }

  tft.init();
  tft.setRotation(0);
  tft.fillScreen(COL_BG);
  tft.setTouch(touchCal);
  Serial.println(F("[TFT]    ILI9341 ready (240x320, portrait)"));

  screenSplash();
  tSplashStart = millis();

  gpsSerial.begin(9600, SERIAL_8N1, GPS_RX, GPS_TX);
  Serial.println(F("[GPS]    UART2 ready (RX=16 TX=17 @9600baud)"));
  Serial.println(F("[BOOT]   Semua modul terinisialisasi.\n"));
}

// ════════════════════════════════════════════════════════════════════════════
//  loop()
// ════════════════════════════════════════════════════════════════════════════
void loop() {
  unsigned long now = millis();

  feedGPS();

  if (now - tLastSensor >= SENSOR_READ_MS) {
    readSensors();
    tLastSensor = now;
  }

  // pollButtons(); // Dinonaktifkan sementara karena belum dipasang resistor pull-up fisik

  switch (currentState) {
    case STATE_SPLASH:       stateSplash();      break;
    case STATE_NAVIGATION:   stateNavigation();  break;
    case STATE_MENU:         stateMenu();        break;
    case STATE_TAG_CONFIRM:  stateTagConfirm();  break;
    case STATE_SYNC_WIFI:    stateSyncWifi();    break;
  }
}

void stateSplash() {
  if (millis() - tSplashStart >= SPLASH_DURATION_MS) {
    currentState = STATE_NAVIGATION;
    fullRedraw = true;
  }
}

void stateNavigation() {
  unsigned long now = millis();

  if (fullRedraw || (now - tLastDisplay >= DISPLAY_REFRESH_MS)) {
    screenNav();
    if (fullRedraw) fullRedraw = false;
    tLastDisplay = now;
  }

  if (sdOK && gpsFix && (now - tLastLog >= LOG_INTERVAL_MS)) {
    sdLogRow(LABEL_NAV_LOG, "Auto Log");
    logCount++;
    tLastLog = now;
  }

  uint16_t tx, ty;
  if (pollTouch(tx, ty)) {
    if (ty >= 260 && ty <= 305) {
      if (tx >= 15 && tx <= 115) {
        // Klik WIFI SYNC
        currentState = STATE_SYNC_WIFI;
        startWifiSync();
        fullRedraw = true;
      } else if (tx >= 125 && tx <= 225) {
        // Klik TANDAI TITIK
        currentState = STATE_MENU;
        fullRedraw = true;
      }
    }
  }
}

void stateMenu() {
  if (fullRedraw) {
    screenMenu();
    fullRedraw = false;
  }

  uint16_t tx, ty;
  if (pollTouch(tx, ty)) {
    int cell = touchToCell(tx, ty);
    if (cell >= 0) {
      PointLabel lbl = (PointLabel)(cell + 1);
      doTag(lbl, "Manual Tag via TFT");
      lastTagLabel = lbl;
      currentState = STATE_TAG_CONFIRM;
      tTagConfirm = millis();
      fullRedraw = true;
    }
    if (ty <= 36 && tx >= 165) {
      currentState = STATE_NAVIGATION;
      fullRedraw = true;
    }
  }
}

void stateTagConfirm() {
  if (fullRedraw) {
    screenTagOK(lastTagLabel);
    fullRedraw = false;
  }
  if (millis() - tTagConfirm >= TAG_CONFIRM_MS) {
    currentState = STATE_NAVIGATION;
    fullRedraw = true;
  }
}

void feedGPS() {
  while (gpsSerial.available() > 0) {
    gps.encode(gpsSerial.read());
  }
}

void readSensors() {
#if SIMULATE_GPS
  static double simLat = -8.1079;
  static double simLon = 112.9222;
  simLat += (random(-30, 30) / 1000000.0);
  simLon += (random(-30, 30) / 1000000.0);
  curLat = simLat;
  curLon = simLon;
  gpsFix = true;
  curSats = 9;
  curSpeed = 3.5;
  curCourse += 5.0;
  if (curCourse >= 360.0) curCourse = 0.0;
  gpsY = 2026; gpsMo = 7; gpsD = 19;
  unsigned long totalSecs = millis() / 1000;
  gpsH = (totalSecs / 3600) % 24;
  gpsMi = (totalSecs / 60) % 60;
  gpsS = totalSecs % 60;
#else
  if (gps.location.isValid()) {
    curLat = gps.location.lat();
    curLon = gps.location.lng();
    gpsFix = true;
  } else {
    gpsFix = false;
  }
  if (gps.speed.isValid())      curSpeed  = gps.speed.kmph();
  if (gps.course.isValid())     curCourse = gps.course.deg();
  if (gps.satellites.isValid()) curSats   = gps.satellites.value();
  if (gps.date.isValid() && gps.time.isValid()) {
    gpsY  = gps.date.year();
    gpsMo = gps.date.month();
    gpsD  = gps.date.day();
    gpsH  = gps.time.hour();
    gpsMi = gps.time.minute();
    gpsS  = gps.time.second();
  }
#endif

  if (bmpOK) {
    curAlt  = bmp.readAltitude(1013.25);
    curTemp = bmp.readTemperature();
  }

  if (gpsFix && tagCount > 0) {
    updateNearest();
  }
}

void screenSplash() {
  tft.fillScreen(COL_BG);
  tft.fillRect(0, 0, 240, 3, COL_ACCENT);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(COL_ACCENT, COL_BG);
  tft.drawString("APEXTRAIL", 120, 115, 4);
  tft.setTextColor(COL_DIM, COL_BG);
  tft.drawString("Hiking Navigation System", 120, 148, 2);
  tft.drawString("v1.0.0 | ESP32 + ILI9341", 120, 172, 1);
  int infoY = 220;
  tft.setTextDatum(ML_DATUM);
  tft.drawString("GPS     ......  scanning", 30, infoY,      1);
  tft.drawString("BMP280  ......  ", 30, infoY + 14, 1);
  tft.setTextColor(bmpOK ? COL_ACCENT : COL_RED, COL_BG);
  tft.drawString(bmpOK ? "OK" : "FAIL", 160, infoY + 14, 1);
  tft.setTextColor(COL_DIM, COL_BG);
  tft.drawString("SD Card ......  ", 30, infoY + 28, 1);
  tft.fillRect(0, 317, 240, 3, COL_ACCENT);
}

void drawHeader(const char* title) {
  tft.fillRect(0, 0, 240, 28, COL_CARD);
  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(COL_ACCENT, COL_CARD);
  tft.drawString(title, 10, 14, 2);
}

void drawStatusBadges() {
  char buf[12];
  snprintf(buf, sizeof(buf), "SAT:%d", curSats);
  tft.setTextDatum(MR_DATUM);
  tft.setTextColor(gpsFix ? COL_ACCENT : COL_RED, COL_CARD);
  tft.drawString(buf, 188, 14, 1);
  tft.setTextColor(sdOK ? COL_ACCENT : COL_RED, COL_CARD);
  tft.drawString(sdOK ? "[SD]" : "[!SD]", 232, 14, 1);
}

void screenNav() {
  if (fullRedraw) {
    tft.fillScreen(COL_BG);
  }
  drawHeader("ApexTrail");
  drawStatusBadges();

  int cY = 34, cH = 80;
  if (fullRedraw) {
    tft.drawRoundRect(8, cY, 224, cH, 6, COL_ACCENT);
  }
  tft.fillRect(10, cY + 2, 220, cH - 4, COL_BG);
  tft.setTextDatum(TC_DATUM);
  tft.setTextColor(COL_DIM, COL_BG);
  tft.drawString("TITIK TERDEKAT", 120, cY + 6, 1);

  if (nearIdx >= 0 && gpsFix) {
    char distBuf[16];
    if (nearDist < 1.0f) {
      snprintf(distBuf, sizeof(distBuf), "%.0f M", nearDist * 1000.0f);
    } else {
      snprintf(distBuf, sizeof(distBuf), "%.2f KM", nearDist);
    }
    tft.setTextColor(COL_ACCENT, COL_BG);
    tft.drawString(distBuf, 120, cY + 28, 4);

    char bearBuf[48];
    snprintf(bearBuf, sizeof(bearBuf), "> %.0f' %s  |  %s", nearBearing, compassDir(nearBearing), LABEL_TFT[tagged[nearIdx].label]);
    tft.setTextColor(COL_DIM, COL_BG);
    tft.drawString(bearBuf, 120, cY + 62, 1);
  } else {
    tft.setTextColor(COL_DIM, COL_BG);
    tft.drawString(gpsFix ? "Belum ada titik ditandai" : "Mencari sinyal GPS...", 120, cY + 38, 2);
  }

  int dY = 124, dH = 22;
  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(COL_DIM, COL_BG);
  tft.drawString("LAT", 12, dY,          2);
  tft.drawString("LON", 12, dY + dH,     2);
  tft.drawString("ALT", 12, dY + dH * 2, 2);
  tft.drawString("SPD", 12, dY + dH * 3, 2);
  tft.drawString("TMP", 12, dY + dH * 4, 2);

  tft.setTextDatum(MR_DATUM);
  char vBuf[24];
  tft.fillRect(55, dY - 8, 178, dH, COL_BG);
  if (gpsFix) {
    tft.setTextColor(COL_TEXT, COL_BG);
    snprintf(vBuf, sizeof(vBuf), "%.6f", curLat);
  } else {
    tft.setTextColor(COL_RED, COL_BG);
    snprintf(vBuf, sizeof(vBuf), "No Fix");
  }
  tft.drawString(vBuf, 230, dY, 2);

  tft.fillRect(55, dY + dH - 8, 178, dH, COL_BG);
  if (gpsFix) {
    tft.setTextColor(COL_TEXT, COL_BG);
    snprintf(vBuf, sizeof(vBuf), "%.6f", curLon);
  } else {
    tft.setTextColor(COL_RED, COL_BG);
    snprintf(vBuf, sizeof(vBuf), "No Fix");
  }
  tft.drawString(vBuf, 230, dY + dH, 2);

  tft.fillRect(55, dY + dH * 2 - 8, 178, dH, COL_BG);
  tft.setTextColor(COL_TEXT, COL_BG);
  snprintf(vBuf, sizeof(vBuf), bmpOK ? "%.1f m" : "N/A", curAlt);
  tft.drawString(vBuf, 230, dY + dH * 2, 2);

  tft.fillRect(55, dY + dH * 3 - 8, 178, dH, COL_BG);
  snprintf(vBuf, sizeof(vBuf), "%.1f km/h", curSpeed);
  tft.drawString(vBuf, 230, dY + dH * 3, 2);

  tft.fillRect(55, dY + dH * 4 - 8, 178, dH, COL_BG);
  snprintf(vBuf, sizeof(vBuf), bmpOK ? "%.1f C" : "N/A", curTemp);
  tft.drawString(vBuf, 230, dY + dH * 4, 2);

  tft.drawFastHLine(12, 240, 216, COL_CARD_EDGE);
  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(COL_DIM, COL_BG);

  unsigned long nextSec = 0;
  if (tLastLog > 0 && sdOK) {
    unsigned long elapsed = millis() - tLastLog;
    nextSec = (elapsed < LOG_INTERVAL_MS) ? (LOG_INTERVAL_MS - elapsed) / 1000 : 0;
  }
  char sBuf[42];
  snprintf(sBuf, sizeof(sBuf), "Log: %d pts | Next: %lus", logCount, nextSec);
  tft.fillRect(12, 245, 216, 14, COL_BG);
  tft.drawString(sBuf, 12, 252, 1);

  tft.fillRect(12, 259, 216, 14, COL_BG);
  tft.setTextColor(sdOK ? COL_DIM : COL_RED, COL_BG);
  if (sdOK) {
    snprintf(sBuf, sizeof(sBuf), "SD: %s", csvFileName.c_str());
  } else {
    snprintf(sBuf, sizeof(sBuf), "SD: Tidak tersedia!");
  }
  tft.drawString(sBuf, 12, 266, 1);

  // ── Tombol "WIFI SYNC" & "TANDAI TITIK" ──
  int bY = 280, bH = 30;
  tft.fillRoundRect(15, bY, 100, bH, 6, COL_BLUE);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(COL_TEXT, COL_BLUE);
  tft.drawString("WIFI SYNC", 65, bY + bH / 2, 1);

  tft.fillRoundRect(125, bY, 100, bH, 6, COL_ACCENT);
  tft.setTextColor(COL_BG, COL_ACCENT);
  tft.drawString("TANDAI", 175, bY + bH / 2, 1);

  tft.fillRect(0, 317, 240, 3, COL_ACCENT);
}

void screenMenu() {
  tft.fillScreen(COL_BG);
  tft.fillRect(0, 0, 240, 32, COL_CARD);
  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(COL_ACCENT, COL_CARD);
  tft.drawString("TANDAI TITIK", 10, 16, 2);
  tft.setTextDatum(MR_DATUM);
  tft.setTextColor(COL_DIM, COL_CARD);
  tft.drawString("[KEMBALI]", 232, 16, 1);

  const int gX = 10, gY = 42, cW = 107, cH = 90, gap = 6;
  struct Cell { const char* line1; const char* line2; const char* icon; uint16_t color; };
  Cell cells[4] = {
    { "RAWAN",   "SESAT",  "!",  COL_RED    },
    { "SUMBER",  "AIR",    "~",  COL_BLUE   },
    { "CAMP",    NULL,     "A",  COL_GREEN  },
    { "PUNCAK",  NULL,     "^",  COL_YELLOW }
  };
  for (int i = 0; i < 4; i++) {
    int col = i % 2, row = i / 2;
    int cx = gX + col * (cW + gap), cy = gY + row * (cH + gap);
    tft.fillRoundRect(cx, cy, cW, cH, 6, COL_CARD);
    tft.drawRoundRect(cx, cy, cW, cH, 6, cells[i].color);
    tft.fillRect(cx + 3, cy + 1, cW - 6, 3, cells[i].color);
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(cells[i].color, COL_CARD);
    tft.drawString(cells[i].icon, cx + cW / 2, cy + 28, 4);
    tft.setTextColor(COL_TEXT, COL_CARD);
    if (cells[i].line2 != NULL) {
      tft.drawString(cells[i].line1, cx + cW / 2, cy + 58, 2);
      tft.drawString(cells[i].line2, cx + cW / 2, cy + 76, 2);
    } else {
      tft.drawString(cells[i].line1, cx + cW / 2, cy + 66, 2);
    }
  }

  tft.drawFastHLine(10, 240, 220, COL_CARD_EDGE);
  tft.setTextDatum(ML_DATUM);
  if (gpsFix) {
    char buf[40];
    tft.setTextColor(COL_DIM, COL_BG);
    snprintf(buf, sizeof(buf), "GPS: %.6f, %.6f", curLat, curLon);
    tft.drawString(buf, 12, 254, 2);
    snprintf(buf, sizeof(buf), "ALT: %.1f m  |  %.1f C", curAlt, curTemp);
    tft.drawString(buf, 12, 274, 2);
  } else {
    tft.setTextColor(COL_RED, COL_BG);
    tft.drawString("GPS: Mencari sinyal...", 12, 254, 2);
  }
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(COL_DIM, COL_BG);
  tft.drawString("Sentuh kotak untuk menandai titik", 120, 300, 1);
  tft.fillRect(0, 317, 240, 3, COL_ACCENT);
}

void screenTagOK(PointLabel lbl) {
  tft.fillScreen(COL_BG);
  int cy = 95;
  tft.fillCircle(120, cy, 32, COL_OK);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(COL_BG, COL_OK);
  tft.drawString("OK", 120, cy, 4);
  tft.setTextColor(COL_ACCENT, COL_BG);
  tft.drawString("TITIK DITANDAI!", 120, cy + 52, 2);
  tft.setTextColor(COL_DIM, COL_BG);
  tft.drawString("Label:", 120, cy + 82, 2);
  tft.setTextColor(LABEL_COLOR[lbl], COL_BG);
  tft.drawString(LABEL_TFT[lbl], 120, cy + 102, 2);
  if (gpsFix) {
    char buf[32];
    tft.setTextColor(COL_DIM, COL_BG);
    snprintf(buf, sizeof(buf), "%.6f, %.6f", curLat, curLon);
    tft.drawString(buf, 120, cy + 132, 2);
    snprintf(buf, sizeof(buf), "Alt: %.1f m", curAlt);
    tft.drawString(buf, 120, cy + 152, 2);
  }
  tft.setTextColor(sdOK ? COL_OK : COL_RED, COL_BG);
  tft.drawString(sdOK ? "Tersimpan ke SD Card" : "GAGAL: SD Card Error!", 120, cy + 182, 2);
  tft.setTextColor(COL_DIM, COL_BG);
  tft.drawString("Kembali otomatis...", 120, 295, 1);
  tft.fillRect(0, 317, 240, 3, COL_ACCENT);
}

void sdInit() {
  SPI.begin(18, 19, 23, SD_CS); 
  delay(100);
  if (SD.begin(SD_CS)) {
    sdOK = true;
    csvFileName = sdMakeFileName();
    String path = "/" + csvFileName;
    if (!SD.exists(path.c_str())) {
      sdWriteHeader();
    }
    Serial.print(F("[SD]     Card ready -> "));
    Serial.println(csvFileName);
  } else {
    sdOK = false;
    Serial.println(F("[SD]     WARNING — card tidak terdeteksi!"));
  }
}

String sdMakeFileName() {
  if (gpsY > 2000) {
    char buf[22];
    snprintf(buf, sizeof(buf), "APEX_%04d%02d%02d.csv", gpsY, gpsMo, gpsD);
    return String(buf);
  }
  return String("APEX_DATA.csv");
}

void sdWriteHeader() {
  String path = "/" + csvFileName;
  File f = SD.open(path.c_str(), FILE_WRITE);
  if (f) {
    f.println(F("Timestamp,Latitude,Longitude,Altitude,Label,Catatan"));
    f.close();
  }
}

void sdLogRow(PointLabel lbl, const char* note) {
  if (!sdOK) return;
  if (gpsY > 2000) {
    String newName = sdMakeFileName();
    if (newName != csvFileName) {
      csvFileName = newName;
      String path = "/" + csvFileName;
      if (!SD.exists(path.c_str())) {
        sdWriteHeader();
      }
    }
  }
  String path = "/" + csvFileName;
  File f = SD.open(path.c_str(), FILE_APPEND);
  if (f) {
    String ts = isoTimestamp();
    f.print(ts);            f.print(',');
    f.print(curLat, 6);     f.print(',');
    f.print(curLon, 6);     f.print(',');
    f.print(curAlt, 1);     f.print(',');
    f.print(LABEL_CSV[lbl]); f.print(',');
    f.println(note);
    f.close();
  }
}

void doTag(PointLabel lbl, const char* note) {
  sdLogRow(lbl, note);
  logCount++;
  if (tagCount < MAX_TAGGED_POINTS && gpsFix) {
    tagged[tagCount].lat   = curLat;
    tagged[tagCount].lon   = curLon;
    tagged[tagCount].alt   = curAlt;
    tagged[tagCount].label = lbl;
    tagCount++;
  }
}

float geoDistance(double lat1, double lon1, double lat2, double lon2) {
  const double R = 6371.0;
  double dLat = radians(lat2 - lat1);
  double dLon = radians(lon2 - lon1);
  double a = sin(dLat / 2.0) * sin(dLat / 2.0) + cos(radians(lat1)) * cos(radians(lat2)) * sin(dLon / 2.0) * sin(dLon / 2.0);
  double c = 2.0 * atan2(sqrt(a), sqrt(1.0 - a));
  return (float)(R * c);
}

float geoBearing(double lat1, double lon1, double lat2, double lon2) {
  double dLon = radians(lon2 - lon1);
  double y = sin(dLon) * cos(radians(lat2));
  double x = cos(radians(lat1)) * sin(radians(lat2)) - sin(radians(lat1)) * cos(radians(lat2)) * cos(dLon);
  float b = (float)degrees(atan2(y, x));
  return fmod(b + 360.0f, 360.0f);
}

void updateNearest() {
  float minD = 1e9f;
  int   minI = -1;
  for (int i = 0; i < tagCount; i++) {
    float d = geoDistance(curLat, curLon, tagged[i].lat, tagged[i].lon);
    if (d < minD) { minD = d; minI = i; }
  }
  nearDist = minD;
  nearIdx  = minI;
  if (minI >= 0) {
    nearBearing = geoBearing(curLat, curLon, tagged[minI].lat, tagged[minI].lon);
  }
}

const char* compassDir(float deg) {
  if (deg <  22.5f || deg >= 337.5f) return "N";
  if (deg <  67.5f) return "NE";
  if (deg < 112.5f) return "E";
  if (deg < 157.5f) return "SE";
  if (deg < 202.5f) return "S";
  if (deg < 247.5f) return "SW";
  if (deg < 292.5f) return "W";
  return "NW";
}

void pollButtons() {
  // Tombol fisik nonaktif
}

bool pollTouch(uint16_t &x, uint16_t &y) {
  if (tft.getTouch(&x, &y, TOUCH_THRESHOLD)) {
    delay(50);
    return true;
  }
  return false;
}

int touchToCell(uint16_t x, uint16_t y) {
  const int gX = 10, gY = 42, cW = 107, cH = 90, gap = 6;
  for (int i = 0; i < 4; i++) {
    int col = i % 2, row = i / 2;
    int cx = gX + col * (cW + gap), cy = gY + row * (cH + gap);
    if (x >= (uint16_t)cx && x <= (uint16_t)(cx + cW) && y >= (uint16_t)cy && y <= (uint16_t)(cy + cH)) {
      return i;
    }
  }
  return -1;
}

String isoTimestamp() {
  int lH = (gpsH + UTC_OFFSET_HOURS) % 24;
  int lD = gpsD;
  if (gpsH + UTC_OFFSET_HOURS >= 24) lD++;
  char buf[22];
  snprintf(buf, sizeof(buf), "%04d-%02d-%02dT%02d:%02d:%02d", gpsY, gpsMo, lD, lH, gpsMi, gpsS);
  return String(buf);
}

// ════════════════════════════════════════════════════════════════════════════
//  WIFI SYNC MODE STATE HANDLERS
// ════════════════════════════════════════════════════════════════════════════

void stateSyncWifi() {
  server.handleClient();
  uint16_t tx, ty;
  if (pollTouch(tx, ty)) {
    if (ty >= 260 && ty <= 305 && tx >= 20 && tx <= 220) {
      stopWifiSync();
      currentState = STATE_NAVIGATION;
      fullRedraw = true;
    }
  }
}

void startWifiSync() {
  tft.fillScreen(COL_BG);
  drawHeader("Wireless Sync Mode");
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(COL_ACCENT, COL_BG);
  tft.drawString("AP TRANSMITTER ACTIVE", 120, 60, 2);
  tft.setTextColor(COL_DIM, COL_BG);
  tft.drawString("Sambungkan HP ke Wi-Fi:", 120, 100, 1);
  tft.setTextColor(COL_TEXT, COL_BG);
  tft.drawString("SSID: ApexTrail-Device", 120, 125, 2);
  tft.drawString("Pass: apex12345", 120, 150, 2);
  tft.setTextColor(COL_DIM, COL_BG);
  tft.drawString("IP Address Server:", 120, 190, 1);
  tft.setTextColor(COL_ACCENT, COL_BG);
  tft.drawString("http://192.168.4.1/sync", 120, 215, 2);

  int bY = 260, bH = 30;
  tft.fillRoundRect(20, bY, 200, bH, 6, COL_CARD);
  tft.setTextColor(COL_TEXT, COL_CARD);
  tft.drawString("KEMBALI (BATAL)", 120, bY + bH / 2, 2);

  WiFi.softAP("ApexTrail-Device", "apex12345");
  server.on("/sync", handleSync);
  server.begin();
  Serial.println(F("[WIFI]   Access Point 'ApexTrail-Device' active. IP: 192.168.4.1"));
}

void stopWifiSync() {
  server.stop();
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_OFF);
  Serial.println(F("[WIFI]   Access Point & WebServer closed."));
}

void handleSync() {
  if (!sdOK) {
    server.send(500, "text/plain", "SD Card tidak terdeteksi!");
    return;
  }
  String path = "/" + csvFileName;
  File f = SD.open(path.c_str(), FILE_READ);
  if (!f) {
    server.send(404, "text/plain", "File log aktif tidak ditemukan!");
    return;
  }
  server.sendHeader("Content-Disposition", "attachment; filename=" + csvFileName);
  server.streamFile(f, "text/csv");
  f.close();
  Serial.printf("[WIFI]   File %s successfully sent to client.\n", csvFileName.c_str());
}
