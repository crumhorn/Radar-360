/*
 * ============================================================================
 *  RADAR 360 - Realtime ADS-B Airplane Radar & Live Weather (Lightweight Ed.)
 * ============================================================================
 *  [하드웨어]
 *   - Board   : ESP32-4848S040 (ESP32-S3, 4.0" 480x480 RGB LCD, ST7701S)
 *   - Touch   : GT911 Capacitive Touch (I2C SDA=19, SCL=45, Addr=0x5D)
 *   - Memory  : 16MB Flash, 8MB OPI PSRAM (Arduino IDE에서 OPI PSRAM 필수 활성화)
 *
 *  [주요 기능 및 안정화]
 *   1. 화면 흔들림 해결 : RGB PCLK 6MHz 최적화 (PSRAM/Wi-Fi 통신 시 DMA 충돌 방지)
 *   2. 초경량 지도 적용 : ArcGIS Dark Gray (3~10KB) 기본 적용 + Google Roadmap 선택
 *   3. Flight Radar     : 실시간 항공기 추적 (adsb.lol / adsb.fi / airplanes.live)
 *   4. Weather View     : Open-Meteo 실시간 기상 + 3일 예보 + RainViewer 강수 레이더
 *   5. 수동 OTA 업데이트: 웹 콘솔 System 탭에서 GitHub 원격 / 로컬 .bin 업데이트
 *      ※ 새 .bin 파일 생성 전 반드시 아래 FW_VERSION을 새 번호로 수정하세요!
 *
 *  [Arduino IDE 필수 설정]
 *   - Board            : ESP32S3 Dev Module
 *   - Flash Size       : 16MB (128Mb)
 *   - Flash Mode       : DIO
 *   - PSRAM            : OPI PSRAM
 *   - Partition Scheme : 16M Flash (3MB APP/9.9MB FATFS)  <-- OTA 필수
 *   - Upload Speed     : 115200
 * ============================================================================
 */

#include <Wire.h>
#define LGFX_USE_V1
#include <LovyanGFX.hpp>
#include <lgfx/v1/platforms/esp32s3/Panel_RGB.hpp>
#include <lgfx/v1/platforms/esp32s3/Bus_RGB.hpp>
#include <WiFi.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include <Update.h>
#include <HTTPUpdate.h>
#include <ArduinoJson.h>
#include <FFat.h>
#include <esp_heap_caps.h>
#include <math.h>
#include "time.h"
#include <algorithm>

// Home location defaults (Benglen ZH)
#define HOME_NAME "BENGLEN"
#define HOME_LAT  47.3604
#define HOME_LON  8.6378
#define HOME_TZ   "CET-1CEST,M3.5.0,M10.5.0/3"
#define HOME_TZ_LABEL "ZURICH (CET)"

// ==========================================
// 0. OTA 버전 관리 설정
// ==========================================
#define FW_VERSION "1.2.0"
#define MAP_STYLE_COUNT 4
#define RADAR_UA "Radar360/" FW_VERSION " (+https://github.com/crumhorn/Radar-360)"
// Update check points at this fork (crumhorn/Radar-360), not the original kojang07 repo
const char* GITHUB_VERSION_URL = "https://raw.githubusercontent.com/crumhorn/Radar-360/main/version.json";

String otaLatestVer = FW_VERSION;
String otaBinUrl    = "";
bool   otaAvailable = false;
volatile bool otaTriggerFlag = false;

// ==========================================
// 1. 설정 구조체 및 전역 객체
// ==========================================
const char* AP_SSID = "RADAR-360-Setup";

struct RadarConfig {
  // Network
  String ssid       = "";
  String pass       = "";
  String hostname   = "radar";

  // Radar & Map
  String presetName = HOME_NAME;
  double lat        = HOME_LAT;
  double lon        = HOME_LON;
  float  radiusKm   = 40.0f;
  int    refreshSec = 10;
  int    minAltFt   = 0;
  int    maxAltFt   = 60000;
  int    maxAc      = 24;
  int    mapStyle   = 0;      // 0: ArcGIS Dark Gray, 1: Google Roadmap, 2: Esri satellite, 3: swisstopo aerial photo (Switzerland)

  int    unitDist   = 0;      // 0: km, 1: nm
  int    unitAlt    = 1;      // 0: m,  1: ft
  int    unitSpeed  = 1;      // 0: km/h, 1: kt
  int    viewMode   = 0;      // 0: Flight radar, 1: Weather view

  bool   showMapBg     = true;
  bool   showScanLine  = true;
  bool   showCallsign  = true;
  bool   showAltitude  = true;
  bool   showHeading   = false;
  bool   showSpeed     = true;
  bool   showDistance  = false;
  bool   showAcType    = true;
  bool   showVectors   = true;

  // Weather
  bool   wxUseRadarLoc = true;
  double wxLat         = HOME_LAT;
  double wxLon         = HOME_LON;
  int    unitTemp      = 0;   // 0: Celsius, 1: Fahrenheit
  int    unitPrecip    = 0;   // 0: mm, 1: in
  bool   wxShowCards   = true;
  bool   wxFeelsLike   = true;
  bool   wxPrecip      = true;
  bool   wxHumidity    = true;
  bool   wxWind        = true;
  bool   wxPressure    = true;

  // Timezone
  String tzPosix       = HOME_TZ;
  String tzLabel       = HOME_TZ_LABEL;

  // System & OTA
  int    brightness    = 85;
  bool   autoOtaCheck  = false;

  // Auto-show the details page when a new plane becomes the nearest (0 = off)
  int    autoInfoSec   = 8;

  // Aircraft data: 0 = live on demand (tap LIVE for a session), 1 = always live,
  //                2 = local receiver (readsb / dump1090 / tar1090 aircraft.json on your network)
  int    dataMode      = 0;
  String localUrl      = "";    // e.g. http://192.168.1.50/tar1090/data/aircraft.json
  int    liveMin       = 30;    // length of a live session in minutes
  bool   prefetch      = false; // look up route/photo of the 3 nearest planes in advance

  // Recording + replay between live sessions
  bool   recordOn      = true;  // save live data to flash every 30 s
  bool   replayOn      = true;  // between sessions, replay the recording for this time of day
  int    bgSampleMin   = 0;     // between sessions, take one sample every N minutes to fill the recording (0 = off)
};

struct WeatherData {
  bool   valid       = false;
  float  tempC       = 0.0f;
  float  feelsLikeC  = 0.0f;
  int    humidity    = 0;
  int    cloudCover  = 0;
  float  precipMm    = 0.0f;
  float  windKmh     = 0.0f;
  float  gustKmh     = 0.0f;
  int    windDir     = 0;
  float  pressureHpa = 1013.0f;
  int    wmoCode     = 0;
  int    dayCode[3]  = {0, 0, 0};
  float  dayMaxC[3]  = {0, 0, 0};
  float  dayMinC[3]  = {0, 0, 0};
  int    dayPop[3]   = {0, 0, 0};
};

// Plane detail screen data (defined up here so Arduino's auto-prototypes can see them)
struct DetailInfo {
  bool   valid = false;
  bool   routeKnown = false;
  String airline, fromName, fromPlace, toName, toPlace;
  String acType, owner, reg;
};

struct CachedPlane {
  bool used = false;
  String hex, call;
  DetailInfo info;
  String photoUrl, thumbUrl;
  uint8_t* thumb = nullptr; int thumbLen = 0;
  unsigned long t = 0;
};

struct DetailJob {
  uint32_t id;
  String hex, call;
  bool cached = false;
  String photoUrl, thumbUrl;
  uint8_t* thumb = nullptr; int thumbLen = 0;
};

RadarConfig cfg;
WeatherData wxData, pendingWxData;
volatile bool pendingWxReady     = false;
volatile bool wxFetchInProgress  = false;
volatile bool fetchInProgress    = false;
volatile bool mapFetchInProgress = false;
volatile bool detailFetchInProgress = false;
volatile bool prefetchInProgress = false;

unsigned long lastWxFetchTime = 0;
const unsigned long WX_FETCH_INTERVAL = 600000UL;

Preferences preferences;
WebServer server(80);
DNSServer dnsServer;
bool isApMode = false;

int   currentMapZoom   = 8;
float effectiveRangeKm = 100.0f;
// What the screen shows (pinch-zoom / pan). Default = home with the chosen radius.
double viewLat = 0, viewLon = 0;
float  viewRadiusKm = 40.0f;
// Where the currently loaded map is centred and how big it is drawn
double mapLat = 0, mapLon = 0, mapS = 1.0;
bool   mapIsWx = false;
volatile bool mapFetchPending = false;
bool  mapLoaded        = false;

// PSRAM을 사용하는 ArduinoJson 커스텀 할당자 (v6 / v7 자동 호환)
#if ARDUINOJSON_VERSION_MAJOR >= 7
struct SpiRamAllocator : ArduinoJson::Allocator {
  void* allocate(size_t size) override { return heap_caps_malloc(size, MALLOC_CAP_SPIRAM); }
  void deallocate(void* pointer) override { heap_caps_free(pointer); }
  void* reallocate(void* ptr, size_t new_size) override { return heap_caps_realloc(ptr, new_size, MALLOC_CAP_SPIRAM); }
};
#else
struct SpiRamAllocator {
  void* allocate(size_t size) { return heap_caps_malloc(size, MALLOC_CAP_SPIRAM); }
  void deallocate(void* pointer) { heap_caps_free(pointer); }
  void* reallocate(void* ptr, size_t new_size) { return heap_caps_realloc(ptr, new_size, MALLOC_CAP_SPIRAM); }
};
using SpiRamJsonDocument = BasicJsonDocument<SpiRamAllocator>;
#endif

// ==========================================
// 2. ST7701S 3-Wire SPI 직접 초기화
// ==========================================
#define SPI_CS_PIN   39
#define SPI_SCK_PIN  48
#define SPI_SDA_PIN  47

void st7701_send(uint8_t data, bool is_cmd) {
  digitalWrite(SPI_CS_PIN, LOW);
  digitalWrite(SPI_SCK_PIN, LOW);
  digitalWrite(SPI_SDA_PIN, is_cmd ? LOW : HIGH);
  digitalWrite(SPI_SCK_PIN, HIGH);
  for (int i = 7; i >= 0; i--) {
    digitalWrite(SPI_SCK_PIN, LOW);
    digitalWrite(SPI_SDA_PIN, (data >> i) & 0x01);
    digitalWrite(SPI_SCK_PIN, HIGH);
  }
  digitalWrite(SPI_CS_PIN, HIGH);
}
void st7701_cmd(uint8_t cmd) { st7701_send(cmd, true); }
void st7701_dat(uint8_t dat) { st7701_send(dat, false); }

void st7701_init_panel() {
  pinMode(SPI_CS_PIN, OUTPUT);
  pinMode(SPI_SCK_PIN, OUTPUT);
  pinMode(SPI_SDA_PIN, OUTPUT);
  digitalWrite(SPI_CS_PIN, HIGH);
  digitalWrite(SPI_SCK_PIN, HIGH);
  delay(20);

  st7701_cmd(0xFF); st7701_dat(0x77); st7701_dat(0x01); st7701_dat(0x00); st7701_dat(0x00); st7701_dat(0x10);
  st7701_cmd(0xC0); st7701_dat(0x3B); st7701_dat(0x00);
  st7701_cmd(0xC1); st7701_dat(0x0D); st7701_dat(0x02);
  st7701_cmd(0xC2); st7701_dat(0x31); st7701_dat(0x05);
  st7701_cmd(0xCD); st7701_dat(0x00);

  st7701_cmd(0xB0);
  st7701_dat(0x00); st7701_dat(0x11); st7701_dat(0x18); st7701_dat(0x0E);
  st7701_dat(0x11); st7701_dat(0x06); st7701_dat(0x07); st7701_dat(0x08);
  st7701_dat(0x07); st7701_dat(0x22); st7701_dat(0x04); st7701_dat(0x12);
  st7701_dat(0x0F); st7701_dat(0xAA); st7701_dat(0x31); st7701_dat(0x18);

  st7701_cmd(0xB1);
  st7701_dat(0x00); st7701_dat(0x11); st7701_dat(0x19); st7701_dat(0x0E);
  st7701_dat(0x12); st7701_dat(0x07); st7701_dat(0x08); st7701_dat(0x08);
  st7701_dat(0x08); st7701_dat(0x22); st7701_dat(0x04); st7701_dat(0x11);
  st7701_dat(0x11); st7701_dat(0xA9); st7701_dat(0x32); st7701_dat(0x18);

  st7701_cmd(0xFF); st7701_dat(0x77); st7701_dat(0x01); st7701_dat(0x00); st7701_dat(0x00); st7701_dat(0x11);
  st7701_cmd(0xB0); st7701_dat(0x60);
  st7701_cmd(0xB1); st7701_dat(0x32);
  st7701_cmd(0xB2); st7701_dat(0x07);
  st7701_cmd(0xB3); st7701_dat(0x80);
  st7701_cmd(0xB5); st7701_dat(0x49);
  st7701_cmd(0xB7); st7701_dat(0x85);
  st7701_cmd(0xB8); st7701_dat(0x21);
  st7701_cmd(0xC1); st7701_dat(0x78);
  st7701_cmd(0xC2); st7701_dat(0x78);
  delay(20);

  st7701_cmd(0xE0); st7701_dat(0x00); st7701_dat(0x1B); st7701_dat(0x02);
  st7701_cmd(0xE1);
  st7701_dat(0x08); st7701_dat(0xA0); st7701_dat(0x00); st7701_dat(0x00);
  st7701_dat(0x07); st7701_dat(0xA0); st7701_dat(0x00); st7701_dat(0x00);
  st7701_dat(0x00); st7701_dat(0x44); st7701_dat(0x44);

  st7701_cmd(0xE2);
  st7701_dat(0x11); st7701_dat(0x11); st7701_dat(0x44); st7701_dat(0x44);
  st7701_dat(0xED); st7701_dat(0xA0); st7701_dat(0x00); st7701_dat(0x00);
  st7701_dat(0xEC); st7701_dat(0xA0); st7701_dat(0x00); st7701_dat(0x00);

  st7701_cmd(0xE3); st7701_dat(0x00); st7701_dat(0x00); st7701_dat(0x11); st7701_dat(0x11);
  st7701_cmd(0xE4); st7701_dat(0x44); st7701_dat(0x44);

  st7701_cmd(0xE5);
  st7701_dat(0x0A); st7701_dat(0xE9); st7701_dat(0xD8); st7701_dat(0xA0);
  st7701_dat(0x0C); st7701_dat(0xEB); st7701_dat(0xD8); st7701_dat(0xA0);
  st7701_dat(0x0E); st7701_dat(0xED); st7701_dat(0xD8); st7701_dat(0xA0);
  st7701_dat(0x10); st7701_dat(0xEF); st7701_dat(0xD8); st7701_dat(0xA0);

  st7701_cmd(0xE6); st7701_dat(0x00); st7701_dat(0x00); st7701_dat(0x11); st7701_dat(0x11);
  st7701_cmd(0xE7); st7701_dat(0x44); st7701_dat(0x44);

  st7701_cmd(0xE8);
  st7701_dat(0x09); st7701_dat(0xE8); st7701_dat(0xD8); st7701_dat(0xA0);
  st7701_dat(0x0B); st7701_dat(0xEA); st7701_dat(0xD8); st7701_dat(0xA0);
  st7701_dat(0x0D); st7701_dat(0xEC); st7701_dat(0xD8); st7701_dat(0xA0);
  st7701_dat(0x0F); st7701_dat(0xEE); st7701_dat(0xD8); st7701_dat(0xA0);

  st7701_cmd(0xEB);
  st7701_dat(0x02); st7701_dat(0x00); st7701_dat(0xE4); st7701_dat(0xE4);
  st7701_dat(0x88); st7701_dat(0x00); st7701_dat(0x40);

  st7701_cmd(0xEC); st7701_dat(0x3C); st7701_dat(0x00);

  st7701_cmd(0xED);
  st7701_dat(0xAB); st7701_dat(0x89); st7701_dat(0x76); st7701_dat(0x54);
  st7701_dat(0x02); st7701_dat(0xFF); st7701_dat(0xFF); st7701_dat(0xFF);
  st7701_dat(0xFF); st7701_dat(0xFF); st7701_dat(0xFF); st7701_dat(0x20);
  st7701_dat(0x45); st7701_dat(0x67); st7701_dat(0x98); st7701_dat(0xBA);

  st7701_cmd(0xFF); st7701_dat(0x77); st7701_dat(0x01); st7701_dat(0x00); st7701_dat(0x00); st7701_dat(0x00);
  st7701_cmd(0x3A); st7701_dat(0x60);
  st7701_cmd(0x36); st7701_dat(0x00);
  st7701_cmd(0x20);

  st7701_cmd(0x11);
  delay(120);
  st7701_cmd(0x29);
  delay(20);
}

// ==========================================
// 3. LovyanGFX Panel_RGB + GT911 터치 구성
// ==========================================
class LGFX : public lgfx::LGFX_Device {
public:
  lgfx::Bus_RGB     _bus;
  lgfx::Panel_RGB   _panel;
  lgfx::Light_PWM   _light;
  lgfx::Touch_GT911 _touch;

  LGFX(void) {
    {
      auto c = _panel.config();
      c.memory_width  = 480; c.memory_height = 480;
      c.panel_width   = 480; c.panel_height  = 480;
      c.offset_x = 0; c.offset_y = 0;
      _panel.config(c);
    }
    {
      auto c = _bus.config();
      c.panel = &_panel;
      c.pin_d0  = GPIO_NUM_4;  c.pin_d1  = GPIO_NUM_5;  c.pin_d2  = GPIO_NUM_6;
      c.pin_d3  = GPIO_NUM_7;  c.pin_d4  = GPIO_NUM_15; c.pin_d5  = GPIO_NUM_8;
      c.pin_d6  = GPIO_NUM_20; c.pin_d7  = GPIO_NUM_3;  c.pin_d8  = GPIO_NUM_46;
      c.pin_d9  = GPIO_NUM_9;  c.pin_d10 = GPIO_NUM_10; c.pin_d11 = GPIO_NUM_11;
      c.pin_d12 = GPIO_NUM_12; c.pin_d13 = GPIO_NUM_13; c.pin_d14 = GPIO_NUM_14;
      c.pin_d15 = GPIO_NUM_0;
      c.pin_henable = GPIO_NUM_18; c.pin_vsync = GPIO_NUM_17;
      c.pin_hsync   = GPIO_NUM_16; c.pin_pclk  = GPIO_NUM_21;
      c.freq_write = 6000000; // 6MHz로 하향 (화면 좌우 흔들림/DMA 충돌 방지)
      c.hsync_polarity = 1; c.hsync_front_porch = 10; c.hsync_pulse_width = 8; c.hsync_back_porch = 50;
      c.vsync_polarity = 1; c.vsync_front_porch = 10; c.vsync_pulse_width = 8; c.vsync_back_porch = 20;
      c.pclk_active_neg = 0; c.de_idle_high = 0; c.pclk_idle_high = 0;
      _bus.config(c);
      _panel.setBus(&_bus);
    }
    {
      auto c = _light.config();
      c.pin_bl = GPIO_NUM_38; c.freq = 44100; c.pwm_channel = 7;
      _light.config(c);
      _panel.setLight(&_light);
    }
    {
      auto c = _touch.config();
      c.x_min = 0;   c.x_max = 479;
      c.y_min = 0;   c.y_max = 479;
      c.pin_int  = -1;
      c.pin_rst  = -1;
      c.bus_shared = false;
      c.offset_rotation = 0;
      c.i2c_port = 0;
      c.i2c_addr = 0x5D;
      c.pin_sda  = GPIO_NUM_19;
      c.pin_scl  = GPIO_NUM_45;
      c.freq     = 400000;
      _touch.config(c);
      _panel.setTouch(&_touch);
    }
    setPanel(&_panel);
  }
};

LGFX lcd;
LGFX_Sprite radarCanvas(&lcd);
LGFX_Sprite mapBgSprite(&lcd);
LGFX_Sprite mapBgSprite2(&lcd);     // second buffer: new map is drawn here, then swapped in
LGFX_Sprite* mapFront = &mapBgSprite;
LGFX_Sprite* mapDrawTarget = &mapBgSprite;
LGFX_Sprite photoSprite(&lcd);   // aircraft photo for the detail screen

const int SCREEN_W = 480;
const int SCREEN_H = 480;
const int CX = 240;
const int CY = 240;
const int R  = 222;

float sweepAngle = 0;
unsigned long lastSweepUpdate = 0;
unsigned long lastApiFetchTime = 0;

// ---- Live sessions: fetch aircraft only while a session runs (or always, in "always live" mode)
const int LIVE_REFRESH_SEC = 5;        // update interval during a live session
const int LOCAL_REFRESH_SEC = 2;       // update interval from a local receiver (no API limits)
unsigned long liveUntil = 0;           // millis() when the current session ends (0 = none)
volatile int apiFailStreak = 0;        // consecutive failed fetches -> back off
bool liveJustStarted = false;          // clear replayed planes when a session starts
bool isLive() {
  return cfg.dataMode >= 1 || (liveUntil != 0 && (long)(liveUntil - millis()) > 0);
}
void startLiveSession() {
  liveUntil = millis() + (unsigned long)cfg.liveMin * 60000UL;
  if (liveUntil == 0) liveUntil = 1;
  apiFailStreak = 0;
  liveJustStarted = true;
  lastApiFetchTime = millis() - 3600000UL;   // fetch right away
}
unsigned long fetchIntervalMs() {
  unsigned long base = (cfg.dataMode == 2 ? LOCAL_REFRESH_SEC : cfg.dataMode == 1 ? cfg.refreshSec : LIVE_REFRESH_SEC) * 1000UL;
  int shift = min((int)apiFailStreak, 6);      // 2x, 4x ... after failures, max 5 minutes
  return min(base << shift, 300000UL);
}
const int TRAIL_WIDTH = 45;
const int SWEEP_SPEED = 40;

uint16_t greenBright, green, greenDim, greenDark;
uint16_t colSeaBg, colRiver, colAirport, colCardBg, colWxPanel, colWxBorder;

// 전방 선언
void startAircraftFetchBackground();
void startWeatherFetchBackground();
void clearRecordings();
void handleTap(int tx, int ty);
int nearestPlaneIndex();
void startMapFetchBackground();
void runApSetupPortal();

bool isAnyHttpsBusy() {
  return (mapFetchInProgress || fetchInProgress || wxFetchInProgress || detailFetchInProgress || prefetchInProgress);
}

// ==========================================
// 4. NVS 설정 불러오기 / 저장
// ==========================================
void saveConfig();
void loadConfig() {
  preferences.begin("radar360", true);
  cfg.ssid          = preferences.getString("ssid", "");
  cfg.pass          = preferences.getString("pass", "");
  cfg.hostname      = preferences.getString("host", "radar");
  cfg.presetName    = preferences.getString("preset", HOME_NAME);
  cfg.lat           = preferences.getDouble("lat", HOME_LAT);
  cfg.lon           = preferences.getDouble("lon", HOME_LON);
  cfg.radiusKm      = preferences.getFloat("radKm", 40.0f);
  cfg.refreshSec    = preferences.getInt("refSec", 10);
  cfg.minAltFt      = preferences.getInt("minAlt", 0);
  cfg.maxAltFt      = preferences.getInt("maxAlt", 60000);
  cfg.maxAc         = preferences.getInt("maxAc", 24);
  cfg.mapStyle      = constrain(preferences.getInt("mapSty", 0), 0, MAP_STYLE_COUNT - 1);
  cfg.unitDist      = preferences.getInt("uDist", 0);
  cfg.unitAlt       = preferences.getInt("uAlt", 1);
  cfg.unitSpeed     = preferences.getInt("uSpd", 1);
  cfg.viewMode      = constrain(preferences.getInt("viewM", 0), 0, 1);
  cfg.showMapBg     = preferences.getBool("sMap", true);
  cfg.showScanLine  = preferences.getBool("sScan", true);
  cfg.showCallsign  = preferences.getBool("sCall", true);
  cfg.showAltitude  = preferences.getBool("sAlt", true);
  cfg.showHeading   = preferences.getBool("sHdg", false);
  cfg.showSpeed     = preferences.getBool("sSpd", true);
  cfg.showDistance  = preferences.getBool("sDst", false);
  cfg.showAcType    = preferences.getBool("sTyp", true);
  cfg.showVectors   = preferences.getBool("sVec", true);

  cfg.wxUseRadarLoc = preferences.getBool("wxUseR", true);
  cfg.wxLat         = preferences.getDouble("wxLat", HOME_LAT);
  cfg.wxLon         = preferences.getDouble("wxLon", HOME_LON);
  cfg.unitTemp      = preferences.getInt("uTmp", 0);
  cfg.unitPrecip    = preferences.getInt("uPrc", 0);
  cfg.wxShowCards   = preferences.getBool("wxCard", true);
  cfg.wxFeelsLike   = preferences.getBool("wxFeel", true);
  cfg.wxPrecip      = preferences.getBool("wxPrc", true);
  cfg.wxHumidity    = preferences.getBool("wxHum", true);
  cfg.wxWind        = preferences.getBool("wxWnd", true);
  cfg.wxPressure    = preferences.getBool("wxPrs", true);

  cfg.tzPosix       = preferences.getString("tzPos", HOME_TZ);
  cfg.tzLabel       = preferences.getString("tzLbl", HOME_TZ_LABEL);
  cfg.brightness    = preferences.getInt("brt", 85);
  cfg.autoInfoSec   = constrain(preferences.getInt("autoInf", 8), 0, 60);
  cfg.dataMode      = constrain(preferences.getInt("dataM", 0), 0, 2);
  cfg.localUrl      = preferences.getString("locUrl", "");
  cfg.liveMin       = constrain(preferences.getInt("liveMin", 30), 5, 120);
  cfg.prefetch      = preferences.getBool("pref", false);
  cfg.recordOn      = preferences.getBool("recOn", true);
  cfg.replayOn      = preferences.getBool("repOn", true);
  cfg.bgSampleMin   = constrain(preferences.getInt("bgSmp", 0), 0, 30);
  cfg.autoOtaCheck  = preferences.getBool("autoOta", false);
  preferences.end();
}

// One-time switch to the home location (overrides the Korean defaults saved earlier)
void migrateToHomeLocation() {
  preferences.begin("radar360", true);
  int ver = preferences.getInt("homeVer", 0);
  preferences.end();
  if (ver >= 1) return;
  cfg.presetName = HOME_NAME; cfg.lat = HOME_LAT; cfg.lon = HOME_LON;
  cfg.wxUseRadarLoc = true; cfg.wxLat = HOME_LAT; cfg.wxLon = HOME_LON;
  cfg.radiusKm = 40.0f;
  cfg.tzPosix = HOME_TZ; cfg.tzLabel = HOME_TZ_LABEL;
  cfg.unitDist = 0; cfg.unitAlt = 0; cfg.unitSpeed = 0; // km, m, km/h
  saveConfig();
  preferences.begin("radar360", false); preferences.putInt("homeVer", 1); preferences.end();
}

void saveConfig() {
  preferences.begin("radar360", false);
  preferences.putString("ssid", cfg.ssid);
  preferences.putString("pass", cfg.pass);
  preferences.putString("host", cfg.hostname);
  preferences.putString("preset", cfg.presetName);
  preferences.putDouble("lat", cfg.lat);
  preferences.putDouble("lon", cfg.lon);
  preferences.putFloat("radKm", cfg.radiusKm);
  preferences.putInt("refSec", cfg.refreshSec);
  preferences.putInt("minAlt", cfg.minAltFt);
  preferences.putInt("maxAlt", cfg.maxAltFt);
  preferences.putInt("maxAc", cfg.maxAc);
  preferences.putInt("mapSty", cfg.mapStyle);
  preferences.putInt("uDist", cfg.unitDist);
  preferences.putInt("uAlt", cfg.unitAlt);
  preferences.putInt("uSpd", cfg.unitSpeed);
  preferences.putInt("viewM", cfg.viewMode);
  preferences.putBool("sMap", cfg.showMapBg);
  preferences.putBool("sScan", cfg.showScanLine);
  preferences.putBool("sCall", cfg.showCallsign);
  preferences.putBool("sAlt", cfg.showAltitude);
  preferences.putBool("sHdg", cfg.showHeading);
  preferences.putBool("sSpd", cfg.showSpeed);
  preferences.putBool("sDst", cfg.showDistance);
  preferences.putBool("sTyp", cfg.showAcType);
  preferences.putBool("sVec", cfg.showVectors);

  preferences.putBool("wxUseR", cfg.wxUseRadarLoc);
  preferences.putDouble("wxLat", cfg.wxLat);
  preferences.putDouble("wxLon", cfg.wxLon);
  preferences.putInt("uTmp", cfg.unitTemp);
  preferences.putInt("uPrc", cfg.unitPrecip);
  preferences.putBool("wxCard", cfg.wxShowCards);
  preferences.putBool("wxFeel", cfg.wxFeelsLike);
  preferences.putBool("wxPrc", cfg.wxPrecip);
  preferences.putBool("wxHum", cfg.wxHumidity);
  preferences.putBool("wxWnd", cfg.wxWind);
  preferences.putBool("wxPrs", cfg.wxPressure);

  preferences.putString("tzPos", cfg.tzPosix);
  preferences.putString("tzLbl", cfg.tzLabel);
  preferences.putInt("brt", cfg.brightness);
  preferences.putInt("autoInf", cfg.autoInfoSec);
  preferences.putInt("dataM", cfg.dataMode);
  preferences.putString("locUrl", cfg.localUrl);
  preferences.putInt("liveMin", cfg.liveMin);
  preferences.putBool("pref", cfg.prefetch);
  preferences.putBool("recOn", cfg.recordOn);
  preferences.putBool("repOn", cfg.replayOn);
  preferences.putInt("bgSmp", cfg.bgSampleMin);
  preferences.putBool("autoOta", cfg.autoOtaCheck);
  preferences.end();
}

// ==========================================
// 5. 초경량 지도 타일 (ArcGIS Dark / Google Roadmap) + RainViewer
// ==========================================
double deg2radD(double d) { return d * M_PI / 180.0; }
double rad2degD(double r) { return r * 180.0 / M_PI; }

void latLonToGlobalPx(double lat, double lon, int z, double &px, double &py) {
  double worldSize = 256.0 * (double)(1 << z);
  double latRad = deg2radD(constrain(lat, -85.0511, 85.0511));
  px = ((lon + 180.0) / 360.0) * worldSize;
  py = (1.0 - log(tan(latRad) + 1.0 / cos(latRad)) / M_PI) / 2.0 * worldSize;
}

// "World pixels" at zoom 0 (the whole earth = 256 px), Web-Mercator
double w0x(double lon) { return (lon + 180.0) / 360.0 * 256.0; }
double w0y(double lat) {
  double r = deg2radD(constrain(lat, -85.0511, 85.0511));
  return (1.0 - log(tan(r) + 1.0 / cos(r)) / M_PI) / 2.0 * 256.0;
}
double lonFromW0x(double x) { return x / 256.0 * 360.0 - 180.0; }
double latFromW0y(double y) { double n = M_PI * (1.0 - 2.0 * y / 256.0); return rad2degD(atan(sinh(n))); }
// Screen pixels per zoom-0 world pixel for the current view
double viewS() { return ((double)R / viewRadiusKm) * (40075.016686 * cos(deg2radD(cfg.lat)) / 256.0); }
bool isZoomed() { return viewRadiusKm < cfg.radiusKm * 0.98f; }
void resetView() { viewLat = cfg.lat; viewLon = cfg.lon; viewRadiusKm = cfg.radiusKm; }
// Keep the view inside the radar circle
void clampView() {
  const float MIN_VIEW_KM = 0.8f;
  viewRadiusKm = constrain(viewRadiusKm, min(MIN_VIEW_KM, cfg.radiusKm), cfg.radiusKm);
  double kx = 111.32 * cos(deg2radD(cfg.lat)), ky = 110.57;
  double dx = (viewLon - cfg.lon) * kx, dy = (viewLat - cfg.lat) * ky;
  double d = sqrt(dx * dx + dy * dy), maxD = cfg.radiusKm - viewRadiusKm;
  if (d > maxD) {
    double f = (d > 0.0001) ? maxD / d : 0;
    viewLon = cfg.lon + dx * f / kx; viewLat = cfg.lat + dy * f / ky;
  }
}

int calcAutoZoom(double lat, float radiusKm, bool isWeather) {
  double latRad = deg2radD(lat);
  double worldKmAtLat = 40075.016686 * cos(latRad);
  double idealScale = (worldKmAtLat * (double)R) / (256.0 * (double)radiusKm);
  int z = isWeather ? (int)round(log2(idealScale)) : (int)floor(log2(idealScale));
  if (isWeather) return constrain(z, 5, 7);
  return constrain(z, 6, 14);
}

void dimMapSprite(float factor) {
  uint16_t* buf = (uint16_t*)mapDrawTarget->getBuffer();
  if (!buf) return;
  uint32_t total = (uint32_t)SCREEN_W * (uint32_t)SCREEN_H;
  uint16_t scale = (uint16_t)(factor * 256.0f);
  for (uint32_t i = 0; i < total; i++) {
    uint16_t p = __builtin_bswap16(buf[i]);
    uint16_t r = (((p >> 11) & 0x1F) * scale) >> 8;
    uint16_t g = (((p >> 5)  & 0x3F) * scale) >> 8;
    uint16_t b = ((p         & 0x1F) * scale) >> 8;
    buf[i] = __builtin_bswap16((r << 11) | (g << 5) | b);
  }
}

bool downloadAndDrawTile(WiFiClientSecure &client, const String &url, int drawX, int drawY) {
  HTTPClient http;
  http.setConnectTimeout(6000);
  http.setTimeout(8000);
  http.setReuse(false);
  http.setUserAgent(RADAR_UA);

  bool ok = false;
  if (http.begin(client, url)) {
    int code = http.GET();
    if (code == 200) {
      int len = http.getSize();
      if (len > 100 && len < 150000) {
        uint8_t* buf = (uint8_t*)heap_caps_malloc(len, MALLOC_CAP_SPIRAM);
        if (buf) {
          WiFiClient* stream = http.getStreamPtr();
          int got = 0;
          unsigned long tStart = millis();
          while (got < len && millis() - tStart < 5000) {
            int avail = stream->available();
            if (avail > 0) got += stream->readBytes(buf + got, min(avail, len - got));
            else delay(2);
          }
          if (got == len) {
            if (buf[0] == 0xFF && buf[1] == 0xD8) {
              mapDrawTarget->drawJpg(buf, len, drawX, drawY);
              ok = true;
            } else if (buf[0] == 0x89 && buf[1] == 0x50) {
              mapDrawTarget->drawPng(buf, len, drawX, drawY);
              ok = true;
            }
          }
          heap_caps_free(buf);
        }
      }
    }
    http.end();
  }
  return ok;
}

String getRainViewerPath(WiFiClientSecure &client) {
  HTTPClient http;
  http.setConnectTimeout(5000);
  http.setTimeout(6000);
  http.setUserAgent(RADAR_UA);
  String path = "";
  if (http.begin(client, "https://api.rainviewer.com/public/weather-maps.json")) {
    if (http.GET() == 200) {
      String payload = http.getString();
#if ARDUINOJSON_VERSION_MAJOR >= 7
      JsonDocument doc;
#else
      DynamicJsonDocument doc(8192);
#endif
      if (!deserializeJson(doc, payload)) {
        JsonArray past = doc["radar"]["past"].as<JsonArray>();
        if (!past.isNull() && past.size() > 0) {
          path = past[past.size() - 1]["path"].as<String>();
        }
      }
    }
    http.end();
  }
  return path;
}

void fetchMapTiles() {
  if (WiFi.status() != WL_CONNECTED) return;

  bool isWx = (cfg.viewMode == 1);
  double targetLat, targetLon, wantS;
  int z;
  if (isWx) {
    targetLat = !cfg.wxUseRadarLoc ? cfg.wxLat : cfg.lat;
    targetLon = !cfg.wxUseRadarLoc ? cfg.wxLon : cfg.lon;
    z = calcAutoZoom(targetLat, cfg.radiusKm, true);
    wantS = (double)(1 << z);
  } else {
    targetLat = viewLat; targetLon = viewLon;      // snapshot of the current (zoomed) view
    wantS = viewS();
    z = constrain((int)floor(log2(wantS)), 6, 16);
  }
  double homePx, homePy;
  latLonToGlobalPx(targetLat, targetLon, z, homePx, homePy);

  int centerTx = (int)floor(homePx / 256.0);
  int centerTy = (int)floor(homePy / 256.0);
  int maxTile  = (1 << z);

  LGFX_Sprite* back = (mapFront == &mapBgSprite) ? &mapBgSprite2 : &mapBgSprite;
  LGFX_Sprite tmp(&lcd);
  tmp.setPsram(true); tmp.setColorDepth(16); tmp.setSwapBytes(false);
  bool haveTmp = tmp.createSprite(SCREEN_W, SCREEN_H);
  mapDrawTarget = haveTmp ? &tmp : back;
  mapDrawTarget->fillScreen(colSeaBg);
  int okCount = 0;

  WiFiClientSecure client;
  client.setInsecure();
  client.setTimeout(10);

  for (int dy = -1; dy <= 1; dy++) {
    for (int dx = -1; dx <= 1; dx++) {
      int tx = (centerTx + dx + maxTile) % maxTile;
      int ty = centerTy + dy;
      if (ty < 0 || ty >= maxTile) continue;

      int drawX = CX + (int)round((centerTx + dx) * 256.0 - homePx);
      int drawY = CY + (int)round((centerTy + dy) * 256.0 - homePy);
      if (drawX >= SCREEN_W || drawY >= SCREEN_H || drawX + 256 <= 0 || drawY + 256 <= 0) continue;

      String zs = String(z), xs = String(tx), ys = String(ty);
      String esriSat = "https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/" + zs + "/" + ys + "/" + xs;
      String url;
      switch (cfg.mapStyle) {
        case 1:  url = "https://mt1.google.com/vt/lyrs=m&hl=en&x=" + xs + "&y=" + ys + "&z=" + zs; break;
        case 2:  url = esriSat; break;
        case 3:  url = "https://wmts.geo.admin.ch/1.0.0/ch.swisstopo.swissimage/default/current/3857/" + zs + "/" + xs + "/" + ys + ".jpeg"; break;
        default: url = "https://server.arcgisonline.com/ArcGIS/rest/services/Canvas/World_Dark_Gray_Base/MapServer/tile/" + zs + "/" + ys + "/" + xs; break;
      }

      bool tileOk = downloadAndDrawTile(client, url, drawX, drawY);
      // swisstopo only covers Switzerland: fall back to Esri satellite for tiles outside it
      if (!tileOk && cfg.mapStyle == 3) tileOk = downloadAndDrawTile(client, esriSat, drawX, drawY);
      if (tileOk) okCount++;
      delay(15);
    }
  }

  if (okCount > 0) {
    // Darken the map so planes and labels stand out (satellite photos are bright and busy)
    static const float DIM[MAP_STYLE_COUNT] = {0.75f, 0.45f, 0.60f, 0.60f};
    dimMapSprite(DIM[constrain(cfg.mapStyle, 0, MAP_STYLE_COUNT - 1)]);
  }

  if (isWx && z <= 7) {
    String rvPath = getRainViewerPath(client);
    if (rvPath.length() > 0) {
      for (int dy = -1; dy <= 1; dy++) {
        for (int dx = -1; dx <= 1; dx++) {
          int tx = (centerTx + dx + maxTile) % maxTile;
          int ty = centerTy + dy;
          if (ty < 0 || ty >= maxTile) continue;

          int drawX = CX + (int)round((centerTx + dx) * 256.0 - homePx);
          int drawY = CY + (int)round((centerTy + dy) * 256.0 - homePy);
          if (drawX >= SCREEN_W || drawY >= SCREEN_H || drawX + 256 <= 0 || drawY + 256 <= 0) continue;

          String rvUrl = "https://tilecache.rainviewer.com" + rvPath + "/256/" + String(z) + "/" + String(tx) + "/" + String(ty) + "/2/1_1.png";
          downloadAndDrawTile(client, rvUrl, drawX, drawY);
          delay(15);
        }
      }
    }
  }

  // Stretch to the exact view scale and copy into the back buffer
  float scale = (float)(wantS / (double)(1 << z));
  if (haveTmp) {
    back->fillScreen(colSeaBg);
    if (fabs(scale - 1.0f) < 0.01f) tmp.pushSprite(back, 0, 0);
    else tmp.pushRotateZoom(back, CX, CY, 0, scale, scale);
    tmp.deleteSprite();
  } else {
    scale = 1.0f;
  }
  mapDrawTarget = back;

  if (okCount > 0) {
    mapLat = targetLat; mapLon = targetLon;
    mapS = (double)(1 << z) * scale;
    mapIsWx = isWx;
    mapFront = back;                       // swap: show the new map
    mapLoaded = true;
    Serial.printf("[MAP] Loaded %d tiles (style=%d, z=%d, scale=%.2f)\n", okCount, cfg.mapStyle, z, scale);
  }
}

void mapFetchTask(void *parameter) { fetchMapTiles(); mapFetchInProgress = false; vTaskDelete(NULL); }
void startMapFetchBackground() {
  if (isAnyHttpsBusy()) { mapFetchPending = true; return; }   // retried from loop()
  mapFetchPending = false;
  mapFetchInProgress = true;
  xTaskCreatePinnedToCore(mapFetchTask, "mapFetchTask", 24576, NULL, 1, NULL, 0);
}

// ==========================================
// 6. GitHub OTA 버전 확인 및 수동 원격 업데이트
// ==========================================
bool checkGitHubVersion() {
  if (WiFi.status() != WL_CONNECTED) return false;

  WiFiClientSecure client;
  client.setInsecure();
  client.setTimeout(10);

  HTTPClient http;
  http.setConnectTimeout(6000);
  http.setTimeout(8000);
  if (!http.begin(client, GITHUB_VERSION_URL)) return false;

  bool ok = false;
  if (http.GET() == 200) {
    String payload = http.getString();
#if ARDUINOJSON_VERSION_MAJOR >= 7
    JsonDocument doc;
#else
    StaticJsonDocument<512> doc;
#endif
    if (!deserializeJson(doc, payload)) {
      otaLatestVer = doc["version"] | FW_VERSION;
      otaBinUrl    = doc["url"] | "";
      otaAvailable = (otaLatestVer != String(FW_VERSION) && otaBinUrl.length() > 10);
      ok = true;
      Serial.printf("[OTA] Current: %s, Latest: %s (Avail: %d)\n", FW_VERSION, otaLatestVer.c_str(), otaAvailable);
    }
  }
  http.end();
  return ok;
}

void performGitHubOTA() {
  if (otaBinUrl.length() < 10) return;

  lcd.fillScreen(TFT_BLACK);
  lcd.drawRect(12, 12, 456, 456, colRiver);
  lcd.setTextDatum(middle_center);
  lcd.setTextSize(3); lcd.setTextColor(TFT_YELLOW, TFT_BLACK);
  lcd.drawString("OTA UPDATING...", CX, 190);
  lcd.setTextSize(2); lcd.setTextColor(TFT_WHITE, TFT_BLACK);
  lcd.drawString(String(FW_VERSION) + " -> " + otaLatestVer, CX, 240);
  lcd.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  lcd.drawString("Do NOT turn off power!", CX, 290);

  WiFiClientSecure client;
  client.setInsecure();
  httpUpdate.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);

  t_httpUpdate_return ret = httpUpdate.update(client, otaBinUrl);
  if (ret == HTTP_UPDATE_FAILED) {
    Serial.printf("[OTA] Failed (%d): %s\n", httpUpdate.getLastError(), httpUpdate.getLastErrorString().c_str());
    lcd.setTextColor(TFT_RED, TFT_BLACK);
    lcd.drawString("Update Failed!", CX, 340);
    delay(3000);
  }
}

// ==========================================
// 7. RADAR 360 web console HTML
// ==========================================
const char WEB_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>RADAR 360 Console</title>
<style>
  :root { --bg:#081210; --card:#0d1c19; --border:#1f3d36; --accent:#5effc3; --text:#e2f5ef; --muted:#7ea398; }
  * { box-sizing:border-box; }
  body { margin:0; padding:16px; background:var(--bg); color:var(--text); font-family:-apple-system,BlinkMacSystemFont,"Segoe UI",sans-serif; }
  .wrap { max-width:820px; margin:0 auto; }
  .header { display:flex; justify-content:space-between; align-items:center; margin-bottom:14px; }
  .brand { display:flex; align-items:center; gap:12px; }
  .logo { width:40px; height:40px; border-radius:50%; border:2px solid var(--accent); display:flex; align-items:center; justify-content:center; color:var(--accent); font-weight:bold; }
  .brand h1 { margin:0; font-size:20px; letter-spacing:1px; }
  .brand p { margin:2px 0 0; font-size:12px; color:var(--muted); }
  .status { text-align:right; font-size:12px; }
  .dot { display:inline-block; width:8px; height:8px; border-radius:50%; background:#ffd54f; margin-right:5px; }
  .preview-box { background:var(--card); border:1px solid var(--border); border-radius:12px; padding:14px; margin-bottom:14px; display:flex; flex-direction:column; align-items:center; }
  .preview-head { width:100%; display:flex; justify-content:space-between; align-items:center; margin-bottom:10px; font-size:12px; color:var(--muted); }
  .preview-badge { background:#16332c; color:var(--accent); padding:3px 9px; border-radius:20px; font-weight:600; font-size:11px; }
  #previewCanvas { width:260px; height:260px; border-radius:12px; border:2px solid #264d44; background:#000; box-shadow:0 8px 24px rgba(0,0,0,0.5); }
  .tabs { display:flex; background:var(--card); border:1px solid var(--border); border-radius:10px; padding:4px; margin-bottom:14px; gap:4px; flex-wrap:wrap; }
  .tab { flex:1; min-width:75px; text-align:center; padding:9px 4px; border-radius:7px; cursor:pointer; font-size:13px; color:var(--muted); border:none; background:transparent; }
  .tab.active { background:#16332c; color:var(--accent); font-weight:600; }
  .panel { display:none; background:var(--card); border:1px solid var(--border); border-radius:12px; padding:18px; margin-bottom:16px; }
  .panel.active { display:block; }
  h2 { margin:0 0 14px; font-size:15px; color:var(--accent); }
  .grid { display:grid; grid-template-columns:1fr 1fr; gap:12px; }
  @media(max-width:560px){ .grid { grid-template-columns:1fr; } }
  .field { margin-bottom:10px; }
  label { display:block; font-size:12px; color:var(--muted); margin-bottom:5px; }
  input[type=text], input[type=password], input[type=number], select {
    width:100%; padding:10px; border-radius:8px; border:1px solid var(--border);
    background:#07100e; color:var(--text); font-size:14px;
  }
  .chk-grid { display:grid; grid-template-columns:1fr 1fr; gap:8px; margin-top:10px; }
  .chk { display:flex; align-items:center; gap:8px; background:#0a1613; border:1px solid var(--border); padding:9px 10px; border-radius:8px; font-size:13px; cursor:pointer; }
  .chk input { accent-color:var(--accent); width:16px; height:16px; }
  .btn { padding:10px 16px; border-radius:8px; border:1px solid var(--border); background:#112621; color:var(--text); cursor:pointer; font-size:13px; }
  .btn-primary { background:var(--accent); color:#052117; border:none; font-weight:700; padding:12px 22px; font-size:14px; }
  .btn-danger { background:#3d1616; border-color:#7a2929; color:#ff9e9e; }
  .scan-list { margin-top:10px; max-height:150px; overflow-y:auto; border:1px solid var(--border); border-radius:8px; display:none; }
  .scan-item { padding:8px 12px; border-bottom:1px solid var(--border); cursor:pointer; font-size:13px; display:flex; justify-content:space-between; }
  .scan-item:hover { background:#16332c; }
  .hint { font-size:11px; color:var(--muted); margin-top:4px; }
  .toast { position:fixed; bottom:20px; right:20px; background:var(--accent); color:#052117; padding:10px 16px; border-radius:8px; font-weight:700; display:none; }
</style>
</head>
<body>
<div class="wrap">
  <div class="header">
    <div class="brand">
      <div class="logo">360</div>
      <div>
        <h1>RADAR 360</h1>
        <p>Flight Radar & Live Weather Console</p>
      </div>
    </div>
    <div class="status">
      <div><span class="dot" id="stDot"></span><span id="stMode">Loading...</span></div>
      <div id="stIp" style="color:var(--muted)"></div>
    </div>
  </div>

  <div class="preview-box">
    <div class="preview-head">
      <span>LCD Live Preview (480 × 480 · Lightweight Map)</span>
      <span class="preview-badge" id="pvModeLabel">FLIGHT RADAR</span>
    </div>
    <canvas id="previewCanvas" width="480" height="480"></canvas>
    <a class="btn" href="/screenshot.bmp" download style="margin-top:12px;text-decoration:none;">Download screenshot of the real screen</a>
    <div class="hint" style="margin-top:6px;">The preview above is simulated. The screenshot is exactly what the display shows right now (480 × 480 BMP, takes a few seconds).</div>
  </div>

  <div class="tabs">
    <button class="tab active" onclick="openTab('net',this)">Network</button>
    <button class="tab" onclick="openTab('radar',this)">Radar</button>
    <button class="tab" onclick="openTab('wx',this)">Weather</button>
    <button class="tab" onclick="openTab('sys',this)">System</button>
  </div>

  <form id="cfgForm" onsubmit="saveAll(event)">
    <div id="tab-net" class="panel active">
      <h2>WI-FI Setup</h2>
      <div class="grid">
        <div class="field"><label>Network name (SSID)</label><input type="text" id="ssid" name="ssid"></div>
        <div class="field"><label>Password</label><input type="password" id="pass" name="pass" placeholder="Leave blank to keep current password"></div>
      </div>
      <div class="field">
        <label>Device hostname</label>
        <input type="text" id="hostname" name="hostname" value="radar">
        <div class="hint">Address: http://<span id="hostPreview">radar</span>.local</div>
        <div class="hint">IP address: http://<span id="ipPreview">-</span></div>
      </div>
      <button type="button" class="btn" onclick="scanWifi()">Scan networks</button>
      <span class="hint" style="margin-left:8px;">Changing Wi-Fi or hostname restarts the device.</span>
      <div id="scanList" class="scan-list"></div>
    </div>

    <div id="tab-radar" class="panel">
      <h2>Location & Lightweight Map</h2>
      <div class="grid">
        <div class="field">
          <label>Airport Presets</label>
          <select id="preset" name="preset" onchange="applyPreset()">
            <optgroup label="Home">
              <option value="BENGLEN">Benglen (home)</option>
            </optgroup>
            <optgroup label="Europe">
              <option value="ZURICH">Zurich (LSZH)</option>
              <option value="GENEVA">Geneva (LSGG)</option>
              <option value="LONDON">London Heathrow (EGLL)</option>
              <option value="PARIS">Paris CDG (LFPG)</option>
              <option value="FRANKFURT">Frankfurt (EDDF)</option>
            </optgroup>
            <optgroup label="Korea">
              <option value="INCHEON">Incheon (RKSI)</option>
              <option value="BUSAN">Busan Gimhae (RKPK)</option>
              <option value="JEJU">Jeju (RKPC)</option>
            </optgroup>
            <optgroup label="Asia / Oceania">
              <option value="NARITA">Tokyo Narita (RJAA)</option>
              <option value="HANEDA">Tokyo Haneda (RJTT)</option>
              <option value="SINGAPORE">Singapore Changi (WSSS)</option>
              <option value="HONGKONG">Hong Kong (VHHH)</option>
              <option value="BANGKOK">Bangkok Suvarnabhumi (VTBS)</option>
              <option value="DUBAI">Dubai (OMDB)</option>
              <option value="SYDNEY">Sydney (YSSY)</option>
            </optgroup>
            <optgroup label="Americas">
              <option value="NEWYORK">New York JFK (KJFK)</option>
              <option value="LA">Los Angeles (KLAX)</option>
            </optgroup>
            <option value="HOME">Home / custom (enter coordinates)</option>
          </select>
        </div>
        <div class="field">
          <label>Map style</label>
          <select id="mapStyle" name="mapStyle">
            <option value="0">ArcGIS Dark Gray (dark map)</option>
            <option value="1">Google Roadmap (standard map)</option>
            <option value="2">Satellite (Esri World Imagery)</option>
            <option value="3">Swiss aerial photo (swisstopo, Switzerland only)</option>
          </select>
        </div>
        <div class="field"><label>Latitude (WGS-84)</label><input type="number" id="lat" name="lat" step="0.0001"></div>
        <div class="field"><label>Longitude (WGS-84)</label><input type="number" id="lon" name="lon" step="0.0001"></div>
        <div class="field"><label>Radius (km, 5-200)</label><input type="number" id="radiusKm" name="radiusKm" min="5" max="200"></div>
        <div class="field"><label>Aircraft data</label>
          <select id="dataMode" name="dataMode">
            <option value="0">Live on demand (tap LIVE on the screen)</option>
            <option value="1">Always live</option>
            <option value="2">Local receiver (your own antenna)</option>
          </select></div>
        <div class="field"><label>Local receiver address of aircraft.json</label><input type="text" id="localUrl" name="localUrl" placeholder="e.g. 192.168.1.50/tar1090/data/aircraft.json"></div>
        <div class="field"><label>Live session length</label>
          <select id="liveMin" name="liveMin">
            <option value="10">10 minutes</option><option value="15">15 minutes</option><option value="30">30 minutes</option>
            <option value="60">60 minutes</option><option value="120">120 minutes</option>
          </select></div>
        <div class="field"><label>Refresh interval when always live (sec)</label><input type="number" id="refreshSec" name="refreshSec" min="5" max="60"></div>
        <div class="field"><label>Minimum altitude (ft)</label><input type="number" id="minAltFt" name="minAltFt" min="0" max="60000" step="500"></div>
        <div class="field"><label>Maximum altitude (ft)</label><input type="number" id="maxAltFt" name="maxAltFt" min="1000" max="60000" step="500"></div>
        <div class="field"><label>Maximum aircraft (1~40)</label><input type="number" id="maxAc" name="maxAc" min="1" max="40"></div>
      </div>
      <div class="hint">Live on demand is kinder to the free ADS-B services: a session updates every 5 seconds, then stops. Tap the top-left box on the screen, or use the button below, to start one.</div>
      <button type="button" class="btn" style="margin-top:8px;" onclick="fetch('/api/live',{method:'POST'}).then(()=>alert('Live session started'))">Start live session now</button>
      <h2 style="margin-top:18px;">Recording &amp; replay</h2>
      <div class="hint">During live sessions the screen saves what it sees every 30 seconds. Between sessions it replays the recording for the same time of day (up to a week old), marked REPLAY.</div>
      <div class="chk-grid">
        <label class="chk"><input type="checkbox" id="recordOn" name="recordOn"> Record live data</label>
        <label class="chk"><input type="checkbox" id="replayOn" name="replayOn"> Replay between sessions</label>
      </div>
      <div class="field"><label>Background sample between sessions (fills the recording)</label>
        <select id="bgSampleMin" name="bgSampleMin">
          <option value="0">Off</option><option value="2">Every 2 minutes</option><option value="5">Every 5 minutes</option><option value="10">Every 10 minutes</option>
        </select></div>
      <button type="button" class="btn btn-danger" onclick="if(confirm('Delete all recordings?'))fetch('/api/rec_clear',{method:'POST'}).then(()=>alert('Recordings deleted'))">Delete recordings</button>
      <label class="chk" style="margin-top:10px;"><input type="checkbox" id="prefetch" name="prefetch"> Look up route and photo of the 3 nearest planes in advance (faster taps, more requests)</label>

      <h2 style="margin-top:18px;">Display & Units</h2>
      <div class="grid">
        <div class="field"><label>Distance</label><select id="unitDist" name="unitDist"><option value="0">Kilometers (km)</option><option value="1">Nautical miles (nm)</option></select></div>
        <div class="field"><label>Altitude</label><select id="unitAlt" name="unitAlt"><option value="1">Feet (ft)</option><option value="0">Meters (m)</option></select></div>
        <div class="field"><label>Speed</label><select id="unitSpeed" name="unitSpeed"><option value="1">Knots (kt)</option><option value="0">km/h</option></select></div>
        <div class="field">
          <label>Startup / Active View</label>
          <select id="viewMode" name="viewMode" onchange="syncViewMode(this.value)">
            <option value="0">Flight radar</option>
            <option value="1">Weather view</option>
          </select>
        </div>
      </div>

      <div class="chk-grid">
        <label class="chk"><input type="checkbox" id="showMapBg" name="showMapBg"> Flight map background</label>
        <label class="chk"><input type="checkbox" id="showScanLine" name="showScanLine"> Scan line</label>
        <label class="chk"><input type="checkbox" id="showCallsign" name="showCallsign"> Callsign</label>
        <label class="chk"><input type="checkbox" id="showAltitude" name="showAltitude"> Altitude</label>
        <label class="chk"><input type="checkbox" id="showHeading" name="showHeading"> Heading</label>
        <label class="chk"><input type="checkbox" id="showSpeed" name="showSpeed"> Speed</label>
        <label class="chk"><input type="checkbox" id="showDistance" name="showDistance"> Distance</label>
        <label class="chk"><input type="checkbox" id="showAcType" name="showAcType"> Aircraft type</label>
        <label class="chk"><input type="checkbox" id="showVectors" name="showVectors"> Heading vectors</label>
      </div>
      <div class="field" style="margin-top:14px;">
        <label>Auto-show details of a new nearest plane</label>
        <select id="autoInfoSec" name="autoInfoSec">
          <option value="0">Off</option><option value="5">5 seconds</option><option value="8">8 seconds</option>
          <option value="10">10 seconds</option><option value="15">15 seconds</option><option value="20">20 seconds</option>
          <option value="30">30 seconds</option>
        </select>
        <div class="hint">When a different plane becomes the nearest, its details page opens for this long, then the radar comes back. Tap to close it sooner.</div>
      </div>
    </div>

    <div id="tab-wx" class="panel">
      <h2>Display Mode</h2>
      <div class="field">
        <label>Display mode</label>
        <select id="wxViewMode" onchange="syncViewMode(this.value)">
          <option value="0">Flight radar</option>
          <option value="1">Weather view (weather + rain radar)</option>
        </select>
      </div>
      <h2 style="margin-top:18px;">Weather Location</h2>
      <label class="chk" style="margin-bottom:12px;"><input type="checkbox" id="wxUseRadarLoc" name="wxUseRadarLoc" onchange="toggleWxLoc()"> Use radar location</label>
      <div class="grid">
        <div class="field"><label>Weather latitude (WGS-84)</label><input type="number" id="wxLat" name="wxLat" step="0.0001"></div>
        <div class="field"><label>Weather longitude (WGS-84)</label><input type="number" id="wxLon" name="wxLon" step="0.0001"></div>
      </div>
      <h2 style="margin-top:18px;">Weather Cards</h2>
      <div class="grid">
        <div class="field"><label>Temperature unit</label><select id="unitTemp" name="unitTemp"><option value="0">Celsius °C</option><option value="1">Fahrenheit °F</option></select></div>
        <div class="field"><label>Precipitation unit</label><select id="unitPrecip" name="unitPrecip"><option value="0">Millimeters mm</option><option value="1">Inches in</option></select></div>
      </div>
      <div class="chk-grid">
        <label class="chk"><input type="checkbox" id="wxShowCards" name="wxShowCards"> Show cards on radar</label>
        <label class="chk"><input type="checkbox" id="wxFeelsLike" name="wxFeelsLike"> Feels like</label>
        <label class="chk"><input type="checkbox" id="wxPrecip" name="wxPrecip"> Current precipitation</label>
        <label class="chk"><input type="checkbox" id="wxHumidity" name="wxHumidity"> Humidity</label>
        <label class="chk"><input type="checkbox" id="wxWind" name="wxWind"> Wind direction & speed</label>
        <label class="chk"><input type="checkbox" id="wxPressure" name="wxPressure"> Pressure</label>
      </div>
    </div>

    <div id="tab-sys" class="panel">
      <h2>Display</h2>
      <div class="field">
        <label>Day brightness: <span id="brtVal">85</span>%</label>
        <input type="range" id="brightness" name="brightness" min="10" max="100" style="width:100%;accent-color:var(--accent);"
               oninput="document.getElementById('brtVal').innerText=this.value">
      </div>

      <h2 style="margin-top:20px;">Remote Firmware Update (GitHub)</h2>
      <div class="hint" style="margin-bottom:8px;">Current Version: <b id="fwCur" style="color:var(--accent)">-</b> · Status: <span id="otaMsg">Not checked</span></div>
      <button type="button" class="btn" onclick="checkOta()">Check GitHub</button>
      <button type="button" class="btn btn-primary" id="btnOtaRun" style="display:none;margin-left:8px;padding:10px 16px;" onclick="runGithubOta()">Update Now</button>

      <h2 style="margin-top:20px;">Local Firmware Update (.bin)</h2>
      <input type="file" id="binFile" accept=".bin" style="margin-bottom:8px;color:var(--muted);">
      <br>
      <button type="button" class="btn" onclick="uploadBin()">Start Local Update</button>

      <h2 style="margin-top:20px;">Device</h2>
      <p class="hint" style="margin-bottom:12px;">Factory reset erases the saved Wi-Fi and all settings and restarts in setup mode.</p>
      <button type="button" class="btn" onclick="deviceAction('/api/restart','Restart the device?')">Restart</button>
      <button type="button" class="btn btn-danger" style="margin-left:8px;" onclick="deviceAction('/api/reset','Erase all settings?')">Factory reset</button>
    </div>

    <button type="submit" class="btn btn-primary">Save all settings</button>
  </form>
</div>
<div id="toast" class="toast">Saved!</div>

<script>
const PRESETS = {
  BENGLEN:[47.3604,8.6378], ZURICH:[47.4582,8.5555], GENEVA:[46.2381,6.1090],
  INCHEON:[37.4602,126.4407], BUSAN:[35.1795,128.9382], JEJU:[33.5113,126.4930],
  NARITA:[35.7720,140.3929], HANEDA:[35.5494,139.7798], SINGAPORE:[1.3644,103.9915],
  HONGKONG:[22.3080,113.9185], BANGKOK:[13.6900,100.7501], DUBAI:[25.2532,55.3657],
  SYDNEY:[-33.9399,151.1753], LONDON:[51.4700,-0.4543], PARIS:[49.0097,2.5479],
  FRANKFURT:[50.0379,8.5622], NEWYORK:[40.6413,-73.7781], LA:[33.9416,-118.4085]
};
const CHKS = ['prefetch','recordOn','replayOn','showMapBg','showScanLine','showCallsign','showAltitude','showHeading','showSpeed','showDistance','showAcType','showVectors',
              'wxUseRadarLoc','wxShowCards','wxFeelsLike','wxPrecip','wxHumidity','wxWind','wxPressure'];
let pvSweep = 45;
let currentIpStr = '-';

function openTab(id, el) {
  document.querySelectorAll('.panel').forEach(p => p.classList.remove('active'));
  document.querySelectorAll('.tab').forEach(t => t.classList.remove('active'));
  document.getElementById('tab-' + id).classList.add('active');
  el.classList.add('active');
  if (id === 'radar') syncViewMode('0');
  else if (id === 'wx') syncViewMode('1');
}
function syncViewMode(v) {
  document.getElementById('viewMode').value = v;
  document.getElementById('wxViewMode').value = v;
  drawPreview();
}
function applyPreset() {
  const k = document.getElementById('preset').value;
  if (PRESETS[k]) {
    document.getElementById('lat').value = PRESETS[k][0];
    document.getElementById('lon').value = PRESETS[k][1];
    if (document.getElementById('wxUseRadarLoc').checked) {
      document.getElementById('wxLat').value = PRESETS[k][0];
      document.getElementById('wxLon').value = PRESETS[k][1];
    }
  }
  drawPreview();
}
function toggleWxLoc() {
  const u = document.getElementById('wxUseRadarLoc').checked;
  document.getElementById('wxLat').disabled = u;
  document.getElementById('wxLon').disabled = u;
  if (u) {
    document.getElementById('wxLat').value = document.getElementById('lat').value;
    document.getElementById('wxLon').value = document.getElementById('lon').value;
  }
  drawPreview();
}

function drawPreview() {
  const cv = document.getElementById('previewCanvas');
  if (!cv) return;
  const ctx = cv.getContext('2d');
  const brt = parseInt(document.getElementById('brightness').value || '85');
  cv.style.filter = `brightness(${0.35 + (brt / 100) * 0.65})`;

  const vm = parseInt(document.getElementById('viewMode').value || '0');
  const preset = document.getElementById('preset').value || 'BENGLEN';
  const now = new Date();
  const pad = n => String(n).padStart(2, '0');
  const hm = `${pad(now.getHours())}:${pad(now.getMinutes())}`;
  const hms = `${hm}:${pad(now.getSeconds())}`;

  ctx.clearRect(0, 0, 480, 480);
  if (vm === 0) {
    document.getElementById('pvModeLabel').innerText = 'FLIGHT RADAR';
    drawRadarPreview(ctx, preset, hms);
  } else {
    document.getElementById('pvModeLabel').innerText = 'WEATHER VIEW';
    drawWeatherPreview(ctx, preset, hm);
  }
}

function drawRadarPreview(ctx, preset, timeStr) {
  const showMap = document.getElementById('showMapBg').checked;
  ctx.fillStyle = !showMap ? '#000' : '#060e16';
  ctx.fillRect(0, 0, 480, 480);
  if (showMap) {
    ctx.fillStyle = '#0c1813';
    ctx.beginPath(); ctx.arc(310, 220, 170, 0, Math.PI * 2); ctx.fill();
  }
  if (document.getElementById('showScanLine').checked) {
    const rad = (pvSweep - 90) * Math.PI / 180;
    const grd = ctx.createRadialGradient(240, 240, 10, 240, 240, 222);
    grd.addColorStop(0, 'rgba(0,255,80,0.05)'); grd.addColorStop(1, 'rgba(0,255,80,0.35)');
    ctx.fillStyle = grd;
    ctx.beginPath(); ctx.moveTo(240, 240); ctx.arc(240, 240, 222, rad - 0.6, rad); ctx.closePath(); ctx.fill();
    ctx.strokeStyle = '#00ff3c'; ctx.lineWidth = 2;
    ctx.beginPath(); ctx.moveTo(240, 240); ctx.lineTo(240 + Math.cos(rad)*222, 240 + Math.sin(rad)*222); ctx.stroke();
  }
  ctx.strokeStyle = '#147837'; ctx.lineWidth = 1;
  for (let i = 1; i <= 4; i++) { ctx.beginPath(); ctx.arc(240, 240, 44 * i, 0, Math.PI * 2); ctx.stroke(); }
  ctx.strokeStyle = '#00ff3c'; ctx.lineWidth = 2;
  ctx.beginPath(); ctx.arc(240, 240, 222, 0, Math.PI * 2); ctx.stroke();

  const acs = [
    { x: 165, y: 155, hdg: 125, col: '#00e6ff', fl: 'KAL901', alt: 34000, spd: 460 },
    { x: 315, y: 195, hdg: 245, col: '#32ff32', fl: 'AAR202', alt: 18500, spd: 320 }
  ];
  const uAlt = parseInt(document.getElementById('unitAlt').value || '1');
  const uSpd = parseInt(document.getElementById('unitSpeed').value || '1');
  acs.forEach(a => {
    ctx.save(); ctx.translate(a.x, a.y); ctx.rotate(a.hdg * Math.PI / 180);
    ctx.fillStyle = a.col;
    ctx.beginPath(); ctx.moveTo(0,-12); ctx.lineTo(3,-3); ctx.lineTo(12,3); ctx.lineTo(12,5); ctx.lineTo(2,2);
    ctx.lineTo(2,8); ctx.lineTo(6,11); ctx.lineTo(-6,11); ctx.lineTo(-2,8); ctx.lineTo(-2,2);
    ctx.lineTo(-12,5); ctx.lineTo(-12,3); ctx.lineTo(-3,-3); ctx.closePath(); ctx.fill();
    ctx.restore();
    let ly = a.y - 6; ctx.font = 'bold 12px monospace';
    if (document.getElementById('showCallsign').checked) { ctx.fillStyle = '#fff'; ctx.fillText(a.fl, a.x + 14, ly); ly += 13; }
    if (document.getElementById('showAltitude').checked) { ctx.fillStyle = '#ffeb3b'; ctx.fillText((uAlt===1?a.alt+'ft':Math.round(a.alt*0.3048)+'m')+' '+(uSpd===1?a.spd+'kt':Math.round(a.spd*1.852)+'k/h'), a.x + 14, ly); }
  });

  ctx.fillStyle = '#000'; ctx.strokeStyle = '#00ff3c'; ctx.lineWidth = 2;
  ctx.fillRect(6, 6, 110, 44); ctx.strokeRect(6, 6, 110, 44);
  ctx.fillStyle = '#00ff3c'; ctx.font = 'bold 16px monospace'; ctx.fillText('ADS-B', 14, 24); ctx.fillText('AC:2', 14, 43);

  ctx.fillStyle = '#000'; ctx.fillRect(360, 6, 114, 40); ctx.strokeRect(360, 6, 114, 40);
  ctx.fillStyle = '#ffeb3b'; ctx.font = 'bold 16px monospace'; ctx.fillText(timeStr, 370, 26);

  ctx.fillStyle = '#000'; ctx.fillRect(344, 422, 130, 52); ctx.strokeRect(344, 422, 130, 52);
  ctx.fillStyle = '#00ff3c'; ctx.font = 'bold 16px monospace'; ctx.fillText(preset, 354, 440);
  ctx.fillStyle = '#ffeb3b'; ctx.font = '10px monospace'; ctx.fillText((document.getElementById('hostname').value || 'radar') + '.local', 354, 454);
  ctx.fillStyle = '#3cc0ff'; ctx.fillText(currentIpStr, 354, 467);
}

function drawWeatherPreview(ctx, preset, hmStr) {
  ctx.fillStyle = '#06101b'; ctx.fillRect(0, 0, 480, 480);
  const g1 = ctx.createRadialGradient(180, 250, 10, 180, 250, 130);
  g1.addColorStop(0, 'rgba(255,220,0,0.8)'); g1.addColorStop(0.5, 'rgba(0,220,120,0.55)'); g1.addColorStop(1, 'rgba(0,90,255,0)');
  ctx.fillStyle = g1; ctx.fillRect(0, 0, 480, 480);

  ctx.fillStyle = '#fff'; ctx.font = 'bold 20px sans-serif'; ctx.textAlign = 'center';
  ctx.fillText('WEATHER   ' + hmStr, 240, 36);
  ctx.fillStyle = 'rgba(16,26,36,0.92)'; ctx.strokeStyle = '#3a5c74';
  ctx.beginPath(); ctx.roundRect(44, 92, 188, 108, 12); ctx.fill(); ctx.stroke();
  ctx.beginPath(); ctx.roundRect(248, 92, 188, 108, 12); ctx.fill(); ctx.stroke();
  ctx.beginPath(); ctx.roundRect(54, 312, 372, 98, 12); ctx.fill(); ctx.stroke();
  ctx.fillStyle = '#fff'; ctx.font = 'bold 30px sans-serif'; ctx.fillText(document.getElementById('unitTemp').value==='1'?'61°F':'16°C', 138, 145);
  ctx.font = 'bold 16px sans-serif'; ctx.fillText('H:89%  W 4kt', 342, 145);
  ctx.fillStyle = '#00ff3c'; ctx.font = 'bold 18px sans-serif'; ctx.fillText(preset, 240, 456);
  ctx.textAlign = 'left';
}

document.getElementById('cfgForm').addEventListener('input', drawPreview);
document.getElementById('cfgForm').addEventListener('change', drawPreview);
document.getElementById('hostname').addEventListener('input', e => { document.getElementById('hostPreview').innerText = e.target.value || 'radar'; });

async function loadState() {
  const r = await fetch('/api/config', { cache: 'no-store' });
  const d = await r.json();
  currentIpStr = d.ip || '-';
  document.getElementById('stMode').innerText = d.apMode ? 'Wi-Fi setup' : 'Connected';
  document.getElementById('stDot').style.background = d.apMode ? '#ffd54f' : '#5effc3';
  document.getElementById('stIp').innerText = d.ip;
  document.getElementById('ipPreview').innerText = d.ip;
  document.getElementById('fwCur').innerText = d.fwVer || '-';
  ['ssid','hostname','preset','mapStyle','lat','lon','radiusKm','refreshSec','minAltFt','maxAltFt','maxAc',
   'unitDist','unitAlt','unitSpeed','viewMode','wxLat','wxLon','unitTemp','unitPrecip','brightness','autoInfoSec','dataMode','liveMin','bgSampleMin','localUrl']
    .forEach(k => { if (document.getElementById(k)) document.getElementById(k).value = d[k]; });
  syncViewMode(String(d.viewMode));
  document.getElementById('hostPreview').innerText = d.hostname;
  document.getElementById('brtVal').innerText = d.brightness;
  CHKS.forEach(k => { if (document.getElementById(k)) document.getElementById(k).checked = d[k]; });
  toggleWxLoc(); drawPreview();
}

async function scanWifi() {
  const list = document.getElementById('scanList');
  list.style.display = 'block'; list.innerHTML = '<div class="scan-item">Scanning...</div>';
  const r = await fetch('/api/scan', { cache: 'no-store' }); const arr = await r.json();
  if (!arr.length) { list.innerHTML = '<div class="scan-item">No Wi-Fi networks found</div>'; return; }
  list.innerHTML = arr.map(n => `<div class="scan-item" onclick="document.getElementById('ssid').value='${n.ssid}'"><span>${n.ssid}</span><span>${n.rssi} dBm</span></div>`).join('');
}

async function checkOta() {
  document.getElementById('otaMsg').innerText = 'Checking GitHub...';
  const r = await fetch('/api/ota_check', { cache: 'no-store' });
  const d = await r.json();
  document.getElementById('fwCur').innerText = d.current;
  if (d.available) {
    document.getElementById('otaMsg').innerText = 'New version available: ' + d.latest;
    document.getElementById('btnOtaRun').style.display = 'inline-block';
  } else {
    document.getElementById('otaMsg').innerText = 'Up to date (' + d.latest + ')';
    document.getElementById('btnOtaRun').style.display = 'none';
  }
}

async function runGithubOta() {
  if (!confirm('Update to the latest version from GitHub?')) return;
  await fetch('/api/ota_github', { method: 'POST' });
  alert('Update started. Watch the device screen.');
}

async function uploadBin() {
  const f = document.getElementById('binFile').files[0];
  if (!f) { alert('Please choose a .bin file.'); return; }
  const fd = new FormData();
  fd.append('update', f);
  document.getElementById('otaMsg').innerText = 'Uploading .bin...';
  const r = await fetch('/api/ota_upload', { method: 'POST', body: fd });
  const txt = await r.text();
  alert(r.ok && txt === 'OK' ? 'Upload complete! The device is restarting. Refresh in 10 seconds.' : 'Update failed (' + txt + ')');
}

async function saveAll(e) {
  e.preventDefault();
  document.getElementById('wxLat').disabled = false; document.getElementById('wxLon').disabled = false;
  const params = new URLSearchParams();
  ['ssid','pass','hostname','preset','mapStyle','lat','lon','radiusKm','refreshSec','minAltFt','maxAltFt','maxAc',
   'unitDist','unitAlt','unitSpeed','viewMode','wxLat','wxLon','unitTemp','unitPrecip','brightness','autoInfoSec','dataMode','liveMin','bgSampleMin','localUrl']
    .forEach(k => { const el = document.getElementById(k); if (el) params.append(k, el.value); });
  CHKS.forEach(k => { const el = document.getElementById(k); if (el) params.append(k, el.checked ? '1' : '0'); });
  toggleWxLoc();
  const r = await fetch('/api/save', { method:'POST', headers:{'Content-Type':'application/x-www-form-urlencoded'}, body:params.toString() });
  const res = await r.json();
  const t = document.getElementById('toast');
  t.innerText = res.reboot ? 'Saved! Restarting...' : 'Settings applied!';
  t.style.display = 'block'; setTimeout(() => t.style.display = 'none', 3000);
}

async function deviceAction(url, msg) {
  if (!confirm(msg)) return;
  await fetch(url, { method:'POST' });
  alert('Done. The device is restarting.');
}
setInterval(() => { pvSweep = (pvSweep + 6) % 360; drawPreview(); }, 250);
loadState();
</script>
</body>
</html>
)rawliteral";

// ---- Screenshot: streams what the display currently shows as a 24-bit BMP (480x480).
// Reads back the RGB panel's framebuffer, so it captures every screen (radar, details, settings).
// The display doesn't update while this runs (a few seconds), because loop() is busy sending.
static void putLE16(uint8_t* p, uint16_t v) { p[0] = v & 0xFF; p[1] = v >> 8; }
static void putLE32(uint8_t* p, uint32_t v) { p[0] = v & 0xFF; p[1] = (v >> 8) & 0xFF; p[2] = (v >> 16) & 0xFF; p[3] = v >> 24; }

void handleScreenshot() {
  const int W = SCREEN_W, H = SCREEN_H;
  const uint32_t rowBytes = W * 3;                 // 1440, already a multiple of 4 (no padding)
  const uint32_t imgBytes = rowBytes * H;
  const int ROWS_PER_CHUNK = 8;

  lgfx::rgb888_t* px  = (lgfx::rgb888_t*)malloc(W * ROWS_PER_CHUNK * sizeof(lgfx::rgb888_t));
  uint8_t*        out = (uint8_t*)malloc(rowBytes * ROWS_PER_CHUNK);
  if (!px || !out) {
    free(px); free(out);
    server.send(503, "text/plain", "Not enough memory for a screenshot right now, try again.");
    return;
  }

  uint8_t hdr[54] = {0};
  hdr[0] = 'B'; hdr[1] = 'M';
  putLE32(hdr + 2, 54 + imgBytes);   // file size
  putLE32(hdr + 10, 54);             // pixel data offset
  putLE32(hdr + 14, 40);             // info header size
  putLE32(hdr + 18, W);
  putLE32(hdr + 22, H);              // positive height = rows stored bottom-up
  putLE16(hdr + 26, 1);              // planes
  putLE16(hdr + 28, 24);             // bits per pixel
  putLE32(hdr + 34, imgBytes);
  putLE32(hdr + 38, 2835);           // 72 dpi
  putLE32(hdr + 42, 2835);

  String fname = "radar-360.bmp";
  struct tm ti;
  if (getLocalTime(&ti, 10)) {
    char b[40]; strftime(b, sizeof(b), "radar-360-%Y%m%d-%H%M%S.bmp", &ti); fname = b;
  }
  server.sendHeader("Content-Disposition", "attachment; filename=\"" + fname + "\"");
  server.sendHeader("Cache-Control", "no-store");
  server.setContentLength(54 + imgBytes);
  server.send(200, "image/bmp", "");
  server.sendContent((const char*)hdr, sizeof(hdr));

  // BMP rows go bottom-up: send chunks starting from the bottom of the screen.
  for (int yEnd = H; yEnd > 0; yEnd -= ROWS_PER_CHUNK) {
    int y0 = max(0, yEnd - ROWS_PER_CHUNK);
    int n = yEnd - y0;
    lcd.readRect(0, y0, W, n, px);
    uint8_t* o = out;
    for (int r = n - 1; r >= 0; --r) {             // reverse row order inside the chunk too
      const lgfx::rgb888_t* row = px + r * W;
      for (int x = 0; x < W; ++x) { *o++ = row[x].b; *o++ = row[x].g; *o++ = row[x].r; }
    }
    server.sendContent((const char*)out, n * rowBytes);
    if (!server.client().connected()) break;
  }

  free(px); free(out);
}

// Workaround: the ESP32 GCC crashes optimizing this big function (lots of lambdas)
#pragma GCC push_options
#pragma GCC optimize ("O1")
// Saving settings from the web console. A named function (not a lambda) so the -O1 workaround
// applies: the ESP32 GCC crashes (try_forward_edges) optimizing this code at -Os.
void handleApiSave() {
    bool needReboot = false, mapChanged = false;
    double oldLat = cfg.lat, oldLon = cfg.lon;
    float  oldRad = cfg.radiusKm;
    int    oldSty = cfg.mapStyle, oldView = cfg.viewMode;

    String newSsid = server.arg("ssid"); newSsid.trim();
    String newPass = server.arg("pass");
    String newHost = server.arg("hostname"); newHost.trim();
    if (newHost.length() == 0) newHost = "radar";

    if (newSsid != cfg.ssid || newHost != cfg.hostname || newPass.length() > 0) needReboot = true;
    if (newSsid.length() > 0) cfg.ssid = newSsid;
    if (newPass.length() > 0) cfg.pass = newPass;
    cfg.hostname = newHost;

    if (server.hasArg("preset"))     cfg.presetName = server.arg("preset");
    // Pick the matching time zone when a known preset is chosen in the web console
    if (cfg.presetName == "BENGLEN" || cfg.presetName == "ZURICH" || cfg.presetName == "GENEVA" || cfg.presetName == "HOME" ||
        cfg.presetName == "PARIS" || cfg.presetName == "FRANKFURT") {
      cfg.tzPosix = "CET-1CEST,M3.5.0,M10.5.0/3"; cfg.tzLabel = cfg.presetName + " (CET)";
      configTzTime(cfg.tzPosix.c_str(), "pool.ntp.org", "time.nist.gov");
    } else if (cfg.presetName == "LONDON") {
      cfg.tzPosix = "GMT0BST,M3.5.0/1,M10.5.0"; cfg.tzLabel = "LONDON (UK)";
      configTzTime(cfg.tzPosix.c_str(), "pool.ntp.org", "time.nist.gov");
    }
    if (server.hasArg("mapStyle"))   cfg.mapStyle   = constrain(server.arg("mapStyle").toInt(), 0, MAP_STYLE_COUNT - 1);
    if (server.hasArg("lat"))        cfg.lat        = server.arg("lat").toDouble();
    if (server.hasArg("lon"))        cfg.lon        = server.arg("lon").toDouble();
    if (server.hasArg("radiusKm"))   cfg.radiusKm   = constrain(server.arg("radiusKm").toFloat(), 5.0f, 200.0f);
    if (server.hasArg("refreshSec")) cfg.refreshSec = constrain(server.arg("refreshSec").toInt(), 5, 60);
    if (server.hasArg("minAltFt"))   cfg.minAltFt   = server.arg("minAltFt").toInt();
    if (server.hasArg("maxAltFt"))   cfg.maxAltFt   = server.arg("maxAltFt").toInt();
    if (server.hasArg("maxAc"))      cfg.maxAc      = constrain(server.arg("maxAc").toInt(), 1, 40);
    if (server.hasArg("unitDist"))   cfg.unitDist   = server.arg("unitDist").toInt();
    if (server.hasArg("unitAlt"))    cfg.unitAlt    = server.arg("unitAlt").toInt();
    if (server.hasArg("unitSpeed"))  cfg.unitSpeed  = server.arg("unitSpeed").toInt();
    if (server.hasArg("viewMode"))   cfg.viewMode   = constrain(server.arg("viewMode").toInt(), 0, 1);

    cfg.showMapBg     = (server.arg("showMapBg") == "1");
    cfg.showScanLine  = (server.arg("showScanLine") == "1");
    cfg.showCallsign  = (server.arg("showCallsign") == "1");
    cfg.showAltitude  = (server.arg("showAltitude") == "1");
    cfg.showHeading   = (server.arg("showHeading") == "1");
    cfg.showSpeed     = (server.arg("showSpeed") == "1");
    cfg.showDistance  = (server.arg("showDistance") == "1");
    cfg.showAcType    = (server.arg("showAcType") == "1");
    cfg.showVectors   = (server.arg("showVectors") == "1");

    cfg.wxUseRadarLoc = (server.arg("wxUseRadarLoc") == "1");
    cfg.wxLat         = cfg.wxUseRadarLoc ? cfg.lat : server.arg("wxLat").toDouble();
    cfg.wxLon         = cfg.wxUseRadarLoc ? cfg.lon : server.arg("wxLon").toDouble();
    if (server.hasArg("unitTemp"))   cfg.unitTemp   = server.arg("unitTemp").toInt();
    if (server.hasArg("unitPrecip")) cfg.unitPrecip = server.arg("unitPrecip").toInt();
    cfg.wxShowCards   = (server.arg("wxShowCards") == "1");
    cfg.wxFeelsLike   = (server.arg("wxFeelsLike") == "1");
    cfg.wxPrecip      = (server.arg("wxPrecip") == "1");
    cfg.wxHumidity    = (server.arg("wxHumidity") == "1");
    cfg.wxWind        = (server.arg("wxWind") == "1");
    cfg.wxPressure    = (server.arg("wxPressure") == "1");
    if (server.hasArg("brightness")) cfg.brightness = constrain(server.arg("brightness").toInt(), 10, 100);
    if (server.hasArg("autoInfoSec")) cfg.autoInfoSec = constrain(server.arg("autoInfoSec").toInt(), 0, 60);
    if (server.hasArg("dataMode")) cfg.dataMode = constrain(server.arg("dataMode").toInt(), 0, 2);
    if (server.hasArg("localUrl")) {
      cfg.localUrl = server.arg("localUrl"); cfg.localUrl.trim();
      if (cfg.localUrl.length() > 0 && !cfg.localUrl.startsWith("http")) cfg.localUrl = "http://" + cfg.localUrl;
      apiFailStreak = 0;
    }
    if (server.hasArg("liveMin"))  cfg.liveMin  = constrain(server.arg("liveMin").toInt(), 5, 120);
    if (server.hasArg("prefetch")) cfg.prefetch = (server.arg("prefetch") == "1");
    if (server.hasArg("recordOn")) cfg.recordOn = (server.arg("recordOn") == "1");
    if (server.hasArg("replayOn")) cfg.replayOn = (server.arg("replayOn") == "1");
    if (server.hasArg("bgSampleMin")) cfg.bgSampleMin = constrain(server.arg("bgSampleMin").toInt(), 0, 30);

    if (fabs(oldLat - cfg.lat) > 0.0001 || fabs(oldLon - cfg.lon) > 0.0001 ||
        fabs(oldRad - cfg.radiusKm) > 1.0f || oldSty != cfg.mapStyle || oldView != cfg.viewMode) {
      mapChanged = true;
    }

    saveConfig();
    lcd.setBrightness(map(cfg.brightness, 10, 100, 25, 255));

    if (!isApMode) {
      if (mapChanged) { resetView(); startMapFetchBackground(); }
      lastApiFetchTime = millis() - ((unsigned long)cfg.refreshSec * 1000UL);
      lastWxFetchTime  = millis() - WX_FETCH_INTERVAL + 4000UL;
    }

    server.send(200, "application/json", needReboot ? "{\"reboot\":true}" : "{\"reboot\":false}");
    if (needReboot || isApMode) { delay(1200); ESP.restart(); }
}

void setupWebServer() {
  server.on("/", HTTP_GET, []() { server.send_P(200, "text/html", WEB_HTML); });
  server.on("/screenshot.bmp", HTTP_GET, handleScreenshot);
  server.on("/api/live", HTTP_POST, []() { startLiveSession(); server.send(200, "text/plain", "OK"); });
  server.on("/api/rec_clear", HTTP_POST, []() { clearRecordings(); server.send(200, "text/plain", "OK"); });

  server.on("/api/config", HTTP_GET, []() {
    String j = "{";
    j += "\"apMode\":" + String(isApMode ? "true" : "false") + ",";
    j += "\"ip\":\"" + (isApMode ? WiFi.softAPIP().toString() : WiFi.localIP().toString()) + "\",";
    j += "\"fwVer\":\"" + String(FW_VERSION) + "\",";
    j += "\"ssid\":\"" + cfg.ssid + "\",\"hostname\":\"" + cfg.hostname + "\",\"preset\":\"" + cfg.presetName + "\",";
    j += "\"mapStyle\":" + String(cfg.mapStyle) + ",\"lat\":" + String(cfg.lat, 4) + ",\"lon\":" + String(cfg.lon, 4) + ",\"radiusKm\":" + String(cfg.radiusKm, 0) + ",";
    j += "\"refreshSec\":" + String(cfg.refreshSec) + ",\"minAltFt\":" + String(cfg.minAltFt) + ",\"maxAltFt\":" + String(cfg.maxAltFt) + ",\"maxAc\":" + String(cfg.maxAc) + ",";
    j += "\"unitDist\":" + String(cfg.unitDist) + ",\"unitAlt\":" + String(cfg.unitAlt) + ",\"unitSpeed\":" + String(cfg.unitSpeed) + ",\"viewMode\":" + String(cfg.viewMode) + ",";
    j += "\"showMapBg\":" + String(cfg.showMapBg ? "true" : "false") + ",\"showScanLine\":" + String(cfg.showScanLine ? "true" : "false") + ",";
    j += "\"showCallsign\":" + String(cfg.showCallsign ? "true" : "false") + ",\"showAltitude\":" + String(cfg.showAltitude ? "true" : "false") + ",";
    j += "\"showHeading\":" + String(cfg.showHeading ? "true" : "false") + ",\"showSpeed\":" + String(cfg.showSpeed ? "true" : "false") + ",";
    j += "\"showDistance\":" + String(cfg.showDistance ? "true" : "false") + ",\"showAcType\":" + String(cfg.showAcType ? "true" : "false") + ",";
    j += "\"showVectors\":" + String(cfg.showVectors ? "true" : "false") + ",";
    j += "\"wxUseRadarLoc\":" + String(cfg.wxUseRadarLoc ? "true" : "false") + ",\"wxLat\":" + String(cfg.wxLat, 4) + ",\"wxLon\":" + String(cfg.wxLon, 4) + ",";
    j += "\"unitTemp\":" + String(cfg.unitTemp) + ",\"unitPrecip\":" + String(cfg.unitPrecip) + ",";
    j += "\"wxShowCards\":" + String(cfg.wxShowCards ? "true" : "false") + ",\"wxFeelsLike\":" + String(cfg.wxFeelsLike ? "true" : "false") + ",";
    j += "\"wxPrecip\":" + String(cfg.wxPrecip ? "true" : "false") + ",\"wxHumidity\":" + String(cfg.wxHumidity ? "true" : "false") + ",";
    j += "\"wxWind\":" + String(cfg.wxWind ? "true" : "false") + ",\"wxPressure\":" + String(cfg.wxPressure ? "true" : "false") + ",";
    j += "\"autoInfoSec\":" + String(cfg.autoInfoSec) + ",";
    j += "\"localUrl\":\"" + cfg.localUrl + "\",";
    j += "\"dataMode\":" + String(cfg.dataMode) + ",\"liveMin\":" + String(cfg.liveMin) + ",\"prefetch\":" + String(cfg.prefetch ? "true" : "false") + ",";
    j += "\"recordOn\":" + String(cfg.recordOn ? "true" : "false") + ",\"replayOn\":" + String(cfg.replayOn ? "true" : "false") + ",\"bgSampleMin\":" + String(cfg.bgSampleMin) + ",";
    j += "\"brightness\":" + String(cfg.brightness) + "}";
    server.send(200, "application/json", j);
  });

  server.on("/api/scan", HTTP_GET, []() {
    int n = WiFi.scanNetworks();
    String j = "[";
    bool first = true;
    for (int i = 0; i < n; i++) {
      String s = WiFi.SSID(i);
      if (s.length() == 0) continue;
      if (!first) j += ",";
      s.replace("\"", "");
      j += "{\"ssid\":\"" + s + "\",\"rssi\":" + String(WiFi.RSSI(i)) + "}";
      first = false;
    }
    j += "]";
    server.send(200, "application/json", j);
  });

  server.on("/api/save", HTTP_POST, handleApiSave);

  // OTA API 라우트
  server.on("/api/ota_check", HTTP_GET, []() {
    checkGitHubVersion();
    String j = "{\"current\":\"" + String(FW_VERSION) + "\",\"latest\":\"" + otaLatestVer +
               "\",\"available\":" + String(otaAvailable ? "true" : "false") + "}";
    server.send(200, "application/json", j);
  });

  server.on("/api/ota_github", HTTP_POST, []() {
    if (otaAvailable && otaBinUrl.length() > 10) {
      server.send(200, "application/json", "{\"ok\":true}");
      otaTriggerFlag = true;
    } else {
      server.send(400, "application/json", "{\"ok\":false}");
    }
  });

  server.on("/api/ota_upload", HTTP_POST, []() {
    bool ok = !Update.hasError();
    server.send(200, "text/plain", ok ? "OK" : Update.errorString());
    if (ok) { delay(800); ESP.restart(); }
  }, []() {
    HTTPUpload& upload = server.upload();
    if (upload.status == UPLOAD_FILE_START) {
      lcd.fillScreen(TFT_BLACK);
      lcd.setTextDatum(middle_center); lcd.setTextSize(3); lcd.setTextColor(TFT_YELLOW, TFT_BLACK);
      lcd.drawString("LOCAL OTA...", CX, 220);
      Update.begin(UPDATE_SIZE_UNKNOWN);
    } else if (upload.status == UPLOAD_FILE_WRITE) {
      Update.write(upload.buf, upload.currentSize);
    } else if (upload.status == UPLOAD_FILE_END) {
      Update.end(true);
    }
  });

  server.on("/api/restart", HTTP_POST, []() { server.send(200, "text/plain", "OK"); delay(500); ESP.restart(); });
  server.on("/api/reset", HTTP_POST, []() {
    preferences.begin("radar360", false); preferences.clear(); preferences.end();
    server.send(200, "text/plain", "OK"); delay(500); ESP.restart();
  });
  server.onNotFound([]() {
    if (isApMode) { server.sendHeader("Location", String("http://") + WiFi.softAPIP().toString(), true); server.send(302, "text/plain", ""); }
    else server.send(404, "text/plain", "Not Found");
  });
  server.begin();
}

#pragma GCC pop_options

void runApSetupPortal() {
  isApMode = true;
  lcd.setBrightness(80);
  WiFi.mode(WIFI_AP_STA);
  WiFi.setTxPower(WIFI_POWER_8_5dBm);
  WiFi.softAP(AP_SSID);
  delay(200);
  IPAddress apIP = WiFi.softAPIP();

  lcd.fillScreen(TFT_BLACK);
  lcd.drawRect(12, 12, 456, 456, greenBright);
  lcd.setTextDatum(middle_center);
  lcd.setTextSize(3); lcd.setTextColor(TFT_YELLOW, TFT_BLACK); lcd.drawString("RADAR 360 SETUP", 240, 80);
  lcd.setTextSize(2); lcd.setTextColor(TFT_WHITE, TFT_BLACK);  lcd.drawString("1. Connect Wi-Fi to:", 240, 155);
  lcd.setTextSize(3); lcd.setTextColor(greenBright, TFT_BLACK);lcd.drawString(AP_SSID, 240, 200);
  lcd.setTextSize(2); lcd.setTextColor(TFT_WHITE, TFT_BLACK);  lcd.drawString("2. Open Browser:", 240, 275);
  lcd.setTextSize(3); lcd.setTextColor(colRiver, TFT_BLACK);   lcd.drawString("http://" + apIP.toString(), 240, 320);
  lcd.setTextSize(2); lcd.setTextColor(TFT_LIGHTGREY, TFT_BLACK); lcd.drawString("Waiting for Web Config...", 240, 405);

  dnsServer.start(53, "*", apIP);
  setupWebServer();
  while (true) { dnsServer.processNextRequest(); server.handleClient(); delay(5); }
}

// ==========================================
// 8. 실시간 날씨 + 3일 예보 API (Open-Meteo)
// ==========================================
const char* degToCompass(int deg) {
  const char* dirs[] = {"N","NE","E","SE","S","SW","W","NW"};
  return dirs[((deg + 22) % 360) / 45];
}

void fetchWeatherData() {
  if (WiFi.status() != WL_CONNECTED) return;
  double lat = cfg.wxUseRadarLoc ? cfg.lat : cfg.wxLat;
  double lon = cfg.wxUseRadarLoc ? cfg.lon : cfg.wxLon;

  String url = "https://api.open-meteo.com/v1/forecast?latitude=" + String(lat, 4) +
               "&longitude=" + String(lon, 4) +
               "&current=temperature_2m,relative_humidity_2m,apparent_temperature,precipitation,weather_code,cloud_cover,surface_pressure,wind_speed_10m,wind_direction_10m,wind_gusts_10m"
               "&daily=weather_code,temperature_2m_max,temperature_2m_min,precipitation_probability_max&forecast_days=3&timezone=auto";

  WiFiClientSecure client; client.setInsecure(); client.setTimeout(12);
  HTTPClient http; http.setConnectTimeout(8000); http.setTimeout(12000);
  http.setUserAgent(RADAR_UA);
  if (!http.begin(client, url)) return;

  if (http.GET() == 200) {
    String payload = http.getString();
#if ARDUINOJSON_VERSION_MAJOR >= 7
    JsonDocument doc;
#else
    StaticJsonDocument<2560> doc;
#endif
    if (!deserializeJson(doc, payload)) {
      JsonObject cur = doc["current"];
      JsonObject dly = doc["daily"];
      WeatherData tmp;
      tmp.valid       = true;
      tmp.tempC       = cur["temperature_2m"] | 0.0f;
      tmp.feelsLikeC  = cur["apparent_temperature"] | 0.0f;
      tmp.humidity    = cur["relative_humidity_2m"] | 0;
      tmp.cloudCover  = cur["cloud_cover"] | 0;
      tmp.precipMm    = cur["precipitation"] | 0.0f;
      tmp.windKmh     = cur["wind_speed_10m"] | 0.0f;
      tmp.gustKmh     = cur["wind_gusts_10m"] | 0.0f;
      tmp.windDir     = cur["wind_direction_10m"] | 0;
      tmp.pressureHpa = cur["surface_pressure"] | 1013.0f;
      tmp.wmoCode     = cur["weather_code"] | 0;

      for (int i = 0; i < 3; i++) {
        tmp.dayCode[i] = dly["weather_code"][i] | 0;
        tmp.dayMaxC[i] = dly["temperature_2m_max"][i] | 0.0f;
        tmp.dayMinC[i] = dly["temperature_2m_min"][i] | 0.0f;
        tmp.dayPop[i]  = dly["precipitation_probability_max"][i] | 0;
      }
      noInterrupts(); pendingWxData = tmp; pendingWxReady = true; interrupts();
    }
  }
  http.end();
}

void weatherFetchTask(void *parameter) { fetchWeatherData(); wxFetchInProgress = false; vTaskDelete(NULL); }
void startWeatherFetchBackground() {
  if (isAnyHttpsBusy()) return;
  wxFetchInProgress = true;
  xTaskCreatePinnedToCore(weatherFetchTask, "weatherFetchTask", 16384, NULL, 1, NULL, 0);
}
void applyPendingWeatherData() {
  if (!pendingWxReady) return;
  noInterrupts(); wxData = pendingWxData; pendingWxReady = false; interrupts();
}

// ==========================================
// 9. 전 세계 주요 공항 마커 및 ADS-B 수신
// ==========================================
const char* AIRPORT_CODES[] = {
  "LSZH","LSGG","RKSI","RKPK","RKPC","RJAA","RJTT","WSSS","VHHH","VTBS","OMDB","YSSY","EGLL","LFPG","EDDF","KJFK","KLAX"
};
const double AIRPORT_COORDS[][2] = {
  {47.4582,8.5555},{46.2381,6.1090},
  {37.4602,126.4407},{35.1795,128.9382},{33.5113,126.4930},{35.7720,140.3929},{35.5494,139.7798},
  {1.3644,103.9915},{22.3080,113.9185},{13.6900,100.7501},{25.2532,55.3657},{-33.9399,151.1753},
  {51.4700,-0.4543},{49.0097,2.5479},{50.0379,8.5622},{40.6413,-73.7781},{33.9416,-118.4085}
};
const int AIRPORTS_LEN = sizeof(AIRPORT_CODES) / sizeof(AIRPORT_CODES[0]);

struct AircraftPoint {
  bool valid; double lat; double lon; float distanceKm; float bearingDeg;
  int altitudeFt; float speedKt; float trackDeg; int vertRate;
  char flight[12]; char typeCode[8]; char reg[12]; char desc[32]; char hex[8];
};

const int MAX_PLANES = 40;
AircraftPoint planes[MAX_PLANES], pendingPlanes[MAX_PLANES];
int planeCount = 0, pendingPlaneCount = 0;
bool apiOk = false, pendingApiOk = false;
volatile bool pendingDataReady = false;
String apiStatusMsg = "WAIT...";

float angleDiffBehindSweep(float s, float b) {
  float d = s - b; while (d < 0) d += 360; while (d >= 360) d -= 360; return d;
}
float distanceKm(double lat1, double lon1, double lat2, double lon2) {
  double dLat = deg2radD(lat2 - lat1), dLon = deg2radD(lon2 - lon1);
  double a = sin(dLat / 2) * sin(dLat / 2) + cos(deg2radD(lat1)) * cos(deg2radD(lat2)) * sin(dLon / 2) * sin(dLon / 2);
  return 6371.0 * (2 * atan2(sqrt(a), sqrt(1 - a)));
}
float bearingDeg(double lat1, double lon1, double lat2, double lon2) {
  double y = sin(deg2radD(lon2 - lon1)) * cos(deg2radD(lat2));
  double x = cos(deg2radD(lat1)) * sin(deg2radD(lat2)) - sin(deg2radD(lat1)) * cos(deg2radD(lat2)) * cos(deg2radD(lon2 - lon1));
  double b = rad2degD(atan2(y, x)); return (b < 0) ? b + 360.0 : b;
}

void geoToScreen(double lat, double lon, int &outX, int &outY) {
  double S = viewS();
  outX = CX + (int)round((w0x(lon) - w0x(viewLon)) * S);
  outY = CY + (int)round((w0y(lat) - w0y(viewLat)) * S);
}

void canvasCorrectedRadialLine(int angleDeg, int r1, int r2, uint16_t col) {
  float rad = (angleDeg - 90) * DEG_TO_RAD;
  radarCanvas.drawLine(CX + cos(rad) * r1, CY + sin(rad) * r1, CX + cos(rad) * r2, CY + sin(rad) * r2, col);
}

bool tryFetchFromUrl(const String &url, const char* serverTag) {
  // https:// for the online services, plain http:// for a local receiver
  WiFiClientSecure sclient; sclient.setInsecure(); sclient.setTimeout(15);
  WiFiClient pclient; pclient.setTimeout(15);
  bool secure = url.startsWith("https://");
  HTTPClient http;
  http.setConnectTimeout(10000); http.setTimeout(15000); http.setReuse(false);

  bool begun = secure ? http.begin(sclient, url) : http.begin(pclient, url);
  if (!begun) { apiStatusMsg = "BEGIN ERR"; return false; }
  http.setUserAgent(RADAR_UA);
  http.addHeader("Accept", "application/json");
  http.addHeader("Accept-Encoding", "identity");
  int code = http.GET();
  if (code != 200) { apiStatusMsg = "HTTP " + String(code); http.end(); return false; }
  String payload = http.getString(); http.end();
  if (payload.length() < 20) { apiStatusMsg = "EMPTY"; return false; }

#if ARDUINOJSON_VERSION_MAJOR >= 7
  JsonDocument filter;
  JsonObject acF = filter["ac"][0].to<JsonObject>();
  acF["lat"]=true; acF["lon"]=true; acF["alt_baro"]=true; acF["alt_geom"]=true; acF["gs"]=true; acF["track"]=true; acF["flight"]=true; acF["t"]=true; acF["r"]=true; acF["hex"]=true; acF["desc"]=true; acF["baro_rate"]=true; acF["geom_rate"]=true;
  JsonObject airF = filter["aircraft"][0].to<JsonObject>();
  airF["lat"]=true; airF["lon"]=true; airF["alt_baro"]=true; airF["alt_geom"]=true; airF["gs"]=true; airF["track"]=true; airF["flight"]=true; airF["t"]=true; airF["r"]=true; airF["hex"]=true; airF["desc"]=true; airF["baro_rate"]=true; airF["geom_rate"]=true;
  SpiRamAllocator allocator; JsonDocument doc(&allocator);
#else
  StaticJsonDocument<512> filter;
  JsonObject acF = filter["ac"].createNestedObject();
  acF["lat"]=true; acF["lon"]=true; acF["alt_baro"]=true; acF["alt_geom"]=true; acF["gs"]=true; acF["track"]=true; acF["flight"]=true; acF["t"]=true; acF["r"]=true; acF["hex"]=true; acF["desc"]=true; acF["baro_rate"]=true; acF["geom_rate"]=true;
  JsonObject airF = filter["aircraft"].createNestedObject();
  airF["lat"]=true; airF["lon"]=true; airF["alt_baro"]=true; airF["alt_geom"]=true; airF["gs"]=true; airF["track"]=true; airF["flight"]=true; airF["t"]=true; airF["r"]=true; airF["hex"]=true; airF["desc"]=true; airF["baro_rate"]=true; airF["geom_rate"]=true;
  SpiRamJsonDocument doc(131072);
#endif

  if (deserializeJson(doc, payload, DeserializationOption::Filter(filter))) { apiStatusMsg = "JSON ERR"; return false; }

  // Collect everything in range, then keep the NEAREST ones (the API returns them unsorted)
  const int MAX_COLLECT = 150;
  static AircraftPoint tempPlanes[MAX_COLLECT];
  int tempCount = 0, limitCount = min(cfg.maxAc, MAX_PLANES);
  float rangeLim = cfg.radiusKm;
  JsonArray arr = doc["ac"].as<JsonArray>();
  if (arr.isNull() || arr.size() == 0) arr = doc["aircraft"].as<JsonArray>();

  for (JsonObject ac : arr) {
    if (tempCount >= MAX_COLLECT) break;
    if (!ac["lat"].is<float>() || !ac["lon"].is<float>()) continue;
    double lat = ac["lat"], lon = ac["lon"];
    float d = distanceKm(cfg.lat, cfg.lon, lat, lon);
    if (d > rangeLim) continue;

    int alt = ac["alt_baro"].is<int>() ? (int)ac["alt_baro"] : (ac["alt_geom"].is<int>() ? (int)ac["alt_geom"] : -1);
    if (alt >= 0 && (alt < cfg.minAltFt || alt > cfg.maxAltFt)) continue;

    AircraftPoint &p = tempPlanes[tempCount++];
    p.valid = true; p.lat = lat; p.lon = lon;
    p.distanceKm = d; p.bearingDeg = bearingDeg(cfg.lat, cfg.lon, lat, lon);
    p.altitudeFt = alt; p.speedKt = ac["gs"] | 0.0f; p.trackDeg = ac["track"] | 0.0f;
    strncpy(p.flight, ac["flight"] | "", sizeof(p.flight) - 1); p.flight[sizeof(p.flight) - 1] = '\0';
    strncpy(p.typeCode, ac["t"] | "", sizeof(p.typeCode) - 1); p.typeCode[sizeof(p.typeCode) - 1] = '\0';
    strncpy(p.hex, ac["hex"] | "", sizeof(p.hex) - 1); p.hex[sizeof(p.hex) - 1] = '\0';
    strncpy(p.reg, ac["r"] | "", sizeof(p.reg) - 1); p.reg[sizeof(p.reg) - 1] = '\0';
    strncpy(p.desc, ac["desc"] | "", sizeof(p.desc) - 1); p.desc[sizeof(p.desc) - 1] = '\0';
    p.vertRate = ac["baro_rate"].is<int>() ? (int)ac["baro_rate"] : (ac["geom_rate"].is<int>() ? (int)ac["geom_rate"] : 0);
  }
  std::sort(tempPlanes, tempPlanes + tempCount,
            [](const AircraftPoint &a, const AircraftPoint &b) { return a.distanceKm < b.distanceKm; });
  if (tempCount > limitCount) tempCount = limitCount;

  noInterrupts();
  pendingPlaneCount = tempCount;
  for (int i = 0; i < tempCount; i++) pendingPlanes[i] = tempPlanes[i];
  pendingApiOk = true; pendingDataReady = true;
  interrupts();
  return true;
}

void fetchAircraftData() {
  if (WiFi.status() != WL_CONNECTED) { apiStatusMsg = "NO WIFI"; pendingApiOk = false; pendingPlaneCount = 0; pendingDataReady = true; return; }
  if (cfg.dataMode == 2) {          // local receiver only: no online services at all
    if (cfg.localUrl.length() < 8) { apiStatusMsg = "NO URL"; apiFailStreak = apiFailStreak + 1; pendingApiOk = false; pendingDataReady = true; return; }
    if (tryFetchFromUrl(cfg.localUrl, "local")) { apiFailStreak = 0; return; }
    apiFailStreak = apiFailStreak + 1;
    pendingApiOk = false; pendingDataReady = true;
    return;
  }
  float rangeLim = cfg.radiusKm;
  int apiRadiusNm = max(10, (int)roundf(rangeLim / 1.852f));
  String path = String(cfg.lat, 4) + "/" + String(cfg.lon, 4) + "/" + String(apiRadiusNm);
  if (tryFetchFromUrl("https://api.adsb.lol/v2/point/" + path, "adsb.lol")) { apiFailStreak = 0; return; }
  delay(250);
  if (tryFetchFromUrl("https://opendata.adsb.fi/api/v2/lat/" + String(cfg.lat, 4) + "/lon/" + String(cfg.lon, 4) + "/dist/" + String(apiRadiusNm), "adsb.fi")) { apiFailStreak = 0; return; }
  delay(250);
  if (tryFetchFromUrl("https://api.airplanes.live/v2/point/" + path, "airplanes.live")) { apiFailStreak = 0; return; }
  apiFailStreak = apiFailStreak + 1;    // all sources failed: wait longer before the next try
  pendingApiOk = false; pendingDataReady = true;
}

void aircraftFetchTask(void *parameter) { fetchAircraftData(); fetchInProgress = false; vTaskDelete(NULL); }
void startAircraftFetchBackground() {
  if (isAnyHttpsBusy()) return;
  fetchInProgress = true;
  xTaskCreatePinnedToCore(aircraftFetchTask, "aircraftFetchTask", 24576, NULL, 1, NULL, 0);
}
// ==========================================
// 9b. Plane detail screen: route (adsbdb.com) + photo
// ==========================================
DetailInfo planeDetail, pendingDetail;
volatile bool pendingDetailReady = false;
volatile bool detailPhotoReady   = false;
volatile bool detailPhotoFailed  = false;
volatile uint32_t detailReqId = 0;
bool showDetail = false;
unsigned long detailOpenedAt = 0;
bool autoDetail = false;               // details page was opened automatically (closes itself)
unsigned long autoDetailUntil = 0;
AircraftPoint selPlane;

// Turn accented UTF-8 letters (Zurich, Sao Paulo...) into plain ASCII for the built-in font
String asciify(const String &in) {
  String out = "";
  for (unsigned int i = 0; i < in.length(); i++) {
    uint8_t c = (uint8_t)in[i];
    if (c < 0x80) { out += (char)c; continue; }
    if (c == 0xC3 && i + 1 < in.length()) {
      uint8_t d = (uint8_t)in[++i];
      const char* map =
        "AAAAAAACEEEEIIIIDNOOOOOxOUUUUYTs"   // 0x80-0x9F
        "aaaaaaaceeeeiiiidnooooo/ouuuuyty";  // 0xA0-0xBF
      if (d >= 0x80 && d <= 0xBF) out += map[d - 0x80];
      continue;
    }
    // other multi-byte characters: skip continuation bytes
    if ((c & 0xE0) == 0xC0) i += 1; else if ((c & 0xF0) == 0xE0) i += 2; else if ((c & 0xF8) == 0xF0) i += 3;
    out += '?';
  }
  return out;
}
String fitText(String s, int maxChars) {
  if ((int)s.length() <= maxChars) return s;
  return s.substring(0, maxChars - 2) + "..";
}

String httpGetString(const String &url, int &code) {
  WiFiClientSecure client; client.setInsecure(); client.setTimeout(10);
  HTTPClient http; http.setConnectTimeout(8000); http.setTimeout(10000);
  http.setUserAgent(RADAR_UA);
  code = -1;
  String body = "";
  if (!http.begin(client, url)) return body;
  code = http.GET();
  if (code == 200) body = http.getString();
  http.end();
  return body;
}

// Download a file into PSRAM (http or https, follows redirects). Caller frees.
extern volatile uint32_t detailReqId;
// cancelId: if non-zero, stop as soon as the user opens a different plane
uint8_t* httpGetBytes(const String &url, int &outLen, int maxLen, uint32_t cancelId) {
  outLen = 0;
  bool https = url.startsWith("https");
  WiFiClientSecure sclient; WiFiClient pclient;
  if (https) { sclient.setInsecure(); sclient.setTimeout(10); }
  HTTPClient http; http.setConnectTimeout(8000); http.setTimeout(10000);
  http.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);
  http.setUserAgent(RADAR_UA);
  bool ok = https ? http.begin(sclient, url) : http.begin(pclient, url);
  if (!ok) return nullptr;
  if (http.GET() != 200) { http.end(); return nullptr; }
  int size = http.getSize();
  if (size > maxLen) { http.end(); return nullptr; }
  int cap = (size > 0) ? size : maxLen;
  uint8_t* buf = (uint8_t*)heap_caps_malloc(cap, MALLOC_CAP_SPIRAM);
  if (!buf) { http.end(); return nullptr; }
  WiFiClient* stream = http.getStreamPtr();
  int got = 0; unsigned long t0 = millis();
  while (got < cap && millis() - t0 < 15000) {
    if (cancelId && cancelId != detailReqId) break;
    int avail = stream->available();
    if (avail > 0) { got += stream->readBytes(buf + got, min(avail, cap - got)); t0 = millis(); }
    else if (size <= 0 && !http.connected()) break;
    else delay(5);
  }
  http.end();
  if ((size > 0 && got != size) || got < 100) { heap_caps_free(buf); return nullptr; }
  outLen = got;
  return buf;
}

bool jpegSize(const uint8_t* d, int len, int &w, int &h) {
  int i = 2;
  while (i + 9 < len) {
    if (d[i] != 0xFF) { i++; continue; }
    uint8_t m = d[i + 1];
    if (m == 0xD8 || m == 0x01 || m == 0xFF || (m >= 0xD0 && m <= 0xD7)) { i += (m == 0xFF) ? 1 : 2; continue; }
    int segLen = (d[i + 2] << 8) | d[i + 3];
    if (m >= 0xC0 && m <= 0xCF && m != 0xC4 && m != 0xC8 && m != 0xCC) {
      h = (d[i + 5] << 8) | d[i + 6]; w = (d[i + 7] << 8) | d[i + 8];
      return (w > 0 && h > 0);
    }
    i += 2 + segLen;
  }
  return false;
}

bool drawPhotoFromBytes(const uint8_t* buf, int len, bool clearFirst) {
  int w = 0, h = 0;
  if (!buf || len < 100 || buf[0] != 0xFF || buf[1] != 0xD8 || !jpegSize(buf, len, w, h)) return false;
  float sc = min((float)photoSprite.width() / w, (float)photoSprite.height() / h);
  if (clearFirst) photoSprite.fillScreen(TFT_BLACK);
  return photoSprite.drawJpg(buf, len, 0, 0, photoSprite.width(), photoSprite.height(), 0, 0, sc, sc, middle_center);
}

bool drawPhotoFromUrl(const String &url, bool clearFirst, int maxBytes, uint32_t cancelId) {
  if (url.length() < 10) return false;
  int len = 0;
  uint8_t* buf = httpGetBytes(url, len, maxBytes, cancelId);
  if (!buf) return false;
  bool ok = (cancelId == 0 || cancelId == detailReqId) && drawPhotoFromBytes(buf, len, clearFirst);
  heap_caps_free(buf);
  return ok;
}

void parseAirport(JsonObject ap, String &name, String &place) {
  name = asciify(String((const char*)(ap["name"] | "")));
  String city = asciify(String((const char*)(ap["municipality"] | "")));
  String country = asciify(String((const char*)(ap["country_name"] | "")));
  String code = String((const char*)(ap["iata_code"] | ""));
  place = city;
  if (country.length()) place += (place.length() ? ", " : "") + country;
  if (code.length()) place += " (" + code + ")";
}

// Looks up route + aircraft info on adsbdb.com. Returns false if the network failed.
bool lookupPlaneInfo(const String &hexIn, const String &csIn, DetailInfo &tmp, String &photoUrl, String &thumbUrl) {
  String hex = hexIn; hex.trim();
  String cs = csIn; cs.trim();
  bool netOk = false;
  if (WiFi.status() == WL_CONNECTED) {
    int code = 0;
    String body = "";
    if (hex.length() == 6 && !hex.startsWith("~")) {
      String url = "https://api.adsbdb.com/v0/aircraft/" + hex;
      if (cs.length() > 0) url += "?callsign=" + cs;
      body = httpGetString(url, code);
    }
#if ARDUINOJSON_VERSION_MAJOR >= 7
    JsonDocument doc;
#else
    DynamicJsonDocument doc(8192);
#endif
    if (code > 0) netOk = true;
    if (code == 200 && !deserializeJson(doc, body)) {
      JsonObject ac = doc["response"]["aircraft"];
      if (!ac.isNull()) {
        String manu = asciify(String((const char*)(ac["manufacturer"] | "")));
        String type = asciify(String((const char*)(ac["type"] | "")));
        tmp.acType = (manu.length() && !type.startsWith(manu)) ? manu + " " + type : type;
        tmp.owner  = asciify(String((const char*)(ac["registered_owner"] | "")));
        tmp.reg    = String((const char*)(ac["registration"] | ""));
        photoUrl   = String((const char*)(ac["url_photo"] | ""));
        thumbUrl   = String((const char*)(ac["url_photo_thumbnail"] | ""));
      }
      JsonObject fr = doc["response"]["flightroute"];
      if (!fr.isNull()) {
        tmp.routeKnown = true;
        tmp.airline = asciify(String((const char*)(fr["airline"]["name"] | "")));
        parseAirport(fr["origin"], tmp.fromName, tmp.fromPlace);
        parseAirport(fr["destination"], tmp.toName, tmp.toPlace);
      }
    }
    // Aircraft unknown to adsbdb: still try the route by callsign
    if (!tmp.routeKnown && cs.length() > 0) {
      body = httpGetString("https://api.adsbdb.com/v0/callsign/" + cs, code);
      if (code > 0) netOk = true;
      doc.clear();
      if (code == 200 && !deserializeJson(doc, body)) {
        JsonObject fr = doc["response"]["flightroute"];
        if (!fr.isNull()) {
          tmp.routeKnown = true;
          tmp.airline = asciify(String((const char*)(fr["airline"]["name"] | "")));
          parseAirport(fr["origin"], tmp.fromName, tmp.fromPlace);
          parseAirport(fr["destination"], tmp.toName, tmp.toPlace);
        }
      }
    }
  }
  tmp.valid = true;
  return netOk;
}

String trimmed(const char* c) { String s = String(c); s.trim(); return s; }

// ---------- Cache of looked-up planes (filled in the background for the nearest planes)
const int CACHE_SIZE = 12;
CachedPlane planeCache[CACHE_SIZE];
CachedPlane pendingPrefetch;
volatile bool pendingPrefetchReady = false;
String pfHex = "", pfCall = "";
String lastFailedHex = "";
unsigned long lastPrefetchStart = 0;

int findCache(const char* hex, const char* call) {
  String h = trimmed(hex), c = trimmed(call);
  if (h.length() == 0) return -1;
  for (int i = 0; i < CACHE_SIZE; i++)
    if (planeCache[i].used && planeCache[i].hex == h && planeCache[i].call == c) return i;
  return -1;
}

void prefetchTask(void *parameter) {
  CachedPlane c;
  c.hex = pfHex; c.call = pfCall;
  bool ok = lookupPlaneInfo(c.hex, c.call, c.info, c.photoUrl, c.thumbUrl);
  if (ok && c.thumbUrl.length() > 10) c.thumb = httpGetBytes(c.thumbUrl, c.thumbLen, 150000, 0);
  c.used = ok;
  pendingPrefetch = c;
  pendingPrefetchReady = true;
  prefetchInProgress = false;
  vTaskDelete(NULL);
}

void applyPendingPrefetch() {
  if (!pendingPrefetchReady) return;
  if (!pendingPrefetch.used) {
    lastFailedHex = pendingPrefetch.hex;
    if (pendingPrefetch.thumb) heap_caps_free(pendingPrefetch.thumb);
  } else {
    int slot = -1;
    for (int i = 0; i < CACHE_SIZE; i++) if (planeCache[i].used && planeCache[i].hex == pendingPrefetch.hex) { slot = i; break; }
    if (slot < 0) for (int i = 0; i < CACHE_SIZE; i++) if (!planeCache[i].used) { slot = i; break; }
    if (slot < 0) { slot = 0; for (int i = 1; i < CACHE_SIZE; i++) if (planeCache[i].t < planeCache[slot].t) slot = i; }
    if (planeCache[slot].thumb) heap_caps_free(planeCache[slot].thumb);
    planeCache[slot] = pendingPrefetch;
    planeCache[slot].t = millis();
  }
  pendingPrefetch.thumb = nullptr;
  pendingPrefetchReady = false;
}

// Quietly look up the 3 nearest planes so tapping them is instant
void maybePrefetchNearest() {
  if (!cfg.prefetch || !isLive()) return;
  if (showDetail || isAnyHttpsBusy() || pendingPrefetchReady || WiFi.status() != WL_CONNECTED) return;
  if (millis() - lastPrefetchStart < 2000) return;
  for (int i = 0; i < min(3, planeCount); i++) {   // planes[] is sorted nearest first
    if (!planes[i].valid || strlen(planes[i].hex) != 6) continue;
    if (findCache(planes[i].hex, planes[i].flight) >= 0) continue;
    if (lastFailedHex == planes[i].hex) continue;
    pfHex = String(planes[i].hex); pfCall = trimmed(planes[i].flight);
    lastPrefetchStart = millis();
    prefetchInProgress = true;
    xTaskCreatePinnedToCore(prefetchTask, "prefetchTask", 24576, NULL, 1, NULL, 0);
    return;
  }
}

// ---------- Opening a plane
DetailJob* queuedJob = nullptr;

void fetchPlaneDetail(DetailJob* job) {
  uint32_t myId = job->id;
  String photoUrl = job->photoUrl, thumbUrl = job->thumbUrl;

  if (!job->cached) {
    DetailInfo tmp;
    lookupPlaneInfo(job->hex, job->call, tmp, photoUrl, thumbUrl);
    if (myId != detailReqId) return;           // user already opened another plane
    pendingDetail = tmp; pendingDetailReady = true;
  }

  // 1) Thumbnail: from the cache if we have it, otherwise download it (small, fast)
  bool thumbOk = job->thumb ? drawPhotoFromBytes(job->thumb, job->thumbLen, true)
                            : drawPhotoFromUrl(thumbUrl, true, 150000, myId);
  if (myId != detailReqId) return;
  if (thumbOk) detailPhotoReady = true;
  // 2) Then swap in the sharp full-size photo (skipped if it is very large)
  bool fullOk = drawPhotoFromUrl(photoUrl, !thumbOk, 350000, myId);
  if (myId != detailReqId) return;
  detailPhotoReady = thumbOk || fullOk;
  detailPhotoFailed = !(thumbOk || fullOk);
}

void detailFetchTask(void *parameter) {
  DetailJob* job = (DetailJob*)parameter;
  fetchPlaneDetail(job);
  if (job->thumb) heap_caps_free(job->thumb);
  delete job;
  detailFetchInProgress = false;
  vTaskDelete(NULL);
}

void openPlaneDetail(int idx) {
  if (idx < 0 || idx >= planeCount) return;
  const AircraftPoint &p = planes[idx];
  selPlane = p;
  detailReqId++;
  planeDetail = DetailInfo();
  pendingDetailReady = false;
  detailPhotoReady = false; detailPhotoFailed = false;

  if (queuedJob) { if (queuedJob->thumb) heap_caps_free(queuedJob->thumb); delete queuedJob; }
  DetailJob* job = new DetailJob();
  job->id = detailReqId;
  job->hex = trimmed(p.hex); job->call = trimmed(p.flight);
  int ci = findCache(p.hex, p.flight);
  if (ci >= 0) {
    CachedPlane &c = planeCache[ci];
    planeDetail = c.info;                       // route shows instantly
    job->cached = true;
    job->photoUrl = c.photoUrl; job->thumbUrl = c.thumbUrl;
    if (c.thumb && c.thumbLen > 0) {
      job->thumb = (uint8_t*)heap_caps_malloc(c.thumbLen, MALLOC_CAP_SPIRAM);
      if (job->thumb) { memcpy(job->thumb, c.thumb, c.thumbLen); job->thumbLen = c.thumbLen; }
    }
  }
  queuedJob = job;
  showDetail = true;
  autoDetail = false;
  detailOpenedAt = millis();
}

void startDetailFetchIfRequested() {
  // Runs alongside a radar/weather update instead of waiting for it (only waits for map loading)
  if (!queuedJob || detailFetchInProgress || mapFetchInProgress) return;
  DetailJob* job = queuedJob; queuedJob = nullptr;
  detailFetchInProgress = true;
  xTaskCreatePinnedToCore(detailFetchTask, "detailFetchTask", 24576, job, 1, NULL, 0);
}

void applyPendingDetail() {
  if (!pendingDetailReady) return;
  planeDetail = pendingDetail; pendingDetailReady = false;
}

// ==========================================
// 9c. Recording + replay between live sessions
// ==========================================
// Live data is saved every 30 s to the flash (FAT partition), one file per hour of the day.
// Between live sessions the screen replays the most recent recording for the current time of
// day, moving each plane forward along its recorded track so it glides instead of standing still.
const int REC_SLOT_SEC = 30;
const int REC_SLOTS_PER_HOUR = 3600 / REC_SLOT_SEC;   // 120
const int REC_SLOTS_PER_DAY = 86400 / REC_SLOT_SEC;   // 2880
const int REC_MAX = 24;
const uint32_t REC_MAGIC = 0x52363031;
const long REC_MAX_AGE_SEC = 7L * 86400L;            // ignore recordings older than a week
const int REPLAY_MAX_GAP_SEC = 150;                   // look back this far for a recorded slot

struct __attribute__((packed)) RecPlane {
  int32_t lat, lon;        // degrees * 1e5
  int32_t altFt;           // -1 = unknown
  uint16_t spdKt; uint16_t trk10; int16_t vrate;
  char hex[7]; char flight[9]; char type[5]; char reg[9];
};
struct __attribute__((packed)) RecSlot {
  uint32_t magic; uint32_t epoch; int32_t cLat, cLon; uint8_t count; uint8_t pad[3];
  RecPlane p[REC_MAX];
};

bool recFsOk = false;
long lastRecSlot = -1;
unsigned long lastBgSample = 0;
String replayStatus = "";
static RecSlot recBuf, replaySlot;
int replayCurKey = -1;
bool replayHave = false;
unsigned long lastReplayUpdate = 0;

bool clockValid(time_t &now) { now = time(nullptr); return now > 1700000000; }
int secOfDay(time_t t) { struct tm ti; localtime_r(&t, &ti); return ti.tm_hour * 3600 + ti.tm_min * 60 + ti.tm_sec; }
String recPath(int hour) { char b[20]; snprintf(b, sizeof(b), "/rec/h%02d.bin", hour); return String(b); }

// Each hour file is created once at full size, so any 30 s slot can be overwritten in place
bool ensureRecFile(int hour) {
  String path = recPath(hour);
  const size_t want = (size_t)REC_SLOTS_PER_HOUR * sizeof(RecSlot);
  if (FFat.exists(path)) {
    File f = FFat.open(path, "r"); size_t sz = f ? f.size() : 0; if (f) f.close();
    if (sz >= want) return true;
  }
  if (!FFat.exists("/rec")) FFat.mkdir("/rec");
  File f = FFat.open(path, "w");
  if (!f) return false;
  static uint8_t zeros[1024];
  size_t left = want;
  while (left > 0) {
    size_t n = min(left, sizeof(zeros));
    if (f.write(zeros, n) != n) { f.close(); return false; }
    left -= n;
  }
  f.close();
  return true;
}

void recordSnapshot(const AircraftPoint* arr, int n) {
  if (!recFsOk || !cfg.recordOn) return;
  time_t now; if (!clockValid(now)) return;
  long slotNo = (long)(now / REC_SLOT_SEC);
  if (slotNo == lastRecSlot) return;
  int sod = secOfDay(now);
  int hour = sod / 3600, idx = (sod % 3600) / REC_SLOT_SEC;
  if (!ensureRecFile(hour)) return;

  memset(&recBuf, 0, sizeof(recBuf));
  recBuf.magic = REC_MAGIC; recBuf.epoch = (uint32_t)now;
  recBuf.cLat = lround(cfg.lat * 1e5); recBuf.cLon = lround(cfg.lon * 1e5);
  int c = 0;
  for (int i = 0; i < n && c < REC_MAX; i++) {
    if (!arr[i].valid) continue;
    RecPlane &r = recBuf.p[c++];
    r.lat = lround(arr[i].lat * 1e5); r.lon = lround(arr[i].lon * 1e5);
    r.altFt = arr[i].altitudeFt;
    r.spdKt = (uint16_t)constrain((int)arr[i].speedKt, 0, 65535);
    r.trk10 = (uint16_t)constrain((int)(arr[i].trackDeg * 10.0f), 0, 3599);
    r.vrate = (int16_t)constrain(arr[i].vertRate, -32000, 32000);
    strlcpy(r.hex, arr[i].hex, sizeof(r.hex));       strlcpy(r.flight, arr[i].flight, sizeof(r.flight));
    strlcpy(r.type, arr[i].typeCode, sizeof(r.type)); strlcpy(r.reg, arr[i].reg, sizeof(r.reg));
  }
  recBuf.count = c;

  File f = FFat.open(recPath(hour), "r+");
  if (!f) return;
  f.seek((size_t)idx * sizeof(RecSlot));
  f.write((const uint8_t*)&recBuf, sizeof(recBuf));
  f.close();
  lastRecSlot = slotNo;
  replayCurKey = -1;   // re-read on the next replay update
}

bool loadReplaySlot(int key) {
  int hour = key / REC_SLOTS_PER_HOUR, idx = key % REC_SLOTS_PER_HOUR;
  String path = recPath(hour);
  if (!FFat.exists(path)) return false;
  File f = FFat.open(path, "r"); if (!f) return false;
  f.seek((size_t)idx * sizeof(RecSlot));
  bool ok = f.read((uint8_t*)&replaySlot, sizeof(RecSlot)) == sizeof(RecSlot);
  f.close();
  return ok && replaySlot.magic == REC_MAGIC && replaySlot.count <= REC_MAX;
}

void updateReplay() {
  if (millis() - lastReplayUpdate < 1000) return;
  lastReplayUpdate = millis();
  planeCount = 0;
  time_t now;
  if (!cfg.replayOn) { replayStatus = ""; return; }
  if (!recFsOk) { replayStatus = "REPLAY: NO STORAGE"; return; }
  if (!clockValid(now)) { replayStatus = "REPLAY: WAITING FOR CLOCK"; return; }

  int sod = secOfDay(now);
  int curKey = sod / REC_SLOT_SEC;
  if (curKey != replayCurKey) {
    replayCurKey = curKey; replayHave = false;
    for (int back = 0; back * REC_SLOT_SEC <= REPLAY_MAX_GAP_SEC; back++) {
      int key = (curKey - back + REC_SLOTS_PER_DAY) % REC_SLOTS_PER_DAY;
      if (!loadReplaySlot(key)) continue;
      long age = (long)(now - (time_t)replaySlot.epoch);
      if (age < 0 || age > REC_MAX_AGE_SEC) continue;
      // Recorded somewhere else (another location preset)? Then it doesn't fit this map.
      if (distanceKm(cfg.lat, cfg.lon, replaySlot.cLat / 1e5, replaySlot.cLon / 1e5) > 2.0f) continue;
      replayHave = true; break;
    }
  }
  if (!replayHave) { replayStatus = "NO RECORDING FOR THIS TIME YET"; return; }

  time_t recT = (time_t)replaySlot.epoch;
  int dt = (sod - secOfDay(recT) + 86400) % 86400;     // seconds since the recorded moment (time of day)
  if (dt > REPLAY_MAX_GAP_SEC + REC_SLOT_SEC) { replayStatus = "NO RECORDING FOR THIS TIME YET"; return; }

  int c = 0;
  for (int i = 0; i < replaySlot.count && c < MAX_PLANES; i++) {
    const RecPlane &r = replaySlot.p[i];
    double lat = r.lat / 1e5, lon = r.lon / 1e5;
    float trk = r.trk10 / 10.0f;
    if (r.spdKt > 0) {                                  // dead reckoning along the recorded track
      double distM = r.spdKt * 0.514444 * dt;
      double br = trk * DEG_TO_RAD;
      lat += (distM * cos(br)) / 111320.0;
      lon += (distM * sin(br)) / (111320.0 * cos(lat * DEG_TO_RAD));
    }
    float d = distanceKm(cfg.lat, cfg.lon, lat, lon);
    if (d > cfg.radiusKm) continue;
    AircraftPoint &p = planes[c++];
    memset(&p, 0, sizeof(p));
    p.valid = true; p.lat = lat; p.lon = lon; p.distanceKm = d;
    p.bearingDeg = bearingDeg(cfg.lat, cfg.lon, lat, lon);
    p.altitudeFt = (r.altFt >= 0) ? max(0, (int)(r.altFt + (long)r.vrate * dt / 60)) : -1;
    p.speedKt = r.spdKt; p.trackDeg = trk; p.vertRate = r.vrate;
    strlcpy(p.hex, r.hex, sizeof(p.hex));        strlcpy(p.flight, r.flight, sizeof(p.flight));
    strlcpy(p.typeCode, r.type, sizeof(p.typeCode)); strlcpy(p.reg, r.reg, sizeof(p.reg));
  }
  std::sort(planes, planes + c, [](const AircraftPoint &a, const AircraftPoint &b) { return a.distanceKm < b.distanceKm; });
  planeCount = c;

  struct tm rt, nt; localtime_r(&recT, &rt); localtime_r(&now, &nt);
  char when[24];
  strftime(when, sizeof(when), (rt.tm_yday == nt.tm_yday && rt.tm_year == nt.tm_year) ? "today %H:%M" : "%a %d.%m %H:%M", &rt);
  replayStatus = "REPLAY - recorded " + String(when);
}

void clearRecordings() {
  for (int h = 0; h < 24; h++) { String p = recPath(h); if (FFat.exists(p)) FFat.remove(p); }
  lastRecSlot = -1; replayCurKey = -1;
}

void applyPendingAircraftData() {
  if (liveJustStarted) { liveJustStarted = false; planeCount = 0; replayStatus = ""; }
  if (!isLive()) {
    // A background sample (or a fetch that finished after the session ended): record it, don't show it
    if (pendingDataReady) { if (pendingApiOk) recordSnapshot(pendingPlanes, pendingPlaneCount); pendingDataReady = false; }
    updateReplay();
    return;
  }
  replayStatus = "";
  if (!pendingDataReady) return;
  noInterrupts();
  planeCount = pendingPlaneCount;
  for (int i = 0; i < planeCount; i++) planes[i] = pendingPlanes[i];
  apiOk = pendingApiOk; pendingDataReady = false;
  interrupts();
  if (apiOk) recordSnapshot(planes, planeCount);
}

// ==========================================
// 10. 터치 UI (VIEW / SET 버튼 + 3탭 설정 화면)
// ==========================================
bool showRegionMenu   = false;
bool showViewMenu     = false;
bool showSettingsMenu = false;
int  settingsTab      = 0; // 0:RADAR, 1:WEATHER, 2:DATA, 3:SYSTEM

// Settings screen: each tab is a scrollable list of rows (drag up/down to scroll)
const int SET_TABS = 4;
const int SET_VIEW_Y = 96, SET_VIEW_H = 302, SET_ROW_H = 50;
int settingsScroll = 0, settingsMaxScroll = 0;
bool confirmDelete = false;
unsigned long recDeletedAt = 0;
unsigned long lastTouchTime = 0;

struct TouchPreset {
  const char* name; double lat; double lon; const char* tzPosix; const char* tzLabel;
};
const TouchPreset TOUCH_PRESETS[9] = {
  {"BENGLEN",   47.3604,   8.6378, HOME_TZ, HOME_TZ_LABEL},
  {"ZURICH",    47.4582,   8.5555, "CET-1CEST,M3.5.0,M10.5.0/3", "ZURICH (CET)"},
  {"GENEVA",    46.2381,   6.1090, "CET-1CEST,M3.5.0,M10.5.0/3", "GENEVA (CET)"},
  {"NARITA",    35.7720, 140.3929, "JST-9", "TOKYO (UTC+9)"},
  {"SINGAPORE",  1.3644, 103.9915, "SGT-8", "SINGAPORE (UTC+8)"},
  {"HONGKONG",  22.3080, 113.9185, "SGT-8", "HONGKONG (UTC+8)"},
  {"LONDON",    51.4700,  -0.4543, "GMT0BST,M3.5.0/1,M10.5.0", "LONDON (UK)"},
  {"PARIS",     49.0097,   2.5479, "CET-1CEST,M3.5.0,M10.5.0/3", "PARIS (CET)"},
  {"NEWYORK",   40.6413, -73.7781, "EST5EDT,M3.2.0,M11.1.0", "NEW YORK (ET)"}
};
const char* MAP_NAMES[MAP_STYLE_COUNT] = {"DARK GRAY", "ROADMAP", "SATELLITE", "SWISS PHOTO"};

// ---- Gestures: tap (on release), drag to move around when zoomed, two-finger pinch to zoom
int gState = 0;                 // 0 idle, 1 finger down, 2 dragging, 3 pinching, 4 scrolling settings
int gStartX = 0, gStartY = 0, gLastX = 0, gLastY = 0;
float pinchD0 = 1, pinchR0 = 1;
double pinchLat0 = 0, pinchLon0 = 0;
bool viewChanged = false;
unsigned long lastInteraction = 0;

bool gesturesAllowed() {
  return cfg.viewMode == 0 && !showSettingsMenu && !showViewMenu && !showRegionMenu && !showDetail;
}

void screenToGeo(float x, float y, double &lat, double &lon) {
  double S = viewS();
  lon = lonFromW0x(w0x(viewLon) + (x - CX) / S);
  lat = latFromW0y(w0y(viewLat) + (y - CY) / S);
}

void handleTouchInput() {
  lgfx::touch_point_t tp[2];
  int n = lcd.getTouch(tp, 2);
  if (n > 0) lastInteraction = millis();

  if (n == 0) {
    if (gState == 1) handleTap(gStartX, gStartY);          // finger lifted without moving = tap
    if (viewChanged) { viewChanged = false; startMapFetchBackground(); }   // load a sharp map
    gState = 0;
    return;
  }

  if (n >= 2 && gesturesAllowed()) {
    float mx = (tp[0].x + tp[1].x) * 0.5f, my = (tp[0].y + tp[1].y) * 0.5f;
    float d = max(20.0f, (float)hypot((float)(tp[0].x - tp[1].x), (float)(tp[0].y - tp[1].y)));
    if (gState != 3) {
      gState = 3; pinchD0 = d; pinchR0 = viewRadiusKm;
      screenToGeo(mx, my, pinchLat0, pinchLon0);           // the spot between the fingers
      return;
    }
    viewRadiusKm = pinchR0 * pinchD0 / d;                  // fingers apart = zoom in
    clampView();
    // keep the spot between the fingers under the fingers
    double S = viewS();
    viewLon = lonFromW0x(w0x(pinchLon0) - (mx - CX) / S);
    viewLat = latFromW0y(w0y(pinchLat0) - (my - CY) / S);
    clampView();
    viewChanged = true;
    return;
  }

  int x = tp[0].x, y = tp[0].y;
  if (gState == 0) { gState = 1; gStartX = gLastX = x; gStartY = gLastY = y; return; }
  if (gState == 3) { gState = 2; gLastX = x; gLastY = y; return; }   // one finger left after a pinch
  // Settings: drag up/down to scroll the list
  if (gState == 1 && showSettingsMenu && abs(y - gStartY) > 10 && gStartY >= SET_VIEW_Y && gStartY <= SET_VIEW_Y + SET_VIEW_H) {
    gState = 4; gLastY = gStartY;
  }
  if (gState == 4) {
    settingsScroll = constrain(settingsScroll - (y - gLastY), 0, settingsMaxScroll);
    gLastY = y;
    return;
  }
  if (gState == 1 && gesturesAllowed() && isZoomed() && hypot((float)(x - gStartX), (float)(y - gStartY)) > 12) {
    gState = 2; gLastX = gStartX; gLastY = gStartY;
  }
  if (gState == 2) {
    double S = viewS();
    viewLon = lonFromW0x(w0x(viewLon) - (x - gLastX) / S);
    viewLat = latFromW0y(w0y(viewLat) - (y - gLastY) / S);
    gLastX = x; gLastY = y;
    clampView();
    viewChanged = true;
  }
}

void drawTopActionButtons() {
  int vx = (cfg.viewMode == 1) ? 10 : 145;
  int vy = (cfg.viewMode == 1) ? 16 : 6;
  int vw = (cfg.viewMode == 1) ? 74 : 90;

  int sx = (cfg.viewMode == 1) ? 396 : 245;
  int sy = vy;
  int sw = vw;

  radarCanvas.fillRoundRect(vx, vy, vw, 30, 8, colWxPanel);
  radarCanvas.drawRoundRect(vx, vy, vw, 30, 8, greenBright);
  radarCanvas.setTextDatum(middle_center);
  radarCanvas.setTextSize(2); radarCanvas.setTextColor(greenBright);
  radarCanvas.drawString("VIEW", vx + vw / 2, vy + 15);

  radarCanvas.fillRoundRect(sx, sy, sw, 30, 8, colWxPanel);
  radarCanvas.drawRoundRect(sx, sy, sw, 30, 8, colRiver);
  radarCanvas.setTextColor(colRiver);
  radarCanvas.drawString("SET", sx + sw / 2, sy + 15);
}

enum { ROW_STEP, ROW_CHOICE, ROW_TOGGLE, ROW_ACTION, ROW_INFO };
enum SetId : uint8_t {
  S_NONE, S_MAP, S_RADIUS, S_UDIST, S_UALT, S_USPD, S_MAPBG, S_SCAN, S_CALL, S_ALT, S_SPD, S_HDG, S_DST,
  S_TYPE, S_VEC, S_MAXAC, S_MINALT, S_MAXALT,
  S_TEMP, S_PRECU, S_WXCARD, S_WXLOC, S_FEEL, S_WPRC, S_HUM, S_WIND, S_PRES,
  S_DMODE, S_LIVEMIN, S_REFRESH, S_REC, S_REPLAY, S_BG, S_PREF, S_AUTOINFO, S_DELREC,
  S_BRIGHT, S_AP, S_RESTART
};
struct SetRow { uint8_t type; uint8_t id; const char* label; String value; bool on; };
const int SET_MAX_ROWS = 20;

// Move v to the previous/next entry of a list of allowed values
int stepList(int v, const int* list, int n, int dir) {
  int cur = 0;
  for (int k = 0; k < n; k++) if (v >= list[k]) cur = k;
  return list[constrain(cur + dir, 0, n - 1)];
}
static const int L_RADIUS[]  = {5, 10, 15, 20, 30, 40, 50, 75, 100, 150, 200};
static const int L_MAXAC[]   = {5, 10, 15, 20, 24, 30, 40};
static const int L_MINALT[]  = {0, 500, 1000, 2000, 5000, 10000, 20000};
static const int L_MAXALT[]  = {2000, 5000, 10000, 20000, 30000, 45000, 60000};
static const int L_LIVEMIN[] = {10, 15, 30, 60, 120};
static const int L_REFRESH[] = {5, 10, 15, 20, 30, 60};
static const int L_BG[]      = {0, 2, 5, 10};
static const int L_AUTO[]    = {0, 5, 8, 10, 15, 20, 30};
#define LN(a) (int)(sizeof(a) / sizeof(a[0]))

String altStr(int ft) { return (cfg.unitAlt == 1) ? String(ft) + " ft" : String((int)(ft * 0.3048f)) + " m"; }

int buildSettingsRows(SetRow* r) {
  int n = 0;
  auto add = [&](uint8_t type, uint8_t id, const char* label, String val, bool on) {
    if (n < SET_MAX_ROWS) { r[n].type = type; r[n].id = id; r[n].label = label; r[n].value = val; r[n].on = on; n++; }
  };
  auto step = [&](uint8_t id, const char* l, String v) { add(ROW_STEP, id, l, v, false); };
  auto choice = [&](uint8_t id, const char* l, String v) { add(ROW_CHOICE, id, l, v, true); };
  auto tog = [&](uint8_t id, const char* l, bool on) { add(ROW_TOGGLE, id, l, on ? "ON" : "OFF", on); };

  if (settingsTab == 0) {
    step(S_MAP, "Map style", MAP_NAMES[constrain(cfg.mapStyle, 0, MAP_STYLE_COUNT - 1)]);
    step(S_RADIUS, "Radius", String((int)cfg.radiusKm) + " km");
    choice(S_UDIST, "Distance unit", cfg.unitDist == 1 ? "nm" : "km");
    choice(S_UALT, "Altitude unit", cfg.unitAlt == 1 ? "ft" : "m");
    choice(S_USPD, "Speed unit", cfg.unitSpeed == 1 ? "kt" : "km/h");
    tog(S_MAPBG, "Map background", cfg.showMapBg);
    tog(S_SCAN, "Scan line", cfg.showScanLine);
    tog(S_CALL, "Callsign", cfg.showCallsign);
    tog(S_TYPE, "Aircraft type", cfg.showAcType);
    tog(S_ALT, "Altitude", cfg.showAltitude);
    tog(S_SPD, "Speed", cfg.showSpeed);
    tog(S_HDG, "Heading", cfg.showHeading);
    tog(S_DST, "Distance", cfg.showDistance);
    tog(S_VEC, "Heading vectors", cfg.showVectors);
    step(S_MAXAC, "Max aircraft", String(cfg.maxAc));
    step(S_MINALT, "Min altitude", altStr(cfg.minAltFt));
    step(S_MAXALT, "Max altitude", altStr(cfg.maxAltFt));
  } else if (settingsTab == 1) {
    choice(S_TEMP, "Temperature", cfg.unitTemp == 0 ? "C" : "F");
    choice(S_PRECU, "Precip. unit", cfg.unitPrecip == 0 ? "mm" : "in");
    tog(S_WXCARD, "Weather card", cfg.wxShowCards);
    tog(S_WXLOC, "Use radar loc.", cfg.wxUseRadarLoc);
    tog(S_FEEL, "Feels like", cfg.wxFeelsLike);
    tog(S_WPRC, "Precipitation", cfg.wxPrecip);
    tog(S_HUM, "Humidity", cfg.wxHumidity);
    tog(S_WIND, "Wind", cfg.wxWind);
    tog(S_PRES, "Pressure", cfg.wxPressure);
  } else if (settingsTab == 2) {
    choice(S_DMODE, "Aircraft data", cfg.dataMode == 0 ? "ON DEMAND" : cfg.dataMode == 1 ? "ALWAYS" : "LOCAL");
    step(S_LIVEMIN, "Session length", String(cfg.liveMin) + " min");
    step(S_REFRESH, "Always-live rate", String(cfg.refreshSec) + " s");
    step(S_AUTOINFO, "Auto Info", cfg.autoInfoSec > 0 ? String(cfg.autoInfoSec) + " s" : String("OFF"));
    tog(S_PREF, "Prefetch 3", cfg.prefetch);
    tog(S_REC, "Record live", cfg.recordOn);
    tog(S_REPLAY, "Replay", cfg.replayOn);
    if (cfg.dataMode == 2)
      add(ROW_INFO, S_NONE, "", cfg.localUrl.length() ? cfg.localUrl : String("Set the receiver URL in the web console"), cfg.localUrl.length() == 0);
    step(S_BG, "Bg sample", cfg.bgSampleMin > 0 ? String(cfg.bgSampleMin) + " min" : String("OFF"));
    const char* dl = (millis() - recDeletedAt < 3000 && recDeletedAt) ? "Recordings deleted"
                   : confirmDelete ? "Tap again to delete" : "Delete recordings";
    add(ROW_ACTION, S_DELREC, dl, "", confirmDelete);
  } else {
    step(S_BRIGHT, "Brightness", String(cfg.brightness) + " %");
    add(ROW_INFO, S_NONE, "", "FW v" + String(FW_VERSION) + " - " + cfg.ssid, false);
    add(ROW_INFO, S_NONE, "", "http://" + WiFi.localIP().toString() + "  " + cfg.hostname + ".local", true);
    add(ROW_ACTION, S_AP, "Wi-Fi AP setup", "", false);
    add(ROW_ACTION, S_RESTART, "Restart ESP32", "", false);
  }
  return n;
}

void settingsRowChange(uint8_t id, int dir) {
  if (id != S_DELREC) confirmDelete = false;
  switch (id) {
    case S_MAP:     cfg.mapStyle = (cfg.mapStyle + (dir < 0 ? MAP_STYLE_COUNT - 1 : 1)) % MAP_STYLE_COUNT; break;
    case S_RADIUS:  cfg.radiusKm = stepList((int)(cfg.radiusKm + 0.5f), L_RADIUS, LN(L_RADIUS), dir); break;
    case S_UDIST:   cfg.unitDist = 1 - cfg.unitDist; break;
    case S_UALT:    cfg.unitAlt = 1 - cfg.unitAlt; break;
    case S_USPD:    cfg.unitSpeed = 1 - cfg.unitSpeed; break;
    case S_MAPBG:   cfg.showMapBg = !cfg.showMapBg; break;
    case S_SCAN:    cfg.showScanLine = !cfg.showScanLine; break;
    case S_CALL:    cfg.showCallsign = !cfg.showCallsign; break;
    case S_TYPE:    cfg.showAcType = !cfg.showAcType; break;
    case S_ALT:     cfg.showAltitude = !cfg.showAltitude; break;
    case S_SPD:     cfg.showSpeed = !cfg.showSpeed; break;
    case S_HDG:     cfg.showHeading = !cfg.showHeading; break;
    case S_DST:     cfg.showDistance = !cfg.showDistance; break;
    case S_VEC:     cfg.showVectors = !cfg.showVectors; break;
    case S_MAXAC:   cfg.maxAc = stepList(cfg.maxAc, L_MAXAC, LN(L_MAXAC), dir); break;
    case S_MINALT:  cfg.minAltFt = stepList(cfg.minAltFt, L_MINALT, LN(L_MINALT), dir); break;
    case S_MAXALT:  cfg.maxAltFt = stepList(cfg.maxAltFt, L_MAXALT, LN(L_MAXALT), dir); break;
    case S_TEMP:    cfg.unitTemp = 1 - cfg.unitTemp; break;
    case S_PRECU:   cfg.unitPrecip = 1 - cfg.unitPrecip; break;
    case S_WXCARD:  cfg.wxShowCards = !cfg.wxShowCards; break;
    case S_WXLOC:   cfg.wxUseRadarLoc = !cfg.wxUseRadarLoc; break;
    case S_FEEL:    cfg.wxFeelsLike = !cfg.wxFeelsLike; break;
    case S_WPRC:    cfg.wxPrecip = !cfg.wxPrecip; break;
    case S_HUM:     cfg.wxHumidity = !cfg.wxHumidity; break;
    case S_WIND:    cfg.wxWind = !cfg.wxWind; break;
    case S_PRES:    cfg.wxPressure = !cfg.wxPressure; break;
    case S_DMODE:   cfg.dataMode = (cfg.dataMode + 1) % 3; apiFailStreak = 0; break;
    case S_LIVEMIN: cfg.liveMin = stepList(cfg.liveMin, L_LIVEMIN, LN(L_LIVEMIN), dir); break;
    case S_REFRESH: cfg.refreshSec = stepList(cfg.refreshSec, L_REFRESH, LN(L_REFRESH), dir); break;
    case S_AUTOINFO:cfg.autoInfoSec = stepList(cfg.autoInfoSec, L_AUTO, LN(L_AUTO), dir); break;
    case S_PREF:    cfg.prefetch = !cfg.prefetch; break;
    case S_REC:     cfg.recordOn = !cfg.recordOn; break;
    case S_REPLAY:  cfg.replayOn = !cfg.replayOn; break;
    case S_BG:      cfg.bgSampleMin = stepList(cfg.bgSampleMin, L_BG, LN(L_BG), dir); break;
    case S_DELREC:
      if (!confirmDelete) confirmDelete = true;
      else { clearRecordings(); confirmDelete = false; recDeletedAt = millis(); }
      break;
    case S_BRIGHT:
      cfg.brightness = constrain(cfg.brightness + dir * 10, 10, 100);
      lcd.setBrightness(map(cfg.brightness, 10, 100, 25, 255));
      break;
    case S_AP:      runApSetupPortal(); break;
    case S_RESTART: ESP.restart(); break;
  }
}

void drawSettingsMenuOverlay() {
  if (!showSettingsMenu) return;

  radarCanvas.fillRoundRect(14, 14, 452, 452, 14, colWxPanel);
  radarCanvas.drawRoundRect(14, 14, 452, 452, 14, greenBright);

  radarCanvas.setTextDatum(middle_center);
  radarCanvas.setTextSize(2); radarCanvas.setTextColor(TFT_YELLOW);
  radarCanvas.drawString("RADAR 360 SETTINGS", CX, 34);

  const char* tabNames[SET_TABS] = {"RADAR", "WEATHER", "DATA", "SYSTEM"};
  for (int i = 0; i < SET_TABS; i++) {
    int tx = 26 + i * 108;
    bool act = (settingsTab == i);
    radarCanvas.fillRoundRect(tx, 52, 102, 34, 8, act ? radarCanvas.color565(18, 72, 42) : TFT_BLACK);
    radarCanvas.drawRoundRect(tx, 52, 102, 34, 8, act ? greenBright : colWxBorder);
    radarCanvas.setTextSize(2); radarCanvas.setTextColor(act ? greenBright : TFT_LIGHTGREY);
    radarCanvas.drawString(tabNames[i], tx + 51, 69);
  }

  static SetRow rows[SET_MAX_ROWS];
  int n = buildSettingsRows(rows);
  settingsMaxScroll = max(0, n * SET_ROW_H - SET_VIEW_H);
  settingsScroll = constrain(settingsScroll, 0, settingsMaxScroll);

  // Fit a value into a box: size 2 if it fits, otherwise size 1
  auto fitSize = [&](const String &v, int w) {
    radarCanvas.setTextSize(2);
    if (radarCanvas.textWidth(v) > w) radarCanvas.setTextSize(1);
  };

  radarCanvas.setClipRect(20, SET_VIEW_Y, 440, SET_VIEW_H);
  for (int i = 0; i < n; i++) {
    int y = SET_VIEW_Y + i * SET_ROW_H - settingsScroll;
    if (y + SET_ROW_H < SET_VIEW_Y || y > SET_VIEW_Y + SET_VIEW_H) continue;
    SetRow &r = rows[i];
    int cy = y + SET_ROW_H / 2;
    radarCanvas.drawFastHLine(28, y + SET_ROW_H - 1, 424, colWxBorder);

    if (r.type == ROW_ACTION) {
      uint16_t bc = (r.id == S_DELREC && r.on) ? TFT_RED : colRiver;
      radarCanvas.fillRoundRect(28, y + 5, 424, 40, 8, TFT_BLACK);
      radarCanvas.drawRoundRect(28, y + 5, 424, 40, 8, bc);
      radarCanvas.setTextDatum(middle_center); radarCanvas.setTextSize(2); radarCanvas.setTextColor(TFT_WHITE);
      radarCanvas.drawString(r.label, CX, cy);
      continue;
    }
    if (r.type == ROW_INFO) {
      radarCanvas.setTextDatum(middle_center); radarCanvas.setTextColor(r.on ? TFT_YELLOW : colRiver);
      fitSize(r.value, 420);
      radarCanvas.drawString(r.value, CX, cy);
      continue;
    }

    radarCanvas.setTextDatum(middle_left); radarCanvas.setTextSize(2); radarCanvas.setTextColor(TFT_LIGHTGREY);
    radarCanvas.drawString(r.label, 32, cy);

    if (r.type == ROW_STEP) {
      radarCanvas.fillRoundRect(236, y + 5, 44, 40, 8, TFT_BLACK); radarCanvas.drawRoundRect(236, y + 5, 44, 40, 8, colRiver);
      radarCanvas.fillRoundRect(404, y + 5, 44, 40, 8, TFT_BLACK); radarCanvas.drawRoundRect(404, y + 5, 44, 40, 8, colRiver);
      radarCanvas.setTextDatum(middle_center); radarCanvas.setTextSize(2); radarCanvas.setTextColor(TFT_WHITE);
      radarCanvas.drawString("<", 258, cy); radarCanvas.drawString(">", 426, cy);
      radarCanvas.setTextColor(greenBright); fitSize(r.value, 116);
      radarCanvas.drawString(r.value, 342, cy);
    } else {   // ROW_CHOICE / ROW_TOGGLE: a pill on the right, tap anywhere on the row
      bool on = r.on;
      radarCanvas.fillRoundRect(330, y + 7, 118, 36, 18, on ? radarCanvas.color565(18, 72, 42) : TFT_BLACK);
      radarCanvas.drawRoundRect(330, y + 7, 118, 36, 18, on ? greenBright : colWxBorder);
      radarCanvas.setTextDatum(middle_center); radarCanvas.setTextColor(on ? greenBright : TFT_LIGHTGREY);
      fitSize(r.value, 104);
      radarCanvas.drawString(r.value, 389, cy);
    }
  }
  radarCanvas.clearClipRect();

  // Scroll bar + fade hints when the list is longer than the window
  if (settingsMaxScroll > 0) {
    int total = n * SET_ROW_H;
    int th = max(24, SET_VIEW_H * SET_VIEW_H / total);
    int ty = SET_VIEW_Y + (SET_VIEW_H - th) * settingsScroll / settingsMaxScroll;
    radarCanvas.fillRoundRect(456, SET_VIEW_Y, 5, SET_VIEW_H, 2, TFT_BLACK);
    radarCanvas.fillRoundRect(456, ty, 5, th, 2, greenBright);
    radarCanvas.setTextDatum(middle_center); radarCanvas.setTextSize(1); radarCanvas.setTextColor(greenDim);
    if (settingsScroll < settingsMaxScroll) radarCanvas.drawString("drag up for more", CX, SET_VIEW_Y + SET_VIEW_H + 4);
  }

  radarCanvas.fillRoundRect(34, 408, 200, 44, 10, radarCanvas.color565(18, 92, 52));
  radarCanvas.drawRoundRect(34, 408, 200, 44, 10, greenBright);
  radarCanvas.setTextDatum(middle_center); radarCanvas.setTextSize(2); radarCanvas.setTextColor(TFT_WHITE);
  radarCanvas.drawString("SAVE & APPLY", 134, 430);

  radarCanvas.fillRoundRect(246, 408, 200, 44, 10, radarCanvas.color565(90, 24, 24));
  radarCanvas.drawRoundRect(246, 408, 200, 44, 10, TFT_RED);
  radarCanvas.drawString("CANCEL", 346, 430);
}

void drawViewMenuOverlay() {
  if (!showViewMenu) return;
  radarCanvas.fillRoundRect(60, 100, 360, 280, 16, colWxPanel);
  radarCanvas.drawRoundRect(60, 100, 360, 280, 16, colRiver);
  radarCanvas.setTextDatum(middle_center); radarCanvas.setTextSize(2); radarCanvas.setTextColor(TFT_YELLOW);
  radarCanvas.drawString("SELECT ACTIVE VIEW", CX, 134);

  const char* labels[2] = {"FLIGHT RADAR", "WEATHER VIEW"};
  for (int i = 0; i < 2; i++) {
    int by = 166 + i * 74;
    bool isCur = (cfg.viewMode == i);
    radarCanvas.fillRoundRect(90, by, 300, 56, 12, isCur ? radarCanvas.color565(18, 72, 42) : TFT_BLACK);
    radarCanvas.drawRoundRect(90, by, 300, 56, 12, isCur ? greenBright : colWxBorder);
    radarCanvas.setTextColor(isCur ? greenBright : TFT_WHITE);
    radarCanvas.drawString(labels[i], CX, by + 28);
  }
  radarCanvas.fillRoundRect(165, 322, 150, 40, 10, radarCanvas.color565(90, 24, 24));
  radarCanvas.drawRoundRect(165, 322, 150, 40, 10, TFT_RED);
  radarCanvas.setTextColor(TFT_WHITE); radarCanvas.drawString("CANCEL", CX, 342);
}

void drawRegionMenuOverlay() {
  if (!showRegionMenu) return;
  radarCanvas.fillRoundRect(30, 50, 420, 380, 16, colWxPanel);
  radarCanvas.drawRoundRect(30, 50, 420, 380, 16, greenBright);
  radarCanvas.setTextDatum(middle_center); radarCanvas.setTextSize(2); radarCanvas.setTextColor(TFT_YELLOW);
  radarCanvas.drawString("SELECT REGION", CX, 82);

  for (int i = 0; i < 9; i++) {
    int bx = 48 + (i % 3) * 132, by = 112 + (i / 3) * 84;
    bool isCur = (cfg.presetName == TOUCH_PRESETS[i].name);
    radarCanvas.fillRoundRect(bx, by, 120, 70, 10, isCur ? radarCanvas.color565(18, 72, 42) : TFT_BLACK);
    radarCanvas.drawRoundRect(bx, by, 120, 70, 10, isCur ? greenBright : colWxBorder);
    radarCanvas.setTextColor(isCur ? greenBright : TFT_WHITE);
    radarCanvas.drawString(TOUCH_PRESETS[i].name, bx + 60, by + 35);
  }
  radarCanvas.fillRoundRect(165, 372, 150, 42, 10, radarCanvas.color565(90, 24, 24));
  radarCanvas.drawRoundRect(165, 372, 150, 42, 10, TFT_RED);
  radarCanvas.setTextColor(TFT_WHITE); radarCanvas.drawString("CANCEL", CX, 393);
}

void handleTap(int tx, int ty) {

  if (showDetail) {
    if (millis() - detailOpenedAt > 800) showDetail = false;
    return;
  }

  if (showSettingsMenu) {
    if (ty >= 50 && ty <= 88) {
      for (int i = 0; i < SET_TABS; i++) {
        if (tx >= 26 + i * 108 && tx <= 128 + i * 108) {
          if (settingsTab != i) { settingsTab = i; settingsScroll = 0; confirmDelete = false; }
          return;
        }
      }
    }
    if (tx >= 34 && tx <= 234 && ty >= 408 && ty <= 452) {
      saveConfig();
      lcd.setBrightness(map(cfg.brightness, 10, 100, 25, 255));
      showSettingsMenu = false;
      resetView();
      startMapFetchBackground();
      lastApiFetchTime = millis() - ((unsigned long)cfg.refreshSec * 1000UL);
      lastWxFetchTime  = millis() - WX_FETCH_INTERVAL + 4000UL;
      return;
    }
    if (tx >= 246 && tx <= 446 && ty >= 408 && ty <= 452) {
      loadConfig();
      lcd.setBrightness(map(cfg.brightness, 10, 100, 25, 255));
      showSettingsMenu = false;
      return;
    }
    if (ty >= SET_VIEW_Y && ty < SET_VIEW_Y + SET_VIEW_H) {
      static SetRow rows[SET_MAX_ROWS];
      int n = buildSettingsRows(rows);
      int i = (ty - SET_VIEW_Y + settingsScroll) / SET_ROW_H;
      if (i < 0 || i >= n) return;
      SetRow &r = rows[i];
      if (r.type == ROW_INFO) return;
      int dir = 0;
      if (r.type == ROW_STEP) {
        if (tx >= 226 && tx <= 290) dir = -1;
        else if (tx >= 394 && tx <= 458) dir = 1;
        else return;
      }
      settingsRowChange(r.id, dir);
    }
    return;
  }

  if (showViewMenu) {
    if (tx >= 165 && tx <= 315 && ty >= 322 && ty <= 362) { showViewMenu = false; return; }
    for (int i = 0; i < 2; i++) {
      int by = 166 + i * 74;
      if (tx >= 90 && tx <= 390 && ty >= by && ty <= by + 56) {
        int prevView = cfg.viewMode;
        cfg.viewMode = i; saveConfig(); showViewMenu = false;
        if (prevView != cfg.viewMode) { resetView(); startMapFetchBackground(); }
        if (cfg.viewMode == 0) lastApiFetchTime = millis() - ((unsigned long)cfg.refreshSec * 1000UL);
        return;
      }
    }
    return;
  }

  if (showRegionMenu) {
    if (tx >= 165 && tx <= 315 && ty >= 372 && ty <= 414) { showRegionMenu = false; return; }
    for (int i = 0; i < 9; i++) {
      int bx = 48 + (i % 3) * 132, by = 112 + (i / 3) * 84;
      if (tx >= bx && tx <= bx + 120 && ty >= by && ty <= by + 70) {
        cfg.presetName = TOUCH_PRESETS[i].name;
        cfg.lat = TOUCH_PRESETS[i].lat; cfg.lon = TOUCH_PRESETS[i].lon;
        cfg.tzPosix = TOUCH_PRESETS[i].tzPosix; cfg.tzLabel = TOUCH_PRESETS[i].tzLabel;
        if (cfg.wxUseRadarLoc) { cfg.wxLat = cfg.lat; cfg.wxLon = cfg.lon; }
        saveConfig();
        configTzTime(cfg.tzPosix.c_str(), "pool.ntp.org", "time.nist.gov");
        showRegionMenu = false;
        resetView();
        startMapFetchBackground();
        lastApiFetchTime = millis() - ((unsigned long)cfg.refreshSec * 1000UL);
        lastWxFetchTime  = millis() - WX_FETCH_INTERVAL + 4000UL;
        return;
      }
    }
    return;
  }

  // LIVE button (top-left box): start or restart a live session
  if (cfg.viewMode == 0 && cfg.dataMode == 0 && tx >= 6 && tx <= 118 && ty >= 6 && ty <= 48) {
    startLiveSession(); return;
  }

  bool hitViewBtn = (cfg.viewMode == 1) ? (tx >= 5 && tx <= 95 && ty >= 5 && ty <= 55)
                                        : (tx >= 140 && tx <= 240 && ty >= 0 && ty <= 48);
  if (hitViewBtn) { showViewMenu = true; return; }

  bool hitSetBtn = (cfg.viewMode == 1) ? (tx >= 385 && tx <= 475 && ty >= 5 && ty <= 55)
                                       : (tx >= 242 && tx <= 340 && ty >= 0 && ty <= 48);
  if (hitSetBtn) {
    settingsTab = cfg.viewMode;
    settingsScroll = 0; confirmDelete = false;
    showSettingsMenu = true;
    return;
  }

  bool hitRegionBtn = (cfg.viewMode == 0 && tx >= 330 && ty >= 415) ||
                      (cfg.viewMode == 1 && ty >= 425);
  if (hitRegionBtn) { showRegionMenu = true; return; }

  // HOME button (only visible when zoomed in)
  if (cfg.viewMode == 0 && isZoomed() && tx >= 6 && tx <= 118 && ty >= 54 && ty <= 90) {
    resetView(); startMapFetchBackground(); return;
  }

  if (cfg.viewMode == 0) {
    // Tap on a plane -> details
    int best = -1; float bestD = 32.0f;
    for (int i = 0; i < planeCount; i++) {
      if (!planes[i].valid) continue;
      int x, y; geoToScreen(planes[i].lat, planes[i].lon, x, y);
      float d = hypot((float)x - tx, (float)y - ty);
      if (d < bestD) { bestD = d; best = i; }
    }
    // Tap on the nearest-plane card -> details of the nearest plane
    if (best < 0 && tx >= 6 && tx <= 324 && ty >= SCREEN_H - 82) best = nearestPlaneIndex();
    if (best >= 0) { openPlaneDetail(best); return; }
  }
}

// ==========================================
// 11. 레이더 & 날씨 화면 렌더링
// ==========================================
void drawMapBackground() {
  if (cfg.viewMode == 1) {
    if (mapLoaded && mapIsWx) mapFront->pushSprite(&radarCanvas, 0, 0);
    else radarCanvas.fillRect(2, 2, SCREEN_W - 4, SCREEN_H - 4, colSeaBg);
    return;
  }
  if (!mapLoaded || mapIsWx) {
    radarCanvas.fillRect(2, 2, SCREEN_W - 4, SCREEN_H - 4, colSeaBg);
  } else {
    // Draw the loaded map at the current zoom/pan (sharp again once the new map has loaded)
    double S = viewS();
    double k = S / mapS;
    double sx = CX + (w0x(mapLon) - w0x(viewLon)) * S;
    double sy = CY + (w0y(mapLat) - w0y(viewLat)) * S;
    if (fabs(k - 1.0) < 0.005 && fabs(sx - CX) < 0.5 && fabs(sy - CY) < 0.5) {
      mapFront->pushSprite(&radarCanvas, 0, 0);
    } else {
      radarCanvas.fillScreen(colSeaBg);
      mapFront->pushRotateZoom(&radarCanvas, (float)sx, (float)sy, 0, (float)k, (float)k);
    }
  }

  radarCanvas.setTextDatum(top_left); radarCanvas.setTextSize(1); radarCanvas.setTextColor(colAirport);
  for (int i = 0; i < AIRPORTS_LEN; i++) {
    int ax, ay;
    geoToScreen(AIRPORT_COORDS[i][0], AIRPORT_COORDS[i][1], ax, ay);
    if (ax > -10 && ax < SCREEN_W + 10 && ay > -10 && ay < SCREEN_H + 10) {
      radarCanvas.drawRect(ax - 4, ay - 4, 9, 9, colAirport);
      radarCanvas.drawString(AIRPORT_CODES[i], ax + 7, ay - 4);
    }
  }
}

void drawWeatherIcon(int cx, int cy, int wmoCode, float s) {
  if (wmoCode == 0) {
    radarCanvas.fillCircle(cx, cy, (int)(11 * s), TFT_YELLOW);
    for (int a = 0; a < 360; a += 45) {
      float r = a * DEG_TO_RAD;
      radarCanvas.drawLine(cx + cos(r)*14*s, cy + sin(r)*14*s, cx + cos(r)*18*s, cy + sin(r)*18*s, TFT_YELLOW);
    }
  } else {
    uint16_t cCol = (wmoCode >= 51) ? radarCanvas.color565(200, 220, 235) : TFT_WHITE;
    radarCanvas.fillCircle(cx - (int)(8*s), cy + (int)(2*s), (int)(8*s), cCol);
    radarCanvas.fillCircle(cx + (int)(8*s), cy + (int)(2*s), (int)(7*s), cCol);
    radarCanvas.fillCircle(cx, cy - (int)(4*s), (int)(10*s), cCol);
    radarCanvas.fillRect(cx - (int)(8*s), cy + (int)(2*s), (int)(16*s), (int)(8*s), cCol);
    if (wmoCode >= 51) {
      uint16_t rainCol = radarCanvas.color565(90, 210, 255);
      radarCanvas.fillCircle(cx - (int)(7*s), cy + (int)(14*s), (int)(2*s), rainCol);
      radarCanvas.fillCircle(cx, cy + (int)(17*s), (int)(2*s), rainCol);
      radarCanvas.fillCircle(cx + (int)(7*s), cy + (int)(14*s), (int)(2*s), rainCol);
    }
  }
}

void drawFullWeatherView() {
  drawMapBackground();
  radarCanvas.fillCircle(CX, CY, 4, TFT_WHITE);

  radarCanvas.setTextDatum(middle_center);
  radarCanvas.setTextSize(2); radarCanvas.setTextColor(TFT_WHITE, colWxPanel);
  struct tm ti; char tStr[10] = "--:--";
  if (getLocalTime(&ti, 0)) sprintf(tStr, "%02d:%02d", ti.tm_hour, ti.tm_min);
  radarCanvas.drawString(" WEATHER   " + String(tStr) + " ", CX, 32);

  radarCanvas.fillRoundRect(92, 54, 96, 26, 13, radarCanvas.color565(18, 72, 42));
  radarCanvas.drawRoundRect(92, 54, 96, 26, 13, greenBright);
  radarCanvas.setTextColor(greenBright); radarCanvas.drawString("Live", 140, 67);

  radarCanvas.fillRoundRect(292, 54, 96, 26, 13, radarCanvas.color565(20, 58, 108));
  radarCanvas.drawRoundRect(292, 54, 96, 26, 13, colRiver);
  radarCanvas.setTextColor(colRiver); radarCanvas.drawString("Latest", 340, 67);

  if (!wxData.valid) {
    radarCanvas.fillRoundRect(90, 200, 300, 60, 12, colWxPanel);
    radarCanvas.drawRoundRect(90, 200, 300, 60, 12, colRiver);
    radarCanvas.setTextColor(TFT_WHITE); radarCanvas.drawString("Loading Weather...", CX, 230);
    return;
  }

  float tVal = (cfg.unitTemp == 1) ? (wxData.tempC * 9.0f / 5.0f + 32.0f) : wxData.tempC;
  float fVal = (cfg.unitTemp == 1) ? (wxData.feelsLikeC * 9.0f / 5.0f + 32.0f) : wxData.feelsLikeC;
  String tUnit = (cfg.unitTemp == 1) ? "F" : "C";
  float pVal = (cfg.unitPrecip == 1) ? (wxData.precipMm / 25.4f) : wxData.precipMm;

  radarCanvas.fillRoundRect(46, 92, 186, 108, 12, colWxPanel);
  radarCanvas.drawRoundRect(46, 92, 186, 108, 12, colWxBorder);
  drawWeatherIcon(82, 126, wxData.wmoCode, 1.15f);

  radarCanvas.setTextDatum(top_left);
  radarCanvas.setTextSize(3); radarCanvas.setTextColor(TFT_WHITE);
  radarCanvas.drawString(String((int)roundf(tVal)) + tUnit, 120, 104);
  radarCanvas.setTextSize(2); radarCanvas.setTextColor(TFT_LIGHTGREY);
  radarCanvas.drawString("~ " + String((int)roundf(fVal)) + tUnit, 120, 140);
  radarCanvas.setTextColor(colRiver);
  radarCanvas.drawString(String(pVal, 1) + (cfg.unitPrecip == 1 ? " in" : " mm"), 66, 172);

  radarCanvas.fillRoundRect(248, 92, 186, 108, 12, colWxPanel);
  radarCanvas.drawRoundRect(248, 92, 186, 108, 12, colWxBorder);

  float wSpd = (cfg.unitSpeed == 1) ? (wxData.windKmh / 1.852f) : wxData.windKmh;
  float gSpd = (cfg.unitSpeed == 1) ? (wxData.gustKmh / 1.852f) : wxData.gustKmh;
  String sUnit = (cfg.unitSpeed == 1) ? "kt" : "k";
  String visStr = (wxData.wmoCode >= 45 && wxData.wmoCode <= 48) ? "1nm" : ((wxData.wmoCode >= 51) ? "5nm" : "10nm");

  radarCanvas.setTextSize(2); radarCanvas.setTextColor(TFT_WHITE);
  radarCanvas.drawString("H:" + String(wxData.humidity) + "% C:" + String(wxData.cloudCover) + "%", 258, 104);
  radarCanvas.setTextColor(greenBright);
  radarCanvas.drawString(String(degToCompass(wxData.windDir)) + " " + String((int)roundf(wSpd)) + sUnit + " G" + String((int)roundf(gSpd)), 258, 138);
  radarCanvas.setTextColor(TFT_YELLOW);
  radarCanvas.drawString(String((int)wxData.pressureHpa) + " " + visStr, 258, 172);

  radarCanvas.fillRoundRect(56, 312, 368, 98, 12, colWxPanel);
  radarCanvas.drawRoundRect(56, 312, 368, 98, 12, colWxBorder);
  radarCanvas.drawFastVLine(178, 322, 78, colWxBorder);
  radarCanvas.drawFastVLine(302, 322, 78, colWxBorder);

  const char* dayLabels[3] = {"Today", "Tmrw", "Day 3"};
  int colCenters[3] = {117, 240, 363};
  for (int i = 0; i < 3; i++) {
    int cx = colCenters[i];
    float dMax = (cfg.unitTemp == 1) ? (wxData.dayMaxC[i] * 9.0f / 5.0f + 32.0f) : wxData.dayMaxC[i];
    float dMin = (cfg.unitTemp == 1) ? (wxData.dayMinC[i] * 9.0f / 5.0f + 32.0f) : wxData.dayMinC[i];
    radarCanvas.setTextDatum(middle_center);
    radarCanvas.setTextSize(2); radarCanvas.setTextColor(TFT_LIGHTGREY); radarCanvas.drawString(dayLabels[i], cx, 328);
    drawWeatherIcon(cx - 32, 358, wxData.dayCode[i], 0.72f);
    radarCanvas.setTextColor(TFT_WHITE); radarCanvas.drawString(String((int)roundf(dMax)) + "/" + String((int)roundf(dMin)), cx + 18, 358);
    radarCanvas.setTextColor(colRiver);  radarCanvas.drawString(String(wxData.dayPop[i]) + "%", cx, 392);
  }

  radarCanvas.setTextDatum(middle_right); radarCanvas.setTextSize(2); radarCanvas.setTextColor(TFT_WHITE);
  radarCanvas.drawString("Light", 162, 428);
  for (int i = 0; i < 140; i++) {
    uint16_t c;
    if (i < 35)       c = radarCanvas.color565(30, 100 + i * 4, 255);
    else if (i < 70)  c = radarCanvas.color565(30, 240, 255 - (i - 35) * 6);
    else if (i < 105) c = radarCanvas.color565(30 + (i - 70) * 6, 240, 30);
    else              c = radarCanvas.color565(255, 240 - (i - 105) * 6, 30);
    radarCanvas.drawFastVLine(170 + i, 424, 9, c);
  }
  radarCanvas.setTextDatum(middle_left); radarCanvas.setTextColor(TFT_WHITE);
  radarCanvas.drawString("Heavy", 318, 428);

  radarCanvas.setTextDatum(middle_center); radarCanvas.setTextSize(2); radarCanvas.setTextColor(greenBright, colWxPanel);
  radarCanvas.drawString(" " + cfg.presetName + " ", CX, 456);
}

void drawAirplaneIcon(int cx, int cy, float headingDeg, float scale, uint16_t color) {
  float rad = headingDeg * DEG_TO_RAD, sinA = sin(rad), cosA = cos(rad);
  auto drawJet = [&](float s, int ox, int oy, uint16_t c) {
    auto rx = [&](float lx, float ly) -> int { return cx + ox + (int)roundf((lx * cosA - ly * sinA) * s); };
    auto ry = [&](float lx, float ly) -> int { return cy + oy + (int)roundf((lx * sinA + ly * cosA) * s); };
    int noseX=rx(0,-11.5f), noseY=ry(0,-11.5f), fLFx=rx(-1.8f,-5.5f), fLFy=ry(-1.8f,-5.5f), fRFx=rx(1.8f,-5.5f), fRFy=ry(1.8f,-5.5f);
    int fLBx=rx(-1.4f,7.5f), fLBy=ry(-1.4f,7.5f), fRBx=rx(1.4f,7.5f), fRBy=ry(1.4f,7.5f), tailX=rx(0,10.0f), tailY=ry(0,10.0f);
    radarCanvas.fillTriangle(noseX,noseY,fLFx,fLFy,fRFx,fRFy,c);
    radarCanvas.fillTriangle(fLFx,fLFy,fRFx,fRFy,fLBx,fLBy,c);
    radarCanvas.fillTriangle(fRFx,fRFy,fLBx,fLBy,fRBx,fRBy,c);
    radarCanvas.fillTriangle(fLBx,fLBy,fRBx,fRBy,tailX,tailY,c);
    radarCanvas.fillTriangle(rx(1.4f,-3.5f),ry(1.4f,-3.5f),rx(1.4f,1.5f),ry(1.4f,1.5f),rx(11.0f,2.8f),ry(11.0f,2.8f),c);
    radarCanvas.fillTriangle(rx(1.4f,1.5f),ry(1.4f,1.5f),rx(11.0f,2.8f),ry(11.0f,2.8f),rx(10.5f,4.5f),ry(10.5f,4.5f),c);
    radarCanvas.fillTriangle(rx(-1.4f,-3.5f),ry(-1.4f,-3.5f),rx(-1.4f,1.5f),ry(-1.4f,1.5f),rx(-11.0f,2.8f),ry(-11.0f,2.8f),c);
    radarCanvas.fillTriangle(rx(-1.4f,1.5f),ry(-1.4f,1.5f),rx(-11.0f,2.8f),ry(-11.0f,2.8f),rx(-10.5f,4.5f),ry(-10.5f,4.5f),c);
    radarCanvas.fillTriangle(rx(1.0f,6.2f),ry(1.0f,6.2f),rx(0.8f,8.8f),ry(0.8f,8.8f),rx(5.0f,9.5f),ry(5.0f,9.5f),c);
    radarCanvas.fillTriangle(rx(-1.0f,6.2f),ry(-1.0f,6.2f),rx(-0.8f,8.8f),ry(-0.8f,8.8f),rx(-5.0f,9.5f),ry(-5.0f,9.5f),c);
  };
  drawJet(scale * 1.12f, 0, 1, TFT_BLACK);
  drawJet(scale, 0, 0, color);
}

// Airline names from the first 3 letters of the callsign
const char* airlineName(const char* callsign) {
  static const char* T[][2] = {
    {"SWR","Swiss"},{"EDW","Edelweiss"},{"OAW","Helvetic"},{"DLH","Lufthansa"},{"AUA","Austrian"},
    {"BEL","Brussels"},{"EWG","Eurowings"},{"CLH","Lufthansa City"},{"DLA","Air Dolomiti"},{"BAW","British Airways"},
    {"AFR","Air France"},{"KLM","KLM"},{"EZY","easyJet"},{"EZS","easyJet"},{"EJU","easyJet"},
    {"RYR","Ryanair"},{"WZZ","Wizz Air"},{"VLG","Vueling"},{"IBE","Iberia"},{"TAP","TAP Portugal"},
    {"SAS","SAS"},{"FIN","Finnair"},{"LOT","LOT Polish"},{"AEE","Aegean"},{"THY","Turkish"},
    {"PGT","Pegasus"},{"ITY","ITA Airways"},{"CTN","Croatia"},{"UAE","Emirates"},{"QTR","Qatar"},
    {"ETD","Etihad"},{"SIA","Singapore"},{"CPA","Cathay"},{"UAL","United"},{"AAL","American"},
    {"DAL","Delta"},{"ACA","Air Canada"},{"ELY","El Al"},{"TVS","Smartwings"},{"NAX","Norwegian"},
    {"ICE","Icelandair"},{"EIN","Aer Lingus"},{"FDX","FedEx"},{"UPS","UPS"},{"BCS","DHL"},
    {"DHK","DHL"},{"GEC","Lufthansa Cargo"},{"CLX","Cargolux"},{"REGA","Rega"},{"SUI","Swiss Air Force"},
    {"HB","Swiss private"},{"CHX","Chair Airlines"},{"GES","Gestair"},{"MSR","EgyptAir"},{"SVA","Saudia"},
    {"AIC","Air India"},{"CCA","Air China"},{"KAL","Korean Air"},{"JAL","Japan Airlines"},{"ANA","ANA"},
    {"RAM","Royal Air Maroc"},{"TUN","Tunisair"},{"DAH","Air Algerie"},{"TRA","Transavia"},{"TFL","TUI"},
    {"TUI","TUI"},{"CFG","Condor"},{"SXS","SunExpress"},{"ENT","Enter Air"},{"BTI","airBaltic"}
  };
  if (!callsign || strlen(callsign) < 3) return "";
  for (auto &e : T) if (strncmp(callsign, e[0], strlen(e[0])) == 0) return e[1];
  return "";
}

// Friendly names for common aircraft type codes (used when the API gives no description)
const char* typeName(const char* t) {
  static const char* T[][2] = {
    {"A20N","Airbus A320neo"},{"A21N","Airbus A321neo"},{"A19N","Airbus A319neo"},{"A318","Airbus A318"},
    {"A319","Airbus A319"},{"A320","Airbus A320"},{"A321","Airbus A321"},{"A332","Airbus A330-200"},
    {"A333","Airbus A330-300"},{"A339","Airbus A330neo"},{"A343","Airbus A340-300"},{"A346","Airbus A340-600"},
    {"A359","Airbus A350-900"},{"A35K","Airbus A350-1000"},{"A388","Airbus A380"},{"BCS1","Airbus A220-100"},
    {"BCS3","Airbus A220-300"},{"B737","Boeing 737-700"},{"B738","Boeing 737-800"},{"B739","Boeing 737-900"},
    {"B38M","Boeing 737 MAX 8"},{"B39M","Boeing 737 MAX 9"},{"B744","Boeing 747-400"},{"B748","Boeing 747-8"},
    {"B752","Boeing 757"},{"B763","Boeing 767"},{"B772","Boeing 777-200"},{"B77W","Boeing 777-300ER"},
    {"B77L","Boeing 777 Freighter"},{"B788","Boeing 787-8"},{"B789","Boeing 787-9"},{"B78X","Boeing 787-10"},
    {"E190","Embraer 190"},{"E195","Embraer 195"},{"E290","Embraer E190-E2"},{"E295","Embraer E195-E2"},
    {"E75L","Embraer 175"},{"CRJ9","Bombardier CRJ900"},{"CRJX","Bombardier CRJ1000"},{"DH8D","Dash 8 Q400"},
    {"AT76","ATR 72"},{"AT75","ATR 72"},{"AT45","ATR 42"},{"PC12","Pilatus PC-12"},
    {"PC24","Pilatus PC-24"},{"C172","Cessna 172"},{"EC35","Airbus H135 helicopter"},{"EC45","Airbus H145 helicopter"},
    {"H145","Airbus H145 helicopter"},{"A400","Airbus A400M"},{"C130","Hercules"},{"F18","F/A-18 fighter"},
    {"FA7X","Falcon 7X"},{"GLF6","Gulfstream G650"},{"GLEX","Global Express"},{"CL60","Challenger 600"}
  };
  if (!t || !t[0]) return "";
  for (auto &e : T) if (strcmp(t, e[0]) == 0) return e[1];
  return "";
}

int nearestPlaneIndex() {
  int best = -1;
  for (int i = 0; i < planeCount; i++) {
    if (!planes[i].valid) continue;
    if (best < 0 || planes[i].distanceKm < planes[best].distanceKm) best = i;
  }
  return best;
}

String titleCase(const char* in) {
  String s = String(in); s.toLowerCase();
  bool up = true;
  for (unsigned int i = 0; i < s.length(); i++) {
    char c = s[i];
    if (up && c >= 'a' && c <= 'z') s.setCharAt(i, c - 32);
    up = (c == ' ' || c == '-');
  }
  return s;
}

// Big info card for the closest plane (bottom-left)
bool drawNearestPlaneCard() {
  int n = nearestPlaneIndex();
  if (n < 0) return false;
  AircraftPoint &p = planes[n];

  const int x = 6, y = SCREEN_H - 82, w = 318, h = 76;
  radarCanvas.fillRoundRect(x, y, w, h, 8, colCardBg);
  radarCanvas.drawRoundRect(x, y, w, h, 8, TFT_WHITE);
  radarCanvas.setTextDatum(top_left);

  // Line 1: callsign + airline
  String fl = String(p.flight); fl.trim();
  if (fl.length() == 0) fl = (strlen(p.reg) > 0) ? String(p.reg) : "UNKNOWN";
  String air = airlineName(fl.c_str());
  radarCanvas.setTextSize(2); radarCanvas.setTextColor(TFT_WHITE);
  String l1 = fl + (air.length() ? "  " + air : "");
  if (l1.length() > 25) l1 = l1.substring(0, 25);
  radarCanvas.drawString(l1, x + 8, y + 6);

  // Line 2: aircraft type
  String t = (strlen(p.desc) > 0) ? titleCase(p.desc) : String(typeName(p.typeCode));
  if (t.length() == 0) t = String(p.typeCode);
  if (strlen(p.reg) > 0 && t.length() + strlen(p.reg) + 2 <= 25) t += "  " + String(p.reg);
  if (t.length() > 25) t = t.substring(0, 25);
  radarCanvas.setTextColor(TFT_YELLOW);
  radarCanvas.drawString(t, x + 8, y + 29);

  // Line 3: altitude, climbing/descending, distance + direction from home, speed
  String l3 = "";
  if (p.altitudeFt >= 0) l3 += (cfg.unitAlt == 1) ? String(p.altitudeFt) + "ft" : String((int)(p.altitudeFt * 0.3048f)) + "m";
  else l3 += "ground";
  if (p.vertRate > 300) l3 += " UP";
  else if (p.vertRate < -300) l3 += " DN";
  l3 += "  " + ((cfg.unitDist == 1) ? String(p.distanceKm / 1.852f, 1) + "nm" : String(p.distanceKm, 1) + "km");
  l3 += " " + String(degToCompass((int)p.bearingDeg));
  if (p.speedKt > 0) l3 += "  " + ((cfg.unitSpeed == 1) ? String((int)p.speedKt) + "kt" : String((int)(p.speedKt * 1.852f)) + "km/h");
  radarCanvas.setTextColor(colRiver);
  radarCanvas.drawString(l3, x + 8, y + 52);
  return true;
}

void drawWeatherOverlayCard() {
  if (!cfg.wxShowCards || !wxData.valid) return;
  float tVal = (cfg.unitTemp == 1) ? (wxData.tempC * 9.0f / 5.0f + 32.0f) : wxData.tempC;
  String tUnit = (cfg.unitTemp == 1) ? "F" : "C";

  radarCanvas.fillRect(6, SCREEN_H - 64, 152, 58, colCardBg);
  radarCanvas.drawRect(6, SCREEN_H - 64, 152, 58, colRiver);
  radarCanvas.setTextDatum(top_left);
  radarCanvas.setTextSize(2); radarCanvas.setTextColor(TFT_WHITE);
  radarCanvas.drawString(String(tVal, 1) + tUnit, 12, SCREEN_H - 59);

  String row2 = "";
  if (cfg.wxHumidity) row2 += "H:" + String(wxData.humidity) + "% ";
  if (cfg.wxWind) {
    float wSpd = (cfg.unitSpeed == 1) ? (wxData.windKmh / 1.852f) : wxData.windKmh;
    row2 += String(degToCompass(wxData.windDir)) + " " + String(wSpd, 0) + (cfg.unitSpeed == 1 ? "kt" : "k/h");
  }
  radarCanvas.setTextSize(1); radarCanvas.setTextColor(colRiver);
  radarCanvas.drawString(row2, 12, SCREEN_H - 34);

  String row3 = "";
  if (cfg.wxPrecip) {
    float pVal = (cfg.unitPrecip == 1) ? (wxData.precipMm / 25.4f) : wxData.precipMm;
    row3 += "P:" + String(pVal, 1) + (cfg.unitPrecip == 1 ? "in " : "mm ");
  }
  if (cfg.wxPressure) row3 += String((int)wxData.pressureHpa) + "hPa";
  radarCanvas.setTextColor(greenBright); radarCanvas.drawString(row3, 12, SCREEN_H - 20);
}

void drawDetailView() {
  radarCanvas.fillScreen(TFT_BLACK);
  radarCanvas.drawRoundRect(2, 2, SCREEN_W - 4, SCREEN_H - 4, 10, greenBright);

  // Live data for this plane if it is still in range
  AircraftPoint p = selPlane;
  for (int i = 0; i < planeCount; i++) if (strcmp(planes[i].hex, selPlane.hex) == 0) { p = planes[i]; break; }

  // Photo
  const int px = 8, py = 8;
  if (detailPhotoReady) {
    photoSprite.pushSprite(&radarCanvas, px, py);
  } else {
    radarCanvas.fillRect(px, py, 464, 230, colCardBg);
    drawAirplaneIcon(CX, py + 100, 45, 4.0f, colRiver);
    radarCanvas.setTextDatum(middle_center); radarCanvas.setTextSize(2); radarCanvas.setTextColor(TFT_LIGHTGREY);
    radarCanvas.drawString(detailPhotoFailed ? "No photo available" : "Loading photo...", CX, py + 205);
  }

  // Callsign + airline
  String fl = String(p.flight); fl.trim();
  if (fl.length() == 0) fl = strlen(p.reg) ? String(p.reg) : "UNKNOWN";
  String air = planeDetail.airline.length() ? planeDetail.airline : String(airlineName(fl.c_str()));
  radarCanvas.setTextDatum(top_left);
  radarCanvas.setTextSize(3); radarCanvas.setTextColor(TFT_WHITE);
  radarCanvas.drawString(fl, 14, 246);
  radarCanvas.setTextSize(2); radarCanvas.setTextColor(greenBright);
  int airX = 14 + 18 * fl.length() + 12;
  if (air.length() && airX < 440) radarCanvas.drawString(fitText(air, (470 - airX) / 12), airX, 250);

  // Aircraft type + registration
  String t = planeDetail.acType.length() ? planeDetail.acType
           : (strlen(p.desc) ? titleCase(p.desc) : String(typeName(p.typeCode)));
  if (t.length() == 0) t = String(p.typeCode);
  String reg = planeDetail.reg.length() ? planeDetail.reg : String(p.reg);
  radarCanvas.setTextColor(TFT_YELLOW);
  radarCanvas.drawString(fitText(t + (reg.length() ? "  " + reg : ""), 38), 14, 278);

  // Route
  if (!planeDetail.valid) {
    radarCanvas.setTextColor(TFT_LIGHTGREY);
    radarCanvas.drawString("Looking up route...", 14, 314);
  } else if (!planeDetail.routeKnown) {
    radarCanvas.setTextColor(TFT_LIGHTGREY);
    radarCanvas.drawString("Route unknown", 14, 314);
    if (planeDetail.owner.length()) radarCanvas.drawString(fitText("Owner: " + planeDetail.owner, 38), 14, 340);
  } else {
    radarCanvas.setTextColor(green);       radarCanvas.drawString("FROM", 14, 304);
    radarCanvas.setTextColor(TFT_WHITE);   radarCanvas.drawString(fitText(planeDetail.fromName, 33), 72, 304);
    radarCanvas.setTextColor(TFT_LIGHTGREY); radarCanvas.drawString(fitText(planeDetail.fromPlace, 33), 72, 322);
    radarCanvas.setTextColor(colAirport);  radarCanvas.drawString("TO", 14, 350);
    radarCanvas.setTextColor(TFT_WHITE);   radarCanvas.drawString(fitText(planeDetail.toName, 33), 72, 350);
    radarCanvas.setTextColor(TFT_LIGHTGREY); radarCanvas.drawString(fitText(planeDetail.toPlace, 33), 72, 368);
  }

  // Live altitude / distance / speed
  String l = "";
  if (p.altitudeFt >= 0) l += (cfg.unitAlt == 1) ? String(p.altitudeFt) + "ft" : String((int)(p.altitudeFt * 0.3048f)) + "m";
  else l += "on ground";
  if (p.vertRate > 300) l += " UP"; else if (p.vertRate < -300) l += " DN";
  l += "  " + ((cfg.unitDist == 1) ? String(p.distanceKm / 1.852f, 1) + "nm" : String(p.distanceKm, 1) + "km");
  l += " " + String(degToCompass((int)p.bearingDeg));
  if (p.speedKt > 0) l += "  " + ((cfg.unitSpeed == 1) ? String((int)p.speedKt) + "kt" : String((int)(p.speedKt * 1.852f)) + "km/h");
  radarCanvas.setTextColor(colRiver);
  radarCanvas.drawString(fitText(l, 38), 14, 400);

  radarCanvas.setTextDatum(middle_center); radarCanvas.setTextColor(TFT_DARKGREY);
  radarCanvas.drawString("Tap anywhere to go back", CX, 452);
}

// Workaround: some ESP32 compiler versions crash optimizing this function
#pragma GCC push_options
#pragma GCC optimize ("O1")
void drawRadarFrameToCanvas() {
  if (showDetail) { drawDetailView(); return; }
  if (cfg.viewMode == 1) {
    drawFullWeatherView();
    drawTopActionButtons();
    drawRegionMenuOverlay();
    drawViewMenuOverlay();
    drawSettingsMenuOverlay();
    return;
  }

  if (!cfg.showMapBg) radarCanvas.fillRect(2, 2, SCREEN_W - 4, SCREEN_H - 4, TFT_BLACK);
  else drawMapBackground();

  // Home position and ring size at the current zoom
  int hx, hy; geoToScreen(cfg.lat, cfg.lon, hx, hy);
  int outerPx = (int)roundf(cfg.radiusKm * (float)R / viewRadiusKm);
  bool zoomedNow = isZoomed();

  if (cfg.showScanLine) {
    for (float i = TRAIL_WIDTH; i >= 0; i -= 3.0) {
      float a = sweepAngle - i; if (a < 0) a += 360;
      uint8_t g = 40 + ((TRAIL_WIDTH - i) / TRAIL_WIDTH) * 180;
      float rad = (a - 90) * DEG_TO_RAD;
      radarCanvas.drawLine(hx, hy, hx + cos(rad) * outerPx, hy + sin(rad) * outerPx, radarCanvas.color565(0, g, 40));
    }
    float rad = (sweepAngle - 90) * DEG_TO_RAD;
    radarCanvas.drawLine(hx, hy, hx + cos(rad) * outerPx, hy + sin(rad) * outerPx, greenBright);
  }

  int step = outerPx / 4;
  for (int i = 1; i <= 3; i++) radarCanvas.drawCircle(hx, hy, step * i, greenDim);
  radarCanvas.drawCircle(hx, hy, outerPx, greenBright);
  radarCanvas.drawFastHLine(hx - outerPx, hy, outerPx * 2, greenDim);
  radarCanvas.drawFastVLine(hx, hy - outerPx, outerPx * 2, greenDim);
  radarCanvas.fillCircle(hx, hy, 3, TFT_WHITE);   // home

  float dispRangeKm = cfg.radiusKm;
  radarCanvas.setTextDatum(middle_center); radarCanvas.setTextSize(1); radarCanvas.setTextColor(greenBright);
  auto fmtDist = [&](float km) -> String {
    float v = (cfg.unitDist == 1) ? km / 1.852f : km;
    String u = (cfg.unitDist == 1) ? "nm" : "km";
    if (v < 10.0f && fabs(v - roundf(v)) > 0.05f) return String(v, 1) + u;
    return String((int)roundf(v)) + u;
  };
  for (int i = 1; i <= 3; i++) radarCanvas.drawString(fmtDist((dispRangeKm / 4.0f) * i), hx + 22, hy - step * i - 7);
  if (!zoomedNow) for (int a = 0; a < 360; a += 5) canvasCorrectedRadialLine(a, R - (a % 10 == 0 ? 10 : 5), R, greenBright);

  // Draw far planes first and the nearest plane last, so the highlighted plane's
  // icon and label are always on top when planes overlap.
  int nearestIdx = nearestPlaneIndex();
  for (int k = planeCount - 1; k >= -1; k--) {
    int i = (k >= 0) ? k : nearestIdx;
    if (i < 0) continue;
    if (k >= 0 && i == nearestIdx) continue;
    if (!planes[i].valid) continue;
    float ageAngle = cfg.showScanLine ? angleDiffBehindSweep(sweepAngle, planes[i].bearingDeg) : 0;
    if (cfg.showScanLine && ageAngle > 320) continue;
    float fade = (cfg.showScanLine && ageAngle > 240) ? max(0.40f, 1.0f - ((ageAngle - 240.0f) / 80.0f)) : 1.0f;

    int x, y;
    geoToScreen(planes[i].lat, planes[i].lon, x, y);
    if (x < -20 || x > SCREEN_W + 20 || y < -20 || y > SCREEN_H + 20) continue;

    uint8_t r = 0, g = 255 * fade, b = 50 * fade;
    if (planes[i].altitudeFt >= 30000)      { r = 0; g = 230 * fade; b = 255 * fade; }
    else if (planes[i].altitudeFt >= 10000) { r = 50 * fade; g = 255 * fade; b = 50 * fade; }
    else if (planes[i].altitudeFt >= 0)     { r = 255 * fade; g = 235 * fade; b = 0; }
    else                                    { r = 255 * fade; g = 60 * fade; b = 60 * fade; }

    uint16_t col = radarCanvas.color565(r, g, b);
    float heading = (planes[i].trackDeg >= 0) ? planes[i].trackDeg : 0.0f;

    if (cfg.showVectors && planes[i].trackDeg >= 0) {
      float tr = (heading - 90) * DEG_TO_RAD;
      radarCanvas.drawLine(x, y, x + cos(tr) * 20, y + sin(tr) * 20, col);
    }
    drawAirplaneIcon(x, y, heading, 1.0f, col);
    if (i == nearestIdx) { radarCanvas.drawCircle(x, y, 17, TFT_WHITE); radarCanvas.drawCircle(x, y, 18, TFT_WHITE); }

    if (!cfg.showScanLine || ageAngle < 150) {
      radarCanvas.setTextDatum(top_left); radarCanvas.setTextSize(1);
      int ly = y - 10;
      String l1 = "";
      if (cfg.showCallsign) { String fl = String(planes[i].flight); fl.trim(); l1 += (fl.length() > 0 ? fl : "UNK"); }
      if (cfg.showAcType && strlen(planes[i].typeCode) > 0) { if (l1.length() > 0) l1 += " "; l1 += "[" + String(planes[i].typeCode) + "]"; }
      if (l1.length() > 0) { radarCanvas.setTextColor(TFT_WHITE, TFT_BLACK); radarCanvas.drawString(l1, x + 13, ly); ly += 10; }

      String l2 = "";
      if (cfg.showAltitude && planes[i].altitudeFt >= 0) l2 += (cfg.unitAlt == 1) ? String(planes[i].altitudeFt) + "ft" : String((int)(planes[i].altitudeFt * 0.3048f)) + "m";
      if (cfg.showSpeed && planes[i].speedKt > 0) { if (l2.length() > 0) l2 += " "; l2 += (cfg.unitSpeed == 1) ? String((int)planes[i].speedKt) + "kt" : String((int)(planes[i].speedKt * 1.852f)) + "k/h"; }
      if (l2.length() > 0) { radarCanvas.setTextColor(TFT_YELLOW, TFT_BLACK); radarCanvas.drawString(l2, x + 13, ly); ly += 10; }

      String l3 = "";
      if (cfg.showHeading) l3 += "H:" + String((int)heading) + " ";
      if (cfg.showDistance) l3 += (cfg.unitDist == 1) ? String(planes[i].distanceKm / 1.852f, 1) + "nm" : String(planes[i].distanceKm, 0) + "km";
      if (l3.length() > 0) { radarCanvas.setTextColor(colRiver, TFT_BLACK); radarCanvas.drawString(l3, x + 13, ly); }
    }
  }

  // Outer ring = your radius limit. Drawn after the planes so plane labels can't cover it.
  {
    String rl = fmtDist(dispRangeKm);
    radarCanvas.setTextSize(2);
    int tw = radarCanvas.textWidth(rl), th = radarCanvas.fontHeight();
    int rx = hx + outerPx - 14, ry = hy - 12;      // right edge of the label, vertical centre
    radarCanvas.fillRect(rx - tw - 3, ry - th / 2 - 2, tw + 6, th + 4, TFT_BLACK);
    radarCanvas.drawRect(rx - tw - 3, ry - th / 2 - 2, tw + 6, th + 4, greenDim);
    radarCanvas.setTextDatum(middle_right); radarCanvas.setTextColor(greenBright, TFT_BLACK);
    radarCanvas.drawString(rl, rx, ry);
    radarCanvas.setTextSize(1);
  }

  // Top-left box: data status, and the LIVE button in "live on demand" mode
  bool liveNow = isLive();
  radarCanvas.fillRect(6, 6, 112, 42, TFT_BLACK);
  radarCanvas.drawRect(6, 6, 112, 42, liveNow ? greenBright : TFT_YELLOW);
  radarCanvas.setTextDatum(top_left); radarCanvas.setTextSize(2);
  if (!liveNow) {
    radarCanvas.setTextColor(TFT_YELLOW); radarCanvas.drawString("TAP FOR", 10, 8);
    radarCanvas.drawString("LIVE", 10, 28);
  } else if (apiOk) {
    String l1 = (cfg.dataMode == 2) ? "LOCAL" : "ADS-B";
    if (cfg.dataMode == 0) {
      long rem = (long)(liveUntil - millis()) / 1000;
      l1 = "LIVE " + (rem >= 60 ? String(rem / 60) + "m" : String(max(rem, 0L)) + "s");
    }
    radarCanvas.setTextColor(green); radarCanvas.drawString(l1, 10, 8);
    radarCanvas.setTextColor(greenBright); radarCanvas.drawString("AC:" + String(planeCount), 10, 28);
  } else {
    radarCanvas.setTextColor(radarCanvas.color565(255, 80, 80)); radarCanvas.drawString(apiStatusMsg, 10, 16);
  }
  // Replay label under the VIEW / SET buttons, so nobody mistakes recorded planes for live ones
  if (!liveNow && replayStatus.length() > 0) {
    radarCanvas.setTextSize(1);
    int tw = radarCanvas.textWidth(replayStatus);
    radarCanvas.fillRoundRect(CX - tw / 2 - 6, 40, tw + 12, 16, 4, TFT_BLACK);
    radarCanvas.drawRoundRect(CX - tw / 2 - 6, 40, tw + 12, 16, 4, TFT_YELLOW);
    radarCanvas.setTextDatum(middle_center); radarCanvas.setTextColor(TFT_YELLOW);
    radarCanvas.drawString(replayStatus, CX, 48);
  }

  radarCanvas.fillRect(SCREEN_W - 110, 6, 104, 34, TFT_BLACK);
  radarCanvas.drawRect(SCREEN_W - 110, 6, 104, 34, greenBright);
  radarCanvas.setTextDatum(top_right);
  struct tm ti; radarCanvas.setTextSize(2); radarCanvas.setTextColor(TFT_YELLOW);
  if (getLocalTime(&ti, 0)) { char tStr[12]; sprintf(tStr, "%02d:%02d:%02d", ti.tm_hour, ti.tm_min, ti.tm_sec); radarCanvas.drawString(tStr, SCREEN_W - 10, 8); }
  else radarCanvas.drawString("--:--:--", SCREEN_W - 10, 8);
  radarCanvas.setTextSize(1); radarCanvas.setTextColor(green); radarCanvas.drawString(cfg.tzLabel, SCREEN_W - 10, 28);

  if (!drawNearestPlaneCard()) drawWeatherOverlayCard();

  // 우측 하단: 공항명 + 로컬 접속 주소 + IP 주소
  radarCanvas.fillRect(SCREEN_W - 130, SCREEN_H - 52, 124, 46, TFT_BLACK);
  radarCanvas.drawRect(SCREEN_W - 130, SCREEN_H - 52, 124, 46, greenBright);
  radarCanvas.setTextDatum(bottom_right);
  radarCanvas.setTextSize(2); radarCanvas.setTextColor(greenBright); radarCanvas.drawString(cfg.presetName, SCREEN_W - 10, SCREEN_H - 32);
  radarCanvas.setTextSize(1); radarCanvas.setTextColor(TFT_YELLOW);  radarCanvas.drawString(cfg.hostname + ".local", SCREEN_W - 10, SCREEN_H - 18);
  radarCanvas.setTextColor(colRiver);                                radarCanvas.drawString(WiFi.localIP().toString(), SCREEN_W - 10, SCREEN_H - 7);

  if (zoomedNow) {
    radarCanvas.fillRoundRect(6, 54, 112, 36, 8, colWxPanel);
    radarCanvas.drawRoundRect(6, 54, 112, 36, 8, TFT_YELLOW);
    radarCanvas.setTextDatum(middle_center); radarCanvas.setTextSize(2); radarCanvas.setTextColor(TFT_YELLOW);
    float zf = cfg.radiusKm / viewRadiusKm;
    radarCanvas.drawString("HOME " + (zf < 10 ? String(zf, 1) : String((int)zf)) + "x", 62, 72);
  }

  radarCanvas.drawRect(1, 1, SCREEN_W - 2, SCREEN_H - 2, greenBright);
  drawTopActionButtons();
  drawRegionMenuOverlay();
  drawViewMenuOverlay();
  drawSettingsMenuOverlay();
}
#pragma GCC pop_options

// ---------- SETUP ----------
void setup() {
  Serial.begin(115200);
  recFsOk = FFat.begin(true);       // FAT data partition for recordings (formats itself the first time)
  Serial.printf("[REC] storage %s\n", recFsOk ? "ready" : "NOT available (check Partition Scheme)");
  delay(400);
  Serial.printf("\n=== RADAR 360 Boot (v%s) ===\n", FW_VERSION);

  loadConfig();
  migrateToHomeLocation();
  st7701_init_panel();

  lcd.init();
  lcd.setBrightness(60); // 부팅 및 Wi-Fi 연결 중 백라이트 전력 최소화

  greenBright = lcd.color565(0, 255, 60);
  green       = lcd.color565(0, 200, 50);
  greenDim    = lcd.color565(20, 120, 55);
  greenDark   = lcd.color565(15, 60, 40);
  colSeaBg    = lcd.color565(8, 20, 34);
  colRiver    = lcd.color565(60, 190, 255);
  colAirport  = lcd.color565(255, 210, 0);
  colCardBg   = lcd.color565(10, 22, 26);
  colWxPanel  = lcd.color565(16, 26, 36);
  colWxBorder = lcd.color565(58, 92, 116);

  radarCanvas.setPsram(true); radarCanvas.setColorDepth(16); radarCanvas.setSwapBytes(false);
  if (!radarCanvas.createSprite(480, 480)) Serial.println("[ERR] radarCanvas PSRAM alloc failed!");

  mapBgSprite.setPsram(true); mapBgSprite.setColorDepth(16); mapBgSprite.setSwapBytes(false);
  if (!mapBgSprite.createSprite(480, 480)) Serial.println("[ERR] mapBgSprite PSRAM alloc failed!");
  mapBgSprite.fillScreen(colSeaBg);
  mapBgSprite2.setPsram(true); mapBgSprite2.setColorDepth(16); mapBgSprite2.setSwapBytes(false);
  if (!mapBgSprite2.createSprite(480, 480)) Serial.println("[ERR] mapBgSprite2 PSRAM alloc failed!");
  mapBgSprite2.fillScreen(colSeaBg);

  photoSprite.setPsram(true); photoSprite.setColorDepth(16); photoSprite.setSwapBytes(false);
  if (!photoSprite.createSprite(464, 230)) Serial.println("[ERR] photoSprite PSRAM alloc failed!");

  if (cfg.ssid.length() == 0) runApSetupPortal();

  lcd.fillScreen(TFT_BLACK);
  lcd.setTextColor(TFT_WHITE, TFT_BLACK); lcd.setTextSize(2); lcd.setTextDatum(middle_center);
  lcd.drawString("Connecting WiFi...", 240, 220);
  lcd.setTextColor(greenBright, TFT_BLACK); lcd.drawString(cfg.ssid, 240, 255);

  WiFi.mode(WIFI_STA);
  WiFi.setTxPower(WIFI_POWER_8_5dBm); // 전압 강하 방지
  WiFi.setSleep(false);
  WiFi.begin(cfg.ssid.c_str(), cfg.pass.c_str());

  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) delay(300);

  if (WiFi.status() != WL_CONNECTED) runApSetupPortal();

  Serial.print("WiFi Connected! IP: ");
  Serial.println(WiFi.localIP());

  lcd.setBrightness(map(cfg.brightness, 10, 100, 25, 255));

  MDNS.begin(cfg.hostname.c_str());
  setupWebServer();
  configTzTime(cfg.tzPosix.c_str(), "pool.ntp.org", "time.nist.gov");

  resetView();
  startMapFetchBackground();
  lastApiFetchTime = millis() - ((unsigned long)cfg.refreshSec * 1000UL);
  lastWxFetchTime  = millis() - WX_FETCH_INTERVAL + 5000UL;
  if (cfg.dataMode == 0) startLiveSession();     // start with one live session after power-on

  drawRadarFrameToCanvas();
  radarCanvas.pushSprite(0, 0);
}

// ---------- Auto-show details when a new plane becomes the nearest ----------
String lastNearestHex = "";
struct RecentAuto { char hex[10]; unsigned long at; };
RecentAuto recentAuto[8] = {};
int recentAutoPos = 0;

void checkAutoShowNearest() {
  unsigned long now = millis();

  // Close an automatically opened details page when its time is up
  if (showDetail && autoDetail && (long)(now - autoDetailUntil) >= 0) { showDetail = false; autoDetail = false; }

  int n = nearestPlaneIndex();
  if (n < 0) return;
  String hex = trimmed(planes[n].hex);
  if (hex.length() == 0 || hex == lastNearestHex) return;
  bool first = (lastNearestHex.length() == 0);    // don't pop up right after boot
  lastNearestHex = hex;
  if (first || cfg.autoInfoSec <= 0) return;
  if (!isLive()) return;                           // not for replayed planes

  // Only on the plain radar screen, and never while someone is using the screen
  if (cfg.viewMode != 0 || showSettingsMenu || showViewMenu || showRegionMenu) return;
  if (showDetail && !autoDetail) return;           // a details page someone tapped stays put
  if (isZoomed() || gState != 0 || now - lastInteraction < 15000UL) return;

  // Two planes swapping places shouldn't keep popping up: each plane at most once per 10 minutes
  for (auto &r : recentAuto) if (r.hex[0] && hex == r.hex && now - r.at < 600000UL) return;
  strlcpy(recentAuto[recentAutoPos].hex, hex.c_str(), sizeof(recentAuto[0].hex));
  recentAuto[recentAutoPos].at = now;
  recentAutoPos = (recentAutoPos + 1) % 8;

  openPlaneDetail(n);
  autoDetail = true;
  autoDetailUntil = now + (unsigned long)cfg.autoInfoSec * 1000UL;
}

// ---------- LOOP ----------
void loop() {
  server.handleClient();

  if (otaTriggerFlag) {
    otaTriggerFlag = false;
    performGitHubOTA();
  }

  handleTouchInput();
  if (isZoomed() && gState == 0 && millis() - lastInteraction > 90000UL) { resetView(); startMapFetchBackground(); }

  unsigned long interval = (showSettingsMenu || (cfg.viewMode == 0 && !showDetail)) ? SWEEP_SPEED : 150;
  if (millis() - lastSweepUpdate > interval) {
    lastSweepUpdate = millis();

    applyPendingWeatherData();
    applyPendingAircraftData();
    checkAutoShowNearest();
    applyPendingDetail();
    applyPendingPrefetch();
    startDetailFetchIfRequested();
    drawRadarFrameToCanvas();
    radarCanvas.pushSprite(0, 0);

    if (cfg.viewMode == 0 && !showSettingsMenu) {
      sweepAngle += 2;
      if (sweepAngle >= 360) sweepAngle -= 360;
    }

    if (!isAnyHttpsBusy() && mapFetchPending) {
      startMapFetchBackground();
    }
    if (!isAnyHttpsBusy()) {
      if (cfg.viewMode == 0 && isLive() && millis() - lastApiFetchTime > fetchIntervalMs()) {
        lastApiFetchTime = millis();
        startAircraftFetchBackground();
      } else if (!isLive() && cfg.recordOn && cfg.bgSampleMin > 0 &&
                 millis() - lastBgSample > (((unsigned long)cfg.bgSampleMin * 60000UL) << min((int)apiFailStreak, 3))) {
        lastBgSample = millis();                    // one quiet sample to fill the recording
        startAircraftFetchBackground();
      } else if (millis() - lastWxFetchTime > WX_FETCH_INTERVAL) {
        lastWxFetchTime = millis();
        startWeatherFetchBackground();
      } else {
        maybePrefetchNearest();
      }
    }
  }
}
