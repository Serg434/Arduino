#include <Arduino.h>
#include <WiFi.h>
#include <PsychicHttp.h>
#include <Preferences.h>
#include <Matter.h>
#include <esp_matter.h>
#include <ESPmDNS.h>
#include <ArduinoOTA.h>
#include <WiFiClient.h>
#include <PubSubClient.h>
#include <DNSServer.h>
#include <esp_log.h>
#include <stdarg.h>
#include <SPI.h>
#include <LovyanGFX.hpp>
#include <DHT.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <esp_heap_caps.h>
#include <ArduinoJson.h>
#include <time.h>
#include <math.h>

// The selected Arduino target supplies the board profile. Runtime silicon
// identification below is read from the ESP32 itself.
#if defined(ARDUINO_BOARD)
  #define GOODWIN_BOARD_PROFILE ARDUINO_BOARD
#elif defined(ARDUINO_VARIANT)
  #define GOODWIN_BOARD_PROFILE ARDUINO_VARIANT
#elif defined(CONFIG_IDF_TARGET_ESP32)
  #define GOODWIN_BOARD_PROFILE "ESP32 generic target"
#else
  #define GOODWIN_BOARD_PROFILE "Unknown Arduino board profile"
#endif

#if __has_include(<esp32-hal-misc.h>)
  #include <esp32-hal-misc.h>
  #define GOODWIN_HAS_TEMPERATURE_READ 1
#else
  #define GOODWIN_HAS_TEMPERATURE_READ 0
#endif

static float goodwinReadChipTemperatureC() {
#if GOODWIN_HAS_TEMPERATURE_READ
  return temperatureRead();
#else
  return NAN;
#endif
}

static const char *goodwinFlashModeName(FlashMode_t mode) {
  switch (mode) {
    case FM_QIO: return "QIO";
    case FM_QOUT: return "QOUT";
    case FM_DIO: return "DIO";
    case FM_DOUT: return "DOUT";
    case FM_FAST_READ: return "FAST";
    case FM_SLOW_READ: return "SLOW";
    default: return "UNKNOWN";
  }
}

// ============================================================
// GoodWin Smart Hub v3.11.6-dev LovyanGFX atomic UI + local adaptive AI + immersive savers
// Matter node: LED dimmer + TFT dimmer + one climate endpoint with temperature and RH clusters.
// Climate endpoint advertises the standard Temperature Sensor device type and exposes
// Relative Humidity Measurement as an additional server cluster on the same endpoint.
// No second Humidity Sensor device type is advertised: Matter 1.5 forbids two unrelated
// Simple Application device types (Temperature Sensor + Humidity Sensor) on one endpoint.
// Matter QR commissions this single node once; the node exposes four endpoints.
// Preserves Smart Light Matter/MQTT/Web/Wi-Fi features; adds TFT, AM2302 and weather
// ============================================================

// ---------- Logging: 1 = enabled, 0 = disabled ----------
#define LOG_BOOT       1
#define LOG_WIFI       1
#define LOG_MATTER     1
#define LOG_BUTTON     1
#define LOG_EFFECT     1
#define LOG_WEB        1
#define LOG_RESET      1
#define LOG_STATUS     1

// Temporary resource-isolation switches for HTTP server validation.
// Keep subsystem implementations intact; set to 1 when ready to re-enable.
#define GOODWIN_ENABLE_MATTER 1
#define GOODWIN_ENABLE_MQTT   1

// Diagnostic ring buffer is allocated only while web diagnostics are explicitly enabled.
static constexpr uint8_t WEB_LOG_CAPACITY = 40;
static constexpr size_t WEB_LOG_LINE_SIZE = 160;
static char (*webLogLines)[WEB_LOG_LINE_SIZE] = nullptr;
static volatile bool webLogEnabled = false;
static uint32_t webLogWriteIndex = 0;
static portMUX_TYPE webLogMux = portMUX_INITIALIZER_UNLOCKED;
static vprintf_like_t previousEspLogVprintf = nullptr;
static DNSServer captiveDns;
static bool captiveDnsStarted = false;

void pushWebLog(const char *line) {
  if (!line) return;
  portENTER_CRITICAL(&webLogMux);
  if (!webLogEnabled || !webLogLines) { portEXIT_CRITICAL(&webLogMux); return; }
  const uint32_t slot = webLogWriteIndex % WEB_LOG_CAPACITY;
  strlcpy(webLogLines[slot], line, WEB_LOG_LINE_SIZE);
  webLogWriteIndex++;
  portEXIT_CRITICAL(&webLogMux);
}

void logPrintf(const char *tag, const char *fmt, ...) {
  char body[WEB_LOG_LINE_SIZE - 32];
  va_list args;
  va_start(args, fmt);
  vsnprintf(body, sizeof(body), fmt, args);
  va_end(args);
  char line[WEB_LOG_LINE_SIZE];
  snprintf(line, sizeof(line), "[%s] %s", tag, body);
  Serial.println(line);
  pushWebLog(line);
}

static bool goodwinRateLimitNoisyMatterLog(const char *line) {
  if (!line) return false;
  static const char *needles[] = {
    "PacketBuffer: pool EMPTY",
    "Failed to load subscription",
    "has no access at all",
    "UDP send failed",
    "SendMessage() to UDP",
    "CASE failed to match destination ID"
  };
  static uint32_t lastForwardAt[6] = {0, 0, 0, 0, 0, 0};
  static uint32_t suppressed[6] = {0, 0, 0, 0, 0, 0};
  const uint32_t now = millis();
  for (uint8_t i = 0; i < 6; ++i) {
    if (!strstr(line, needles[i])) continue;
    if (lastForwardAt[i] != 0 && (uint32_t)(now - lastForwardAt[i]) < 5000UL) {
      ++suppressed[i];
      return true;
    }
    lastForwardAt[i] = now;
    suppressed[i] = 0;
    return false;
  }
  return false;
}

int webEspLogVprintf(const char *format, va_list args) {
  char line[WEB_LOG_LINE_SIZE];
  va_list copy;
  va_copy(copy, args);
  vsnprintf(line, sizeof(line), format, copy);
  va_end(copy);

  // Keep the first Matter resource/subscription error visible, but prevent a
  // repeated SDK error storm from blocking the 115200-baud UART for seconds.
  if (goodwinRateLimitNoisyMatterLog(line)) return 0;

  if (webLogEnabled) pushWebLog(line);
  if (previousEspLogVprintf) return previousEspLogVprintf(format, args);
  return vprintf(format, args);
}

#define LOG_PRINT(tag, enabled, ...) do { if (enabled) logPrintf(tag, __VA_ARGS__); } while (0)
#define LOG_B(...)   LOG_PRINT("BOOT", LOG_BOOT, __VA_ARGS__)
#define LOG_W(...)   LOG_PRINT("WIFI", LOG_WIFI, __VA_ARGS__)
#define LOG_M(...)   LOG_PRINT("MATTER", LOG_MATTER, __VA_ARGS__)
#define LOG_BTN(...) LOG_PRINT("BUTTON", LOG_BUTTON, __VA_ARGS__)
#define LOG_E(...)   LOG_PRINT("EFFECT", LOG_EFFECT, __VA_ARGS__)
#define LOG_H(...)   LOG_PRINT("WEB", LOG_WEB, __VA_ARGS__)
#define LOG_R(...)   LOG_PRINT("RESET", LOG_RESET, __VA_ARGS__)
#define LOG_S(...)   LOG_PRINT("STATUS", LOG_STATUS, __VA_ARGS__)
#define LOG_ERR(...) LOG_PRINT("ERROR", 1, __VA_ARGS__)

// ---------- Hardware ----------
#ifndef BOOT_PIN
#define BOOT_PIN 0
#endif
#ifndef LED_BUILTIN
#define LED_BUILTIN 2
#endif
static constexpr uint8_t LED_PIN = LED_BUILTIN;
static constexpr bool LED_ACTIVE_HIGH = true; // Set false if your LED is active-low.

// ---------- GoodWin Smart Hub hardware ----------
// Display 1: 1.8-inch SPI TFT 128x160, ST7735-compatible profile.
// Controller/profile must be confirmed on the physical module.
static constexpr int TFT1_SCK = 18;
static constexpr int TFT1_MOSI = 23;
static constexpr int TFT1_CS = 13;
static constexpr int TFT1_DC = 14;
static constexpr int TFT1_RST = 26;
static constexpr int TFT1_BL = 25;
// Display 2 is reserved now; leave physically disconnected and uninitialized.
static constexpr int TFT2_CS = 32;
static constexpr int TFT2_BL = 33;
static constexpr bool TFT2_ENABLED = false;
static constexpr int DHT_PIN = 27;
static constexpr uint8_t DHT_TYPE = DHT22; // AM2302
static constexpr uint32_t SENSOR_INTERVAL_MS = 2500;
static constexpr uint32_t WEATHER_INTERVAL_MS = 5UL * 60UL * 1000UL; // Refresh every 5 minutes
static constexpr float WEATHER_LAT = 56.807171f;
static constexpr float WEATHER_LON = 60.632042f;
static constexpr uint8_t TFT_BACKLIGHT_PERCENT = 85;

// LovyanGFX hardware driver: ST7735S over VSPI with DMA.
// This preserves the existing hubDisplay drawing API while replacing the Adafruit driver.
class GoodWinTFT : public lgfx::LGFX_Device {
  lgfx::Bus_SPI _bus;
  lgfx::Panel_ST7735S _panel;
public:
  GoodWinTFT() {
    {
      auto cfg = _bus.config();
      cfg.spi_host = SPI3_HOST; // ESP32 VSPI peripheral (IDF 5.5 compatibility)
      cfg.spi_mode = 0;
      cfg.freq_write = 20000000;
      cfg.freq_read = 16000000;
      cfg.spi_3wire = true;
      cfg.use_lock = true;
      cfg.dma_channel = 1;
      cfg.pin_sclk = TFT1_SCK;
      cfg.pin_mosi = TFT1_MOSI;
      cfg.pin_miso = -1;
      cfg.pin_dc = TFT1_DC;
      _bus.config(cfg);
      _panel.setBus(&_bus);
    }
    {
      auto cfg = _panel.config();
      cfg.pin_cs = TFT1_CS;
      cfg.pin_rst = TFT1_RST;
      cfg.pin_busy = -1;
      cfg.panel_width = 128;
      cfg.panel_height = 160;
      cfg.memory_width = 128;
      cfg.memory_height = 160;
      cfg.offset_x = 0;
      cfg.offset_y = 0;
      cfg.readable = false;
      cfg.invert = false;
      cfg.rgb_order = false;
      cfg.dlen_16bit = false;
      cfg.bus_shared = false;
      _panel.config(cfg);
    }
    setPanel(&_panel);
  }
};
GoodWinTFT hubDisplay;
// Shared render target: compose complete information scenes off-screen, then present once.
static lgfx::LGFXBase *hubRenderTarget = &hubDisplay;
#define hubTFT (*hubRenderTarget)
// Small native LovyanGFX RGB565 sprite retained as a direct-render fallback.
// The full-screen 128x160 framebuffer would require 40 KB.
static constexpr int16_t HUB_VALUE_CANVAS_W = 114;
static constexpr int16_t HUB_VALUE_CANVAS_H = 26;
static lgfx::LGFX_Sprite hubValueCanvas(&hubDisplay);
// Shared native LovyanGFX sprite: each scene is composed in RGB332
// and transferred with pushSprite/DMA to eliminate clear-then-redraw flicker.
static lgfx::LGFX_Sprite *hubSaverCanvas = nullptr;
static int16_t hubSaverCanvasW = 0;
static int16_t hubSaverCanvasH = 0;
static volatile bool hubDisplayDirty = true; // full redraw: boot, layout or structural change
static volatile bool hubClockDirty = false;
static volatile bool hubSensorDirty = false;
static volatile bool hubWeatherDirty = false;
static volatile bool hubLightDirty = false;
DHT hubDHT(DHT_PIN, DHT_TYPE);
float indoorTempC = NAN;
float indoorHumidity = NAN;
float outdoorTempC = NAN;
float outdoorHumidity = NAN;
float outdoorPrecipMm = NAN;
float outdoorFeelsLikeC = NAN;
float outdoorPressureHpa = NAN;
float outdoorWindSpeedKmh = NAN;
float outdoorWindDirection = NAN;
float outdoorCloudCover = NAN;
float outdoorUvIndex = NAN;

static bool changedAtTenth(float a, float b) {
  if (isnan(a) || isnan(b)) return isnan(a) != isnan(b);
  return lroundf(a * 10.0f) != lroundf(b * 10.0f);
}
int outdoorPrecipProbability = -1;
int outdoorWeatherCode = -1;
bool weatherValid = false;
bool sensorValid = false;
uint32_t lastSensorReadAt = 0;
uint32_t lastTftDrawAt = 0;
uint8_t hubLayoutId = 0;
uint8_t hubSaverId = 0;
uint8_t hubOrientation = 0; // ST7735 rotation: 0..3 (portrait, landscape, inverted portrait, inverted landscape)
static constexpr uint8_t HUB_SAVER_COUNT = 36;
static uint16_t hubSaverIdleSeconds = 60;
static constexpr uint32_t HUB_SAVER_FRAME_MS = 40;
static constexpr uint32_t HUB_SAVER_COMPLEX_FRAME_MS = 100;
static uint32_t hubLastActivityAt = 0;
static uint32_t hubSaverLastFrameAt = 0;
static bool hubSaverActive = false;
static bool hubSaverCanvasFullScreen = false;
static uint32_t hubSaverLastValueAt = 0;
static int16_t saverDotX = 0, saverDotY = 0, saverDotVX = 2, saverDotVY = 1;
static uint8_t saverDotRadius = 5;
static uint8_t saverStarX[18], saverStarY[18], saverStarPhase[18];
static uint8_t saverRainX[10], saverRainY[10];
static uint8_t saverSnowX[10], saverSnowY[10];
static uint16_t saverMatrixY[21];
static uint8_t saverMatrixSpeed[21];
static uint8_t saverMatrixTail[21];
static uint8_t saverMatrixSeed[21];
static int16_t saverWarpX[48], saverWarpY[48];
static uint8_t saverWarpZ[48], saverWarpSpeed[48];
static int16_t saverMystifyX[2][4], saverMystifyY[2][4];
static int8_t saverMystifyVX[2][4], saverMystifyVY[2][4];
static int16_t saverMystifyTrailX[2][10][4], saverMystifyTrailY[2][10][4];
static uint8_t saverMystifyHead[2], saverMystifyCount[2];
static int8_t saverPipePath[4][24][3], saverPipeDir[4][3];
static uint8_t saverPipeHead[4], saverPipeCount[4], saverPipeTick[4];
static uint8_t saverMazeWalls[8][8], saverMazeVisited[8][8];
static uint8_t saverMazeStackX[64], saverMazeStackY[64];
static uint8_t saverMazePlayerX, saverMazePlayerY, saverMazeDir, saverMazeMoveTick;
static int16_t saverGlassX[20], saverGlassY[20];
static uint8_t saverGlassSpeed[20], saverGlassRadius[20];
static uint8_t saverFireHeat[28][64];
static int16_t saverCloudX[2] = { -36, 44 };
static uint8_t saverPulseRadius = 18;
static int8_t saverPulseDirection = 1;
static float saverLastTemperature = NAN;
static float saverLastHumidity = NAN;
static constexpr uint8_t HUB_LAYOUT_COUNT = 42;
static bool hubForceFullRedraw = true;
bool hubDisplayEnabled = true;
bool displayMatterOn = true;
uint8_t displayBrightnessPercent = 85;
static bool displayPwmReady = false;
static bool displayPrefsPending = false;
static uint32_t displayPrefsChangedAt = 0;
static float lastMatterTemperature = NAN;
static float lastMatterHumidity = NAN;
static char weatherStatus[64] = "Ожидание";
static char weatherProvider[24] = "—";
static portMUX_TYPE weatherTextMux = portMUX_INITIALIZER_UNLOCKED;

static void setWeatherText(const char *status, const char *provider = nullptr) {
  bool changed = false;
  portENTER_CRITICAL(&weatherTextMux);
  if (status && strcmp(weatherStatus, status) != 0) {
    strlcpy(weatherStatus, status, sizeof(weatherStatus));
    changed = true;
  }
  if (provider && strcmp(weatherProvider, provider) != 0) {
    strlcpy(weatherProvider, provider, sizeof(weatherProvider));
    changed = true;
  }
  portEXIT_CRITICAL(&weatherTextMux);
  if (changed) hubWeatherDirty = true;
}

static void copyWeatherText(char *statusOut, size_t statusSize, char *providerOut, size_t providerSize) {
  portENTER_CRITICAL(&weatherTextMux);
  if (statusOut && statusSize) strlcpy(statusOut, weatherStatus, statusSize);
  if (providerOut && providerSize) strlcpy(providerOut, weatherProvider, providerSize);
  portEXIT_CRITICAL(&weatherTextMux);
}
static volatile uint8_t weatherSourceMode = 0; // 0=Auto, 1=Open-Meteo, 2=wttr.in, 3=MET Norway
static uint32_t weatherOpenMeteoLastAttemptAt = 0;
static uint32_t weatherWttrLastAttemptAt = 0;
static uint32_t weatherMetNoLastAttemptAt = 0;

// On-device adaptive agent: persistent provider learning + online climate anomaly model.
enum HubAIWeatherError : uint8_t { HUB_AI_ERR_NONE=0, HUB_AI_ERR_NO_WIFI=1, HUB_AI_ERR_COOLDOWN=2, HUB_AI_ERR_DNS=3, HUB_AI_ERR_TLS_BEGIN=4, HUB_AI_ERR_TRANSPORT=5, HUB_AI_ERR_HTTP=6, HUB_AI_ERR_JSON=7, HUB_AI_ERR_SCHEMA=8 };
static uint8_t hubAILastWeatherError = HUB_AI_ERR_NONE;
struct HubAIProviderMemory { uint16_t success = 0, failure = 0; uint32_t avgLatencyMs = 0; uint8_t failureStreak = 0; uint8_t lastErrorClass = HUB_AI_ERR_NONE; uint32_t lastSuccessAt = 0; };
static HubAIProviderMemory hubAIProvider[3];
static uint32_t hubAIEvents = 0;
static uint32_t hubAIAnomalyCount = 0;
static uint8_t hubAIAnomalyMask = 0;
static float hubAITempMean = NAN, hubAIHumidityMean = NAN;
static float hubAITempVariance = 1.0f, hubAIHumidityVariance = 16.0f;
static uint16_t hubAISensorSamples = 0;
static uint32_t hubAILastPersistAt = 0;
static uint32_t hubAILastPersistAttemptAt = 0;
static portMUX_TYPE hubAIPersistMux = portMUX_INITIALIZER_UNLOCKED;
static constexpr uint32_t WEATHER_WTTR_COOLDOWN_MS = 5UL * 60UL * 1000UL;
static constexpr uint32_t WEATHER_METNO_COOLDOWN_MS = 3UL * 60UL * 60UL * 1000UL;
static uint8_t hubTestFpsTarget = 20;
static uint32_t hubTestLastFrameAt = 0;
static uint32_t hubTestFpsWindowAt = 0;
static uint32_t hubTestFrameCount = 0;
static uint32_t hubTestFrameNumber = 0;
static uint16_t hubTestMeasuredFps = 0;
static uint8_t hubTestPhase = 0;
static uint32_t hubTestPhaseAt = 0;
static uint32_t hubTestDrawUsLast = 0, hubTestDrawUsAvg = 0, hubTestDrawUsMax = 0;
static int16_t hubTestPreviousX = -1;
static bool hubTestFullToggle = false;
static bool hubProgressNeedsInit = true;
String timeText = "--:--";
String dateText = "--.--.----";
portMUX_TYPE hubDataMux = portMUX_INITIALIZER_UNLOCKED;
TaskHandle_t weatherTaskHandle = nullptr;
static uint32_t weatherTaskNotBeforeAt = 0;
static const char *HUB_LAYOUT_NAMES[] = {
  "NEXUS · Дом", "Часы крупно", "Погода крупно", "Домашний климат", "Дом + улица", "Состояние света",
  "Aurora — погода PRO", "Тест TFT · FPS", "Orbit — neon telemetry", "Terminal — monochrome", "Dark Tech", "Amber", "Glass UI", "Cyber",
  "Компактный 1", "Компактный 2", "Крупные цифры 1", "Крупные цифры 2", "Погода карточками", "Климат карточками",
  "Свет + климат", "Свет + погода", "Системный статус", "Wi-Fi статус", "Matter статус", "MQTT статус",
  "Вертикальный 1", "Вертикальный 2", "Вертикальный 3", "Ночной", "Контрастный", "Монохром",
  "Погода тёмная", "Погода светлая", "Часы аналоговые", "Часы цифровые", "Инфо 1", "Инфо 2",
  "Инфо 3", "Инфо 4", "Пустой экран", "Тестовый"
};
static const char *HUB_SAVER_NAMES[36] = {
  "Нет", "Часы", "Плавающая точка", "Звёзды", "Дождь", "Снег", "Облака", "Температура",
  "Волна", "Пульс", "Северное сияние", "DNA · Double Helix", "Туманность", "Матрица",
  "Кометные следы", "Светлячки", "Радар", "Планетарные орбиты", "Эквалайзер", "Призматический тоннель",
  "Фрактальный цветок", "Звёздный разгон", "Mystify 95", "Starfield Simulation", "3D Pipes Classic", "3D Maze Classic",
  "UE5 · Neon Rift", "Plasma Field", "Lava Lamp", "Vortex Tunnel", "Rain on Glass", "Pixel Fire",
  "Aurora Flux", "Orbital Core", "Signal Radar", "Deep Field"
};

// ---------- Device identity (set before Matter.begin) ----------
static const char *DEVICE_NAME = "GoodWin Smart Hub";
static const char *DEVICE_VENDOR = "GoodWin";
static const char *DEVICE_PRODUCT = "GoodWin Smart Hub";
static const char *DEVICE_SERIAL = "GW-ESP32-001";

// ---------- Wi-Fi setup AP ----------
static const char *AP_NAME = "ESP-SETUP";
static const char *AP_PASSWORD = "esp32setup"; // Setup AP password, not home Wi-Fi.
static const char *MDNS_HOSTNAME = "goodwin-hub";
static const char *WIFI_HOSTNAME = "goodwin-smart-hub"; // DHCP hostname shown by most routers
// CHANGE THIS before enabling OTA on a real network.
static const char *OTA_PASSWORD = "CHANGE_ME_GW_OTA_2026";

static bool goodwinOtaPasswordConfigured() {
  return OTA_PASSWORD && OTA_PASSWORD[0] &&
         strcmp(OTA_PASSWORD, "CHANGE_ME_GW_OTA_2026") != 0 &&
         strlen(OTA_PASSWORD) >= 10;
}

// ---------- Home Assistant MQTT ----------
// MQTT settings are configured in the web interface and stored in Preferences.
static constexpr uint16_t MQTT_DEFAULT_PORT = 1883;
static const char *MQTT_DEFAULT_ROOT = "goodwin/GW-ESP32-001";

// HTTP diagnostics are updated by the single ESP-IDF HTTPD task.
// Keep this telemetry allocation-free; the HTTPD task serializes route callbacks.
struct GoodWinHttpDiagnostics {
  uint32_t requests = 0;
  uint32_t lastRequestMs = 0;
  uint32_t maxRequestMs = 0;
  uint32_t slowRequests = 0;
  uint32_t responseErrors = 0;
};
static GoodWinHttpDiagnostics goodwinHttpDiagnostics;

// PsychicHttp callbacks run in the HTTPD task; they may build bounded responses
// but must not perform hardware control or long network operations.
class GoodWinPsychicWebServer {
  using Handler=void(*)();
  PsychicHttpServer _http;
  PsychicRequest *_request=nullptr;
  PsychicResponse *_response=nullptr;
  esp_err_t _requestError=ESP_OK;
  uint32_t _requestStartedAt=0;
  void beginRequest(PsychicRequest *req,PsychicResponse *res){
    _request=req;_response=res;_requestError=ESP_OK;
    ++goodwinHttpDiagnostics.requests;
    _requestStartedAt=millis();
  }
  esp_err_t recordResponseResult(esp_err_t err){
    if(err!=ESP_OK){++goodwinHttpDiagnostics.responseErrors;_requestError=err;}
    return err;
  }
  esp_err_t endRequest(){
    const uint32_t elapsed=(uint32_t)(millis()-_requestStartedAt);
    goodwinHttpDiagnostics.lastRequestMs=elapsed;
    if(elapsed>goodwinHttpDiagnostics.maxRequestMs)goodwinHttpDiagnostics.maxRequestMs=elapsed;
    if(elapsed>=1000UL){
      ++goodwinHttpDiagnostics.slowRequests;
      LOG_ERR("HTTP slow request: method=%u elapsed=%lu ms",
        (unsigned)(_request?_request->method():HTTP_GET),(unsigned long)elapsed);
    }
    const esp_err_t result=_requestError;
    _request=nullptr;_response=nullptr;_requestError=ESP_OK;
    return result;
  }
public:
  explicit GoodWinPsychicWebServer(uint16_t port):_http(port){}
  void configure(){
    _http.config.stack_size=8192;
    _http.config.core_id=0;          // Keep HTTP away from Arduino loopTask (core 1).
    _http.config.task_priority=2;     // Below Matter/system tasks; above the MQTT worker.
    _http.config.max_open_sockets=6; // ESP-IDF reserves 3 sockets; this leaves 3 browser clients.
    _http.config.lru_purge_enable=true;
    _http.maxRequestBodySize=1024;
  }
  void on(const char *uri,int method,Handler handler){
    _http.on(uri,method,[this,handler](PsychicRequest *req,PsychicResponse *res)->esp_err_t{
      beginRequest(req,res);
      if(handler) handler();
      else send(500,"text/plain; charset=utf-8","HTTP handler unavailable");
      return endRequest();
    });
  }
  void onNotFound(std::function<void()> handler){
    _http.onNotFound([this,handler](PsychicRequest *req,PsychicResponse *res)->esp_err_t{
      beginRequest(req,res);
      if(handler) handler();
      else send(404,"text/plain; charset=utf-8","Not found");
      return endRequest();
    });
  }
  bool isConnected(){return _http.isConnected();}
  bool isRunning(){return _http.isRunning();}
  bool begin(){return _http.begin()==ESP_OK;}
  uint16_t stackSize()const{return (uint16_t)_http.config.stack_size;}
  uint32_t requestCount()const{return goodwinHttpDiagnostics.requests;}
  uint32_t lastRequestMs()const{return goodwinHttpDiagnostics.lastRequestMs;}
  uint32_t maxRequestMs()const{return goodwinHttpDiagnostics.maxRequestMs;}
  uint32_t slowRequestCount()const{return goodwinHttpDiagnostics.slowRequests;}
  uint32_t responseErrorCount()const{return goodwinHttpDiagnostics.responseErrors;}
  uint8_t clientCount(){return (uint8_t)_http.count();}
  uint8_t maxSockets()const{return (uint8_t)_http.config.max_open_sockets;}
  http_method method()const{return _request?_request->method():HTTP_GET;}
  bool hasArg(const char *name){if(!_request||!name)return false;_request->loadParams();return _request->hasParam(name);}
  String arg(const char *name){
    if(!_request||!name)return String();_request->loadParams();
    PsychicWebParameter *p=_request->getParam(name);return p?p->value():String();
  }
  void sendHeader(const char *name,const char *value){if(_response&&name&&value)_response->addHeader(name,value);}
  esp_err_t send(int code,const char *type,const char *body){
    if(!_response)return ESP_FAIL;
    return recordResponseResult(_response->send(code,type,body?body:""));
  }
  esp_err_t send(int code,const char *type,const String &body){
    if(!_response)return ESP_FAIL;
    return recordResponseResult(_response->send(code,type,body.c_str()));
  }
  esp_err_t send_P(int code,const char *type,const char *body){
    // Chunking bounds transient response memory, but remains synchronous in
    // the HTTPD callback and therefore does not make the route asynchronous.
    if(!_response||!body)return ESP_FAIL;
    _response->setCode(code);
    _response->setContentType(type?type:"text/html");
    _response->sendHeaders();
    const size_t totalLength=strlen(body);
    size_t offset=0;
    while(offset<totalLength){
      const size_t remaining=totalLength-offset;
      const size_t chunkLength=remaining>2048U?2048U:remaining;
      const esp_err_t err=_response->sendChunk((uint8_t *)(body+offset),chunkLength);
      if(err!=ESP_OK){
        LOG_ERR("HTTP PROGMEM chunk send failed: offset=%lu/%lu err=%s",
          (unsigned long)offset,(unsigned long)totalLength,esp_err_to_name(err));
        return recordResponseResult(err);
      }
      offset+=chunkLength;
    }
    return recordResponseResult(_response->finishChunking());
  }
};

// ---------- Global objects ----------
MatterDimmableLight DimmableLight;       // GoodWin Lamp
MatterDimmableLight DisplayDimmer;        // GoodWin Display

// One Matter node exposes three application endpoints: lamp, display and climate.
// Climate is created natively so Temperature Measurement and Relative Humidity
// Measurement clusters can live on the same endpoint.
static uint16_t climateEndpointId = 0;
static bool climateEndpointReady = false;
Preferences netPrefs;
Preferences statePrefs;
GoodWinPsychicWebServer server(80);
WiFiClient mqttNetwork;
PubSubClient mqttClient(mqttNetwork);

String wifiSSID;
String wifiPassword;
String pairingCode;
String pairingQR;

// MQTT runtime configuration, persisted in NVS.
String mqttHost, mqttUser, mqttPassword;
String mqttRoot = MQTT_DEFAULT_ROOT;
uint16_t mqttPort = MQTT_DEFAULT_PORT;
bool mqttEnabled = false;
String mqttLastError = "Не настроен";

bool matterStarted = false;
static bool matterIsCommissioned() {
  return matterStarted && Matter.isDeviceCommissioned();
}
bool portalMode = false;
volatile bool lightOn = false;
volatile bool ledState = false;
volatile bool localMatterUpdate = false;
uint8_t brightnessPercent = 80;
uint16_t effectSpeedPercent = 100; // 25..300%; 100% is the default tempo.
static float smoothedBrightnessPercent = 80.0f;
static uint32_t lastBrightnessSmoothAt = 0;
static bool pwmReady = false;
static constexpr uint8_t PWM_RESOLUTION = 12;
static constexpr uint32_t PWM_FREQUENCY = 5000;
static constexpr uint16_t PWM_MAX = (1U << PWM_RESOLUTION) - 1;
static volatile bool mqttStateDirty = true;
static volatile bool mqttDiscoveryPending = false;
static uint32_t mqttDiscoveryRetryAt = 0;
static volatile bool mqttConnectedSnapshot = false, mqttTestRequested = false, mqttReconfigureRequested = false;
static volatile uint32_t mqttCommandDrops = 0, mqttWorkerLastLoopMs = 0;
static QueueHandle_t mqttCommandQueue = nullptr;
static TaskHandle_t mqttWorkerTaskHandle = nullptr;
static SemaphoreHandle_t mqttStatusMutex = nullptr;
static SemaphoreHandle_t mqttConfigMutex = nullptr;
struct MqttQueuedCommand { char topic[96]; char payload[256]; };
static void mqttWorkerTask(void *parameter);
static void processMqttCommands();
static void applyMqttCommand(const String &topicName, const String &body);
static void setMqttStatus(const String &status);
static String getMqttStatus();

// Low-overhead resource snapshots: heap fragmentation and task stack headroom
// are logged at subsystem boundaries and in the periodic heartbeat.
static void hubLogResourceSnapshot(const char *stage) {
  const uint32_t freeHeap = ESP.getFreeHeap();
  const uint32_t largestBlock = ESP.getMaxAllocHeap();
  const uint32_t minimumFree = heap_caps_get_minimum_free_size(MALLOC_CAP_8BIT);
  const UBaseType_t mqttStackHwm = mqttWorkerTaskHandle ? uxTaskGetStackHighWaterMark(mqttWorkerTaskHandle) : 0;
  const UBaseType_t weatherStackHwm = weatherTaskHandle ? uxTaskGetStackHighWaterMark(weatherTaskHandle) : 0;
  LOG_B("RESOURCES stage=%s free=%lu minFree=%lu largest=%lu mqttStackHWM=%lu weatherStackHWM=%lu",
        stage, (unsigned long)freeHeap, (unsigned long)minimumFree,
        (unsigned long)largestBlock, (unsigned long)mqttStackHwm, (unsigned long)weatherStackHwm);
}

bool resetting = false;
static bool restartPending = false;
static bool pendingFactoryReset = false;
static uint32_t restartAt = 0;
static bool stateDirty = false;
static uint32_t stateDirtyAt = 0;
static uint32_t stateLastPersistAt = 0;
static uint32_t stateLastPersistAttemptAt = 0;
static uint32_t displayPrefsLastAttemptAt = 0;
static constexpr uint32_t NVS_MIN_WRITE_INTERVAL_MS = 5000UL;
static constexpr uint32_t NVS_RETRY_INTERVAL_MS = 10000UL;
static uint32_t effectStartedAt = 0;
static bool recoveryAPStarted = false;
static uint32_t lastWifiRetryAt = 0;
static uint32_t wifiConnectedSince = 0;
static bool bootButtonStable = true;
static bool bootButtonLastRaw = true;
static uint32_t bootButtonDebounceAt = 0;
static uint32_t bootButtonPressedAt = 0;
static bool bootButtonPressed = false;
static uint32_t portalLedLastToggle = 0;
static bool portalLedState = false;
static uint32_t lastPortalApRetryAt = 0;
static bool setupAPStarted = false;
static uint32_t portalLastStaAttemptAt = 0;
static uint32_t portalStaAttemptStartedAt = 0;
static bool portalStaAttemptInProgress = false;
static uint32_t portalWifiConnectedSince = 0;
static bool portalMatterStarted = false;
static bool startupWifiPending = false;
static uint32_t startupWifiStartedAt = 0;
static bool connectedServicesStarted = false;
static bool hubSntpStarted = false;
static uint8_t portalApStage = 0;
static uint32_t portalApStageAt = 0;
static uint8_t recoveryApStage = 0;
static uint32_t recoveryApStageAt = 0;
static bool portalStaRetryPending = false;
static uint32_t portalStaRetryReadyAt = 0;
static bool recoveryStaRetryPending = false;
static uint32_t recoveryStaRetryReadyAt = 0;

// ---------- Effects ----------
enum Effect : uint8_t {
  FX_SOLID = 0,
  FX_SLOW_BLINK,
  FX_FAST_BLINK,
  FX_PULSE,
  FX_BEACON,
  FX_DOUBLE_FLASH,
  FX_TRIPLE_FLASH,
  FX_STROBE_5HZ,
  FX_STROBE_8HZ,
  FX_STROBE_12HZ,
  FX_HEARTBEAT,
  FX_SOS,
  FX_ALARM,
  FX_CANDLE,
  FX_RANDOM,
  FX_EXTRA_15,
  FX_EXTRA_16,
  FX_EXTRA_17,
  FX_EXTRA_18,
  FX_EXTRA_19,
  FX_EXTRA_20,
  FX_EXTRA_21,
  FX_EXTRA_22,
  FX_EXTRA_23,
  FX_EXTRA_24,
  FX_EXTRA_25,
  FX_EXTRA_26,
  FX_EXTRA_27,
  FX_EXTRA_28,
  FX_EXTRA_29,
  FX_EXTRA_30,
  FX_EXTRA_31,
  FX_EXTRA_32,
  FX_EXTRA_33,
  FX_EXTRA_34,
  FX_EXTRA_35,
  FX_COUNT
};

struct EffectInfo {
  const char *name;
  const char *description;
  const char *icon;
};

const EffectInfo effects[] = {
  {"Постоянный свет", "Непрерывное свечение", "☀"},
  {"Медленный импульс", "Длинный цикл включения и паузы", "◉"},
  {"Быстрое мигание", "Равномерные короткие вспышки", "ϟ"},
  {"Пульсация", "Короткая вспышка с длинной паузой", "♥"},
  {"Маяк", "Редкий сигнальный импульс", "◈"},
  {"Двойная вспышка", "Два импульса подряд", "✦"},
  {"Тройная вспышка", "Три импульса подряд", "✧"},
  {"Стробоскоп 5 Гц", "Пять циклов в секунду", "⚡"},
  {"Стробоскоп 8 Гц", "Восемь циклов в секунду", "⚡"},
  {"Стробоскоп 12 Гц", "Двенадцать циклов в секунду", "⚡"},
  {"Сердцебиение", "Двойной ритмичный импульс", "♡"},
  {"SOS", "Световой сигнал азбукой Морзе", "⌁"},
  {"Тревога", "Повторяющийся тревожный сигнал", "◉"},
  {"Свеча", "Неровное мерцание", "♨"},
  {"Случайный", "Случайные интервалы и состояния", "✳"},
  {"Маяк дальний", "Один яркий сигнал и длинная пауза", "◉"},
  {"Маяк двойной", "Две группы сигнальных импульсов", "◎"},
  {"Метроном", "Равномерный ритм с акцентом", "⌁"},
  {"Сканер", "Серия коротких импульсов с возвратом", "▥"},
  {"Пульс медленный", "Спокойный редкий пульс", "♡"},
  {"Пульс быстрый", "Ускоренный двойной пульс", "♥"},
  {"Уведомление", "Короткий двойной сигнал", "✉"},
  {"Входящий сигнал", "Три коротких импульса и пауза", "↗"},
  {"Выходящий сигнал", "Длинный импульс и два коротких", "↘"},
  {"Код Морзе: E", "Один короткий импульс", "·"},
  {"Код Морзе: T", "Один длинный импульс", "—"},
  {"Код Морзе: OK", "Сигнал OK азбукой Морзе", "✓"},
  {"Четыре вспышки", "Четыре коротких импульса", "✣"},
  {"Пять вспышек", "Пять коротких импульсов", "✥"},
  {"Серия 3+1", "Три быстрых и один длинный", "⚑"},
  {"Серия 1+3", "Один длинный и три быстрых", "⚐"},
  {"Ритм сирены", "Чередование коротких и длинных сигналов", "🚨"},
  {"Костёр", "Живое нерегулярное мерцание", "🔥"},
  {"Светлячок", "Редкие одиночные вспышки", "✦"},
  {"Звёздный дождь", "Нерегулярные короткие вспышки", "✧"},
  {"Тихий режим", "Очень редкие мягкие сигналы", "☾"}
};
static_assert((sizeof(effects) / sizeof(effects[0])) == FX_COUNT,
              "Effect table must contain exactly FX_COUNT initialized entries");

uint8_t currentEffect = FX_SOLID;
uint32_t randomTimer = 0;
uint32_t randomInterval = 150;

// ---------- Function prototypes ----------
void factoryReset();
void startPortal();
bool startAccessPoint(bool recoveryMode);
void updatePortalIndicator();
void handleLogs();
void handleLogsClear();
void handleLogsStart();
void handleLogsStop();
void setupWebServer();
void startMatter();
static void enableMatterIPv6ForSTA();
void updateEffects();
void setEffect(uint8_t effect);
void setPower(bool state);
void nextEffect();
bool setLightState(bool state, uint8_t matterBrightness);
bool setDisplayState(bool state, uint8_t matterBrightness);
void writeDisplayBacklight();
void setBrightness(uint8_t percent);
uint8_t percentToMatter(uint8_t percent);
void handleRoot();
void handleApi();
void handleSystemMetrics();
void handleWeatherRefresh();
void handleWeatherSource();
void handleScanStart();
void handleScanResults();
void handleOn();
void handleOff();
void handleBrightness();
void handleEffect();
void handleWiFiSave();
void handleReset();
void handleWiFiReset();
void processBootButton();
void processWiFiRecovery();
bool connectSavedWiFi();
void serviceStartupWiFi();
void startConnectedServices();
void setupMqtt();
void mqttLoop();
bool mqttConnectNow();
void loadMqttConfig();
void handleMqttConfigGet();
void handleMqttSave();
void handleMqttTest();
void publishMqttState();
bool publishMqttDiscovery();
void publishMqttTelemetry();
static bool mqttBuildTopicFixed(char *out, size_t outSize, const char *suffix);
static bool mqttPublishRetainedText(const char *suffix, const char *payload, const char *entity, bool validateJson);
static bool mqttSubscribeFixed(const char *suffix);
void setEffectSpeed(uint16_t value);
void handleSpeed();
void setupSmartHubDisplay();
static bool ensureHubMainCanvas();
void updateSmartHub();
void drawSmartHub();
static void hubAIObserveClimate(float temperature, float humidity);
static void hubInvalidateValueCache();
void pushChangedTftFrame();
void updateHubClock();
void startWeatherTask();
static void serviceWeatherTaskStartup();
void weatherTask(void *parameter);
void handleHubConfig();
void handleHubSaverStart();
void handleHubData();
void hubMarkActivity();

// State-changing HTTP callbacks enqueue work for the main loop.
enum HubWebCommandType:uint8_t{HUB_WEB_CMD_POWER=1,HUB_WEB_CMD_BRIGHTNESS,HUB_WEB_CMD_SPEED,HUB_WEB_CMD_EFFECT,HUB_WEB_CMD_SCAN_START,HUB_WEB_CMD_CONFIG,HUB_WEB_CMD_SAVER_START,HUB_WEB_CMD_WEATHER_SOURCE,HUB_WEB_CMD_WIFI_SAVE,HUB_WEB_CMD_WIFI_RESET,HUB_WEB_CMD_FACTORY_RESET};
enum HubWebConfigMask:uint16_t{HUB_WEB_CFG_LAYOUT=1U<<0,HUB_WEB_CFG_SAVER=1U<<1,HUB_WEB_CFG_IDLE=1U<<2,HUB_WEB_CFG_ORIENTATION=1U<<3,HUB_WEB_CFG_DISPLAY=1U<<4,HUB_WEB_CFG_TEST_FPS=1U<<5,HUB_WEB_CFG_BRIGHTNESS=1U<<6};
struct HubWebCommand{
  uint8_t type=0;uint16_t value=0,saverIdle=0,configMask=0;
  uint8_t layout=0,saver=0,orientation=0,display=0,brightness=0,testFps=0;
  char ssid[33]={0},password[65]={0};
};
static bool queueHubWebCommand(const HubWebCommand &c);
static QueueHandle_t webCommandQueue=nullptr;
static bool webRoutesRegistered=false;
static SemaphoreHandle_t webTextMutex=nullptr;
static bool queueHubWebCommand(const HubWebCommand &c){return webCommandQueue&&xQueueSend(webCommandQueue,&c,0)==pdPASS;}
static void serviceWebCommandQueue();

// ============================================================
// LED PWM + persistent state
// ============================================================
uint16_t gammaDuty(uint8_t percent) {
  if (percent == 0) return 0;
  if (percent > 100) percent = 100;
  // Gamma compensation makes the slider feel more linear to the eye.
  const float normalized = (float)percent / 100.0f;
  uint16_t duty = (uint16_t)lroundf(powf(normalized, 2.2f) * PWM_MAX);
  if (duty == 0) duty = 1;
  return duty;
}

void writeLEDLevel(uint8_t levelPercent) {
  if (levelPercent > 100) levelPercent = 100;
  ledState = levelPercent > 0;
  uint16_t duty = gammaDuty(levelPercent);
  if (!LED_ACTIVE_HIGH) duty = PWM_MAX - duty;
  if (pwmReady) ledcWrite(LED_PIN, duty);
  else digitalWrite(LED_PIN, (levelPercent > 0) == LED_ACTIVE_HIGH ? HIGH : LOW);
}

void writeLED(bool state) {
  writeLEDLevel(state ? getSmoothedBrightness() : 0);
}

uint8_t percentToMatter(uint8_t percent) {
  if (percent < 1) percent = 1;
  if (percent > 100) percent = 100;
  return (uint8_t)map(percent, 1, 100, 1, 254);
}

uint8_t matterToPercent(uint8_t value) {
  if (value < 1) value = 1;
  if (value > 254) value = 254;
  return (uint8_t)constrain((int)lroundf((float)value * 100.0f / 254.0f), 1, 100);
}

uint8_t getSmoothedBrightness() {
  return (uint8_t)constrain((int)lroundf(smoothedBrightnessPercent), 1, 100);
}

void updateBrightnessSmoothing() {
  const uint32_t now = millis();
  if (lastBrightnessSmoothAt == 0) lastBrightnessSmoothAt = now;
  const uint32_t dt = now - lastBrightnessSmoothAt;
  lastBrightnessSmoothAt = now;
  if (dt == 0) return;
  // Fast exponential easing (~18 ms). Matter reports the requested level immediately;
  // this short ramp only smooths the physical PWM output and avoids visible lag.
  const float alpha = 1.0f - expf(-(float)dt / 18.0f);
  smoothedBrightnessPercent += ((float)brightnessPercent - smoothedBrightnessPercent) * alpha;
  if (fabsf(smoothedBrightnessPercent - brightnessPercent) < 0.15f)
    smoothedBrightnessPercent = brightnessPercent;
}

void markStateDirty() {
  stateDirty = true;
  stateDirtyAt = millis();
}

void saveStateIfNeeded(bool force = false) {
  if (!stateDirty) return;
  const uint32_t now = millis();
  if (!force && (uint32_t)(now - stateDirtyAt) < 700UL) return;
  // Rate-limit flash commits during rapid UI/Matter changes. The final state
  // is persisted after the user stops interacting, not once per slider tick.
  if (!force && stateLastPersistAt &&
      (uint32_t)(now - stateLastPersistAt) < NVS_MIN_WRITE_INTERVAL_MS) return;
  if (!force && stateLastPersistAttemptAt &&
      (uint32_t)(now - stateLastPersistAttemptAt) < NVS_RETRY_INTERVAL_MS) return;
  stateLastPersistAttemptAt = now;

  if (!statePrefs.begin("ESPstate", false)) {
    LOG_ERR("Cannot open state NVS namespace; retry in %lu ms", (unsigned long)NVS_RETRY_INTERVAL_MS);
    stateDirtyAt = now;
    return;
  }

  const bool desiredOn = lightOn;
  const uint8_t desiredEffect = currentEffect;
  const uint8_t desiredBrightness = brightnessPercent;
  const uint16_t desiredSpeed = effectSpeedPercent;
  bool ok = true;

  if (statePrefs.getBool("on", !desiredOn) != desiredOn)
    ok = (statePrefs.putBool("on", desiredOn) == 1) && ok;
  if (statePrefs.getUChar("effect", 0xFF) != desiredEffect)
    ok = (statePrefs.putUChar("effect", desiredEffect) == 1) && ok;
  if (statePrefs.getUChar("brightness", 0xFF) != desiredBrightness)
    ok = (statePrefs.putUChar("brightness", desiredBrightness) == 1) && ok;
  if (statePrefs.getUShort("speed", 0xFFFF) != desiredSpeed)
    ok = (statePrefs.putUShort("speed", desiredSpeed) == 2) && ok;
  statePrefs.end();

  if (ok) {
    stateDirty = false;
    stateLastPersistAt = now;
  } else {
    // Keep the dirty flag: a transient NVS error must never silently discard
    // the latest user-selected state.
    stateDirtyAt = now;
    LOG_ERR("State NVS write incomplete; changes retained for retry");
  }
}

// ============================================================
// Matter callbacks + power/effect control
// ============================================================
bool setLightState(bool state, uint8_t matterBrightness) {
  hubMarkActivity();
  const uint8_t requestedBrightness = matterToPercent(matterBrightness);
  const bool controllerChangedPower = (state != lightOn);
  const bool changed = controllerChangedPower || requestedBrightness != brightnessPercent;
  if (!changed) return true; // Ignore duplicate Matter reports; do not churn NVS/MQTT/logs.

  lightOn = state;
  brightnessPercent = requestedBrightness;
  hubLightDirty = true;

  // A Matter On/Off command selects steady light. A Matter brightness
  // command only changes the master level and preserves the local effect.
  if (!localMatterUpdate && controllerChangedPower) {
    currentEffect = FX_SOLID;
    effectStartedAt = millis();
  }

  markStateDirty();
  LOG_M("Controller state=%s brightness=%u%% effect=%s",
        state ? "ON" : "OFF", brightnessPercent,
        effects[currentEffect].name);
  publishMqttState();
  return true;
}

// Matter callback for the TFT backlight. GPIO25 must drive a suitable
// MOSFET/transistor stage; never connect the TFT LED pin directly to GPIO25.
bool setDisplayState(bool state, uint8_t matterBrightness) {
  const uint8_t requestedBrightness = matterToPercent(matterBrightness);
  const bool powerChanged = (displayMatterOn != state) || (hubDisplayEnabled != state);
  const bool brightnessChanged = (displayBrightnessPercent != requestedBrightness);
  if (!powerChanged && !brightnessChanged) return true;

  hubMarkActivity();
  portENTER_CRITICAL(&hubDataMux);
  displayMatterOn=state;hubDisplayEnabled=state;displayBrightnessPercent=requestedBrightness;
  portEXIT_CRITICAL(&hubDataMux);

  // Backlight brightness is a hardware PWM change, not a reason to repaint pixels.
  // Only an actual display power transition requires a full redraw.
  if (powerChanged) hubDisplayDirty = true;
  writeDisplayBacklight();

  // Defer NVS writes until the Matter slider has been idle for 1.5 seconds.
  // This avoids writing flash for every 1% slider step.
  displayPrefsPending = true;
  displayPrefsChangedAt = millis();

  LOG_M("Display changed: state=%s brightness=%u%%",
        state ? "ON" : "OFF", displayBrightnessPercent);
  return true;
}

void writeDisplayBacklight() {
  const uint8_t level = displayMatterOn ? displayBrightnessPercent : 0;
  const uint8_t duty = (uint8_t)lroundf(powf((float)level / 100.0f, 2.2f) * 255.0f);
  if (displayPwmReady) ledcWrite(TFT1_BL, duty);
  else digitalWrite(TFT1_BL, level ? HIGH : LOW);
}

void setBrightness(uint8_t percent) {
  hubMarkActivity();
  if (percent < 1) percent = 1;
  if (percent > 100) percent = 100;
  brightnessPercent = percent;
  hubLightDirty = true;
  if (matterStarted) {
    localMatterUpdate = true;
    DimmableLight.setBrightness(percentToMatter(percent));
    localMatterUpdate = false;
  }
  markStateDirty();
  LOG_E("Brightness=%u%%", brightnessPercent);
  publishMqttState();
}

void setPower(bool state) {
  hubMarkActivity();
  hubLightDirty = true;
  if (matterStarted) {
    localMatterUpdate = true;
    DimmableLight.setOnOff(state);
    localMatterUpdate = false;
  }
  lightOn = state;
  currentEffect = FX_SOLID;
  effectStartedAt = millis();
  if (!state) writeLEDLevel(0);
  markStateDirty();
  LOG_E("Power=%s", state ? "ON" : "OFF");
  publishMqttState();
}

void setEffect(uint8_t effect) {
  hubMarkActivity();
  if (effect >= FX_COUNT) return;

  if (!lightOn && matterStarted) {
    localMatterUpdate = true;
    DimmableLight.setOnOff(true);
    localMatterUpdate = false;
  }

  lightOn = true;
  hubLightDirty = true;
  currentEffect = effect;
  effectStartedAt = millis();
  randomTimer = effectStartedAt;
  randomInterval = max(10UL, (uint32_t)random(60, 350) * 100UL / max((uint16_t)25, effectSpeedPercent));
  markStateDirty();
  LOG_E("Selected: %s (ID=%u)", effects[currentEffect].name, currentEffect);
  publishMqttState();
}

void nextEffect() {
  setEffect((currentEffect + 1) % FX_COUNT);
}

void setEffectSpeed(uint16_t value) {
  hubMarkActivity();
  effectSpeedPercent = constrain(value, 25, 300);
  effectStartedAt = millis();
  randomTimer = effectStartedAt;
  markStateDirty();
  LOG_E("Effect speed=%u%%", effectSpeedPercent);
  publishMqttState();
}

// ============================================================
// Non-blocking pattern engine
// ============================================================
void runPattern(const uint16_t *durations, const bool *states, uint8_t count) {
  uint32_t total = 0;
  for (uint8_t i = 0; i < count; ++i)
    total += max(10UL, (uint32_t)durations[i] * 100UL / max((uint16_t)25, effectSpeedPercent));
  if (total == 0) { writeLEDLevel(0); return; }

  uint32_t phase = (millis() - effectStartedAt) % total;
  for (uint8_t i = 0; i < count; ++i) {
    const uint32_t segment = max(10UL, (uint32_t)durations[i] * 100UL / max((uint16_t)25, effectSpeedPercent));
    if (phase < segment) {
      if (!states[i]) { writeLEDLevel(0); return; }
      // Smooth 25 ms fade at both edges, while preserving sharp signal timing.
      const uint16_t fadeMs = 25;
      float envelope = 1.0f;
      if (phase < fadeMs) envelope = (float)phase / fadeMs;
      const uint32_t remaining = segment - phase;
      if (remaining < fadeMs) {
        const float fadeOut = (float)remaining / fadeMs;
        if (fadeOut < envelope) envelope = fadeOut;
      }
      if (envelope < 0.0f) envelope = 0.0f;
      writeLEDLevel((uint8_t)lroundf(getSmoothedBrightness() * envelope));
      return;
    }
    phase -= segment;
  }
  writeLEDLevel(0);
}

void updateEffects() {
  updateBrightnessSmoothing();
  if (!lightOn) { writeLEDLevel(0); return; }
  const uint32_t now = millis();

  switch (currentEffect) {
    case FX_SOLID:
      writeLEDLevel(getSmoothedBrightness());
      break;
    case FX_PULSE: {
      // Gentle breathing pulse, never fully extinguishes.
      const uint32_t pulseCycle = max(200UL, 2600UL * 100UL / max((uint16_t)25, effectSpeedPercent));
      const float phase = (float)((now - effectStartedAt) % pulseCycle) / pulseCycle;
      const float wave = (1.0f - cosf(phase * 2.0f * PI)) * 0.5f;
      const float level = 7.0f + wave * 93.0f;
      writeLEDLevel((uint8_t)lroundf(getSmoothedBrightness() * level / 100.0f));
      break;
    }
    case FX_SLOW_BLINK: { const uint16_t d[] = {900, 1100}; const bool s[] = {true, false}; runPattern(d, s, 2); break; }
    case FX_FAST_BLINK: { const uint16_t d[] = {200, 200}; const bool s[] = {true, false}; runPattern(d, s, 2); break; }
    case FX_BEACON: { const uint16_t d[] = {120, 1880}; const bool s[] = {true, false}; runPattern(d, s, 2); break; }
    case FX_DOUBLE_FLASH: { const uint16_t d[] = {100,100,100,700}; const bool s[] = {true,false,true,false}; runPattern(d,s,4); break; }
    case FX_TRIPLE_FLASH: { const uint16_t d[] = {90,90,90,90,90,650}; const bool s[] = {true,false,true,false,true,false}; runPattern(d,s,6); break; }
    case FX_STROBE_5HZ: { const uint16_t d[] = {100,100}; const bool s[] = {true,false}; runPattern(d,s,2); break; }
    case FX_STROBE_8HZ: { const uint16_t d[] = {62,63}; const bool s[] = {true,false}; runPattern(d,s,2); break; }
    case FX_STROBE_12HZ: { const uint16_t d[] = {41,42}; const bool s[] = {true,false}; runPattern(d,s,2); break; }
    case FX_HEARTBEAT: { const uint16_t d[] = {100,100,100,700}; const bool s[] = {true,false,true,false}; runPattern(d,s,4); break; }
    case FX_SOS: {
      const uint16_t d[] = {100,100,100,100,100,300,300,100,300,100,300,300,100,100,100,100,100,700};
      const bool s[] = {true,false,true,false,true,false,true,false,true,false,true,false,true,false,true,false,true,false};
      runPattern(d,s,18); break;
    }
    case FX_ALARM: { const uint16_t d[] = {250,250,250,1250}; const bool s[] = {true,false,true,false}; runPattern(d,s,4); break; }
    case FX_EXTRA_15: { const uint16_t d[] = {180,1820}; const bool s[] = {true,false}; runPattern(d,s,2); break; }
    case FX_EXTRA_16: { const uint16_t d[] = {100,100,100,100,100,1100}; const bool s[] = {true,false,true,false,true,false}; runPattern(d,s,6); break; }
    case FX_EXTRA_17: { const uint16_t d[] = {90,910}; const bool s[] = {true,false}; runPattern(d,s,2); break; }
    case FX_EXTRA_18: { const uint16_t d[] = {70,70,70,70,70,650}; const bool s[] = {true,false,true,false,true,false}; runPattern(d,s,6); break; }
    case FX_EXTRA_19: { const uint16_t d[] = {180,1320}; const bool s[] = {true,false}; runPattern(d,s,2); break; }
    case FX_EXTRA_20: { const uint16_t d[] = {80,100,80,740}; const bool s[] = {true,false,true,false}; runPattern(d,s,4); break; }
    case FX_EXTRA_21: { const uint16_t d[] = {100,100,100,700}; const bool s[] = {true,false,true,false}; runPattern(d,s,4); break; }
    case FX_EXTRA_22: { const uint16_t d[] = {70,100,70,100,70,790}; const bool s[] = {true,false,true,false,true,false}; runPattern(d,s,6); break; }
    case FX_EXTRA_23: { const uint16_t d[] = {450,150,100,150,100,550}; const bool s[] = {true,false,true,false,true,false}; runPattern(d,s,6); break; }
    case FX_EXTRA_24: { const uint16_t d[] = {120,880}; const bool s[] = {true,false}; runPattern(d,s,2); break; }
    case FX_EXTRA_25: { const uint16_t d[] = {500,1500}; const bool s[] = {true,false}; runPattern(d,s,2); break; }
    case FX_EXTRA_26: { const uint16_t d[] = {100,100,100,100,300,700}; const bool s[] = {true,false,true,false,true,false}; runPattern(d,s,6); break; }
    case FX_EXTRA_27: { const uint16_t d[] = {80,80,80,80,80,80,80,80,80,500}; const bool s[] = {true,false,true,false,true,false,true,false,true,false}; runPattern(d,s,10); break; }
    case FX_EXTRA_28: { const uint16_t d[] = {70,100,70,100,70,100,250,700}; const bool s[] = {true,false,true,false,true,false,true,false}; runPattern(d,s,8); break; }
    case FX_EXTRA_29: { const uint16_t d[] = {250,100,70,100,70,100,70,500}; const bool s[] = {true,false,true,false,true,false,true,false}; runPattern(d,s,8); break; }
    case FX_EXTRA_30: { const uint16_t d[] = {350,100,70,100,70,100,70,500}; const bool s[] = {true,false,true,false,true,false,true,false}; runPattern(d,s,8); break; }
    case FX_EXTRA_31: { const uint16_t d[] = {90,110,350,110,90,860}; const bool s[] = {true,false,true,false,true,false}; runPattern(d,s,6); break; }
    case FX_EXTRA_32: // Campfire: lively but bounded flicker.
    case FX_CANDLE:
      if (now - randomTimer >= randomInterval) {
        randomTimer = now;
        randomInterval = max(10UL, (uint32_t)random(35, 125) * 100UL / max((uint16_t)25, effectSpeedPercent));
        const int baseLevel = getSmoothedBrightness();
        int variation = currentEffect == FX_CANDLE ? random(-18, 12) : random(-28, 8);
        int level = constrain(baseLevel + variation, 5, 100);
        if (random(0, 100) < 7) level = random(4, max(5, baseLevel / 2));
        writeLEDLevel((uint8_t)level);
      }
      break;
    case FX_EXTRA_33: // Firefly
    case FX_EXTRA_34: // Starfall
    case FX_EXTRA_35: // Quiet mode
    case FX_RANDOM:
      if (now - randomTimer >= randomInterval) {
        randomTimer = now;
        if (currentEffect == FX_EXTRA_33) {
          randomInterval = max(30UL, (uint32_t)random(500, 2600) * 100UL / max((uint16_t)25, effectSpeedPercent));
          writeLEDLevel(random(0, 100) > 82 ? (uint8_t)random(max(1, (int)getSmoothedBrightness() / 3), getSmoothedBrightness() + 1) : 0);
        } else if (currentEffect == FX_EXTRA_34) {
          randomInterval = max(20UL, (uint32_t)random(90, 900) * 100UL / max((uint16_t)25, effectSpeedPercent));
          writeLEDLevel(random(0, 100) > 65 ? (uint8_t)random(max(1, (int)getSmoothedBrightness() / 2), getSmoothedBrightness() + 1) : 0);
        } else if (currentEffect == FX_EXTRA_35) {
          randomInterval = max(100UL, (uint32_t)random(2200, 5200) * 100UL / max((uint16_t)25, effectSpeedPercent));
          writeLEDLevel(random(0, 100) > 70 ? (uint8_t)max(1, (int)getSmoothedBrightness() / 4) : 0);
        } else {
          randomInterval = max(10UL, (uint32_t)random(60, 350) * 100UL / max((uint16_t)25, effectSpeedPercent));
          writeLEDLevel(random(0, 100) > 50 ? (uint8_t)random(1, getSmoothedBrightness() + 1) : 0);
        }
      }
      break;
    default: writeLEDLevel(0); break;
  }
}

// ============================================================
// Web interface
// ============================================================
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="ru">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<meta name="theme-color" content="#070b13">
<link rel="icon" type="image/svg+xml" href="data:image/svg+xml,%3Csvg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 64 64'%3E%3Cdefs%3E%3ClinearGradient id='g' x1='0' y1='0' x2='1' y2='1'%3E%3Cstop stop-color='%237ca3ff'/%3E%3Cstop offset='1' stop-color='%233156d9'/%3E%3C/linearGradient%3E%3C/defs%3E%3Crect width='64' height='64' rx='18' fill='url(%23g)'/%3E%3Cpath d='M37 7 16 35h14l-3 22 22-31H34z' fill='white'/%3E%3C/svg%3E">
<link rel="apple-touch-icon" href="data:image/svg+xml,%3Csvg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 64 64'%3E%3Crect width='64' height='64' rx='18' fill='%233f68df'/%3E%3Cpath d='M37 7 16 35h14l-3 22 22-31H34z' fill='white'/%3E%3C/svg%3E">
<title>GoodWin · Control Plane</title>
<style>
:root{
 color-scheme:dark;
 --bg:#070b13;--bg2:#0b1220;--surface:#101a2a;--surface2:#142237;--surface3:#192a42;
 --line:rgba(151,180,216,.16);--line-strong:rgba(120,205,235,.30);
 --text:#edf5ff;--muted:#8195ae;--faint:#52677f;
 --cyan:#62e1f3;--blue:#7297ff;--violet:#a28bff;--green:#55dfae;--amber:#ffc978;--red:#ff7189;
 --shadow:0 24px 70px rgba(0,0,0,.32);--radius:22px;--radius-sm:14px;
 font-family:Inter,ui-sans-serif,system-ui,-apple-system,"Segoe UI",sans-serif;
}
*{box-sizing:border-box}
html{min-height:100%;scroll-behavior:smooth}
body{margin:0;min-height:100vh;background:radial-gradient(ellipse at 12% -12%,rgba(50,130,174,.22),transparent 38%),radial-gradient(ellipse at 92% 8%,rgba(108,76,184,.17),transparent 34%),linear-gradient(180deg,var(--bg),#080f1b 65%,#070b13);color:var(--text);font:14px/1.5 Inter,ui-sans-serif,system-ui,-apple-system,"Segoe UI",sans-serif;transition:background .25s,color .25s}
body:before{content:"";position:fixed;inset:0;z-index:-1;pointer-events:none;background-image:linear-gradient(rgba(115,170,215,.035) 1px,transparent 1px),linear-gradient(90deg,rgba(115,170,215,.035) 1px,transparent 1px);background-size:36px 36px;mask-image:linear-gradient(#000 0%,transparent 84%)}
button,input,select{font:inherit}
button{color:inherit}
button:focus-visible,input:focus-visible,select:focus-visible{outline:2px solid var(--cyan);outline-offset:3px}
.app{width:min(1480px,100%);margin:0 auto;padding:24px 28px 42px}
.header{position:relative;display:flex;align-items:center;justify-content:space-between;gap:18px;padding:14px 17px;border:1px solid var(--line);border-radius:20px;background:rgba(13,22,36,.78);box-shadow:0 12px 42px rgba(0,0,0,.18),inset 0 1px rgba(255,255,255,.04);backdrop-filter:blur(20px)}
.brand{display:flex;align-items:center;gap:13px;min-width:0}
.logo{width:44px;height:44px;flex:none;display:grid;place-items:center;border-radius:15px;background:linear-gradient(135deg,#62e1f3 0%,#6f8dff 55%,#a28bff 100%);color:#07111d;font-size:23px;font-weight:900;box-shadow:0 8px 26px rgba(93,187,255,.22)}
.brand-name{font-size:16px;font-weight:760;letter-spacing:-.45px;line-height:1.15}
.brand-sub{margin-top:5px;color:var(--muted);font-size:9px;font-weight:750;letter-spacing:1.7px;text-transform:uppercase}
.header-tools{display:flex;align-items:center;gap:10px;flex:none}
.btn{display:inline-flex;align-items:center;justify-content:center;gap:8px;min-height:39px;padding:9px 14px;border:1px solid var(--line);border-radius:12px;background:linear-gradient(180deg,rgba(31,48,70,.85),rgba(17,29,46,.92));color:var(--text);font-size:12px;font-weight:700;text-decoration:none;cursor:pointer;transition:transform .16s,border-color .16s,background .16s,box-shadow .16s}
.btn:hover{transform:translateY(-1px);border-color:var(--line-strong);box-shadow:0 8px 24px rgba(0,0,0,.18)}
.btn:active{transform:translateY(0)}
.btn:disabled{opacity:.45;cursor:not-allowed;transform:none;box-shadow:none}
.btn-primary{border-color:rgba(98,225,243,.42);background:linear-gradient(135deg,rgba(31,117,143,.95),rgba(72,91,177,.95));color:#f4fdff;box-shadow:0 8px 24px rgba(52,164,194,.13)}
.btn-primary:hover{border-color:rgba(98,225,243,.72);box-shadow:0 10px 28px rgba(52,164,194,.22)}
.full{width:100%}
.theme-switch{display:flex;align-items:center;gap:3px;padding:4px;border:1px solid var(--line);border-radius:12px;background:rgba(4,10,19,.4)}
.theme-switch button{width:29px;height:28px;border:0;border-radius:8px;background:transparent;color:var(--muted);cursor:pointer;font-size:12px;font-weight:800}
.theme-switch button.active{background:rgba(98,225,243,.14);color:var(--cyan);box-shadow:inset 0 0 0 1px rgba(98,225,243,.16)}
.connection{display:flex;align-items:center;gap:8px;padding:8px 11px;border:1px solid rgba(85,223,174,.2);border-radius:99px;background:rgba(36,133,103,.11);color:var(--green);font-size:10px;font-weight:800;letter-spacing:1px}
.dot{width:7px;height:7px;border-radius:50%;background:var(--green);box-shadow:0 0 12px currentColor}
.gw-tabs{position:sticky;top:8px;z-index:15;display:flex;gap:6px;overflow-x:auto;margin:15px 0 17px;padding:6px;border:1px solid var(--line);border-radius:16px;background:rgba(10,18,31,.82);backdrop-filter:blur(18px);scrollbar-width:none}
.gw-tabs::-webkit-scrollbar{display:none}
.gw-tab{position:relative;display:flex;align-items:center;justify-content:center;gap:8px;flex:1;min-width:110px;min-height:40px;padding:9px 13px;border:1px solid transparent;border-radius:11px;background:transparent;color:var(--muted);font-size:12px;font-weight:750;white-space:nowrap;cursor:pointer;transition:all .18s}
.gw-tab:hover{background:rgba(255,255,255,.04);color:var(--text)}
.gw-tab.active{border-color:rgba(98,225,243,.22);background:linear-gradient(135deg,rgba(38,121,147,.2),rgba(87,91,169,.16));color:#eafaff;box-shadow:inset 0 1px rgba(255,255,255,.04)}
.gw-tab.active:after{content:"";position:absolute;left:22%;right:22%;bottom:-1px;height:2px;border-radius:3px;background:linear-gradient(90deg,var(--cyan),var(--violet));box-shadow:0 0 12px var(--cyan)}
.gw-panel{display:none;grid-template-columns:repeat(12,minmax(0,1fr));align-items:start;gap:16px;animation:panelIn .22s ease both}
.gw-panel.active{display:grid}
@keyframes panelIn{from{opacity:0;transform:translateY(5px)}to{opacity:1;transform:translateY(0)}}
.card{position:relative;min-width:0;overflow:hidden;padding:21px;border:1px solid var(--line);border-radius:var(--radius);background:linear-gradient(145deg,rgba(20,34,54,.96),rgba(12,21,35,.96));box-shadow:var(--shadow),inset 0 1px rgba(255,255,255,.045);backdrop-filter:blur(16px)}
.card:after{content:"";position:absolute;top:-95px;right:-85px;width:190px;height:190px;border:1px solid rgba(111,194,235,.07);border-radius:50%;box-shadow:0 0 0 18px rgba(111,194,235,.025),0 0 0 42px rgba(111,194,235,.018);pointer-events:none}
.section{grid-column:1/-1}
.grid-main{grid-column:1/-1;display:grid;grid-template-columns:minmax(0,1.35fr) minmax(270px,.75fr);gap:16px}
.hero{min-height:310px;padding:26px 28px;background:radial-gradient(ellipse at 88% 20%,rgba(81,205,230,.16),transparent 35%),radial-gradient(ellipse at 100% 100%,rgba(113,111,255,.12),transparent 42%),linear-gradient(145deg,#172941,#101b2c 62%,#11192a);border-color:rgba(98,225,243,.19)}
.hero:before{content:"";position:absolute;right:9%;top:10%;width:180px;height:180px;border:1px solid rgba(98,225,243,.10);border-radius:50%;box-shadow:0 0 0 18px rgba(98,225,243,.025),0 0 0 42px rgba(98,225,243,.018),inset 0 0 45px rgba(98,225,243,.035);pointer-events:none}
.hero:after{top:auto;bottom:-100px;right:28%;width:220px;height:220px;border-color:rgba(162,139,255,.08)}
.eyebrow{position:relative;color:var(--cyan);font-size:9px;font-weight:850;letter-spacing:2px;text-transform:uppercase}
.hero-icon{position:relative;z-index:1;display:grid;place-items:center;width:68px;height:68px;margin:17px 0 10px;border:1px solid rgba(255,255,255,.11);border-radius:21px;background:rgba(255,255,255,.055);font-size:32px;filter:grayscale(.4);transition:all .2s}
.hero-icon.active{background:rgba(255,207,107,.13);border-color:rgba(255,207,107,.34);filter:none;box-shadow:0 0 35px rgba(255,207,107,.12)}
.hero h1{position:relative;margin:0;font-size:clamp(25px,3vw,34px);font-weight:780;letter-spacing:-1.3px;line-height:1.1}
.hero-description{position:relative;margin-top:8px;color:var(--muted);font-size:12px}
.dimmer{position:relative;z-index:1;max-width:560px;margin-top:19px}
.dimmer-head{display:flex;align-items:center;justify-content:space-between;gap:10px;color:var(--muted);font-size:9px;font-weight:800;letter-spacing:1.4px}
.dimmer-value{color:var(--text);font-size:16px;font-weight:800;letter-spacing:0;font-variant-numeric:tabular-nums}
input[type=range]{width:100%;height:5px;margin:12px 0 5px;border-radius:99px;background:linear-gradient(90deg,var(--cyan),var(--violet));accent-color:var(--cyan);cursor:pointer}
.dimmer-foot{display:flex;justify-content:space-between;gap:8px;color:var(--faint);font-size:8px;font-weight:800;letter-spacing:1px}
.power-actions{position:relative;z-index:1;display:flex;flex-wrap:wrap;gap:9px;margin-top:17px}
.side-status{display:flex;flex-direction:column;gap:4px;min-height:310px;background:linear-gradient(155deg,#142238,#0e1929)}
.section-head{position:relative;z-index:1;display:flex;align-items:center;justify-content:space-between;gap:14px;margin:0 0 18px}
.section-head h2{margin:0;color:var(--text);font-size:16px;font-weight:760;letter-spacing:-.35px}
.section-head>span,.section-head>div>span{color:var(--muted);font-size:9px;font-weight:800;letter-spacing:1.3px;text-align:right}
.section-head .eyebrow{margin-bottom:5px}
.status-item{position:relative;display:flex;align-items:center;justify-content:space-between;gap:12px;min-width:0;padding:12px 0;border-bottom:1px solid rgba(151,180,216,.09)}
.status-item:last-child{border-bottom:0}
.status-label{color:var(--muted);font-size:11px}
.status-value{max-width:65%;overflow-wrap:anywhere;color:var(--text);font-size:12px;font-weight:720;text-align:right;font-variant-numeric:tabular-nums}
.effects-panel{background:linear-gradient(145deg,rgba(18,30,48,.98),rgba(11,19,32,.98))}
.effect-tools{display:flex;flex-wrap:wrap;align-items:center;justify-content:space-between;gap:12px;margin-bottom:16px}
.effect-search{flex:1;min-width:190px;max-width:320px}
.effect-filters{display:flex;flex-wrap:wrap;gap:6px}
.filter-chip{padding:7px 11px;border:1px solid var(--line);border-radius:99px;background:rgba(4,10,18,.28);color:var(--muted);font-size:10px;font-weight:750;cursor:pointer}
.filter-chip.active{border-color:rgba(98,225,243,.3);background:rgba(98,225,243,.1);color:var(--cyan)}
.effects-grid{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:9px}
.effect{display:grid;grid-template-columns:40px minmax(0,1fr);grid-template-rows:auto auto;align-items:center;gap:3px 11px;min-height:75px;padding:12px;border:1px solid var(--line);border-radius:15px;background:rgba(6,13,23,.32);text-align:left;cursor:pointer;transition:all .16s}
.effect:hover{transform:translateY(-2px);border-color:rgba(98,225,243,.3);background:rgba(28,53,75,.48)}
.effect.active{border-color:rgba(98,225,243,.55);background:linear-gradient(135deg,rgba(35,111,135,.22),rgba(79,79,145,.2));box-shadow:inset 0 0 0 1px rgba(98,225,243,.08),0 8px 24px rgba(0,0,0,.16)}
.effect-icon{grid-row:1/3;display:grid;place-items:center;width:38px;height:38px;border-radius:12px;background:linear-gradient(145deg,rgba(98,225,243,.14),rgba(162,139,255,.13));color:var(--cyan);font-size:18px}
.effect-name{overflow:hidden;color:var(--text);font-size:11px;font-weight:780;text-overflow:ellipsis;white-space:nowrap}
.effect-description{overflow:hidden;color:var(--muted);font-size:9px;line-height:1.35;text-overflow:ellipsis}
.warning{margin-top:14px;padding:10px 12px;border:1px solid rgba(255,201,120,.18);border-radius:12px;background:rgba(255,201,120,.055);color:#d8b77e;font-size:10px}
.hub-controls{position:relative;z-index:1;display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:14px}
.hub-control{display:flex;flex-direction:column;gap:8px;min-width:0;padding:14px;border:1px solid rgba(151,180,216,.11);border-radius:15px;background:rgba(5,12,22,.25)}
.hub-control label{color:var(--muted);font-size:10px;font-weight:750;letter-spacing:.25px}
.hub-control small,.hub-note{color:var(--faint);font-size:10px;line-height:1.5}
.hub-control .btn{align-self:flex-start}
.hub-switch{grid-column:1/-1;display:flex;align-items:center;gap:10px;padding:13px 15px;border:1px solid var(--line);border-radius:14px;background:rgba(98,225,243,.05);color:var(--text);font-size:12px}
.hub-switch input,.mqtt-enable input{width:17px;height:17px;accent-color:var(--cyan)}
.hub-note{position:relative;z-index:1;display:block;margin-top:13px}
.hub-climate-grid{position:relative;z-index:1;display:grid;grid-template-columns:minmax(0,.82fr) minmax(0,1.18fr);gap:13px}
.climate-zone{min-width:0;padding:17px;border:1px solid rgba(151,180,216,.12);border-radius:17px;background:rgba(5,12,22,.32)}
.climate-zone-head{display:flex;align-items:flex-start;justify-content:space-between;gap:10px;margin-bottom:14px}
.climate-zone-head h3{margin:4px 0 0;font-size:15px;font-weight:760;letter-spacing:-.3px}
.climate-zone-head>span{color:var(--muted);font-size:9px;font-weight:800;letter-spacing:.6px;text-align:right}
.climate-live-dot{color:var(--green)!important}
.hub-live{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:0 18px}
.hub-weather-metrics{grid-template-columns:repeat(4,minmax(0,1fr))}
.hub-live .status-item{display:block;padding:9px 0}
.hub-live .status-label{font-size:9px}
.hub-live .status-value{display:block;max-width:100%;margin-top:4px;text-align:left;font-size:15px}
.hub-weather-tools{display:flex;align-items:center;flex-wrap:wrap;gap:8px;margin-bottom:10px}
.hub-weather-tools label{color:var(--muted);font-size:10px;font-weight:750}
.hub-weather-tools select{flex:1;min-width:140px}
.wifi-current{display:flex;align-items:center;gap:14px;padding:15px;border:1px solid var(--line);border-radius:16px;background:rgba(5,12,22,.32)}
.wifi-orb{width:42px;height:42px;flex:none;display:grid;place-items:center;border-radius:14px;background:rgba(98,225,243,.1);color:var(--cyan);font-size:23px}
.wifi-current-text{display:flex;flex:1;flex-direction:column;gap:3px;min-width:0}
.wifi-current-text small{color:var(--muted);font-size:8px;font-weight:850;letter-spacing:1.5px}
.wifi-current-text strong{overflow:hidden;color:var(--text);font-size:14px;text-overflow:ellipsis;white-space:nowrap}
.wifi-current-text span{color:var(--muted);font-size:10px}
.scan-button{flex:none}
.scan-state{margin:12px 0;color:var(--muted);font-size:10px}
.network-list{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:8px;margin-bottom:12px}
.network-item{display:flex;align-items:center;gap:10px;min-width:0;padding:11px;border:1px solid var(--line);border-radius:12px;background:rgba(5,12,22,.3);text-align:left;cursor:pointer}
.network-item.current,.network-item.selected{border-color:rgba(98,225,243,.42);background:rgba(98,225,243,.08)}
.net-lock{color:var(--cyan)}
.net-name{flex:1;overflow:hidden;color:var(--text);font-size:11px;font-weight:700;text-overflow:ellipsis;white-space:nowrap}
.net-meta{color:var(--muted);font-size:9px;white-space:nowrap}
.wifi-form{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:10px;margin-top:15px}
.field{width:100%;min-width:0;min-height:42px;padding:10px 12px;border:1px solid var(--line);border-radius:11px;background:rgba(3,9,17,.42);color:var(--text);font-size:12px;outline:none}
.field::placeholder{color:var(--faint)}
.field:focus{border-color:rgba(98,225,243,.5);box-shadow:0 0 0 3px rgba(98,225,243,.08)}
select.field{appearance:auto}
.mqtt-status-line{margin-top:-4px}
#mqttStatusBadge{padding:6px 9px;border:1px solid var(--line);border-radius:99px;background:rgba(255,255,255,.035);color:var(--muted);font-size:9px;font-weight:850;letter-spacing:1px}
#mqttStatusBadge.online{border-color:rgba(85,223,174,.25);background:rgba(85,223,174,.09);color:var(--green)}
#mqttStatusBadge.error{border-color:rgba(255,113,137,.25);background:rgba(255,113,137,.08);color:var(--red)}
.mqtt-enable{display:flex;align-items:center;gap:11px;padding:12px;border:1px solid var(--line);border-radius:13px;background:rgba(5,12,22,.25)}
.mqtt-enable span{display:flex;flex-direction:column;gap:3px}
.mqtt-enable strong{font-size:11px}
.mqtt-enable small{color:var(--muted);font-size:9px}
.mqtt-actions{display:flex;flex-wrap:wrap;gap:9px}
.matter-pairing{display:grid;grid-template-columns:minmax(0,1fr) 210px;align-items:center;gap:12px}
.matter-pairing .section-head{grid-column:1/-1}
.pair-code{display:flex;flex-direction:column;gap:7px;padding:18px;border:1px solid rgba(98,225,243,.23);border-radius:16px;background:linear-gradient(135deg,rgba(38,123,147,.13),rgba(79,76,146,.12));cursor:pointer}
.pair-code strong{font-size:26px;font-weight:850;letter-spacing:3px;font-variant-numeric:tabular-nums}
.copy-label{color:var(--cyan);font-size:9px;font-weight:850;letter-spacing:1.2px}
.pair-note{color:var(--muted);font-size:10px;line-height:1.55}
.qr-wrap{display:grid;place-items:center;min-height:205px;padding:10px;border-radius:16px;background:#fff}
#qrcode{display:grid;place-items:center;max-width:100%}
#qrcode img,#qrcode canvas{display:block;max-width:100%;height:auto!important}
.system-grid{position:relative;z-index:1;display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:0 20px}
.log-toolbar{display:flex;align-items:center;justify-content:space-between;gap:12px;flex-wrap:wrap;margin-bottom:12px}
.log-toggle{display:flex;align-items:center;gap:8px;color:var(--muted);font-size:10px}
.log-toggle input{accent-color:var(--cyan)}
.log-actions{display:flex;flex-wrap:wrap;gap:7px}
.log-terminal{min-height:180px;max-height:420px;overflow:auto;margin:0;padding:15px;border:1px solid rgba(98,225,243,.12);border-radius:14px;background:#050a12;color:#a6e7dc;font:10px/1.6 "SFMono-Regular",Consolas,monospace;white-space:pre-wrap;overflow-wrap:anywhere}
.log-empty{color:var(--muted)}
.log-hint{margin-top:10px;color:var(--muted);font-size:9px;line-height:1.5}
.help{position:relative;z-index:1;display:grid;gap:8px}
.help details{overflow:hidden;border:1px solid var(--line);border-radius:14px;background:rgba(5,12,22,.28)}
.help summary{padding:13px 15px;color:var(--text);font-size:11px;font-weight:750;cursor:pointer;list-style:none}
.help summary::-webkit-details-marker{display:none}
.help summary:after{content:"＋";float:right;color:var(--cyan);font-weight:900}
.help details[open] summary:after{content:"−"}
.help-body{padding:0 15px 15px;color:var(--muted);font-size:10px;line-height:1.65}
.help-body strong{color:var(--text)}
.help-box{margin:8px 0;padding:10px 12px;border:1px solid rgba(151,180,216,.1);border-radius:11px;background:rgba(255,255,255,.025)}
.help-box b{color:var(--text);font-size:10px}
.help-box p{margin:3px 0 0;color:var(--muted)}
.maintenance p{margin:0 0 12px}
.footer{grid-column:1/-1;display:flex;justify-content:space-between;gap:12px;margin-top:7px;padding:12px 3px;color:var(--faint);font-size:9px;font-weight:750;letter-spacing:1.2px}
.toast{position:fixed;right:22px;bottom:22px;z-index:50;max-width:min(420px,calc(100vw - 32px));padding:12px 16px;border:1px solid var(--line-strong);border-radius:13px;background:rgba(12,24,39,.96);color:var(--text);font-size:12px;font-weight:700;box-shadow:0 18px 50px rgba(0,0,0,.35);opacity:0;transform:translateY(10px);pointer-events:none;transition:all .2s}
.toast.show{opacity:1;transform:translateY(0)}
body[data-theme="light"]{color-scheme:light;--bg:#edf2f8;--bg2:#f6f9fd;--surface:#fff;--surface2:#f5f8fc;--surface3:#eaf0f8;--line:rgba(54,79,111,.15);--line-strong:rgba(31,139,166,.35);--text:#142238;--muted:#61748c;--faint:#8a9aaf;--shadow:0 18px 48px rgba(41,63,93,.10}
body[data-theme="light"]{background:radial-gradient(ellipse at 12% -12%,rgba(70,170,194,.15),transparent 38%),radial-gradient(ellipse at 92% 8%,rgba(135,116,220,.10),transparent 34%),linear-gradient(180deg,#edf2f8,#f7f9fc)}
body[data-theme="light"]:before{background-image:linear-gradient(rgba(60,105,145,.045) 1px,transparent 1px),linear-gradient(90deg,rgba(60,105,145,.045) 1px,transparent 1px)}
body[data-theme="light"] .header,body[data-theme="light"] .gw-tabs{background:rgba(255,255,255,.84)}
body[data-theme="light"] .card{background:linear-gradient(145deg,#fff,#f7f9fd);border-color:rgba(54,79,111,.14)}
body[data-theme="light"] .hero{background:radial-gradient(ellipse at 88% 20%,rgba(81,205,230,.13),transparent 35%),linear-gradient(145deg,#f8fcff,#eaf2fa)}
body[data-theme="light"] .side-status{background:linear-gradient(145deg,#fff,#f3f7fc)}
body[data-theme="light"] .field,body[data-theme="light"] .hub-control,body[data-theme="light"] .climate-zone,body[data-theme="light"] .effect,body[data-theme="light"] .network-item,body[data-theme="light"] .help details{background:rgba(235,242,250,.72);color:var(--text)}
body[data-theme="light"] .btn{background:linear-gradient(180deg,#fff,#edf3f9);color:var(--text)}
body[data-theme="light"] .btn-primary{background:linear-gradient(135deg,#2388a4,#556cc4);color:#fff}
body[data-theme="light"] .log-terminal{background:#101a29;color:#b9f1e7}
body[data-theme="light"] .toast{background:rgba(255,255,255,.97);color:var(--text)}
@media(max-width:980px){
 .app{padding:18px 18px 32px}.grid-main{grid-template-columns:minmax(0,1.15fr) minmax(240px,.85fr)}
 .effects-grid{grid-template-columns:repeat(2,minmax(0,1fr))}.hub-weather-metrics{grid-template-columns:repeat(2,minmax(0,1fr))}
}
@media(max-width:680px){
 .app{padding:10px 10px 24px}.header{padding:11px 12px;border-radius:16px}.logo{width:38px;height:38px;border-radius:12px}
 .brand-name{font-size:13px}.brand-sub{font-size:7px;letter-spacing:1px}.header-tools{gap:5px}.header-tools>.btn{padding:8px 9px;font-size:10px}
 .theme-switch{display:none}.connection{padding:7px 8px;font-size:8px}
 .gw-tabs{top:4px;margin:9px 0 12px;padding:4px}.gw-tab{min-width:88px;min-height:37px;padding:8px 9px;font-size:10px}
 .gw-panel{gap:11px}.card{padding:15px;border-radius:17px}.grid-main{grid-template-columns:1fr;gap:11px}
 .hero{min-height:0;padding:20px}.hero:before{right:-20px;top:8%;width:130px;height:130px}.hero-icon{width:55px;height:55px;margin:13px 0 9px}
 .side-status{min-height:0}.effects-grid{grid-template-columns:repeat(2,minmax(0,1fr));gap:7px}.effect{grid-template-columns:31px minmax(0,1fr);min-height:67px;padding:9px;gap:2px 8px}
 .effect-icon{width:30px;height:30px;border-radius:9px;font-size:15px}.effect-name{font-size:10px}.effect-description{font-size:8px}
 .effect-tools{align-items:stretch}.effect-search{max-width:none}.effect-filters{overflow-x:auto;flex-wrap:nowrap;padding-bottom:3px}.filter-chip{white-space:nowrap}
 .hub-controls{grid-template-columns:1fr}.hub-climate-grid{grid-template-columns:1fr}.hub-weather-metrics{grid-template-columns:repeat(2,minmax(0,1fr))}
 .wifi-current{flex-wrap:wrap}.scan-button{width:100%}.network-list{grid-template-columns:1fr}.wifi-form{grid-template-columns:1fr}
 .system-grid{grid-template-columns:repeat(2,minmax(0,1fr))}.matter-pairing{grid-template-columns:1fr}.qr-wrap{min-height:180px}
 .section-head h2{font-size:14px}.footer{font-size:8px;letter-spacing:.7px}
}
@media(prefers-reduced-motion:reduce){*,*:before,*:after{scroll-behavior:auto!important;animation-duration:.01ms!important;transition-duration:.01ms!important}}
</style>
</head>
<body><div class="app">
<header class="header"><div class="brand"><div class="logo">✦</div><div><div class="brand-name">GoodWin Smart Hub</div><div class="brand-sub">CONTROL PLANE · FIRMWARE 3.12.0 DEV</div></div></div><div class="header-tools"><a class="btn" href="/dashboard" style="text-decoration:none;display:inline-flex;align-items:center">◈ Telemetry</a><div class="theme-switch" aria-label="Тема интерфейса"><button type="button" id="themeAuto" title="Авто">A</button><button type="button" id="themeLight" title="Светлая">☼</button><button type="button" id="themeDark" title="Тёмная">☾</button></div><div class="connection"><span class="dot" id="connectionDot"></span><span id="connectionText">ONLINE</span></div></div></header>
<div class="grid-main">
<section class="card hero"><div class="eyebrow">Освещение · ESP32</div><div class="hero-icon" id="heroIcon">💡</div><h1 id="lightState">Загрузка...</h1><div class="hero-description" id="lightDescription">Подключение к устройству</div><div class="dimmer"><div class="dimmer-head"><span>ЯРКОСТЬ</span><strong class="dimmer-value" id="brightnessValue">80%</strong></div><input id="brightnessSlider" type="range" min="1" max="100" value="80" step="1" aria-label="Яркость светодиода"><div class="dimmer-foot"><span>МИНИМУМ</span><span>ПЛАВНОЕ PWM-УПРАВЛЕНИЕ</span><span>100%</span></div></div><div class="dimmer"><div class="dimmer-head"><span>СКОРОСТЬ ЭФФЕКТОВ</span><strong class="dimmer-value" id="speedValue">100%</strong></div><input id="speedSlider" type="range" min="25" max="300" value="100" step="5" aria-label="Скорость эффектов"><div class="dimmer-foot"><span>МЕДЛЕННО</span><span>ТЕМП АНИМАЦИИ</span><span>БЫСТРО</span></div></div><div class="power-actions"><button class="btn btn-primary" onclick="setPower(true)">Включить</button><button class="btn" onclick="setPower(false)">Выключить</button></div></section>
<section class="card side-status"><div class="section-head"><h2>Устройство</h2><span>LIVE STATUS</span></div><div class="status-item"><div class="status-label">Wi-Fi</div><div class="status-value" id="wifiStatus">—</div></div><div class="status-item"><div class="status-label">IP-адрес</div><div class="status-value" id="ipStatus">—</div></div><div class="status-item"><div class="status-label">Matter</div><div class="status-value" id="matterStatus">—</div></div><div class="status-item"><div class="status-label">Сопряжение</div><div class="status-value" id="commissionStatus">—</div></div></section>
</div>
<section class="card section effects-panel"><div class="section-head"><div><div class="eyebrow">LIGHT ENGINE · 36 PRESETS</div><h2>Световые эффекты</h2></div><span id="effectCounter">36 РЕЖИМОВ</span></div>
<div class="effect-tools"><input class="field effect-search" id="effectSearch" type="search" placeholder="Найти эффект…" autocomplete="off"><div class="effect-filters" id="effectFilters"><button class="filter-chip active" data-filter="all">Все</button><button class="filter-chip" data-filter="steady">Свет</button><button class="filter-chip" data-filter="rhythm">Ритм</button><button class="filter-chip" data-filter="signal">Сигналы</button><button class="filter-chip" data-filter="ambient">Атмосфера</button></div></div>
<div class="effects-grid" id="effectsGrid"></div><div class="warning">Стробоскопические режимы могут быть небезопасны для людей с фоточувствительностью.</div></section>
<section class="card section matter-pairing"><div class="section-head"><h2>Matter · Сопряжение</h2><span>LOCAL NETWORK</span></div><div class="pair-code" onclick="copyCode()"><strong id="pairCode">—</strong><span class="copy-label">▣ КОПИРОВАТЬ</span></div><div class="pair-note">Нажми на код, чтобы скопировать его. QR-код можно отсканировать в приложении умного дома.</div><div class="qr-wrap"><div id="qrcode"></div></div></section>
<section class="card section hub-config-card" id="hubConfigCard"><div class="section-head"><div><div class="eyebrow">DISPLAY ENGINE</div><h2>Экран и оформление</h2></div><span>ST7735 · 128×160 / 160×128</span></div>
<div class="hub-controls">
 <div class="hub-control"><label for="hubLayout">Макет экрана</label><select id="hubLayout"><option value="0">Загрузка макетов…</option></select></div>
 <div class="hub-control"><label for="hubOrientation">Ориентация дисплея</label><select id="hubOrientation"><option value="0">Портрет · 128×160</option><option value="1">Альбом · 160×128</option><option value="2">Портрет перевёрнутый · 128×160</option><option value="3">Альбом перевёрнутый · 160×128</option></select></div>
 <div class="hub-control"><label for="hubSaver">Заставка</label><select id="hubSaver"><option value="0">Загрузка заставок…</option></select><small class="hub-note">Автозапуск заставки по таймеру бездействия.</small></div><div class="hub-control"><label for="hubSaverIdle">Запускать через</label><select id="hubSaverIdle"><option value="0">Отключить автозапуск</option><option value="30">30 секунд</option><option value="60">1 минута</option><option value="120">2 минуты</option><option value="300">5 минут</option><option value="600">10 минут</option><option value="1800">30 минут</option></select><button id="hubSaverStart" type="button" class="btn" onclick="startHubSaverNow()">Запустить заставку сейчас</button></div>
 <div class="hub-control"><label for="hubBrightness">Яркость подсветки: <strong id="hubBrightnessValue">85%</strong></label><input id="hubBrightness" type="range" min="1" max="100" value="85"></div>
 <div class="hub-control"><label for="hubTestFps">FPS тестового экрана: <strong id="hubTestFpsValue">20 FPS</strong></label><input id="hubTestFps" type="range" min="1" max="60" value="20"><small class="hub-note">Выбери макет «Тест TFT · FPS». Целевой и фактический FPS будут показаны на дисплее и в Serial.</small></div>
 <label class="hub-switch"><input id="hubDisplayEnabled" type="checkbox" checked> <strong>Экран включён</strong></label>
 <div class="hub-note">Заданная яркость по Matter и вебу сохранится. Физическое PWM-регулирование заработает после подключения вывода LED подсветки через транзистор/MOSFET к GPIO25. Не подключай вывод LED подсветки напрямую к GPIO25.</div>
</div></section>
<section class="card section hub-climate-card" id="hubClimateCard"><div class="section-head"><div><div class="eyebrow">CLIMATE · LIVE DATA</div><h2>Климат дома и на улице</h2></div><span class="climate-live-dot">● LIVE</span></div>
<div class="hub-climate-grid">
 <div class="climate-zone hub-sensors-card" id="hubSensorsCard"><div class="climate-zone-head"><div><div class="eyebrow">INDOOR · DHT22</div><h3>В помещении</h3></div><span id="hubSensorState">Ожидание</span></div>
  <div class="hub-live"><div class="status-item"><div class="status-label">Температура</div><div class="status-value" id="hubIndoorTemp">—</div></div><div class="status-item"><div class="status-label">Влажность</div><div class="status-value" id="hubIndoorHumidity">—</div></div></div>
 </div>
 <div class="climate-zone hub-weather-card" id="hubWeatherCard"><div class="climate-zone-head"><div><div class="eyebrow">OUTDOOR · WEATHER API</div><h3>На улице</h3></div><span id="hubWeatherState">Ожидание</span></div><div class="hub-weather-tools"><label for="hubWeatherSource">Источник погоды</label><select id="hubWeatherSource" class="field" onchange="setWeatherSource(this.value)"><option value="0">Авто · резервирование</option><option value="1">Open-Meteo</option><option value="2">wttr.in</option><option value="3">MET Norway</option></select><button class="btn btn-primary" id="hubWeatherRefresh" type="button" onclick="forceWeatherRefresh()">↻ Обновить сейчас</button></div>
  <div class="hub-live hub-weather-metrics"><div class="status-item"><div class="status-label">Температура</div><div class="status-value" id="hubOutdoor">—</div></div><div class="status-item"><div class="status-label">Ощущается</div><div class="status-value" id="hubFeelsLike">—</div></div><div class="status-item"><div class="status-label">Влажность</div><div class="status-value" id="hubOutdoorHumidity">—</div></div><div class="status-item"><div class="status-label">Давление</div><div class="status-value" id="hubPressure">—</div></div><div class="status-item"><div class="status-label">Ветер</div><div class="status-value" id="hubWind">—</div></div><div class="status-item"><div class="status-label">Облачность</div><div class="status-value" id="hubCloud">—</div></div><div class="status-item"><div class="status-label">UV-индекс</div><div class="status-value" id="hubUv">—</div></div><div class="status-item"><div class="status-label">Осадки</div><div class="status-value" id="hubRain">—</div></div></div>
 </div>
</div><div class="hub-note">В помещении — показания DHT22. На улице — расширенные текущие условия Open-Meteo. Плановое обновление каждые 5 минут. Авто учитывает доступную память: при низком heap используется wttr.in по HTTP, HTTPS-источники запускаются только при безопасном резерве.</div></section>
<section class="card section wifi-card"><div class="section-head"><h2>Wi-Fi менеджер</h2><span>NETWORK CONTROL</span></div>
<div class="wifi-current"><div class="wifi-orb">⌁</div><div class="wifi-current-text"><small>ТЕКУЩЕЕ ПОДКЛЮЧЕНИЕ</small><strong id="currentSSID">Не подключено</strong><span id="wifiSignal">Ожидание подключения</span></div><button class="btn scan-button" onclick="scanNetworks()">⌁ Сканировать сети</button></div>
<div id="scanState" class="scan-state">Нажми «Сканировать», чтобы найти доступные сети поблизости.</div><div id="networkList" class="network-list"></div>
<form class="wifi-form" method="POST" action="/wifi"><input class="field" id="ssidInput" name="ssid" placeholder="Выбери сеть или введи SSID" required><input class="field" id="wifiPassword" name="password" type="password" placeholder="Пароль выбранной сети"><button class="btn btn-primary full" type="submit">Сохранить сеть и подключиться</button></form>
<div class="pair-note">ESP32 DevKit V1 подключается к Wi-Fi 2,4 ГГц — сети 5 ГГц не поддерживаются. Для скрытой сети введи SSID вручную. При смене сети Matter-сопряжение сохраняется; если подключение не удастся, появится резервная сеть ESP-SETUP.</div></section>
<section class="card section mqtt-card"><div class="section-head"><div><div class="eyebrow">HOME ASSISTANT · MQTT</div><h2>MQTT настройки</h2></div><span id="mqttStatusBadge">НЕ НАСТРОЕН</span></div>
<div class="status-item mqtt-status-line"><div class="status-label">Состояние брокера</div><div class="status-value" id="mqttStatusText">Загрузка...</div></div>
<form id="mqttForm" class="wifi-form mqtt-form">
<label class="mqtt-enable full"><input id="mqttEnabled" name="enabled" type="checkbox" value="1"><span><strong>Включить MQTT</strong><small>Подключение к Mosquitto и автоматическое обнаружение в Home Assistant</small></span></label>
<input class="field" id="mqttHost" name="host" placeholder="IP-адрес брокера, например 192.168.1.50" autocomplete="off">
<input class="field" id="mqttPort" name="port" type="number" min="1" max="65535" value="1883" placeholder="Порт">
<input class="field" id="mqttUser" name="user" placeholder="Логин MQTT" autocomplete="username">
<input class="field" id="mqttPassword" name="password" type="password" placeholder="Пароль MQTT" autocomplete="new-password">
<input class="field full" id="mqttRoot" name="root" placeholder="Корневой топик: goodwin/GW-ESP32-001" autocomplete="off">
<label class="mqtt-enable full"><input id="mqttClearPassword" name="clear_password" type="checkbox" value="1"><span><strong>Удалить сохранённый пароль</strong><small>Используй, если брокер работает без авторизации</small></span></label>
<div class="power-actions full mqtt-actions"><button class="btn btn-primary" type="submit">Сохранить настройки</button><button class="btn" type="button" id="mqttTestButton" onclick="testMqtt()">Проверить соединение</button></div>
</form><div class="pair-note">Укажи локальный IP Home Assistant, а не внешний URL. Стандартный порт Mosquitto — 1883. Пароль хранится во flash ESP32 и никогда не выводится обратно в веб-интерфейс. Matter работает независимо от MQTT.</div></section>
<section class="card section system-monitor"><div class="section-head"><div><div class="eyebrow">LIVE TELEMETRY</div><h2>Системный монитор</h2></div><span id="sysMonitorState">LIVE · 2 СЕК</span></div><div class="system-grid">
<div class="status-item"><div class="status-label">Частота CPU</div><div class="status-value" id="sysCpu">—</div></div><div class="status-item"><div class="status-label">Температура чипа</div><div class="status-value" id="sysTemp">—</div></div><div class="status-item"><div class="status-label">Свободная Heap</div><div class="status-value" id="sysHeap">—</div></div><div class="status-item"><div class="status-label">Минимальная Heap</div><div class="status-value" id="sysMinHeap">—</div></div><div class="status-item"><div class="status-label">Крупнейший блок Heap</div><div class="status-value" id="sysLargest">—</div></div><div class="status-item"><div class="status-label">Свободная PSRAM</div><div class="status-value" id="sysPsram">—</div></div><div class="status-item"><div class="status-label">Flash</div><div class="status-value" id="sysFlash">—</div></div><div class="status-item"><div class="status-label">Wi-Fi RSSI</div><div class="status-value" id="sysRssi">—</div></div><div class="status-item"><div class="status-label">Время работы</div><div class="status-value" id="sysUptime">—</div></div><div class="status-item"><div class="status-label">TFT FPS</div><div class="status-value" id="sysFps">—</div></div><div class="status-item"><div class="status-label">Время отрисовки TFT</div><div class="status-value" id="sysTftDraw">—</div></div><div class="status-item"><div class="status-label">Режим теста</div><div class="status-value" id="sysTftPhase">—</div></div></div>
<div class="system-grid hardware-grid">
<div class="status-item"><div class="status-label">Профиль платы</div><div class="status-value" id="sysBoard">—</div></div>
<div class="status-item"><div class="status-label">Модель чипа</div><div class="status-value" id="sysChip">—</div></div>
<div class="status-item"><div class="status-label">Ревизия / ядра</div><div class="status-value" id="sysChipInfo">—</div></div>
<div class="status-item"><div class="status-label">Flash · частота / режим</div><div class="status-value" id="sysFlashSpeed">—</div></div>
<div class="status-item"><div class="status-label">Arduino-ESP32</div><div class="status-value" id="sysCore">—</div></div>
<div class="status-item"><div class="status-label">ESP-IDF</div><div class="status-value" id="sysSdk">—</div></div>
<div class="status-item"><div class="status-label">Размер прошивки</div><div class="status-value" id="sysSketch">—</div></div>
</div><div class="log-hint">Модель и ревизия определяются по ESP-чипу. Профиль платы берётся из конфигурации Arduino: точную маркировку PCB программно определить нельзя. Температура — внутренний датчик ESP32, если он поддерживается ядром.</div></section>
<section class="card section" id="serialMonitor"><div class="section-head"><div><div class="eyebrow">ON-DEMAND DIAGNOSTICS</div><h2>Журнал диагностики</h2></div><span id="logState">ВЫКЛЮЧЕН</span></div>
<div class="log-toolbar"><label class="log-toggle"><input id="logAutoScroll" type="checkbox" checked> Автопрокрутка</label><div class="log-actions"><button class="btn btn-primary" type="button" id="logStart">Запустить</button><button class="btn" type="button" id="logStop" disabled>Остановить</button><button class="btn" type="button" id="logClear">Очистить</button></div></div>
<pre class="log-terminal" id="serialLog"><span class="log-empty">Диагностика выключена. Нажми «Запустить», чтобы временно собирать логи.</span></pre>
<div class="log-hint">Сбор веб-журнала выключен по умолчанию и не занимает буфер RAM. USB Serial (115200 бод) продолжает работать независимо. Включай сбор только на время диагностики.</div></section>
<section class="card section help-card"><div class="section-head"><h2>Инструкция и функции</h2><span>HELP CENTER</span></div>
<div class="help">
<details open><summary>Быстрый старт и подключение к Wi-Fi</summary><div class="help-body">
<ol><li>Подай питание на ESP32 и дождись запуска.</li><li>Если сохранённая сеть недоступна, подключись телефоном к Wi-Fi <strong>ESP-SETUP</strong>, пароль <strong>esp32setup</strong>.</li><li>Открой в браузере <strong>http://192.168.4.1</strong>.</li><li>Введи имя и пароль своей сети Wi-Fi и нажми «Сохранить и перезапустить».</li><li>После подключения открой веб-панель по IP устройства или адресу <strong>http://goodwin-light.local</strong>.</li></ol>
<p>В блоке «Wi-Fi менеджер» нажми «Сканировать», выбери найденную сеть, введи пароль и сохрани настройки. Текущая сеть и уровень сигнала отображаются над списком. ESP32 DevKit V1 поддерживает только Wi-Fi 2,4 ГГц; сети 5 ГГц не появятся. Скрытую сеть можно указать вручную.</p>
<p>Если связь с роутером пропадёт уже после настройки, устройство будет повторять подключение и поднимет резервную точку ESP-SETUP. Matter-сопряжение при обычной потере Wi-Fi не сбрасывается.</p>
</div></details>
<details><summary>Яркость, управление светом и 36 эффектов</summary><div class="help-body"><p><strong>Включить / Выключить</strong> — управляет Matter Dimmable Light и светодиодом GPIO2. Ползунок яркости задаёт общий уровень для всех эффектов.</p><div class="help-grid">
<div class="help-box"><b>Постоянный свет</b><p>Непрерывное свечение</p></div>
<div class="help-box"><b>Медленный импульс</b><p>Длинный цикл включения и паузы</p></div>
<div class="help-box"><b>Быстрое мигание</b><p>Равномерные короткие вспышки</p></div>
<div class="help-box"><b>Пульсация</b><p>Короткая вспышка с длинной паузой</p></div>
<div class="help-box"><b>Маяк</b><p>Редкий сигнальный импульс</p></div>
<div class="help-box"><b>Двойная вспышка</b><p>Два импульса подряд</p></div>
<div class="help-box"><b>Тройная вспышка</b><p>Три импульса подряд</p></div>
<div class="help-box"><b>Стробоскоп 5 Гц</b><p>Пять циклов в секунду</p></div>
<div class="help-box"><b>Стробоскоп 8 Гц</b><p>Восемь циклов в секунду</p></div>
<div class="help-box"><b>Стробоскоп 12 Гц</b><p>Двенадцать циклов в секунду</p></div>
<div class="help-box"><b>Сердцебиение</b><p>Двойной ритмичный импульс</p></div>
<div class="help-box"><b>SOS</b><p>Световой сигнал азбукой Морзе</p></div>
<div class="help-box"><b>Тревога</b><p>Повторяющийся тревожный сигнал</p></div>
<div class="help-box"><b>Свеча</b><p>Неровное мерцание</p></div>
<div class="help-box"><b>Случайный</b><p>Случайные интервалы и состояния</p></div>
<div class="help-box"><b>Маяк дальний</b><p>Один яркий сигнал и длинная пауза</p></div>
<div class="help-box"><b>Маяк двойной</b><p>Две группы сигнальных импульсов</p></div>
<div class="help-box"><b>Метроном</b><p>Равномерный ритм с акцентом</p></div>
<div class="help-box"><b>Сканер</b><p>Серия коротких импульсов с возвратом</p></div>
<div class="help-box"><b>Пульс медленный</b><p>Спокойный редкий пульс</p></div>
<div class="help-box"><b>Пульс быстрый</b><p>Ускоренный двойной пульс</p></div>
<div class="help-box"><b>Уведомление</b><p>Короткий двойной сигнал</p></div>
<div class="help-box"><b>Входящий сигнал</b><p>Три коротких импульса и пауза</p></div>
<div class="help-box"><b>Выходящий сигнал</b><p>Длинный импульс и два коротких</p></div>
<div class="help-box"><b>Код Морзе: E</b><p>Один короткий импульс</p></div>
<div class="help-box"><b>Код Морзе: T</b><p>Один длинный импульс</p></div>
<div class="help-box"><b>Код Морзе: OK</b><p>Сигнал OK азбукой Морзе</p></div>
<div class="help-box"><b>Четыре вспышки</b><p>Четыре коротких импульса</p></div>
<div class="help-box"><b>Пять вспышек</b><p>Пять коротких импульсов</p></div>
<div class="help-box"><b>Серия 3+1</b><p>Три быстрых и один длинный</p></div>
<div class="help-box"><b>Серия 1+3</b><p>Один длинный и три быстрых</p></div>
<div class="help-box"><b>Ритм сирены</b><p>Чередование коротких и длинных сигналов</p></div>
<div class="help-box"><b>Костёр</b><p>Живое нерегулярное мерцание</p></div>
<div class="help-box"><b>Светлячок</b><p>Редкие одиночные вспышки</p></div>
<div class="help-box"><b>Звёздный дождь</b><p>Нерегулярные короткие вспышки</p></div>
<div class="help-box"><b>Тихий режим</b><p>Очень редкие мягкие сигналы</p></div>
</div>
<p class="help-danger"><strong>Внимание:</strong> стробоскопические режимы могут провоцировать приступы у людей с фоточувствительной эпилепсией. Не используйте их рядом с такими людьми.</p></div></details>
<details><summary>Matter и голосовое управление</summary><div class="help-body"><ul><li>Устройство объявляется как стандартная категория <strong>Matter Dimmable Light</strong> с кластерами On/Off и Level Control.</li><li>Сопряжение выполняется QR-кодом или ручным кодом в совместимом приложении умного дома.</li><li>Matter передаёт состояние On/Off и яркость. Команда включения/выключения переключает постоянный свет; команда яркости меняет общий уровень, не прерывая выбранный локальный эффект.</li><li>При команде включения/выключения из Matter локальный эффект сбрасывается на постоянный свет.</li><li>Выбор эффекта в этой веб-панели включает устройство, но не добавляет новые типы функций в Matter: Matter предоставляет включение, выключение и яркость, а эффекты остаются локальными.</li><li>Сопряжение хранится отдельно от Wi-Fi пароля. Смена Wi-Fi не должна требовать повторного сопряжения.</li></ul><p>Если QR не отображается, проверь ручной код. Для генерации QR в браузере используется внешняя библиотека CDN, поэтому для неё нужен интернет.</p></div></details>
<details><summary>Кнопка BOOT: управление и сброс</summary><div class="help-body"><ul><li><strong>Короткое нажатие:</strong> переключить на следующий световой эффект.</li><li><strong>Удержание 5–10 секунд и отпускание:</strong> удалить только сохранённые Wi-Fi настройки. Matter Fabric сохраняется. После перезапуска появится ESP-SETUP.</li><li><strong>Удержание 10 секунд или дольше и отпускание:</strong> полный заводской сброс — Wi-Fi настройки и Matter-сопряжение будут удалены.</li></ul><p>Отсчёт длительности производится до отпускания кнопки. Для сброса Wi-Fi отпусти кнопку до достижения 10 секунд.</p></div></details>
<details><summary>Сеть, адрес устройства и OTA</summary><div class="help-body"><ul><li><strong>IP-адрес:</strong> текущий адрес ESP32 в локальной сети.</li><li><strong>goodwin-light.local:</strong> локальное имя через mDNS; поддержка зависит от устройства, с которого открывается страница.</li><li><strong>ESP-SETUP:</strong> резервная точка доступа для первичной настройки и восстановления.</li><li><strong>OTA:</strong> обновление прошивки по Wi-Fi с помощью Arduino IDE; доступно только после установки собственного пароля OTA в скетче.</li><li><strong>Локальное управление:</strong> панель работает в локальной сети; Matter не требует облачного сервера.</li></ul></div></details>
<details><summary>Индикаторы и диагностика</summary><div class="help-body"><ul><li>Красный светодиод питания на большинстве DevKit V1 аппаратный и не управляется прошивкой.</li><li>GPIO2 — управляемый светодиод, который используется как световой выход и для эффектов.</li><li>Статус Wi-Fi, Matter, сопряжения и текущего эффекта обновляется автоматически.</li><li>Serial Monitor: скорость <strong>115200</strong>. Логи имеют метки BOOT, WIFI, MATTER, BUTTON, EFFECT, WEB, RESET, STATUS и ERROR.</li><li>Если устройство не открывается по имени, используй IP-адрес из роутера.</li></ul></div></details>
</div></section>
<section class="card section maintenance"><div class="section-head"><h2>Обслуживание</h2><span>DEVICE</span></div><p class="pair-note">Сброс Wi-Fi оставляет Matter-сопряжение. Полный сброс удаляет и Wi-Fi, и Matter.</p><div class="power-actions"><button class="btn" onclick="resetWiFi()">Сбросить только Wi-Fi</button><button class="btn btn-danger" onclick="resetDevice()">Полный заводской сброс</button></div></section>
<div class="footer">GOODWIN SMART HOME · LOCAL CONTROL</div></div><div class="toast" id="toast">Готово</div>
<script>
const effects=[
  ["☀","Постоянный свет","Непрерывное свечение"],
  ["◉","Медленный импульс","Длинный цикл включения и паузы"],
  ["ϟ","Быстрое мигание","Равномерные короткие вспышки"],
  ["♥","Пульсация","Короткая вспышка с длинной паузой"],
  ["◈","Маяк","Редкий сигнальный импульс"],
  ["✦","Двойная вспышка","Два импульса подряд"],
  ["✧","Тройная вспышка","Три импульса подряд"],
  ["⚡","Стробоскоп 5 Гц","Пять циклов в секунду"],
  ["⚡","Стробоскоп 8 Гц","Восемь циклов в секунду"],
  ["⚡","Стробоскоп 12 Гц","Двенадцать циклов в секунду"],
  ["♡","Сердцебиение","Двойной ритмичный импульс"],
  ["⌁","SOS","Световой сигнал азбукой Морзе"],
  ["◉","Тревога","Повторяющийся тревожный сигнал"],
  ["♨","Свеча","Неровное мерцание"],
  ["✳","Случайный","Случайные интервалы и состояния"],
  ["◉","Маяк дальний","Один яркий сигнал и длинная пауза"],
  ["◎","Маяк двойной","Две группы сигнальных импульсов"],
  ["⌁","Метроном","Равномерный ритм с акцентом"],
  ["▥","Сканер","Серия коротких импульсов с возвратом"],
  ["♡","Пульс медленный","Спокойный редкий пульс"],
  ["♥","Пульс быстрый","Ускоренный двойной пульс"],
  ["✉","Уведомление","Короткий двойной сигнал"],
  ["↗","Входящий сигнал","Три коротких импульса и пауза"],
  ["↘","Выходящий сигнал","Длинный импульс и два коротких"],
  ["·","Код Морзе: E","Один короткий импульс"],
  ["—","Код Морзе: T","Один длинный импульс"],
  ["✓","Код Морзе: OK","Сигнал OK азбукой Морзе"],
  ["✣","Четыре вспышки","Четыре коротких импульса"],
  ["✥","Пять вспышек","Пять коротких импульсов"],
  ["⚑","Серия 3+1","Три быстрых и один длинный"],
  ["⚐","Серия 1+3","Один длинный и три быстрых"],
  ["🚨","Ритм сирены","Чередование коротких и длинных сигналов"],
  ["🔥","Костёр","Живое нерегулярное мерцание"],
  ["✦","Светлячок","Редкие одиночные вспышки"],
  ["✧","Звёздный дождь","Нерегулярные короткие вспышки"],
  ["☾","Тихий режим","Очень редкие мягкие сигналы"]
];
let currentEffect=0,currentCode="",updating=false;
const effectCategories = [
  "steady",
  ...Array(13).fill("rhythm"),
  "ambient",
  "signal","signal","rhythm","signal","rhythm","rhythm","signal","signal","signal","signal","signal","signal","signal","signal","signal","signal","signal",
  "ambient","ambient","ambient","ambient"
];
let activeEffectFilter="all";
function effectMatches(item,id){
  const q=(document.getElementById("effectSearch")?.value||"").trim().toLocaleLowerCase("ru");
  const category=effectCategories[id]||"signal";
  const categoryOK=activeEffectFilter==="all"||category===activeEffectFilter;
  const textOK=!q||(item.join(" ").toLocaleLowerCase("ru").includes(q));
  return categoryOK&&textOK;
}
function renderEffects(activeId){
  const grid=document.getElementById("effectsGrid");
  const visible=effects.map((item,id)=>({item,id})).filter(x=>effectMatches(x.item,x.id));
  grid.innerHTML=visible.map(({item,id})=>`<button class="effect ${id===activeId?"active":""}" id="effect-${id}" onclick="selectEffect(${id})" aria-label="${item[1]}: ${item[2]}"><span class="effect-icon">${item[0]}</span><span class="effect-name">${item[1]}</span><span class="effect-description">${item[2]}</span></button>`).join("");
  document.getElementById("effectCounter").textContent=`${visible.length} ИЗ ${effects.length}`;
  if(!visible.length)grid.innerHTML='<div class="pair-note">Ничего не найдено. Измени запрос или категорию.</div>';
}
function markActiveEffect(id){currentEffect=id;renderEffects(id)}
function toast(message){const el=document.getElementById("toast");el.textContent=message;el.classList.add("show");setTimeout(()=>el.classList.remove("show"),1900)}
async function request(url,options={}){const response=await fetch(url,{cache:"no-store",...options});if(!response.ok)throw new Error("HTTP "+response.status);return response}
async function selectEffect(id){if(updating||id<0||id>=effects.length)return;updating=true;try{await request("/effect?id="+id);markActiveEffect(id);await updateStatus()}catch(e){toast("Ошибка управления устройством")}finally{updating=false}}
async function setPower(state){try{await request(state?"/on":"/off");await updateStatus();toast(state?"Свет включён":"Свет выключен")}catch(e){toast("Нет связи с устройством")}}

let scanTimer=null;
async function scanNetworks(){const state=document.getElementById("scanState"),list=document.getElementById("networkList");state.textContent="Сканирование эфира…";list.innerHTML="";try{await request("/scan");if(scanTimer)clearInterval(scanTimer);scanTimer=setInterval(fetchNetworks,1200);fetchNetworks()}catch(e){state.textContent="Не удалось запустить сканирование";toast("Ошибка сканирования Wi-Fi")}}
async function fetchNetworks(){try{const r=await fetch("/scan-results",{cache:"no-store"});const d=await r.json();if(d.scanning){document.getElementById("scanState").textContent="Ищем сети поблизости…";return}clearInterval(scanTimer);scanTimer=null;const list=document.getElementById("networkList");list.innerHTML="";if(!d.networks||!d.networks.length){document.getElementById("scanState").textContent="Сети не найдены. Можно ввести SSID вручную.";return}document.getElementById("scanState").textContent="Найдено сетей: "+d.networks.length+". Выбери сеть для подключения.";d.networks.forEach(n=>{const b=document.createElement("button");b.type="button";b.className="network-item";b.innerHTML=`<span class="net-lock">${n.secure?"▣":"◉"}</span><span class="net-name"></span><span class="net-meta">${n.rssi} dBm · CH ${n.channel}</span>`;b.querySelector(".net-name").textContent=n.ssid||"Скрытая сеть";if(n.ssid&&n.ssid===document.getElementById("currentSSID").textContent){b.classList.add("current");b.querySelector(".net-meta").textContent+=" · ТЕКУЩАЯ";}b.onclick=()=>{document.getElementById("ssidInput").value=n.ssid;document.querySelectorAll(".network-item").forEach(x=>x.classList.remove("selected"));b.classList.add("selected");document.getElementById("wifiPassword").focus()};list.appendChild(b)})}catch(e){document.getElementById("scanState").textContent="Ошибка получения списка сетей"}}
async function copyCode(){if(!currentCode||currentCode==="—"){toast("Код пока недоступен");return}try{if(navigator.clipboard&&window.isSecureContext){await navigator.clipboard.writeText(currentCode)}else{const el=document.createElement("textarea");el.value=currentCode;el.style.position="fixed";el.style.opacity="0";document.body.appendChild(el);el.select();const ok=document.execCommand("copy");document.body.removeChild(el);if(!ok)throw new Error("Copy failed")}toast("Код сопряжения скопирован")}catch(e){toast("Не удалось скопировать код")}}
async function resetWiFi(){if(!confirm("Удалить только Wi-Fi настройки? Matter-сопряжение сохранится."))return;try{await request("/wifi-reset",{method:"POST"});toast("Wi-Fi настройки сбрасываются")}catch(e){toast("Команда отправлена")}}
async function resetDevice(){if(!confirm("Полностью сбросить устройство? Будут удалены Wi-Fi настройки и Matter-сопряжение."))return;try{await request("/reset");toast("Устройство сбрасывается")}catch(e){toast("Команда отправлена")}}
let statusFetchInProgress=false;
let brightnessDragging=false,brightnessPending=false,brightnessUiEpoch=0;
async function updateStatus(){if(statusFetchInProgress)return;const requestBrightnessEpoch=brightnessUiEpoch;statusFetchInProgress=true;try{const response=await fetch("/api",{cache:"no-store"});if(!response.ok)throw new Error("API");const d=await response.json();document.getElementById("lightState").textContent=d.on?"Свет включён":"Свет выключен";document.getElementById("lightDescription").textContent=d.effectName;document.getElementById("heroIcon").classList.toggle("active",d.on);if(!brightnessDragging&&!brightnessPending&&requestBrightnessEpoch===brightnessUiEpoch){brightnessSlider.value=d.brightness||80;document.getElementById("brightnessValue").textContent=(d.brightness||80)+"%";}if(!speedDragging){speedSlider.value=d.speed||100;document.getElementById("speedValue").textContent=(d.speed||100)+"%";}document.getElementById("wifiStatus").textContent=d.currentSSID||d.wifi;document.getElementById("currentSSID").textContent=d.currentSSID||"Не подключено";document.getElementById("wifiSignal").textContent=d.rssi>-127?`Сигнал ${d.rssi} dBm · ${d.wifi}`:d.wifi;document.getElementById("ipStatus").textContent=d.ip;document.getElementById("matterStatus").textContent=d.matter;document.getElementById("commissionStatus").textContent=d.commissioned?"Сопряжено":"Ожидает сопряжения";const mt=document.getElementById("mqttStatusText"),mb=document.getElementById("mqttStatusBadge");if(mt&&mb){mt.textContent=d.mqttStatus||"Не настроен";mb.textContent=d.mqttConnected?"ПОДКЛЮЧЕНО":(d.mqttEnabled?"НЕТ СВЯЗИ":"ВЫКЛЮЧЕНО");mb.className=d.mqttConnected?"online":(d.mqttEnabled?"error":"");}document.getElementById("connectionText").textContent="ONLINE";document.getElementById("connectionDot").style.background="#36d9a0";currentCode=d.code||"";document.getElementById("pairCode").textContent=currentCode||"Недоступен";if(d.effectId!==currentEffect)markActiveEffect(d.effectId);const qr=document.getElementById("qrcode");if(d.qr&&window.QRCode&&qr.dataset.value!==d.qr){qr.innerHTML="";new QRCode(qr,{text:d.qr,width:190,height:190,correctLevel:QRCode.CorrectLevel.M});qr.dataset.value=d.qr}}catch(e){document.getElementById("connectionText").textContent="OFFLINE";document.getElementById("connectionDot").style.background="#ff647e"}finally{statusFetchInProgress=false}}
// Theme preference: auto follows the operating-system appearance.
const themeButtons={auto:document.getElementById("themeAuto"),light:document.getElementById("themeLight"),dark:document.getElementById("themeDark")};
let themeMode=localStorage.getItem("gw-theme")||"auto";
function applyTheme(){const effective=themeMode==="auto"?(window.matchMedia&&window.matchMedia("(prefers-color-scheme: light)").matches?"light":"dark"):themeMode;document.body.dataset.theme=effective;Object.entries(themeButtons).forEach(([k,b])=>b.classList.toggle("active",k===themeMode));const meta=document.querySelector('meta[name="theme-color"]');if(meta)meta.content=effective==="light"?"#edf2fa":"#080b14";}
Object.entries(themeButtons).forEach(([mode,button])=>button.addEventListener("click",()=>{themeMode=mode;localStorage.setItem("gw-theme",mode);applyTheme()}));
if(window.matchMedia){const media=window.matchMedia("(prefers-color-scheme: light)");if(media.addEventListener)media.addEventListener("change",()=>{if(themeMode==="auto")applyTheme()});}
applyTheme();
let speedDragging=false;
const speedSlider=document.getElementById("speedSlider");
speedSlider.addEventListener("input",()=>{speedDragging=true;document.getElementById("speedValue").textContent=speedSlider.value+"%";});
speedSlider.addEventListener("change",async()=>{speedDragging=false;try{await request("/speed?value="+speedSlider.value);toast("Скорость: "+speedSlider.value+"%");await updateStatus()}catch(e){toast("Не удалось изменить скорость")}});
const brightnessSlider=document.getElementById("brightnessSlider");
brightnessSlider.addEventListener("input",()=>{brightnessDragging=true;brightnessUiEpoch++;document.getElementById("brightnessValue").textContent=brightnessSlider.value+"%";});
brightnessSlider.addEventListener("change",async()=>{const commandEpoch=++brightnessUiEpoch;const requested=Number(brightnessSlider.value);brightnessDragging=false;brightnessPending=true;try{await request("/brightness?value="+requested);if(commandEpoch===brightnessUiEpoch){brightnessPending=false;brightnessSlider.value=String(requested);document.getElementById("brightnessValue").textContent=requested+"%";}toast("Яркость установлена: "+requested+"%");await updateStatus()}catch(e){if(commandEpoch===brightnessUiEpoch)brightnessPending=false;toast("Не удалось изменить яркость");await updateStatus()}});

// Web diagnostics are opt-in: no polling and no RAM ring-buffer until started.
let logEnabled=false,logPaused=false,logLastText="";
async function refreshSerialLog(){if(!logEnabled||logPaused||!document.querySelector('[data-panel="system"].active'))return;try{const r=await fetch("/logs",{cache:"no-store"});if(!r.ok)throw new Error("HTTP "+r.status);const t=await r.text();if(t!==logLastText){logLastText=t;const box=document.getElementById("serialLog");box.textContent=t||"Ожидание сообщений…";if(document.getElementById("logAutoScroll").checked)box.scrollTop=box.scrollHeight;}document.getElementById("logState").textContent="СБОР · LIVE";}catch(e){document.getElementById("logState").textContent="НЕТ СВЯЗИ"}}
document.getElementById("logStart").addEventListener("click",async()=>{try{await request("/logs/start",{method:"POST"});logEnabled=true;logPaused=false;logLastText="";document.getElementById("logStart").disabled=true;document.getElementById("logStop").disabled=false;document.getElementById("serialLog").textContent="Сбор запущен…";document.getElementById("logState").textContent="СБОР · LIVE";refreshSerialLog();}catch(e){toast("Не удалось запустить диагностику")}});
document.getElementById("logStop").addEventListener("click",async()=>{try{await request("/logs/stop",{method:"POST"});logEnabled=false;document.getElementById("logStart").disabled=false;document.getElementById("logStop").disabled=true;document.getElementById("logState").textContent="ОСТАНОВЛЕНА";document.getElementById("serialLog").textContent=logLastText||"Сбор остановлен.";}catch(e){toast("Не удалось остановить диагностику")}});
document.getElementById("logClear").addEventListener("click",async()=>{try{await request("/logs/clear",{method:"POST"});logLastText="";document.getElementById("serialLog").textContent=logEnabled?"Буфер очищен. Сбор продолжается…":"Буфер очищен. Диагностика выключена.";}catch(e){toast("Не удалось очистить журнал")}});
setInterval(refreshSerialLog,4000);
async function loadMqttSettings(){try{const r=await request("/mqtt/config");const d=await r.json();document.getElementById("mqttEnabled").checked=!!d.enabled;document.getElementById("mqttHost").value=d.host||"";document.getElementById("mqttPort").value=d.port||1883;document.getElementById("mqttUser").value=d.user||"";document.getElementById("mqttRoot").value=d.root||"goodwin/GW-ESP32-001";document.getElementById("mqttPassword").placeholder=d.passwordSet?"Пароль сохранён · введите новый для замены":"Пароль MQTT";}catch(e){toast("Не удалось загрузить MQTT настройки")}}
async function saveMqttForm(showMessage=true){const f=document.getElementById("mqttForm"),body=new URLSearchParams();for(const [k,v] of new FormData(f).entries())body.append(k,v);await request("/mqtt/save",{method:"POST",headers:{"Content-Type":"application/x-www-form-urlencoded"},body});document.getElementById("mqttPassword").value="";document.getElementById("mqttClearPassword").checked=false;await loadMqttSettings();if(showMessage)toast("MQTT настройки сохранены");await updateStatus()}
document.getElementById("mqttForm").addEventListener("submit",async e=>{e.preventDefault();try{await saveMqttForm(true)}catch(err){toast("Не удалось сохранить MQTT настройки: "+err.message)}});
async function testMqtt(){const b=document.getElementById("mqttTestButton");b.disabled=true;b.textContent="Проверяем…";try{await saveMqttForm(false);const r=await fetch("/mqtt/test",{method:"POST",cache:"no-store"});const d=await r.json();toast(d.ok?"MQTT: соединение установлено":"MQTT: "+(d.message||"ошибка подключения"));await updateStatus()}catch(e){toast("MQTT: "+(e.message||"ошибка проверки"))}finally{b.disabled=false;b.textContent="Проверить соединение"}}
loadMqttSettings();
renderEffects(0);
document.getElementById("effectSearch").addEventListener("input",()=>renderEffects(currentEffect));
document.querySelectorAll(".filter-chip").forEach(button=>button.addEventListener("click",()=>{activeEffectFilter=button.dataset.filter;document.querySelectorAll(".filter-chip").forEach(x=>x.classList.toggle("active",x===button));renderEffects(currentEffect)}));
document.querySelectorAll(".help details").forEach(item=>item.addEventListener("toggle",()=>{if(item.open){document.querySelectorAll(".help details").forEach(other=>{if(other!==item&&other.open)other.open=false;});}}));
updateStatus();setInterval(updateStatus,2000);
</script>
<script>/* qrcodejs 1.0.0 — MIT License, Copyright (c) 2012 davidshimjs. Embedded for offline/captive-portal operation. */var QRCode;!function(){function a(a){this.mode=c.MODE_8BIT_BYTE,this.data=a,this.parsedData=[];for(var b=[],d=0,e=this.data.length;e>d;d++){var f=this.data.charCodeAt(d);f>65536?(b[0]=240|(1835008&f)>>>18,b[1]=128|(258048&f)>>>12,b[2]=128|(4032&f)>>>6,b[3]=128|63&f):f>2048?(b[0]=224|(61440&f)>>>12,b[1]=128|(4032&f)>>>6,b[2]=128|63&f):f>128?(b[0]=192|(1984&f)>>>6,b[1]=128|63&f):b[0]=f,this.parsedData=this.parsedData.concat(b)}this.parsedData.length!=this.data.length&&(this.parsedData.unshift(191),this.parsedData.unshift(187),this.parsedData.unshift(239))}function b(a,b){this.typeNumber=a,this.errorCorrectLevel=b,this.modules=null,this.moduleCount=0,this.dataCache=null,this.dataList=[]}function i(a,b){if(void 0==a.length)throw new Error(a.length+"/"+b);for(var c=0;c<a.length&&0==a[c];)c++;this.num=new Array(a.length-c+b);for(var d=0;d<a.length-c;d++)this.num[d]=a[d+c]}function j(a,b){this.totalCount=a,this.dataCount=b}function k(){this.buffer=[],this.length=0}function m(){return"undefined"!=typeof CanvasRenderingContext2D}function n(){var a=!1,b=navigator.userAgent;return/android/i.test(b)&&(a=!0,aMat=b.toString().match(/android ([0-9]\.[0-9])/i),aMat&&aMat[1]&&(a=parseFloat(aMat[1]))),a}function r(a,b){for(var c=1,e=s(a),f=0,g=l.length;g>=f;f++){var h=0;switch(b){case d.L:h=l[f][0];break;case d.M:h=l[f][1];break;case d.Q:h=l[f][2];break;case d.H:h=l[f][3]}if(h>=e)break;c++}if(c>l.length)throw new Error("Too long data");return c}function s(a){var b=encodeURI(a).toString().replace(/\%[0-9a-fA-F]{2}/g,"a");return b.length+(b.length!=a?3:0)}a.prototype={getLength:function(){return this.parsedData.length},write:function(a){for(var b=0,c=this.parsedData.length;c>b;b++)a.put(this.parsedData[b],8)}},b.prototype={addData:function(b){var c=new a(b);this.dataList.push(c),this.dataCache=null},isDark:function(a,b){if(0>a||this.moduleCount<=a||0>b||this.moduleCount<=b)throw new Error(a+","+b);return this.modules[a][b]},getModuleCount:function(){return this.moduleCount},make:function(){this.makeImpl(!1,this.getBestMaskPattern())},makeImpl:function(a,c){this.moduleCount=4*this.typeNumber+17,this.modules=new Array(this.moduleCount);for(var d=0;d<this.moduleCount;d++){this.modules[d]=new Array(this.moduleCount);for(var e=0;e<this.moduleCount;e++)this.modules[d][e]=null}this.setupPositionProbePattern(0,0),this.setupPositionProbePattern(this.moduleCount-7,0),this.setupPositionProbePattern(0,this.moduleCount-7),this.setupPositionAdjustPattern(),this.setupTimingPattern(),this.setupTypeInfo(a,c),this.typeNumber>=7&&this.setupTypeNumber(a),null==this.dataCache&&(this.dataCache=b.createData(this.typeNumber,this.errorCorrectLevel,this.dataList)),this.mapData(this.dataCache,c)},setupPositionProbePattern:function(a,b){for(var c=-1;7>=c;c++)if(!(-1>=a+c||this.moduleCount<=a+c))for(var d=-1;7>=d;d++)-1>=b+d||this.moduleCount<=b+d||(this.modules[a+c][b+d]=c>=0&&6>=c&&(0==d||6==d)||d>=0&&6>=d&&(0==c||6==c)||c>=2&&4>=c&&d>=2&&4>=d?!0:!1)},getBestMaskPattern:function(){for(var a=0,b=0,c=0;8>c;c++){this.makeImpl(!0,c);var d=f.getLostPoint(this);(0==c||a>d)&&(a=d,b=c)}return b},createMovieClip:function(a,b,c){var d=a.createEmptyMovieClip(b,c),e=1;this.make();for(var f=0;f<this.modules.length;f++)for(var g=f*e,h=0;h<this.modules[f].length;h++){var i=h*e,j=this.modules[f][h];j&&(d.beginFill(0,100),d.moveTo(i,g),d.lineTo(i+e,g),d.lineTo(i+e,g+e),d.lineTo(i,g+e),d.endFill())}return d},setupTimingPattern:function(){for(var a=8;a<this.moduleCount-8;a++)null==this.modules[a][6]&&(this.modules[a][6]=0==a%2);for(var b=8;b<this.moduleCount-8;b++)null==this.modules[6][b]&&(this.modules[6][b]=0==b%2)},setupPositionAdjustPattern:function(){for(var a=f.getPatternPosition(this.typeNumber),b=0;b<a.length;b++)for(var c=0;c<a.length;c++){var d=a[b],e=a[c];if(null==this.modules[d][e])for(var g=-2;2>=g;g++)for(var h=-2;2>=h;h++)this.modules[d+g][e+h]=-2==g||2==g||-2==h||2==h||0==g&&0==h?!0:!1}},setupTypeNumber:function(a){for(var b=f.getBCHTypeNumber(this.typeNumber),c=0;18>c;c++){var d=!a&&1==(1&b>>c);this.modules[Math.floor(c/3)][c%3+this.moduleCount-8-3]=d}for(var c=0;18>c;c++){var d=!a&&1==(1&b>>c);this.modules[c%3+this.moduleCount-8-3][Math.floor(c/3)]=d}},setupTypeInfo:function(a,b){for(var c=this.errorCorrectLevel<<3|b,d=f.getBCHTypeInfo(c),e=0;15>e;e++){var g=!a&&1==(1&d>>e);6>e?this.modules[e][8]=g:8>e?this.modules[e+1][8]=g:this.modules[this.moduleCount-15+e][8]=g}for(var e=0;15>e;e++){var g=!a&&1==(1&d>>e);8>e?this.modules[8][this.moduleCount-e-1]=g:9>e?this.modules[8][15-e-1+1]=g:this.modules[8][15-e-1]=g}this.modules[this.moduleCount-8][8]=!a},mapData:function(a,b){for(var c=-1,d=this.moduleCount-1,e=7,g=0,h=this.moduleCount-1;h>0;h-=2)for(6==h&&h--;;){for(var i=0;2>i;i++)if(null==this.modules[d][h-i]){var j=!1;g<a.length&&(j=1==(1&a[g]>>>e));var k=f.getMask(b,d,h-i);k&&(j=!j),this.modules[d][h-i]=j,e--,-1==e&&(g++,e=7)}if(d+=c,0>d||this.moduleCount<=d){d-=c,c=-c;break}}}},b.PAD0=236,b.PAD1=17,b.createData=function(a,c,d){for(var e=j.getRSBlocks(a,c),g=new k,h=0;h<d.length;h++){var i=d[h];g.put(i.mode,4),g.put(i.getLength(),f.getLengthInBits(i.mode,a)),i.write(g)}for(var l=0,h=0;h<e.length;h++)l+=e[h].dataCount;if(g.getLengthInBits()>8*l)throw new Error("code length overflow. ("+g.getLengthInBits()+">"+8*l+")");for(g.getLengthInBits()+4<=8*l&&g.put(0,4);0!=g.getLengthInBits()%8;)g.putBit(!1);for(;;){if(g.getLengthInBits()>=8*l)break;if(g.put(b.PAD0,8),g.getLengthInBits()>=8*l)break;g.put(b.PAD1,8)}return b.createBytes(g,e)},b.createBytes=function(a,b){for(var c=0,d=0,e=0,g=new Array(b.length),h=new Array(b.length),j=0;j<b.length;j++){var k=b[j].dataCount,l=b[j].totalCount-k;d=Math.max(d,k),e=Math.max(e,l),g[j]=new Array(k);for(var m=0;m<g[j].length;m++)g[j][m]=255&a.buffer[m+c];c+=k;var n=f.getErrorCorrectPolynomial(l),o=new i(g[j],n.getLength()-1),p=o.mod(n);h[j]=new Array(n.getLength()-1);for(var m=0;m<h[j].length;m++){var q=m+p.getLength()-h[j].length;h[j][m]=q>=0?p.get(q):0}}for(var r=0,m=0;m<b.length;m++)r+=b[m].totalCount;for(var s=new Array(r),t=0,m=0;d>m;m++)for(var j=0;j<b.length;j++)m<g[j].length&&(s[t++]=g[j][m]);for(var m=0;e>m;m++)for(var j=0;j<b.length;j++)m<h[j].length&&(s[t++]=h[j][m]);return s};for(var c={MODE_NUMBER:1,MODE_ALPHA_NUM:2,MODE_8BIT_BYTE:4,MODE_KANJI:8},d={L:1,M:0,Q:3,H:2},e={PATTERN000:0,PATTERN001:1,PATTERN010:2,PATTERN011:3,PATTERN100:4,PATTERN101:5,PATTERN110:6,PATTERN111:7},f={PATTERN_POSITION_TABLE:[[],[6,18],[6,22],[6,26],[6,30],[6,34],[6,22,38],[6,24,42],[6,26,46],[6,28,50],[6,30,54],[6,32,58],[6,34,62],[6,26,46,66],[6,26,48,70],[6,26,50,74],[6,30,54,78],[6,30,56,82],[6,30,58,86],[6,34,62,90],[6,28,50,72,94],[6,26,50,74,98],[6,30,54,78,102],[6,28,54,80,106],[6,32,58,84,110],[6,30,58,86,114],[6,34,62,90,118],[6,26,50,74,98,122],[6,30,54,78,102,126],[6,26,52,78,104,130],[6,30,56,82,108,134],[6,34,60,86,112,138],[6,30,58,86,114,142],[6,34,62,90,118,146],[6,30,54,78,102,126,150],[6,24,50,76,102,128,154],[6,28,54,80,106,132,158],[6,32,58,84,110,136,162],[6,26,54,82,110,138,166],[6,30,58,86,114,142,170]],G15:1335,G18:7973,G15_MASK:21522,getBCHTypeInfo:function(a){for(var b=a<<10;f.getBCHDigit(b)-f.getBCHDigit(f.G15)>=0;)b^=f.G15<<f.getBCHDigit(b)-f.getBCHDigit(f.G15);return(a<<10|b)^f.G15_MASK},getBCHTypeNumber:function(a){for(var b=a<<12;f.getBCHDigit(b)-f.getBCHDigit(f.G18)>=0;)b^=f.G18<<f.getBCHDigit(b)-f.getBCHDigit(f.G18);return a<<12|b},getBCHDigit:function(a){for(var b=0;0!=a;)b++,a>>>=1;return b},getPatternPosition:function(a){return f.PATTERN_POSITION_TABLE[a-1]},getMask:function(a,b,c){switch(a){case e.PATTERN000:return 0==(b+c)%2;case e.PATTERN001:return 0==b%2;case e.PATTERN010:return 0==c%3;case e.PATTERN011:return 0==(b+c)%3;case e.PATTERN100:return 0==(Math.floor(b/2)+Math.floor(c/3))%2;case e.PATTERN101:return 0==b*c%2+b*c%3;case e.PATTERN110:return 0==(b*c%2+b*c%3)%2;case e.PATTERN111:return 0==(b*c%3+(b+c)%2)%2;default:throw new Error("bad maskPattern:"+a)}},getErrorCorrectPolynomial:function(a){for(var b=new i([1],0),c=0;a>c;c++)b=b.multiply(new i([1,g.gexp(c)],0));return b},getLengthInBits:function(a,b){if(b>=1&&10>b)switch(a){case c.MODE_NUMBER:return 10;case c.MODE_ALPHA_NUM:return 9;case c.MODE_8BIT_BYTE:return 8;case c.MODE_KANJI:return 8;default:throw new Error("mode:"+a)}else if(27>b)switch(a){case c.MODE_NUMBER:return 12;case c.MODE_ALPHA_NUM:return 11;case c.MODE_8BIT_BYTE:return 16;case c.MODE_KANJI:return 10;default:throw new Error("mode:"+a)}else{if(!(41>b))throw new Error("type:"+b);switch(a){case c.MODE_NUMBER:return 14;case c.MODE_ALPHA_NUM:return 13;case c.MODE_8BIT_BYTE:return 16;case c.MODE_KANJI:return 12;default:throw new Error("mode:"+a)}}},getLostPoint:function(a){for(var b=a.getModuleCount(),c=0,d=0;b>d;d++)for(var e=0;b>e;e++){for(var f=0,g=a.isDark(d,e),h=-1;1>=h;h++)if(!(0>d+h||d+h>=b))for(var i=-1;1>=i;i++)0>e+i||e+i>=b||(0!=h||0!=i)&&g==a.isDark(d+h,e+i)&&f++;f>5&&(c+=3+f-5)}for(var d=0;b-1>d;d++)for(var e=0;b-1>e;e++){var j=0;a.isDark(d,e)&&j++,a.isDark(d+1,e)&&j++,a.isDark(d,e+1)&&j++,a.isDark(d+1,e+1)&&j++,(0==j||4==j)&&(c+=3)}for(var d=0;b>d;d++)for(var e=0;b-6>e;e++)a.isDark(d,e)&&!a.isDark(d,e+1)&&a.isDark(d,e+2)&&a.isDark(d,e+3)&&a.isDark(d,e+4)&&!a.isDark(d,e+5)&&a.isDark(d,e+6)&&(c+=40);for(var e=0;b>e;e++)for(var d=0;b-6>d;d++)a.isDark(d,e)&&!a.isDark(d+1,e)&&a.isDark(d+2,e)&&a.isDark(d+3,e)&&a.isDark(d+4,e)&&!a.isDark(d+5,e)&&a.isDark(d+6,e)&&(c+=40);for(var k=0,e=0;b>e;e++)for(var d=0;b>d;d++)a.isDark(d,e)&&k++;var l=Math.abs(100*k/b/b-50)/5;return c+=10*l}},g={glog:function(a){if(1>a)throw new Error("glog("+a+")");return g.LOG_TABLE[a]},gexp:function(a){for(;0>a;)a+=255;for(;a>=256;)a-=255;return g.EXP_TABLE[a]},EXP_TABLE:new Array(256),LOG_TABLE:new Array(256)},h=0;8>h;h++)g.EXP_TABLE[h]=1<<h;for(var h=8;256>h;h++)g.EXP_TABLE[h]=g.EXP_TABLE[h-4]^g.EXP_TABLE[h-5]^g.EXP_TABLE[h-6]^g.EXP_TABLE[h-8];for(var h=0;255>h;h++)g.LOG_TABLE[g.EXP_TABLE[h]]=h;i.prototype={get:function(a){return this.num[a]},getLength:function(){return this.num.length},multiply:function(a){for(var b=new Array(this.getLength()+a.getLength()-1),c=0;c<this.getLength();c++)for(var d=0;d<a.getLength();d++)b[c+d]^=g.gexp(g.glog(this.get(c))+g.glog(a.get(d)));return new i(b,0)},mod:function(a){if(this.getLength()-a.getLength()<0)return this;for(var b=g.glog(this.get(0))-g.glog(a.get(0)),c=new Array(this.getLength()),d=0;d<this.getLength();d++)c[d]=this.get(d);for(var d=0;d<a.getLength();d++)c[d]^=g.gexp(g.glog(a.get(d))+b);return new i(c,0).mod(a)}},j.RS_BLOCK_TABLE=[[1,26,19],[1,26,16],[1,26,13],[1,26,9],[1,44,34],[1,44,28],[1,44,22],[1,44,16],[1,70,55],[1,70,44],[2,35,17],[2,35,13],[1,100,80],[2,50,32],[2,50,24],[4,25,9],[1,134,108],[2,67,43],[2,33,15,2,34,16],[2,33,11,2,34,12],[2,86,68],[4,43,27],[4,43,19],[4,43,15],[2,98,78],[4,49,31],[2,32,14,4,33,15],[4,39,13,1,40,14],[2,121,97],[2,60,38,2,61,39],[4,40,18,2,41,19],[4,40,14,2,41,15],[2,146,116],[3,58,36,2,59,37],[4,36,16,4,37,17],[4,36,12,4,37,13],[2,86,68,2,87,69],[4,69,43,1,70,44],[6,43,19,2,44,20],[6,43,15,2,44,16],[4,101,81],[1,80,50,4,81,51],[4,50,22,4,51,23],[3,36,12,8,37,13],[2,116,92,2,117,93],[6,58,36,2,59,37],[4,46,20,6,47,21],[7,42,14,4,43,15],[4,133,107],[8,59,37,1,60,38],[8,44,20,4,45,21],[12,33,11,4,34,12],[3,145,115,1,146,116],[4,64,40,5,65,41],[11,36,16,5,37,17],[11,36,12,5,37,13],[5,109,87,1,110,88],[5,65,41,5,66,42],[5,54,24,7,55,25],[11,36,12],[5,122,98,1,123,99],[7,73,45,3,74,46],[15,43,19,2,44,20],[3,45,15,13,46,16],[1,135,107,5,136,108],[10,74,46,1,75,47],[1,50,22,15,51,23],[2,42,14,17,43,15],[5,150,120,1,151,121],[9,69,43,4,70,44],[17,50,22,1,51,23],[2,42,14,19,43,15],[3,141,113,4,142,114],[3,70,44,11,71,45],[17,47,21,4,48,22],[9,39,13,16,40,14],[3,135,107,5,136,108],[3,67,41,13,68,42],[15,54,24,5,55,25],[15,43,15,10,44,16],[4,144,116,4,145,117],[17,68,42],[17,50,22,6,51,23],[19,46,16,6,47,17],[2,139,111,7,140,112],[17,74,46],[7,54,24,16,55,25],[34,37,13],[4,151,121,5,152,122],[4,75,47,14,76,48],[11,54,24,14,55,25],[16,45,15,14,46,16],[6,147,117,4,148,118],[6,73,45,14,74,46],[11,54,24,16,55,25],[30,46,16,2,47,17],[8,132,106,4,133,107],[8,75,47,13,76,48],[7,54,24,22,55,25],[22,45,15,13,46,16],[10,142,114,2,143,115],[19,74,46,4,75,47],[28,50,22,6,51,23],[33,46,16,4,47,17],[8,152,122,4,153,123],[22,73,45,3,74,46],[8,53,23,26,54,24],[12,45,15,28,46,16],[3,147,117,10,148,118],[3,73,45,23,74,46],[4,54,24,31,55,25],[11,45,15,31,46,16],[7,146,116,7,147,117],[21,73,45,7,74,46],[1,53,23,37,54,24],[19,45,15,26,46,16],[5,145,115,10,146,116],[19,75,47,10,76,48],[15,54,24,25,55,25],[23,45,15,25,46,16],[13,145,115,3,146,116],[2,74,46,29,75,47],[42,54,24,1,55,25],[23,45,15,28,46,16],[17,145,115],[10,74,46,23,75,47],[10,54,24,35,55,25],[19,45,15,35,46,16],[17,145,115,1,146,116],[14,74,46,21,75,47],[29,54,24,19,55,25],[11,45,15,46,46,16],[13,145,115,6,146,116],[14,74,46,23,75,47],[44,54,24,7,55,25],[59,46,16,1,47,17],[12,151,121,7,152,122],[12,75,47,26,76,48],[39,54,24,14,55,25],[22,45,15,41,46,16],[6,151,121,14,152,122],[6,75,47,34,76,48],[46,54,24,10,55,25],[2,45,15,64,46,16],[17,152,122,4,153,123],[29,74,46,14,75,47],[49,54,24,10,55,25],[24,45,15,46,46,16],[4,152,122,18,153,123],[13,74,46,32,75,47],[48,54,24,14,55,25],[42,45,15,32,46,16],[20,147,117,4,148,118],[40,75,47,7,76,48],[43,54,24,22,55,25],[10,45,15,67,46,16],[19,148,118,6,149,119],[18,75,47,31,76,48],[34,54,24,34,55,25],[20,45,15,61,46,16]],j.getRSBlocks=function(a,b){var c=j.getRsBlockTable(a,b);if(void 0==c)throw new Error("bad rs block @ typeNumber:"+a+"/errorCorrectLevel:"+b);for(var d=c.length/3,e=[],f=0;d>f;f++)for(var g=c[3*f+0],h=c[3*f+1],i=c[3*f+2],k=0;g>k;k++)e.push(new j(h,i));return e},j.getRsBlockTable=function(a,b){switch(b){case d.L:return j.RS_BLOCK_TABLE[4*(a-1)+0];case d.M:return j.RS_BLOCK_TABLE[4*(a-1)+1];case d.Q:return j.RS_BLOCK_TABLE[4*(a-1)+2];case d.H:return j.RS_BLOCK_TABLE[4*(a-1)+3];default:return void 0}},k.prototype={get:function(a){var b=Math.floor(a/8);return 1==(1&this.buffer[b]>>>7-a%8)},put:function(a,b){for(var c=0;b>c;c++)this.putBit(1==(1&a>>>b-c-1))},getLengthInBits:function(){return this.length},putBit:function(a){var b=Math.floor(this.length/8);this.buffer.length<=b&&this.buffer.push(0),a&&(this.buffer[b]|=128>>>this.length%8),this.length++}};var l=[[17,14,11,7],[32,26,20,14],[53,42,32,24],[78,62,46,34],[106,84,60,44],[134,106,74,58],[154,122,86,64],[192,152,108,84],[230,180,130,98],[271,213,151,119],[321,251,177,137],[367,287,203,155],[425,331,241,177],[458,362,258,194],[520,412,292,220],[586,450,322,250],[644,504,364,280],[718,560,394,310],[792,624,442,338],[858,666,482,382],[929,711,509,403],[1003,779,565,439],[1091,857,611,461],[1171,911,661,511],[1273,997,715,535],[1367,1059,751,593],[1465,1125,805,625],[1528,1190,868,658],[1628,1264,908,698],[1732,1370,982,742],[1840,1452,1030,790],[1952,1538,1112,842],[2068,1628,1168,898],[2188,1722,1228,958],[2303,1809,1283,983],[2431,1911,1351,1051],[2563,1989,1423,1093],[2699,2099,1499,1139],[2809,2213,1579,1219],[2953,2331,1663,1273]],o=function(){var a=function(a,b){this._el=a,this._htOption=b};return a.prototype.draw=function(a){function g(a,b){var c=document.createElementNS("http://www.w3.org/2000/svg",a);for(var d in b)b.hasOwnProperty(d)&&c.setAttribute(d,b[d]);return c}var b=this._htOption,c=this._el,d=a.getModuleCount();Math.floor(b.width/d),Math.floor(b.height/d),this.clear();var h=g("svg",{viewBox:"0 0 "+String(d)+" "+String(d),width:"100%",height:"100%",fill:b.colorLight});h.setAttributeNS("http://www.w3.org/2000/xmlns/","xmlns:xlink","http://www.w3.org/1999/xlink"),c.appendChild(h),h.appendChild(g("rect",{fill:b.colorDark,width:"1",height:"1",id:"template"}));for(var i=0;d>i;i++)for(var j=0;d>j;j++)if(a.isDark(i,j)){var k=g("use",{x:String(i),y:String(j)});k.setAttributeNS("http://www.w3.org/1999/xlink","href","#template"),h.appendChild(k)}},a.prototype.clear=function(){for(;this._el.hasChildNodes();)this._el.removeChild(this._el.lastChild)},a}(),p="svg"===document.documentElement.tagName.toLowerCase(),q=p?o:m()?function(){function a(){this._elImage.src=this._elCanvas.toDataURL("image/png"),this._elImage.style.display="block",this._elCanvas.style.display="none"}function d(a,b){var c=this;if(c._fFail=b,c._fSuccess=a,null===c._bSupportDataURI){var d=document.createElement("img"),e=function(){c._bSupportDataURI=!1,c._fFail&&_fFail.call(c)},f=function(){c._bSupportDataURI=!0,c._fSuccess&&c._fSuccess.call(c)};return d.onabort=e,d.onerror=e,d.onload=f,d.src="data:image/gif;base64,iVBORw0KGgoAAAANSUhEUgAAAAUAAAAFCAYAAACNbyblAAAAHElEQVQI12P4//8/w38GIAXDIBKE0DHxgljNBAAO9TXL0Y4OHwAAAABJRU5ErkJggg==",void 0}c._bSupportDataURI===!0&&c._fSuccess?c._fSuccess.call(c):c._bSupportDataURI===!1&&c._fFail&&c._fFail.call(c)}if(this._android&&this._android<=2.1){var b=1/window.devicePixelRatio,c=CanvasRenderingContext2D.prototype.drawImage;CanvasRenderingContext2D.prototype.drawImage=function(a,d,e,f,g,h,i,j){if("nodeName"in a&&/img/i.test(a.nodeName))for(var l=arguments.length-1;l>=1;l--)arguments[l]=arguments[l]*b;else"undefined"==typeof j&&(arguments[1]*=b,arguments[2]*=b,arguments[3]*=b,arguments[4]*=b);c.apply(this,arguments)}}var e=function(a,b){this._bIsPainted=!1,this._android=n(),this._htOption=b,this._elCanvas=document.createElement("canvas"),this._elCanvas.width=b.width,this._elCanvas.height=b.height,a.appendChild(this._elCanvas),this._el=a,this._oContext=this._elCanvas.getContext("2d"),this._bIsPainted=!1,this._elImage=document.createElement("img"),this._elImage.style.display="none",this._el.appendChild(this._elImage),this._bSupportDataURI=null};return e.prototype.draw=function(a){var b=this._elImage,c=this._oContext,d=this._htOption,e=a.getModuleCount(),f=d.width/e,g=d.height/e,h=Math.round(f),i=Math.round(g);b.style.display="none",this.clear();for(var j=0;e>j;j++)for(var k=0;e>k;k++){var l=a.isDark(j,k),m=k*f,n=j*g;c.strokeStyle=l?d.colorDark:d.colorLight,c.lineWidth=1,c.fillStyle=l?d.colorDark:d.colorLight,c.fillRect(m,n,f,g),c.strokeRect(Math.floor(m)+.5,Math.floor(n)+.5,h,i),c.strokeRect(Math.ceil(m)-.5,Math.ceil(n)-.5,h,i)}this._bIsPainted=!0},e.prototype.makeImage=function(){this._bIsPainted&&d.call(this,a)},e.prototype.isPainted=function(){return this._bIsPainted},e.prototype.clear=function(){this._oContext.clearRect(0,0,this._elCanvas.width,this._elCanvas.height),this._bIsPainted=!1},e.prototype.round=function(a){return a?Math.floor(1e3*a)/1e3:a},e}():function(){var a=function(a,b){this._el=a,this._htOption=b};return a.prototype.draw=function(a){for(var b=this._htOption,c=this._el,d=a.getModuleCount(),e=Math.floor(b.width/d),f=Math.floor(b.height/d),g=['<table style="border:0;border-collapse:collapse;">'],h=0;d>h;h++){g.push("<tr>");for(var i=0;d>i;i++)g.push('<td style="border:0;border-collapse:collapse;padding:0;margin:0;width:'+e+"px;height:"+f+"px;background-color:"+(a.isDark(h,i)?b.colorDark:b.colorLight)+';"></td>');g.push("</tr>")}g.push("</table>"),c.innerHTML=g.join("");var j=c.childNodes[0],k=(b.width-j.offsetWidth)/2,l=(b.height-j.offsetHeight)/2;k>0&&l>0&&(j.style.margin=l+"px "+k+"px")},a.prototype.clear=function(){this._el.innerHTML=""},a}();QRCode=function(a,b){if(this._htOption={width:256,height:256,typeNumber:4,colorDark:"#000000",colorLight:"#ffffff",correctLevel:d.H},"string"==typeof b&&(b={text:b}),b)for(var c in b)this._htOption[c]=b[c];"string"==typeof a&&(a=document.getElementById(a)),this._android=n(),this._el=a,this._oQRCode=null,this._oDrawing=new q(this._el,this._htOption),this._htOption.text&&this.makeCode(this._htOption.text)},QRCode.prototype.makeCode=function(a){this._oQRCode=new b(r(a,this._htOption.correctLevel),this._htOption.correctLevel),this._oQRCode.addData(a),this._oQRCode.make(),this._el.title=a,this._oDrawing.draw(this._oQRCode),this.makeImage()},QRCode.prototype.makeImage=function(){"function"==typeof this._oDrawing.makeImage&&(!this._android||this._android>=3)&&this._oDrawing.makeImage()},QRCode.prototype.clear=function(){this._oDrawing.clear()},QRCode.CorrectLevel=d}();</script>
<script>
// ---- GoodWin Smart Hub navigation: five persistent sections ----
(function initGoodWinTabs(){
 const app=document.querySelector('.app'); if(!app) return;
 const header=app.querySelector('.header');
 const tabs=document.createElement('nav'); tabs.className='gw-tabs'; tabs.setAttribute('aria-label','Разделы Smart Hub');
 const defs=[['overview','◈  Обзор'],['screen','▣  Дисплей'],['network','⌁  Сеть'],['integrations','⌘  Интеграции'],['system','⚙  Система']];
 const panels={};
 defs.forEach((d,i)=>{const b=document.createElement('button');b.type='button';b.className='gw-tab'+(i===0?' active':'');b.textContent=d[1];b.dataset.tab=d[0];tabs.appendChild(b);const p=document.createElement('div');p.className='gw-panel'+(i===0?' active':'');p.dataset.panel=d[0];panels[d[0]]=p;});
 header.insertAdjacentElement('afterend',tabs);
 const footer=app.querySelector('.footer');
 const nodes=Array.from(app.children).filter(n=>n!==header&&n!==tabs&&n!==footer);
 nodes.forEach(n=>{
  let key='overview';
  if(n.classList.contains('hub-config-card')||n.classList.contains('effects-panel')) key='screen';
  else if(n.classList.contains('hub-climate-card')) key='overview';
  else if(n.classList.contains('wifi-card')) key='network';
  else if(n.classList.contains('mqtt-card')||n.classList.contains('matter-pairing')) key='integrations';
  else if(n.id==='serialMonitor'||n.classList.contains('system-monitor')||n.classList.contains('help-card')||n.classList.contains('maintenance')) key='system';
  if(n.classList.contains('hub-config-card')) panels[key].insertBefore(n,panels[key].firstChild);
  else panels[key].appendChild(n);
 });
 defs.forEach(d=>app.insertBefore(panels[d[0]],footer||null));
 tabs.addEventListener('click',e=>{const b=e.target.closest('[data-tab]');if(!b)return;tabs.querySelectorAll('.gw-tab').forEach(x=>x.classList.toggle('active',x===b));Object.keys(panels).forEach(k=>panels[k].classList.toggle('active',k===b.dataset.tab));});
})();

// ---- Screen configuration and weather telemetry ----
let hubConfigBusy=false,hubConfigDirty=false,hubConfigSaving=false,hubConfigSavePending=false,hubConfigRevision=0;
let hubBrightnessInteracting=false;
function populateHubSelect(id, items, selected) {
 const el=document.getElementById(id);
 if(!el||!Array.isArray(items)||!items.length)return;
 const current=String(selected??el.value??0);
 const frag=document.createDocumentFragment();
 items.forEach(item=>{
  const option=document.createElement('option');
  option.value=String(item.id);
  option.textContent=item.name;
  frag.appendChild(option);
 });
 el.replaceChildren(frag);
 el.value=current;
 if(el.selectedIndex<0)el.selectedIndex=0;
}
async function loadHubConfig(silent=false){
 const slider=document.getElementById('hubBrightness');
 const testFps=document.getElementById('hubTestFps');
 // Never let the periodic poll move a slider while a finger/mouse/key is using it,
 // or while a local change is waiting for the ESP32 to acknowledge the save.
 if(hubConfigBusy||hubConfigDirty||hubConfigSaving||hubBrightnessInteracting||document.activeElement===slider||document.activeElement===testFps)return;
 hubConfigBusy=true;
 const requestRevision=hubConfigRevision;
 try{const r=await fetch('/hub/config',{cache:'no-store'});if(!r.ok)throw new Error('HTTP '+r.status);const d=await r.json();
  if(hubConfigDirty||hubConfigSaving||hubBrightnessInteracting||document.activeElement===slider||document.activeElement===testFps||requestRevision!==hubConfigRevision)return;
  populateHubSelect('hubLayout',d.layouts,d.layout??0);
  populateHubSelect('hubSaver',d.savers,d.saver??0);
  document.getElementById('hubLayout').value=d.layout??0;document.getElementById('hubSaver').value=d.saver??0;document.getElementById('hubSaverIdle').value=d.saverIdle??60;
  document.getElementById('hubOrientation').value=d.orientation??0;document.getElementById('hubDisplayEnabled').checked=!!d.display;
  // Server is authoritative only when the user is not editing the control.
  slider.value=d.brightness??85;document.getElementById('hubBrightnessValue').textContent=(d.brightness??85)+'%';
  testFps.value=d.testFps??20;document.getElementById('hubTestFpsValue').textContent=(d.testFps??20)+' FPS';
 }catch(e){if(!silent)toast('Не удалось загрузить настройки экрана');}
 finally{hubConfigBusy=false;}
}
async function startHubSaverNow(){
 const b=document.getElementById('hubSaverStart');b.disabled=true;
 try{const r=await fetch('/hub/saver/start',{method:'POST',cache:'no-store'});const d=await r.json();if(!r.ok)throw new Error(d.message||('HTTP '+r.status));toast('Заставка запущена');}
 catch(e){toast(e.message||'Не удалось запустить заставку');}
 finally{b.disabled=false;}
}
async function saveHubConfig(){
 hubConfigDirty=true;
 if(hubConfigSaving){hubConfigSavePending=true;return;}
 hubConfigSaving=true;
 const saveRevision=++hubConfigRevision;
 const submittedBrightness=document.getElementById('hubBrightness').value;
 const body=new URLSearchParams();body.set('layout',document.getElementById('hubLayout').value);body.set('saver',document.getElementById('hubSaver').value);body.set('saverIdle',document.getElementById('hubSaverIdle').value);
 body.set('orientation',document.getElementById('hubOrientation').value);body.set('display',document.getElementById('hubDisplayEnabled').checked?'1':'0');body.set('brightness',submittedBrightness);body.set('testFps',document.getElementById('hubTestFps').value);
 try{const r=await fetch('/hub/config',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body,cache:'no-store'});if(!r.ok)throw new Error('HTTP '+r.status);await r.json();
  // Do not copy the response value back into the thumb: a Matter update or a
  // newer local movement must not visually jump when an older POST completes.
  if(saveRevision===hubConfigRevision){document.getElementById('hubBrightnessValue').textContent=document.getElementById('hubBrightness').value+'%';}
 }catch(e){toast('Не удалось сохранить настройки экрана');}
 finally{
  hubConfigSaving=false;
  if(hubConfigSavePending){hubConfigSavePending=false;saveHubConfig();}
  else if(saveRevision===hubConfigRevision)hubConfigDirty=false;
 }
}
['hubLayout','hubSaver','hubOrientation','hubDisplayEnabled','hubBrightness','hubTestFps'].forEach(id=>{const el=document.getElementById(id);if(el){if(id==='hubBrightness'){
  el.addEventListener('pointerdown',()=>{hubBrightnessInteracting=true;});
  el.addEventListener('pointerup',()=>{hubBrightnessInteracting=false;});
  el.addEventListener('pointercancel',()=>{hubBrightnessInteracting=false;});
  el.addEventListener('blur',()=>{hubBrightnessInteracting=false;});
  el.addEventListener('input',()=>{hubConfigDirty=true;hubConfigRevision++;document.getElementById('hubBrightnessValue').textContent=el.value+'%';});
 }if(id==='hubTestFps'){el.addEventListener('input',()=>{document.getElementById('hubTestFpsValue').textContent=el.value+' FPS';});}el.addEventListener('change',saveHubConfig);}});
async function setWeatherSource(value){try{const r=await fetch("/weather/source?source="+encodeURIComponent(value),{method:"POST",cache:"no-store"});if(!r.ok)throw new Error("HTTP "+r.status);const d=await r.json();document.getElementById("hubWeatherState").textContent=d.message||"Источник сохранён · обновление…";}catch(e){document.getElementById("hubWeatherState").textContent="Ошибка выбора: "+e.message;}}
async function forceWeatherRefresh(){const b=document.getElementById("hubWeatherRefresh");b.disabled=true;b.textContent="Запрос…";try{const r=await fetch("/weather/refresh",{method:"POST",cache:"no-store"});if(!r.ok)throw new Error("HTTP "+r.status);document.getElementById("hubWeatherState").textContent="Принудительное обновление…";}catch(e){document.getElementById("hubWeatherState").textContent="Ошибка запроса: "+e.message;}finally{setTimeout(()=>{b.disabled=false;b.textContent="↻ Обновить сейчас";},1800);}}
async function updateHubTelemetry(){
 try{const r=await fetch('/hub/data',{cache:'no-store'});const d=await r.json();
  document.getElementById('hubIndoorTemp').textContent=d.indoorTemp==null?'—':Number(d.indoorTemp).toFixed(1)+' °C';
  document.getElementById('hubIndoorHumidity').textContent=d.indoorHumidity==null?'—':Number(d.indoorHumidity).toFixed(1)+' %';
  document.getElementById('hubSensorState').textContent=(d.indoorTemp==null||d.indoorHumidity==null)?'Нет данных':'DHT22 · ONLINE';
  document.getElementById('hubOutdoor').textContent=d.outdoorTemp==null?'—':Number(d.outdoorTemp).toFixed(1)+' °C';
  document.getElementById('hubFeelsLike').textContent=d.feelsLike==null?'—':Number(d.feelsLike).toFixed(1)+' °C';
  document.getElementById('hubOutdoorHumidity').textContent=d.outdoorHumidity==null?'—':Number(d.outdoorHumidity).toFixed(1)+' %';
  document.getElementById('hubPressure').textContent=d.pressure==null?'—':Number(d.pressure).toFixed(0)+' hPa';
  document.getElementById('hubWind').textContent=d.windSpeed==null?'—':Number(d.windSpeed).toFixed(1)+' km/h · '+(d.windDirection==null?'—':Number(d.windDirection).toFixed(0)+'°');
  document.getElementById('hubCloud').textContent=d.cloudCover==null?'—':Number(d.cloudCover).toFixed(0)+' %';
  document.getElementById('hubUv').textContent=d.uvIndex==null?'—':Number(d.uvIndex).toFixed(1);
  document.getElementById('hubRain').textContent=d.precipProbability==null?'—':d.precipProbability+'% · '+(d.precipitationMm==null?'—':Number(d.precipitationMm).toFixed(1))+' мм';
  document.getElementById('hubWeatherState').textContent=(d.weatherStatus||'Нет статуса')+' · '+(d.weatherSource||'—');const ws=document.getElementById('hubWeatherSource');if(ws&&ws.value!==String(d.weatherMode??0))ws.value=String(d.weatherMode??0);
 }catch(e){document.getElementById('hubWeatherState').textContent='Нет связи с ESP32';}
}
async function updateSystemMonitor(){if(!document.querySelector('[data-panel="system"].active'))return;try{const r=await fetch("/system",{cache:"no-store"});if(!r.ok)throw new Error("HTTP "+r.status);const d=await r.json();const mb=v=>(Number(v)/1024).toFixed(1)+" KB";document.getElementById("sysCpu").textContent=d.cpuMHz+" MHz";document.getElementById("sysTemp").textContent=(d.chipTempC===null||d.chipTempC===undefined||!Number.isFinite(Number(d.chipTempC)))?"недоступно":Number(d.chipTempC).toFixed(1)+" °C";document.getElementById("sysHeap").textContent=mb(d.freeHeap);document.getElementById("sysMinHeap").textContent=mb(d.minFreeHeap);document.getElementById("sysLargest").textContent=mb(d.largestHeap);document.getElementById("sysPsram").textContent=d.psramTotal?mb(d.psramFree)+" / "+mb(d.psramTotal):"нет";document.getElementById("sysFlash").textContent=(Number(d.flashSize)/1048576).toFixed(1)+" MB";document.getElementById("sysRssi").textContent=d.wifiRssi===-127?"нет связи":d.wifiRssi+" dBm";const u=Number(d.uptime);document.getElementById("sysUptime").textContent=Math.floor(u/86400)+"д "+Math.floor(u%86400/3600)+"ч "+Math.floor(u%3600/60)+"м";document.getElementById("sysFps").textContent=d.tftFps+" FPS";document.getElementById("sysTftDraw").textContent=d.tftDrawUs+" µs (avg "+d.tftDrawAvgUs+")";document.getElementById("sysTftPhase").textContent=["PATCH 5×10","AREA 40×40","FULL 128×160"][d.tftPhase]||"—";document.getElementById("sysBoard").textContent=d.boardProfile||"—";document.getElementById("sysChip").textContent=d.chipModel||"—";document.getElementById("sysChipInfo").textContent=(d.chipRevision??"—")+" · "+(d.chipCores??"—")+" ядра";document.getElementById("sysFlashSpeed").textContent=(d.flashSpeedMHz?d.flashSpeedMHz+" MHz":"—")+" · "+(d.flashMode||"—");document.getElementById("sysCore").textContent=d.coreVersion||"—";document.getElementById("sysSdk").textContent=d.sdkVersion||"—";document.getElementById("sysSketch").textContent=mb(d.sketchSize)+" / свободно "+mb(d.freeSketchSpace);document.getElementById("sysMonitorState").textContent="LIVE · "+new Date().toLocaleTimeString();}catch(e){document.getElementById("sysMonitorState").textContent="НЕТ СВЯЗИ · "+(e&&e.message?e.message:"ошибка запроса");}}
loadHubConfig();updateHubTelemetry();updateSystemMonitor();setInterval(updateSystemMonitor,5000);setInterval(updateHubTelemetry,5000);setInterval(()=>{if(document.querySelector('[data-panel=\"screen\"].active'))loadHubConfig(true);},2000);

</script>
</body></html>
)rawliteral";

const char DASHBOARD_HTML[] PROGMEM = R"rawliteral(
<!doctype html><html lang="ru"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><meta name="theme-color" content="#080d18"><title>GoodWin · Dashboard</title>
<style>
:root{color-scheme:dark;--bg:#080d18;--panel:#111b2b;--panel2:#0d1625;--line:#263951;--txt:#edf5ff;--muted:#8498b5;--cyan:#64e6f4;--blue:#7594ff;--violet:#a78bfa;--green:#43dfad;--amber:#ffc879}
*{box-sizing:border-box}body{margin:0;background:radial-gradient(ellipse at 10% -10%,#28618a55,transparent 40%),radial-gradient(ellipse at 90% 10%,#6040a044,transparent 38%),var(--bg);color:var(--txt);font:14px Inter,system-ui,-apple-system,"Segoe UI",sans-serif;min-height:100vh}
body:before{content:"";position:fixed;inset:0;z-index:-1;pointer-events:none;background:linear-gradient(#8ab5ff08 1px,transparent 1px),linear-gradient(90deg,#8ab5ff08 1px,transparent 1px);background-size:36px 36px;mask-image:linear-gradient(#000,transparent 85%)}
.shell{max-width:1380px;margin:auto;padding:28px 28px 52px}.top{display:flex;align-items:center;justify-content:space-between;gap:18px;margin-bottom:28px}.brand{display:flex;align-items:center;gap:14px}.logo{width:46px;height:46px;border-radius:15px;display:grid;place-items:center;font-size:23px;background:linear-gradient(135deg,#59dff0,#647cf7 55%,#a36cf2);box-shadow:0 8px 30px #547dff55}.brand b{font-size:18px;letter-spacing:-.5px}.brand small{display:block;color:var(--muted);font-size:10px;letter-spacing:2px;margin-top:5px}.topright{display:flex;align-items:center;gap:10px}.pill,.nav{border:1px solid var(--line);border-radius:30px;padding:9px 13px;background:#111d2dcc;color:#a8bdd8;font-size:11px;text-decoration:none}.pill{display:flex;align-items:center;gap:8px}.led{width:7px;height:7px;border-radius:50%;background:var(--green);box-shadow:0 0 12px var(--green)}.nav.active{color:#d8faff;border-color:#4d9aaa;background:#153345}.intro{display:flex;align-items:end;justify-content:space-between;margin:0 0 19px;gap:20px}.eyebrow{font-size:10px;letter-spacing:2.5px;color:var(--cyan);font-weight:700}.intro h1{font-size:clamp(26px,4vw,38px);letter-spacing:-1.5px;margin:8px 0 5px}.intro p{color:var(--muted);margin:0;font-size:12px}.stamp{color:var(--muted);font-size:11px;text-align:right;white-space:nowrap}.grid{display:grid;grid-template-columns:repeat(12,minmax(0,1fr));gap:14px}.card{position:relative;overflow:hidden;min-width:0;padding:19px;border:1px solid #2b405b;background:linear-gradient(145deg,#17263bee,#0d1727f2);border-radius:21px;box-shadow:0 18px 48px #0003,inset 0 1px #ffffff0a;backdrop-filter:blur(18px)}.card:after{content:"";position:absolute;right:-65px;top:-85px;width:170px;height:170px;border-radius:50%;border:1px solid #75bfff12;box-shadow:0 0 0 18px #75bfff06,0 0 0 38px #75bfff04;pointer-events:none}.span3{grid-column:span 3}.span4{grid-column:span 4}.span5{grid-column:span 5}.span6{grid-column:span 6}.span7{grid-column:span 7}.span8{grid-column:span 8}.span12{grid-column:span 12}.cardhead{display:flex;align-items:center;justify-content:space-between;gap:10px;margin-bottom:17px}.cardhead h2{font-size:12px;letter-spacing:.6px;margin:0;color:#c4d4e9;font-weight:700}.tag{font-size:9px;letter-spacing:1px;color:#88a6c7;padding:5px 8px;border:1px solid #324966;border-radius:20px;background:#0a1524}.metric{font-size:clamp(26px,3.5vw,37px);font-weight:750;letter-spacing:-1.5px;line-height:1.1;font-variant-numeric:tabular-nums}.unit{font-size:13px;color:#9eb2cd;font-weight:500;letter-spacing:0}.sub{font-size:10px;color:var(--muted);margin-top:9px}.iconbox{width:34px;height:34px;border-radius:11px;display:grid;place-items:center;background:#69dfff14;color:var(--cyan);border:1px solid #69dfff24}.metricrow{display:flex;align-items:center;justify-content:space-between;gap:10px}.climate{display:flex;align-items:center;gap:14px}.ring{width:72px;height:72px;flex:none;filter:drop-shadow(0 0 12px #64e6f433)}.ring text{font-size:10px;fill:#dffaff;font-weight:700}.ring .track{stroke:#263c55}.ring .value{stroke:#63e2ef;stroke-linecap:round;transform:rotate(-90deg);transform-origin:50% 50%}.spark{width:100%;height:46px;margin-top:14px;opacity:.9}.spark path{fill:none;stroke:#69e1f1;stroke-width:2;stroke-linecap:round}.spark .area{fill:url(#fade);stroke:none}.weathergrid{display:grid;grid-template-columns:repeat(3,1fr);gap:12px}.weatheritem{padding:12px;border-radius:14px;background:#09152299;border:1px solid #263a53}.weatheritem small{display:block;color:var(--muted);font-size:10px;margin-bottom:7px}.weatheritem b{font-size:16px;font-variant-numeric:tabular-nums}.weatheritem em{font-style:normal;color:#90a9c6;font-size:10px;margin-left:3px}.statuslist{display:grid;gap:12px}.statusline{display:flex;justify-content:space-between;align-items:center;gap:10px;font-size:11px}.statusline span{color:var(--muted)}.statusline b{font-size:11px;font-weight:650;text-align:right;overflow-wrap:anywhere}.bar{height:6px;background:#24364e;border-radius:10px;overflow:hidden;margin-top:8px}.bar i{display:block;height:100%;width:0;background:linear-gradient(90deg,#58dff0,#8b8bff);border-radius:10px;transition:width .6s}.bigstatus{display:flex;align-items:center;gap:12px;padding:13px;border-radius:14px;background:#09152299;border:1px solid #263a53;margin-bottom:10px}.bigstatus .symbol{width:38px;height:38px;display:grid;place-items:center;border-radius:12px;background:#61e7b315;color:var(--green);font-size:19px}.bigstatus b{display:block;font-size:12px}.bigstatus small{display:block;color:var(--muted);font-size:10px;margin-top:4px}.twocol{display:grid;grid-template-columns:1fr 1fr;gap:10px}.mini{padding:12px;border-radius:13px;background:#0b1726;border:1px solid #263a53}.mini small{display:block;color:var(--muted);font-size:9px;margin-bottom:7px}.mini b{font-size:15px;font-variant-numeric:tabular-nums}.footer{display:flex;justify-content:space-between;gap:10px;color:#647a98;font-size:10px;margin-top:20px;padding:0 4px}.muted{color:var(--muted)}.good{color:var(--green)!important}.warn{color:var(--amber)!important}.bad{color:#ff8293!important}
@media(max-width:1000px){.span3{grid-column:span 6}.span4{grid-column:span 6}.span5{grid-column:span 6}.span7{grid-column:span 6}.span8{grid-column:span 6}}
@media(max-width:650px){.shell{padding:18px 13px 35px}.top{align-items:flex-start}.topright{flex-direction:column;align-items:flex-end}.intro{align-items:flex-start;flex-direction:column}.stamp{text-align:left}.span3,.span4,.span5,.span6,.span7,.span8{grid-column:span 12}.weathergrid{grid-template-columns:repeat(2,1fr)}.metric{font-size:32px}.card{padding:16px}}
</style></head><body><main class="shell">
<header class="top"><div class="brand"><div class="logo">✦</div><div><b>GoodWin Smart Hub</b><small>LIVE SYSTEM DASHBOARD</small></div></div><div class="topright"><a class="nav" href="/">← Управление</a><div class="pill"><i class="led" id="liveLed"></i><span id="liveState">CONNECTING</span></div></div></header>
<section class="intro"><div><div class="eyebrow">OVERVIEW / REAL-TIME TELEMETRY</div><h1>Панель мониторинга</h1><p>Климат, инфраструктура и состояние GoodWin Smart Hub</p></div><div class="stamp">ОБНОВЛЕНИЕ <b id="updated">—</b><br><span id="dateText">Данные устройства</span></div></section>
<section class="grid">
<article class="card span3"><div class="cardhead"><h2>ВНУТРИ · ТЕМПЕРАТУРА</h2><span class="iconbox">⌂</span></div><div class="climate"><div><div class="metric" id="inTemp">—<span class="unit"> °C</span></div><div class="sub" id="sensorState">Ожидание датчика</div></div><svg class="ring" viewBox="0 0 72 72"><circle class="track" cx="36" cy="36" r="29" fill="none" stroke-width="5"/><circle class="value" id="tempArc" cx="36" cy="36" r="29" fill="none" stroke-width="5" stroke-dasharray="182" stroke-dashoffset="182"/><text x="36" y="39" text-anchor="middle" id="tempRing">—</text></svg></div><svg class="spark" viewBox="0 0 240 46" preserveAspectRatio="none"><path d="M0 34 C18 30 24 12 43 19 S70 39 88 25 S118 8 137 19 S164 38 184 22 S216 14 240 7"/></svg></article>
<article class="card span3"><div class="cardhead"><h2>ВНУТРИ · ВЛАЖНОСТЬ</h2><span class="iconbox">◌</span></div><div class="metric" id="inHum">—<span class="unit"> %</span></div><div class="sub">DHT22 · относительная влажность</div><div class="bar"><i id="humBar"></i></div><div class="sub" id="humHint">Комфортный диапазон 40–60%</div></article>
<article class="card span3"><div class="cardhead"><h2>НАРУЖНАЯ ПОГОДА</h2><span class="iconbox">☼</span></div><div class="metric" id="outTemp">—<span class="unit"> °C</span></div><div class="sub" id="feels">По ощущениям: —</div><div class="sub" id="weatherState">Источник погоды · —</div></article>
<article class="card span3"><div class="cardhead"><h2>WI-FI СИГНАЛ</h2><span class="iconbox">⌁</span></div><div class="metric" id="rssi">—<span class="unit"> dBm</span></div><div class="sub" id="ssid">Сеть не определена</div><div class="bar"><i id="wifiBar"></i></div><div class="sub" id="wifiQuality">Оценка сигнала —</div></article>
<article class="card span7"><div class="cardhead"><h2>АТМОСФЕРНЫЕ УСЛОВИЯ</h2><span class="tag" id="weatherSource">WEATHER FEED</span></div><div class="weathergrid">
<div class="weatheritem"><small>Влажность снаружи</small><b id="outHum">—</b><em>%</em></div><div class="weatheritem"><small>Давление</small><b id="pressure">—</b><em>hPa</em></div><div class="weatheritem"><small>Ветер</small><b id="wind">—</b><em>km/h</em></div><div class="weatheritem"><small>Облачность</small><b id="cloud">—</b><em>%</em></div><div class="weatheritem"><small>UV индекс</small><b id="uv">—</b><em>UV</em></div><div class="weatheritem"><small>Осадки</small><b id="rain">—</b><em>%</em></div></div></article>
<article class="card span5"><div class="cardhead"><h2>СВЯЗЬ И УМНЫЙ ДОМ</h2><span class="tag">CONNECTIVITY</span></div><div class="statuslist"><div class="bigstatus"><div class="symbol">⌂</div><div><b id="matterState">Matter · —</b><small id="commissionState">Статус commissioning</small></div></div><div class="statusline"><span>Wi-Fi</span><b id="wifiState">—</b></div><div class="statusline"><span>MQTT</span><b id="mqttState">—</b></div><div class="statusline"><span>IP-адрес</span><b id="ip">—</b></div><div class="statusline"><span>Свет</span><b id="lightState">—</b></div><div class="statusline"><span>Эффект</span><b id="effect">—</b></div></div></article>
<article class="card span6"><div class="cardhead"><h2>РЕСУРСЫ ESP32</h2><span class="tag">HARDWARE</span></div><div class="twocol"><div class="mini"><small>Свободная память</small><b id="heap">—</b><div class="bar"><i id="heapBar"></i></div></div><div class="mini"><small>Крупнейший блок</small><b id="largest">—</b></div><div class="mini"><small>Минимум heap</small><b id="minHeap">—</b></div><div class="mini"><small>Температура чипа</small><b id="chipTemp">—</b></div><div class="mini"><small>Частота CPU</small><b id="cpu">—</b></div><div class="mini"><small>PSRAM</small><b id="psram">—</b></div></div></article>
<article class="card span6"><div class="cardhead"><h2>ДИСПЛЕЙ И ПРОИЗВОДИТЕЛЬНОСТЬ</h2><span class="tag">TFT / RUNTIME</span></div><div class="twocol"><div class="mini"><small>Частота кадров</small><b id="fps">—</b></div><div class="mini"><small>Последний draw</small><b id="draw">—</b></div><div class="mini"><small>Среднее время draw</small><b id="drawAvg">—</b></div><div class="mini"><small>Максимум draw</small><b id="drawMax">—</b></div><div class="mini"><small>Время работы</small><b id="uptime">—</b></div><div class="mini"><small>Модель контроллера</small><b id="chip">—</b></div></div></article>
<article class="card span12"><div class="cardhead"><h2>СИСТЕМНАЯ ИНФОРМАЦИЯ</h2><span class="tag" id="sysStatus">LIVE</span></div><div class="weathergrid"><div class="weatheritem"><small>Профиль платы</small><b id="board">—</b></div><div class="weatheritem"><small>Ядра</small><b id="cores">—</b></div><div class="weatheritem"><small>Flash</small><b id="flash">—</b></div><div class="weatheritem"><small>ESP-IDF</small><b id="sdk">—</b></div><div class="weatheritem"><small>Arduino Core</small><b id="core">—</b></div><div class="weatheritem"><small>Размер прошивки</small><b id="sketch">—</b></div></div></article>
</section><footer class="footer"><span>GOODWIN SMART HUB · TELEMETRY</span><span>Автообновление · 3 секунды</span></footer></main>
<script>
const $=id=>document.getElementById(id),fmt=(v,n=1)=>v==null||!Number.isFinite(Number(v))?'—':Number(v).toFixed(n),kb=v=>v==null?'—':(Number(v)/1024).toFixed(1)+' KB',put=(id,v)=>$(id).textContent=v;
function setBar(id,p){$(id).style.width=Math.max(0,Math.min(100,p))+'%'}
function uptime(s){s=Number(s)||0;return Math.floor(s/86400)+'д '+Math.floor(s%86400/3600)+'ч '+Math.floor(s%3600/60)+'м'}
let refreshInProgress=false;
async function refresh(){if(refreshInProgress)return;refreshInProgress=true;try{const [ar,sr,hr]=await Promise.all([fetch('/api',{cache:'no-store'}),fetch('/system',{cache:'no-store'}),fetch('/hub/data',{cache:'no-store'})]);if(!ar.ok||!sr.ok||!hr.ok)throw Error('HTTP');const [a,s,h]=await Promise.all([ar.json(),sr.json(),hr.json()]);
const online=a.wifi==='CONNECTED';$('liveLed').style.background=online?'var(--green)':'var(--amber)';put('liveState',online?'DEVICE ONLINE':'LIMITED CONNECTION');put('updated',new Date().toLocaleTimeString());put('dateText',h.date||'Данные устройства');
put('inTemp',fmt(h.indoorTemp)+' °C');put('sensorState',h.indoorTemp==null?'Датчик недоступен':'DHT22 · ONLINE');put('tempRing',h.indoorTemp==null?'—':fmt(h.indoorTemp,0)+'°');$('tempArc').style.strokeDashoffset=182-Math.max(0,Math.min(1,(Number(h.indoorTemp||0)+10)/50))*182;
put('inHum',fmt(h.indoorHumidity,0)+' %');setBar('humBar',h.indoorHumidity||0);put('humHint',h.indoorHumidity==null?'Нет показаний':h.indoorHumidity<40?'Ниже комфортного диапазона':h.indoorHumidity>60?'Выше комфортного диапазона':'Комфортный диапазон');
put('outTemp',fmt(h.outdoorTemp)+' °C');put('feels','По ощущениям: '+fmt(h.feelsLike)+' °C');put('weatherState',h.weatherStatus||'Погодные данные');put('weatherSource',h.weatherSource||'WEATHER FEED');
put('outHum',fmt(h.outdoorHumidity,0));put('pressure',fmt(h.pressure,0));put('wind',fmt(h.windSpeed));put('cloud',fmt(h.cloudCover,0));put('uv',fmt(h.uvIndex));put('rain',fmt(h.precipProbability,0));
put('rssi',a.rssi===-127?'—':a.rssi+' dBm');put('ssid',a.currentSSID||'Сеть не подключена');const q=Math.max(0,Math.min(100,(Number(a.rssi)+100)*2));setBar('wifiBar',q);put('wifiQuality',a.rssi>-60?'Отличный сигнал':a.rssi>-70?'Хороший сигнал':a.rssi>-80?'Слабый сигнал':'Очень слабый сигнал');
put('matterState','Matter · '+(a.matter||'—'));put('commissionState',a.commissioned?'Устройство добавлено в fabric':'Ожидание commissioning');put('wifiState',a.wifi||'—');put('mqttState',a.mqttEnabled?(a.mqttConnected?'Подключено':'Не подключено'):'Отключено');put('ip',a.ip||'—');put('lightState',a.on?'Включён':'Выключен');put('effect',a.effectName||'—');
put('heap',kb(s.freeHeap));setBar('heapBar',s.freeHeap?100*s.freeHeap/(s.freeHeap+Math.max(0,s.minFreeHeap-s.freeHeap)):0);put('largest',kb(s.largestHeap));put('minHeap',kb(s.minFreeHeap));put('chipTemp',s.chipTempC==null?'—':fmt(s.chipTempC)+' °C');put('cpu',s.cpuMHz+' MHz');put('psram',s.psramTotal?kb(s.psramFree)+' / '+kb(s.psramTotal):'Нет');
put('fps',fmt(s.tftFps,1)+' FPS');put('draw',s.tftDrawUs+' µs');put('drawAvg',s.tftDrawAvgUs+' µs');put('drawMax',s.tftDrawMaxUs+' µs');put('uptime',uptime(s.uptime));put('chip',s.chipModel||'—');put('board',s.boardProfile||'—');put('cores',s.chipCores||'—');put('flash',(Number(s.flashSize)/1048576).toFixed(1)+' MB');put('sdk',s.sdkVersion||'—');put('core',s.coreVersion||'—');put('sketch',kb(s.sketchSize));put('sysStatus','LIVE · '+new Date().toLocaleTimeString());
}catch(e){put('liveState','NO DATA');$('liveLed').style.background='var(--amber)';put('sysStatus','ОШИБКА ПОЛУЧЕНИЯ ДАННЫХ')}finally{refreshInProgress=false}}
refresh();setInterval(refresh,5000);
</script></body></html>
)rawliteral";

void handleDashboard() {
  server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate, max-age=0");
  server.sendHeader("Pragma", "no-cache");
  server.send_P(200, "text/html; charset=utf-8", DASHBOARD_HTML);
}

// ============================================================
// HTTP handlers
// ============================================================
void handleRoot() {
  server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate, max-age=0");
  server.sendHeader("Pragma", "no-cache");
  server.sendHeader("Expires", "0");
  server.send_P(200, "text/html; charset=utf-8", INDEX_HTML);
}

String jsonEscape(const String &value) {
  String out; out.reserve(value.length() + 8);
  for (size_t i = 0; i < value.length(); ++i) {
    const char c = value[i];
    if (c == '"' || c == '\\') { out += '\\'; out += c; }
    else if ((uint8_t)c < 0x20) out += ' ';
    else out += c;
  }
  return out;
}


void setMqttStatus(const String &status) {
  if (mqttStatusMutex) xSemaphoreTake(mqttStatusMutex, portMAX_DELAY);
  mqttLastError = status;
  if (mqttStatusMutex) xSemaphoreGive(mqttStatusMutex);
}
String getMqttStatus() {
  if (mqttStatusMutex) xSemaphoreTake(mqttStatusMutex, portMAX_DELAY);
  String copy = mqttLastError;
  if (mqttStatusMutex) xSemaphoreGive(mqttStatusMutex);
  return copy;
}

// ============================================================
// MQTT + Home Assistant MQTT Discovery
// ============================================================
String mqttTopic(const char *suffix) {
  if (mqttConfigMutex) xSemaphoreTake(mqttConfigMutex, portMAX_DELAY);
  String root = mqttRoot;
  if (mqttConfigMutex) xSemaphoreGive(mqttConfigMutex);
  return root + "/" + suffix;
}
String mqttHostForUi() {
  if (mqttConfigMutex) xSemaphoreTake(mqttConfigMutex, portMAX_DELAY);
  String host = mqttHost;
  if (mqttConfigMutex) xSemaphoreGive(mqttConfigMutex);
  return host;
}

String mqttJsonString(const String &payload, const char *key) {
  String needle = String("\"") + key + "\"";
  int p = payload.indexOf(needle);
  if (p < 0) return String();
  p = payload.indexOf(':', p + needle.length());
  if (p < 0) return String();
  p++;
  while (p < (int)payload.length() && isspace((unsigned char)payload[p])) p++;
  if (p >= (int)payload.length() || payload[p] != '"') return String();
  int e = payload.indexOf('"', p + 1);
  if (e < 0) return String();
  return payload.substring(p + 1, e);
}

long mqttJsonNumber(const String &payload, const char *key, bool *found = nullptr) {
  String needle = String("\"") + key + "\"";
  int p = payload.indexOf(needle);
  if (p < 0) { if (found) *found = false; return 0; }
  p = payload.indexOf(':', p + needle.length());
  if (p < 0) { if (found) *found = false; return 0; }
  p++;
  while (p < (int)payload.length() && isspace((unsigned char)payload[p])) p++;
  int e = p;
  while (e < (int)payload.length() && (isDigit(payload[e]) || payload[e] == '-')) e++;
  if (e == p) { if (found) *found = false; return 0; }
  if (found) *found = true;
  return payload.substring(p, e).toInt();
}

void publishMqttState() {
  // Matter callbacks may execute outside loop(); defer MQTT I/O to mqttLoop().
  mqttStateDirty = true;
}

void publishMqttStateNow() {
  if (!mqttClient.connected()) return;
  String payload = "{\"state\":\"";
  payload += lightOn ? "ON" : "OFF";
  payload += "\",\"brightness\":";
  payload += String((uint16_t)brightnessPercent * 255U / 100U);
  payload += ",\"effect\":\"" + jsonEscape(effects[currentEffect].name) + "\"}";
  mqttPublishRetainedText("light/state", payload.c_str(), "light/state", true);
  mqttPublishRetainedText("speed/state", String(effectSpeedPercent).c_str(), "speed/state", false);
  mqttPublishRetainedText("effect/state", effects[currentEffect].name, "effect/state", false);
  mqttPublishRetainedText("display/state", (hubDisplayEnabled && displayMatterOn) ? "ON" : "OFF", "display/state", false);
  mqttPublishRetainedText("display_brightness/state", String(displayBrightnessPercent).c_str(), "display_brightness/state", false);
  mqttPublishRetainedText("screen_layout/state", HUB_LAYOUT_NAMES[hubLayoutId], "screen_layout/state", false);
  mqttPublishRetainedText("screensaver/state", HUB_SAVER_NAMES[hubSaverId], "screensaver/state", false);
  static const char *orientationNames[] = {"Портрет", "Альбомная", "Портрет 180°", "Альбомная 180°"};
  mqttPublishRetainedText("display_orientation/state", orientationNames[hubOrientation], "display_orientation/state", false);
  publishMqttTelemetry();
  mqttStateDirty = false;
}

// MQTT Discovery JSON is built in fixed buffers. This deliberately avoids
// heap-allocating Arduino String concatenation in the reconnect/discovery path.
// A failed append invalidates the whole document; a partial document is never sent.
static constexpr size_t MQTT_DISCOVERY_PAYLOAD_CAPACITY = 2048;
static constexpr size_t MQTT_DISCOVERY_TOPIC_CAPACITY = 192;
static char mqttDiscoveryPayload[MQTT_DISCOVERY_PAYLOAD_CAPACITY];
static JsonDocument mqttDiscoveryValidationDoc;

class MqttJsonWriter {
public:
  MqttJsonWriter(char *buffer, size_t capacity) : buffer_(buffer), capacity_(capacity) {
    reset();
  }

  void reset() {
    length_ = 0;
    error_ = nullptr;
    if (buffer_ && capacity_) buffer_[0] = '\0';
    else error_ = "INVALID_OUTPUT_BUFFER";
  }

  bool good() const { return error_ == nullptr; }
  const char *error() const { return error_ ? error_ : "NONE"; }
  const char *data() const { return buffer_; }
  size_t length() const { return length_; }

  bool raw(const char *text) {
    if (!text) return fail("NULL_RAW_TEXT");
    return bytes(text, strlen(text));
  }

  bool character(char value) {
    return bytes(&value, 1);
  }

  bool quoted(const char *value) {
    if (!value) return fail("NULL_JSON_STRING");
    if (!character('"')) return false;
    static const char hex[] = "0123456789ABCDEF";
    for (const unsigned char *p = reinterpret_cast<const unsigned char *>(value); *p; ++p) {
      const unsigned char c = *p;
      if (c == '"' || c == '\\') {
        if (!character('\\') || !character((char)c)) return false;
      } else if (c == '\b') {
        if (!raw("\\b")) return false;
      } else if (c == '\f') {
        if (!raw("\\f")) return false;
      } else if (c == '\n') {
        if (!raw("\\n")) return false;
      } else if (c == '\r') {
        if (!raw("\\r")) return false;
      } else if (c == '\t') {
        if (!raw("\\t")) return false;
      } else if (c < 0x20) {
        char escaped[6] = {'\\', 'u', '0', '0', hex[c >> 4], hex[c & 0x0F]};
        if (!bytes(escaped, sizeof(escaped))) return false;
      } else {
        if (!character((char)c)) return false;
      }
    }
    return character('"');
  }

  bool beginField(bool &first, const char *key) {
    if (!first && !character(',')) return false;
    first = false;
    return quoted(key) && character(':');
  }

  bool stringField(bool &first, const char *key, const char *value) {
    return beginField(first, key) && quoted(value);
  }

  bool rawField(bool &first, const char *key, const char *value) {
    return beginField(first, key) && raw(value);
  }

private:
  char *buffer_;
  size_t capacity_;
  size_t length_ = 0;
  const char *error_ = nullptr;

  bool fail(const char *reason) {
    if (!error_) error_ = reason;
    return false;
  }

  bool bytes(const char *data, size_t count) {
    if (!good()) return false;
    if (!buffer_ || !capacity_ || (!data && count)) return fail("INVALID_BUFFER_OR_SOURCE");
    if (length_ >= capacity_ || count > capacity_ - 1 - length_) return fail("PAYLOAD_BUFFER_OVERFLOW");
    if (count) memcpy(buffer_ + length_, data, count);
    length_ += count;
    buffer_[length_] = '\0';
    return true;
  }
};

static void mqttDiscoveryReportFailure(const char *entity, const char *stage, const char *reason,
                                       const char *topic, const char *payload, size_t payloadLength,
                                       int itemIndex = -1);

static bool mqttValidateAnyJson(const char *entity, const char *topic,
                               const char *payload, size_t payloadLength) {
  if (!payload || payloadLength == 0 || payloadLength >= MQTT_DISCOVERY_PAYLOAD_CAPACITY) {
    mqttDiscoveryReportFailure(entity, "JSON_INPUT", "EMPTY_OR_OVERSIZED_PAYLOAD",
                               topic, payload, payloadLength);
    return false;
  }
  // A task-local scratch copy enables ArduinoJson zero-copy parsing. The
  // parsed strings remain valid until this validator returns; the MQTT source
  // buffer itself is never modified.
  char validationBuffer[MQTT_DISCOVERY_PAYLOAD_CAPACITY];
  memcpy(validationBuffer, payload, payloadLength);
  validationBuffer[payloadLength] = '\0';
  mqttDiscoveryValidationDoc.clear();
  DeserializationError parseError =
    deserializeJson(mqttDiscoveryValidationDoc, validationBuffer, payloadLength);
  if (parseError) {
    mqttDiscoveryReportFailure(entity, "JSON_PARSE", parseError.c_str(),
                               topic, payload, payloadLength);
    return false;
  }
  if (!mqttDiscoveryValidationDoc.is<JsonObject>()) {
    mqttDiscoveryReportFailure(entity, "JSON_SCHEMA", "ROOT_IS_NOT_OBJECT",
                               topic, payload, payloadLength);
    return false;
  }
  return true;
}

static bool mqttPublishRetainedText(const char *suffix, const char *payload,
                                    const char *entity, bool validateJson) {
  char topic[MQTT_DISCOVERY_TOPIC_CAPACITY] = {0};
  if (!mqttBuildTopicFixed(topic, sizeof(topic), suffix)) {
    mqttDiscoveryReportFailure(entity, "TOPIC_BUILD", "STATE_TOPIC_BUILD_FAILED",
                               nullptr, payload, payload ? strnlen(payload, MQTT_DISCOVERY_PAYLOAD_CAPACITY) : 0);
    return false;
  }
  if (!payload) {
    mqttDiscoveryReportFailure(entity, "PAYLOAD", "NULL_PAYLOAD_POINTER",
                               topic, nullptr, 0);
    return false;
  }
  const size_t payloadLength = strnlen(payload, MQTT_DISCOVERY_PAYLOAD_CAPACITY);
  if (payloadLength >= MQTT_DISCOVERY_PAYLOAD_CAPACITY) {
    mqttDiscoveryReportFailure(entity, "PAYLOAD", "PAYLOAD_NOT_TERMINATED_OR_TOO_LONG",
                               topic, nullptr, payloadLength);
    return false;
  }
  const size_t topicLength = strlen(topic);
  const size_t requiredPacketBytes = 5U + 2U + topicLength + payloadLength;
  const size_t mqttBufferSize = mqttClient.getBufferSize();
  if (requiredPacketBytes > mqttBufferSize) {
    mqttDiscoveryReportFailure(entity, "MQTT_PACKET_SIZE", "PACKET_EXCEEDS_PUBSUBCLIENT_BUFFER",
                               topic, payload, payloadLength);
    return false;
  }
  if (validateJson && !mqttValidateAnyJson(entity, topic, payload, payloadLength)) return false;
  if (!mqttClient.connected()) {
    mqttDiscoveryReportFailure(entity, "MQTT_PUBLISH", "CLIENT_NOT_CONNECTED",
                               topic, payload, payloadLength);
    return false;
  }
  if (!mqttClient.publish(topic, payload, true)) {
    mqttDiscoveryReportFailure(entity, "MQTT_PUBLISH", "PUBSUBCLIENT_RETURNED_FALSE",
                               topic, payload, payloadLength);
    return false;
  }
  return true;
}

static bool mqttSubscribeFixed(const char *suffix) {
  char topic[MQTT_DISCOVERY_TOPIC_CAPACITY] = {0};
  if (!mqttBuildTopicFixed(topic, sizeof(topic), suffix)) {
    mqttDiscoveryReportFailure("MQTT subscription", "TOPIC_BUILD", "SUBSCRIBE_TOPIC_BUILD_FAILED",
                               nullptr, nullptr, 0);
    return false;
  }
  if (!mqttClient.connected() || !mqttClient.subscribe(topic)) {
    mqttDiscoveryReportFailure("MQTT subscription", "SUBSCRIBE", "PUBSUBCLIENT_SUBSCRIBE_FAILED",
                               topic, nullptr, 0);
    return false;
  }
  return true;
}

static bool mqttBuildTopicFixed(char *out, size_t outSize, const char *suffix) {
  if (!out || outSize == 0 || !suffix || !suffix[0]) return false;
  char root[128] = {0};
  bool rootValid = false;
  if (mqttConfigMutex) xSemaphoreTake(mqttConfigMutex, portMAX_DELAY);
  const char *rootValue = mqttRoot.c_str();
  if (rootValue && rootValue[0]) {
    const size_t rootLength = strnlen(rootValue, sizeof(root));
    if (rootLength > 0 && rootLength < sizeof(root)) {
      memcpy(root, rootValue, rootLength + 1);
      rootValid = true;
    }
  }
  if (mqttConfigMutex) xSemaphoreGive(mqttConfigMutex);
  if (!rootValid) return false;
  const int written = snprintf(out, outSize, "%s/%s", root, suffix);
  return written > 0 && (size_t)written < outSize;
}

static bool mqttJsonAppendDevice(MqttJsonWriter &json, bool &first) {
  return json.beginField(first, "device") &&
    json.raw("{\"identifiers\":[\"GW-ESP32-001\"],\"name\":\"GoodWin Smart Hub\","
             "\"manufacturer\":\"GoodWin\",\"model\":\"ESP32 Smart Hub\",\"sw_version\":\"3.11.0\"}");
}

static void mqttDiscoveryReportFailure(const char *entity, const char *stage, const char *reason,
                                       const char *topic, const char *payload, size_t payloadLength,
                                       int itemIndex) {
  const UBaseType_t stackHwm = mqttWorkerTaskHandle ? uxTaskGetStackHighWaterMark(mqttWorkerTaskHandle) : 0;
  Serial.printf("[MQTT][DISCOVERY][ERROR] entity=%s stage=%s reason=%s item=%d topic=%s payload=%u "
                "mqttBuffer=%u heap=%u largest=%u minHeap=%u stackHWM=%u\n",
                entity ? entity : "<null>", stage ? stage : "<null>",
                reason ? reason : "<null>", itemIndex, topic ? topic : "<null>",
                (unsigned)payloadLength, (unsigned)mqttClient.getBufferSize(),
                (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMaxAllocHeap(),
                (unsigned)ESP.getMinFreeHeap(), (unsigned)stackHwm);
  if (payload && payloadLength) {
    Serial.println("[MQTT][DISCOVERY] rejected payload BEGIN");
    Serial.write(reinterpret_cast<const uint8_t *>(payload), payloadLength);
    Serial.println();
    Serial.println("[MQTT][DISCOVERY] rejected payload END");
  }
}

static bool mqttValidateDiscoveryJson(const char *entity, const char *topic,
                                      const char *payload, size_t payloadLength) {
  if (!payload || payloadLength == 0 || payloadLength >= MQTT_DISCOVERY_PAYLOAD_CAPACITY) {
    mqttDiscoveryReportFailure(entity, "JSON_INPUT", "EMPTY_OR_OVERSIZED_PAYLOAD",
                               topic, payload, payloadLength);
    return false;
  }
  // Use a local mutable copy for zero-copy parsing; keep the original payload
  // untouched for the subsequent MQTT publish.
  char validationBuffer[MQTT_DISCOVERY_PAYLOAD_CAPACITY];
  memcpy(validationBuffer, payload, payloadLength);
  validationBuffer[payloadLength] = '\0';
  mqttDiscoveryValidationDoc.clear();
  DeserializationError parseError =
    deserializeJson(mqttDiscoveryValidationDoc, validationBuffer, payloadLength);
  if (parseError) {
    mqttDiscoveryReportFailure(entity, "JSON_PARSE", parseError.c_str(),
                               topic, payload, payloadLength);
    return false;
  }
  if (!mqttDiscoveryValidationDoc.is<JsonObject>()) {
    mqttDiscoveryReportFailure(entity, "JSON_SCHEMA", "ROOT_IS_NOT_OBJECT",
                               topic, payload, payloadLength);
    return false;
  }

  JsonObject root = mqttDiscoveryValidationDoc.as<JsonObject>();
  const char *name = root["name"];
  const char *uniqueId = root["unique_id"];
  const char *stateTopic = root["state_topic"];
  if (!name || !name[0] || !uniqueId || !uniqueId[0] || !stateTopic || !stateTopic[0]) {
    mqttDiscoveryReportFailure(entity, "JSON_SCHEMA", "MISSING_REQUIRED_NAME_UNIQUE_ID_OR_STATE_TOPIC",
                               topic, payload, payloadLength);
    return false;
  }

  const char *arrayFields[] = {"effect_list", "options"};
  for (uint8_t field = 0; field < 2; ++field) {
    JsonVariant value = root[arrayFields[field]];
    if (value.isNull()) continue;
    if (!value.is<JsonArray>()) {
      mqttDiscoveryReportFailure(entity, "JSON_SCHEMA", "OPTIONS_FIELD_IS_NOT_ARRAY",
                                 topic, payload, payloadLength);
      return false;
    }
    JsonArray values = value.as<JsonArray>();
    uint16_t index = 0;
    for (JsonVariant item : values) {
      const char *option = item.as<const char *>();
      if (!option || !option[0]) {
        mqttDiscoveryReportFailure(entity, "JSON_SCHEMA", "EMPTY_OR_NON_STRING_ARRAY_ITEM",
                                   topic, payload, payloadLength, (int)index);
        return false;
      }
      ++index;
    }
    if (index == 0) {
      mqttDiscoveryReportFailure(entity, "JSON_SCHEMA", "EMPTY_OPTIONS_ARRAY",
                                 topic, payload, payloadLength);
      return false;
    }
  }
  return true;
}

static bool mqttPublishDiscoveryJson(const char *entity, const char *topic,
                                     MqttJsonWriter &json) {
  if (!json.good()) {
    mqttDiscoveryReportFailure(entity, "JSON_BUILD", json.error(), topic,
                               json.data(), json.length());
    return false;
  }
  const size_t payloadLength = json.length();
  if (!topic || !topic[0]) {
    mqttDiscoveryReportFailure(entity, "TOPIC_BUILD", "NULL_OR_EMPTY_TOPIC",
                               topic, json.data(), payloadLength);
    return false;
  }
  const size_t topicLength = strnlen(topic, MQTT_DISCOVERY_TOPIC_CAPACITY);
  if (topicLength == 0 || topicLength >= MQTT_DISCOVERY_TOPIC_CAPACITY) {
    mqttDiscoveryReportFailure(entity, "TOPIC_BUILD", "TOPIC_TOO_LONG_OR_UNTERMINATED",
                               topic, json.data(), payloadLength);
    return false;
  }

  // PubSubClient reserves up to MQTT_MAX_HEADER_SIZE (5) bytes plus the
  // two-byte topic length before the topic and payload.
  const size_t requiredPacketBytes = 5U + 2U + topicLength + payloadLength;
  const size_t mqttBufferSize = mqttClient.getBufferSize();
  if (requiredPacketBytes > mqttBufferSize) {
    mqttDiscoveryReportFailure(entity, "MQTT_PACKET_SIZE", "PACKET_EXCEEDS_PUBSUBCLIENT_BUFFER",
                               topic, json.data(), payloadLength);
    return false;
  }
  if (!mqttValidateDiscoveryJson(entity, topic, json.data(), payloadLength)) return false;
  if (!mqttClient.connected()) {
    mqttDiscoveryReportFailure(entity, "MQTT_PUBLISH", "CLIENT_NOT_CONNECTED",
                               topic, json.data(), payloadLength);
    return false;
  }

  // Both pointers are now known non-null, bounded, and NUL-terminated.
  if (!mqttClient.publish(topic, json.data(), true)) {
    mqttDiscoveryReportFailure(entity, "MQTT_PUBLISH", "PUBSUBCLIENT_RETURNED_FALSE",
                               topic, json.data(), payloadLength);
    return false;
  }
  const UBaseType_t stackHwm = mqttWorkerTaskHandle ? uxTaskGetStackHighWaterMark(mqttWorkerTaskHandle) : 0;
  LOG_M("[MQTT][DISCOVERY][OK] entity=%s payload=%u packet=%u/%u heap=%u largest=%u stackHWM=%u",
        entity, (unsigned)payloadLength, (unsigned)requiredPacketBytes,
        (unsigned)mqttBufferSize, (unsigned)ESP.getFreeHeap(),
        (unsigned)ESP.getMaxAllocHeap(), (unsigned)stackHwm);
  return true;
}

static bool mqttAppendStringArray(MqttJsonWriter &json, const char *entity,
                                  const char *topic, bool &firstField,
                                  const char *fieldName, const char *const *values, size_t count) {
  if (!json.beginField(firstField, fieldName) || !json.character('[')) {
    mqttDiscoveryReportFailure(entity, "JSON_BUILD", json.error(), topic,
                               json.data(), json.length());
    return false;
  }
  for (size_t i = 0; i < count; ++i) {
    if (!values || !values[i] || !values[i][0]) {
      mqttDiscoveryReportFailure(entity, "JSON_BUILD", "NULL_OR_EMPTY_ARRAY_VALUE",
                                 topic, json.data(), json.length(), (int)i);
      return false;
    }
    if ((i && !json.character(',')) || !json.quoted(values[i])) {
      mqttDiscoveryReportFailure(entity, "JSON_BUILD", json.error(), topic,
                                 json.data(), json.length(), (int)i);
      return false;
    }
  }
  if (!json.character(']')) {
    mqttDiscoveryReportFailure(entity, "JSON_BUILD", json.error(), topic,
                               json.data(), json.length());
    return false;
  }
  return true;
}

static bool mqttAppendEffectArray(MqttJsonWriter &json, const char *entity,
                                  const char *topic, bool &firstField, const char *fieldName) {
  if (!json.beginField(firstField, fieldName) || !json.character('[')) {
    mqttDiscoveryReportFailure(entity, "JSON_BUILD", json.error(), topic,
                               json.data(), json.length());
    return false;
  }
  for (uint8_t i = 0; i < FX_COUNT; ++i) {
    if (!effects[i].name || !effects[i].name[0]) {
      mqttDiscoveryReportFailure(entity, "EFFECT_LIST", "NULL_OR_EMPTY_EFFECT_NAME",
                                 topic, json.data(), json.length(), (int)i);
      return false;
    }
    if ((i && !json.character(',')) || !json.quoted(effects[i].name)) {
      mqttDiscoveryReportFailure(entity, "JSON_BUILD", json.error(), topic,
                                 json.data(), json.length(), (int)i);
      return false;
    }
  }
  if (!json.character(']')) {
    mqttDiscoveryReportFailure(entity, "JSON_BUILD", json.error(), topic,
                               json.data(), json.length());
    return false;
  }
  return true;
}

static bool publishMqttSensorDiscovery(const char *objectId, const char *name, const char *unit,
                                       const char *deviceClass, const char *icon) {
  if (!objectId || !objectId[0] || !name || !name[0]) {
    mqttDiscoveryReportFailure("sensor", "INPUT", "NULL_OR_EMPTY_OBJECT_ID_OR_NAME",
                               nullptr, nullptr, 0);
    return false;
  }
  char topic[MQTT_DISCOVERY_TOPIC_CAPACITY] = {0};
  char stateTopic[MQTT_DISCOVERY_TOPIC_CAPACITY] = {0};
  char availabilityTopic[MQTT_DISCOVERY_TOPIC_CAPACITY] = {0};
  char stateSuffix[96];
  const int suffixLength = snprintf(stateSuffix, sizeof(stateSuffix), "%s/state", objectId);
  const int discoveryLength = snprintf(topic, sizeof(topic),
                                       "homeassistant/sensor/goodwin_%s/config", objectId);
  if (suffixLength <= 0 || (size_t)suffixLength >= sizeof(stateSuffix) ||
      discoveryLength <= 0 || (size_t)discoveryLength >= sizeof(topic) ||
      !mqttBuildTopicFixed(stateTopic, sizeof(stateTopic), stateSuffix) ||
      !mqttBuildTopicFixed(availabilityTopic, sizeof(availabilityTopic), "availability")) {
    mqttDiscoveryReportFailure(name, "TOPIC_BUILD", "SENSOR_TOPIC_BUILD_FAILED",
                               topic, nullptr, 0);
    return false;
  }

  MqttJsonWriter json(mqttDiscoveryPayload, sizeof(mqttDiscoveryPayload));
  json.character('{');
  bool first = true;
  json.stringField(first, "name", name);
  char uniqueId[96];
  const int uniqueLength = snprintf(uniqueId, sizeof(uniqueId), "gw_esp_001_%s", objectId);
  if (uniqueLength <= 0 || (size_t)uniqueLength >= sizeof(uniqueId)) {
    mqttDiscoveryReportFailure(name, "JSON_BUILD", "UNIQUE_ID_TOO_LONG",
                               topic, json.data(), json.length());
    return false;
  }
  json.stringField(first, "unique_id", uniqueId);
  json.stringField(first, "state_topic", stateTopic);
  json.stringField(first, "availability_topic", availabilityTopic);
  json.stringField(first, "payload_available", "online");
  json.stringField(first, "payload_not_available", "offline");
  if (unit && unit[0]) json.stringField(first, "unit_of_measurement", unit);
  if (deviceClass && deviceClass[0]) json.stringField(first, "device_class", deviceClass);
  if (icon && icon[0]) json.stringField(first, "icon", icon);
  json.stringField(first, "state_class", "measurement");
  mqttJsonAppendDevice(json, first);
  json.character('}');
  return mqttPublishDiscoveryJson(name, topic, json);
}

bool publishMqttDiscovery() {
  if (!mqttClient.connected()) return false;

  char stateTopic[MQTT_DISCOVERY_TOPIC_CAPACITY] = {0};
  char commandTopic[MQTT_DISCOVERY_TOPIC_CAPACITY] = {0};
  char availabilityTopic[MQTT_DISCOVERY_TOPIC_CAPACITY] = {0};
  if (!mqttBuildTopicFixed(stateTopic, sizeof(stateTopic), "light/state") ||
      !mqttBuildTopicFixed(commandTopic, sizeof(commandTopic), "light/set") ||
      !mqttBuildTopicFixed(availabilityTopic, sizeof(availabilityTopic), "availability")) {
    mqttDiscoveryReportFailure("light.goodwin_smart_light", "TOPIC_BUILD",
                               "LIGHT_TOPIC_BUILD_FAILED", nullptr, nullptr, 0);
    return false;
  }

  // 1) MQTT light with the complete, checked effect list.
  {
    const char *topic = "homeassistant/light/goodwin_smart_light/config";
    MqttJsonWriter json(mqttDiscoveryPayload, sizeof(mqttDiscoveryPayload));
    json.character('{');
    bool first = true;
    json.stringField(first, "name", "GoodWin Smart Light");
    json.stringField(first, "default_entity_id", "light.goodwin_smart_light");
    json.stringField(first, "unique_id", "gw_esp_001_mqtt_light");
    json.stringField(first, "schema", "json");
    json.stringField(first, "state_topic", stateTopic);
    json.stringField(first, "command_topic", commandTopic);
    json.stringField(first, "availability_topic", availabilityTopic);
    json.stringField(first, "payload_available", "online");
    json.stringField(first, "payload_not_available", "offline");
    json.rawField(first, "brightness", "true");
    json.rawField(first, "brightness_scale", "255");
    json.rawField(first, "effect", "true");
    if (!mqttAppendEffectArray(json, "light.goodwin_smart_light", topic, first, "effect_list")) return false;
    json.rawField(first, "supported_color_modes", "[\"brightness\"]");
    mqttJsonAppendDevice(json, first);
    json.character('}');
    if (!mqttPublishDiscoveryJson("light.goodwin_smart_light", topic, json)) return false;
  }

  // 2) Dedicated effect selector, using the exact same validated effect table.
  {
    char effectState[MQTT_DISCOVERY_TOPIC_CAPACITY] = {0};
    char effectCommand[MQTT_DISCOVERY_TOPIC_CAPACITY] = {0};
    if (!mqttBuildTopicFixed(effectState, sizeof(effectState), "effect/state") ||
        !mqttBuildTopicFixed(effectCommand, sizeof(effectCommand), "effect/set")) {
      mqttDiscoveryReportFailure("select.goodwin_light_effect", "TOPIC_BUILD",
                                 "EFFECT_SELECT_TOPIC_BUILD_FAILED", nullptr, nullptr, 0);
      return false;
    }
    const char *topic = "homeassistant/select/goodwin_light_effect/config";
    MqttJsonWriter json(mqttDiscoveryPayload, sizeof(mqttDiscoveryPayload));
    json.character('{');
    bool first = true;
    json.stringField(first, "name", "GoodWin Light Effect");
    json.stringField(first, "unique_id", "gw_esp_001_light_effect");
    json.stringField(first, "state_topic", effectState);
    json.stringField(first, "command_topic", effectCommand);
    if (!mqttAppendEffectArray(json, "select.goodwin_light_effect", topic, first, "options")) return false;
    json.stringField(first, "availability_topic", availabilityTopic);
    json.stringField(first, "payload_available", "online");
    json.stringField(first, "payload_not_available", "offline");
    mqttJsonAppendDevice(json, first);
    json.character('}');
    if (!mqttPublishDiscoveryJson("select.goodwin_light_effect", topic, json)) return false;
  }

  // 3) Effect speed number.
  {
    char valueState[MQTT_DISCOVERY_TOPIC_CAPACITY] = {0};
    char valueCommand[MQTT_DISCOVERY_TOPIC_CAPACITY] = {0};
    if (!mqttBuildTopicFixed(valueState, sizeof(valueState), "speed/state") ||
        !mqttBuildTopicFixed(valueCommand, sizeof(valueCommand), "speed/set")) {
      mqttDiscoveryReportFailure("number.goodwin_effect_speed", "TOPIC_BUILD", "SPEED_TOPIC_BUILD_FAILED", nullptr, nullptr, 0);
      return false;
    }
    const char *topic = "homeassistant/number/goodwin_effect_speed/config";
    MqttJsonWriter json(mqttDiscoveryPayload, sizeof(mqttDiscoveryPayload));
    json.character('{');
    bool first = true;
    json.stringField(first, "name", "GoodWin Effect Speed");
    json.stringField(first, "unique_id", "gw_esp_001_effect_speed");
    json.stringField(first, "state_topic", valueState);
    json.stringField(first, "command_topic", valueCommand);
    json.rawField(first, "min", "25");
    json.rawField(first, "max", "300");
    json.rawField(first, "step", "5");
    json.stringField(first, "mode", "slider");
    json.stringField(first, "unit_of_measurement", "%");
    json.stringField(first, "icon", "mdi:speedometer");
    mqttJsonAppendDevice(json, first);
    json.character('}');
    if (!mqttPublishDiscoveryJson("number.goodwin_effect_speed", topic, json)) return false;
  }

  // 4) Display switch.
  {
    char valueState[MQTT_DISCOVERY_TOPIC_CAPACITY] = {0};
    char valueCommand[MQTT_DISCOVERY_TOPIC_CAPACITY] = {0};
    if (!mqttBuildTopicFixed(valueState, sizeof(valueState), "display/state") ||
        !mqttBuildTopicFixed(valueCommand, sizeof(valueCommand), "display/set")) {
      mqttDiscoveryReportFailure("switch.goodwin_display", "TOPIC_BUILD", "DISPLAY_TOPIC_BUILD_FAILED", nullptr, nullptr, 0);
      return false;
    }
    const char *topic = "homeassistant/switch/goodwin_display/config";
    MqttJsonWriter json(mqttDiscoveryPayload, sizeof(mqttDiscoveryPayload));
    json.character('{');
    bool first = true;
    json.stringField(first, "name", "GoodWin Display");
    json.stringField(first, "unique_id", "gw_esp_001_display");
    json.stringField(first, "state_topic", valueState);
    json.stringField(first, "command_topic", valueCommand);
    json.stringField(first, "payload_on", "ON");
    json.stringField(first, "payload_off", "OFF");
    json.stringField(first, "availability_topic", availabilityTopic);
    json.stringField(first, "payload_available", "online");
    json.stringField(first, "payload_not_available", "offline");
    mqttJsonAppendDevice(json, first);
    json.character('}');
    if (!mqttPublishDiscoveryJson("switch.goodwin_display", topic, json)) return false;
  }

  // 5) Display brightness number.
  {
    char valueState[MQTT_DISCOVERY_TOPIC_CAPACITY] = {0};
    char valueCommand[MQTT_DISCOVERY_TOPIC_CAPACITY] = {0};
    if (!mqttBuildTopicFixed(valueState, sizeof(valueState), "display_brightness/state") ||
        !mqttBuildTopicFixed(valueCommand, sizeof(valueCommand), "display_brightness/set")) {
      mqttDiscoveryReportFailure("number.goodwin_display_brightness", "TOPIC_BUILD", "DISPLAY_BRIGHTNESS_TOPIC_BUILD_FAILED", nullptr, nullptr, 0);
      return false;
    }
    const char *topic = "homeassistant/number/goodwin_display_brightness/config";
    MqttJsonWriter json(mqttDiscoveryPayload, sizeof(mqttDiscoveryPayload));
    json.character('{');
    bool first = true;
    json.stringField(first, "name", "GoodWin Display Brightness");
    json.stringField(first, "unique_id", "gw_esp_001_display_brightness");
    json.stringField(first, "state_topic", valueState);
    json.stringField(first, "command_topic", valueCommand);
    json.rawField(first, "min", "1");
    json.rawField(first, "max", "100");
    json.rawField(first, "step", "1");
    json.stringField(first, "mode", "slider");
    json.stringField(first, "unit_of_measurement", "%");
    json.stringField(first, "availability_topic", availabilityTopic);
    json.stringField(first, "payload_available", "online");
    json.stringField(first, "payload_not_available", "offline");
    mqttJsonAppendDevice(json, first);
    json.character('}');
    if (!mqttPublishDiscoveryJson("number.goodwin_display_brightness", topic, json)) return false;
  }

  // 6) Screen layout selector.
  {
    char valueState[MQTT_DISCOVERY_TOPIC_CAPACITY] = {0};
    char valueCommand[MQTT_DISCOVERY_TOPIC_CAPACITY] = {0};
    if (!mqttBuildTopicFixed(valueState, sizeof(valueState), "screen_layout/state") ||
        !mqttBuildTopicFixed(valueCommand, sizeof(valueCommand), "screen_layout/set")) {
      mqttDiscoveryReportFailure("select.goodwin_screen_layout", "TOPIC_BUILD", "SCREEN_LAYOUT_TOPIC_BUILD_FAILED", nullptr, nullptr, 0);
      return false;
    }
    const char *topic = "homeassistant/select/goodwin_screen_layout/config";
    MqttJsonWriter json(mqttDiscoveryPayload, sizeof(mqttDiscoveryPayload));
    json.character('{');
    bool first = true;
    json.stringField(first, "name", "GoodWin Screen Layout");
    json.stringField(first, "unique_id", "gw_esp_001_screen_layout");
    json.stringField(first, "state_topic", valueState);
    json.stringField(first, "command_topic", valueCommand);
    if (!mqttAppendStringArray(json, "select.goodwin_screen_layout", topic, first,
                               "options", HUB_LAYOUT_NAMES, HUB_LAYOUT_COUNT)) return false;
    json.stringField(first, "availability_topic", availabilityTopic);
    json.stringField(first, "payload_available", "online");
    json.stringField(first, "payload_not_available", "offline");
    mqttJsonAppendDevice(json, first);
    json.character('}');
    if (!mqttPublishDiscoveryJson("select.goodwin_screen_layout", topic, json)) return false;
  }

  // 7) Screensaver selector.
  {
    char valueState[MQTT_DISCOVERY_TOPIC_CAPACITY] = {0};
    char valueCommand[MQTT_DISCOVERY_TOPIC_CAPACITY] = {0};
    if (!mqttBuildTopicFixed(valueState, sizeof(valueState), "screensaver/state") ||
        !mqttBuildTopicFixed(valueCommand, sizeof(valueCommand), "screensaver/set")) {
      mqttDiscoveryReportFailure("select.goodwin_screensaver", "TOPIC_BUILD", "SCREENSAVER_TOPIC_BUILD_FAILED", nullptr, nullptr, 0);
      return false;
    }
    const char *topic = "homeassistant/select/goodwin_screensaver/config";
    MqttJsonWriter json(mqttDiscoveryPayload, sizeof(mqttDiscoveryPayload));
    json.character('{');
    bool first = true;
    json.stringField(first, "name", "GoodWin Screensaver");
    json.stringField(first, "unique_id", "gw_esp_001_screensaver");
    json.stringField(first, "state_topic", valueState);
    json.stringField(first, "command_topic", valueCommand);
    if (!mqttAppendStringArray(json, "select.goodwin_screensaver", topic, first,
                               "options", HUB_SAVER_NAMES, HUB_SAVER_COUNT)) return false;
    json.stringField(first, "availability_topic", availabilityTopic);
    json.stringField(first, "payload_available", "online");
    json.stringField(first, "payload_not_available", "offline");
    mqttJsonAppendDevice(json, first);
    json.character('}');
    if (!mqttPublishDiscoveryJson("select.goodwin_screensaver", topic, json)) return false;
  }

  // 8) Display orientation selector.
  {
    static const char *orientationNames[] = {"Портрет", "Альбомная", "Портрет 180°", "Альбомная 180°"};
    char valueState[MQTT_DISCOVERY_TOPIC_CAPACITY] = {0};
    char valueCommand[MQTT_DISCOVERY_TOPIC_CAPACITY] = {0};
    if (!mqttBuildTopicFixed(valueState, sizeof(valueState), "display_orientation/state") ||
        !mqttBuildTopicFixed(valueCommand, sizeof(valueCommand), "display_orientation/set")) {
      mqttDiscoveryReportFailure("select.goodwin_display_orientation", "TOPIC_BUILD", "DISPLAY_ORIENTATION_TOPIC_BUILD_FAILED", nullptr, nullptr, 0);
      return false;
    }
    const char *topic = "homeassistant/select/goodwin_display_orientation/config";
    MqttJsonWriter json(mqttDiscoveryPayload, sizeof(mqttDiscoveryPayload));
    json.character('{');
    bool first = true;
    json.stringField(first, "name", "GoodWin Display Orientation");
    json.stringField(first, "unique_id", "gw_esp_001_display_orientation");
    json.stringField(first, "state_topic", valueState);
    json.stringField(first, "command_topic", valueCommand);
    if (!mqttAppendStringArray(json, "select.goodwin_display_orientation", topic, first,
                               "options", orientationNames, 4)) return false;
    json.stringField(first, "availability_topic", availabilityTopic);
    json.stringField(first, "payload_available", "online");
    json.stringField(first, "payload_not_available", "offline");
    mqttJsonAppendDevice(json, first);
    json.character('}');
    if (!mqttPublishDiscoveryJson("select.goodwin_display_orientation", topic, json)) return false;
  }

  // Sensor Discovery configs.
  if (!publishMqttSensorDiscovery("indoor_temperature","GoodWin Indoor Temperature","°C","temperature","mdi:thermometer")) return false;
  if (!publishMqttSensorDiscovery("indoor_humidity","GoodWin Indoor Humidity","%","humidity","mdi:water-percent")) return false;
  if (!publishMqttSensorDiscovery("outdoor_temperature","GoodWin Outdoor Temperature","°C","temperature","mdi:thermometer")) return false;
  if (!publishMqttSensorDiscovery("outdoor_humidity","GoodWin Outdoor Humidity","%","humidity","mdi:water-percent")) return false;
  if (!publishMqttSensorDiscovery("feels_like_temperature","GoodWin Feels Like Temperature","°C","temperature","mdi:thermometer-lines")) return false;
  if (!publishMqttSensorDiscovery("outdoor_pressure","GoodWin Outdoor Pressure","hPa","pressure","mdi:gauge")) return false;
  if (!publishMqttSensorDiscovery("wind_speed","GoodWin Wind Speed","km/h","wind_speed","mdi:weather-windy")) return false;
  if (!publishMqttSensorDiscovery("wind_direction","GoodWin Wind Direction","°","","mdi:compass")) return false;
  if (!publishMqttSensorDiscovery("cloud_cover","GoodWin Cloud Cover","%","","mdi:weather-cloudy")) return false;
  if (!publishMqttSensorDiscovery("uv_index","GoodWin UV Index","","","mdi:sunglasses")) return false;
  if (!publishMqttSensorDiscovery("precipitation_probability","GoodWin Precipitation Probability","%","","mdi:weather-rainy")) return false;
  if (!publishMqttSensorDiscovery("precipitation_mm","GoodWin Precipitation","mm","precipitation","mdi:weather-pouring")) return false;
  if (!publishMqttSensorDiscovery("wifi_rssi","GoodWin WiFi Signal","dBm","signal_strength","mdi:wifi")) return false;
  if (!publishMqttSensorDiscovery("uptime","GoodWin Uptime","s","duration","mdi:timer-outline")) return false;
  if (!publishMqttSensorDiscovery("free_heap","GoodWin Free Heap","B","","mdi:memory")) return false;
  if (!publishMqttSensorDiscovery("min_free_heap","GoodWin Minimum Free Heap","B","","mdi:memory")) return false;
  if (!publishMqttSensorDiscovery("largest_heap_block","GoodWin Largest Heap Block","B","","mdi:memory")) return false;
  if (!publishMqttSensorDiscovery("cpu_freq_mhz","GoodWin CPU Frequency","MHz","","mdi:chip")) return false;
  if (!publishMqttSensorDiscovery("chip_temp_c","GoodWin Chip Temperature","°C","temperature","mdi:thermometer")) return false;
  if (!publishMqttSensorDiscovery("psram_free","GoodWin Free PSRAM","B","","mdi:memory")) return false;
  if (!publishMqttSensorDiscovery("tft_fps","GoodWin TFT FPS","fps","","mdi:monitor")) return false;
  if (!publishMqttSensorDiscovery("tft_draw_us","GoodWin TFT Draw Time","µs","","mdi:timer-outline")) return false;

  LOG_M("[MQTT][DISCOVERY] all 30 entities published and JSON-validated");
  return true;
}

void publishMqttTelemetry() {
  if (!mqttClient.connected()) return;
  auto pub = [&](const char *suffix, const String &value) {
    char stateSuffix[96];
    const int written = snprintf(stateSuffix, sizeof(stateSuffix), "%s/state", suffix ? suffix : "");
    if (written <= 0 || (size_t)written >= sizeof(stateSuffix)) {
      mqttDiscoveryReportFailure(suffix, "TOPIC_BUILD", "TELEMETRY_SUFFIX_TOO_LONG",
                                 nullptr, value.c_str(), value.length());
      return;
    }
    mqttPublishRetainedText(stateSuffix, value.c_str(), suffix, false);
  };
  pub("indoor_temperature", sensorValid ? String(indoorTempC,1) : String("unknown"));
  pub("indoor_humidity", sensorValid ? String(indoorHumidity,1) : String("unknown"));
  pub("outdoor_temperature", weatherValid ? String(outdoorTempC,1) : String("unknown"));
  pub("outdoor_humidity", weatherValid && !isnan(outdoorHumidity) ? String(outdoorHumidity,1) : String("unknown"));
  pub("feels_like_temperature", weatherValid && !isnan(outdoorFeelsLikeC) ? String(outdoorFeelsLikeC,1) : String("unknown"));
  pub("outdoor_pressure", weatherValid && !isnan(outdoorPressureHpa) ? String(outdoorPressureHpa,1) : String("unknown"));
  pub("wind_speed", weatherValid && !isnan(outdoorWindSpeedKmh) ? String(outdoorWindSpeedKmh,1) : String("unknown"));
  pub("wind_direction", weatherValid && !isnan(outdoorWindDirection) ? String(outdoorWindDirection,0) : String("unknown"));
  pub("cloud_cover", weatherValid && !isnan(outdoorCloudCover) ? String(outdoorCloudCover,0) : String("unknown"));
  pub("uv_index", weatherValid && !isnan(outdoorUvIndex) ? String(outdoorUvIndex,1) : String("unknown"));
  pub("precipitation_probability", weatherValid && outdoorPrecipProbability>=0 ? String(outdoorPrecipProbability) : String("unknown"));
  pub("precipitation_mm", weatherValid && !isnan(outdoorPrecipMm) ? String(outdoorPrecipMm,1) : String("unknown"));
  pub("wifi_rssi", WiFi.status()==WL_CONNECTED ? String(WiFi.RSSI()) : String("unknown"));
  pub("uptime", String(millis()/1000UL));
  pub("free_heap", String(ESP.getFreeHeap()));
  pub("min_free_heap", String(ESP.getMinFreeHeap()));
  pub("largest_heap_block", String(ESP.getMaxAllocHeap()));
  pub("cpu_freq_mhz", String(ESP.getCpuFreqMHz()));
  pub("chip_temp_c", (isnan(goodwinReadChipTemperatureC()) ? String("unknown") : String(goodwinReadChipTemperatureC(), 1)));
  pub("psram_free", String(ESP.getFreePsram()));
  pub("tft_fps", String(hubTestMeasuredFps));
  pub("tft_draw_us", String(hubTestDrawUsLast));
}
static bool persistHubConfigSnapshot() {
  // Snapshot volatile UI state briefly; never hold the spinlock during Flash I/O.
  uint8_t layout, saver, orientation, displayBrightness, testFps;
  uint16_t idleSeconds;
  bool displayEnabled, displayOn;
  portENTER_CRITICAL(&hubDataMux);
  layout = hubLayoutId;
  saver = hubSaverId;
  orientation = hubOrientation;
  idleSeconds = hubSaverIdleSeconds;
  displayEnabled = hubDisplayEnabled;
  displayOn = displayMatterOn;
  displayBrightness = displayBrightnessPercent;
  testFps = hubTestFpsTarget;
  portEXIT_CRITICAL(&hubDataMux);
  const uint8_t weatherSource = weatherSourceMode;

  if (!statePrefs.begin("hubcfg", false)) {
    LOG_ERR("Hub config NVS namespace unavailable; pending settings remain in RAM");
    return false;
  }
  bool ok = true;
  if (statePrefs.getUChar("layout", 0xFF) != layout) ok = (statePrefs.putUChar("layout", layout) == 1) && ok;
  if (statePrefs.getUChar("saver", 0xFF) != saver) ok = (statePrefs.putUChar("saver", saver) == 1) && ok;
  if (statePrefs.getUShort("idleSec", 0xFFFF) != idleSeconds) ok = (statePrefs.putUShort("idleSec", idleSeconds) == 2) && ok;
  if (statePrefs.getUChar("orient", 0xFF) != orientation) ok = (statePrefs.putUChar("orient", orientation) == 1) && ok;
  if (statePrefs.getBool("display", !displayEnabled) != displayEnabled) ok = (statePrefs.putBool("display", displayEnabled) == 1) && ok;
  if (statePrefs.getBool("dispOn", !displayOn) != displayOn) ok = (statePrefs.putBool("dispOn", displayOn) == 1) && ok;
  if (statePrefs.getUChar("dispBri", 0xFF) != displayBrightness) ok = (statePrefs.putUChar("dispBri", displayBrightness) == 1) && ok;
  if (statePrefs.getUChar("testFps", 0xFF) != testFps) ok = (statePrefs.putUChar("testFps", testFps) == 1) && ok;
  if (statePrefs.getUChar("wxsrc", 0xFF) != weatherSource) ok = (statePrefs.putUChar("wxsrc", weatherSource) == 1) && ok;
  statePrefs.end();
  if (!ok) LOG_ERR("Hub config NVS write incomplete; runtime settings retained for retry");
  return ok;
}

void persistHubConfigFromMqtt() {
  (void)persistHubConfigSnapshot();
}

void applyMqttDisplayState(bool enabled) {
  hubMarkActivity();
  hubDisplayEnabled = enabled;
  displayMatterOn = enabled;
  if (!enabled) hubSaverActive = false;
  hubDisplayDirty = true;
  if (matterStarted) DisplayDimmer.setOnOff(enabled);
  writeDisplayBacklight();
  persistHubConfigFromMqtt();
}

void applyMqttDisplayBrightness(int value) {
  hubMarkActivity();
  displayBrightnessPercent = (uint8_t)constrain(value, 1, 100);
  if (matterStarted) DisplayDimmer.setBrightness(percentToMatter(displayBrightnessPercent));
  writeDisplayBacklight();
  persistHubConfigFromMqtt();
}

void applyMqttScreenLayout(const String &value) {
  for (uint8_t i = 0; i < HUB_LAYOUT_COUNT; ++i) {
    if (value == HUB_LAYOUT_NAMES[i]) {
      hubMarkActivity();
      hubLayoutId = i;
      hubDisplayDirty = true;
      persistHubConfigFromMqtt();
      return;
    }
  }
}

void applyMqttScreensaver(const String &value) {
  for (uint8_t i = 0; i < HUB_SAVER_COUNT; ++i) {
    if (value == HUB_SAVER_NAMES[i]) {
      hubMarkActivity();
      hubSaverId = i;
      hubSaverActive = false;
      hubDisplayDirty = true;
      persistHubConfigFromMqtt();
      return;
    }
  }
}

void applyMqttDisplayOrientation(const String &value) {
  static const char *orientationNames[] = {"Портрет", "Альбомная", "Портрет 180°", "Альбомная 180°"};
  for (uint8_t i = 0; i < 4; ++i) {
    if (value == orientationNames[i]) {
      hubMarkActivity();
      hubOrientation = i;
      hubRenderTarget = &hubDisplay;
      hubDisplay.setRotation(hubOrientation);
      hubDisplay.fillScreen(0x0000);
      hubDisplayDirty = true;
      LOG_B("TFT rotation changed via MQTT: %u, dimensions=%dx%d", hubOrientation, hubDisplay.width(), hubDisplay.height());
      persistHubConfigFromMqtt();
      return;
    }
  }
}

void mqttCallback(char *topic, uint8_t *payload, unsigned int length) {
  if (!mqttCommandQueue || !topic || strlen(topic) >= sizeof(MqttQueuedCommand::topic) || length >= sizeof(MqttQueuedCommand::payload)) { ++mqttCommandDrops; return; }
  MqttQueuedCommand command = {};
  strlcpy(command.topic, topic, sizeof(command.topic));
  memcpy(command.payload, payload, length);
  command.payload[length] = 0;
  if (xQueueSend(mqttCommandQueue, &command, 0) != pdTRUE) ++mqttCommandDrops;
}
void processMqttCommands() {
  if (!mqttCommandQueue) return;
  MqttQueuedCommand command;
  uint8_t processed = 0;
  while (processed < 3 && xQueueReceive(mqttCommandQueue, &command, 0) == pdTRUE) {
    String body(command.payload); body.trim();
    applyMqttCommand(String(command.topic), body);
    ++processed;
  }
}
void applyMqttCommand(const String &topicName, const String &body) {
  if (topicName == mqttTopic("light/set")) {
    const String state = mqttJsonString(body, "state");
    if (state == "OFF") setPower(false);
    else if (state == "ON" && !lightOn) setPower(true);

    bool hasBrightness = false;
    const long b = mqttJsonNumber(body, "brightness", &hasBrightness);
    if (hasBrightness) {
      if (b <= 0) setPower(false);
      else setBrightness((uint8_t)constrain((int)lroundf((float)b * 100.0f / 255.0f), 1, 100));
    }

    const String effectName = mqttJsonString(body, "effect");
    if (!effectName.isEmpty()) {
      for (uint8_t i = 0; i < FX_COUNT; ++i) {
        if (effectName == effects[i].name) { setEffect(i); break; }
      }
    }
    publishMqttState();
  } else if (topicName == mqttTopic("speed/set")) {
    setEffectSpeed((uint16_t)constrain(body.toInt(), 25, 300));
    publishMqttState();
  } else if (topicName == mqttTopic("effect/set")) {
    for (uint8_t i = 0; i < FX_COUNT; ++i) {
      if (body == effects[i].name) {
        setEffect(i);
        break;
      }
    }
    publishMqttState();
  } else if (topicName == mqttTopic("display/set")) {
    if (body == "ON" || body == "1" || body == "true") applyMqttDisplayState(true);
    else if (body == "OFF" || body == "0" || body == "false") applyMqttDisplayState(false);
    publishMqttState();
  } else if (topicName == mqttTopic("display_brightness/set")) {
    applyMqttDisplayBrightness(body.toInt());
    publishMqttState();
  } else if (topicName == mqttTopic("screen_layout/set")) {
    applyMqttScreenLayout(body);
    publishMqttState();
  } else if (topicName == mqttTopic("screensaver/set")) {
    applyMqttScreensaver(body);
    publishMqttState();
  } else if (topicName == mqttTopic("display_orientation/set")) {
    applyMqttDisplayOrientation(body);
    publishMqttState();
  }
}

void loadMqttConfig() {
  // NVS access may wait on flash operations. Never hold the application mutex
  // while touching flash: the MQTT worker must remain able to snapshot config.
  Preferences prefs;
  if (!prefs.begin("mqttcfg", true)) {
    LOG_W("MQTT config namespace is absent or not readable; using safe defaults");
    return;
  }

  bool enabled = prefs.getBool("enabled", false);
  String host = prefs.getString("host", "");
  uint16_t port = prefs.getUShort("port", MQTT_DEFAULT_PORT);
  String user = prefs.getString("user", "");
  String password = prefs.getString("pass", "");
  String root = prefs.getString("root", MQTT_DEFAULT_ROOT);
  prefs.end();

  if (port == 0) port = MQTT_DEFAULT_PORT;
  host.trim();
  user.trim();
  root.trim();
  while (root.startsWith("/")) root.remove(0, 1);
  while (root.endsWith("/")) root.remove(root.length() - 1);
  if (root.isEmpty()) root = MQTT_DEFAULT_ROOT;

  if (mqttConfigMutex) xSemaphoreTake(mqttConfigMutex, portMAX_DELAY);
  mqttEnabled = enabled;
  mqttHost = host;
  mqttPort = port;
  mqttUser = user;
  mqttPassword = password;
  mqttRoot = root;
  if (mqttConfigMutex) xSemaphoreGive(mqttConfigMutex);
}

bool mqttConfigured() {
  if (mqttConfigMutex) xSemaphoreTake(mqttConfigMutex, portMAX_DELAY);
  const bool configured = mqttEnabled && !mqttHost.isEmpty() && mqttPort > 0 && !mqttRoot.isEmpty();
  if (mqttConfigMutex) xSemaphoreGive(mqttConfigMutex);
  return configured;
}

void setupMqtt() {
#if !GOODWIN_ENABLE_MQTT
  mqttConnectedSnapshot = false;
  mqttLastError = "MQTT временно отключён для проверки HTTP";
  LOG_M("MQTT temporarily disabled; no MQTT buffers, mutexes, queue or worker task allocated");
  return;
#endif
  mqttConfigMutex = xSemaphoreCreateMutex();
  mqttStatusMutex = xSemaphoreCreateMutex();
  loadMqttConfig();
  mqttCommandQueue = xQueueCreate(8, sizeof(MqttQueuedCommand));
  if (!mqttConfigMutex || !mqttStatusMutex || !mqttCommandQueue) {
    LOG_ERR("MQTT worker resources allocation failed");
    setMqttStatus("Недостаточно памяти для MQTT worker");
    return;
  }
  mqttClient.setCallback(mqttCallback);
  if (!mqttClient.setBufferSize(3072)) LOG_ERR("MQTT packet buffer allocation failed (3072 bytes)");
  else LOG_M("MQTT packet buffer READY: 3072 bytes");
  mqttClient.setKeepAlive(30);
  mqttNetwork.setTimeout(1000);
  mqttClient.setSocketTimeout(1);
  setMqttStatus(mqttConfigured() ? "Ожидание подключения" : (mqttEnabled ? "Укажи адрес брокера" : "MQTT выключен"));
  if (mqttConfigured()) mqttClient.setServer(mqttHost.c_str(), mqttPort);
  const BaseType_t created = xTaskCreatePinnedToCore(mqttWorkerTask, "mqttWorker", 8192, nullptr, 1, &mqttWorkerTaskHandle, 0);
  if (created != pdPASS) { mqttWorkerTaskHandle = nullptr; LOG_ERR("MQTT worker task creation failed"); setMqttStatus("Не удалось запустить MQTT worker"); return; }
  LOG_M("MQTT worker started on core 0; main loop has no MQTT network I/O");
}

bool mqttConnectNow() {
  if (WiFi.status() != WL_CONNECTED) { setMqttStatus("Нет подключения к Wi-Fi"); return false; }
  String host, user, password;
  uint16_t port = MQTT_DEFAULT_PORT;
  bool enabled = false;
  if (mqttConfigMutex) xSemaphoreTake(mqttConfigMutex, portMAX_DELAY);
  host = mqttHost; user = mqttUser; password = mqttPassword; port = mqttPort; enabled = mqttEnabled;
  if (mqttConfigMutex) xSemaphoreGive(mqttConfigMutex);
  const char *hostPtr = host.c_str();
  if (!enabled || !hostPtr || !hostPtr[0] || port == 0) {
    setMqttStatus(enabled ? "Не указан адрес брокера" : "MQTT выключен");
    LOG_ERR("[MQTT] connect aborted: empty or invalid broker host");
    return false;
  }
  if (mqttClient.connected()) return true;
  mqttClient.setServer(hostPtr, port);
  char clientId[24];
  const uint32_t chipId = (uint32_t)ESP.getEfuseMac();
  const int clientIdLength = snprintf(clientId, sizeof(clientId), "GoodWin-%lx", (unsigned long)chipId);
  if (clientIdLength <= 0 || (size_t)clientIdLength >= sizeof(clientId)) {
    setMqttStatus("Ошибка MQTT: не удалось сформировать Client ID");
    LOG_ERR("[MQTT] connect aborted: invalid Client ID");
    return false;
  }
  const bool auth = !user.isEmpty();
  const char *userPtr = user.c_str();
  const char *passwordPtr = password.c_str();
  if (auth && (!userPtr || !passwordPtr)) {
    setMqttStatus("Ошибка MQTT: не удалось прочитать учетные данные");
    LOG_ERR("[MQTT] connect aborted: null authentication pointer");
    return false;
  }
  char availabilityTopic[MQTT_DISCOVERY_TOPIC_CAPACITY] = {0};
  if (!mqttBuildTopicFixed(availabilityTopic, sizeof(availabilityTopic), "availability")) {
    setMqttStatus("Ошибка MQTT: не удалось сформировать availability topic");
    LOG_ERR("[MQTT] connect aborted: invalid availability topic");
    return false;
  }
  const bool ok = mqttClient.connect(clientId, auth ? userPtr : nullptr,
    auth ? passwordPtr : nullptr, availabilityTopic, 0, true, "offline");
  if (ok) {
    setMqttStatus("Подключено");
    LOG_M("MQTT connected to %s:%u", host.c_str(), port);
    mqttPublishRetainedText("availability", "online", "availability", false);
    mqttSubscribeFixed("light/set");
    mqttSubscribeFixed("speed/set");
    mqttSubscribeFixed("effect/set");
    mqttSubscribeFixed("display/set");
    mqttSubscribeFixed("display_brightness/set");
    mqttSubscribeFixed("screen_layout/set");
    mqttSubscribeFixed("screensaver/set");
    mqttSubscribeFixed("display_orientation/set");
    mqttDiscoveryPending = !publishMqttDiscovery();
    mqttDiscoveryRetryAt = millis() + 30000UL;
    if (mqttDiscoveryPending) LOG_ERR("MQTT Discovery incomplete; retry scheduled in 30 seconds");
    publishMqttStateNow();
  } else {
    setMqttStatus("Ошибка MQTT: " + String(mqttClient.state()));
    LOG_W("MQTT connect failed, state=%d", mqttClient.state());
  }
  return ok;
}

void mqttWorkerTask(void *parameter) {
  (void)parameter;
  uint32_t lastAttempt = 0, lastTelemetryAt = 0;
  bool forceAttempt = true;
  for (;;) {
    const uint32_t startedAt = millis();
    if (mqttReconfigureRequested) {
      mqttReconfigureRequested = false;
      if (mqttClient.connected()) { mqttPublishRetainedText("availability", "offline", "availability", false); mqttClient.disconnect(); }
      loadMqttConfig();
      if (mqttConfigured()) { mqttClient.setServer(mqttHost.c_str(), mqttPort); setMqttStatus("Настройки обновлены · подключение…"); }
      else setMqttStatus(mqttEnabled ? "Укажи адрес брокера" : "MQTT выключен");
      mqttConnectedSnapshot = false; forceAttempt = true;
    }
    if (mqttTestRequested) { mqttTestRequested = false; forceAttempt = true; }
    if (!mqttConfigured() || WiFi.status() != WL_CONNECTED) {
      mqttConnectedSnapshot = false; vTaskDelay(pdMS_TO_TICKS(100)); continue;
    }
    if (!mqttClient.connected() && (forceAttempt || (uint32_t)(millis()-lastAttempt)>=30000UL)) {
      forceAttempt = false; lastAttempt = millis(); mqttConnectNow();
    }
    if (mqttClient.connected()) {
      mqttConnectedSnapshot = true;
      mqttClient.loop();
      if (mqttDiscoveryPending && (int32_t)(millis() - mqttDiscoveryRetryAt) >= 0) {
        mqttDiscoveryPending = !publishMqttDiscovery();
        mqttDiscoveryRetryAt = millis() + 30000UL;
        if (mqttDiscoveryPending) LOG_ERR("MQTT Discovery retry incomplete; next retry in 30 seconds");
      }
      if (mqttStateDirty) publishMqttStateNow();
      if ((uint32_t)(millis()-lastTelemetryAt)>=30000UL) { lastTelemetryAt=millis(); publishMqttTelemetry(); }
    } else mqttConnectedSnapshot = false;
    mqttWorkerLastLoopMs = millis()-startedAt;
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}
void mqttLoop() { /* MQTT I/O is owned by mqttWorkerTask. */ }

void handleMqttConfigGet() {
  bool enabled, passwordSet;
  uint16_t port;
  String host, user, root;
  if (mqttConfigMutex) xSemaphoreTake(mqttConfigMutex, portMAX_DELAY);
  enabled = mqttEnabled; port = mqttPort; host = mqttHost; user = mqttUser; root = mqttRoot; passwordSet = !mqttPassword.isEmpty();
  if (mqttConfigMutex) xSemaphoreGive(mqttConfigMutex);
  String json = "{\"enabled\":" + String(enabled ? "true" : "false");
  json += ",\"host\":\"" + jsonEscape(host) + "\",\"port\":" + String(port);
  json += ",\"user\":\"" + jsonEscape(user) + "\",\"root\":\"" + jsonEscape(root);
  json += "\",\"passwordSet\":" + String(passwordSet ? "true" : "false") + "}";
  server.send(200, "application/json; charset=utf-8", json);
}

void handleMqttSave() {
  const bool enabled = server.hasArg("enabled") && server.arg("enabled") == "1";
  String host = server.arg("host"); host.trim();
  String user = server.arg("user"); user.trim();
  String root = server.arg("root"); root.trim();
  int port = server.arg("port").toInt();
  if (port < 1 || port > 65535) { server.send(400, "text/plain", "Invalid MQTT port"); return; }
  if (enabled && host.isEmpty()) { server.send(400, "text/plain", "MQTT host required"); return; }
  if (host.length() > 127 || user.length() > 63 || server.arg("password").length() > 95 || root.length() > 96) {
    server.send(413, "text/plain", "MQTT settings exceed supported field limits");
    return;
  }
  if (root.isEmpty()) root = MQTT_DEFAULT_ROOT;
  while (root.startsWith("/")) root.remove(0, 1);
  while (root.endsWith("/")) root.remove(root.length() - 1);
  if (root.indexOf(' ') >= 0 || root.indexOf('#') >= 0 || root.indexOf('+') >= 0) {
    server.send(400, "text/plain", "Invalid MQTT root topic"); return;
  }
  // This route persists configuration, but must not hold mqttConfigMutex
  // across NVS/flash operations. The worker snapshots runtime values separately.
  Preferences prefs;
  if (!prefs.begin("mqttcfg", false)) {
    server.send(503, "application/json", "{\"ok\":false,\"error\":\"nvs_unavailable\"}");
    LOG_ERR("MQTT settings save failed: cannot open NVS namespace");
    return;
  }
  const bool oldEnabled = prefs.getBool("enabled", false);
  const String oldHost = prefs.getString("host", "");
  const uint16_t oldPort = prefs.getUShort("port", MQTT_DEFAULT_PORT);
  const String oldUser = prefs.getString("user", "");
  String password = prefs.getString("pass", "");
  const String oldRoot = prefs.getString("root", MQTT_DEFAULT_ROOT);
  if (server.hasArg("clear_password") && server.arg("clear_password") == "1") password = "";
  else {
    String suppliedPassword = server.arg("password");
    if (!suppliedPassword.isEmpty()) password = suppliedPassword;
  }

  bool saved = true;
  if (oldEnabled != enabled) saved = (prefs.putBool("enabled", enabled) == 1) && saved;
  if (oldHost != host) {
    prefs.putString("host", host);
    saved = (prefs.getString("host", "") == host) && saved;
  }
  if (oldPort != (uint16_t)port) saved = (prefs.putUShort("port", (uint16_t)port) == 2) && saved;
  if (oldUser != user) {
    prefs.putString("user", user);
    saved = (prefs.getString("user", "") == user) && saved;
  }
  const String oldPassword = prefs.getString("pass", "");
  if (password != oldPassword) {
    prefs.putString("pass", password);
    saved = (prefs.getString("pass", "") == password) && saved;
  }
  if (oldRoot != root) {
    prefs.putString("root", root);
    saved = (prefs.getString("root", "") == root) && saved;
  }
  prefs.end();

  if (!saved) {
    server.send(500, "application/json", "{\"ok\":false,\"error\":\"nvs_write_failed\"}");
    LOG_ERR("MQTT settings save failed: one or more NVS writes failed");
    return;
  }
  mqttReconfigureRequested = true;
  setMqttStatus(enabled ? "Настройки сохранены · подключение…" : "MQTT выключен");
  server.send(200, "application/json", "{\"ok\":true}");
  LOG_M("MQTT settings saved; enabled=%s host=%s port=%d", enabled ? "yes" : "no", host.c_str(), port);
}

void handleMqttTest() {
  mqttTestRequested = true;
  server.send(202, "application/json; charset=utf-8",
    "{\"ok\":true,\"queued\":true,\"message\":\"Проверка подключения поставлена в очередь\"}");
}

void handleScanStart(){
  if(WiFi.scanComplete()==WIFI_SCAN_RUNNING){server.send(200,"application/json","{\"started\":true,\"scanning\":true}");return;}
  HubWebCommand c={};c.type=HUB_WEB_CMD_SCAN_START;bool q=queueHubWebCommand(c);
  server.send(q?200:503,"application/json",q?"{\"started\":true,\"scanning\":true}":"{\"started\":false}");
}

void handleScanResults() {
  const int16_t scanCount = WiFi.scanComplete();
  if (scanCount == WIFI_SCAN_RUNNING) {
    server.send(200, "application/json", "{\"scanning\":true}");
    return;
  }
  if (scanCount == WIFI_SCAN_FAILED) {
    server.send(200, "application/json", "{\"scanning\":false,\"networks\":[]}");
    return;
  }

  // Bound response construction on the 520 KB WROOM: a crowded 2.4 GHz
  // environment can return dozens of APs, but the UI only needs a shortlist.
  static constexpr int16_t MAX_WIFI_RESULTS = 16;
  const int16_t resultCount = min(scanCount, MAX_WIFI_RESULTS);
  String json;
  json.reserve(2200);
  json = "{\"scanning\":false,\"truncated\":";
  json += (scanCount > MAX_WIFI_RESULTS) ? "true" : "false";
  json += ",\"networks\":[";
  for (int16_t i = 0; i < resultCount; ++i) {
    if (i) json += ',';
    const String ssid = WiFi.SSID(i);
    json += "{\"ssid\":\"" + jsonEscape(ssid) + "\",\"rssi\":" + String(WiFi.RSSI(i));
    json += ",\"channel\":" + String(WiFi.channel(i));
    json += ",\"secure\":";
    json += (WiFi.encryptionType(i) == WIFI_AUTH_OPEN) ? "false" : "true";
    json += "}";
  }
  json += "]}";
  server.send(200, "application/json; charset=utf-8", json);
  WiFi.scanDelete();
}

void handleApi() {
  String pairingCodeCopy,pairingQRCopy;
  if(webTextMutex)xSemaphoreTake(webTextMutex,portMAX_DELAY);
  pairingCodeCopy=pairingCode;pairingQRCopy=pairingQR;
  if(webTextMutex)xSemaphoreGive(webTextMutex);
  String json;
  json.reserve(1000);
  json = "{";
  json += "\"on\":"; json += (lightOn ? "true" : "false"); json += ",";
  json += "\"effectId\":"; json += String(currentEffect); json += ",";
  json += "\"brightness\":"; json += String(brightnessPercent); json += ",";
  json += "\"speed\":"; json += String(effectSpeedPercent); json += ",";
  json += "\"effectName\":\""; json += effects[currentEffect].name; json += "\",";
  json += "\"wifi\":\"";
  if (portalMode) json += "SETUP AP";
  else if (recoveryAPStarted) json += "RECOVERY AP";
  else json += (WiFi.status() == WL_CONNECTED ? "CONNECTED" : "DISCONNECTED");
  json += "\",";
  json += "\"ip\":\"";
  if (portalMode || recoveryAPStarted) {
    json += WiFi.softAPIP().toString();
    if (WiFi.status() == WL_CONNECTED) { json += " / STA "; json += WiFi.localIP().toString(); }
  } else json += WiFi.localIP().toString();
  json += "\",";
  json += "\"currentSSID\":\""; json += jsonEscape(WiFi.status() == WL_CONNECTED ? WiFi.SSID() : String("")); json += "\",";
  json += "\"rssi\":"; json += String(WiFi.status() == WL_CONNECTED ? WiFi.RSSI() : -127); json += ",";
  json += "\"matter\":\""; json += (matterStarted ? "RUNNING" : "NOT STARTED"); json += "\",";
  json += "\"commissioned\":";
  json += (matterIsCommissioned() ? "true" : "false");
  json += ",\"code\":\""; json += pairingCodeCopy; json += "\",";
  json += "\"qr\":\""; json += pairingQRCopy; json += "\",";
  json += "\"mqttEnabled\":" + String(mqttEnabled ? "true" : "false") + ",";
  json += "\"mqttConnected\":" + String(mqttConnectedSnapshot ? "true" : "false") + ",";
  json += "\"mqttStatus\":\"" + jsonEscape(getMqttStatus()) + "\",\"hubLayout\":" + String(hubLayoutId) + ",\"weatherValid\":" + String(weatherValid ? "true" : "false") + "}";
  server.send(200, "application/json; charset=utf-8", json);
}

void handleSystemMetrics() {
  String json = "{";
  json += "\"cpuMHz\":" + String(ESP.getCpuFreqMHz()) + ",";
  const float chipTempC = goodwinReadChipTemperatureC();
  json += "\"chipTempC\":";
  if (isfinite(chipTempC)) json += String(chipTempC, 1); else json += "null";
  json += ",";
  json += "\"freeHeap\":" + String(ESP.getFreeHeap()) + ",";
  json += "\"minFreeHeap\":" + String(ESP.getMinFreeHeap()) + ",";
  json += "\"largestHeap\":" + String(ESP.getMaxAllocHeap()) + ",";
  json += "\"psramTotal\":" + String(ESP.getPsramSize()) + ",";
  json += "\"psramFree\":" + String(ESP.getFreePsram()) + ",";
  json += "\"flashSize\":" + String(ESP.getFlashChipSize()) + ",";
  json += "\"boardProfile\":\"" + jsonEscape(String(GOODWIN_BOARD_PROFILE)) + "\",";
  json += "\"chipModel\":\"" + jsonEscape(String(ESP.getChipModel())) + "\",";
  json += "\"chipRevision\":" + String(ESP.getChipRevision()) + ",";
  json += "\"chipCores\":" + String(ESP.getChipCores()) + ",";
  json += "\"flashSpeedMHz\":" + String(ESP.getFlashChipSpeed() / 1000000UL) + ",";
  json += "\"flashMode\":\"" + String(goodwinFlashModeName(ESP.getFlashChipMode())) + "\",";
  json += "\"coreVersion\":\"" + jsonEscape(String(ESP.getCoreVersion())) + "\",";
  json += "\"sdkVersion\":\"" + jsonEscape(String(ESP.getSdkVersion())) + "\",";
  json += "\"sketchSize\":" + String(ESP.getSketchSize()) + ",";
  json += "\"freeSketchSpace\":" + String(ESP.getFreeSketchSpace()) + ",";
  json += "\"uptime\":" + String(millis() / 1000UL) + ",";
  json += "\"wifiRssi\":" + String(WiFi.status() == WL_CONNECTED ? WiFi.RSSI() : -127) + ",";
  json += "\"tftFps\":" + String(hubTestMeasuredFps) + ",";
  json += "\"tftDrawUs\":" + String(hubTestDrawUsLast) + ",";
  json += "\"tftDrawAvgUs\":" + String(hubTestDrawUsAvg) + ",";
  json += "\"tftDrawMaxUs\":" + String(hubTestDrawUsMax) + ",";
  json += "\"tftPhase\":" + String(hubTestPhase) + ",";
  json += "\"httpRequests\":" + String(server.requestCount()) + ",";
  json += "\"httpLastRequestMs\":" + String(server.lastRequestMs()) + ",";
  json += "\"httpMaxRequestMs\":" + String(server.maxRequestMs()) + ",";
  json += "\"httpSlowRequests\":" + String(server.slowRequestCount()) + ",";
  json += "\"httpResponseErrors\":" + String(server.responseErrorCount()) + ",";
  json += "\"httpClients\":" + String(server.clientCount()) + ",";
  json += "\"httpMaxSockets\":" + String(server.maxSockets()) + "}";
  server.send(200, "application/json; charset=utf-8", json);
}

void handleOn(){HubWebCommand c={};c.type=HUB_WEB_CMD_POWER;c.value=1;bool q=queueHubWebCommand(c);server.send(q?200:503,"text/plain",q?"OK":"Command queue full");}
void handleOff(){HubWebCommand c={};c.type=HUB_WEB_CMD_POWER;c.value=0;bool q=queueHubWebCommand(c);server.send(q?200:503,"text/plain",q?"OK":"Command queue full");}

void handleBrightness(){
  if(!server.hasArg("value")){server.send(400,"text/plain","Missing value");return;}
  int v=server.arg("value").toInt();if(v<1||v>100){server.send(400,"text/plain","Brightness must be 1..100");return;}
  HubWebCommand c={};c.type=HUB_WEB_CMD_BRIGHTNESS;c.value=v;bool q=queueHubWebCommand(c);server.send(q?200:503,"text/plain",q?"OK":"Command queue full");
}

void handleSpeed(){
  if(!server.hasArg("value")){server.send(400,"text/plain","Missing value");return;}
  int v=server.arg("value").toInt();if(v<25||v>300){server.send(400,"text/plain","Speed must be 25..300");return;}
  HubWebCommand c={};c.type=HUB_WEB_CMD_SPEED;c.value=v;bool q=queueHubWebCommand(c);server.send(q?200:503,"text/plain",q?"OK":"Command queue full");
}

void handleEffect(){
  if(server.hasArg("id")){int id=server.arg("id").toInt();if(id<0||id>=FX_COUNT){server.send(400,"text/plain","Invalid effect");return;}
    HubWebCommand c={};c.type=HUB_WEB_CMD_EFFECT;c.value=id;bool q=queueHubWebCommand(c);server.send(q?200:503,"text/plain",q?"OK":"Command queue full");return;}
  server.send(200,"text/plain","OK");
}

void handleWiFiSave(){
  String ssid=server.arg("ssid"),password=server.arg("password");ssid.trim();
  if(ssid.isEmpty()){server.send(400,"text/plain","SSID required");return;}
  if(ssid.length()>32||password.length()>64){server.send(400,"text/plain","Wi-Fi credentials too long");return;}
  HubWebCommand c={};c.type=HUB_WEB_CMD_WIFI_SAVE;strlcpy(c.ssid,ssid.c_str(),sizeof(c.ssid));strlcpy(c.password,password.c_str(),sizeof(c.password));
  if(!queueHubWebCommand(c)){server.send(503,"text/plain","Command queue full");return;}
  server.send(200,"text/html; charset=utf-8","<!doctype html><html lang='ru'><meta charset='utf-8'><body style='background:#101827;color:white;font-family:Arial;padding:40px'><h2>Настройки сохранены</h2><p>Устройство перезапускается...</p></body></html>");
}

void handleReset(){
  if(resetting){server.send(409,"text/plain","Reset already in progress");return;}
  resetting=true;HubWebCommand c={};c.type=HUB_WEB_CMD_FACTORY_RESET;
  if(!queueHubWebCommand(c)){resetting=false;server.send(503,"text/plain","Command queue full");return;}
  server.send(200,"text/plain","Factory reset started");
}

// Clear only Wi-Fi credentials. Matter commissioning/fabric is preserved.
void handleWiFiReset(){
  if(resetting){server.send(409,"text/plain","Reset already in progress");return;}
  resetting=true;HubWebCommand c={};c.type=HUB_WEB_CMD_WIFI_RESET;
  if(!queueHubWebCommand(c)){resetting=false;server.send(503,"text/plain","Command queue full");return;}
  server.send(200,"text/plain","Wi-Fi settings cleared; rebooting");
}

void handleLogsStart() {
  char (*newBuffer)[WEB_LOG_LINE_SIZE] = (char (*)[WEB_LOG_LINE_SIZE])calloc(WEB_LOG_CAPACITY, WEB_LOG_LINE_SIZE);
  if (!newBuffer) { server.send(503, "text/plain", "Not enough heap for diagnostics"); return; }
  char (*oldBuffer)[WEB_LOG_LINE_SIZE] = nullptr;
  portENTER_CRITICAL(&webLogMux);
  oldBuffer = webLogLines;
  webLogLines = newBuffer;
  memset(webLogLines, 0, WEB_LOG_CAPACITY * WEB_LOG_LINE_SIZE);
  webLogWriteIndex = 0;
  webLogEnabled = true;
  portEXIT_CRITICAL(&webLogMux);
  if (oldBuffer) free(oldBuffer);
  server.send(200, "text/plain", "Diagnostics started");
  LOG_H("Web diagnostics collection started");
}

void handleLogsStop() {
  char (*oldBuffer)[WEB_LOG_LINE_SIZE] = nullptr;
  portENTER_CRITICAL(&webLogMux);
  webLogEnabled = false;
  oldBuffer = webLogLines;
  webLogLines = nullptr;
  webLogWriteIndex = 0;
  portEXIT_CRITICAL(&webLogMux);
  if (oldBuffer) free(oldBuffer);
  server.send(200, "text/plain", "Diagnostics stopped");
}

void handleLogs() {
  if (!webLogEnabled || !webLogLines) { server.send(200, "text/plain; charset=utf-8", "Диагностика выключена"); return; }
  String out;
  out.reserve(WEB_LOG_CAPACITY * 100);
  uint32_t endIndex;
  portENTER_CRITICAL(&webLogMux); endIndex = webLogWriteIndex; portEXIT_CRITICAL(&webLogMux);
  const uint32_t count = min((uint32_t)WEB_LOG_CAPACITY, endIndex);
  const uint32_t start = endIndex - count;
  char line[WEB_LOG_LINE_SIZE];
  for (uint32_t i = 0; i < count; ++i) {
    const uint32_t slot = (start + i) % WEB_LOG_CAPACITY;
    portENTER_CRITICAL(&webLogMux);
    if (webLogLines) strlcpy(line, webLogLines[slot], sizeof(line)); else line[0] = 0;
    portEXIT_CRITICAL(&webLogMux);
    if (line[0]) { out += line; out += '\n'; }
  }
  server.send(200, "text/plain; charset=utf-8", out);
}

void handleLogsClear() {
  portENTER_CRITICAL(&webLogMux);
  if (webLogLines) memset(webLogLines, 0, WEB_LOG_CAPACITY * WEB_LOG_LINE_SIZE);
  webLogWriteIndex = 0;
  portEXIT_CRITICAL(&webLogMux);
  server.send(200, "text/plain; charset=utf-8", "OK");
}

static void serviceWebServerStartup(){
  static uint32_t lastStartAttemptAt=0;
  if(!webRoutesRegistered||server.isRunning()||!server.isConnected())return;
  const uint32_t now=millis();
  if(lastStartAttemptAt&&(uint32_t)(now-lastStartAttemptAt)<5000UL)return;
  lastStartAttemptAt=now;
  if(!server.begin()){LOG_ERR("PsychicHttp start failed; retrying in 5 seconds");return;}
  LOG_H("PsychicHttp started port=80 stack=%u core=0 priority=2 maxSockets=%u clients=%u maxBody=1024 mode=%u STA=%s AP=%s",
    server.stackSize(), server.maxSockets(), server.clientCount(), (unsigned)WiFi.getMode(),
    WiFi.localIP().toString().c_str(), WiFi.softAPIP().toString().c_str());
  hubLogResourceSnapshot("http-started");
}
void setupWebServer(){
  if(webRoutesRegistered)return;server.configure();
  server.on("/",HTTP_GET,handleRoot);server.on("/dashboard",HTTP_GET,handleDashboard);
  server.on("/api",HTTP_GET,handleApi);server.on("/system",HTTP_GET,handleSystemMetrics);
  server.on("/weather/refresh",HTTP_POST,handleWeatherRefresh);server.on("/weather/source",HTTP_POST,handleWeatherSource);
  server.on("/hub/config",HTTP_GET,handleHubConfig);server.on("/hub/config",HTTP_POST,handleHubConfig);
  server.on("/hub/saver/start",HTTP_POST,handleHubSaverStart);server.on("/hub/data",HTTP_GET,handleHubData);
  server.on("/logs",HTTP_GET,handleLogs);server.on("/logs/start",HTTP_POST,handleLogsStart);
  server.on("/logs/stop",HTTP_POST,handleLogsStop);server.on("/logs/clear",HTTP_POST,handleLogsClear);
  server.on("/mqtt/config",HTTP_GET,handleMqttConfigGet);server.on("/mqtt/save",HTTP_POST,handleMqttSave);
  server.on("/mqtt/test",HTTP_POST,handleMqttTest);server.on("/scan",HTTP_GET,handleScanStart);
  server.on("/scan-results",HTTP_GET,handleScanResults);server.on("/on",HTTP_GET,handleOn);
  server.on("/off",HTTP_GET,handleOff);server.on("/brightness",HTTP_GET,handleBrightness);
  server.on("/speed",HTTP_GET,handleSpeed);server.on("/effect",HTTP_GET,handleEffect);
  server.on("/wifi",HTTP_POST,handleWiFiSave);server.on("/reset",HTTP_GET,handleReset);
  server.on("/wifi-reset",HTTP_POST,handleWiFiReset);
  server.onNotFound([](){server.sendHeader("Location","/");server.send(302,"text/plain","");});
  webRoutesRegistered=true;serviceWebServerStartup();
}


// Wait only when the synchronous Arduino mode call reports success but the
// observable mode has not caught up yet. Never wait after a failed mode call.
// The timeout is a hard upper bound; an early state transition returns at once.
static bool waitForWiFiMode(wifi_mode_t expectedMode, uint32_t timeoutMs) {
  const uint32_t startedAt = millis();
  do {
    if (WiFi.getMode() == expectedMode) return true;
    delay(1);
  } while ((uint32_t)(millis() - startedAt) < timeoutMs);
  return WiFi.getMode() == expectedMode;
}

// ============================================================
// Wi-Fi setup portal + connection
// ============================================================
void startPortal() {
  portalMode = true;
  matterStarted = false;
  recoveryAPStarted = false;
  setupAPStarted = false;
  portalLastStaAttemptAt = 0;
  portalStaAttemptStartedAt = 0;
  portalStaAttemptInProgress = false;
  portalWifiConnectedSince = 0;
  portalMatterStarted = false;

  LOG_W("Starting Wi-Fi setup portal in AP+STA mode; saved credentials will be retried");

  // Initialize the Wi-Fi driver before calling any STA/AP operation.
  // Do not call disconnect() here: on a fresh boot the driver is not installed yet.
  WiFi.setAutoReconnect(false); // Retries are scheduled by this state machine.
  WiFi.setHostname(WIFI_HOSTNAME);

  const bool modeReady = WiFi.mode(WIFI_AP_STA);
  LOG_W("WiFi.mode(AP+STA): result=%s mode=%u status=%u",
        modeReady ? "OK" : "FAILED", (unsigned)WiFi.getMode(), (unsigned)WiFi.status());
  if (!modeReady || WiFi.getMode() != WIFI_AP_STA) {
    LOG_ERR("Wi-Fi driver did not enter AP+STA mode; defer AP startup and retry");
    lastPortalApRetryAt = millis();
  } else {
    WiFi.setSleep(false);
    WiFi.setTxPower(WIFI_POWER_19_5dBm);
    setupAPStarted = startAccessPoint(true);
    if (!setupAPStarted) {
      LOG_ERR("Initial setup AP start failed; will retry without forcing a driver deinit");
      lastPortalApRetryAt = millis();
    }
  }

  // Start the first background STA attempt shortly after the AP is ready.
  portalLastStaAttemptAt = millis() - 15000;
  portalLedLastToggle = 0;
  portalLedState = false;
  writeLEDLevel(0);
}

bool startAccessPoint(bool recoveryMode) {
  const IPAddress apIP(192, 168, 4, 1);
  const IPAddress gateway(192, 168, 4, 1);
  const IPAddress subnet(255, 255, 255, 0);
  const wifi_mode_t requiredMode = (recoveryMode || portalMode) ? WIFI_AP_STA : WIFI_AP;

  // The caller may already have initialized this mode. If not, initialize it
  // here before touching the AP netif or calling softAPConfig/softAPdisconnect.
  if (WiFi.getMode() != requiredMode) {
    const bool modeReady = WiFi.mode(requiredMode);
    LOG_W("WiFi.mode(%s): result=%s mode=%u status=%u",
          requiredMode == WIFI_AP_STA ? "AP+STA" : "AP",
          modeReady ? "OK" : "FAILED", (unsigned)WiFi.getMode(), (unsigned)WiFi.status());
    if (!modeReady || WiFi.getMode() != requiredMode) {
      LOG_ERR("Cannot start AP: required Wi-Fi mode is not active");
      return false;
    }
  }

  WiFi.setSleep(false);
  WiFi.setTxPower(WIFI_POWER_19_5dBm);

  // Only configure/reset the AP interface after the Wi-Fi driver and mode exist.
  if (!WiFi.softAPConfig(apIP, gateway, subnet)) {
    LOG_ERR("softAPConfig failed; mode=%u", (unsigned)WiFi.getMode());
    return false;
  }

  // softAP() applies the requested AP configuration. Avoid tearing down the
  // AP interface here: doing so can change the active Wi-Fi mode during recovery.
  const bool ok = WiFi.softAP(AP_NAME, AP_PASSWORD, 1, false, 4);
  if (ok) {
    delay(250);
    const IPAddress ip = WiFi.softAPIP();
    if (!captiveDnsStarted) {
      captiveDnsStarted = captiveDns.start(53, "*", apIP);
      LOG_W("Captive DNS %s", captiveDnsStarted ? "started" : "failed");
    }
    LOG_W("%s AP started: SSID=%s IP=%s channel=1 clients=%u",
      recoveryMode ? "Recovery" : "Setup", AP_NAME, ip.toString().c_str(), WiFi.softAPgetStationNum());
    return true;
  }

  LOG_ERR("softAP start failed; mode=%u status=%u", (unsigned)WiFi.getMode(), (unsigned)WiFi.status());
  return false;
}

static void startHubTimeSync() {
  if (hubSntpStarted || WiFi.status() != WL_CONNECTED) return;
  configTzTime("Asia/Yekaterinburg", "pool.ntp.org", "time.cloudflare.com", "time.google.com");
  hubSntpStarted = true;
  LOG_B("SNTP started after Wi-Fi STA connection; timezone=Asia/Yekaterinburg");
}

void updatePortalIndicator() {
  const uint32_t now = millis();
  if (now - portalLedLastToggle >= 500) {
    portalLedLastToggle = now;
    portalLedState = !portalLedState;
    writeLEDLevel(portalLedState ? 35 : 0);
  }

  // Keep the setup AP alive even if STA reconnects. Retry saved credentials
  // every 15 seconds, never starting a second attempt while already connected.
  if (!setupAPStarted && now - lastPortalApRetryAt >= 5000) {
    lastPortalApRetryAt = now;
    LOG_W("Retrying setup AP start");
    const bool modeReady = WiFi.getMode() == WIFI_AP_STA || WiFi.mode(WIFI_AP_STA);
    if (!modeReady || WiFi.getMode() != WIFI_AP_STA) {
      LOG_ERR("Setup AP retry: AP+STA mode initialization failed");
      setupAPStarted = false;
    } else {
      setupAPStarted = startAccessPoint(true);
    }
  }

  if (WiFi.status() == WL_CONNECTED) {
    startHubTimeSync();
    portalStaAttemptInProgress = false;
    if (portalWifiConnectedSince == 0) {
      portalWifiConnectedSince = now;
      LOG_W("Saved Wi-Fi reconnected; keeping ESP-SETUP online for 30 seconds");
    }

    if (!portalMatterStarted && now - portalWifiConnectedSince >= 30000) {
      LOG_W("Wi-Fi stable; closing setup AP; Matter/MQTT startup follows build-time switches");
      if (captiveDnsStarted) {
        captiveDns.stop();
        captiveDnsStarted = false;
      }
      WiFi.softAPdisconnect(true);
      WiFi.mode(WIFI_STA);
      portalMode = false;
      setupAPStarted = false;
#if GOODWIN_ENABLE_MATTER
  #if !CONFIG_ENABLE_CHIPOBLE
      matterConnectWiFi(wifiSSID.c_str(), wifiPassword.c_str());
  #endif
      startMatter();
#endif
#if GOODWIN_ENABLE_MQTT
      setupMqtt();
#endif
      if (MDNS.begin(MDNS_HOSTNAME)) {
        MDNS.addService("http", "tcp", 80);
        LOG_W("mDNS: http://%s.local", MDNS_HOSTNAME);
      }
      portalMatterStarted = true;
    }
    return;
  }

  portalWifiConnectedSince = 0;
  if (wifiSSID.isEmpty()) return;

  const bool attemptTimedOut = portalStaAttemptInProgress &&
                               (now - portalStaAttemptStartedAt >= 25000);
  const bool canStartAttempt = !portalStaAttemptInProgress &&
                               (now - portalLastStaAttemptAt >= 15000);
  if (attemptTimedOut || canStartAttempt) {
    if (attemptTimedOut) {
      LOG_W("Saved Wi-Fi attempt timed out; scheduling another attempt");
      // Disconnect only the STA interface; keep ESP-SETUP running.
      WiFi.disconnect(false, false);
      delay(80);
    }
    portalLastStaAttemptAt = now;
    portalStaAttemptStartedAt = now;
    portalStaAttemptInProgress = true;
    LOG_W("Retrying saved Wi-Fi: %s", wifiSSID.c_str());
    WiFi.setHostname(WIFI_HOSTNAME);
    WiFi.begin(wifiSSID.c_str(), wifiPassword.c_str());
  }
}

void startConnectedServices() {
  if (connectedServicesStarted || WiFi.status() != WL_CONNECTED) return;
  connectedServicesStarted = true;
  startupWifiPending = false;
  startHubTimeSync();
  WiFi.setAutoReconnect(true);
  // Reserve HTTP server task/stack before Matter allocates endpoint/session pools.
  serviceWebServerStartup();
  LOG_W("Connected; SSID=%s IP=%s GW=%s MASK=%s RSSI=%d channel=%d",
    WiFi.SSID().c_str(), WiFi.localIP().toString().c_str(), WiFi.gatewayIP().toString().c_str(),
    WiFi.subnetMask().toString().c_str(), WiFi.RSSI(), WiFi.channel());
// Wi-Fi STA is already connected by serviceStartupWiFi().
  // Wi-Fi association belongs to the Hub asynchronous state machine.
#if GOODWIN_ENABLE_MATTER
  LOG_W("Starting Matter on the established Wi-Fi STA interface");
  startMatter();
  hubLogResourceSnapshot("matter-started");
#else
  LOG_M("Matter startup skipped by GOODWIN_ENABLE_MATTER=0");
  hubLogResourceSnapshot("matter-disabled");
#endif
#if GOODWIN_ENABLE_MQTT
  setupMqtt();
  hubLogResourceSnapshot("mqtt-started");
#else
  LOG_M("MQTT startup skipped by GOODWIN_ENABLE_MQTT=0");
  hubLogResourceSnapshot("mqtt-disabled");
#endif
  startWeatherTask();
  hubLogResourceSnapshot("weather-task-scheduled");
  if (MDNS.begin(MDNS_HOSTNAME)) {
    MDNS.addService("http", "tcp", 80);
    LOG_W("mDNS: http://%s.local", MDNS_HOSTNAME);
  } else {
    LOG_ERR("mDNS startup failed");
  }
  if (goodwinOtaPasswordConfigured()) {
    ArduinoOTA.setHostname(MDNS_HOSTNAME);
    ArduinoOTA.setPassword(OTA_PASSWORD);
    ArduinoOTA.begin();
    LOG_W("OTA enabled; hostname=%s", MDNS_HOSTNAME);
  } else {
    LOG_W("OTA disabled: set a unique OTA_PASSWORD (10+ chars) in sketch");
  }
  LOG_B("Initialization complete");
}

void serviceStartupWiFi() {
  if (!startupWifiPending || connectedServicesStarted) return;
  if (WiFi.status() == WL_CONNECTED) {
    startConnectedServices();
    return;
  }
  if ((uint32_t)(millis() - startupWifiStartedAt) < 20000UL) return;

  startupWifiPending = false;
  LOG_ERR("Wi-Fi connection timed out after 20000 ms; retaining credentials and entering setup portal");
  WiFi.setAutoReconnect(false);
  WiFi.disconnect(false, false);
  startPortal();
  startWeatherTask();
}

bool connectSavedWiFi() {
  netPrefs.begin("netcfg", true);
  wifiSSID = netPrefs.getString("ssid", "");
  wifiPassword = netPrefs.getString("password", "");
  netPrefs.end();

  if (wifiSSID.isEmpty()) {
    LOG_W("No saved Wi-Fi credentials");
    return false;
  }

  LOG_W("Connecting to saved Wi-Fi network; DHCP hostname=%s", WIFI_HOSTNAME);
  // Matter is started only after the STA link is confirmed by serviceStartupWiFi().
  WiFi.setAutoReconnect(false);
  WiFi.mode(WIFI_STA);
  WiFi.setHostname(WIFI_HOSTNAME);
  WiFi.setSleep(false);
#if GOODWIN_ENABLE_MATTER
  enableMatterIPv6ForSTA();
#endif
  WiFi.begin(wifiSSID.c_str(), wifiPassword.c_str());
  startupWifiStartedAt = millis();
  startupWifiPending = true;
  LOG_W("Saved Wi-Fi connection started asynchronously; timeout=20000 ms");
  return true;
}

// ============================================================
// Wi-Fi recovery while Matter remains commissioned
// ============================================================
void processWiFiRecovery() {
  if (portalMode || startupWifiPending) return; // Startup association and setup portal own Wi-Fi transitions.

  const uint32_t now = millis();
  if (WiFi.status() != WL_CONNECTED) {
    wifiConnectedSince = 0;

    if (recoveryApStage == 1 && now - recoveryApStageAt >= 150) {
      WiFi.mode(WIFI_AP_STA);
      recoveryApStage = 2;
      recoveryApStageAt = now;
      return;
    }
    if (recoveryApStage == 2 && now - recoveryApStageAt >= 150) {
      if (startAccessPoint(true)) {
        recoveryAPStarted = true;
        lastWifiRetryAt = now;
      } else {
        LOG_ERR("Could not start recovery AP; will retry on next recovery cycle");
        lastWifiRetryAt = now;
      }
      recoveryApStage = 0;
      return;
    }
    if (!recoveryAPStarted && recoveryApStage == 0 &&
        (lastWifiRetryAt == 0 || now - lastWifiRetryAt >= 5000)) {
      lastWifiRetryAt = now;
      LOG_W("Wi-Fi lost; scheduling recovery AP; Matter fabric is preserved");
      WiFi.setAutoReconnect(false);
      WiFi.disconnect(false, false);
      recoveryApStage = 1;
      recoveryApStageAt = now;
      return;
    }

    if (recoveryStaRetryPending) {
      if ((int32_t)(now - recoveryStaRetryReadyAt) >= 0) {
        recoveryStaRetryPending = false;
        portalLastStaAttemptAt = now;
        portalStaAttemptStartedAt = now;
        portalStaAttemptInProgress = true;
        WiFi.setHostname(WIFI_HOSTNAME);
        LOG_W("Retrying saved Wi-Fi in recovery mode: %s", wifiSSID.c_str());
        enableMatterIPv6ForSTA();
        WiFi.begin(wifiSSID.c_str(), wifiPassword.c_str());
      }
      return;
    }

    // Keep the recovery AP available while retrying the stored router credentials.
    if (wifiSSID.isEmpty()) return;
    const bool attemptTimedOut = portalStaAttemptInProgress &&
                                 (now - portalStaAttemptStartedAt >= 25000);
    const bool canStartAttempt = !portalStaAttemptInProgress &&
                                 (now - portalLastStaAttemptAt >= 15000);
    if (attemptTimedOut) {
      LOG_W("Recovery STA attempt timed out; scheduling another attempt");
      WiFi.disconnect(false, false);
      portalStaAttemptInProgress = false;
      recoveryStaRetryPending = true;
      recoveryStaRetryReadyAt = now + 80UL;
      return;
    }
    if (canStartAttempt) {
      portalLastStaAttemptAt = now;
      portalStaAttemptStartedAt = now;
      portalStaAttemptInProgress = true;
      WiFi.setHostname(WIFI_HOSTNAME);
      LOG_W("Retrying saved Wi-Fi in recovery mode: %s", wifiSSID.c_str());
      enableMatterIPv6ForSTA();
      WiFi.begin(wifiSSID.c_str(), wifiPassword.c_str());
    }
    return;
  }

  recoveryApStage = 0;
  recoveryStaRetryPending = false;
  portalStaAttemptInProgress = false;
  if (wifiConnectedSince == 0) wifiConnectedSince = now;

  // Keep the recovery AP available until the station link is stable for 30 s.
  if (recoveryAPStarted && now - wifiConnectedSince >= 30000) {
    LOG_W("Wi-Fi stable; stopping recovery AP");
    WiFi.softAPdisconnect(true);
    WiFi.mode(WIFI_STA);
    recoveryAPStarted = false;
  }
}

// Enable IPv6 on the STA before WiFi.begin(). The original ESP32 Arduino build
// uses on-network Matter commissioning (CHIPoBLE is not available).
static void enableMatterIPv6ForSTA() {
#if defined(CONFIG_LWIP_IPV6) && CONFIG_LWIP_IPV6
  static bool configured = false;
  if (configured) return;
  configured = WiFi.enableIPv6(true);
  LOG_M("Matter IPv6 pre-association setup: %s", configured ? "OK" : "FAILED; will retry");
#else
  static bool warningPrinted = false;
  if (!warningPrinted) {
    LOG_ERR("Matter IPv6 support is disabled in this ESP32 build");
    warningPrinted = true;
  }
#endif
}

// BOOT button: short click = next effect; 5-10 s = Wi-Fi reset;
// 10 s or longer = full Matter + Wi-Fi factory reset.
void processBootButton() {
  const bool raw = (digitalRead(BOOT_PIN) == HIGH);
  const uint32_t now = millis();

  if (raw != bootButtonLastRaw) {
    bootButtonLastRaw = raw;
    bootButtonDebounceAt = now;
  }

  if (now - bootButtonDebounceAt < 40) return;
  if (raw == bootButtonStable) return;

  bootButtonStable = raw;
  if (!bootButtonStable) {
    bootButtonPressed = true;
    bootButtonPressedAt = now;
    return;
  }

  if (!bootButtonPressed) return;
  bootButtonPressed = false;
  const uint32_t held = now - bootButtonPressedAt;

  if (held >= 10000) {
    LOG_BTN("BOOT held >=10s: full factory reset");
    factoryReset();
  } else if (held >= 5000) {
    LOG_BTN("BOOT held 5-10s: Wi-Fi-only reset");
    netPrefs.begin("netcfg", false);
    netPrefs.clear();
    netPrefs.end();
    LOG_R("Wi-Fi credentials cleared; Matter fabric preserved");
    ESP.restart();
  } else if (held >= 40) {
    if (portalMode) {
      LOG_BTN("Short press ignored in setup mode; hold 5s to clear Wi-Fi settings");
    } else {
      LOG_BTN("Short press: next effect");
      nextEffect();
    }
  }
}

// ============================================================
// Factory reset
// ============================================================
void factoryReset() {
  if (resetting && restartPending) return;
  resetting = true;
  LOG_R("Factory reset requested");
  writeLED(false);

  // Clear every application-owned namespace. Matter owns its separate
  // commissioning storage and is decommissioned explicitly below.
  const char *namespaces[] = {"netcfg", "ESPstate", "hubcfg", "hubai", "mqttcfg"};
  for (const char *name : namespaces) {
    Preferences prefs;
    if (!prefs.begin(name, false)) {
      LOG_ERR("Factory reset: cannot open NVS namespace '%s'", name);
      continue;
    }
    const bool cleared = prefs.clear();
    prefs.end();
    if (!cleared) LOG_ERR("Factory reset: failed to clear NVS namespace '%s'", name);
    else LOG_R("Factory reset: cleared NVS namespace '%s'", name);
  }

  if (matterStarted) {
    LOG_R("Decommissioning Matter fabric");
    Matter.decommission();
  }
  // Allow the decommission request to settle without blocking the main loop.
  restartPending = true;
  pendingFactoryReset = false;
  restartAt = millis() + 1000UL;
}

// Extract and URL-decode the Matter onboarding payload from Arduino's URL.
String decodeUrlComponent(const String &src) {
  String out; out.reserve(src.length());
  for (size_t i = 0; i < src.length(); ++i) {
    char c = src[i];
    if (c == '+') out += ' ';
    else if (c == '%' && i + 2 < src.length()) {
      char hex[3] = { src[i + 1], src[i + 2], 0 };
      char *end = nullptr;
      long v = strtol(hex, &end, 16);
      if (end && *end == 0) { out += (char)v; i += 2; }
      else out += c;
    } else out += c;
  }
  return out;
}

String matterPayloadFromUrl(const String &url) {
  int q = url.indexOf('?');
  if (q < 0) return url.startsWith("MT:") ? url : String();
  String query = url.substring(q + 1);
  int start = 0;
  while (start < query.length()) {
    int amp = query.indexOf('&', start);
    if (amp < 0) amp = query.length();
    String item = query.substring(start, amp);
    int eq = item.indexOf('=');
    if (eq >= 0 && item.substring(0, eq) == "data")
      return decodeUrlComponent(item.substring(eq + 1));
    start = amp + 1;
  }
  return String();
}

// ============================================================
// Matter climate endpoint: one Temperature Sensor endpoint + RH cluster.
// Uses the public esp_matter API shipped with Arduino-ESP32 3.3.12.
static bool createClimateMatterEndpoint(float initialTempC, float initialHumidity) {
  esp_matter::node_t *node = esp_matter::node::get();
  if (!node) {
    LOG_ERR("Matter node is not initialized; create climate endpoint after first accessory begin()");
    return false;
  }

  int16_t rawTemp = 0;
  if (!isnan(initialTempC)) {
    const float scaled = initialTempC * 100.0f;
    if (scaled < -32768.0f || scaled > 32767.0f) {
      LOG_ERR("Initial climate temperature is outside Matter int16 range: %.2f C", initialTempC);
      return false;
    }
    rawTemp = (int16_t)lroundf(scaled);
  }

  uint16_t rawHumidity = 0;
  if (!isnan(initialHumidity)) {
    const float scaled = initialHumidity * 100.0f;
    if (scaled < 0.0f || scaled > 10000.0f) {
      LOG_ERR("Initial climate humidity is outside Matter range: %.2f %%", initialHumidity);
      return false;
    }
    rawHumidity = (uint16_t)lroundf(scaled);
  }

  esp_matter::endpoint::temperature_sensor::config_t tempConfig;
  tempConfig.temperature_measurement.measured_value = rawTemp;
  tempConfig.temperature_measurement.min_measured_value = nullptr;
  tempConfig.temperature_measurement.max_measured_value = nullptr;

  esp_matter::endpoint_t *endpoint = esp_matter::endpoint::temperature_sensor::create(
    node, &tempConfig, esp_matter::ENDPOINT_FLAG_NONE, nullptr);
  if (!endpoint) {
    LOG_ERR("Failed to create native Matter climate endpoint");
    return false;
  }

  esp_matter::cluster::relative_humidity_measurement::config_t humidityConfig;
  humidityConfig.measured_value = rawHumidity;
  humidityConfig.min_measured_value = static_cast<uint16_t>(0);
  humidityConfig.max_measured_value = static_cast<uint16_t>(10000);

  esp_matter::cluster_t *humidityCluster = esp_matter::cluster::relative_humidity_measurement::create(
    endpoint, &humidityConfig, esp_matter::CLUSTER_FLAG_SERVER);
  if (!humidityCluster) {
    LOG_ERR("Failed to add Relative Humidity Measurement cluster to climate endpoint");
    return false;
  }

  climateEndpointId = esp_matter::endpoint::get_id(endpoint);
  climateEndpointReady = (climateEndpointId != 0);
  LOG_M("Combined climate endpoint: %s (id=%u, clusters=0x0402+0x0405; deviceType=0x0302)",
        climateEndpointReady ? "OK" : "FAILED", climateEndpointId);
  return climateEndpointReady;
}

static bool updateClimateMatterValues(float temperatureC, float humidityPercent) {
  if (!climateEndpointReady || climateEndpointId == 0 || !matterStarted) return false;

  bool allOk = true;
  if (!isnan(temperatureC)) {
    const float scaled = temperatureC * 100.0f;
    if (scaled < -32768.0f || scaled > 32767.0f) return false;
    const int16_t rawTemp = (int16_t)lroundf(scaled);
    esp_matter_attr_val_t tempValue = esp_matter_nullable_int16(rawTemp);
    const esp_err_t tempErr = esp_matter::attribute::update(
      climateEndpointId, 0x0402, 0x0000, &tempValue);
    if (tempErr != ESP_OK) {
      LOG_ERR("Matter climate temperature update failed: err=%d", (int)tempErr);
      allOk = false;
    }
  }

  if (!isnan(humidityPercent)) {
    const float scaled = humidityPercent * 100.0f;
    if (scaled < 0.0f || scaled > 10000.0f) return false;
    const uint16_t rawHumidity = (uint16_t)lroundf(scaled);
    esp_matter_attr_val_t humidityValue = esp_matter_nullable_uint16(rawHumidity);
    const esp_err_t humidityErr = esp_matter::attribute::update(
      climateEndpointId, 0x0405, 0x0000, &humidityValue);
    if (humidityErr != ESP_OK) {
      LOG_ERR("Matter climate humidity update failed: err=%d", (int)humidityErr);
      allOk = false;
    }
  }
  return allOk;
}

// Matter initialization
// ============================================================
void startMatter() {
#if !GOODWIN_ENABLE_MATTER
  matterStarted = false;
  climateEndpointReady = false;
  climateEndpointId = 0;
  LOG_M("Matter temporarily disabled for HTTP server validation; Matter stack and endpoints not initialized");
  return;
#endif
  LOG_M("Initializing Matter endpoint");

  Matter.setVendorName(DEVICE_VENDOR);
  Matter.setProductName(DEVICE_PRODUCT);
  Matter.setDeviceName(DEVICE_NAME);
  Matter.setSerialNumber(DEVICE_SERIAL);
  Matter.setHardwareVersion(1);
  Matter.setHardwareVersionString("ESP32 DevKit V1");

  statePrefs.begin("ESPstate", true);
  lightOn = statePrefs.getBool("on", false);
  currentEffect = statePrefs.getUChar("effect", FX_SOLID);
  brightnessPercent = statePrefs.getUChar("brightness", 80);
  effectSpeedPercent = statePrefs.getUShort("speed", 100);
  effectSpeedPercent = constrain(effectSpeedPercent, 25, 300);
  if (brightnessPercent < 1 || brightnessPercent > 100) brightnessPercent = 80;
  smoothedBrightnessPercent = brightnessPercent;
  lastBrightnessSmoothAt = millis();
  statePrefs.end();
  if (currentEffect >= FX_COUNT) currentEffect = FX_SOLID;

  const bool ledEndpointReady = DimmableLight.begin(lightOn, percentToMatter(brightnessPercent));
  DimmableLight.onChange(setLightState);
  LOG_M("LED dimmer endpoint: %s (id=%u)", ledEndpointReady ? "OK" : "FAILED", DimmableLight.getEndPointId());

  // Restore the display state. PWM on GPIO25 becomes physically effective
  // after the TFT backlight is wired through a transistor/MOSFET stage.
  statePrefs.begin("hubcfg", true);
  hubSaverIdleSeconds = statePrefs.getUShort("idleSec", 60);
  if (hubSaverIdleSeconds > 3600) hubSaverIdleSeconds = 60;
  // "display" is the canonical persisted state shared by Web and Matter.
  // Older builds could leave display/dispOn out of sync and boot with BL off.
  hubDisplayEnabled = statePrefs.getBool("display", true);
  displayMatterOn = hubDisplayEnabled;
  displayBrightnessPercent = statePrefs.getUChar("dispBri", 85);
  statePrefs.end();
  if (displayBrightnessPercent < 1 || displayBrightnessPercent > 100) displayBrightnessPercent = 85;
  const bool displayEndpointReady = DisplayDimmer.begin(displayMatterOn, percentToMatter(displayBrightnessPercent));
  DisplayDimmer.onChange(setDisplayState);
  LOG_M("Display dimmer endpoint: %s (id=%u)", displayEndpointReady ? "OK" : "FAILED", DisplayDimmer.getEndPointId());
  LOG_M("Display restored: %s, brightness=%u%%", displayMatterOn ? "ON" : "OFF", displayBrightnessPercent);
  writeDisplayBacklight();

  // One physical DHT22 supplies both clusters on a single Matter climate endpoint.
  if (!sensorValid) {
    const float h = hubDHT.readHumidity();
    const float t = hubDHT.readTemperature();
    if(!isnan(h)&&!isnan(t)){portENTER_CRITICAL(&hubDataMux);indoorHumidity=h;indoorTempC=t;sensorValid=true;portEXIT_CRITICAL(&hubDataMux);}
  }
  climateEndpointReady = createClimateMatterEndpoint(
    sensorValid ? indoorTempC : NAN,
    sensorValid ? indoorHumidity : NAN);

  // Matter.begin() starts the protocol stack asynchronously. The stock readiness
  // helper blocks for up to five minutes and reboots an uncommissioned node.
#if defined(CONFIG_LWIP_IPV6) && CONFIG_LWIP_IPV6
  LOG_M("STA IPv6 link-local: %s", WiFi.linkLocalIPv6().toString().c_str());
#endif
  Matter.begin();
  String pairingCodeNew=Matter.getManualPairingCode();
  String pairingQRNew=matterPayloadFromUrl(Matter.getOnboardingQRCodeUrl());
  if(webTextMutex)xSemaphoreTake(webTextMutex,portMAX_DELAY);
  pairingCode=pairingCodeNew;pairingQR=pairingQRNew;
  if(webTextMutex)xSemaphoreGive(webTextMutex);
  matterStarted = !pairingCode.isEmpty();
  if (!matterStarted) {
    LOG_ERR("Matter stack did not start (pairing code unavailable); Hub continues without Matter");
    return;
  }

  // Publish first real DHT22 sample after Matter stack startup.
  if (sensorValid && climateEndpointReady) {
    const bool climateSet = updateClimateMatterValues(indoorTempC, indoorHumidity);
    if (climateSet) {
      lastMatterTemperature = indoorTempC;
      lastMatterHumidity = indoorHumidity;
    }
    LOG_M("Initial combined climate values: T=%.2f C, RH=%.2f %% (%s)",
          indoorTempC, indoorHumidity, climateSet ? "OK" : "PARTIAL/FAILED");
  } else {
    lastMatterTemperature = NAN;
    lastMatterHumidity = NAN;
    LOG_ERR("Climate endpoint not ready or DHT22 has no valid startup sample");
  }

  if (pairingQR.isEmpty()) LOG_ERR("Could not extract Matter QR payload; use manual pairing code");

  LOG_M("Started; name=%s", DEVICE_NAME);
  LOG_M("Pairing code: %s", pairingCode.c_str());
  LOG_M("Commissioned: %s", matterIsCommissioned() ? "YES" : "NO");
  if (!matterIsCommissioned()) LOG_M("No Matter fabric: node remains available for commissioning; Hub continues normally");

  effectStartedAt = millis();
  randomTimer = millis();

  // Do not call updateAccessory() here: it would invoke the callback and
  // could overwrite the restored local effect.
  updateEffects();
}

// ============================================================
// GoodWin Smart Hub: TFT + AM2302 + direct Open-Meteo access
// ============================================================
static bool ensureHubMainCanvas() {
  const int16_t w = hubDisplay.width(), h = hubDisplay.height();
  if (w <= 0 || h <= 0) return false;
  const size_t requiredBytes = (size_t)w * (size_t)h; // RGB332: one byte per pixel
  // RGB332 reduces the 128x160 scene from 40,960 to 20,480 bytes.
  // Keep a valid compact saver canvas instead of repeatedly attempting an
  // allocation larger than the largest contiguous heap block.
  if ((!hubSaverCanvas || hubSaverCanvasW != w || hubSaverCanvasH != h ||
       !hubSaverCanvas->getBuffer()) && ESP.getMaxAllocHeap() < requiredBytes) {
    hubRenderTarget = &hubDisplay;
    return false;
  }
  if (!hubSaverCanvas || hubSaverCanvasW != w || hubSaverCanvasH != h || !hubSaverCanvas->getBuffer()) {
    hubDisplay.waitDMA(); delete hubSaverCanvas; hubSaverCanvas = nullptr;
    hubSaverCanvasW = hubSaverCanvasH = 0;
    hubSaverCanvas = new lgfx::LGFX_Sprite(&hubDisplay);
    if (hubSaverCanvas) {
      hubSaverCanvas->setColorDepth(8); // RGB332: 256 colors, half the RGB565 heap
      if (hubSaverCanvas->createSprite(w, h)) {
        hubSaverCanvasW = w; hubSaverCanvasH = h;
        LOG_B("Main scene RGB332 buffer READY %dx%d bytes=%u free=%u largest=%u", w, h,
              (unsigned)(w * h), ESP.getFreeHeap(), ESP.getMaxAllocHeap());
      } else {
        delete hubSaverCanvas; hubSaverCanvas = nullptr;
        LOG_ERR("Main scene buffer allocation failed free=%u largest=%u", ESP.getFreeHeap(), ESP.getMaxAllocHeap());
      }
    }
  }
  if (hubSaverCanvas && hubSaverCanvasW == w && hubSaverCanvasH == h) { hubRenderTarget = hubSaverCanvas; return true; }
  hubRenderTarget = &hubDisplay; return false;
}

void setupSmartHubDisplay() {
  pinMode(TFT1_BL, OUTPUT);
  displayPwmReady = ledcAttach(TFT1_BL, PWM_FREQUENCY, 8);
  if (!displayPwmReady) LOG_ERR("TFT backlight PWM attach failed; using digital fallback");
  // Backlight must be active before panel initialization on this module.
  writeDisplayBacklight();
  hubDisplay.init();
  LOG_B("Scene framebuffer format=RGB332 (8-bit), expected full-screen=%u bytes",
        (unsigned)(hubDisplay.width() * hubDisplay.height()));
  hubValueCanvas.setColorDepth(16);
  void *valuePatchBuffer = hubValueCanvas.createSprite(HUB_VALUE_CANVAS_W, HUB_VALUE_CANVAS_H);
  LOG_B("LovyanGFX value sprite: %s (%u bytes)",
        valuePatchBuffer ? "READY" : "UNAVAILABLE",
        (unsigned)(HUB_VALUE_CANVAS_W * HUB_VALUE_CANVAS_H * sizeof(uint16_t)));
  hubDisplay.setRotation(0);
  hubDisplay.fillScreen(0x0000);
  ensureHubMainCanvas();
  LOG_B("TFT renderer=%s free=%u largest=%u", hubRenderTarget == &hubDisplay ? "direct-fallback" : "atomic-scene",
        ESP.getFreeHeap(), ESP.getMaxAllocHeap());
  hubDisplay.setTextWrap(false);
  hubDHT.begin();
  writeDisplayBacklight();
  LOG_B("Smart Hub display initialized; rotation=%u", hubOrientation);
}

void updateHubClock() {
  struct tm ti;
  if (getLocalTime(&ti, 5)) {
    char t[8], d[16];
    strftime(t, sizeof(t), "%H:%M", &ti);
    strftime(d, sizeof(d), "%d.%m.%Y", &ti);
    if(webTextMutex)xSemaphoreTake(webTextMutex,portMAX_DELAY);
    timeText=t;dateText=d;
    if(webTextMutex)xSemaphoreGive(webTextMutex);
  }
}

// ---------- TFT visual primitives (LovyanGFX / ST7735S) ----------
static constexpr uint16_t HUB_BG       = 0x0862; // deep blue-black
static constexpr uint16_t HUB_PANEL    = 0x10A4;
static constexpr uint16_t HUB_PANEL2   = 0x1928;
static constexpr uint16_t HUB_LINE     = 0x31AE;
static constexpr uint16_t HUB_WHITE    = 0xFFFF;
static constexpr uint16_t HUB_MUTED    = 0x9CF3;
static constexpr uint16_t HUB_CYAN     = 0x5DDF;
static constexpr uint16_t HUB_GREEN    = 0x5F76;
static constexpr uint16_t HUB_YELLOW   = 0xFEA0;
static constexpr uint16_t HUB_ORANGE   = 0xFC20;
static constexpr uint16_t HUB_RED      = 0xF986;
static void drawValueBox(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t bg, uint16_t fg, uint8_t textSize, const char *value);

void hubCard(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t fill, uint16_t edge=HUB_LINE) {
  if (w <= 4 || h <= 4) return;
  const int16_t radius = min((int16_t)8, min((int16_t)(w / 2), (int16_t)(h / 2)));
  // Depth is built entirely in RGB565: offset shadow, dark inset, edge stroke,
  // restrained top specular and a short accent rail. No expensive full-screen FX.
  hubTFT.fillRoundRect(x + 2, y + 3, w - 3, h - 3, radius, 0x0000);
  hubTFT.fillRoundRect(x, y, w, h, radius, fill);
  if (w > 12 && h > 12) hubTFT.drawRoundRect(x + 1, y + 1, w - 2, h - 2, radius - 1, fill == 0xFFFF ? 0xE71C : 0x2149);
  hubTFT.drawRoundRect(x, y, w, h, radius, edge);
  if (w > 18) {
    hubTFT.drawFastHLine(x + 7, y + 1, w - 14, fill == 0xFFFF ? 0xFFFF : 0x4E9F);
    hubTFT.drawFastHLine(x + 7, y + h - 2, w - 14, fill == 0xFFFF ? 0xCE79 : 0x10A4);
  }
  if (h > 28 && w > 28) hubTFT.fillRoundRect(x + 3, y + 8, 2, h - 16, 1, edge);
}
void hubLabel(int16_t x, int16_t y, const char *s, uint16_t color=HUB_MUTED, uint16_t bg=HUB_PANEL) {
  // Labels are transparent: the already-rendered card remains the exact pixel
  // background, so no opaque glyph cells can leave rectangular colour ghosts.
  (void)bg;
  hubTFT.setTextSize(1); hubTFT.setTextColor(color); hubTFT.setCursor(x,y); hubTFT.print(s);
}
void hubSunIcon(int16_t cx, int16_t cy, uint8_t r, uint16_t color) {
  hubTFT.fillCircle(cx,cy,r,color);
  for (uint8_t a=0;a<8;a++) {
    float ang=a*0.785398f; int16_t x1=cx+(int16_t)(cosf(ang)*(r+3)); int16_t y1=cy+(int16_t)(sinf(ang)*(r+3));
    int16_t x2=cx+(int16_t)(cosf(ang)*(r+7)); int16_t y2=cy+(int16_t)(sinf(ang)*(r+7));
    hubTFT.drawLine(x1,y1,x2,y2,color);
  }
}
void hubCloudIcon(int16_t cx, int16_t cy, uint8_t scale, uint16_t color) {
  hubTFT.fillCircle(cx-(8*scale),cy,7*scale,color);
  hubTFT.fillCircle(cx,cy-(5*scale),10*scale,color);
  hubTFT.fillCircle(cx+(10*scale),cy,7*scale,color);
  hubTFT.fillRoundRect(cx-(15*scale),cy-(1*scale),30*scale,10*scale,5*scale,color);
}
void hubDropIcon(int16_t cx, int16_t cy, uint8_t scale, uint16_t color) {
  hubTFT.fillCircle(cx,cy+(3*scale),4*scale,color);
  hubTFT.fillTriangle(cx,cy-(8*scale),cx-(4*scale),cy+(2*scale),cx+(4*scale),cy+(2*scale),color);
}
void hubWeatherIcon(int16_t cx,int16_t cy,uint8_t scale){
  if(!weatherValid){hubCloudIcon(cx,cy,scale,HUB_MUTED);return;}
  const int code=outdoorWeatherCode;
  if(code==0){hubSunIcon(cx,cy,8*scale,HUB_YELLOW);return;}
  if(code==1||code==2){hubSunIcon(cx-7*scale,cy-5*scale,6*scale,HUB_YELLOW);hubCloudIcon(cx+5*scale,cy+4*scale,scale,HUB_CYAN);return;}
  hubCloudIcon(cx,cy,scale,HUB_CYAN);
  if(scale==1 && ((code>=51&&code<=67)||(code>=80&&code<=82))){
    hubDropIcon(cx-7*scale,cy+19*scale,scale,HUB_CYAN);
    hubDropIcon(cx+7*scale,cy+19*scale,scale,HUB_CYAN);
  }else if(scale==1 && ((code>=71&&code<=77)||(code>=85&&code<=86))){
    hubTFT.fillCircle(cx-7*scale,cy+14*scale,2*scale,HUB_WHITE);
    hubTFT.fillCircle(cx+7*scale,cy+14*scale,2*scale,HUB_WHITE);
  }
}
void hubThermoIcon(int16_t x, int16_t y, uint16_t color) {
  hubTFT.drawRoundRect(x+4,y,9,25,4,color);
  hubTFT.fillCircle(x+8,y+26,7,color);
  hubTFT.fillRoundRect(x+7,y+11,3,14,1,color);
}
void hubHumidityIcon(int16_t x, int16_t y, uint16_t color) {
  hubTFT.fillCircle(x+8,y+15,6,color);
  hubTFT.fillTriangle(x+8,y,x+2,y+15,x+14,y+15,color);
}
void hubThermoMini(int16_t x,int16_t y,uint16_t color){
  hubTFT.drawRoundRect(x+2,y,5,13,2,color);hubTFT.fillCircle(x+4,y+14,3,color);hubTFT.drawFastVLine(x+4,y+5,7,color);
}
void hubBulbIcon(int16_t cx, int16_t cy, uint8_t scale, uint16_t color) {
  hubTFT.drawCircle(cx,cy,13*scale,color);
  hubTFT.drawCircle(cx,cy,12*scale,color);
  hubTFT.drawRoundRect(cx-(5*scale),cy+(8*scale),10*scale,8*scale,2*scale,color);
  hubTFT.drawFastHLine(cx-(4*scale),cy+(19*scale),8*scale,color);
  hubTFT.drawFastHLine(cx-(3*scale),cy+(22*scale),6*scale,color);
  for(uint8_t a=0;a<8;a++){float ang=a*0.785398f;hubTFT.drawLine(cx+(int16_t)(cosf(ang)*17*scale),cy+(int16_t)(sinf(ang)*17*scale),cx+(int16_t)(cosf(ang)*21*scale),cy+(int16_t)(sinf(ang)*21*scale),color);}
}
void hubProgress(int16_t x,int16_t y,int16_t w,int16_t h,uint8_t value,uint16_t color){
  static int16_t oldX=-1,oldY=-1,oldW=0,oldH=0,oldInner=0;
  const int16_t inner=(int16_t)((w-4)*constrain(value,0,100)/100);
  const bool geometryChanged=(x!=oldX||y!=oldY||w!=oldW||h!=oldH);
  if(hubProgressNeedsInit||geometryChanged){
    hubTFT.drawRoundRect(x,y,w,h,3,HUB_LINE);
    hubTFT.fillRect(x+2,y+2,w-4,h-4,HUB_PANEL);
    if(inner>0)hubTFT.fillRoundRect(x+2,y+2,inner,h-4,2,color);
    hubProgressNeedsInit=false;
  }else if(inner<oldInner){
    // Erase only the obsolete tail; preserve the pixels that remain illuminated.
    hubTFT.fillRect(x+2+inner,y+2,oldInner-inner,h-4,HUB_PANEL);
  }else if(inner>oldInner){
    // Paint only the newly added segment.
    hubTFT.fillRect(x+2+oldInner,y+2,inner-oldInner,h-4,color);
  }
  oldX=x;oldY=y;oldW=w;oldH=h;oldInner=inner;
}
void hubHeader(int16_t w,const char *section){
  // Shared premium chrome: accent rail, compact wordmark and live network glyph.
  hubTFT.setTextWrap(false);
  hubTFT.fillRect(5,4,2,10,HUB_CYAN);
  hubTFT.setTextSize(1);hubTFT.setTextColor(HUB_CYAN);hubTFT.setCursor(10,5);hubTFT.print("GOODWIN");
  hubTFT.setTextColor(HUB_MUTED);hubTFT.setCursor(57,5);hubTFT.print(section);
  int16_t x=w-13;
  hubTFT.drawPixel(x-4,8,HUB_GREEN);hubTFT.drawLine(x-6,6,x-2,6,HUB_GREEN);hubTFT.drawLine(x-8,4,x,4,HUB_GREEN);
  hubTFT.fillCircle(x,10,2,WiFi.status()==WL_CONNECTED?HUB_GREEN:HUB_RED);
  hubTFT.drawFastHLine(5,18,w-10,HUB_LINE);
}
void hubClockFace(int16_t cx,int16_t cy,int16_t r){
  hubTFT.drawCircle(cx,cy,r,HUB_LINE);hubTFT.drawCircle(cx,cy,r-1,HUB_LINE);
  for(uint8_t i=0;i<12;i++){float a=(i*0.523599f)-1.570796f;int16_t x1=cx+(int16_t)(cosf(a)*(r-5));int16_t y1=cy+(int16_t)(sinf(a)*(r-5));int16_t x2=cx+(int16_t)(cosf(a)*(r-2));int16_t y2=cy+(int16_t)(sinf(a)*(r-2));hubTFT.drawLine(x1,y1,x2,y2,HUB_MUTED);}
  int hh=0,mm=0;if(timeText.length()>=5){hh=timeText.substring(0,2).toInt()%12;mm=timeText.substring(3,5).toInt();}
  float ma=(mm*0.10472f)-1.570796f;float ha=((hh*60+mm)*0.008727f)-1.570796f;
  hubTFT.drawLine(cx,cy,cx+(int16_t)(cosf(ha)*(r*0.48f)),cy+(int16_t)(sinf(ha)*(r*0.48f)),HUB_WHITE);
  hubTFT.drawLine(cx,cy,cx+(int16_t)(cosf(ma)*(r*0.75f)),cy+(int16_t)(sinf(ma)*(r*0.75f)),HUB_CYAN);
  hubTFT.fillCircle(cx,cy,3,HUB_YELLOW);
}


static void catalogHeader(int16_t w, const char *section, uint16_t bg, uint16_t accent) {
  hubTFT.setTextWrap(false);
  hubTFT.fillRect(5,4,2,10,accent);
  hubTFT.setTextSize(1);
  hubTFT.setTextColor(accent);
  hubTFT.setCursor(10,5); hubTFT.print("GOODWIN");
  hubTFT.setTextColor(bg == 0xFFFF ? 0x0841 : HUB_MUTED);
  hubTFT.setCursor(57,5); hubTFT.print(section);
  const int16_t x = w - 13;
  hubTFT.drawPixel(x-4,8,HUB_GREEN);
  hubTFT.drawLine(x-6,6,x-2,6,HUB_GREEN);
  hubTFT.drawLine(x-8,4,x,4,HUB_GREEN);
  hubTFT.fillCircle(x,10,2,WiFi.status()==WL_CONNECTED?HUB_GREEN:HUB_RED);
  hubTFT.drawFastHLine(5,18,w-10,bg == 0xFFFF ? 0xBDF7 : HUB_LINE);
}

static void catalogCard(int16_t x, int16_t y, int16_t w, int16_t h,
                        const char *label, uint16_t fill, uint16_t accent) {
  hubCard(x, y, w, h, fill, accent);
  hubTFT.setTextSize(1);
  hubTFT.setTextColor(accent);
  hubTFT.setCursor(x + 6, y + 5);
  hubTFT.print(label);
}

static const char *catalogLayoutTitle(uint8_t id) {
  static const char *titles[42] = {
    "HOME", "CLOCK", "WEATHER", "INDOOR", "CLIMATE", "LIGHT", "AURORA WX", "TFT TEST",
    "ORBIT", "TERMINAL", "DARK TECH", "AMBER", "GLASS UI", "CYBER",
    "COMPACT", "STATUS", "CLOCK XL", "TEMP XL", "WEATHER", "CLIMATE",
    "LIGHT+CLIM", "LIGHT+WX", "SYSTEM", "WI-FI", "MATTER",
    "MQTT", "VERT HOME", "VERT WX", "VERT CLIM", "NIGHT",
    "CONTRAST", "MONO", "WX DARK", "WX LIGHT", "ANALOG",
    "DIGITAL", "SENSOR", "NETWORK", "MATTER+MQ", "WX STATUS",
    "AMBIENT", "DIAG"
  };
  return id < 42 ? titles[id] : "GOODWIN";
}

static void drawExtendedLandscapeValues() {
  char v[28];
  const uint16_t black = hubLayoutId == 30 ? 0x0000 : (hubLayoutId == 33 ? 0xFFFF : HUB_BG);
  const uint16_t fg = hubLayoutId == 31 ? HUB_GREEN : (hubLayoutId == 33 ? 0x0841 : HUB_WHITE);
  switch (hubLayoutId) {
    case 14: case 15: case 16: case 29: case 35:
      drawValueBox(10,52,62,22,black,fg,2,timeText.c_str());
      drawValueBox(87,52,62,22,black,HUB_CYAN,1,dateText.c_str());
      snprintf(v,sizeof(v),sensorValid?"ROOM %.1f C  RH %.0f%%":"ROOM --.- C  RH --%%",sensorValid?indoorTempC:0.0f,sensorValid?indoorHumidity:0.0f);
      drawValueBox(10,101,140,14,black,HUB_MUTED,1,v);
      break;
    case 17: case 19: case 26: case 28: case 36:
      snprintf(v,sizeof(v),sensorValid?"%.1f C":"--.- C",sensorValid?indoorTempC:0.0f); drawValueBox(10,52,62,22,black,fg,2,v);
      snprintf(v,sizeof(v),sensorValid?"%.0f%% RH":"--%% RH",sensorValid?indoorHumidity:0.0f); drawValueBox(87,52,62,22,black,HUB_CYAN,2,v);
      snprintf(v,sizeof(v),"%u KB FREE",(unsigned)(ESP.getFreeHeap()/1024)); drawValueBox(10,101,140,14,black,HUB_MUTED,1,v);
      break;
    case 18: case 27: case 32: case 33: case 39:
      snprintf(v,sizeof(v),weatherValid?"%.1f C":"--.- C",weatherValid?outdoorTempC:0.0f); drawValueBox(10,52,62,22,black,fg,2,v);
      snprintf(v,sizeof(v),weatherValid?"WIND %.0f":"WIND --",weatherValid?outdoorWindSpeedKmh:0.0f); drawValueBox(87,52,62,22,black,HUB_CYAN,1,v);
      snprintf(v,sizeof(v),weatherValid?"RAIN %d%%  HUM %.0f%%":"RAIN --  HUM --",weatherValid?outdoorPrecipProbability:0,weatherValid?outdoorHumidity:0.0f);
      drawValueBox(10,101,140,14,black,HUB_MUTED,1,v);
      break;
    case 20: case 21:
      drawValueBox(10,52,62,22,black,lightOn?HUB_YELLOW:HUB_MUTED,2,lightOn?"ON":"OFF");
      snprintf(v,sizeof(v),hubLayoutId==20?(sensorValid?"%.1f C":"--.- C"):(weatherValid?"%.1f C":"--.- C"),hubLayoutId==20?(sensorValid?indoorTempC:0.0f):(weatherValid?outdoorTempC:0.0f));
      drawValueBox(87,52,62,22,black,HUB_CYAN,1,v);
      snprintf(v,sizeof(v),"BRIGHTNESS %u%%",brightnessPercent); drawValueBox(10,101,140,14,black,HUB_MUTED,1,v);
      break;
    case 22:
      drawValueBox(10,52,62,22,black,WiFi.status()==WL_CONNECTED?HUB_GREEN:HUB_RED,1,WiFi.status()==WL_CONNECTED?"WI-FI OK":"WI-FI OFF");
      drawValueBox(87,52,62,22,black,matterStarted?HUB_GREEN:HUB_RED,1,matterStarted?"MATTER OK":"MATTER OFF");
      snprintf(v,sizeof(v),"MQTT %s  HEAP %uK",mqttConnectedSnapshot?"OK":"OFF",(unsigned)(ESP.getFreeHeap()/1024)); drawValueBox(10,101,140,14,black,HUB_CYAN,1,v);
      break;
    case 23: case 37:
      snprintf(v,sizeof(v),"%d dBm",WiFi.status()==WL_CONNECTED?WiFi.RSSI():-127); drawValueBox(10,52,62,22,black,HUB_CYAN,1,v);
      drawValueBox(87,52,62,22,black,fg,1,WiFi.status()==WL_CONNECTED?"CONNECTED":"OFFLINE");
      drawValueBox(10,101,140,14,black,HUB_MUTED,1,WiFi.status()==WL_CONNECTED?WiFi.localIP().toString().c_str():"NO IP");
      break;
    case 24: case 38:
      drawValueBox(10,52,62,22,black,matterStarted?HUB_GREEN:HUB_RED,1,matterStarted?"MATTER ON":"MATTER OFF");
      drawValueBox(87,52,62,22,black,matterIsCommissioned()?HUB_GREEN:HUB_ORANGE,1,matterIsCommissioned()?"PAIRED":"UNPAIRED");
      drawValueBox(10,101,140,14,black,mqttConnectedSnapshot?HUB_GREEN:HUB_ORANGE,1,mqttConnectedSnapshot?"MQTT CONNECTED":"MQTT DISCONNECTED");
      break;
    case 25:
      drawValueBox(10,52,62,22,black,mqttConnectedSnapshot?HUB_GREEN:HUB_ORANGE,1,mqttConnectedSnapshot?"ONLINE":"OFFLINE");
      drawValueBox(87,52,62,22,black,HUB_CYAN,1,mqttEnabled?"ENABLED":"DISABLED");
      drawValueBox(10,101,140,14,black,HUB_MUTED,1,mqttHostForUi().c_str());
      break;
    case 30:
      drawValueBox(10,52,62,22,black,0xFFFF,2,timeText.c_str());
      snprintf(v,sizeof(v),sensorValid?"IN %.1f":"IN --.-",sensorValid?indoorTempC:0.0f); drawValueBox(87,52,62,22,black,0x07E0,1,v);
      snprintf(v,sizeof(v),weatherValid?"OUT %.1f":"OUT --.-",weatherValid?outdoorTempC:0.0f); drawValueBox(10,101,140,14,black,0xFFE0,1,v);
      break;
    case 34:
      hubTFT.fillCircle(hubTFT.width()/2,62,31,black);
      hubClockFace(hubTFT.width()/2,62,29);
      drawValueBox(10,110,140,14,black,HUB_WHITE,1,timeText.c_str());
      break;
    case 31:
      drawValueBox(10,52,62,22,black,HUB_GREEN,2,timeText.c_str());
      snprintf(v,sizeof(v),sensorValid?"TEMP %.1f":"TEMP --.-",sensorValid?indoorTempC:0.0f); drawValueBox(87,52,62,22,black,HUB_GREEN,1,v);
      snprintf(v,sizeof(v),"RSSI %d  HEAP %uK",WiFi.status()==WL_CONNECTED?WiFi.RSSI():-127,(unsigned)(ESP.getFreeHeap()/1024)); drawValueBox(10,101,140,14,black,HUB_GREEN,1,v);
      break;
    case 40:
      break;
    case 41:
      snprintf(v,sizeof(v),"UP %lu MIN",(unsigned long)(millis()/60000UL)); drawValueBox(10,52,62,22,black,fg,1,v);
      snprintf(v,sizeof(v),"HEAP %u KB",(unsigned)(ESP.getFreeHeap()/1024)); drawValueBox(87,52,62,22,black,HUB_CYAN,1,v);
      snprintf(v,sizeof(v),"RSSI %d dBm  MQTT %s",WiFi.status()==WL_CONNECTED?WiFi.RSSI():-127,mqttConnectedSnapshot?"OK":"OFF"); drawValueBox(10,101,140,14,black,HUB_MUTED,1,v);
      snprintf(v,sizeof(v),"AI %lu / ANOM %lu",(unsigned long)hubAIEvents,(unsigned long)hubAIAnomalyCount); drawValueBox(10,126,140,14,black,HUB_CYAN,1,v);
      break;
    default:
      snprintf(v,sizeof(v),sensorValid?"%.1f C":"--.- C",sensorValid?indoorTempC:0.0f); drawValueBox(10,52,62,22,black,fg,2,v);
      snprintf(v,sizeof(v),weatherValid?"%.1f C":"--.- C",weatherValid?outdoorTempC:0.0f); drawValueBox(87,52,62,22,black,HUB_CYAN,2,v);
      drawValueBox(10,101,140,14,black,HUB_MUTED,1,timeText.c_str());
      break;
  }
}

static void drawExtendedLandscapeLayout(int16_t w, int16_t h) {
  if (h <= 0) return;
  const uint16_t bg = hubLayoutId == 30 ? 0x0000 : (hubLayoutId == 33 ? 0xFFFF : HUB_BG);
  const uint16_t accent = hubLayoutId == 31 ? HUB_GREEN : (hubLayoutId == 33 ? 0x0841 : HUB_CYAN);
  if (hubLayoutId == 40) {
    hubTFT.fillScreen(0x0000);
    hubTFT.setTextSize(1); hubTFT.setTextColor(0x39E7);
    hubTFT.setCursor((w-42)/2,(h/2)-5); hubTFT.print("GOODWIN");
    hubTFT.drawFastHLine(w/2-18,h/2+9,36,HUB_CYAN);
    return;
  }
  hubTFT.fillGradientRect(0, 0, w, h, static_cast<uint16_t>(bg == 0xFFFF ? 0xFFFF : (bg == 0x0000 ? 0x0000 : 0x10A5)), static_cast<uint16_t>(bg));
  catalogHeader(w,catalogLayoutTitle(hubLayoutId),bg,accent);
  if (hubLayoutId == 34) {
    hubClockFace(w/2,62,29);
    hubTFT.setTextSize(1); hubTFT.setTextColor(HUB_MUTED); hubTFT.setCursor(9,101); hubTFT.print("ANALOG / LOCAL TIME");
    drawExtendedLandscapeValues();
    return;
  }
  if (hubLayoutId == 35 || hubLayoutId == 16 || hubLayoutId == 29) {
    catalogCard(5,25,72,75,"LOCAL TIME",bg,accent);
    catalogCard(82,25,73,75,"DATE / CLIMATE",bg,accent);
  } else if (hubLayoutId >= 22 && hubLayoutId <= 25) {
    catalogCard(5,25,72,75,"SERVICE A",bg,accent);
    catalogCard(82,25,73,75,"SERVICE B",bg,accent);
  } else if (hubLayoutId == 30 || hubLayoutId == 31) {
    hubTFT.drawRoundRect(5,25,150,75,5,accent);
    hubTFT.drawFastHLine(10,91,140,accent);
  } else {
    const char *left = (hubLayoutId==18||hubLayoutId==27||hubLayoutId==32||hubLayoutId==33||hubLayoutId==39)?"OUTDOOR":
                       (hubLayoutId==20||hubLayoutId==21)?"LIGHT":"INDOOR";
    const char *right = (hubLayoutId==20||hubLayoutId==21)?"ENVIRONMENT":
                        (hubLayoutId==22||hubLayoutId==23)?"NETWORK":"LIVE DATA";
    catalogCard(5,25,72,75,left,bg,accent);
    catalogCard(82,25,73,75,right,bg,accent);
  }
  hubTFT.drawFastHLine(8,98,w-16,0x2149);
  drawExtendedLandscapeValues();
}

static void drawExtendedLayoutValues() {
  if (hubTFT.width() > hubTFT.height()) {
    drawExtendedLandscapeValues();
    return;
  }
  char v[28];
  switch (hubLayoutId) {
    case 14: // Compact grid
      drawValueBox(10, 43, 48, 18, HUB_PANEL, HUB_WHITE, 1, timeText.c_str());
      snprintf(v,sizeof(v),sensorValid?"%.1fC":"--.-C",sensorValid?indoorTempC:0.0f); drawValueBox(10,78,48,17,HUB_PANEL2,HUB_CYAN,1,v);
      snprintf(v,sizeof(v),sensorValid?"%.0f%%":"--%%",sensorValid?indoorHumidity:0.0f); drawValueBox(69,78,48,17,HUB_PANEL2,HUB_WHITE,1,v);
      snprintf(v,sizeof(v),weatherValid?"%.1fC":"--.-C",weatherValid?outdoorTempC:0.0f); drawValueBox(10,127,48,17,HUB_PANEL,HUB_WHITE,1,v);
      drawValueBox(69,127,48,17,HUB_PANEL2,lightOn?HUB_YELLOW:HUB_MUTED,1,lightOn?"ON":"OFF");
      break;
    case 15: // Status strips
      drawValueBox(8,27,110,20,HUB_BG,HUB_WHITE,2,timeText.c_str());
      snprintf(v,sizeof(v),sensorValid?"%.1f C  /  %.0f%%":"--.- C  /  --%%",sensorValid?indoorTempC:0.0f,sensorValid?indoorHumidity:0.0f); drawValueBox(8,62,110,16,HUB_PANEL,HUB_CYAN,1,v);
      snprintf(v,sizeof(v),weatherValid?"%.1f C  WIND %.0f":"--.- C  WIND --",weatherValid?outdoorTempC:0.0f,weatherValid?outdoorWindSpeedKmh:0.0f); drawValueBox(8,96,110,16,HUB_PANEL2,HUB_WHITE,1,v);
      drawValueBox(8,130,110,14,HUB_BG,WiFi.status()==WL_CONNECTED?HUB_GREEN:HUB_RED,1,WiFi.status()==WL_CONNECTED?"NETWORK ONLINE":"NETWORK OFFLINE");
      break;
    case 16: // Big clock
      drawValueBox(8,48,112,30,HUB_BG,HUB_WHITE,3,timeText.c_str());
      drawValueBox(8,82,112,14,HUB_BG,HUB_MUTED,1,dateText.c_str());
      snprintf(v,sizeof(v),sensorValid?"ROOM  %.1f C":"ROOM  --.- C",sensorValid?indoorTempC:0.0f); drawValueBox(8,118,112,20,HUB_PANEL,HUB_CYAN,2,v);
      break;
    case 17: // Big indoor temperature
      snprintf(v,sizeof(v),sensorValid?"%.1f":"--.-",sensorValid?indoorTempC:0.0f); drawValueBox(8,55,112,32,HUB_PANEL,HUB_WHITE,3,v);
      snprintf(v,sizeof(v),sensorValid?"HUMIDITY  %.0f%%":"HUMIDITY  --%%",sensorValid?indoorHumidity:0.0f); drawValueBox(8,101,112,18,HUB_PANEL2,HUB_CYAN,1,v);
      drawValueBox(8,130,112,14,HUB_BG,HUB_MUTED,1,timeText.c_str());
      break;
    case 18: // Weather cards
      snprintf(v,sizeof(v),weatherValid?"%.1f C":"--.- C",weatherValid?outdoorTempC:0.0f); drawValueBox(10,95,48,22,HUB_PANEL,HUB_WHITE,1,v);
      snprintf(v,sizeof(v),weatherValid?"FEELS %.1f":"FEELS --.-",weatherValid?outdoorFeelsLikeC:0.0f); drawValueBox(67,95,50,14,HUB_PANEL2,HUB_CYAN,1,v);
      snprintf(v,sizeof(v),weatherValid?"WIND %.0f":"WIND --",weatherValid?outdoorWindSpeedKmh:0.0f); drawValueBox(10,120,48,16,HUB_PANEL,HUB_WHITE,1,v);
      snprintf(v,sizeof(v),weatherValid?"RAIN %d%%":"RAIN --",weatherValid?outdoorPrecipProbability:0); drawValueBox(67,120,50,16,HUB_PANEL2,HUB_CYAN,1,v);
      break;
    case 19: // Climate cards
      snprintf(v,sizeof(v),sensorValid?"%.1f C":"--.- C",sensorValid?indoorTempC:0.0f); drawValueBox(12,72,45,24,HUB_PANEL,HUB_WHITE,1,v);
      snprintf(v,sizeof(v),sensorValid?"%.0f%%":"--%%",sensorValid?indoorHumidity:0.0f); drawValueBox(71,72,45,24,HUB_PANEL2,HUB_CYAN,1,v);
      drawValueBox(12,127,104,14,HUB_BG,HUB_MUTED,1,sensorValid?"ROOM CLIMATE / LIVE":"SENSOR WAITING");
      break;
    case 20: // Light + climate
      hubTFT.fillRect(8,39,52,54,HUB_BG);
      hubBulbIcon(34,65,1,lightOn?HUB_YELLOW:HUB_MUTED);
      hubProgress(8,139,112,7,brightnessPercent,HUB_YELLOW);
      drawValueBox(10,91,48,22,HUB_BG,lightOn?HUB_YELLOW:HUB_MUTED,2,lightOn?"ON":"OFF");
      snprintf(v,sizeof(v),sensorValid?"%.1f C":"--.- C",sensorValid?indoorTempC:0.0f); drawValueBox(69,70,48,18,HUB_PANEL2,HUB_WHITE,1,v);
      snprintf(v,sizeof(v),sensorValid?"%.0f%% RH":"--%% RH",sensorValid?indoorHumidity:0.0f); drawValueBox(69,108,48,18,HUB_PANEL2,HUB_CYAN,1,v);
      break;
    case 21: // Light + weather
      hubTFT.fillRect(8,39,52,54,HUB_BG);
      hubBulbIcon(34,65,1,lightOn?HUB_YELLOW:HUB_MUTED);
      hubProgress(8,139,112,7,brightnessPercent,HUB_YELLOW);
      drawValueBox(10,91,48,22,HUB_BG,lightOn?HUB_YELLOW:HUB_MUTED,2,lightOn?"ON":"OFF");
      snprintf(v,sizeof(v),weatherValid?"%.1f C":"--.- C",weatherValid?outdoorTempC:0.0f); drawValueBox(69,70,48,18,HUB_PANEL2,HUB_WHITE,1,v);
      snprintf(v,sizeof(v),weatherValid?"WIND %.0f":"WIND --",weatherValid?outdoorWindSpeedKmh:0.0f); drawValueBox(69,108,48,18,HUB_PANEL2,HUB_CYAN,1,v);
      break;
    case 22: // System status
      drawValueBox(10,56,47,18,HUB_PANEL,WiFi.status()==WL_CONNECTED?HUB_GREEN:HUB_RED,1,WiFi.status()==WL_CONNECTED?"ONLINE":"OFFLINE");
      drawValueBox(69,56,47,18,HUB_PANEL2,matterStarted?HUB_GREEN:HUB_RED,1,matterStarted?"READY":"STOPPED");
      drawValueBox(10,111,47,18,HUB_PANEL,mqttConnectedSnapshot?HUB_GREEN:HUB_ORANGE,1,mqttConnectedSnapshot?"LINK OK":"NO LINK");
      snprintf(v,sizeof(v),"%u KB",(unsigned)(ESP.getFreeHeap()/1024)); drawValueBox(69,111,47,18,HUB_PANEL2,HUB_CYAN,1,v);
      break;
    case 23: // Wi-Fi status
      snprintf(v,sizeof(v),"%d dBm",WiFi.status()==WL_CONNECTED?WiFi.RSSI():-127); drawValueBox(10,57,68,25,HUB_PANEL,HUB_CYAN,1,v);
      drawValueBox(10,96,106,14,HUB_PANEL2,HUB_WHITE,1,WiFi.status()==WL_CONNECTED?WiFi.localIP().toString().c_str():"NOT CONNECTED");
      drawValueBox(10,127,106,14,HUB_BG,HUB_MUTED,1,WiFi.status()==WL_CONNECTED?WiFi.SSID().c_str():"NO SSID");
      break;
    case 24: // Matter status
      drawValueBox(30,59,68,16,HUB_BG,matterStarted?HUB_GREEN:HUB_RED,1,matterStarted?"READY":"OFFLINE");
      drawValueBox(10,94,106,16,HUB_PANEL2,matterIsCommissioned()?HUB_GREEN:HUB_ORANGE,1,matterIsCommissioned()?"FABRIC COMMISSIONED":"WAITING TO PAIR");
      drawValueBox(10,127,106,14,HUB_BG,climateEndpointReady?HUB_CYAN:HUB_MUTED,1,climateEndpointReady?"CLIMATE ENDPOINT READY":"CLIMATE ENDPOINT --");
      break;
    case 25: // MQTT status
      drawValueBox(10,56,90,22,HUB_PANEL,mqttConnectedSnapshot?HUB_GREEN:HUB_ORANGE,1,mqttConnectedSnapshot?"CONNECTED":"DISCONNECTED");
      drawValueBox(10,94,106,14,HUB_PANEL2,HUB_WHITE,1,mqttEnabled?"MQTT ENABLED":"MQTT DISABLED");
      drawValueBox(10,126,106,16,HUB_BG,HUB_MUTED,1,mqttHostForUi().c_str());
      break;
    case 26: // Vertical clean
      drawValueBox(10,36,106,25,HUB_BG,HUB_WHITE,2,timeText.c_str());
      snprintf(v,sizeof(v),sensorValid?"%.1f C":"--.- C",sensorValid?indoorTempC:0.0f); drawValueBox(10,82,106,22,HUB_PANEL,HUB_CYAN,2,v);
      snprintf(v,sizeof(v),sensorValid?"HUMIDITY  %.0f%%":"HUMIDITY  --%%",sensorValid?indoorHumidity:0.0f); drawValueBox(10,119,106,16,HUB_PANEL2,HUB_WHITE,1,v);
      break;
    case 27: // Vertical weather
      snprintf(v,sizeof(v),weatherValid?"%.1f":"--.-",weatherValid?outdoorTempC:0.0f); drawValueBox(10,88,106,32,HUB_PANEL,HUB_WHITE,3,v);
      snprintf(v,sizeof(v),weatherValid?"WIND %.0f km/h":"WIND --",weatherValid?outdoorWindSpeedKmh:0.0f); drawValueBox(10,122,106,16,HUB_PANEL2,HUB_CYAN,1,v);
      snprintf(v,sizeof(v),weatherValid?"RAIN %d%%":"RAIN --",weatherValid?outdoorPrecipProbability:0); drawValueBox(10,140,106,10,HUB_BG,HUB_MUTED,1,v);
      break;
    case 28: // Vertical climate
      snprintf(v,sizeof(v),sensorValid?"%.1f C":"--.- C",sensorValid?indoorTempC:0.0f); drawValueBox(10,62,106,24,HUB_PANEL,HUB_WHITE,2,v);
      snprintf(v,sizeof(v),sensorValid?"%.0f%% RH":"--%% RH",sensorValid?indoorHumidity:0.0f); drawValueBox(10,111,106,24,HUB_PANEL2,HUB_CYAN,2,v);
      break;
    case 29: // Night
      drawValueBox(10,54,106,30,HUB_BG,HUB_WHITE,3,timeText.c_str());
      drawValueBox(10,90,106,14,HUB_BG,HUB_MUTED,1,dateText.c_str());
      snprintf(v,sizeof(v),sensorValid?"%.1f C  ·  %.0f%%":"--.- C  ·  --%%",sensorValid?indoorTempC:0.0f,sensorValid?indoorHumidity:0.0f); drawValueBox(10,126,106,16,HUB_BG,0x5DDF,1,v);
      break;
    case 30: // High contrast
      drawValueBox(8,34,112,28,0x0000,0xFFFF,3,timeText.c_str());
      snprintf(v,sizeof(v),sensorValid?"ROOM %.1f C":"ROOM --.- C",sensorValid?indoorTempC:0.0f); drawValueBox(8,81,112,18,0x0000,0x07E0,2,v);
      snprintf(v,sizeof(v),weatherValid?"OUT  %.1f C":"OUT  --.- C",weatherValid?outdoorTempC:0.0f); drawValueBox(8,116,112,18,0x0000,0xFFE0,2,v);
      break;
    case 31: // Monochrome terminal
      drawValueBox(10,54,106,18,HUB_BG,HUB_GREEN,2,timeText.c_str());
      snprintf(v,sizeof(v),"> ROOM T  %.1f",sensorValid?indoorTempC:0.0f); drawValueBox(10,82,106,14,HUB_BG,HUB_GREEN,1,v);
      snprintf(v,sizeof(v),"> ROOM RH %.0f",sensorValid?indoorHumidity:0.0f); drawValueBox(10,106,106,14,HUB_BG,HUB_GREEN,1,v);
      snprintf(v,sizeof(v),"> OUT T   %.1f",weatherValid?outdoorTempC:0.0f); drawValueBox(10,130,106,14,HUB_BG,HUB_GREEN,1,v);
      break;
    case 32: // Weather dark
      snprintf(v,sizeof(v),weatherValid?"%.1f C":"--.- C",weatherValid?outdoorTempC:0.0f); drawValueBox(10,91,106,26,HUB_PANEL,HUB_WHITE,2,v);
      snprintf(v,sizeof(v),weatherValid?"FEELS %.1f C":"FEELS --.- C",weatherValid?outdoorFeelsLikeC:0.0f); drawValueBox(10,120,106,14,HUB_PANEL2,HUB_CYAN,1,v);
      snprintf(v,sizeof(v),weatherValid?"WIND %.0f  RAIN %d%%":"WIND --  RAIN --",weatherValid?outdoorWindSpeedKmh:0.0f,weatherValid?outdoorPrecipProbability:0); drawValueBox(10,137,106,10,HUB_BG,HUB_MUTED,1,v);
      break;
    case 33: // Weather light
      snprintf(v,sizeof(v),weatherValid?"%.1f C":"--.- C",weatherValid?outdoorTempC:0.0f); drawValueBox(10,84,106,26,0xFFFF,0x0841,2,v);
      snprintf(v,sizeof(v),weatherValid?"HUM %.0f%%":"HUM --%%",weatherValid?outdoorHumidity:0.0f); drawValueBox(10,116,106,14,0xFFFF,0x0841,1,v);
      snprintf(v,sizeof(v),weatherValid?"PRESS %.0f hPa":"PRESS ----",weatherValid?outdoorPressureHpa:0.0f); drawValueBox(10,136,106,14,0xFFFF,0x0841,1,v);
      break;
    case 34: // Analog clock
      hubTFT.fillCircle(hubTFT.width()/2,76,min(hubTFT.width(),hubTFT.height())/3+2,HUB_BG);
      hubClockFace(hubTFT.width()/2,76,min(hubTFT.width(),hubTFT.height())/3);
      drawValueBox(10,129,106,16,HUB_BG,HUB_WHITE,1,timeText.c_str());
      break;
    case 35: // Digital clock
      drawValueBox(8,59,112,32,HUB_BG,HUB_WHITE,3,timeText.c_str());
      drawValueBox(8,99,112,16,HUB_BG,HUB_MUTED,1,dateText.c_str());
      break;
    case 36: // Sensor info
      snprintf(v,sizeof(v),sensorValid?"%.1f C":"--.- C",sensorValid?indoorTempC:0.0f); drawValueBox(10,55,106,20,HUB_PANEL,HUB_WHITE,2,v);
      snprintf(v,sizeof(v),sensorValid?"%.0f%% RH":"--%% RH",sensorValid?indoorHumidity:0.0f); drawValueBox(10,91,106,18,HUB_PANEL2,HUB_CYAN,1,v);
      snprintf(v,sizeof(v),"%u KB FREE",(unsigned)(ESP.getFreeHeap()/1024)); drawValueBox(10,126,106,14,HUB_BG,HUB_MUTED,1,v);
      break;
    case 37: // Network info
      snprintf(v,sizeof(v),"%d dBm",WiFi.status()==WL_CONNECTED?WiFi.RSSI():-127); drawValueBox(10,54,106,22,HUB_PANEL,HUB_CYAN,2,v);
      drawValueBox(10,91,106,14,HUB_PANEL2,HUB_WHITE,1,WiFi.status()==WL_CONNECTED?WiFi.localIP().toString().c_str():"NO IP");
      drawValueBox(10,124,106,14,HUB_BG,HUB_MUTED,1,WiFi.status()==WL_CONNECTED?WiFi.SSID().c_str():"DISCONNECTED");
      break;
    case 38: // Matter + MQTT info
      drawValueBox(10,54,106,18,HUB_PANEL,matterStarted?HUB_GREEN:HUB_RED,1,matterStarted?"MATTER ONLINE":"MATTER OFFLINE");
      drawValueBox(10,88,106,18,HUB_PANEL2,matterIsCommissioned()?HUB_GREEN:HUB_ORANGE,1,matterIsCommissioned()?"FABRIC PAIRED":"NOT PAIRED");
      drawValueBox(10,122,106,18,HUB_BG,mqttConnectedSnapshot?HUB_GREEN:HUB_ORANGE,1,mqttConnectedSnapshot?"MQTT CONNECTED":"MQTT OFFLINE");
      break;
    case 39: { // Weather diagnostics
      char status[64], provider[24]; copyWeatherText(status,sizeof(status),provider,sizeof(provider));
      drawValueBox(10,55,106,20,HUB_PANEL,weatherValid?HUB_GREEN:HUB_ORANGE,1,weatherValid?"WEATHER LIVE":"NO WEATHER DATA");
      drawValueBox(10,91,106,14,HUB_PANEL2,HUB_WHITE,1,provider);
      drawValueBox(10,124,106,14,HUB_BG,HUB_MUTED,1,status);
      break;
    }
    case 40: // Ambient empty
      break;
    case 41: // Diagnostics
      snprintf(v,sizeof(v),"UP %lu MIN",(unsigned long)(millis()/60000UL)); drawValueBox(10,50,106,16,HUB_PANEL,HUB_WHITE,1,v);
      snprintf(v,sizeof(v),"HEAP %u KB",(unsigned)(ESP.getFreeHeap()/1024)); drawValueBox(10,81,106,16,HUB_PANEL2,HUB_CYAN,1,v);
      snprintf(v,sizeof(v),"RSSI %d dBm",WiFi.status()==WL_CONNECTED?WiFi.RSSI():-127); drawValueBox(10,106,106,14,HUB_BG,HUB_MUTED,1,v);
      snprintf(v,sizeof(v),"AI %lu  ANOM %lu",(unsigned long)hubAIEvents,(unsigned long)hubAIAnomalyCount); drawValueBox(10,126,106,14,HUB_PANEL2,HUB_CYAN,1,v);
      break;
  }
}

static void drawExtendedLayout(int16_t w, int16_t h) {
  if (h <= 0) return;
  if (w > h) {
    drawExtendedLandscapeLayout(w, h);
    return;
  }
  const uint16_t accent = (hubLayoutId == 30 || hubLayoutId == 31) ? HUB_GREEN :
                          (hubLayoutId == 33 ? 0x0841 : HUB_CYAN);
  if (hubLayoutId == 40) {
    hubTFT.fillScreen(0x0000);
    hubTFT.setTextSize(1);
    hubTFT.setTextColor(0x39E7);
    hubTFT.setCursor((w - 42) / 2, h / 2 - 5);
    hubTFT.print("GOODWIN");
    hubTFT.drawFastHLine(w / 2 - 18, h / 2 + 9, 36, HUB_CYAN);
    return;
  }
  if (hubLayoutId == 30) hubTFT.fillScreen(0x0000);
  else if (hubLayoutId == 33) hubTFT.fillScreen(0xFFFF);
  catalogHeader(w, catalogLayoutTitle(hubLayoutId), hubLayoutId == 33 ? 0xFFFF : (hubLayoutId == 30 ? 0x0000 : HUB_BG), accent);
  hubTFT.setTextColor(hubLayoutId == 33 ? 0x0841 : accent);

  switch (hubLayoutId) {
    case 14:
      catalogCard(5,27,57,66,"TIME",HUB_PANEL,HUB_CYAN); catalogCard(66,27,57,66,"CLIMATE",HUB_PANEL2,HUB_CYAN);
      catalogCard(5,99,57,53,"OUTSIDE",HUB_PANEL,HUB_CYAN); catalogCard(66,99,57,53,"LIGHT",HUB_PANEL2,HUB_YELLOW);
      break;
    case 15:
      hubTFT.drawFastHLine(8,54,w-16,HUB_LINE); hubTFT.drawFastHLine(8,88,w-16,HUB_LINE); hubTFT.drawFastHLine(8,122,w-16,HUB_LINE);
      hubTFT.setTextSize(1); hubTFT.setTextColor(HUB_MUTED); hubTFT.setCursor(8,48); hubTFT.print("INDOOR CLIMATE");
      hubTFT.setCursor(8,82); hubTFT.print("OUTDOOR CONDITIONS"); hubTFT.setCursor(8,116); hubTFT.print("CONNECTIVITY");
      break;
    case 16:
      hubTFT.setTextSize(1); hubTFT.setTextColor(HUB_MUTED); hubTFT.setCursor(8,31); hubTFT.print("LOCAL TIME");
      hubTFT.drawFastHLine(8,105,w-16,HUB_LINE); hubTFT.setCursor(8,108); hubTFT.print("INDOOR TEMPERATURE");
      break;
    case 17:
      catalogCard(5,38,118,91,"ROOM TEMPERATURE",HUB_PANEL,HUB_CYAN);
      hubTFT.setTextColor(HUB_MUTED); hubTFT.setCursor(8,137); hubTFT.print("LIVE CLIMATE SENSOR");
      break;
    case 18:
      hubWeatherIcon(w/2,47,1); catalogCard(5,77,57,69,"OUTSIDE",HUB_PANEL,HUB_CYAN);
      catalogCard(66,77,57,69,"WIND / RAIN",HUB_PANEL2,HUB_CYAN);
      break;
    case 19:
      catalogCard(5,36,57,96,"TEMPERATURE",HUB_PANEL,HUB_ORANGE);
      catalogCard(66,36,57,96,"HUMIDITY",HUB_PANEL2,HUB_CYAN);
      break;
    case 20:
      hubBulbIcon(34,65,1,lightOn?HUB_YELLOW:HUB_MUTED);
      catalogCard(67,39,56,93,"CLIMATE",HUB_PANEL2,HUB_CYAN);
      hubTFT.setTextSize(1); hubTFT.setTextColor(HUB_MUTED); hubTFT.setCursor(8,123); hubTFT.print("BRIGHTNESS");
      hubProgress(8,139,112,7,brightnessPercent,HUB_YELLOW);
      break;
    case 21:
      hubBulbIcon(34,65,1,lightOn?HUB_YELLOW:HUB_MUTED);
      catalogCard(67,39,56,93,"OUTSIDE",HUB_PANEL2,HUB_CYAN);
      hubTFT.setTextSize(1); hubTFT.setTextColor(HUB_MUTED); hubTFT.setCursor(8,123); hubTFT.print("GOODWIN LIGHT");
      hubProgress(8,139,112,7,brightnessPercent,HUB_YELLOW);
      break;
    case 22:
      catalogCard(5,31,57,51,"WI-FI",HUB_PANEL,HUB_GREEN); catalogCard(66,31,57,51,"MATTER",HUB_PANEL2,HUB_CYAN);
      catalogCard(5,88,57,51,"MQTT",HUB_PANEL2,HUB_YELLOW); catalogCard(66,88,57,51,"MEMORY",HUB_PANEL,HUB_CYAN);
      break;
    case 23:
      hubTFT.drawRoundRect(8,36,w-16,50,8,HUB_LINE);
      for(uint8_t i=0;i<5;i++){int bh=7+i*6;hubTFT.fillRoundRect(86+i*7,80-bh,5,bh,2,i<3?HUB_GREEN:HUB_CYAN);}
      hubTFT.setTextSize(1);hubTFT.setTextColor(HUB_MUTED);hubTFT.setCursor(10,101);hubTFT.print("LOCAL NETWORK");
      hubTFT.drawFastHLine(10,119,w-20,HUB_LINE);
      break;
    case 24:
      hubTFT.drawCircle(w/2,67,28,HUB_LINE); hubTFT.drawCircle(w/2,67,23,matterStarted?HUB_GREEN:HUB_RED);
      hubTFT.fillCircle(w/2,67,5,matterStarted?HUB_GREEN:HUB_RED);
      hubTFT.setTextSize(1);hubTFT.setTextColor(HUB_MUTED);hubTFT.setCursor(10,111);hubTFT.print("DEVICE COMMISSIONING");
      break;
    case 25:
      hubTFT.setTextSize(1);hubTFT.setTextColor(HUB_MUTED);hubTFT.setCursor(10,37);hubTFT.print("BROKER CONNECTION");
      hubTFT.drawRoundRect(8,53,w-16,35,7,HUB_LINE);
      hubTFT.fillCircle(w-20,70,5,mqttConnectedSnapshot?HUB_GREEN:HUB_ORANGE);
      hubTFT.setCursor(10,101);hubTFT.print("MQTT TELEMETRY");
      hubTFT.drawFastHLine(10,116,w-20,HUB_LINE);
      break;
    case 26:
      hubTFT.setTextSize(1);hubTFT.setTextColor(HUB_MUTED);hubTFT.setCursor(10,25);hubTFT.print("YOUR HOME AT A GLANCE");
      catalogCard(5,63,118,37,"ROOM",HUB_PANEL,HUB_CYAN); catalogCard(5,106,118,43,"COMFORT",HUB_PANEL2,HUB_CYAN);
      break;
    case 27:
      hubWeatherIcon(w/2,42,1); catalogCard(5,70,118,76,"FORECAST NOW",HUB_PANEL,HUB_CYAN);
      break;
    case 28:
      catalogCard(5,31,118,54,"TEMPERATURE",HUB_PANEL,HUB_ORANGE);
      catalogCard(5,91,118,55,"RELATIVE HUMIDITY",HUB_PANEL2,HUB_CYAN);
      break;
    case 29:
      hubTFT.drawFastHLine(8,106,w-16,0x2149);
      hubTFT.setTextSize(1);hubTFT.setTextColor(0x5DDF);hubTFT.setCursor(10,122);hubTFT.print("QUIET HOURS  /  AMBIENT");
      break;
    case 30:
      hubTFT.drawFastHLine(8,70,w-16,0xFFFF); hubTFT.drawFastHLine(8,105,w-16,0x07E0);
      hubTFT.setTextSize(1);hubTFT.setTextColor(0xFFFF);hubTFT.setCursor(8,139);hubTFT.print("GOODWIN / HIGH CONTRAST");
      break;
    case 31:
      hubTFT.drawFastHLine(8,51,w-16,HUB_GREEN);hubTFT.drawFastHLine(8,139,w-16,HUB_GREEN);
      hubTFT.setTextSize(1);hubTFT.setTextColor(HUB_GREEN);hubTFT.setCursor(10,38);hubTFT.print("SYSTEM CONSOLE");
      break;
    case 32:
      hubWeatherIcon(w/2,43,1); catalogCard(5,75,118,72,"CURRENT CONDITIONS",HUB_PANEL,HUB_CYAN);
      break;
    case 33:
      hubTFT.fillRoundRect(5,28,118,122,10,0xFFFF);hubTFT.drawRoundRect(5,28,118,122,10,0xBDF7);
      hubTFT.setTextColor(0x0841);hubTFT.setTextSize(1);hubTFT.setCursor(12,39);hubTFT.print("WEATHER REPORT");
      hubWeatherIcon(w/2,60,1);
      break;
    case 34:
      hubClockFace(w/2,76,min(w,h)/3);
      hubTFT.setTextSize(1);hubTFT.setTextColor(HUB_MUTED);hubTFT.setCursor(10,148);hubTFT.print("ANALOG / LOCAL TIME");
      break;
    case 35:
      hubTFT.drawRoundRect(5,43,118,75,10,HUB_LINE);hubTFT.drawFastHLine(14,91,w-28,HUB_LINE);
      hubTFT.setTextSize(1);hubTFT.setTextColor(HUB_MUTED);hubTFT.setCursor(10,29);hubTFT.print("DIGITAL CHRONOMETER");
      break;
    case 36:
      catalogCard(5,35,118,42,"ROOM SENSOR",HUB_PANEL,HUB_CYAN);catalogCard(5,84,118,57,"ESP32 HEALTH",HUB_PANEL2,HUB_GREEN);
      break;
    case 37:
      catalogCard(5,35,118,43,"WI-FI SIGNAL",HUB_PANEL,HUB_GREEN);
      catalogCard(5,86,118,57,"IP / NETWORK",HUB_PANEL2,HUB_CYAN);
      break;
    case 38:
      catalogCard(5,34,118,34,"MATTER FABRIC",HUB_PANEL,HUB_CYAN);
      catalogCard(5,74,118,34,"MQTT BROKER",HUB_PANEL2,HUB_GREEN);
      catalogCard(5,114,118,30,"CLIMATE ENDPOINT",HUB_PANEL,HUB_CYAN);
      break;
    case 39:
      catalogCard(5,36,118,39,"WEATHER SOURCE",HUB_PANEL,HUB_CYAN);
      catalogCard(5,83,118,59,"PROVIDER STATUS",HUB_PANEL2,HUB_CYAN);
      break;
    case 41:
      hubTFT.drawRoundRect(6,29,116,116,7,HUB_LINE);
      hubTFT.setTextSize(1);hubTFT.setTextColor(HUB_MUTED);hubTFT.setCursor(12,37);hubTFT.print("DEVICE TELEMETRY");
      for(uint8_t i=0;i<4;i++)hubTFT.drawFastHLine(12,68+i*19,104,0x2149);
      break;
  }
  drawExtendedLayoutValues();
}

static void drawNexusDisplayScene(int16_t w, int16_t h, bool landscape) {
  const uint16_t panelA = 0x10A4;
  const uint16_t panelB = 0x0822;
  const uint16_t line = 0x2949;
  const bool online = WiFi.status() == WL_CONNECTED;
  const uint16_t linkColor = online ? HUB_GREEN : HUB_RED;

  hubTFT.fillGradientRect(0, 0, w, h, 0x10A5, 0x0000);
  hubTFT.setTextSize(1);
  hubTFT.setTextColor(HUB_CYAN);
  hubTFT.setCursor(7, 5);
  hubTFT.print("GOODWIN");
  hubTFT.setTextColor(HUB_MUTED);
  hubTFT.setCursor(54, 5);
  hubTFT.print("/ NEXUS");
  hubTFT.fillCircle(w - 12, 9, 3, linkColor);
  hubTFT.drawFastHLine(7, 18, w - 14, line);

  if (landscape) {
    hubTFT.setTextSize(2);
    hubTFT.setTextColor(HUB_WHITE);
    hubTFT.setCursor(7, 23);
    hubTFT.print(timeText);
    hubTFT.setTextSize(1);
    hubTFT.setTextColor(HUB_MUTED);
    hubTFT.setCursor(w - 51, 29);
    hubTFT.print(dateText.substring(0, 5));

    hubTFT.drawRoundRect(5, 45, 73, 58, 7, HUB_CYAN);
    hubTFT.fillRoundRect(6, 46, 71, 56, 6, panelA);
    hubTFT.drawRoundRect(82, 45, 73, 58, 7, 0x7DFF);
    hubTFT.fillRoundRect(83, 46, 71, 56, 6, panelB);

    hubTFT.setTextSize(1);
    hubTFT.setTextColor(HUB_MUTED);
    hubTFT.setCursor(11, 52);
    hubTFT.print("INDOOR / DHT22");
    hubTFT.setTextSize(2);
    hubTFT.setTextColor(sensorValid ? HUB_WHITE : HUB_MUTED);
    hubTFT.setCursor(11, 68);
    if (sensorValid) hubTFT.printf("%.1f", indoorTempC); else hubTFT.print("--.-");
    hubTFT.setTextSize(1);
    hubTFT.setTextColor(HUB_CYAN);
    hubTFT.setCursor(12, 89);
    if (sensorValid) hubTFT.printf("RH %.0f%%", indoorHumidity); else hubTFT.print("RH --%");

    hubTFT.setTextColor(HUB_MUTED);
    hubTFT.setCursor(89, 52);
    hubTFT.print("OUTSIDE / WX");
    hubTFT.setTextSize(2);
    hubTFT.setTextColor(weatherValid ? HUB_WHITE : HUB_MUTED);
    hubTFT.setCursor(89, 68);
    if (weatherValid) hubTFT.printf("%.1f", outdoorTempC); else hubTFT.print("--.-");
    hubTFT.setTextSize(1);
    hubTFT.setTextColor(HUB_CYAN);
    hubTFT.setCursor(89, 89);
    if (weatherValid) hubTFT.printf("W %.0f km/h", outdoorWindSpeedKmh); else hubTFT.print("WAITING");

    hubTFT.drawFastHLine(7, 111, w - 14, line);
    hubTFT.setTextColor(linkColor);
    hubTFT.setCursor(7, 117);
    hubTFT.print(online ? "NETWORK ONLINE" : "NETWORK OFFLINE");
    hubTFT.setTextColor(lightOn ? HUB_YELLOW : HUB_MUTED);
    hubTFT.setCursor(w - 61, 117);
    hubTFT.printf("LIGHT %u%%", lightOn ? brightnessPercent : 0);
    return;
  }

  hubTFT.setTextSize(2);
  hubTFT.setTextColor(HUB_WHITE);
  hubTFT.setCursor(7, 24);
  hubTFT.print(timeText);
  hubTFT.setTextSize(1);
  hubTFT.setTextColor(HUB_MUTED);
  hubTFT.setCursor(82, 30);
  hubTFT.print(dateText.substring(0, 5));

  hubTFT.drawRoundRect(5, 46, 118, 55, 8, HUB_CYAN);
  hubTFT.fillRoundRect(6, 47, 116, 53, 7, panelA);
  hubTFT.setTextSize(1);
  hubTFT.setTextColor(HUB_MUTED);
  hubTFT.setCursor(12, 53);
  hubTFT.print("INDOOR / DHT22");
  hubTFT.setTextSize(3);
  hubTFT.setTextColor(sensorValid ? HUB_WHITE : HUB_MUTED);
  hubTFT.setCursor(12, 66);
  if (sensorValid) hubTFT.printf("%.1f", indoorTempC); else hubTFT.print("--.-");
  hubTFT.setTextSize(1);
  hubTFT.setTextColor(HUB_CYAN);
  hubTFT.setCursor(87, 78);
  if (sensorValid) hubTFT.printf("RH %.0f%%", indoorHumidity); else hubTFT.print("RH --%");
  hubTFT.drawRoundRect(12, 91, 103, 4, 2, line);
  hubTFT.fillRoundRect(13, 92, sensorValid ? (int16_t)(101.0f * constrain(indoorHumidity, 0.0f, 100.0f) / 100.0f) : 0, 2, 1, HUB_CYAN);

  hubTFT.drawRoundRect(5, 107, 118, 34, 7, 0x7DFF);
  hubTFT.fillRoundRect(6, 108, 116, 32, 6, panelB);
  hubWeatherIcon(17, 116, 1);
  hubTFT.setTextSize(1);
  hubTFT.setTextColor(HUB_MUTED);
  hubTFT.setCursor(34, 112);
  hubTFT.print("OUTSIDE");
  hubTFT.setTextSize(2);
  hubTFT.setTextColor(weatherValid ? HUB_WHITE : HUB_MUTED);
  hubTFT.setCursor(34, 123);
  if (weatherValid) hubTFT.printf("%.1fC", outdoorTempC); else hubTFT.print("--.-C");
  hubTFT.setTextSize(1);
  hubTFT.setTextColor(HUB_CYAN);
  hubTFT.setCursor(85, 127);
  if (weatherValid) hubTFT.printf("W%.0f", outdoorWindSpeedKmh); else hubTFT.print("WAIT");

  hubTFT.drawFastHLine(7, 147, w - 14, line);
  hubTFT.setTextSize(1);
  hubTFT.setTextColor(linkColor);
  hubTFT.setCursor(7, 151);
  hubTFT.print(online ? "WIFI OK" : "WIFI OFF");
  hubTFT.setTextColor(lightOn ? HUB_YELLOW : HUB_MUTED);
  hubTFT.setCursor(79, 151);
  hubTFT.print(lightOn ? "LIGHT ON" : "LIGHT OFF");
}

void drawSmartHub() {
  // Every normal layout is rendered into the shared RGB565 scene before SPI output.
  if (hubLayoutId == 7) hubRenderTarget = &hubDisplay; // Raw SPI benchmark remains direct by design.
  else ensureHubMainCanvas();
  hubForceFullRedraw = true;
  // Rebuild every widget over its actual background before the scene is presented.
  hubInvalidateValueCache();
  hubProgressNeedsInit = true;
  if (!hubDisplayEnabled) {
    static bool disabledLogged = false;
    if (!disabledLogged) { LOG_W("TFT rendering skipped: display is disabled in saved state"); disabledLogged = true; }
    // Clear the physical panel even when its backlight is hard-wired to 3.3 V.
    hubRenderTarget = &hubDisplay;
    hubDisplay.fillScreen(0x0000);
    return;
  }
  static bool firstFrameLogged = false;
  if (!firstFrameLogged) { LOG_B("TFT first frame renderer=%s layout=%u", hubRenderTarget == &hubDisplay ? "direct-fallback" : "atomic-scene", hubLayoutId); firstFrameLogged = true; }
  static uint8_t previousLayout=255, previousOrientation=255;
  const int16_t w=hubTFT.width(), h=hubTFT.height();
  const bool landscape=w>h;
  if(hubForceFullRedraw||previousLayout!=hubLayoutId||previousOrientation!=hubOrientation){hubInvalidateValueCache();hubTFT.fillGradientRect(0,0,w,h,static_cast<uint16_t>(0x10A5),static_cast<uint16_t>(HUB_BG));previousLayout=hubLayoutId;previousOrientation=hubOrientation;hubForceFullRedraw=false;}
  const uint16_t tempColor=(sensorValid&&indoorTempC>=27.0f)?HUB_ORANGE:HUB_GREEN;

  if (hubLayoutId >= 10 && hubLayoutId <= 13) {
    // Four compact visual themes, rendered into the shared off-screen scene.
    const bool amber = hubLayoutId == 11;
    const uint16_t accent = amber ? HUB_YELLOW : (hubLayoutId == 13 ? 0xF81F : HUB_CYAN);
    const char *heading = hubLayoutId == 10 ? "DARK TECH" : amber ? "AMBER" : hubLayoutId == 12 ? "GLASS UI" : "CYBER";
    hubTFT.drawRoundRect(4, 4, w - 8, h - 8, 8, accent);
    hubTFT.setTextSize(1); hubTFT.setTextColor(accent); hubTFT.setCursor(10, 10); hubTFT.print(heading);
    hubTFT.setTextColor(HUB_MUTED); hubTFT.setCursor(w - 44, 10); hubTFT.print("GW / 01");
    hubTFT.drawFastHLine(9, 23, w - 18, HUB_LINE);
    hubTFT.setTextSize(2); hubTFT.setTextColor(HUB_WHITE); hubTFT.setCursor(10, 31); hubTFT.print(timeText);
    hubTFT.setTextSize(1); hubTFT.setTextColor(HUB_MUTED); hubTFT.setCursor(10, 53); hubTFT.print(dateText);
    const uint16_t panel = hubLayoutId == 12 ? 0x10A4 : HUB_PANEL;
    hubCard(8, 68, w - 16, 34, panel);
    hubTFT.setTextColor(HUB_MUTED); hubTFT.setCursor(14, 73); hubTFT.print("INDOOR");
    char v[18]; snprintf(v, sizeof(v), sensorValid ? "%.1f C" : "--.- C", sensorValid ? indoorTempC : 0.0f);
    drawValueBox(14, 84, 55, 15, panel, HUB_WHITE, 1, v);
    snprintf(v, sizeof(v), sensorValid ? "%.0f%% RH" : "--%% RH", sensorValid ? indoorHumidity : 0.0f);
    drawValueBox(w - 66, 84, 52, 15, panel, accent, 1, v);
    hubCard(8, 108, (w - 22) / 2, 36, HUB_PANEL);
    hubCard(14 + (w - 22) / 2, 108, (w - 22) / 2, 36, HUB_PANEL2);
    hubTFT.setTextColor(HUB_MUTED); hubTFT.setCursor(13, 113); hubTFT.print("OUTSIDE");
    hubTFT.setTextColor(HUB_MUTED); hubTFT.setCursor(19 + (w - 22) / 2, 113); hubTFT.print("WIND");
    snprintf(v, sizeof(v), weatherValid ? "%.1fC" : "--.-C", weatherValid ? outdoorTempC : 0.0f);
    drawValueBox(12, 126, (w - 30) / 2, 13, HUB_PANEL, HUB_WHITE, 1, v);
    snprintf(v, sizeof(v), weatherValid ? "%.0fkm/h" : "--km/h", weatherValid ? outdoorWindSpeedKmh : 0.0f);
    drawValueBox(18 + (w - 22) / 2, 126, (w - 30) / 2, 13, HUB_PANEL2, accent, 1, v);
    hubTFT.drawFastHLine(10, h - 18, w - 20, accent);
    hubTFT.setTextColor(accent); hubTFT.setCursor(10, h - 13); hubTFT.print(WiFi.status() == WL_CONNECTED ? "ONLINE" : "OFFLINE");
    pushChangedTftFrame(); return;
  }

  if (hubLayoutId >= 14 && hubLayoutId < HUB_LAYOUT_COUNT) {
    drawExtendedLayout(w, h);
    pushChangedTftFrame();
    return;
  }

  if(hubLayoutId==7){ // TFT performance test; static elements are painted once.
    hubHeader(w,"TFT TEST");
    hubTFT.setTextSize(1);hubTFT.setTextColor(HUB_MUTED);hubTFT.setCursor(8,29);hubTFT.print("TARGET FPS");
    hubTFT.setTextSize(2);hubTFT.setTextColor(HUB_CYAN);hubTFT.setCursor(8,43);hubTFT.print(hubTestFpsTarget);hubTFT.print(" FPS");
    hubTFT.setTextSize(1);hubTFT.setTextColor(HUB_MUTED);hubTFT.setCursor(8,70);hubTFT.print("MEASURED FPS");
    hubTFT.setTextSize(2);hubTFT.setTextColor(HUB_WHITE);hubTFT.setCursor(8,84);hubTFT.print(hubTestMeasuredFps);hubTFT.print(" FPS");
    hubTFT.drawRoundRect(10,116,w-20,18,4,HUB_LINE);
    hubTFT.setTextSize(1);hubTFT.setTextColor(HUB_MUTED);hubTFT.setCursor(8,143);hubTFT.print("SPI / TFT benchmark");
    hubTestLastFrameAt=0;hubTestFpsWindowAt=millis();hubTestFrameCount=0;hubTestFrameNumber=0;
    return;
  }

  if(hubLayoutId==8){ // Orbit: instrument-style climate dashboard.
    hubHeader(w,"ORBIT");
    hubTFT.setTextSize(2); hubTFT.setTextColor(HUB_WHITE); hubTFT.setCursor(8,25); hubTFT.print(timeText);
    hubTFT.drawCircle(w/2,82,37,HUB_CYAN); hubTFT.drawCircle(w/2,82,33,HUB_LINE);
    hubTFT.drawCircle(w/2,82,29,HUB_LINE); hubTFT.drawFastHLine(25,82,w-50,HUB_LINE);
    hubTFT.setTextSize(1); hubTFT.setTextColor(HUB_MUTED); hubTFT.setCursor(51,58); hubTFT.print("ROOM");
    char v[18]; snprintf(v,sizeof(v),sensorValid?"%.1fC":"--.-C",sensorValid?indoorTempC:0.0f);
    drawValueBox(28,70,72,22,HUB_BG,HUB_WHITE,2,v);
    snprintf(v,sizeof(v),sensorValid?"%.0f%% RH":"--%% RH",sensorValid?indoorHumidity:0.0f);
    drawValueBox(35,94,58,12,HUB_BG,HUB_CYAN,1,v);
    hubCard(5,122,57,31,HUB_PANEL); hubCard(66,122,57,31,HUB_PANEL2);
    hubTFT.setTextSize(1); hubTFT.setTextColor(HUB_MUTED); hubTFT.setCursor(10,126); hubTFT.print("OUTSIDE");
    hubTFT.setTextColor(HUB_MUTED); hubTFT.setCursor(71,126); hubTFT.print("WIND");
    snprintf(v,sizeof(v),weatherValid?"%.1fC":"--.-C",weatherValid?outdoorTempC:0.0f);
    drawValueBox(9,137,49,12,HUB_PANEL,HUB_WHITE,1,v);
    snprintf(v,sizeof(v),weatherValid?"%.0f km/h":"-- km/h",weatherValid?outdoorWindSpeedKmh:0.0f);
    drawValueBox(70,137,49,12,HUB_PANEL2,HUB_CYAN,1,v);
    pushChangedTftFrame(); return;
  }

  if(hubLayoutId==9){ // Terminal: high-contrast monochrome telemetry.
    hubHeader(w,"TERMINAL");
    hubTFT.setTextSize(2); hubTFT.setTextColor(HUB_GREEN); hubTFT.setCursor(8,25); hubTFT.print(timeText);
    hubTFT.drawFastHLine(7,44,w-14,HUB_GREEN);
    const char *labels[]={"ROOM TEMP","ROOM RH","OUT TEMP","WIND"};
    const int16_t ys[]={49,73,97,121};
    for(uint8_t i=0;i<4;i++){hubTFT.setTextSize(1);hubTFT.setTextColor(HUB_MUTED);hubTFT.setCursor(9,ys[i]);hubTFT.print("> ");hubTFT.print(labels[i]);}
    char v[18];
    snprintf(v,sizeof(v),sensorValid?"%.1f C":"--.- C",sensorValid?indoorTempC:0.0f); drawValueBox(72,47,48,13,HUB_BG,HUB_GREEN,1,v);
    snprintf(v,sizeof(v),sensorValid?"%.0f %%":"-- %%",sensorValid?indoorHumidity:0.0f); drawValueBox(72,71,48,13,HUB_BG,HUB_GREEN,1,v);
    snprintf(v,sizeof(v),weatherValid?"%.1f C":"--.- C",weatherValid?outdoorTempC:0.0f); drawValueBox(72,95,48,13,HUB_BG,HUB_GREEN,1,v);
    snprintf(v,sizeof(v),weatherValid?"%.0f km/h":"-- km/h",weatherValid?outdoorWindSpeedKmh:0.0f); drawValueBox(72,119,48,13,HUB_BG,HUB_GREEN,1,v);
    hubTFT.drawFastHLine(7,141,w-14,HUB_GREEN);
    hubTFT.setTextSize(1); hubTFT.setTextColor(HUB_GREEN); hubTFT.setCursor(9,147); hubTFT.print("GOODWIN // LIVE");
    pushChangedTftFrame(); return;
  }

  if(hubLayoutId==6){ // Aurora weather detail.
    hubHeader(w,"AURORA WX");
    if (landscape) {
      hubWeatherIcon(28,52,1);
      hubTFT.setTextSize(3); hubTFT.setTextColor(HUB_WHITE); hubTFT.setCursor(56,31);
      if(weatherValid && !isnan(outdoorTempC)){hubTFT.print(outdoorTempC,1);hubTFT.print("C");}else hubTFT.print("--.-C");
      hubTFT.setTextSize(1);hubTFT.setTextColor(HUB_MUTED);hubTFT.setCursor(58,60);
      hubTFT.print("FEELS "); if(weatherValid&&!isnan(outdoorFeelsLikeC)){hubTFT.print(outdoorFeelsLikeC,1);hubTFT.print("C");}else hubTFT.print("--");
      hubCard(5,78,73,43,HUB_PANEL); hubCard(82,78,73,43,HUB_PANEL2);
      hubLabel(12,85,"HUMIDITY"); hubTFT.setTextSize(2);hubTFT.setTextColor(HUB_CYAN);hubTFT.setCursor(12,99);if(weatherValid&&!isnan(outdoorHumidity)){hubTFT.print(outdoorHumidity,0);hubTFT.print("%");}else hubTFT.print("--%");
      hubLabel(89,85,"PRESSURE",HUB_MUTED,HUB_PANEL2); hubTFT.setTextSize(2);hubTFT.setTextColor(HUB_WHITE);hubTFT.setCursor(89,99);if(weatherValid&&!isnan(outdoorPressureHpa)){hubTFT.print(outdoorPressureHpa,0);}else hubTFT.print("----");
      hubTFT.setTextSize(1);hubTFT.setTextColor(HUB_MUTED);hubTFT.setCursor(6,126);hubTFT.print("WIND ");if(weatherValid&&!isnan(outdoorWindSpeedKmh)){hubTFT.print(outdoorWindSpeedKmh,0);hubTFT.print("km/h");}else hubTFT.print("--");
      hubTFT.setCursor(82,126);hubTFT.print("CLOUD ");if(weatherValid&&!isnan(outdoorCloudCover)){hubTFT.print(outdoorCloudCover,0);hubTFT.print("%");}else hubTFT.print("--");
    } else {
      hubWeatherIcon(100,43,1);
      hubTFT.setTextSize(3);hubTFT.setTextColor(HUB_WHITE);hubTFT.setCursor(7,31);
      if(weatherValid&&!isnan(outdoorTempC)){hubTFT.print(outdoorTempC,1);hubTFT.print("C");}else hubTFT.print("--.-C");
      hubTFT.setTextSize(1);hubTFT.setTextColor(HUB_MUTED);hubTFT.setCursor(8,62);hubTFT.print("FEELS LIKE ");if(weatherValid&&!isnan(outdoorFeelsLikeC)){hubTFT.print(outdoorFeelsLikeC,1);hubTFT.print("C");}else hubTFT.print("--");
      hubCard(5,79,57,31,HUB_PANEL);hubCard(66,79,57,31,HUB_PANEL2);
      hubLabel(10,85,"HUM");hubTFT.setTextSize(2);hubTFT.setTextColor(HUB_CYAN);hubTFT.setCursor(10,96);if(weatherValid&&!isnan(outdoorHumidity)){hubTFT.print(outdoorHumidity,0);hubTFT.print("%");}else hubTFT.print("--");
      hubLabel(71,85,"hPa",HUB_MUTED,HUB_PANEL2);hubTFT.setTextSize(2);hubTFT.setTextColor(HUB_WHITE);hubTFT.setCursor(71,96);if(weatherValid&&!isnan(outdoorPressureHpa)){hubTFT.print(outdoorPressureHpa,0);}else hubTFT.print("----");
      hubTFT.setTextSize(1);hubTFT.setTextColor(HUB_MUTED);hubTFT.setCursor(7,119);hubTFT.print("WIND ");if(weatherValid&&!isnan(outdoorWindSpeedKmh)){hubTFT.print(outdoorWindSpeedKmh,0);hubTFT.print("km/h");}else hubTFT.print("--");
      hubTFT.setCursor(7,132);hubTFT.print("CLOUD ");if(weatherValid&&!isnan(outdoorCloudCover)){hubTFT.print(outdoorCloudCover,0);hubTFT.print("%");}else hubTFT.print("--");
      hubTFT.setCursor(7,145);hubTFT.print("RAIN ");if(weatherValid&&outdoorPrecipProbability>=0){hubTFT.print(outdoorPrecipProbability);hubTFT.print("%");}else hubTFT.print("--");
      hubTFT.setCursor(72,145);hubTFT.print("UV ");if(weatherValid&&!isnan(outdoorUvIndex)){hubTFT.print(outdoorUvIndex,1);}else hubTFT.print("--");
    }
    pushChangedTftFrame();
    return;
  }

  if(hubLayoutId==1){ // Analog + digital clock
    hubHeader(w,"CLOCK");
    const int16_t cx=w/2,cy=landscape?62:78,r=landscape?34:42;
    hubClockFace(cx,cy,r);
    hubTFT.setTextSize(2);hubTFT.setTextColor(HUB_WHITE);
    int16_t tw=timeText.length()*12;hubTFT.setCursor((w-tw)/2,landscape?98:130);hubTFT.print(timeText);
    hubTFT.setTextSize(1);hubTFT.setTextColor(HUB_MUTED);hubTFT.setCursor((w-48)/2,landscape?117:148);hubTFT.print(dateText.substring(0,5));
    pushChangedTftFrame();
    return;
  }

  if(hubLayoutId==2){ // Weather hero
    hubHeader(w,"WEATHER");
    if(landscape){
      hubWeatherIcon(38,61,1);hubTFT.setTextColor(HUB_WHITE);hubTFT.setTextSize(2);hubTFT.setCursor(78,43);
      if(weatherValid){hubTFT.print(outdoorTempC,1);hubTFT.print("C");}else hubTFT.print("--.-C");
      hubCard(7,91,146,28,HUB_PANEL);hubDropIcon(20,103,1,HUB_CYAN);hubTFT.setTextSize(1);hubTFT.setTextColor(HUB_WHITE);hubTFT.setCursor(32,101);hubTFT.print("RAIN CHANCE");hubTFT.setCursor(111,101);if(weatherValid){hubTFT.print(outdoorPrecipProbability);hubTFT.print("%");}else hubTFT.print("--");
    }else{
      hubWeatherIcon(64,49,2);hubTFT.setTextSize((weatherValid && outdoorTempC < -9.9f)?2:3);hubTFT.setTextColor(HUB_WHITE);hubTFT.setCursor((weatherValid && outdoorTempC < -9.9f)?10:20,76);if(weatherValid){hubTFT.print(outdoorTempC,1);hubTFT.print("C");}else hubTFT.print("--.-C");
      hubCard(7,119,114,31,HUB_PANEL);hubDropIcon(19,132,1,HUB_CYAN);hubTFT.setTextSize(1);hubTFT.setTextColor(HUB_WHITE);hubTFT.setCursor(31,126);hubTFT.print("RAIN CHANCE");hubTFT.setCursor(31,138);if(weatherValid){hubTFT.print(outdoorPrecipProbability);hubTFT.print("%  ");hubTFT.print(outdoorPrecipMm,1);hubTFT.print("mm");}else hubTFT.print("Waiting for data");
    }
    pushChangedTftFrame();
    return;
  }

  if(hubLayoutId==3){ // Indoor climate, graphic cards
    hubHeader(w,"INDOOR");
    if(landscape){
      hubCard(6,28,72,91,HUB_PANEL);hubCard(82,28,72,91,HUB_PANEL2);
      hubThermoIcon(15,39,tempColor);hubLabel(33,43,"TEMP");hubTFT.setTextSize(2);hubTFT.setTextColor(HUB_WHITE);hubTFT.setCursor(13,76);if(sensorValid){hubTFT.print(indoorTempC,1);hubTFT.print("C");}else hubTFT.print("--.-");
      hubHumidityIcon(91,42,HUB_CYAN);hubTFT.setTextSize(1);hubTFT.setTextColor(HUB_CYAN);hubTFT.setCursor(108,47);hubTFT.print("HUM");hubTFT.setTextSize(2);hubTFT.setTextColor(HUB_WHITE);hubTFT.setCursor(90,78);if(sensorValid){hubTFT.print(indoorHumidity,1);hubTFT.print("%");}else hubTFT.print("--.-%");
    }else{
      hubCard(6,27,116,57,HUB_PANEL);hubCard(6,91,116,59,HUB_PANEL2);
      hubThermoIcon(16,39,tempColor);hubTFT.setTextSize(1);hubTFT.setTextColor(HUB_MUTED);hubTFT.setCursor(39,38);hubTFT.print("TEMPERATURE");hubTFT.setTextSize(2);hubTFT.setTextColor(HUB_WHITE);hubTFT.setCursor(39,57);if(sensorValid){hubTFT.print(indoorTempC,1);hubTFT.print("C");}else hubTFT.print("--.-C");
      hubHumidityIcon(17,103,HUB_CYAN);hubTFT.setTextSize(1);hubTFT.setTextColor(HUB_CYAN);hubTFT.setCursor(39,104);hubTFT.print("HUMIDITY");hubTFT.setTextSize(2);hubTFT.setTextColor(HUB_WHITE);hubTFT.setCursor(39,119);if(sensorValid){hubTFT.print(indoorHumidity,1);hubTFT.print("%");}else hubTFT.print("--.-%");
    }
    pushChangedTftFrame();
    return;
  }

  if(hubLayoutId==4){ // Indoor + outdoor comparison
    hubHeader(w,"CLIMATE");
    if(landscape){
      hubCard(6,27,72,91,HUB_PANEL);hubCard(82,27,72,91,HUB_PANEL2);
      hubThermoIcon(14,38,tempColor);hubLabel(32,43,"HOME");hubTFT.setTextSize(2);hubTFT.setTextColor(HUB_WHITE);hubTFT.setTextSize((sensorValid && (indoorTempC < -9.9f || indoorTempC >= 100.0f))?1:2);hubTFT.setCursor(12,77);if(sensorValid){hubTFT.print(indoorTempC,1);hubTFT.print("C");}else hubTFT.print("--.-");
      hubWeatherIcon(118,44,1);hubLabel(96,74,"OUTSIDE",HUB_MUTED,HUB_PANEL2);hubTFT.setTextSize((weatherValid && outdoorTempC < -9.9f)?1:2);hubTFT.setTextColor(HUB_WHITE);hubTFT.setCursor(87,92);if(weatherValid){hubTFT.print(outdoorTempC,1);hubTFT.print("C");}else hubTFT.print("--.-");
    }else{
      hubCard(6,27,116,55,HUB_PANEL);hubCard(6,88,116,62,HUB_PANEL2);
      hubThermoIcon(15,39,tempColor);hubLabel(38,39,"HOME");hubTFT.setTextSize(2);hubTFT.setTextColor(HUB_WHITE);hubTFT.setCursor(39,57);if(sensorValid){hubTFT.print(indoorTempC,1);hubTFT.print("C");}else hubTFT.print("--.-C");
      hubCloudIcon(27,112,1,HUB_CYAN);hubLabel(49,105,"OUTSIDE",HUB_MUTED,HUB_PANEL2);hubTFT.setTextSize(2);hubTFT.setTextColor(HUB_WHITE);hubTFT.setCursor(49,123);if(weatherValid){hubTFT.print(outdoorTempC,1);hubTFT.print("C");}else hubTFT.print("--.-C");
    }
    pushChangedTftFrame();
    return;
  }

  if(hubLayoutId==5){ // Light graphic status
    hubHeader(w,"LIGHT");
    hubBulbIcon(w/2,landscape?47:58,1,lightOn?HUB_YELLOW:HUB_MUTED);
    hubTFT.setTextSize(2);hubTFT.setTextColor(lightOn?HUB_YELLOW:HUB_WHITE);
    const char *state=lightOn?"ON":"OFF";int16_t sw=(int16_t)strlen(state)*12;hubTFT.setCursor((w-sw)/2,landscape?78:98);hubTFT.print(state);
    hubCard(landscape?18:8,landscape?99:121,landscape?124:112,landscape?23:29,HUB_PANEL);
    hubTFT.setTextSize(1);hubTFT.setTextColor(HUB_MUTED);hubTFT.setCursor(landscape?25:15,landscape?107:128);hubTFT.print("BRIGHTNESS");
    hubTFT.setTextColor(HUB_WHITE);hubTFT.setCursor(landscape?105:90,landscape?107:128);hubTFT.print(brightnessPercent);hubTFT.print("%");
    hubProgress(landscape?25:15,landscape?115:140,landscape?110:90,6,brightnessPercent,HUB_YELLOW);
    pushChangedTftFrame();
    return;
  }

    // NEXUS: a purpose-built compact control surface for the 128x160 TFT.
  drawNexusDisplayScene(w, h, landscape);

}

// Main layout renderer: all drawing primitives target the shared scene sprite.
void pushChangedTftFrame() {
  // One complete scene -> one SPI/DMA presentation, matching the saver pipeline.
  if (hubRenderTarget == hubSaverCanvas && hubSaverCanvas &&
      hubSaverCanvasW == hubDisplay.width() && hubSaverCanvasH == hubDisplay.height()) {
    hubDisplay.waitDMA(); hubSaverCanvas->pushSprite(0, 0); hubDisplay.waitDMA();
  } else hubDisplay.waitDMA();
}

// Legacy frame counter intentionally disabled. The display is event-driven,
// so an FPS value is misleading when no pixels need updating.
static void recordTftFrame() {}

// Legacy partial helpers remain available for diagnostics, but the normal UI path
// bypasses them and always presents a complete off-screen scene.
static void drawDashboardClockPartial() {
  const bool landscape = hubTFT.width() > hubTFT.height();
  drawValueBox(5, 21, 72, 19, HUB_BG, HUB_WHITE, 2, timeText.c_str());
  const String shortDate = dateText.substring(0, 5);
  drawValueBox(landscape ? 91 : 82, landscape ? 27 : 28,
               landscape ? 61 : 40, 12, HUB_BG, HUB_MUTED, 1, shortDate.c_str());
}

static void drawAnalogClockPartial() {
  const bool landscape = hubTFT.width() > hubTFT.height();
  const int16_t cx = hubTFT.width() / 2, cy = landscape ? 62 : 78, r = landscape ? 34 : 42;
  hubTFT.fillRect(cx - r - 3, cy - r - 3, 2 * r + 6, 2 * r + 6, HUB_BG);
  hubClockFace(cx, cy, r);
  const int16_t ty = landscape ? 98 : 130;
  drawValueBox((hubTFT.width() - 64) / 2, ty - 2, 64, 19, HUB_BG, HUB_WHITE, 2, timeText.c_str());
  const String shortDate = dateText.substring(0, 5);
  drawValueBox((hubTFT.width() - 48) / 2, (landscape ? 117 : 148) - 2,
               48, 12, HUB_BG, HUB_MUTED, 1, shortDate.c_str());
}

// Render each changing value completely in RAM, then transfer the finished patch.
// This removes the visible clear-then-print interval during telemetry refreshes. (5.8 KB RAM)
struct HubValueCacheEntry {
  bool valid;
  int16_t x, y, w, h;
  uint16_t bg, fg;
  uint8_t textSize;
  char value[32];
};
static HubValueCacheEntry hubValueCache[16] = {};
static uint8_t hubValueCacheNext = 0;

static void hubInvalidateValueCache() {
  for (uint8_t i = 0; i < 16; ++i) hubValueCache[i].valid = false;
}

static void drawValueBox(int16_t x, int16_t y, int16_t w, int16_t h,
                         uint16_t bg, uint16_t fg, uint8_t textSize,
                         const char *value) {
  if (w <= 0 || h <= 0 || !value) return;
  // The value is fitted to the widget's real pixel dimensions so long negatives
  // and status strings cannot invade neighbouring cards.
  if (w <= HUB_VALUE_CANVAS_W && h <= HUB_VALUE_CANVAS_H) {
    for (uint8_t i = 0; i < 16; ++i) {
      HubValueCacheEntry &entry = hubValueCache[i];
      if (entry.valid && entry.x == x && entry.y == y && entry.w == w && entry.h == h &&
          entry.bg == bg && entry.fg == fg && entry.textSize == textSize &&
          strcmp(entry.value, value) == 0) return;
    }
  }
  char fittedValue[32];
  strlcpy(fittedValue, value, sizeof(fittedValue));
  uint8_t fittedSize = max((uint8_t)1, textSize);
  size_t chars = strlen(fittedValue);
  while (fittedSize > 1 && (chars * 6U * fittedSize > (size_t)max(1, w - 4) ||
                            8U * fittedSize > (size_t)max(1, h - 2))) --fittedSize;
  size_t textWidth = chars * 6U * fittedSize;
  if (textWidth > (size_t)max(1, w - 4)) {
    const size_t maxChars = (size_t)max(1, w - 4) / (6U * fittedSize);
    if (maxChars >= 4) {
      const size_t keep = min((size_t)sizeof(fittedValue) - 1, maxChars - 3);
      fittedValue[keep] = '.'; fittedValue[keep + 1] = '.'; fittedValue[keep + 2] = '.'; fittedValue[keep + 3] = '\0';
    } else fittedValue[maxChars] = '\0';
    chars = strlen(fittedValue);
    textWidth = chars * 6U * fittedSize;
  }
  const int16_t textX = x + (int16_t)max(2, (w - (int16_t)textWidth) / 2);
  const int16_t textY = y + (int16_t)max(1, (h - (int16_t)(8U * fittedSize)) / 2);
  if (hubRenderTarget != &hubDisplay) {
    // Paint directly into the off-screen RGB565 scene; never expose a clear/print gap.
    hubTFT.fillRect(x, y, w, h, bg); hubTFT.setTextWrap(false); hubTFT.setTextSize(fittedSize);
    hubTFT.setTextColor(fg); hubTFT.setCursor(textX, textY); hubTFT.print(fittedValue); return;
  }
  if (w > HUB_VALUE_CANVAS_W || h > HUB_VALUE_CANVAS_H) {
    // Defensive fallback for future widgets larger than the reusable patch.
    hubDisplay.fillRect(x, y, w, h, bg);
    hubDisplay.setTextSize(fittedSize); hubDisplay.setTextColor(fg, bg);
    hubDisplay.setCursor(textX, textY); hubDisplay.print(fittedValue);
    return;
  }
  hubValueCanvas.fillScreen(bg);
  hubValueCanvas.setTextWrap(false);
  hubValueCanvas.setTextSize(fittedSize);
  hubValueCanvas.setTextColor(fg, bg);
  hubValueCanvas.setCursor(2 + max(0, (w - (int16_t)textWidth) / 2),
                           2 + max(0, (h - (int16_t)(8U * fittedSize)) / 2));
  hubValueCanvas.print(fittedValue);
  uint16_t *pixels = static_cast<uint16_t *>(hubValueCanvas.getBuffer());
  if (!pixels) {
    // Keep the display functional if the small canvas allocation ever fails.
    hubDisplay.fillRect(x, y, w, h, bg);
    hubDisplay.setTextSize(textSize);
    hubDisplay.setTextColor(fg, bg);
    hubDisplay.setCursor(x + 2, y + 2);
    hubDisplay.print(value);
    return;
  }
  // Single address window; source rows use the canvas' fixed 114-pixel stride.
  hubDisplay.startWrite();
  hubDisplay.setAddrWindow(x, y, w, h);
  for (int16_t row = 0; row < h; ++row) {
    hubDisplay.writePixels(pixels + (size_t)row * HUB_VALUE_CANVAS_W, w, true);
  }
  hubDisplay.waitDMA();
  hubDisplay.endWrite();
  HubValueCacheEntry &entry = hubValueCache[hubValueCacheNext++ % 16];
  entry.valid = true; entry.x = x; entry.y = y; entry.w = w; entry.h = h;
  entry.bg = bg; entry.fg = fg; entry.textSize = textSize;
  strlcpy(entry.value, value, sizeof(entry.value));
}

static void drawLayoutSensorPartial() {
  const bool landscape = hubTFT.width() > hubTFT.height();
  char value[20];
  if (hubLayoutId == 8) {
    snprintf(value,sizeof(value),sensorValid?"%.1fC":"--.-C",sensorValid?indoorTempC:0.0f); drawValueBox(28,70,72,22,HUB_BG,HUB_WHITE,2,value);
    snprintf(value,sizeof(value),sensorValid?"%.0f%% RH":"--%% RH",sensorValid?indoorHumidity:0.0f); drawValueBox(35,94,58,12,HUB_BG,HUB_CYAN,1,value); return;
  }
  if (hubLayoutId == 9) {
    snprintf(value,sizeof(value),sensorValid?"%.1f C":"--.- C",sensorValid?indoorTempC:0.0f); drawValueBox(72,47,48,13,HUB_BG,HUB_GREEN,1,value);
    snprintf(value,sizeof(value),sensorValid?"%.0f %%":"-- %%",sensorValid?indoorHumidity:0.0f); drawValueBox(72,71,48,13,HUB_BG,HUB_GREEN,1,value); return;
  }
  if (hubLayoutId == 0) {
    snprintf(value, sizeof(value), sensorValid ? "%.1f" : "--.-", sensorValid ? indoorTempC : 0.0f);
    drawValueBox(landscape ? 12 : 8, 73, landscape ? 60 : 52, 18, HUB_PANEL, HUB_WHITE,
      (sensorValid && indoorTempC < -9.9f) ? 1 : 2, value);
  } else if (hubLayoutId == 3) {
    if (landscape) {
      snprintf(value, sizeof(value), sensorValid ? "%.1fC" : "--.-C", sensorValid ? indoorTempC : 0.0f);
      drawValueBox(11, 74, 65, 23, HUB_PANEL, HUB_WHITE, 2, value);
      snprintf(value, sizeof(value), sensorValid ? "%.1f%%" : "--.-%%", sensorValid ? indoorHumidity : 0.0f);
      drawValueBox(89, 76, 63, 25, HUB_PANEL2, HUB_WHITE, 2, value);
    } else {
      snprintf(value, sizeof(value), sensorValid ? "%.1fC" : "--.-C", sensorValid ? indoorTempC : 0.0f);
      drawValueBox(37, 55, 80, 21, HUB_PANEL, HUB_WHITE, 2, value);
      snprintf(value, sizeof(value), sensorValid ? "%.1f%%" : "--.-%%", sensorValid ? indoorHumidity : 0.0f);
      drawValueBox(37, 117, 80, 25, HUB_PANEL2, HUB_WHITE, 2, value);
    }
  } else if (hubLayoutId == 4) {
    snprintf(value, sizeof(value), sensorValid ? "%.1fC" : "--.-C", sensorValid ? indoorTempC : 0.0f);
    drawValueBox(landscape ? 11 : 37, landscape ? 74 : 55, landscape ? 65 : 80, 23, HUB_PANEL, HUB_WHITE, 2, value);
  }
}
static void drawLayoutWeatherPartial() {
  const bool landscape = hubTFT.width() > hubTFT.height();
  char value[28];
  if (hubLayoutId == 8) {
    snprintf(value,sizeof(value),weatherValid?"%.1fC":"--.-C",weatherValid?outdoorTempC:0.0f); drawValueBox(9,137,49,12,HUB_PANEL,HUB_WHITE,1,value);
    snprintf(value,sizeof(value),weatherValid?"%.0f km/h":"-- km/h",weatherValid?outdoorWindSpeedKmh:0.0f); drawValueBox(70,137,49,12,HUB_PANEL2,HUB_CYAN,1,value); return;
  }
  if (hubLayoutId == 9) {
    snprintf(value,sizeof(value),weatherValid?"%.1f C":"--.- C",weatherValid?outdoorTempC:0.0f); drawValueBox(72,95,48,13,HUB_BG,HUB_GREEN,1,value);
    snprintf(value,sizeof(value),weatherValid?"%.0f km/h":"-- km/h",weatherValid?outdoorWindSpeedKmh:0.0f); drawValueBox(72,119,48,13,HUB_BG,HUB_GREEN,1,value); return;
  }
  if (hubLayoutId == 0) {
    snprintf(value, sizeof(value), weatherValid ? "%.1f" : "--.-", weatherValid ? outdoorTempC : 0.0f);
    drawValueBox(landscape ? 88 : 69, 73, landscape ? 61 : 52, 18, HUB_PANEL2, HUB_WHITE,
      (weatherValid && outdoorTempC < -9.9f) ? 1 : 2, value);
    if (landscape) {
      snprintf(value, sizeof(value), weatherValid ? "%d%% %.1fmm" : "--", weatherValid ? outdoorPrecipProbability : 0, weatherValid ? outdoorPrecipMm : 0.0f);
      drawValueBox(67, 104, 80, 14, HUB_PANEL, HUB_WHITE, 1, value);
    } else {
      snprintf(value, sizeof(value), weatherValid ? "%d%%" : "--", weatherValid ? outdoorPrecipProbability : 0);
      drawValueBox(57, 105, 60, 14, HUB_PANEL, HUB_WHITE, 1, value);
    }
  } else if (hubLayoutId == 6) {
    if (landscape) {
      hubTFT.fillRect(5,25,45,48,HUB_BG); hubWeatherIcon(28,52,1);
      snprintf(value,sizeof(value),weatherValid&&!isnan(outdoorTempC)?"%.1fC":"--.-C",weatherValid?outdoorTempC:0.0f);
      drawValueBox(54,29,100,26,HUB_BG,HUB_WHITE,3,value);
      snprintf(value,sizeof(value),weatherValid&&!isnan(outdoorFeelsLikeC)?"FEELS %.1fC":"FEELS --",weatherValid?outdoorFeelsLikeC:0.0f);
      drawValueBox(56,58,96,12,HUB_BG,HUB_MUTED,1,value);
      snprintf(value,sizeof(value),weatherValid&&!isnan(outdoorHumidity)?"%.0f%%":"--%%",weatherValid?outdoorHumidity:0.0f);
      drawValueBox(10,98,58,17,HUB_PANEL,HUB_CYAN,2,value);
      snprintf(value,sizeof(value),weatherValid&&!isnan(outdoorPressureHpa)?"%.0f":"----",weatherValid?outdoorPressureHpa:0.0f);
      drawValueBox(87,98,61,17,HUB_PANEL2,HUB_WHITE,2,value);
      snprintf(value,sizeof(value),weatherValid&&!isnan(outdoorWindSpeedKmh)?"WIND %.0fkm/h":"WIND --",weatherValid?outdoorWindSpeedKmh:0.0f);
      drawValueBox(5,124,72,10,HUB_BG,HUB_MUTED,1,value);
      snprintf(value,sizeof(value),weatherValid&&!isnan(outdoorCloudCover)?"CLOUD %.0f%%":"CLOUD --",weatherValid?outdoorCloudCover:0.0f);
      drawValueBox(81,124,74,10,HUB_BG,HUB_MUTED,1,value);
    } else {
      hubTFT.fillRect(88,22,38,45,HUB_BG); hubWeatherIcon(100,43,1);
      snprintf(value,sizeof(value),weatherValid&&!isnan(outdoorTempC)?"%.1fC":"--.-C",weatherValid?outdoorTempC:0.0f);
      drawValueBox(5,28,90,26,HUB_BG,HUB_WHITE,3,value);
      snprintf(value,sizeof(value),weatherValid&&!isnan(outdoorFeelsLikeC)?"FEELS %.1fC":"FEELS --",weatherValid?outdoorFeelsLikeC:0.0f);
      drawValueBox(7,60,112,12,HUB_BG,HUB_MUTED,1,value);
      snprintf(value,sizeof(value),weatherValid&&!isnan(outdoorHumidity)?"%.0f%%":"--%%",weatherValid?outdoorHumidity:0.0f);
      drawValueBox(9,94,48,14,HUB_PANEL,HUB_CYAN,2,value);
      snprintf(value,sizeof(value),weatherValid&&!isnan(outdoorPressureHpa)?"%.0f":"----",weatherValid?outdoorPressureHpa:0.0f);
      drawValueBox(70,94,48,14,HUB_PANEL2,HUB_WHITE,2,value);
      snprintf(value,sizeof(value),weatherValid&&!isnan(outdoorWindSpeedKmh)?"WIND %.0fkm/h":"WIND --",weatherValid?outdoorWindSpeedKmh:0.0f);
      drawValueBox(7,119,112,10,HUB_BG,HUB_MUTED,1,value);
      snprintf(value,sizeof(value),weatherValid&&!isnan(outdoorCloudCover)?"CLOUD %.0f%%":"CLOUD --",weatherValid?outdoorCloudCover:0.0f);
      drawValueBox(7,132,112,10,HUB_BG,HUB_MUTED,1,value);
      snprintf(value,sizeof(value),weatherValid&&outdoorPrecipProbability>=0?"RAIN %d%%":"RAIN --",weatherValid?outdoorPrecipProbability:0);
      drawValueBox(7,145,60,10,HUB_BG,HUB_MUTED,1,value);
      snprintf(value,sizeof(value),weatherValid&&!isnan(outdoorUvIndex)?"UV %.1f":"UV --",weatherValid?outdoorUvIndex:0.0f);
      drawValueBox(72,145,48,10,HUB_BG,HUB_MUTED,1,value);
    }
  } else if (hubLayoutId == 2) {
    if (landscape) {
      snprintf(value, sizeof(value), weatherValid ? "%.1fC" : "--.-C", weatherValid ? outdoorTempC : 0.0f);
      drawValueBox(77, 41, 72, 26, HUB_BG, HUB_WHITE, 2, value);
      snprintf(value, sizeof(value), weatherValid ? "%d%%" : "--", weatherValid ? outdoorPrecipProbability : 0);
      drawValueBox(108, 99, 35, 14, HUB_PANEL, HUB_WHITE, 1, value);
    } else {
      snprintf(value, sizeof(value), weatherValid ? "%.1fC" : "--.-C", weatherValid ? outdoorTempC : 0.0f);
      drawValueBox(7, 72, 114, 26, HUB_BG, HUB_WHITE, (weatherValid && outdoorTempC < -9.9f) ? 2 : 3, value);
      snprintf(value, sizeof(value), weatherValid ? "%d%%  %.1fmm" : "--", weatherValid ? outdoorPrecipProbability : 0, weatherValid ? outdoorPrecipMm : 0.0f);
      drawValueBox(29, 136, 88, 12, HUB_PANEL, HUB_WHITE, 1, value);
    }
  } else if (hubLayoutId == 4) {
    snprintf(value, sizeof(value), weatherValid ? "%.1fC" : "--.-C", weatherValid ? outdoorTempC : 0.0f);
    drawValueBox(landscape ? 87 : 47, landscape ? 90 : 121, landscape ? 65 : 70, 23, HUB_PANEL2, HUB_WHITE, 2, value);
  }
}
static void drawLayoutLightPartial() {
  const bool landscape = hubTFT.width() > hubTFT.height();
  if (hubLayoutId == 0) {
    if (!landscape) {
      drawValueBox(25, 135, 58, 13, HUB_PANEL2, HUB_WHITE, 1, lightOn ? "LIGHT ON" : "LIGHT OFF");
      char value[8]; snprintf(value, sizeof(value), "%u%%", brightnessPercent);
      drawValueBox(86, 135, 34, 13, HUB_PANEL2, HUB_WHITE, 1, value);
    }
  } else if (hubLayoutId == 5) {
    char value[8]; snprintf(value, sizeof(value), "%u%%", brightnessPercent);
    if (landscape) {
      drawValueBox(105, 104, 34, 13, HUB_PANEL, HUB_WHITE, 1, value);
      hubProgress(25, 115, 110, 6, brightnessPercent, HUB_YELLOW);
    } else {
      drawValueBox(87, 126, 28, 13, HUB_PANEL, HUB_WHITE, 1, value);
      hubProgress(15, 140, 90, 6, brightnessPercent, HUB_YELLOW);
    }
  }
}

static void drawModernLayoutPartials() {
  const int16_t w = hubTFT.width(), h = hubTFT.height();
  const bool amber = hubLayoutId == 11;
  const uint16_t accent = amber ? HUB_YELLOW : (hubLayoutId == 13 ? 0xF81F : HUB_CYAN);
  const uint16_t panel = hubLayoutId == 12 ? 0x10A4 : HUB_PANEL;
  char value[24];

  // All live fields use the same checked patch renderer: unchanged text is
  // skipped; changed text is composed over the correct panel/background.
  drawValueBox(8, 29, 82, 18, HUB_BG, HUB_WHITE, 2, timeText.c_str());
  drawValueBox(8, 51, 112, 10, HUB_BG, HUB_MUTED, 1, dateText.c_str());

  snprintf(value, sizeof(value), sensorValid ? "%.1f C" : "--.- C", sensorValid ? indoorTempC : 0.0f);
  drawValueBox(14, 84, 55, 15, panel, HUB_WHITE, 1, value);
  snprintf(value, sizeof(value), sensorValid ? "%.0f%% RH" : "--%% RH", sensorValid ? indoorHumidity : 0.0f);
  drawValueBox(w - 66, 84, 52, 15, panel, accent, 1, value);

  snprintf(value, sizeof(value), weatherValid ? "%.1fC" : "--.-C", weatherValid ? outdoorTempC : 0.0f);
  drawValueBox(12, 126, (w - 30) / 2, 13, HUB_PANEL, HUB_WHITE, 1, value);
  snprintf(value, sizeof(value), weatherValid ? "%.0fkm/h" : "--km/h", weatherValid ? outdoorWindSpeedKmh : 0.0f);
  drawValueBox(18 + (w - 22) / 2, 126, (w - 30) / 2, 13, HUB_PANEL2, accent, 1, value);

  drawValueBox(10, h - 13, 62, 10, HUB_BG, accent, 1,
               WiFi.status() == WL_CONNECTED ? "ONLINE" : "OFFLINE");
}

// ============================================================
// Unified LovyanGFX screensaver engine. All effects use one reusable RGB565
// scene buffer, one premium gradient background and one synchronized DMA transfer.
// ============================================================
void hubMarkActivity() {
  hubLastActivityAt = millis();
  if (hubSaverActive) {
    hubSaverActive = false;
    hubForceFullRedraw = true;
    hubDisplayDirty = true;
    hubClockDirty = hubSensorDirty = hubWeatherDirty = hubLightDirty = false;
  }
}

static void hubInvalidateValueCache();

static void initHubScreenSaver() {
  const int16_t w = hubDisplay.width();
  const int16_t h = hubDisplay.height();
  // Matrix, Star Warp, the four Windows 95 classics and Neon Rift are immersive
  // full-screen scenes. Other savers keep the branded chrome and compact canvas.
  hubSaverCanvasFullScreen = (hubSaverId == 13 || hubSaverId == 21 || (hubSaverId >= 22 && hubSaverId <= 26) || (hubSaverId >= 32 && hubSaverId <= 35));
  // Keep one persistent full-screen RGB332 allocation for dashboard and savers.
  // Stable geometry prevents heap churn and direct-render fallback on transitions.
  const int16_t bandHeight = h;

  // One shared RGB332 scene buffer is used by every animated saver. The
  // visible animation area is composed completely off-screen and transferred
  // in one DMA operation, so no saver exposes an erase-then-redraw sequence.
  if (!hubSaverCanvas || hubSaverCanvasW != w || hubSaverCanvasH != h || !hubSaverCanvas->getBuffer()) {
    hubDisplay.waitDMA();
    delete hubSaverCanvas;
    hubSaverCanvas = nullptr;
    hubSaverCanvasW = 0;
    hubSaverCanvasH = 0;
    if (w > 0 && bandHeight > 0) {
      hubSaverCanvas = new lgfx::LGFX_Sprite(&hubDisplay);
      if (hubSaverCanvas) {
        hubSaverCanvas->setColorDepth(8); // RGB332
        void *spriteBuffer = hubSaverCanvas->createSprite(w, bandHeight);
        // Do not resize or replace the shared canvas for a compact saver mode.
        // One full-screen allocation is reused across all UI/saver transitions.
        if (!spriteBuffer) LOG_ERR("Persistent full-screen RGB332 saver canvas allocation failed");
        if (spriteBuffer) {
          hubSaverCanvasW = w;
          hubSaverCanvasH = bandHeight;
          LOG_B("LovyanGFX RGB332 saver sprite ready: %dx%d, %u bytes; free=%u largest=%u",
                w, bandHeight, (unsigned)(w * bandHeight), ESP.getFreeHeap(), ESP.getMaxAllocHeap());
        } else {
          delete hubSaverCanvas;
          hubSaverCanvas = nullptr;
          LOG_ERR("LovyanGFX saver sprite allocation failed; free=%u largest=%u",
                  ESP.getFreeHeap(), ESP.getMaxAllocHeap());
        }
      } else {
        delete hubSaverCanvas;
        hubSaverCanvas = nullptr;
        LOG_ERR("Unified saver canvas allocation failed; heap=%u", ESP.getFreeHeap());
      }
    }
  }

  // Saver chrome is direct; animation remains in its separate scene buffer.
  hubRenderTarget = &hubDisplay;
  hubInvalidateValueCache();
  hubDisplay.fillScreen(HUB_BG);

  if (!hubSaverCanvasFullScreen) {
    static const char *SAVER_TITLES[36] = {
      "", "CLOCK", "ORBIT DOT", "STARS", "RAIN", "SNOW", "CLOUDS", "INDOOR CLIMATE",
      "WAVE", "PULSE", "AURORA", "DNA / DOUBLE HELIX", "NEBULA DRIFT", "MATRIX RAIN",
      "COMET TRAILS", "FIREFLIES", "RADAR SWEEP", "PLANETARY ORBIT", "EQUALIZER",
      "PRISM TUNNEL", "FRACTAL BLOOM", "STAR WARP", "MYSTIFY / WINDOWS 95", "STARFIELD SIMULATION",
      "3D PIPES CLASSIC", "3D MAZE CLASSIC", "UE5 / NEON RIFT", "PLASMA FIELD", "LAVA LAMP",
      "VORTEX TUNNEL", "RAIN ON GLASS", "PIXEL FIRE", "AURORA FLUX", "ORBITAL CORE", "SIGNAL RADAR", "DEEP FIELD"
    };
    hubDisplay.setTextSize(1);
    hubDisplay.setTextColor(HUB_CYAN, HUB_BG);
    hubDisplay.setCursor(7, 7);
    hubDisplay.print(SAVER_TITLES[hubSaverId < HUB_SAVER_COUNT ? hubSaverId : 0]);
    hubDisplay.drawFastHLine(7, 19, w - 14, HUB_LINE);
    hubDisplay.drawFastHLine(7, h - 18, w - 14, HUB_LINE);
    hubDisplay.setTextColor(HUB_MUTED, HUB_BG);
    hubDisplay.setCursor(7, h - 11);
    hubDisplay.print("GOODWIN  /  ESP32");
  }

  saverDotX = w / 3;
  saverDotY = max(12, bandHeight / 3);
  saverDotVX = 2;
  saverDotVY = 1;
  saverDotRadius = 5;
  saverPulseRadius = 12;
  saverPulseDirection = 1;
  saverCloudX[0] = -36;
  saverCloudX[1] = w / 2;
  hubSaverLastValueAt = 0;
  saverLastTemperature = NAN;
  saverLastHumidity = NAN;

  for (uint8_t i = 0; i < 18; ++i) {
    saverStarX[i] = (uint8_t)random(3, max(4, (int)w - 3));
    saverStarY[i] = (uint8_t)random(3, max(4, (int)bandHeight - 3));
    saverStarPhase[i] = random(0, 2);
  }
  for (uint8_t i = 0; i < 10; ++i) {
    saverRainX[i] = (uint8_t)random(3, max(4, (int)w - 3));
    saverRainY[i] = (uint8_t)random(2, max(3, (int)bandHeight - 2));
    saverSnowX[i] = (uint8_t)random(3, max(4, (int)w - 3));
    saverSnowY[i] = (uint8_t)random(2, max(3, (int)bandHeight - 2));
  }
  for (uint8_t i = 0; i < 21; ++i) {
    saverMatrixY[i] = random(0, max(1, (int)bandHeight));
    saverMatrixSpeed[i] = random(2, 5);
    saverMatrixTail[i] = random(5, 12);
    saverMatrixSeed[i] = random(0, 64);
  }
  for (uint8_t i = 0; i < 48; ++i) {
    saverWarpX[i] = random(-70, 71); saverWarpY[i] = random(-90, 91);
    saverWarpZ[i] = random(18, 100); saverWarpSpeed[i] = random(2, 6);
  }
  for (uint8_t layer = 0; layer < 2; ++layer) {
    saverMystifyHead[layer] = saverMystifyCount[layer] = 0;
    for (uint8_t p = 0; p < 4; ++p) {
      saverMystifyX[layer][p] = random(8, max(9, (int)w - 8));
      saverMystifyY[layer][p] = random(8, max(9, (int)bandHeight - 8));
      saverMystifyVX[layer][p] = random(0, 2) ? random(1, 4) : -random(1, 4);
      saverMystifyVY[layer][p] = random(0, 2) ? random(1, 4) : -random(1, 4);
    }
  }
  for (uint8_t p = 0; p < 4; ++p) {
    saverPipeHead[p] = 0; saverPipeCount[p] = 1; saverPipeTick[p] = 0;
    for (uint8_t axis = 0; axis < 3; ++axis) saverPipeDir[p][axis] = 0;
    const uint8_t axis = random(0, 3); saverPipeDir[p][axis] = random(0, 2) ? 1 : -1;
    for (uint8_t axis2 = 0; axis2 < 3; ++axis2) saverPipePath[p][0][axis2] = random(1, 6);
  }
  for (uint8_t y = 0; y < 8; ++y) for (uint8_t x = 0; x < 8; ++x) {
    saverMazeWalls[y][x] = 0x0F; saverMazeVisited[y][x] = 0;
  }
  uint8_t stackTop = 0; saverMazeStackX[0] = 0; saverMazeStackY[0] = 0; saverMazeVisited[0][0] = 1;
  static const int8_t mdx[4] = {0,1,0,-1}, mdy[4] = {-1,0,1,0};
  static const uint8_t wallBit[4] = {1,2,4,8}, oppositeBit[4] = {4,8,1,2};
  while (true) {
    const uint8_t mx = saverMazeStackX[stackTop], my = saverMazeStackY[stackTop];
    uint8_t order[4] = {0,1,2,3};
    for (uint8_t i = 3; i > 0; --i) { const uint8_t j = random(0, i + 1); const uint8_t t = order[i]; order[i] = order[j]; order[j] = t; }
    bool advanced = false;
    for (uint8_t k = 0; k < 4; ++k) {
      const uint8_t d = order[k]; const int8_t nx = (int8_t)mx + mdx[d], ny = (int8_t)my + mdy[d];
      if (nx < 0 || nx >= 8 || ny < 0 || ny >= 8 || saverMazeVisited[(uint8_t)ny][(uint8_t)nx]) continue;
      saverMazeWalls[my][mx] &= (uint8_t)~wallBit[d];
      saverMazeWalls[(uint8_t)ny][(uint8_t)nx] &= (uint8_t)~oppositeBit[d];
      saverMazeVisited[(uint8_t)ny][(uint8_t)nx] = 1;
      ++stackTop; saverMazeStackX[stackTop] = (uint8_t)nx; saverMazeStackY[stackTop] = (uint8_t)ny;
      advanced = true; break;
    }
    if (!advanced) { if (stackTop == 0) break; --stackTop; }
  }
  saverMazePlayerX = 0; saverMazePlayerY = 0; saverMazeDir = 1; saverMazeMoveTick = 0;
  for (uint8_t i = 0; i < 20; ++i) {
    saverGlassX[i] = random(5, max(6, (int)w - 5)); saverGlassY[i] = random(-bandHeight, bandHeight);
    saverGlassSpeed[i] = random(1, 4); saverGlassRadius[i] = random(2, 5);
  }
  memset(saverFireHeat, 0, sizeof(saverFireHeat));
}

static void drawSaverCanvasBackdrop(lgfx::LGFX_Sprite &cv, int16_t w, int16_t h) {
  // Distinct scene palettes: cinematic Matrix/Windows starfield are near-black;
  // the premium GoodWin family keeps its restrained midnight-blue atmosphere.
  if (hubSaverId == 13 || hubSaverId == 21 || (hubSaverId >= 22 && hubSaverId <= 25) || (hubSaverId >= 32 && hubSaverId <= 35)) {
    cv.fillScreen(0x0000);
    if (hubSaverId == 13) {
      for (int16_t x = 5; x < w; x += 12) cv.drawFastVLine(x, 0, h, 0x0100);
    }
    return;
  }
  // RGB332 quantizes dark gradients heavily; increase luminance separation.
  cv.fillGradientRect(0, 0, w, h, 0x294F, 0x0841);
  cv.drawFastHLine(8, 3, w - 16, 0x3A8F);
  cv.drawFastHLine(8, h - 4, w - 16, 0x294F);
  cv.drawPixel(8, 8, 0x5B4F);
  cv.drawPixel(w - 9, 8, 0x5B4F);
}

static void drawHubScreenSaverFrame() {
  static uint32_t diagWindowAt = 0;
  static uint32_t diagFrames = 0;
  static uint32_t diagTotalUs = 0;
  static uint32_t diagMaxUs = 0;
  static bool allocationWarningShown = false;
  const uint32_t frameStartedUs = micros();

  if (!hubSaverCanvas || !hubSaverCanvas->getBuffer()) {
    if (!allocationWarningShown) {
      allocationWarningShown = true;
      LOG_ERR("Screen saver paused: shared RGB565 canvas is unavailable");
    }
    return;
  }

  lgfx::LGFX_Sprite &cv = *hubSaverCanvas;
  const int16_t w = hubSaverCanvasW;
  const int16_t h = hubSaverCanvasH;
  const uint32_t now = millis();
  const float phase = now * 0.0011f;
  bool presentFrame = true;

  // Reset any clip left by the previous saver/frame before clearing the backdrop.
  cv.clearClipRect();
  drawSaverCanvasBackdrop(cv, w, h);

  // Branded savers reserve fixed top/bottom chrome bands. Clip every animated
  // primitive to the central viewport so particles cannot paint over the chrome.
  const int16_t saverTop = hubSaverCanvasFullScreen ? 0 : 23;
  const int16_t saverBottom = hubSaverCanvasFullScreen ? h : h - 21;
  if (!hubSaverCanvasFullScreen) cv.setClipRect(0, saverTop, w, saverBottom - saverTop);

  switch (hubSaverId) {
    case 1: { // Minimal digital clock, refreshed only when the second changes.
      if ((uint32_t)(now - hubSaverLastValueAt) < 1000UL) {
        presentFrame = false;
        break;
      }
      hubSaverLastValueAt = now;
      cv.setTextSize(2);
      cv.setTextColor(HUB_WHITE);
      cv.setCursor((w - 60) / 2, h / 2 - 13);
      cv.print(timeText);
      cv.setTextSize(1);
      cv.setTextColor(HUB_MUTED);
      cv.setCursor((w - 48) / 2, h / 2 + 12);
      cv.print(dateText.substring(0, 5));
      break;
    }

    case 2: { // Orbit dot, with its frame composed atomically.
      cv.drawRoundRect(5, 5, w - 10, h - 10, 8, HUB_LINE);
      cv.drawCircle(w / 2, h / 2, 18, 0x2149);
      cv.fillCircle(saverDotX, saverDotY, saverDotRadius, HUB_CYAN);
      saverDotX += saverDotVX;
      saverDotY += saverDotVY;
      if (saverDotX < saverDotRadius + 7 || saverDotX > w - saverDotRadius - 7) saverDotVX = -saverDotVX;
      const int16_t dotMinY = (int16_t)(saverTop + saverDotRadius + 7);
      const int16_t dotMaxY = (int16_t)(saverBottom - saverDotRadius - 7);
      if (saverDotY < dotMinY || saverDotY > dotMaxY) saverDotVY = -saverDotVY;
      saverDotX = constrain(saverDotX, (int16_t)(saverDotRadius + 7), (int16_t)(w - saverDotRadius - 7));
      saverDotY = constrain(saverDotY, dotMinY, dotMaxY);
      break;
    }

    case 3: { // Stars: stable backdrop, independently twinkling stars.
      const uint8_t changed = random(0, 18);
      saverStarPhase[changed] ^= 1;
      for (uint8_t i = 0; i < 18; ++i) {
        const uint16_t c = saverStarPhase[i] ? HUB_WHITE : (i % 3 ? HUB_MUTED : HUB_CYAN);
        cv.drawPixel(saverStarX[i], saverStarY[i], c);
        if (saverStarPhase[i] && (i % 4 == 0)) cv.drawPixel(saverStarX[i] + 1, saverStarY[i], HUB_CYAN);
      }
      break;
    }

    case 4: { // Rain: drops are redrawn into the scene buffer, never erased on TFT.
      for (uint8_t i = 0; i < 10; ++i) {
        cv.drawFastVLine(saverRainX[i], saverRainY[i], 5, (i % 3) ? HUB_CYAN : HUB_WHITE);
        saverRainY[i] = (uint8_t)(saverRainY[i] + 5);
        if (saverRainY[i] > h - 6) {
          saverRainY[i] = random(2, 18);
          saverRainX[i] = random(3, max(4, (int)w - 3));
        }
      }
      break;
    }

    case 5: { // Snow: subtle flakes with varied speed and brightness.
      for (uint8_t i = 0; i < 10; ++i) {
        cv.drawPixel(saverSnowX[i], saverSnowY[i], (i % 3) ? HUB_WHITE : HUB_CYAN);
        if ((i & 1) == 0) cv.drawPixel(saverSnowX[i] + 1, saverSnowY[i], HUB_MUTED);
        saverSnowY[i] = (uint8_t)(saverSnowY[i] + 1 + (i % 2));
        if (saverSnowY[i] > h - 3) {
          saverSnowY[i] = 2;
          saverSnowX[i] = random(3, max(4, (int)w - 3));
        }
      }
      break;
    }

    case 6: { // Clouds: two soft silhouettes drifting across the common backdrop.
      for (uint8_t i = 0; i < 2; ++i) {
        const int16_t y = h / 2 - 12 + i * 28;
        const int16_t x = saverCloudX[i];
        const uint16_t c = i ? 0x5DDF : 0xCE7F;
        cv.fillCircle(x + 10, y, 7, c);
        cv.fillCircle(x + 20, y - 5, 10, c);
        cv.fillCircle(x + 31, y, 7, c);
        cv.fillRoundRect(x + 7, y, 28, 8, 4, c);
        saverCloudX[i] += (i == 0 ? 1 : 2);
        if (saverCloudX[i] > w + 5) saverCloudX[i] = -42;
      }
      break;
    }

    case 7: { // Climate card: values update once per second, no flashing text box.
      if ((uint32_t)(now - hubSaverLastValueAt) < 1000UL &&
          !changedAtTenth(indoorTempC, saverLastTemperature) &&
          !changedAtTenth(indoorHumidity, saverLastHumidity)) {
        presentFrame = false;
        break;
      }
      hubSaverLastValueAt = now;
      saverLastTemperature = indoorTempC;
      saverLastHumidity = indoorHumidity;
      cv.drawRoundRect(8, h / 2 - 39, w - 16, 78, 8, HUB_LINE);
      cv.setTextSize(1);
      cv.setTextColor(HUB_MUTED);
      cv.setCursor(16, h / 2 - 29);
      cv.print("INDOOR TEMPERATURE");
      char value[20];
      snprintf(value, sizeof(value), sensorValid ? "%.1f C" : "--.- C", sensorValid ? indoorTempC : 0.0f);
      cv.setTextSize(2);
      cv.setTextColor(HUB_WHITE);
      cv.setCursor(16, h / 2 - 15);
      cv.print(value);
      cv.setTextSize(1);
      cv.setTextColor(HUB_MUTED);
      cv.setCursor(16, h / 2 + 8);
      cv.print("RELATIVE HUMIDITY");
      snprintf(value, sizeof(value), sensorValid ? "%.0f%%" : "--%%", sensorValid ? indoorHumidity : 0.0f);
      cv.setTextSize(2);
      cv.setTextColor(HUB_CYAN);
      cv.setCursor(16, h / 2 + 19);
      cv.print(value);
      break;
    }

    case 8: { // Wave: three layered ribbons, one complete scene transfer.
      for (int16_t x = 0; x < w - 1; ++x) {
        const int16_t y1 = h / 2 + (int16_t)(sinf(x * 0.075f + phase) * 17.0f);
        const int16_t y2 = h / 2 + (int16_t)(sinf((x + 1) * 0.075f + phase) * 17.0f);
        const int16_t g1 = h / 2 + 8 + (int16_t)(sinf(x * 0.055f - phase * 0.8f) * 12.0f);
        const int16_t g2 = h / 2 + 8 + (int16_t)(sinf((x + 1) * 0.055f - phase * 0.8f) * 12.0f);
        const int16_t b1 = h / 2 - 8 + (int16_t)(sinf(x * 0.095f + phase * 0.7f) * 9.0f);
        const int16_t b2 = h / 2 - 8 + (int16_t)(sinf((x + 1) * 0.095f + phase * 0.7f) * 9.0f);
        cv.drawLine(x, y1, x + 1, y2, HUB_CYAN);
        cv.drawLine(x, g1, x + 1, g2, HUB_GREEN);
        cv.drawLine(x, b1, x + 1, b2, HUB_YELLOW);
      }
      break;
    }

    case 9: { // Pulse: nested rings and a breathing luminous core.
      const int16_t cx = w / 2, cy = h / 2;
      cv.drawCircle(cx, cy, 43, 0x2149);
      cv.drawCircle(cx, cy, 35, HUB_LINE);
      cv.drawCircle(cx, cy, 27, 0x31AE);
      cv.fillCircle(cx, cy, saverPulseRadius, HUB_CYAN);
      cv.fillCircle(cx, cy, max(3, (int)saverPulseRadius / 2), HUB_WHITE);
      saverPulseRadius = (uint8_t)(saverPulseRadius + saverPulseDirection * 2);
      if (saverPulseRadius >= 32) { saverPulseRadius = 32; saverPulseDirection = -1; }
      if (saverPulseRadius <= 10) { saverPulseRadius = 10; saverPulseDirection = 1; }
      break;
    }

    case 10: { // Aurora: layered flowing curtains on the exact same base as DNA.
      for (int16_t x = 0; x < w - 1; ++x) {
        const int16_t y1 = h / 2 - 8 + (int16_t)(sinf(x * 0.052f + phase * 1.2f) * 21.0f);
        const int16_t y2 = h / 2 - 8 + (int16_t)(sinf((x + 1) * 0.052f + phase * 1.2f) * 21.0f);
        const int16_t g1 = h / 2 + 5 + (int16_t)(sinf(x * 0.041f - phase * 0.75f) * 16.0f);
        const int16_t g2 = h / 2 + 5 + (int16_t)(sinf((x + 1) * 0.041f - phase * 0.75f) * 16.0f);
        const int16_t b1 = h / 2 - 17 + (int16_t)(sinf(x * 0.071f + phase * 0.62f) * 12.0f);
        const int16_t b2 = h / 2 - 17 + (int16_t)(sinf((x + 1) * 0.071f + phase * 0.62f) * 12.0f);
        cv.drawLine(x, y1, x + 1, y2, HUB_CYAN);
        cv.drawLine(x, g1, x + 1, g2, HUB_GREEN);
        cv.drawLine(x, b1, x + 1, b2, HUB_YELLOW);
      }
      for (uint8_t i = 0; i < 8; ++i) {
        const int16_t sx = (int16_t)((i * 19U + now / 17U) % (uint32_t)w);
        const int16_t sy = 8 + (int16_t)((i * 13U + now / 31U) % (uint32_t)max(1, h - 16));
        cv.drawPixel(sx, sy, (i & 1) ? HUB_WHITE : HUB_CYAN);
      }
      break;
    }

    case 11: { // DNA: refined double helix on the shared premium background.
      int16_t prevAx = 0, prevAy = 0, prevBx = 0, prevBy = 0;
      for (int16_t y = 7; y < h - 7; y += 2) {
        const float t = (float)y * 0.105f + phase;
        const float wave = sinf(t);
        const float depth = cosf(t);
        const int16_t spread = 19 + (int16_t)(depth * 4.0f);
        const int16_t ax = w / 2 + (int16_t)(wave * spread);
        const int16_t bx = w / 2 - (int16_t)(wave * spread);
        const uint16_t ca = depth > 0.0f ? HUB_CYAN : 0x05BF;
        const uint16_t cb = depth > 0.0f ? 0xF81F : HUB_CYAN;
        if (y > 7) {
          cv.drawWideLine(prevAx, prevAy, ax, y, 1.25f, ca);
          cv.drawWideLine(prevBx, prevBy, bx, y, 1.25f, cb);
        }
        if ((y % 12) < 2) {
          cv.drawLine(ax, y, bx, y, 0x7BEF);
          const uint8_t r = depth > 0.55f ? 3 : 2;
          cv.fillSmoothCircle(ax, y, r, ca);
          cv.fillSmoothCircle(bx, y, r, cb);
          cv.drawPixel(ax - 1, y - 1, HUB_WHITE);
          cv.drawPixel(bx - 1, y - 1, HUB_WHITE);
        }
        prevAx = ax; prevAy = y; prevBx = bx; prevBy = y;
      }
      for (uint8_t i = 0; i < 5; ++i) {
        const float p = phase * (0.72f + i * 0.035f) + i * 0.91f;
        const int16_t x = w / 2 + (int16_t)(sinf(p) * (28.0f + (i % 3) * 4.0f));
        const int16_t y = 8 + (int16_t)((((now / (22U + i * 3U)) + i * 19U) % (uint32_t)max(1, h - 16)));
        cv.fillCircle(x, y, 2, (i & 1) ? HUB_CYAN : HUB_YELLOW);
        cv.drawPixel(x - 1, y - 1, HUB_WHITE);
      }
      break;
    }

    case 12: { // Nebula Drift: layered orbital clouds and luminous star clusters.
      const int16_t cx = w / 2, cy = h / 2;
      for (uint8_t ring = 0; ring < 4; ++ring) {
        const float a = phase * (0.22f + ring * 0.07f) + ring * 1.35f;
        const int16_t rx = 15 + ring * 11;
        const int16_t ry = 9 + ring * 7;
        cv.drawEllipse(cx, cy, rx, ry, ring & 1 ? 0x3A0D : 0x2149);
        const int16_t x = cx + (int16_t)(cosf(a) * rx);
        const int16_t y = cy + (int16_t)(sinf(a) * ry);
        cv.fillSmoothCircle(x, y, 2, ring & 1 ? 0xB01F : HUB_CYAN);
      }
      for (uint8_t i = 0; i < 7; ++i) {
        const float a = phase * (0.3f + i * 0.025f) + i * 0.897f;
        const int16_t x = cx + (int16_t)(cosf(a) * (12 + i * 5));
        const int16_t y = cy + (int16_t)(sinf(a * 1.23f) * (8 + i * 3));
        cv.fillCircle(x, y, (i % 3) + 1, i & 1 ? 0xB01F : 0x7DFF);
      }
      break;
    }

    case 13: { // Cinematic Matrix rain: dense independent streams, bright heads and fading glyph tails.
      static const char matrixGlyphs[] = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ#$%&*+-<>/\\[]{}";
      const uint8_t glyphCount = sizeof(matrixGlyphs) - 1;
      const uint32_t frame = now / 90U;
      cv.setTextSize(1);
      for (uint8_t i = 0; i < 21; ++i) {
        const int16_t x = 2 + i * 6;
        const int16_t headY = saverMatrixY[i];
        for (uint8_t k = 0; k < saverMatrixTail[i]; ++k) {
          const int16_t gy = headY - (int16_t)k * 8;
          if (gy < -7 || gy >= h) continue;
          const uint8_t gi = (uint8_t)((saverMatrixSeed[i] + i * 13U + frame * 3U + k * 7U) % glyphCount);
          const uint16_t ink = (k == 0) ? 0xFFFF : (k == 1) ? 0xBFFF : (k < 4) ? 0x07E0 : (k < 7) ? 0x03A0 : 0x0220;
          cv.setTextColor(ink);
          cv.setCursor(x, gy);
          cv.write((uint8_t)matrixGlyphs[gi]);
        }
        if (headY >= 0 && headY < h) {
          cv.fillCircle(x + 2, headY + 3, 2, 0x03E0);
          cv.drawPixel(x + 2, headY + 3, 0xFFFF);
        }
        saverMatrixY[i] = (uint16_t)(headY + saverMatrixSpeed[i]);
        if (saverMatrixY[i] > h + saverMatrixTail[i] * 8) {
          saverMatrixY[i] = random(0, 12);
          saverMatrixSpeed[i] = random(2, 6);
          saverMatrixTail[i] = random(6, 13);
          saverMatrixSeed[i] = random(0, 64);
        }
      }
      break;
    }

    case 14: { // Comet Trails: bright heads with tapered segmented tails.
      for (uint8_t i = 0; i < 3; ++i) {
        const float p = fmodf(phase * (0.48f + i * 0.13f) + i * 0.37f, 1.0f);
        const int16_t x = (int16_t)(p * (w + 50)) - 25;
        const int16_t y = h / 4 + i * (h / 4) + (int16_t)(sinf(phase + i) * 7.0f);
        cv.drawWideLine(x - 28, y - 7, x, y, 3.0f, 0x2149);
        cv.drawWideLine(x - 20, y - 5, x, y, 1.7f, HUB_CYAN);
        cv.fillSmoothCircle(x, y, 3, HUB_WHITE);
        cv.fillSmoothCircle(x - 2, y, 2, HUB_CYAN);
      }
      break;
    }

    case 15: { // Fireflies: slow organic motion with a restrained halo.
      for (uint8_t i = 0; i < 9; ++i) {
        const float p = phase * (0.22f + (i % 4) * 0.045f) + i * 1.17f;
        const int16_t x = w / 2 + (int16_t)(sinf(p * 1.13f) * (18 + (i % 3) * 12));
        const int16_t y = h / 2 + (int16_t)(cosf(p * 0.83f) * (12 + (i % 4) * 8));
        const uint16_t c = (i % 3 == 0) ? HUB_YELLOW : (i % 3 == 1 ? 0xBFE0 : HUB_CYAN);
        cv.drawSpot(x, y, 5.0f + (sinf(p * 2.0f) + 1.0f) * 2.0f, 0x2149);
        cv.fillSmoothCircle(x, y, 2, c);
        cv.drawPixel(x - 1, y - 1, HUB_WHITE);
      }
      break;
    }

    case 16: { // Radar Sweep: range rings, bearing marks and rotating sweep.
      const int16_t cx = w / 2, cy = h / 2;
      const int16_t r = min(w, h) / 2 - 8;
      cv.drawCircle(cx, cy, r, 0x2A89);
      cv.drawCircle(cx, cy, r * 2 / 3, 0x2149);
      cv.drawCircle(cx, cy, r / 3, 0x2149);
      cv.drawFastHLine(cx - r, cy, r * 2, 0x2149);
      cv.drawFastVLine(cx, cy - r, r * 2, 0x2149);
      for (uint8_t i = 0; i < 8; ++i) {
        const float a = i * 0.785398f;
        cv.drawLine(cx + (int16_t)(cosf(a) * (r - 3)), cy + (int16_t)(sinf(a) * (r - 3)),
                    cx + (int16_t)(cosf(a) * r), cy + (int16_t)(sinf(a) * r), 0x3A0D);
      }
      const float a = fmodf(phase * 0.72f, 6.283185f);
      const float aDeg = a * 57.2957795f;
      const int16_t sx = cx + (int16_t)(cosf(a) * r);
      const int16_t sy = cy + (int16_t)(sinf(a) * r);
      cv.drawArc(cx, cy, r, r - 3, aDeg - 28.0f, aDeg, 0x3A0D);
      cv.drawLine(cx, cy, sx, sy, HUB_CYAN);
      cv.drawWideLine(cx, cy, cx + (int16_t)(cosf(a) * r), cy + (int16_t)(sinf(a) * r), 1.1f, HUB_CYAN);
      for (uint8_t i = 0; i < 4; ++i) {
        const int16_t px = cx + (int16_t)(cosf(i * 1.71f + 0.5f) * (8 + i * 8));
        const int16_t py = cy + (int16_t)(sinf(i * 1.71f + 0.5f) * (8 + i * 8));
        cv.fillCircle(px, py, 2, HUB_GREEN);
      }
      break;
    }

    case 17: { // Planetary Orbit: elegant orbital paths and moving planets.
      const int16_t cx = w / 2, cy = h / 2;
      cv.drawCircle(cx, cy, 8, 0xFC60);
      cv.fillCircle(cx, cy, 5, HUB_YELLOW);
      for (uint8_t i = 0; i < 4; ++i) {
        const int16_t rx = 18 + i * 11;
        const int16_t ry = 9 + i * 6;
        cv.drawEllipse(cx, cy, rx, ry, 0x2149);
        const float a = phase * (0.36f + i * 0.11f) + i * 1.2f;
        const int16_t px = cx + (int16_t)(cosf(a) * rx);
        const int16_t py = cy + (int16_t)(sinf(a) * ry);
        cv.fillCircle(px, py, 2 + (i % 2), i & 1 ? HUB_CYAN : 0xF81F);
        cv.drawPixel(px - 1, py - 1, HUB_WHITE);
      }
      break;
    }

    case 18: { // Equalizer: mirrored audio bars with a smooth travelling envelope.
      const uint8_t bars = 12;
      const int16_t gap = 2;
      const int16_t bw = max(3, (w - 18 - (bars - 1) * gap) / bars);
      const int16_t total = bars * bw + (bars - 1) * gap;
      const int16_t left = (w - total) / 2;
      const int16_t base = h / 2 + 24;
      for (uint8_t i = 0; i < bars; ++i) {
        const float v = (sinf(phase * 2.1f + i * 0.62f) + cosf(phase * 1.37f - i * 0.39f) + 2.0f) * 0.25f;
        const int16_t bh = 7 + (int16_t)(v * (h / 2 - 13));
        const uint16_t c = i < 4 ? HUB_CYAN : (i < 8 ? 0x7DFF : 0xF81F);
        cv.fillRoundRect(left + i * (bw + gap), base - bh, bw, bh, 2, c);
        cv.fillRoundRect(left + i * (bw + gap), base + 3, bw, bh / 3, 2, 0x2149);
      }
      cv.drawFastHLine(8, base + 2, w - 16, 0x3A0D);
      break;
    }

    case 19: { // Prism Tunnel: nested perspective frames flowing toward a vanishing point.
      const int16_t cx = w / 2, cy = h / 2;
      for (uint8_t i = 0; i < 7; ++i) {
        const uint8_t phaseStep = (uint8_t)((now / 75U + i * 31U) % 100U);
        const int16_t ww = 12 + phaseStep * (w - 20) / 100;
        const int16_t hh = 10 + phaseStep * (h - 18) / 100;
        const uint16_t c = i % 3 == 0 ? HUB_CYAN : (i % 3 == 1 ? 0xF81F : 0x7DFF);
        cv.drawRoundRect(cx - ww / 2, cy - hh / 2, ww, hh, 4, c);
      }
      break;
    }

    case 20: { // Fractal Bloom: rotating petals built from concentric luminous geometry.
      const int16_t cx = w / 2, cy = h / 2;
      for (uint8_t i = 0; i < 12; ++i) {
        const float a = phase * 0.42f + i * 0.523599f;
        const int16_t x = cx + (int16_t)(cosf(a) * 25.0f);
        const int16_t y = cy + (int16_t)(sinf(a) * 25.0f);
        const int16_t cpx = cx + (int16_t)(cosf(a + 0.35f) * 40.0f);
        const int16_t cpy = cy + (int16_t)(sinf(a + 0.35f) * 40.0f);
        cv.drawBezier(cx, cy, cpx, cpy, x, y, i & 1 ? HUB_CYAN : 0xF81F);
        cv.drawBezier(x, y, cpx, cpy, cx, cy, i & 1 ? 0x7DFF : 0xB01F);
        cv.drawCircle(x, y, 5, i & 1 ? HUB_CYAN : 0xF81F);
        cv.fillSmoothCircle(x, y, 2, i & 1 ? 0x7DFF : HUB_WHITE);
      }
      cv.drawCircle(cx, cy, 13 + (int16_t)((sinf(phase) + 1.0f) * 5.0f), HUB_YELLOW);
      cv.fillCircle(cx, cy, 4, HUB_WHITE);
      break;
    }

    case 21: { // Star Warp: real perspective projection with persistent 3D star depth.
      const int16_t cx = w / 2, cy = h / 2;
      const int16_t focal = 48;
      for (uint8_t i = 0; i < 48; ++i) {
        const int16_t z = saverWarpZ[i];
        const int16_t oldZ = z + saverWarpSpeed[i] * 4;
        const int16_t x = cx + (int32_t)saverWarpX[i] * focal / max((int16_t)1, z);
        const int16_t y = cy + (int32_t)saverWarpY[i] * focal / max((int16_t)1, z);
        const int16_t ox = cx + (int32_t)saverWarpX[i] * focal / oldZ;
        const int16_t oy = cy + (int32_t)saverWarpY[i] * focal / oldZ;
        if (x >= 0 && x < w && y >= 0 && y < h) {
          const uint16_t trail = z < 24 ? HUB_WHITE : (z < 55 ? HUB_CYAN : 0x3A0D);
          cv.drawLine(ox, oy, x, y, trail);
          cv.fillCircle(x, y, z < 22 ? 2 : 1, z < 32 ? HUB_WHITE : HUB_CYAN);
        }
        saverWarpZ[i] = (uint8_t)(z > saverWarpSpeed[i] ? z - saverWarpSpeed[i] : 0);
        if (saverWarpZ[i] < 8 || x < -8 || x > w + 8 || y < -8 || y > h + 8) {
          saverWarpX[i] = random(-70, 71);
          saverWarpY[i] = random(-90, 91);
          saverWarpZ[i] = random(78, 110);
          saverWarpSpeed[i] = random(2, 6);
        }
      }
      break;
    }

    case 22: { // Mystify 95: two independently bouncing polygons with persistent trails.
      static const uint16_t cyanTrail[10] = {0x07FF,0x07BF,0x0778,0x05D2,0x04AD,0x0368,0x0244,0x01E3,0x0162,0x0101};
      static const uint16_t magentaTrail[10] = {0xF81F,0xD01B,0xA817,0x8013,0x6810,0x500D,0x400B,0x3008,0x2006,0x1804};
      for (uint8_t layer = 0; layer < 2; ++layer) {
        const uint8_t slot = saverMystifyHead[layer];
        for (uint8_t p = 0; p < 4; ++p) {
          saverMystifyTrailX[layer][slot][p] = saverMystifyX[layer][p];
          saverMystifyTrailY[layer][slot][p] = saverMystifyY[layer][p];
        }
        saverMystifyHead[layer] = (uint8_t)((slot + 1) % 10);
        if (saverMystifyCount[layer] < 10) ++saverMystifyCount[layer];
        for (uint8_t age = 0; age < saverMystifyCount[layer]; ++age) {
          const uint8_t idx = (uint8_t)((saverMystifyHead[layer] + 9 - age) % 10);
          const uint16_t c = layer ? magentaTrail[age] : cyanTrail[age];
          const uint16_t glow = age < 2 ? (layer ? 0x8013 : 0x03EF) : (layer ? 0x3008 : 0x0148);
          for (uint8_t p = 0; p < 4; ++p) {
            const uint8_t n = (p + 1) & 3;
            const int16_t x1 = saverMystifyTrailX[layer][idx][p], y1 = saverMystifyTrailY[layer][idx][p];
            const int16_t x2 = saverMystifyTrailX[layer][idx][n], y2 = saverMystifyTrailY[layer][idx][n];
            if (age < 3) cv.drawWideLine(x1, y1, x2, y2, 2.0f, glow);
            cv.drawLine(x1, y1, x2, y2, c);
          }
        }
        for (uint8_t p = 0; p < 4; ++p) {
          saverMystifyX[layer][p] += saverMystifyVX[layer][p];
          saverMystifyY[layer][p] += saverMystifyVY[layer][p];
          if (saverMystifyX[layer][p] < 3 || saverMystifyX[layer][p] >= w - 3) saverMystifyVX[layer][p] = -saverMystifyVX[layer][p];
          if (saverMystifyY[layer][p] < 3 || saverMystifyY[layer][p] >= h - 3) saverMystifyVY[layer][p] = -saverMystifyVY[layer][p];
          saverMystifyX[layer][p] = constrain(saverMystifyX[layer][p], 3, w - 4);
          saverMystifyY[layer][p] = constrain(saverMystifyY[layer][p], 3, h - 4);
        }
      }
      break;
    }

    case 23: { // Windows 95 Starfield: stars accelerate from a central vanishing point.
      const int16_t cx = w / 2, cy = h / 2;
      for (uint8_t i = 0; i < 48; ++i) {
        const int16_t z = saverWarpZ[i];
        const int16_t oldZ = z + saverWarpSpeed[i] * 2;
        const int16_t x = cx + (int32_t)saverWarpX[i] * 34 / max((int16_t)1, z);
        const int16_t y = cy + (int32_t)saverWarpY[i] * 34 / max((int16_t)1, z);
        const int16_t ox = cx + (int32_t)saverWarpX[i] * 34 / oldZ;
        const int16_t oy = cy + (int32_t)saverWarpY[i] * 34 / oldZ;
        if (x >= 0 && x < w && y >= 0 && y < h) {
          cv.drawLine(ox, oy, x, y, z < 28 ? HUB_WHITE : 0xC618);
          cv.drawPixel(x, y, HUB_WHITE);
        }
        saverWarpZ[i] = (uint8_t)(z > saverWarpSpeed[i] ? z - saverWarpSpeed[i] : 0);
        if (saverWarpZ[i] < 8 || x < -4 || x > w + 4 || y < -4 || y > h + 4) {
          saverWarpX[i] = random(-70, 71); saverWarpY[i] = random(-90, 91);
          saverWarpZ[i] = random(78, 110); saverWarpSpeed[i] = random(1, 4);
        }
      }
      break;
    }

    case 24: { // Classic 3D Pipes: independent voxel paths projected as shaded 3D tubes.
      const int16_t cx = w / 2, cy = h / 2;
      static const uint16_t tube[4] = {0x03EF,0x7DFF,0xF81F,0xFEA0};
      for (uint8_t p = 0; p < 4; ++p) {
        if (++saverPipeTick[p] >= 3) {
          saverPipeTick[p] = 0;
          int8_t nx = saverPipeDir[p][0], ny = saverPipeDir[p][1], nz = saverPipeDir[p][2];
          int8_t px = saverPipePath[p][saverPipeHead[p]][0], py = saverPipePath[p][saverPipeHead[p]][1], pz = saverPipePath[p][saverPipeHead[p]][2];
          if (px + nx < 0 || px + nx > 6 || py + ny < 0 || py + ny > 6 || pz + nz < 0 || pz + nz > 6) {
            uint8_t axis = random(0,3); nx = ny = nz = 0;
            if (axis == 0) nx = (px < 3) ? 1 : -1;
            else if (axis == 1) ny = (py < 3) ? 1 : -1;
            else nz = (pz < 3) ? 1 : -1;
          } else if (random(0,5) == 0) {
            uint8_t axis = random(0,3); nx = ny = nz = 0;
            if (axis == 0) nx = random(0,2) ? 1 : -1;
            else if (axis == 1) ny = random(0,2) ? 1 : -1;
            else nz = random(0,2) ? 1 : -1;
            if (px + nx < 0 || px + nx > 6 || py + ny < 0 || py + ny > 6 || pz + nz < 0 || pz + nz > 6) {
              nx = saverPipeDir[p][0]; ny = saverPipeDir[p][1]; nz = saverPipeDir[p][2];
            }
          }
          saverPipeDir[p][0] = nx; saverPipeDir[p][1] = ny; saverPipeDir[p][2] = nz;
          saverPipeHead[p] = (uint8_t)((saverPipeHead[p] + 1) % 24);
          saverPipePath[p][saverPipeHead[p]][0] = constrain(px + nx, 0, 6);
          saverPipePath[p][saverPipeHead[p]][1] = constrain(py + ny, 0, 6);
          saverPipePath[p][saverPipeHead[p]][2] = constrain(pz + nz, 0, 6);
          if (saverPipeCount[p] < 24) ++saverPipeCount[p];
        }
        int16_t prevX = 0, prevY = 0;
        for (uint8_t n = 0; n < saverPipeCount[p]; ++n) {
          const uint8_t idx = (uint8_t)((saverPipeHead[p] + 24 - n) % 24);
          const int16_t gx = saverPipePath[p][idx][0], gy = saverPipePath[p][idx][1], gz = saverPipePath[p][idx][2];
          const int16_t sx = cx + (gx - gy) * 7;
          const int16_t sy = cy + (gx + gy - 6) * 3 - (gz - 3) * 7;
          if (n) {
            cv.drawWideLine(prevX + 2, prevY + 3, sx + 2, sy + 3, 5.0f, 0x1082);
            cv.drawWideLine(prevX, prevY, sx, sy, 3.0f, tube[p]);
            cv.drawLine(prevX - 1, prevY - 1, sx - 1, sy - 1, 0xFFFF);
            if (n + 1 < saverPipeCount[p]) {
              const uint8_t older = (uint8_t)((saverPipeHead[p] + 24 - n - 1) % 24);
              const int16_t ox = saverPipePath[p][older][0], oy = saverPipePath[p][older][1], oz = saverPipePath[p][older][2];
              const int16_t vx1 = gx - ox, vy1 = gy - oy, vz1 = gz - oz;
              const int16_t vx2 = saverPipePath[p][(saverPipeHead[p] + 24 - n + 1) % 24][0] - gx;
              const int16_t vy2 = saverPipePath[p][(saverPipeHead[p] + 24 - n + 1) % 24][1] - gy;
              const int16_t vz2 = saverPipePath[p][(saverPipeHead[p] + 24 - n + 1) % 24][2] - gz;
              if (vx1 * vx2 + vy1 * vy2 + vz1 * vz2 != 1) cv.fillSmoothCircle(sx, sy, 4, tube[p]);
            }
          }
          cv.fillCircle(sx, sy, 2, tube[p]);
          prevX = sx; prevY = sy;
        }
      }
      break;
    }

    case 25: { // 3D Maze: generated 8x8 perfect maze, first-person wall follower and perspective planes.
      static const int8_t dx[4] = {0,1,0,-1}, dy[4] = {-1,0,1,0};
      static const uint8_t bits[4] = {1,2,4,8};
      if (++saverMazeMoveTick >= 4) {
        saverMazeMoveTick = 0;
        const uint8_t left = (uint8_t)((saverMazeDir + 3) & 3);
        const uint8_t front = saverMazeDir;
        const uint8_t right = (uint8_t)((saverMazeDir + 1) & 3);
        if (!(saverMazeWalls[saverMazePlayerY][saverMazePlayerX] & bits[left])) saverMazeDir = left;
        else if (saverMazeWalls[saverMazePlayerY][saverMazePlayerX] & bits[front]) {
          if (!(saverMazeWalls[saverMazePlayerY][saverMazePlayerX] & bits[right])) saverMazeDir = right;
          else saverMazeDir = (uint8_t)((saverMazeDir + 2) & 3);
        }
        const int8_t nx = (int8_t)saverMazePlayerX + dx[saverMazeDir];
        const int8_t ny = (int8_t)saverMazePlayerY + dy[saverMazeDir];
        if (nx >= 0 && nx < 8 && ny >= 0 && ny < 8 &&
            !(saverMazeWalls[saverMazePlayerY][saverMazePlayerX] & bits[saverMazeDir])) {
          saverMazePlayerX = (uint8_t)nx; saverMazePlayerY = (uint8_t)ny;
        }
      }
      const int16_t cx = w / 2;
      const uint8_t dir = saverMazeDir;
      for (uint8_t depth = 0; depth < 4; ++depth) {
        const int8_t mx = (int8_t)saverMazePlayerX + dx[dir] * depth;
        const int8_t my = (int8_t)saverMazePlayerY + dy[dir] * depth;
        const bool outside = mx < 0 || mx >= 8 || my < 0 || my >= 8;
        const uint8_t walls = outside ? 0x0F : saverMazeWalls[(uint8_t)my][(uint8_t)mx];
        const uint8_t leftDir = (uint8_t)((dir + 3) & 3), rightDir = (uint8_t)((dir + 1) & 3);
        const int16_t nw = (w / 2 - 5) / (depth + 1), fw = (w / 2 - 5) / (depth + 2);
        const int16_t nt = 7 + depth * 10, nb = h - 7 - depth * 10;
        const int16_t ft = 7 + (depth + 1) * 10, fb = h - 7 - (depth + 1) * 10;
        const uint16_t shade = depth == 0 ? 0x4208 : depth == 1 ? 0x3186 : depth == 2 ? 0x2104 : 0x1082;
        if (walls & bits[leftDir]) {
          cv.fillTriangle(cx - nw, nt, cx - fw, ft, cx - fw, fb, shade);
          cv.fillTriangle(cx - nw, nt, cx - fw, fb, cx - nw, nb, shade);
          cv.drawLine(cx - nw, nt, cx - fw, ft, 0x7BEF);
          cv.drawLine(cx - nw, nb, cx - fw, fb, 0x39E7);
        }
        if (walls & bits[rightDir]) {
          cv.fillTriangle(cx + nw, nt, cx + fw, ft, cx + fw, fb, shade);
          cv.fillTriangle(cx + nw, nt, cx + fw, fb, cx + nw, nb, shade);
          cv.drawLine(cx + nw, nt, cx + fw, ft, 0x7BEF);
          cv.drawLine(cx + nw, nb, cx + fw, fb, 0x39E7);
        }
        if (outside || (walls & bits[dir])) {
          cv.fillRect(cx - fw, ft, fw * 2, fb - ft, depth < 2 ? 0x3186 : 0x2104);
          cv.drawRect(cx - fw, ft, fw * 2, fb - ft, 0x7BEF);
          cv.drawFastVLine(cx, ft + 2, fb - ft - 4, 0x4208);
          break;
        }
      }
      cv.drawFastHLine(4, h - 5, w - 8, 0x39E7);
      cv.fillCircle(cx, h / 2, 1, HUB_WHITE);
      // Tiny moving rat silhouette, a recognizable detail from the original 3D Maze.
      {
        const int16_t rx = cx + (int16_t)(sinf(now * 0.0021f) * 11.0f);
        const int16_t ry = h - 17 + (int16_t)(sinf(now * 0.004f) * 2.0f);
        cv.fillCircle(rx, ry, 3, 0xC618);
        cv.fillCircle(rx + 4, ry - 2, 2, 0xE71C);
        cv.fillCircle(rx + 3, ry - 4, 1, 0xFFFF);
        cv.drawLine(rx - 4, ry + 1, rx - 8, ry + 3, 0xC618);
        cv.drawPixel(rx + 5, ry - 2, 0x0000);
      }
      break;
    }

    case 26: { // UE5-inspired Neon Rift: layered portal geometry, volumetric light and shard field.
      const int16_t cx = w / 2, cy = h / 2;
      cv.fillGradientRect(0, 0, w, h, 0x0814, 0x0000);
      for (uint8_t i = 0; i < 7; ++i) {
        const float z = fmodf(i * 15.0f + now * 0.045f, 100.0f);
        const int16_t rx = 5 + (int16_t)(z * 0.56f), ry = 4 + (int16_t)(z * 0.43f);
        const uint16_t c = i & 1 ? 0x501F : 0x03EF;
        cv.drawRoundRect(cx - rx, cy - ry, rx * 2, ry * 2, 5, c);
        if (i < 3) cv.drawWideLine(cx - rx, cy - ry, cx + rx, cy - ry, 2.0f, 0x2149);
      }
      for (uint8_t i = 0; i < 18; ++i) {
        const float a = phase * (0.7f + (i % 4) * 0.11f) + i * 2.39996f;
        const float r = 14.0f + (i * 7U + now / 30U) % 48U;
        const int16_t x = cx + (int16_t)(cosf(a) * r);
        const int16_t y = cy + (int16_t)(sinf(a * 1.17f) * r * 0.72f);
        const uint16_t c = i % 3 == 0 ? HUB_WHITE : (i & 1 ? 0x7DFF : 0xA01F);
        cv.fillTriangle(x, y - 3, x + 3, y + 2, x - 2, y + 2, c);
      }
      cv.drawArc(cx, cy, 47, 45, phase * 32.0f, phase * 32.0f + 235.0f, 0x7DFF);
      cv.drawArc(cx, cy, 35, 33, -phase * 41.0f, -phase * 41.0f + 170.0f, 0xF81F);
      cv.fillSmoothCircle(cx, cy, 5, HUB_WHITE);
      break;
    }

    case 27: { // Plasma field: compact RGB565 interference palette, no external assets.
      static const uint16_t palette[16] = {0x0008,0x001F,0x081F,0x301F,0x601F,0xA01F,0xF81F,0xF9B7,0xFFE0,0xBFE0,0x57E0,0x07E0,0x07EF,0x05FF,0x03BF,0x019F};
      for (uint8_t gy = 0; gy < 20; ++gy) for (uint8_t gx = 0; gx < 16; ++gx) {
        const float v = sinf(gx * 0.53f + phase * 1.7f) + sinf(gy * 0.41f - phase * 1.2f) +
                        sinf((gx + gy) * 0.29f + phase * 0.8f);
        const uint8_t pi = (uint8_t)constrain((int)((v + 3.0f) * 2.5f), 0, 15);
        cv.fillRect(gx * 8, gy * 6, 8, 6, palette[pi]);
      }
      break;
    }

    case 28: { // Lava Lamp: slow organic blobs with layered hot cores.
      cv.fillGradientRect(0, 0, w, h, 0x2004, 0x0000);
      for (uint8_t i = 0; i < 5; ++i) {
        const float t = phase * (0.34f + i * 0.035f) + i * 1.2566f;
        const int16_t x = w / 2 + (int16_t)(sinf(t * 0.83f) * (22.0f + i * 3.0f));
        const int16_t y = h / 2 + (int16_t)(cosf(t * 0.61f + i) * (27.0f + i * 2.0f));
        const uint8_t r = 9 + (i % 3) * 3;
        const uint16_t c = i & 1 ? 0xF800 : 0xFD20;
        cv.fillSmoothCircle(x, y, r + 3, 0x6000);
        cv.fillSmoothCircle(x, y, r, c);
        cv.fillSmoothCircle(x - 2, y - 3, max(2, (int)r / 3), 0xFFE0);
      }
      break;
    }

    case 29: { // Vortex tunnel: spiral particle streams with perspective streaks.
      const int16_t cx = w / 2, cy = h / 2;
      for (uint8_t i = 0; i < 44; ++i) {
        const float z = fmodf(i * 17.0f + now * (0.07f + (i % 4) * 0.008f), 100.0f) + 1.0f;
        const float r = 4.0f + z * 0.48f;
        const float a = i * 2.39996f + phase * (1.8f + (i % 3) * 0.2f);
        const int16_t x = cx + (int16_t)(cosf(a) * r);
        const int16_t y = cy + (int16_t)(sinf(a) * r * 0.72f);
        const int16_t tx = cx + (int16_t)(cosf(a - 0.18f) * (r - 5.0f));
        const int16_t ty = cy + (int16_t)(sinf(a - 0.18f) * (r - 5.0f) * 0.72f);
        if (x >= 0 && x < w && y >= 0 && y < h) {
          const uint16_t c = z < 28 ? HUB_WHITE : (i & 1 ? 0x7DFF : 0xA01F);
          cv.drawWideLine(tx, ty, x, y, z < 30 ? 2.0f : 1.0f, c);
          cv.fillCircle(x, y, z < 20 ? 2 : 1, c);
        }
      }
      cv.fillSmoothCircle(cx, cy, 5, 0x0814);
      cv.fillSmoothCircle(cx, cy, 2, HUB_WHITE);
      break;
    }

    case 30: { // Rain on Glass: independent droplets, elongated highlights and impact rings.
      for (uint8_t i = 0; i < 20; ++i) {
        const int16_t x = saverGlassX[i], y = saverGlassY[i];
        const uint8_t r = saverGlassRadius[i];
        if (y >= 0 && y < h) {
          cv.drawWideLine(x, y - r * 3, x, y, 1.0f, 0x39DF);
          cv.fillSmoothCircle(x, y, r, 0x5DDF);
          cv.drawPixel(x - 1, y - 1, HUB_WHITE);
          if ((y / 11) % 3 == 0) cv.drawArc(x, y + r + 2, r + 4, r + 3, 15.0f, 165.0f, 0x2149);
        }
        saverGlassY[i] += saverGlassSpeed[i];
        if (saverGlassY[i] > h + 10) {
          saverGlassY[i] = random(-25, 0); saverGlassX[i] = random(4, max(5, (int)w - 4));
          saverGlassSpeed[i] = random(1, 4); saverGlassRadius[i] = random(2, 5);
        }
      }
      break;
    }

    case 31: { // Pixel Fire: classic bottom-up cellular fire simulation.
      // 28x64 heat field scales exactly to the current panel dimensions.
      // This keeps the fire animation while returning 768 bytes to internal DRAM.
      for (uint8_t x = 0; x < 64; ++x) saverFireHeat[27][x] = random(160, 256);
      for (int8_t y = 26; y >= 0; --y) for (uint8_t x = 0; x < 64; ++x) {
        const uint8_t below = saverFireHeat[y + 1][x];
        const uint8_t decay = random(0, 4);
        saverFireHeat[y][x] = below > decay ? below - decay : 0;
      }
      for (uint8_t y = 0; y < 28; ++y) for (uint8_t x = 0; x < 64; ++x) {
        const uint8_t heat = saverFireHeat[y][x];
        uint8_t red = 0, green = 0, blue = 0;
        if (heat < 85) red = heat * 3;
        else if (heat < 170) { red = 255; green = (heat - 85) * 3; }
        else { red = 255; green = 255; blue = (heat - 170) * 3; }
        const uint16_t c = cv.color565(red, green, blue);
        const int16_t x0 = (int16_t)((uint16_t)x * w / 64U);
        const int16_t x1 = (int16_t)((uint16_t)(x + 1) * w / 64U);
        const int16_t y0 = (int16_t)((uint16_t)y * h / 28U);
        const int16_t y1 = (int16_t)((uint16_t)(y + 1) * h / 28U);
        cv.fillRect(x0, y0, max(1, x1 - x0), max(1, y1 - y0), c);
      }
      break;
    }
    case 32: { // Aurora Flux: layered aurora curtains with slow luminous drift.
      for (int16_t x = 0; x < w - 1; x += 2) {
        const float fx = (float)x;
        const int16_t y1 = h / 2 - 15 + (int16_t)(sinf(fx * 0.045f + phase * 0.82f) * 23.0f);
        const int16_t y2 = h / 2 - 15 + (int16_t)(sinf((fx + 2.0f) * 0.045f + phase * 0.82f) * 23.0f);
        const int16_t y3 = h / 2 + 5 + (int16_t)(sinf(fx * 0.031f - phase * 0.61f) * 17.0f);
        const int16_t y4 = h / 2 + 5 + (int16_t)(sinf((fx + 2.0f) * 0.031f - phase * 0.61f) * 17.0f);
        const int16_t y5 = h / 2 - 28 + (int16_t)(sinf(fx * 0.067f + phase * 0.47f) * 12.0f);
        const int16_t y6 = h / 2 - 28 + (int16_t)(sinf((fx + 2.0f) * 0.067f + phase * 0.47f) * 12.0f);
        cv.drawWideLine(x, y1, x + 2, y2, 2.0f, HUB_CYAN);
        cv.drawWideLine(x, y3, x + 2, y4, 2.0f, HUB_GREEN);
        cv.drawLine(x, y5, x + 2, y6, 0x7DFF);
      }
      for (uint8_t i = 0; i < 18; ++i) {
        const uint8_t sx = saverStarX[i], sy = saverStarY[i];
        if ((i & 3) == (uint8_t)((now / 180U) & 3U)) cv.fillCircle(sx, sy, 1, HUB_WHITE);
        else cv.drawPixel(sx, sy, (i & 1) ? HUB_CYAN : 0x7DFF);
      }
      break;
    }

    case 33: { // Orbital Core: four tilted orbital paths around a luminous core.
      const int16_t cx = w / 2, cy = h / 2;
      for (uint8_t ring = 0; ring < 4; ++ring) {
        const int16_t rx = 15 + ring * 9;
        const int16_t ry = 8 + ring * 6;
        const float a = phase * (0.28f + ring * 0.09f) + ring * 1.17f;
        cv.drawEllipse(cx, cy, rx, ry, ring & 1 ? 0x3A0D : 0x2149);
        const int16_t px = cx + (int16_t)(cosf(a) * rx);
        const int16_t py = cy + (int16_t)(sinf(a) * ry);
        const uint16_t c = ring == 0 ? HUB_WHITE : (ring & 1 ? 0xF81F : HUB_CYAN);
        cv.fillSmoothCircle(px, py, ring == 0 ? 3 : 2, c);
        cv.drawPixel(px - 1, py - 1, HUB_WHITE);
      }
      cv.drawCircle(cx, cy, 9, 0x7DFF);
      cv.fillSmoothCircle(cx, cy, 5, 0x2D7F);
      cv.fillSmoothCircle(cx - 1, cy - 1, 2, HUB_WHITE);
      break;
    }

    case 34: { // Signal Radar: sweeping beam, range rings and persistent target echoes.
      const int16_t cx = w / 2, cy = h / 2;
      const float sweep = fmodf(phase * 52.0f, 360.0f);
      cv.drawCircle(cx, cy, 16, 0x2149);
      cv.drawCircle(cx, cy, 31, 0x2949);
      cv.drawCircle(cx, cy, 46, 0x3A8F);
      cv.drawFastHLine(cx - 48, cy, 96, 0x2149);
      cv.drawFastVLine(cx, cy - 48, 96, 0x2149);
      cv.drawArc(cx, cy, 45, 44, sweep - 58.0f, sweep, HUB_GREEN);
      const float a = sweep * 0.0174532925f;
      cv.drawLine(cx, cy, cx + (int16_t)(cosf(a) * 46.0f), cy + (int16_t)(sinf(a) * 46.0f), HUB_CYAN);
      for (uint8_t i = 0; i < 7; ++i) {
        const float ba = (i * 51.0f + 18.0f) * 0.0174532925f;
        const float br = 11.0f + (i * 13U) % 34U;
        const int16_t bx = cx + (int16_t)(cosf(ba) * br);
        const int16_t by = cy + (int16_t)(sinf(ba) * br);
        const float delta = fabsf(fmodf(sweep - (i * 51.0f + 18.0f) + 540.0f, 360.0f) - 180.0f);
        if (delta < 35.0f) cv.fillSmoothCircle(bx, by, 3, HUB_GREEN);
        else cv.fillCircle(bx, by, 1, 0x3A8F);
      }
      cv.fillCircle(cx, cy, 3, HUB_WHITE);
      break;
    }

    case 35: { // Deep Field: 48 deterministic 3D star trails, projected into the panel.
      const int16_t cx = w / 2, cy = h / 2;
      for (uint8_t i = 0; i < 48; ++i) {
        uint8_t z = saverWarpZ[i];
        if (z <= 14) {
          saverWarpX[i] = random(-70, 71);
          saverWarpY[i] = random(-90, 91);
          saverWarpZ[i] = 100;
          saverWarpSpeed[i] = random(2, 6);
          z = saverWarpZ[i];
        }
        const float nearScale = 24.0f / (float)z;
        const float farScale = 24.0f / (float)(z + saverWarpSpeed[i]);
        const int16_t x = cx + (int16_t)(saverWarpX[i] * nearScale);
        const int16_t y = cy + (int16_t)(saverWarpY[i] * nearScale);
        const int16_t px = cx + (int16_t)(saverWarpX[i] * farScale);
        const int16_t py = cy + (int16_t)(saverWarpY[i] * farScale);
        if (x >= 0 && x < w && y >= 0 && y < h) {
          const uint16_t ink = z < 28 ? HUB_WHITE : (i & 1 ? HUB_CYAN : 0x7DFF);
          cv.drawLine(px, py, x, y, ink);
          cv.fillCircle(x, y, z < 25 ? 2 : 1, ink);
        }
        saverWarpZ[i] = z > saverWarpSpeed[i] ? z - saverWarpSpeed[i] : 100;
      }
      cv.fillCircle(cx, cy, 2, HUB_WHITE);
      break;
    }

    default:
      presentFrame = false;
      break;
  }

  if (presentFrame) {
    if (!hubSaverCanvasFullScreen) {
      // Restore the full canvas clip, then compose the chrome INTO this frame.
      // A single DMA transfer now contains animation, header and footer together.
      cv.clearClipRect();
      static const char *SAVER_TITLES[36] = {
        "", "CLOCK", "ORBIT DOT", "STARS", "RAIN", "SNOW", "CLOUDS", "INDOOR CLIMATE",
        "WAVE", "PULSE", "AURORA", "DNA / DOUBLE HELIX", "NEBULA DRIFT", "MATRIX RAIN",
        "COMET TRAILS", "FIREFLIES", "RADAR SWEEP", "PLANETARY ORBIT", "EQUALIZER",
        "PRISM TUNNEL", "FRACTAL BLOOM", "STAR WARP", "MYSTIFY / WINDOWS 95", "STARFIELD SIMULATION",
        "3D PIPES CLASSIC", "3D MAZE CLASSIC", "UE5 / NEON RIFT", "PLASMA FIELD", "LAVA LAMP",
        "VORTEX TUNNEL", "RAIN ON GLASS", "PIXEL FIRE", "AURORA FLUX", "ORBITAL CORE", "SIGNAL RADAR", "DEEP FIELD"
      };
      cv.fillRect(0, 0, w, 23, HUB_BG);
      cv.fillRect(0, h - 21, w, 21, HUB_BG);
      cv.setTextSize(1);
      cv.setTextColor(HUB_CYAN, HUB_BG);
      cv.setCursor(7, 7);
      cv.print(SAVER_TITLES[hubSaverId < HUB_SAVER_COUNT ? hubSaverId : 0]);
      cv.drawFastHLine(7, 19, w - 14, HUB_LINE);
      cv.drawFastHLine(7, h - 18, w - 14, HUB_LINE);
      cv.setTextColor(HUB_MUTED, HUB_BG);
      cv.setCursor(7, h - 11);
      cv.print("GOODWIN  /  ESP32");
    }
    // One atomic transfer: no separate physical-display chrome pass.
    cv.pushSprite(0, 0);
    hubDisplay.waitDMA();
  }

  const uint32_t drawUs = micros() - frameStartedUs;
  if (presentFrame) {
    ++diagFrames;
    diagTotalUs += drawUs;
    if (drawUs > diagMaxUs) diagMaxUs = drawUs;
  }
  const uint32_t diagNow = millis();
  if (diagWindowAt == 0) diagWindowAt = diagNow;
  if ((uint32_t)(diagNow - diagWindowAt) >= 5000UL) {
    const uint32_t elapsedMs = diagNow - diagWindowAt;
    const uint32_t fps = elapsedMs ? (diagFrames * 1000UL) / elapsedMs : 0;
    LOG_S("SAVER id=%u fps=%lu draw_avg=%lu us draw_max=%lu us heap=%u",
          hubSaverId, (unsigned long)fps,
          (unsigned long)(diagFrames ? diagTotalUs / diagFrames : 0),
          (unsigned long)diagMaxUs, ESP.getFreeHeap());
    diagWindowAt = diagNow;
    diagFrames = 0;
    diagTotalUs = 0;
    diagMaxUs = 0;
  }
}

void updateSmartHub() {
  const uint32_t now = millis();
  if (now - lastSensorReadAt >= SENSOR_INTERVAL_MS) {
    lastSensorReadAt = now;
    const float h = hubDHT.readHumidity();
    const float t = hubDHT.readTemperature();
    if (!isnan(h) && !isnan(t)) {
      portENTER_CRITICAL(&hubDataMux);
      const bool firstSample=!sensorValid;
      // Compare rounded tenths to avoid float noise while retaining real changes.
      const bool visibleChange=firstSample||isnan(indoorTempC)||isnan(indoorHumidity)||changedAtTenth(t,indoorTempC)||changedAtTenth(h,indoorHumidity);
      indoorHumidity=h;indoorTempC=t;sensorValid=true;
      portEXIT_CRITICAL(&hubDataMux);
      hubAIObserveClimate(t,h);
      if (visibleChange) {
        hubSensorDirty = true;
        publishMqttState(); // Push updated climate readings to retained MQTT sensors.
      }
      if (matterStarted && climateEndpointReady) {
        const bool tempChanged = isnan(lastMatterTemperature) || changedAtTenth(indoorTempC, lastMatterTemperature);
        const bool humidityChanged = isnan(lastMatterHumidity) || changedAtTenth(indoorHumidity, lastMatterHumidity);
        if (tempChanged || humidityChanged) {
          const bool climateSet = updateClimateMatterValues(
            tempChanged ? indoorTempC : NAN,
            humidityChanged ? indoorHumidity : NAN);
          if (climateSet) {
            if (tempChanged) lastMatterTemperature = indoorTempC;
            if (humidityChanged) lastMatterHumidity = indoorHumidity;
          }
        }
      }
    } else LOG_ERR("AM2302 read failed; keeping last valid values");
  }

  updateHubClock();
  static String lastRenderedTime = "";
  static String lastRenderedDate = "";
  static bool lastWifiConnected = false;
  const bool wifiConnected = WiFi.status() == WL_CONNECTED;
  if (timeText != lastRenderedTime || dateText != lastRenderedDate) {
    lastRenderedTime = timeText; lastRenderedDate = dateText; hubClockDirty = true;
  }
  if (wifiConnected != lastWifiConnected) {
    lastWifiConnected = wifiConnected;
    hubDisplayDirty = true; // Header connectivity indicator changed.
    hubForceFullRedraw = true;
  }

  // Extended status pages also follow Matter commissioning and MQTT link state.
  static bool lastUiMatter = false, lastUiFabric = false, lastUiMqtt = false;
  const bool uiMatter = matterStarted;
  const bool uiFabric = matterIsCommissioned();
  const bool uiMqtt = mqttConnectedSnapshot;
  if (uiMatter != lastUiMatter || uiFabric != lastUiFabric || uiMqtt != lastUiMqtt) {
    lastUiMatter = uiMatter; lastUiFabric = uiFabric; lastUiMqtt = uiMqtt;
    if (hubLayoutId >= 14 && hubLayoutId < HUB_LAYOUT_COUNT) hubSensorDirty = true;
  }
  static int lastUiRssi = -128;
  const int uiRssi = wifiConnected ? WiFi.RSSI() : -127;
  if (abs(uiRssi - lastUiRssi) >= 5) {
    lastUiRssi = uiRssi;
    if (hubLayoutId == 23 || hubLayoutId == 37 || hubLayoutId == 41) hubSensorDirty = true;
  }
  static uint32_t lastDiagnosticsUiAt = 0;
  if (hubLayoutId == 41 && (uint32_t)(now - lastDiagnosticsUiAt) >= 1000UL) {
    lastDiagnosticsUiAt = now;
    hubSensorDirty = true;
  }

  if (!hubDisplayEnabled) {
    hubSaverActive = false;
  } else if (hubSaverId > 0 && hubSaverIdleSeconds > 0 && !hubSaverActive && (uint32_t)(now - hubLastActivityAt) >= (uint32_t)hubSaverIdleSeconds * 1000UL) {
    hubSaverActive = true;
    hubSaverLastFrameAt = now;
    hubClockDirty = hubSensorDirty = hubWeatherDirty = hubLightDirty = false;
    initHubScreenSaver();
    drawHubScreenSaverFrame();
    recordTftFrame();
    lastTftDrawAt = now;
    return;
  }

  if (hubSaverActive) {
    if (hubDisplayDirty) {
      hubSaverActive = false;
      hubForceFullRedraw = true;
      hubDisplayDirty = false;
      hubClockDirty = hubSensorDirty = hubWeatherDirty = hubLightDirty = false;
      lastTftDrawAt = now;
      drawSmartHub();
      return;
    }
    // Static information savers need no 25 FPS redraw. Rendering their
    // gradient backdrop every 40 ms consumed UI time while their content
    // changes only once per second.
    const uint32_t saverInterval = (hubSaverId == 1 || hubSaverId == 7) ? 1000UL :
      ((hubSaverId == 11 || hubSaverId == 12 || hubSaverId == 13 || hubSaverId == 20 ||
        hubSaverId == 22 || hubSaverId == 24 || hubSaverId == 25 || hubSaverId == 26 ||
        hubSaverId == 27 || hubSaverId == 31 || hubSaverId == 32 || hubSaverId == 33 ||
        hubSaverId == 34) ? HUB_SAVER_COMPLEX_FRAME_MS : HUB_SAVER_FRAME_MS);
    if (now - hubSaverLastFrameAt >= saverInterval) {
      hubSaverLastFrameAt = now;
      drawHubScreenSaverFrame();
      recordTftFrame();
    }
    return;
  }

  // Any visible telemetry change creates a new scene revision. No normal layout
  // writes piecemeal values to panel GRAM anymore.
  if (hubClockDirty || hubSensorDirty || hubWeatherDirty || hubLightDirty) {
    hubDisplayDirty = true; hubForceFullRedraw = true;
  }
  if (hubDisplayDirty && now - lastTftDrawAt >= 33) {
    hubDisplayDirty = false; hubClockDirty = false; hubSensorDirty = false; hubWeatherDirty = false; hubLightDirty = false;
    lastTftDrawAt = now;
    const uint32_t renderStartedAt = micros();
    drawSmartHub();
    LOG_S("TFT atomic scene rendered/presented in %lu ms", (unsigned long)((micros() - renderStartedAt) / 1000UL));
    recordTftFrame();
    return;
  }
  // Three-stage TFT benchmark: tiny patch, 40x40 area, full-screen transfer.
  if (hubDisplayEnabled && hubLayoutId == 7 && !hubDisplayDirty) {
    if (hubTestPhaseAt == 0) { hubTestPhaseAt=now; hubTestFpsWindowAt=now; hubTestLastFrameAt=0; hubTestPreviousX=-1; }
    if ((uint32_t)(now-hubTestPhaseAt)>=5000UL) {
      hubTestPhase=(hubTestPhase+1)%3; hubTestPhaseAt=now; hubTestFpsWindowAt=now;
      hubTestFrameCount=0; hubTestDrawUsAvg=hubTestDrawUsMax=hubTestDrawUsLast=0; hubTestPreviousX=-1; hubDisplay.fillScreen(HUB_BG);
    }
    const uint32_t frameInterval=max(1UL,1000UL/max((uint8_t)1,hubTestFpsTarget));
    if ((uint32_t)(now-hubTestLastFrameAt)>=frameInterval) {
      hubTestLastFrameAt=now; const uint32_t started=micros();
      if (hubTestPhase==0) {
        if(hubTestPreviousX>=0)hubDisplay.fillRect(hubTestPreviousX,119,5,10,HUB_BG);
        hubTestPreviousX=12+(int16_t)(hubTestFrameNumber%max(1,(int)hubDisplay.width()-29));
        hubDisplay.fillRect(hubTestPreviousX,119,5,10,HUB_CYAN);
      } else if(hubTestPhase==1) {
        if(hubTestPreviousX>=0)hubDisplay.fillRect(hubTestPreviousX,95,40,40,HUB_BG);
        hubTestPreviousX=4+(int16_t)(hubTestFrameNumber%max(1,(int)hubDisplay.width()-47));
        hubDisplay.fillRect(hubTestPreviousX,95,40,40,HUB_CYAN);
      } else { hubDisplay.fillScreen(hubTestFullToggle?HUB_BG:HUB_PANEL); hubTestFullToggle=!hubTestFullToggle; }
      hubTestDrawUsLast=micros()-started;
      hubTestDrawUsAvg=hubTestFrameCount?(hubTestDrawUsAvg*7UL+hubTestDrawUsLast)/8UL:hubTestDrawUsLast;
      if(hubTestDrawUsLast>hubTestDrawUsMax)hubTestDrawUsMax=hubTestDrawUsLast;
      hubTestFrameNumber++;hubTestFrameCount++;
    }
    if((uint32_t)(now-hubTestFpsWindowAt)>=1000UL) {
      const uint32_t elapsed=now-hubTestFpsWindowAt;
      hubTestMeasuredFps=(uint16_t)((hubTestFrameCount*1000UL)/max(1UL,elapsed));
      hubTestFpsWindowAt=now;hubTestFrameCount=0;
      const uint16_t bg=hubTestPhase==2?HUB_PANEL:HUB_BG;
      hubDisplay.fillRect(5,5,hubDisplay.width()-10,35,bg);hubDisplay.setTextSize(1);hubDisplay.setTextColor(HUB_CYAN,bg);hubDisplay.setCursor(8,8);
      hubDisplay.print(hubTestPhase==0?"PATCH 5x10":(hubTestPhase==1?"AREA 40x40":"FULL 128x160"));
      hubDisplay.setTextSize(2);hubDisplay.setTextColor(HUB_WHITE,bg);hubDisplay.setCursor(8,20);hubDisplay.print(hubTestMeasuredFps);hubDisplay.print(" FPS");
      LOG_S("TFT TEST phase=%u target=%u actual=%u FPS draw=%lu us avg=%lu max=%lu heap=%u",hubTestPhase,hubTestFpsTarget,hubTestMeasuredFps,(unsigned long)hubTestDrawUsLast,(unsigned long)hubTestDrawUsAvg,(unsigned long)hubTestDrawUsMax,ESP.getFreeHeap());
    }
    return;
  }
  // Do not paint telemetry over the black screen when the display endpoint is off.
  if (!hubDisplayEnabled) { hubClockDirty = false; hubSensorDirty = false; hubWeatherDirty = false; hubLightDirty = false; return; }
  if (now - lastTftDrawAt < 33) return;
  // Legacy per-widget partial writers are disabled; complete scene redraw above is atomic.

}

struct WeatherSnapshot {
  float temperature=NAN,humidity=NAN,feelsLike=NAN,pressure=NAN,windSpeed=NAN,windDirection=NAN;
  float cloudCover=NAN,uvIndex=NAN,precipitation=NAN;
  int precipitationProbability=-1,weatherCode=-1;
};

static bool applyWeatherSnapshot(const WeatherSnapshot &v,const char *provider){
  if(isnan(v.temperature)){hubAILastWeatherError=HUB_AI_ERR_SCHEMA;return false;}
  const bool firstWeather=!weatherValid;
  const bool visibleChange=firstWeather||isnan(outdoorTempC)||isnan(outdoorHumidity)||isnan(outdoorPrecipMm)||
    changedAtTenth(v.temperature,outdoorTempC)||changedAtTenth(v.humidity,outdoorHumidity)||
    changedAtTenth(v.feelsLike,outdoorFeelsLikeC)||changedAtTenth(v.pressure,outdoorPressureHpa)||
    changedAtTenth(v.windSpeed,outdoorWindSpeedKmh)||changedAtTenth(v.windDirection,outdoorWindDirection)||
    changedAtTenth(v.cloudCover,outdoorCloudCover)||changedAtTenth(v.uvIndex,outdoorUvIndex)||
    changedAtTenth(v.precipitation,outdoorPrecipMm)||v.precipitationProbability!=outdoorPrecipProbability||v.weatherCode!=outdoorWeatherCode;
  portENTER_CRITICAL(&hubDataMux);
  outdoorTempC=v.temperature;outdoorHumidity=v.humidity;outdoorPrecipMm=v.precipitation;
  outdoorFeelsLikeC=v.feelsLike;outdoorPressureHpa=v.pressure;outdoorWindSpeedKmh=v.windSpeed;
  outdoorWindDirection=v.windDirection;outdoorCloudCover=v.cloudCover;outdoorUvIndex=v.uvIndex;
  outdoorPrecipProbability=v.precipitationProbability;outdoorWeatherCode=v.weatherCode;weatherValid=true;
  portEXIT_CRITICAL(&hubDataMux);
  setWeatherText("OK", provider);
  if(visibleChange){hubWeatherDirty=true;publishMqttState();}
  LOG_B("Weather OK via %s: %.1f C feels %.1f C, %.0f hPa, wind %.1f km/h, rain %.1f mm",
    provider,v.temperature,v.feelsLike,v.pressure,v.windSpeed,v.precipitation);
  return true;
}

static bool weatherResolveHost(const char *host, IPAddress &resolved) {
  if (WiFi.status() != WL_CONNECTED) {
    hubAILastWeatherError = HUB_AI_ERR_NO_WIFI;
    LOG_W("Weather DNS skipped: Wi-Fi disconnected");
    return false;
  }
  const uint32_t started = millis();
  // Resolve once and reuse the exact IPv4 address for the subsequent socket connect.
  // This avoids a second DNS lookup inside HTTPClient/NetworkClientSecure.
  const int ok = WiFi.hostByName(host, resolved);
  const uint32_t elapsed = millis() - started;
  if (ok == 1) {
    LOG_B("Weather DNS %s -> %s (%lu ms, RSSI=%d dBm)",
          host, resolved.toString().c_str(), (unsigned long)elapsed, WiFi.RSSI());
    return true;
  }
  hubAILastWeatherError = HUB_AI_ERR_DNS;
  LOG_ERR("Weather DNS failed for %s (%lu ms, RSSI=%d dBm)",
          host, (unsigned long)elapsed, WiFi.RSSI());
  return false;
}

static void configureWeatherHttp(WiFiClientSecure &client, HTTPClient &https, const char *agent) {
  // Arduino-ESP32 4.0.0 provides the Mozilla CA bundle in flash. Validate the
  // server certificate instead of accepting arbitrary TLS peers.
  client.useBuiltinCACertBundle();
  client.setHandshakeTimeout(5);
  client.setConnectionTimeout(5000);
  client.setTimeout(5000);
  https.setTimeout(5000);
  https.setConnectTimeout(5000);
  // Each provider owns a one-shot client. Keep reuse enabled so HTTPClient
  // preserves the socket we explicitly opened to the DNS-resolved IP below.
  https.setReuse(true);
  https.setUserAgent(agent);
}

static void configureWeatherHttp(WiFiClient &client, HTTPClient &http, const char *agent) {
  // wttr.in supports native HTTP. This path avoids TLS allocations when Matter
  // and MQTT are active and the ESP32 has no PSRAM.
  client.setConnectionTimeout(5000);
  client.setTimeout(5000);
  http.setTimeout(5000);
  http.setConnectTimeout(5000);
  // Each provider owns a one-shot client. Keep reuse enabled so HTTPClient
  // preserves the socket we explicitly opened to the DNS-resolved IP below.
  http.setReuse(true);
  http.setUserAgent(agent);
}

static bool fetchOpenMeteo(WeatherSnapshot &v) {
  hubAILastWeatherError = HUB_AI_ERR_NONE;
  const uint32_t now = millis();
  if (weatherOpenMeteoLastAttemptAt && (uint32_t)(now - weatherOpenMeteoLastAttemptAt) < 60000UL) {
    hubAILastWeatherError = HUB_AI_ERR_COOLDOWN;
    LOG_W("Open-Meteo retry cooldown active");
    return false;
  }
  weatherOpenMeteoLastAttemptAt = now;
  const char *host = "api.open-meteo.com";
  IPAddress resolved;
  if (!weatherResolveHost(host, resolved)) return false;

  WiFiClientSecure client;
  HTTPClient https;
  configureWeatherHttp(client, https, "GoodWinSmartHub/3.11.6 (+https://github.com/Serg434/Arduino; admin@goodwin.cloud)");
  String url = "https://api.open-meteo.com/v1/forecast?latitude=" + String(WEATHER_LAT, 6) +
    "&longitude=" + String(WEATHER_LON, 6) +
    "&current=temperature_2m,relative_humidity_2m,apparent_temperature,surface_pressure,wind_speed_10m,wind_direction_10m,cloud_cover,uv_index,precipitation,weather_code" +
    "&hourly=precipitation_probability,precipitation&forecast_days=1&timezone=Asia%2FYekaterinburg";
  if (!https.begin(client, url)) {
    hubAILastWeatherError = HUB_AI_ERR_TLS_BEGIN;
    LOG_ERR("Open-Meteo HTTPS begin failed");
    return false;
  }
  const uint32_t requestStarted = millis();
  if (!client.connect(resolved, 443, host, nullptr, nullptr, nullptr)) {
    hubAILastWeatherError = HUB_AI_ERR_TRANSPORT;
    LOG_ERR("Open-Meteo TLS connect failed: IP=%s elapsed=%lu ms free=%lu largest=%lu",
            resolved.toString().c_str(), (unsigned long)(millis() - requestStarted),
            (unsigned long)ESP.getFreeHeap(), (unsigned long)ESP.getMaxAllocHeap());
    https.end();
    return false;
  }
  LOG_B("Open-Meteo TLS connected: IP=%s free=%lu largest=%lu", resolved.toString().c_str(),
        (unsigned long)ESP.getFreeHeap(), (unsigned long)ESP.getMaxAllocHeap());
  const int code = https.GET();
  if (code != HTTP_CODE_OK) {
    hubAILastWeatherError = code < 0 ? HUB_AI_ERR_TRANSPORT : HUB_AI_ERR_HTTP;
    LOG_ERR("Open-Meteo HTTP/TLS failed: code=%d (%s), elapsed=%lu ms, DNS=%s, RSSI=%d dBm",
            code, https.errorToString(code).c_str(), (unsigned long)(millis() - requestStarted),
            resolved.toString().c_str(), WiFi.RSSI());
    https.end();
    return false;
  }

  JsonDocument filter;
  filter["current"]["temperature_2m"] = true;
  filter["current"]["relative_humidity_2m"] = true;
  filter["current"]["apparent_temperature"] = true;
  filter["current"]["surface_pressure"] = true;
  filter["current"]["wind_speed_10m"] = true;
  filter["current"]["wind_direction_10m"] = true;
  filter["current"]["cloud_cover"] = true;
  filter["current"]["uv_index"] = true;
  filter["current"]["precipitation"] = true;
  filter["current"]["weather_code"] = true;
  filter["current"]["time"] = true;
  filter["hourly"]["time"][0] = true;
  filter["hourly"]["precipitation_probability"][0] = true;
  filter["hourly"]["precipitation"][0] = true;
  JsonDocument doc;
  DeserializationError err = deserializeJson(doc, https.getStream(), DeserializationOption::Filter(filter));
  https.end();
  if (err) {
    hubAILastWeatherError = HUB_AI_ERR_JSON;
    LOG_ERR("Open-Meteo JSON parse failed: %s, overflowed=%u", err.c_str(), (unsigned)doc.overflowed());
    return false;
  }
  if (doc.overflowed()) {
    hubAILastWeatherError = HUB_AI_ERR_JSON;
    LOG_ERR("Open-Meteo JSON document overflow");
    return false;
  }

  JsonObject cur = doc["current"];
  v.temperature = cur["temperature_2m"] | NAN;
  v.humidity = cur["relative_humidity_2m"] | NAN;
  v.feelsLike = cur["apparent_temperature"] | NAN;
  v.pressure = cur["surface_pressure"] | NAN;
  v.windSpeed = cur["wind_speed_10m"] | NAN;
  v.windDirection = cur["wind_direction_10m"] | NAN;
  v.cloudCover = cur["cloud_cover"] | NAN;
  v.uvIndex = cur["uv_index"] | NAN;
  v.precipitation = cur["precipitation"] | 0.0f;
  v.weatherCode = cur["weather_code"] | -1;
  const char *currentTime = cur["time"] | "";
  JsonArray times = doc["hourly"]["time"].as<JsonArray>();
  JsonArray probs = doc["hourly"]["precipitation_probability"].as<JsonArray>();
  JsonArray rain = doc["hourly"]["precipitation"].as<JsonArray>();
  for (size_t i = 0; i < times.size(); ++i) {
    const char *candidate = times[i] | "";
    if (strlen(currentTime) >= 13 && strncmp(candidate, currentTime, 13) == 0) {
      if (i < probs.size()) v.precipitationProbability = probs[i] | -1;
      if (i < rain.size()) v.precipitation = rain[i] | v.precipitation;
      break;
    }
  }
  LOG_B("Open-Meteo response parsed in %lu ms", (unsigned long)(millis() - requestStarted));
  if (isnan(v.temperature)) hubAILastWeatherError = HUB_AI_ERR_SCHEMA;
  return !isnan(v.temperature);
}

static bool fetchWttr(WeatherSnapshot &v) {
  hubAILastWeatherError = HUB_AI_ERR_NONE;
  const uint32_t now = millis();
  if (weatherWttrLastAttemptAt && (uint32_t)(now - weatherWttrLastAttemptAt) < WEATHER_WTTR_COOLDOWN_MS) {
    hubAILastWeatherError = HUB_AI_ERR_COOLDOWN;
    LOG_W("wttr.in cooldown active; skipping repeated request");
    return false;
  }
  weatherWttrLastAttemptAt = now;
  const char *host = "wttr.in";
  IPAddress resolved;
  if (!weatherResolveHost(host, resolved)) return false;

  WiFiClient client;
  HTTPClient http;
  configureWeatherHttp(client, http,
    "GoodWinSmartHub/3.11.6 (+https://github.com/Serg434/Arduino; admin@goodwin.cloud)");
  String url = "http://wttr.in/" + String(WEATHER_LAT, 4) + "," + String(WEATHER_LON, 4) + "?format=j1";
  if (!http.begin(client, url)) {
    hubAILastWeatherError = HUB_AI_ERR_TRANSPORT;
    LOG_ERR("wttr.in HTTP begin failed");
    return false;
  }
  const uint32_t requestStarted = millis();
  if (!client.connect(resolved, 80)) {
    hubAILastWeatherError = HUB_AI_ERR_TRANSPORT;
    LOG_ERR("wttr.in TCP connect failed: IP=%s elapsed=%lu ms free=%lu largest=%lu",
            resolved.toString().c_str(), (unsigned long)(millis() - requestStarted),
            (unsigned long)ESP.getFreeHeap(), (unsigned long)ESP.getMaxAllocHeap());
    http.end();
    return false;
  }
  LOG_B("wttr.in TCP connected: IP=%s free=%lu largest=%lu", resolved.toString().c_str(),
        (unsigned long)ESP.getFreeHeap(), (unsigned long)ESP.getMaxAllocHeap());
  const int code = http.GET();
  if (code != HTTP_CODE_OK) {
    hubAILastWeatherError = code < 0 ? HUB_AI_ERR_TRANSPORT : HUB_AI_ERR_HTTP;
    LOG_ERR("wttr.in HTTP failed: code=%d (%s), elapsed=%lu ms, DNS=%s, RSSI=%d dBm",
            code, http.errorToString(code).c_str(), (unsigned long)(millis() - requestStarted),
            resolved.toString().c_str(), WiFi.RSSI());
    http.end();
    return false;
  }

  JsonDocument filter;
  filter["current_condition"][0]["temp_C"] = true;
  filter["current_condition"][0]["FeelsLikeC"] = true;
  filter["current_condition"][0]["humidity"] = true;
  filter["current_condition"][0]["pressure"] = true;
  filter["current_condition"][0]["windspeedKmph"] = true;
  filter["current_condition"][0]["winddirDegree"] = true;
  filter["current_condition"][0]["cloudcover"] = true;
  filter["current_condition"][0]["uvIndex"] = true;
  filter["current_condition"][0]["precipMM"] = true;
  filter["current_condition"][0]["weatherCode"] = true;
  JsonDocument doc;
  DeserializationError err = deserializeJson(doc, http.getStream(), DeserializationOption::Filter(filter));
  http.end();
  if (err || doc.overflowed()) {
    hubAILastWeatherError = HUB_AI_ERR_JSON;
    LOG_ERR("wttr.in JSON parse failed: %s, overflowed=%u",
            err ? err.c_str() : "document allocation failed", (unsigned)doc.overflowed());
    return false;
  }
  JsonObject cur = doc["current_condition"][0];
  v.temperature = cur["temp_C"] | NAN;
  v.feelsLike = cur["FeelsLikeC"] | NAN;
  v.humidity = cur["humidity"] | NAN;
  v.pressure = cur["pressure"] | NAN;
  v.windSpeed = cur["windspeedKmph"] | NAN;
  v.windDirection = cur["winddirDegree"] | NAN;
  v.cloudCover = cur["cloudcover"] | NAN;
  v.uvIndex = cur["uvIndex"] | NAN;
  v.precipitation = cur["precipMM"] | 0.0f;
  v.precipitationProbability = -1;
  v.weatherCode = cur["weatherCode"] | -1;
  LOG_B("wttr.in HTTP response parsed in %lu ms", (unsigned long)(millis() - requestStarted));
  if (isnan(v.temperature)) hubAILastWeatherError = HUB_AI_ERR_SCHEMA;
  return !isnan(v.temperature);
}

static bool fetchMetNo(WeatherSnapshot &v) {
  hubAILastWeatherError = HUB_AI_ERR_NONE;
  const uint32_t now = millis();
  if (weatherMetNoLastAttemptAt && (uint32_t)(now - weatherMetNoLastAttemptAt) < WEATHER_METNO_COOLDOWN_MS) {
    hubAILastWeatherError = HUB_AI_ERR_COOLDOWN;
    LOG_W("MET Norway cooldown active (30 min policy/cache interval); skipping request");
    return false;
  }
  weatherMetNoLastAttemptAt = now;
  const char *host = "api.met.no";
  IPAddress resolved;
  if (!weatherResolveHost(host, resolved)) return false;

  WiFiClientSecure client;
  HTTPClient https;
  // MET Norway requires a unique identifying User-Agent. The project URL is the identifier.
  configureWeatherHttp(client, https, "GoodWinSmartHub/3.11.6 (+https://github.com/Serg434/Arduino; admin@goodwin.cloud)");
  const char *responseHeaders[] = { "X-ErrorClass" };
  https.collectHeaders(responseHeaders, 1);
  String url = "https://api.met.no/weatherapi/locationforecast/2.0/compact?lat=" +
    String(WEATHER_LAT, 4) + "&lon=" + String(WEATHER_LON, 4);
  if (!https.begin(client, url)) {
    hubAILastWeatherError = HUB_AI_ERR_TLS_BEGIN;
    LOG_ERR("MET Norway HTTPS begin failed");
    return false;
  }
  const uint32_t requestStarted = millis();
  if (!client.connect(resolved, 443, host, nullptr, nullptr, nullptr)) {
    hubAILastWeatherError = HUB_AI_ERR_TRANSPORT;
    LOG_ERR("MET Norway TLS connect failed: IP=%s elapsed=%lu ms free=%lu largest=%lu",
            resolved.toString().c_str(), (unsigned long)(millis() - requestStarted),
            (unsigned long)ESP.getFreeHeap(), (unsigned long)ESP.getMaxAllocHeap());
    https.end();
    return false;
  }
  LOG_B("MET Norway TLS connected: IP=%s free=%lu largest=%lu", resolved.toString().c_str(),
        (unsigned long)ESP.getFreeHeap(), (unsigned long)ESP.getMaxAllocHeap());
  const int code = https.GET();
  if (code != HTTP_CODE_OK) {
    hubAILastWeatherError = code < 0 ? HUB_AI_ERR_TRANSPORT : HUB_AI_ERR_HTTP;
    const String errorClass = https.header("X-ErrorClass");
    LOG_ERR("MET Norway HTTP/TLS failed: code=%d (%s), class=%s, elapsed=%lu ms, DNS=%s, RSSI=%d dBm",
            code, https.errorToString(code).c_str(), errorClass.c_str(),
            (unsigned long)(millis() - requestStarted), resolved.toString().c_str(), WiFi.RSSI());
    https.end();
    return false;
  }

  JsonDocument filter;
  JsonObject details = filter["properties"]["timeseries"][0]["data"]["instant"]["details"].to<JsonObject>();
  details["air_temperature"] = true;
  details["relative_humidity"] = true;
  details["air_pressure_at_sea_level"] = true;
  details["wind_speed"] = true;
  details["wind_from_direction"] = true;
  details["cloud_area_fraction"] = true;
  details["ultraviolet_index_clear_sky"] = true;
  filter["properties"]["timeseries"][0]["data"]["next_1_hours"]["details"]["precipitation_amount"] = true;
  JsonDocument doc;
  DeserializationError err = deserializeJson(doc, https.getStream(), DeserializationOption::Filter(filter));
  https.end();
  if (err) {
    hubAILastWeatherError = HUB_AI_ERR_JSON;
    LOG_ERR("MET Norway JSON parse failed: %s, overflowed=%u", err.c_str(), (unsigned)doc.overflowed());
    return false;
  }
  JsonObject point = doc["properties"]["timeseries"][0]["data"];
  JsonObject d = point["instant"]["details"];
  v.temperature = d["air_temperature"] | NAN;
  v.humidity = d["relative_humidity"] | NAN;
  v.pressure = d["air_pressure_at_sea_level"] | NAN;
  v.windSpeed = d["wind_speed"] | NAN;
  v.windDirection = d["wind_from_direction"] | NAN;
  v.cloudCover = d["cloud_area_fraction"] | NAN;
  v.uvIndex = d["ultraviolet_index_clear_sky"] | NAN;
  v.precipitation = point["next_1_hours"]["details"]["precipitation_amount"] | 0.0f;
  v.feelsLike = NAN;
  v.precipitationProbability = -1;
  v.weatherCode = -1;
  LOG_B("MET Norway response parsed in %lu ms", (unsigned long)(millis() - requestStarted));
  if (isnan(v.temperature)) hubAILastWeatherError = HUB_AI_ERR_SCHEMA;
  return !isnan(v.temperature);
}


// ---------------- On-device adaptive intelligence ----------------
// No cloud inference, remote agent, PC process or server dependency.
// The policy learns which weather provider is reliable on THIS device and
// maintains an online statistical baseline for its local climate sensor.
static void hubAILoadMemory() {
  Preferences p;
  if (!p.begin("hubai", true)) return;
  hubAIEvents = p.getUInt("events", 0);
  hubAIAnomalyCount = p.getUInt("anoms", 0);
  hubAISensorSamples = p.getUShort("samples", 0);
  hubAITempMean = p.getFloat("tmean", NAN);
  hubAIHumidityMean = p.getFloat("hmean", NAN);
  hubAITempVariance = p.getFloat("tvar", 1.0f);
  hubAIHumidityVariance = p.getFloat("hvar", 16.0f);
  for (uint8_t i = 0; i < 3; ++i) {
    char key[8];
    snprintf(key, sizeof(key), "ok%u", i); hubAIProvider[i].success = p.getUShort(key, 0);
    snprintf(key, sizeof(key), "bad%u", i); hubAIProvider[i].failure = p.getUShort(key, 0);
    snprintf(key, sizeof(key), "lat%u", i); hubAIProvider[i].avgLatencyMs = p.getUInt(key, 0);
    snprintf(key, sizeof(key), "st%u", i); hubAIProvider[i].failureStreak = p.getUChar(key, 0);
    snprintf(key, sizeof(key), "err%u", i); hubAIProvider[i].lastErrorClass = p.getUChar(key, 0);
  }
  p.end();
  LOG_B("LOCAL AI memory loaded: events=%lu anomalies=%lu climateSamples=%u providers=%u/%u/%u",
        (unsigned long)hubAIEvents, (unsigned long)hubAIAnomalyCount, hubAISensorSamples,
        hubAIProvider[0].success, hubAIProvider[1].success, hubAIProvider[2].success);
}

static void hubAISaveMemory(bool force = false) {
  const uint32_t now = millis();
  // Serialize scheduling across the sensor and weather tasks without
  // holding a lock during NVS/Flash operations.
  bool mayPersist = true;
  portENTER_CRITICAL(&hubAIPersistMux);
  if (!force && (uint32_t)(now - hubAILastPersistAt) < 10UL * 60UL * 1000UL) {
    mayPersist = false;
  } else if (!force && hubAILastPersistAttemptAt &&
             (uint32_t)(now - hubAILastPersistAttemptAt) < NVS_RETRY_INTERVAL_MS) {
    mayPersist = false;
  } else {
    hubAILastPersistAttemptAt = now;
  }
  if (force) hubAILastPersistAttemptAt = now;
  portEXIT_CRITICAL(&hubAIPersistMux);
  if (!mayPersist) return;

  // The climate model is updated by the main task while weather learning runs
  // in its worker. Copy a coherent snapshot quickly; never hold the spinlock
  // while writing Flash.
  uint32_t events, anomalies;
  uint16_t samples;
  float tempMean, humidityMean, tempVariance, humidityVariance;
  HubAIProviderMemory providers[3];
  portENTER_CRITICAL(&hubDataMux);
  events = hubAIEvents;
  anomalies = hubAIAnomalyCount;
  samples = hubAISensorSamples;
  tempMean = hubAITempMean;
  humidityMean = hubAIHumidityMean;
  tempVariance = hubAITempVariance;
  humidityVariance = hubAIHumidityVariance;
  for (uint8_t i = 0; i < 3; ++i) providers[i] = hubAIProvider[i];
  portEXIT_CRITICAL(&hubDataMux);

  Preferences p;
  if (!p.begin("hubai", false)) {
    LOG_ERR("LOCAL AI NVS namespace unavailable; learning remains in RAM");
    return;
  }
  bool ok = true;
  if (p.getUInt("events", 0xFFFFFFFFUL) != events) ok = (p.putUInt("events", events) == 4) && ok;
  if (p.getUInt("anoms", 0xFFFFFFFFUL) != anomalies) ok = (p.putUInt("anoms", anomalies) == 4) && ok;
  if (p.getUShort("samples", 0xFFFF) != samples) ok = (p.putUShort("samples", samples) == 2) && ok;
  if (isfinite(tempMean) && (!isfinite(p.getFloat("tmean", NAN)) ||
      fabsf(p.getFloat("tmean", NAN) - tempMean) > 0.0001f))
    ok = (p.putFloat("tmean", tempMean) == 4) && ok;
  if (isfinite(humidityMean) && (!isfinite(p.getFloat("hmean", NAN)) ||
      fabsf(p.getFloat("hmean", NAN) - humidityMean) > 0.0001f))
    ok = (p.putFloat("hmean", humidityMean) == 4) && ok;
  const float storedTempVariance = p.getFloat("tvar", NAN);
  const float storedHumidityVariance = p.getFloat("hvar", NAN);
  if (!isfinite(storedTempVariance) || fabsf(storedTempVariance - tempVariance) > 0.0001f)
    ok = (p.putFloat("tvar", tempVariance) == 4) && ok;
  if (!isfinite(storedHumidityVariance) || fabsf(storedHumidityVariance - humidityVariance) > 0.0001f)
    ok = (p.putFloat("hvar", humidityVariance) == 4) && ok;
  for (uint8_t i = 0; i < 3; ++i) {
    char key[8];
    snprintf(key, sizeof(key), "ok%u", i);
    if (p.getUShort(key, 0xFFFF) != providers[i].success) ok = (p.putUShort(key, providers[i].success) == 2) && ok;
    snprintf(key, sizeof(key), "bad%u", i);
    if (p.getUShort(key, 0xFFFF) != providers[i].failure) ok = (p.putUShort(key, providers[i].failure) == 2) && ok;
    snprintf(key, sizeof(key), "lat%u", i);
    if (p.getUInt(key, 0xFFFFFFFFUL) != providers[i].avgLatencyMs) ok = (p.putUInt(key, providers[i].avgLatencyMs) == 4) && ok;
    snprintf(key, sizeof(key), "st%u", i);
    if (p.getUChar(key, 0xFF) != providers[i].failureStreak) ok = (p.putUChar(key, providers[i].failureStreak) == 1) && ok;
    snprintf(key, sizeof(key), "err%u", i);
    if (p.getUChar(key, 0xFF) != providers[i].lastErrorClass) ok = (p.putUChar(key, providers[i].lastErrorClass) == 1) && ok;
  }
  p.end();
  if (ok) {
    portENTER_CRITICAL(&hubAIPersistMux);
    hubAILastPersistAt = now;
    portEXIT_CRITICAL(&hubAIPersistMux);
  } else {
    LOG_ERR("LOCAL AI NVS write incomplete; retry will occur after backoff");
  }
}

static void hubAIObserveClimate(float temperature,float humidity){
  if(!isfinite(temperature)||!isfinite(humidity)||temperature < -40.0f||temperature>80.0f||humidity<0.0f||humidity>100.0f){
    portENTER_CRITICAL(&hubDataMux);hubAIAnomalyMask|=0x01;++hubAIAnomalyCount;portEXIT_CRITICAL(&hubDataMux);
    LOG_W("LOCAL AI sensor anomaly: implausible sample T=%.1f RH=%.1f",temperature,humidity);return;
  }
  bool anomaly=false;uint8_t flags=0;float dt=0,dh=0;portENTER_CRITICAL(&hubDataMux);
  if(isnan(hubAITempMean)||isnan(hubAIHumidityMean)||hubAISensorSamples<4){
    if(isnan(hubAITempMean))hubAITempMean=temperature;if(isnan(hubAIHumidityMean))hubAIHumidityMean=humidity;
    hubAITempMean+=0.25f*(temperature-hubAITempMean);hubAIHumidityMean+=0.25f*(humidity-hubAIHumidityMean);
    ++hubAISensorSamples;portEXIT_CRITICAL(&hubDataMux);return;
  }
  dt=temperature-hubAITempMean;dh=humidity-hubAIHumidityMean;
  const float tl=max(4.0f,4.5f*sqrtf(max(0.05f,hubAITempVariance))),hl=max(18.0f,4.5f*sqrtf(max(1.0f,hubAIHumidityVariance)));
  if(fabsf(dt)>tl)flags|=0x02;if(fabsf(dh)>hl)flags|=0x04;hubAIAnomalyMask=flags;
  if(flags){++hubAIAnomalyCount;anomaly=true;}else{
    hubAITempMean+=0.08f*dt;hubAIHumidityMean+=0.08f*dh;hubAITempVariance=0.92f*hubAITempVariance+0.08f*dt*(temperature-hubAITempMean);
    hubAIHumidityVariance=0.92f*hubAIHumidityVariance+0.08f*dh*(humidity-hubAIHumidityMean);
    if(hubAITempVariance<0.05f)hubAITempVariance=0.05f;if(hubAIHumidityVariance<1.0f)hubAIHumidityVariance=1.0f;
  }
  if(hubAISensorSamples<65535)++hubAISensorSamples;portEXIT_CRITICAL(&hubDataMux);
  if(anomaly)LOG_W("LOCAL AI climate anomaly flags=0x%02X deltaT=%.1f deltaRH=%.1f",flags,dt,dh);hubAISaveMemory(false);
}

static bool hubAIProviderCoolingDown(uint8_t id, uint32_t now) {
  if (id == 0) return weatherOpenMeteoLastAttemptAt && (uint32_t)(now - weatherOpenMeteoLastAttemptAt) < 60000UL;
  if (id == 1) return weatherWttrLastAttemptAt && (uint32_t)(now - weatherWttrLastAttemptAt) < WEATHER_WTTR_COOLDOWN_MS;
  if (id == 2) return weatherMetNoLastAttemptAt && (uint32_t)(now - weatherMetNoLastAttemptAt) < WEATHER_METNO_COOLDOWN_MS;
  return true;
}

static uint8_t hubAIChooseWeatherProvider(uint8_t attemptedMask) {
  uint32_t total = 0;
  for (uint8_t i = 0; i < 3; ++i) total += hubAIProvider[i].success + hubAIProvider[i].failure;
  const uint32_t now = millis();
  float bestScore = -1000.0f;
  uint8_t best = 255;
  for (uint8_t i = 0; i < 3; ++i) {
    if ((attemptedMask & (1U << i)) || hubAIProviderCoolingDown(i, now)) continue;
    const HubAIProviderMemory &m = hubAIProvider[i];
    const uint32_t n = (uint32_t)m.success + m.failure;
    const float reliability = (m.success + 1.0f) / (n + 2.0f);
    const float exploration = 0.42f * sqrtf(logf(total + 2.0f) / (n + 1.0f));
    const float latencyPenalty = m.avgLatencyMs ? min(0.22f, m.avgLatencyMs / 60000.0f) : 0.0f;
    const float streakPenalty = min(0.45f, m.failureStreak * 0.09f);
    const float errorPenalty = (m.lastErrorClass == HUB_AI_ERR_HTTP || m.lastErrorClass == HUB_AI_ERR_JSON || m.lastErrorClass == HUB_AI_ERR_SCHEMA) ? 0.12f : 0.0f;
    const float score = reliability + exploration - latencyPenalty - streakPenalty - errorPenalty;
    if (score > bestScore) { bestScore = score; best = i; }
  }
  return best;
}

static void hubAIRecordWeather(uint8_t id,bool success,uint32_t latencyMs){
  if(id>=3)return;uint8_t errorClass;uint16_t okCount,failCount;portENTER_CRITICAL(&hubDataMux);HubAIProviderMemory &m=hubAIProvider[id];
  if(success){if(m.success<65000)++m.success;m.failureStreak=0;m.lastSuccessAt=millis();m.lastErrorClass=HUB_AI_ERR_NONE;}
  else{if(m.failure<65000)++m.failure;if(m.failureStreak<10)++m.failureStreak;m.lastErrorClass=hubAILastWeatherError;}
  m.avgLatencyMs=m.avgLatencyMs?(m.avgLatencyMs*7UL+latencyMs)/8UL:latencyMs;++hubAIEvents;
  errorClass=m.lastErrorClass;okCount=m.success;failCount=m.failure;portEXIT_CRITICAL(&hubDataMux);
  LOG_B("LOCAL AI weather learning: provider=%u result=%s errorClass=%u latency=%lu ms ok=%u fail=%u",id,success?"SUCCESS":"FAIL",errorClass,(unsigned long)latencyMs,okCount,failCount);
  hubAISaveMemory(false);
}

static constexpr uint32_t WEATHER_BOOT_GRACE_MS = 60000UL;
// Full Matter+MQTT mode has roughly 37 KB free heap. Keep the low-memory path
// HTTP-only; TLS is allowed only when a large, explicit heap reserve exists.
static constexpr uint32_t WEATHER_HTTP_MIN_FREE_HEAP = 24000UL;
static constexpr uint32_t WEATHER_HTTP_MIN_LARGEST_BLOCK = 12000UL;
static constexpr uint32_t WEATHER_TLS_MIN_FREE_HEAP = 100000UL;
static constexpr uint32_t WEATHER_TLS_MIN_LARGEST_BLOCK = 45000UL;
static constexpr uint32_t WEATHER_TASK_CREATE_MIN_FREE_HEAP = 36000UL;
static constexpr uint32_t WEATHER_TASK_CREATE_MIN_LARGEST_BLOCK = 16000UL;

void weatherTask(void *parameter) {
  (void)parameter;
  LOG_B("Weather worker started after startup grace");
  static const char *providerNames[3] = {"Open-Meteo", "wttr.in", "MET Norway"};

  for (;;) {
    uint32_t nextDelay = WEATHER_INTERVAL_MS;
    if (WiFi.status() != WL_CONNECTED) {
      setWeatherText("Нет Wi-Fi", "—");
      nextDelay = 60000UL;
    } else {
      const uint32_t freeHeap = ESP.getFreeHeap();
      const uint32_t largestBlock = ESP.getMaxAllocHeap();
      const bool canUseHttp = freeHeap >= WEATHER_HTTP_MIN_FREE_HEAP &&
                              largestBlock >= WEATHER_HTTP_MIN_LARGEST_BLOCK;
      const bool canUseTls = freeHeap >= WEATHER_TLS_MIN_FREE_HEAP &&
                             largestBlock >= WEATHER_TLS_MIN_LARGEST_BLOCK;

      if (!canUseHttp) {
        setWeatherText("Ожидание свободной памяти", "—");
        LOG_W("Weather deferred: free=%lu largest=%lu; HTTP requires %lu/%lu",
              (unsigned long)freeHeap, (unsigned long)largestBlock,
              (unsigned long)WEATHER_HTTP_MIN_FREE_HEAP,
              (unsigned long)WEATHER_HTTP_MIN_LARGEST_BLOCK);
        nextDelay = 60000UL;
      } else {
        const uint8_t mode = weatherSourceMode;
        bool ok = false;
        WeatherSnapshot snapshot;
        uint8_t id = 255;

        if (mode == 0) {
          // In low-memory full-feature mode, select the native-HTTP provider.
          // HTTPS providers are considered only when the heap reserve is safe.
          id = canUseTls ? hubAIChooseWeatherProvider(0) :
               (hubAIProviderCoolingDown(1, millis()) ? 255 : 1);
          if (!canUseTls) {
            LOG_B("Weather low-memory profile: wttr.in HTTP only; Matter/MQTT remain enabled");
          }
        } else {
          id = (uint8_t)(mode - 1);
        }

        if (id < 3 && (id == 1 || canUseTls)) {
          setWeatherText(mode == 0 ? "LOCAL AI" : "Источник", providerNames[id]);
          const uint32_t started = millis();
          const bool fetched = id == 0 ? fetchOpenMeteo(snapshot) :
                              (id == 1 ? fetchWttr(snapshot) : fetchMetNo(snapshot));
          if (!fetched && hubAILastWeatherError == HUB_AI_ERR_COOLDOWN) {
            const uint32_t lastAttempt = id == 0 ? weatherOpenMeteoLastAttemptAt :
                                         (id == 1 ? weatherWttrLastAttemptAt : weatherMetNoLastAttemptAt);
            const uint32_t cooldown = id == 0 ? 60000UL :
                                      (id == 1 ? WEATHER_WTTR_COOLDOWN_MS : WEATHER_METNO_COOLDOWN_MS);
            const uint32_t elapsed = (uint32_t)(millis() - lastAttempt);
            nextDelay = elapsed < cooldown ? cooldown - elapsed : 60000UL;
            setWeatherText("Источник на паузе", providerNames[id]);
            LOG_W("Weather provider %s cooldown: retry in %lu ms; failure counter unchanged",
                  providerNames[id], (unsigned long)nextDelay);
          } else {
            ok = fetched && applyWeatherSnapshot(snapshot, providerNames[id]);
            hubAIRecordWeather(id, ok, millis() - started);
            if (!ok) {
              LOG_W("Weather provider %s failed; fallback will be evaluated on the next cycle",
                    providerNames[id]);
            }
          }
        } else if (id < 3) {
          setWeatherText("Ожидание памяти для HTTPS", providerNames[id]);
          LOG_W("Weather provider %s deferred: TLS reserve not met; free=%lu largest=%lu required=%lu/%lu",
                providerNames[id], (unsigned long)freeHeap, (unsigned long)largestBlock,
                (unsigned long)WEATHER_TLS_MIN_FREE_HEAP,
                (unsigned long)WEATHER_TLS_MIN_LARGEST_BLOCK);
          nextDelay = 60000UL;
        } else {
          setWeatherText("Ожидание резервного источника", "LOCAL AI");
          LOG_W("LOCAL AI: all eligible weather providers are in cooldown or lack TLS memory reserve");
          if (!canUseTls && weatherWttrLastAttemptAt) {
            const uint32_t elapsed = (uint32_t)(millis() - weatherWttrLastAttemptAt);
            nextDelay = elapsed < WEATHER_WTTR_COOLDOWN_MS ?
                        WEATHER_WTTR_COOLDOWN_MS - elapsed : 60000UL;
          } else {
            nextDelay = 60000UL;
          }
        }

        if (ok) {
          nextDelay = WEATHER_INTERVAL_MS;
        } else if (nextDelay == WEATHER_INTERVAL_MS) {
          setWeatherText("Нет данных · LOCAL AI ищет резерв");
          nextDelay = 60000UL;
          LOG_ERR("LOCAL AI weather cycle failed; mode=%u", mode);
        }
      }
    }

    // Web request interrupts the wait and starts the next refresh immediately.
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(nextDelay));
  }
}

void startWeatherTask() {
  if (weatherTaskHandle || weatherTaskNotBeforeAt) return;
  // Do not reserve an 8 KB task stack while Matter is establishing sessions.
  weatherTaskNotBeforeAt = millis() + WEATHER_BOOT_GRACE_MS;
  LOG_B("Weather worker scheduled in %lu ms; task stack allocation deferred",
        (unsigned long)WEATHER_BOOT_GRACE_MS);
}

static void serviceWeatherTaskStartup() {
  if (weatherTaskHandle || !weatherTaskNotBeforeAt) return;
  if ((int32_t)(millis() - weatherTaskNotBeforeAt) < 0) return;

  const uint32_t freeHeap = ESP.getFreeHeap();
  const uint32_t largestBlock = ESP.getMaxAllocHeap();
  if (WiFi.status() != WL_CONNECTED ||
      freeHeap < WEATHER_TASK_CREATE_MIN_FREE_HEAP ||
      largestBlock < WEATHER_TASK_CREATE_MIN_LARGEST_BLOCK) {
    static uint32_t lastDeferredLogAt = 0;
    if (!lastDeferredLogAt || (uint32_t)(millis() - lastDeferredLogAt) >= 30000UL) {
      lastDeferredLogAt = millis();
      LOG_W("Weather task creation deferred: WiFi=%u free=%lu largest=%lu required=%lu/%lu",
            WiFi.status() == WL_CONNECTED ? 1U : 0U,
            (unsigned long)freeHeap, (unsigned long)largestBlock,
            (unsigned long)WEATHER_TASK_CREATE_MIN_FREE_HEAP, (unsigned long)WEATHER_TASK_CREATE_MIN_LARGEST_BLOCK);
    }
    weatherTaskNotBeforeAt = millis() + 30000UL;
    return;
  }

  const BaseType_t created = xTaskCreatePinnedToCore(weatherTask, "hubWeather", 7168, nullptr, 1, &weatherTaskHandle, 0);
  if (created != pdPASS) {
    weatherTaskHandle = nullptr;
    weatherTaskNotBeforeAt = millis() + 30000UL;
    setWeatherText("Ошибка задачи погоды");
    LOG_ERR("Cannot create weather task; retry in 30 seconds");
    return;
  }
  weatherTaskNotBeforeAt = 0;
  LOG_B("Weather task created after memory check: free=%lu largest=%lu",
        (unsigned long)ESP.getFreeHeap(), (unsigned long)ESP.getMaxAllocHeap());
}

void handleHubSaverStart(){
  bool enabled;uint8_t saver;portENTER_CRITICAL(&hubDataMux);enabled=hubDisplayEnabled;saver=hubSaverId;portEXIT_CRITICAL(&hubDataMux);
  if(!enabled){server.send(409,"application/json; charset=utf-8","{\"ok\":false,\"message\":\"Дисплей выключен\"}");return;}
  if(!saver){server.send(409,"application/json; charset=utf-8","{\"ok\":false,\"message\":\"Сначала выберите заставку\"}");return;}
  HubWebCommand c={};c.type=HUB_WEB_CMD_SAVER_START;bool q=queueHubWebCommand(c);
  server.send(q?202:503,"application/json; charset=utf-8",q?"{\"ok\":true,\"queued\":true}":"{\"ok\":false,\"message\":\"Очередь команд занята\"}");
}

void handleHubConfig(){
  if(server.method()==HTTP_POST){
    HubWebCommand c={};c.type=HUB_WEB_CMD_CONFIG;
    if(server.hasArg("layout")){int v=server.arg("layout").toInt();c.configMask|=HUB_WEB_CFG_LAYOUT;c.layout=(v>=0&&v<HUB_LAYOUT_COUNT)?v:255;}
    if(server.hasArg("saver")){int v=server.arg("saver").toInt();c.configMask|=HUB_WEB_CFG_SAVER;c.saver=(v>=0&&v<HUB_SAVER_COUNT)?v:255;}
    if(server.hasArg("saverIdle")){int v=server.arg("saverIdle").toInt();c.configMask|=HUB_WEB_CFG_IDLE;c.saverIdle=(uint16_t)(v==0?0:constrain(v,10,3600));}
    if(server.hasArg("orientation")){int v=server.arg("orientation").toInt();c.configMask|=HUB_WEB_CFG_ORIENTATION;c.orientation=(v>=0&&v<=3)?v:255;}
    if(server.hasArg("display")){c.configMask|=HUB_WEB_CFG_DISPLAY;c.display=server.arg("display")!="0";}
    if(server.hasArg("testFps")){c.configMask|=HUB_WEB_CFG_TEST_FPS;c.testFps=(uint8_t)constrain(server.arg("testFps").toInt(),1,60);}
    if(server.hasArg("brightness")){c.configMask|=HUB_WEB_CFG_BRIGHTNESS;c.brightness=(uint8_t)constrain(server.arg("brightness").toInt(),1,100);}
    if(!queueHubWebCommand(c)){server.send(503,"application/json; charset=utf-8","{\"ok\":false,\"message\":\"Очередь команд занята\"}");return;}
    server.send(202,"application/json; charset=utf-8","{\"ok\":true,\"queued\":true}");return;
  }
  uint8_t layout,saver,orientation,display,brightness,testFps;uint16_t idle;
  portENTER_CRITICAL(&hubDataMux);layout=hubLayoutId;saver=hubSaverId;orientation=hubOrientation;display=hubDisplayEnabled?1:0;
  brightness=displayBrightnessPercent;testFps=hubTestFpsTarget;idle=hubSaverIdleSeconds;portEXIT_CRITICAL(&hubDataMux);
  String json="{\"layout\":"+String(layout)+",\"layoutName\":\""+jsonEscape(String(HUB_LAYOUT_NAMES[layout]))+
    "\",\"saver\":"+String(saver)+",\"orientation\":"+String(orientation)+",\"display\":"+String(display?"true":"false")+
    ",\"brightness\":"+String(brightness)+",\"testFps\":"+String(testFps)+",\"saverIdle\":"+String(idle);
  json+=",\"layouts\":[";
  for(uint8_t i=0;i<HUB_LAYOUT_COUNT;++i){if(i)json+=',';json+="{\"id\":"+String(i)+",\"name\":\""+jsonEscape(String(HUB_LAYOUT_NAMES[i]))+"\"}";}
  json+="],\"savers\":[";
  for(uint8_t i=0;i<HUB_SAVER_COUNT;++i){if(i)json+=',';json+="{\"id\":"+String(i)+",\"name\":\""+jsonEscape(String(HUB_SAVER_NAMES[i]))+"\"}";}
  json+="]}";server.send(200,"application/json; charset=utf-8",json);
}
void handleWeatherRefresh() {
  if (!weatherTaskHandle) { server.send(503, "application/json", "{\"ok\":false,\"message\":\"Задача погоды не запущена\"}"); return; }
  xTaskNotifyGive(weatherTaskHandle);
  server.send(202, "application/json; charset=utf-8", "{\"ok\":true,\"message\":\"Запрос поставлен в очередь\"}");
}

void handleWeatherSource(){
  if(!server.hasArg("source")){server.send(400,"application/json","{\"ok\":false,\"message\":\"Не указан источник\"}");return;}
  int mode=server.arg("source").toInt();if(mode<0||mode>3){server.send(400,"application/json","{\"ok\":false,\"message\":\"Недопустимый источник\"}");return;}
  HubWebCommand c={};c.type=HUB_WEB_CMD_WEATHER_SOURCE;c.value=mode;
  if(!queueHubWebCommand(c)){server.send(503,"application/json","{\"ok\":false,\"message\":\"Очередь команд занята\"}");return;}
  static const char *names[]={"Авто","Open-Meteo","wttr.in","MET Norway"};
  String json="{\"ok\":true,\"queued\":true,\"message\":\"Источник: "+String(names[mode])+" · обновление…\"}";
  server.send(202,"application/json; charset=utf-8",json);
}

void handleHubData(){
  bool sensorOk,weatherOk;float inT,inH,outT,outH,feels,pressure,wind,windDir,cloud,uv,precip;int rain;
  uint8_t mode,mask;uint32_t events,anomalies;uint16_t samples;HubAIProviderMemory providers[3];
  portENTER_CRITICAL(&hubDataMux);
  sensorOk=sensorValid;weatherOk=weatherValid;inT=indoorTempC;inH=indoorHumidity;outT=outdoorTempC;outH=outdoorHumidity;
  feels=outdoorFeelsLikeC;pressure=outdoorPressureHpa;wind=outdoorWindSpeedKmh;windDir=outdoorWindDirection;cloud=outdoorCloudCover;
  uv=outdoorUvIndex;precip=outdoorPrecipMm;rain=outdoorPrecipProbability;mode=weatherSourceMode;
  events=hubAIEvents;anomalies=hubAIAnomalyCount;mask=hubAIAnomalyMask;samples=hubAISensorSamples;
  for(uint8_t i=0;i<3;++i)providers[i]=hubAIProvider[i];portEXIT_CRITICAL(&hubDataMux);
  char source[24],status[64];copyWeatherText(status,sizeof(status),source,sizeof(source));
  String timeCopy,dateCopy;if(webTextMutex)xSemaphoreTake(webTextMutex,portMAX_DELAY);timeCopy=timeText;dateCopy=dateText;if(webTextMutex)xSemaphoreGive(webTextMutex);
  String json="{";
  json+="\"indoorTemp\":";if(sensorOk)json+=String(inT,1);else json+="null";json+=",";
  json+="\"indoorHumidity\":";if(sensorOk)json+=String(inH,1);else json+="null";json+=",";
  json+="\"outdoorTemp\":";if(weatherOk)json+=String(outT,1);else json+="null";json+=",";
  json+="\"outdoorHumidity\":";if(weatherOk&&!isnan(outH))json+=String(outH,1);else json+="null";json+=",";
  json+="\"feelsLike\":";if(weatherOk&&!isnan(feels))json+=String(feels,1);else json+="null";json+=",";
  json+="\"pressure\":";if(weatherOk&&!isnan(pressure))json+=String(pressure,1);else json+="null";json+=",";
  json+="\"windSpeed\":";if(weatherOk&&!isnan(wind))json+=String(wind,1);else json+="null";json+=",";
  json+="\"windDirection\":";if(weatherOk&&!isnan(windDir))json+=String(windDir,0);else json+="null";json+=",";
  json+="\"cloudCover\":";if(weatherOk&&!isnan(cloud))json+=String(cloud,0);else json+="null";json+=",";
  json+="\"uvIndex\":";if(weatherOk&&!isnan(uv))json+=String(uv,1);else json+="null";json+=",";
  json+="\"weatherSource\":\""+jsonEscape(String(source))+"\",";
  json+="\"precipProbability\":";if(weatherOk&&rain>=0)json+=String(rain);else json+="null";json+=",";
  json+="\"precipitationMm\":";if(weatherOk)json+=String(precip,1);else json+="null";json+=",";
  json+="\"weatherMode\":"+String(mode)+",\"ai\":{\"mode\":\"ESP32-LOCAL-ADAPTIVE\",\"events\":"+String(events)+
    ",\"anomalies\":"+String(anomalies)+",\"anomalyMask\":"+String(mask)+",\"sensorSamples\":"+String(samples)+",\"providers\":[";
  for(uint8_t i=0;i<3;++i){if(i)json+=',';json+="{\"id\":"+String(i)+",\"ok\":"+String(providers[i].success)+",\"fail\":"+String(providers[i].failure)+
    ",\"avgLatencyMs\":"+String(providers[i].avgLatencyMs)+",\"lastErrorClass\":"+String(providers[i].lastErrorClass)+"}";}
  json+="]},\"time\":\""+timeCopy+"\",\"date\":\""+dateCopy+"\",\"weatherStatus\":\""+jsonEscape(String(status))+"\"}";
  server.send(200,"application/json; charset=utf-8",json);
}

static void serviceWebCommandQueue(){
  if(!webCommandQueue)return;
  for(uint8_t n=0;n<2;++n){HubWebCommand c;if(xQueueReceive(webCommandQueue,&c,0)!=pdPASS)break;
    switch(c.type){
      case HUB_WEB_CMD_POWER:setPower(c.value!=0);break;
      case HUB_WEB_CMD_BRIGHTNESS:setBrightness((uint8_t)c.value);break;
      case HUB_WEB_CMD_SPEED:setEffectSpeed(c.value);break;
      case HUB_WEB_CMD_EFFECT:setEffect((uint8_t)c.value);break;
      case HUB_WEB_CMD_SCAN_START:
        if(portalMode&&WiFi.getMode()==WIFI_AP)WiFi.mode(WIFI_AP_STA);
        WiFi.scanDelete();if(WiFi.scanNetworks(true,true)==WIFI_SCAN_FAILED)LOG_ERR("Wi-Fi scan could not be started");break;
      case HUB_WEB_CMD_CONFIG:{
        hubMarkActivity();bool rotate=false,displayChanged=false,brightnessChanged=false;uint8_t orientation=0,brightness=0;
        portENTER_CRITICAL(&hubDataMux);
        if((c.configMask&HUB_WEB_CFG_LAYOUT)&&c.layout<HUB_LAYOUT_COUNT&&hubLayoutId!=c.layout){hubLayoutId=c.layout;hubForceFullRedraw=true;hubDisplayDirty=true;}
        if(c.configMask&HUB_WEB_CFG_SAVER){if(c.saver<HUB_SAVER_COUNT)hubSaverId=c.saver;hubSaverActive=false;hubForceFullRedraw=true;hubDisplayDirty=true;}
        if(c.configMask&HUB_WEB_CFG_IDLE)hubSaverIdleSeconds=c.saverIdle==0?0:(uint16_t)constrain(c.saverIdle,10,3600);
        if((c.configMask&HUB_WEB_CFG_ORIENTATION)&&c.orientation<=3&&hubOrientation!=c.orientation){hubOrientation=c.orientation;orientation=hubOrientation;rotate=true;}
        if(c.configMask&HUB_WEB_CFG_DISPLAY){bool v=c.display!=0;if(v!=hubDisplayEnabled)hubDisplayDirty=true;displayChanged=(v!=hubDisplayEnabled)||(v!=displayMatterOn);hubDisplayEnabled=v;displayMatterOn=v;if(!v)hubSaverActive=false;}
        if(c.configMask&HUB_WEB_CFG_TEST_FPS){hubTestFpsTarget=(uint8_t)constrain(c.testFps,1,60);hubTestLastFrameAt=0;hubTestFpsWindowAt=millis();hubTestFrameCount=0;}
        if(c.configMask&HUB_WEB_CFG_BRIGHTNESS){brightness=(uint8_t)constrain(c.brightness,1,100);brightnessChanged=displayBrightnessPercent!=brightness;displayBrightnessPercent=brightness;}
        portEXIT_CRITICAL(&hubDataMux);
        if(rotate){hubRenderTarget=&hubDisplay;hubDisplay.setRotation(orientation);hubDisplay.fillScreen(0x0000);hubDisplayDirty=true;LOG_B("TFT rotation changed: %u, dimensions=%dx%d",orientation,hubDisplay.width(),hubDisplay.height());}
        if(displayChanged&&matterStarted)DisplayDimmer.setOnOff(displayMatterOn);
        if(brightnessChanged&&matterStarted)DisplayDimmer.setBrightness(percentToMatter(brightness));
        if(displayChanged||brightnessChanged)writeDisplayBacklight();
        (void)persistHubConfigSnapshot();
        break;
      }
      case HUB_WEB_CMD_SAVER_START:{
        bool enabled;uint8_t saver;portENTER_CRITICAL(&hubDataMux);enabled=hubDisplayEnabled;saver=hubSaverId;
        if(enabled&&saver){hubSaverActive=true;hubDisplayDirty=false;hubClockDirty=hubSensorDirty=hubWeatherDirty=hubLightDirty=false;}
        portEXIT_CRITICAL(&hubDataMux);
        if(enabled&&saver){hubLastActivityAt=millis();initHubScreenSaver();drawHubScreenSaverFrame();hubSaverLastFrameAt=millis();lastTftDrawAt=hubSaverLastFrameAt;recordTftFrame();}
        break;
      }
      case HUB_WEB_CMD_WEATHER_SOURCE:{
        weatherSourceMode=(uint8_t)c.value;
        (void)persistHubConfigSnapshot();
        if(weatherTaskHandle)xTaskNotifyGive(weatherTaskHandle);
        break;
      }
      case HUB_WEB_CMD_WIFI_SAVE: {
        bool saved = false;
        if (netPrefs.begin("netcfg", false)) {
          netPrefs.putString("ssid", c.ssid);
          netPrefs.putString("password", c.password);
          saved = netPrefs.getString("ssid", "") == c.ssid &&
                  netPrefs.getString("password", "") == c.password;
          netPrefs.end();
        }
        if (saved) {
          restartPending = true;
          pendingFactoryReset = false;
          restartAt = millis() + 900UL;
          LOG_W("Wi-Fi credentials verified in NVS; restarting to reconnect");
        } else {
          LOG_ERR("Wi-Fi credentials were not persisted; keeping current runtime and not rebooting");
        }
        break;
      }
      case HUB_WEB_CMD_WIFI_RESET: {
        bool cleared = false;
        if (netPrefs.begin("netcfg", false)) {
          cleared = netPrefs.clear();
          netPrefs.end();
        }
        if (cleared) {
          restartPending = true;
          pendingFactoryReset = false;
          restartAt = millis() + 400UL;
          LOG_R("Wi-Fi credentials cleared; Matter fabric preserved");
        } else {
          LOG_ERR("Wi-Fi credential reset failed; not rebooting");
        }
        break;
      }
      case HUB_WEB_CMD_FACTORY_RESET:restartPending=true;pendingFactoryReset=true;restartAt=millis()+300;break;
      default:LOG_ERR("Unknown web command type=%u",c.type);break;
    }
  }
}

// ============================================================
// Arduino setup / loop
// ============================================================
void setup() {
  Serial.begin(115200);
  Serial.println();
  Serial.println("[BOOT] GoodWin Smart Hub v3.11.6-dev - Serial console ready @115200");
  Serial.flush();
  previousEspLogVprintf = esp_log_set_vprintf(webEspLogVprintf);
  // Temporarily expose the first lower-level Wi-Fi/NVS/netif initialization
  // error. The Arduino WiFi.mode() bool alone hides the esp_wifi_init result.
  esp_log_level_set("wifi", ESP_LOG_VERBOSE);
  esp_log_level_set("wifi_init", ESP_LOG_VERBOSE);
  esp_log_level_set("esp_netif", ESP_LOG_VERBOSE);
  esp_log_level_set("nvs", ESP_LOG_DEBUG);
  LOG_B("Wi-Fi diagnostic logging enabled for wifi/wifi_init/esp_netif/nvs");
  LOG_B("GoodWin Smart Hub booting");
  LOG_B("Hardware: board-profile=%s chip=%s rev=%u cores=%u CPU=%uMHz Flash=%uMB @%uMHz PSRAM=%uKB ESP-IDF=%s",
    GOODWIN_BOARD_PROFILE, ESP.getChipModel(), ESP.getChipRevision(), ESP.getChipCores(),
    ESP.getCpuFreqMHz(), ESP.getFlashChipSize() / (1024UL * 1024UL),
    ESP.getFlashChipSpeed() / 1000000UL, ESP.getPsramSize() / 1024UL, ESP.getSdkVersion());
  setupSmartHubDisplay();
  hubLogResourceSnapshot("display-ready");
  // SNTP is intentionally started only after STA has a valid connection.
  LOG_B("SNTP initialization deferred until Wi-Fi STA is connected");
  statePrefs.begin("hubcfg", true);
  hubLayoutId = statePrefs.getUChar("layout", 0); if (hubLayoutId >= HUB_LAYOUT_COUNT) hubLayoutId = 0;
  hubSaverId = statePrefs.getUChar("saver", 0); if (hubSaverId >= HUB_SAVER_COUNT) hubSaverId = 0;
  hubOrientation = statePrefs.getUChar("orient", 0); if (hubOrientation > 3) hubOrientation = 0;
  hubTestFpsTarget = statePrefs.getUChar("testFps", 20); if (hubTestFpsTarget < 1 || hubTestFpsTarget > 60) hubTestFpsTarget = 20;
  weatherSourceMode = statePrefs.getUChar("wxsrc", 0); if (weatherSourceMode > 3) weatherSourceMode = 0;
  hubDisplayEnabled = statePrefs.getBool("display", true);
  hubRenderTarget = &hubDisplay;
      hubDisplay.setRotation(hubOrientation);
  displayMatterOn = hubDisplayEnabled;
  hubDisplayDirty = true;
  displayBrightnessPercent = statePrefs.getUChar("dispBri", 85);
  if (displayBrightnessPercent < 1 || displayBrightnessPercent > 100) displayBrightnessPercent = 85;
  statePrefs.end();
  hubAILoadMemory();
  writeDisplayBacklight();
  hubLastActivityAt = millis();
  LOG_B("TFT state: enabled=%s, brightness=%u%%, rotation=%u, dimensions=%dx%d, renderer=%s",
        hubDisplayEnabled ? "YES" : "NO", displayBrightnessPercent, hubOrientation, hubDisplay.width(), hubDisplay.height(),
        hubRenderTarget == &hubDisplay ? "direct-fallback" : "atomic-scene");
  hubDisplayDirty = true;
  loadMqttConfig(); // Also load settings in setup-AP mode, before Wi-Fi is configured.
  webCommandQueue=xQueueCreate(8,sizeof(HubWebCommand));
  if(!webCommandQueue)LOG_ERR("Cannot allocate HTTP command queue; mutating routes will return 503");
  webTextMutex=xSemaphoreCreateMutex();
  if(!webTextMutex)LOG_ERR("Cannot allocate web text mutex");

  pinMode(LED_PIN, OUTPUT);
  pwmReady = ledcAttach(LED_PIN, PWM_FREQUENCY, PWM_RESOLUTION);
  if (!pwmReady) LOG_ERR("LEDC attach failed; falling back to digital output");
  writeLEDLevel(0);
  ledState = false;
  randomSeed(esp_random());

  pinMode(BOOT_PIN, INPUT_PULLUP);
  bootButtonStable = digitalRead(BOOT_PIN) == HIGH; // GPIO0: HIGH=released, LOW=pressed.
  bootButtonLastRaw = bootButtonStable;
  bootButtonDebounceAt = millis();

  if (!connectSavedWiFi()) {
    // Match the pre-async startup order for the setup-portal path:
    // initialize Wi-Fi/AP first, then open the HTTP server.
    startPortal();
    setupWebServer();
    startWeatherTask();
    return;
  }

  // Register routes now; PsychicHttp starts once STA or setup AP has a usable IP.
  setupWebServer();
  // The connection and Matter/MQTT startup continue from loop() without
  // blocking the display, HTTP server, button handling or diagnostics.
}


// Report long synchronous stages instead of guessing which subsystem stalls
// the cooperative Arduino loop. This is diagnostic only; it does not change
// task scheduling or disable any protocol.
static void hubMeasureLoopStage(const char *stage, uint32_t startedUs) {
  const uint32_t elapsedUs = micros() - startedUs;
  if (elapsedUs < 100000UL) return;
  static uint32_t lastReportAt = 0;
  const uint32_t now = millis();
  if (lastReportAt && (uint32_t)(now - lastReportAt) < 1000UL) return;
  lastReportAt = now;
  LOG_ERR("LOOP BLOCK stage=%s elapsed=%lu ms saver=%u WiFi=%u RSSI=%d MQTT=%u heap=%u largest=%u",
          stage, (unsigned long)(elapsedUs / 1000UL), hubSaverId,
          (unsigned)WiFi.status(), WiFi.status() == WL_CONNECTED ? WiFi.RSSI() : -127,
          mqttConnectedSnapshot ? 1U : 0U, ESP.getFreeHeap(), ESP.getMaxAllocHeap());
}

void loop() {
  // PsychicHttp owns network I/O in its own task. The loop applies bounded
  // application commands and keeps display/sensor/Matter/MQTT scheduling local.
  serviceWebServerStartup();
  serviceWebCommandQueue();
  uint32_t stageStartedUs=micros();
  updateSmartHub();
  hubMeasureLoopStage("smart-hub-render/sensor",stageStartedUs);
  serviceStartupWiFi();
  serviceWeatherTaskStartup();
  static uint32_t lastSerialHeartbeatAt=0;
  if((uint32_t)(millis()-lastSerialHeartbeatAt)>=30000UL){
    lastSerialHeartbeatAt=millis();
    char weatherStatusCopy[64], weatherProviderCopy[24];
    copyWeatherText(weatherStatusCopy, sizeof(weatherStatusCopy), weatherProviderCopy, sizeof(weatherProviderCopy));
    hubLogResourceSnapshot("heartbeat");
    LOG_S("Heartbeat WiFi=%s RSSI=%d IP=%s GW=%s mode=%u HTTP=80 Matter=%s Fabric=%s heap=%u weather=%s/%s testFPS=%u",
      WiFi.status()==WL_CONNECTED?"Y":"N", WiFi.status()==WL_CONNECTED?WiFi.RSSI():0,
      WiFi.localIP().toString().c_str(), WiFi.gatewayIP().toString().c_str(), (unsigned)WiFi.getMode(),
      (matterStarted && Matter.isDeviceConnected())?"Y":"N",matterIsCommissioned()?"Y":"N",ESP.getFreeHeap(),
      weatherStatusCopy,weatherProviderCopy,hubTestMeasuredFps);
  }

  // Persist the final display setting once the Matter slider settles.
  if (displayPrefsPending && (uint32_t)(millis() - displayPrefsChangedAt) >= 1500UL &&
      (!displayPrefsLastAttemptAt || (uint32_t)(millis() - displayPrefsLastAttemptAt) >= NVS_RETRY_INTERVAL_MS)) {
    displayPrefsLastAttemptAt = millis();
    if (persistHubConfigSnapshot()) {
      displayPrefsPending = false;
    } else {
      // Keep the pending flag and retry later; never silently drop a failed save.
      displayPrefsChangedAt = millis();
    }
  }
  if (!portalMode && goodwinOtaPasswordConfigured()) ArduinoOTA.handle();

  if (restartPending && (int32_t)(millis() - restartAt) >= 0) {
    restartPending = false;
    if (pendingFactoryReset) factoryReset();
    else ESP.restart();
    return;
  }
  // The BOOT button must remain active even when Wi-Fi setup AP mode is running.
  processBootButton();

  if (portalMode || recoveryAPStarted) {
    if (captiveDnsStarted) captiveDns.processNextRequest();
    if (portalMode) updatePortalIndicator();
    // Initial setup portal keeps running its scheduled saved-network retries.
    if (portalMode) return;
  }

  stageStartedUs = micros();
  processWiFiRecovery();
  hubMeasureLoopStage("wifi-recovery", stageStartedUs);

  stageStartedUs = micros();
  processMqttCommands();
  hubMeasureLoopStage("mqtt-command-queue", stageStartedUs);

  stageStartedUs = micros();
  updateEffects();
  hubMeasureLoopStage("led-effects", stageStartedUs);

  stageStartedUs = micros();
  saveStateIfNeeded();
  hubMeasureLoopStage("nvs-save", stageStartedUs);

  // Event-driven status logging: print once at startup, then only on changes.
  static bool statusSnapshotValid = false;
  static bool prevWifi = false, prevMatter = false, prevFabric = false, prevLed = false;
  static uint8_t prevBrightness = 255, prevEffect = 255;
  const bool statusWifi = WiFi.status() == WL_CONNECTED;
  const bool statusMatter = matterStarted && Matter.isDeviceConnected();
  const bool statusFabric = matterIsCommissioned();
  const bool statusLed = lightOn;
  const uint8_t statusBrightness = brightnessPercent;
  const uint8_t statusEffect = currentEffect;
  const bool statusChanged = !statusSnapshotValid ||
    statusWifi != prevWifi || statusMatter != prevMatter ||
    statusFabric != prevFabric || statusLed != prevLed ||
    statusBrightness != prevBrightness || statusEffect != prevEffect;
  if (statusChanged) {
    prevWifi = statusWifi; prevMatter = statusMatter; prevFabric = statusFabric;
    prevLed = statusLed; prevBrightness = statusBrightness; prevEffect = statusEffect;
    statusSnapshotValid = true;
    LOG_S("WiFi=%s Matter=%s Fabric=%s LED=%s Brightness=%u%% Effect=%s",
      statusWifi ? "Y" : "N",
      statusMatter ? "Y" : "N",
      statusFabric ? "Y" : "N",
      statusLed ? "ON" : "OFF",
      statusBrightness,
      effects[statusEffect].name);
  }

  // Intentionally do not use the stock Matter fabric-recovery helper: it reboots
  // the entire ESP32 when the last fabric is removed. Arduino Matter already
  // opens a commissioning window on kFabricRemoved; the Hub, Wi-Fi, HTTP, MQTT
  // and local automation must remain running so the device can be paired again.
}
