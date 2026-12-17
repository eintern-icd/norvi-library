/*
  Water tank controller with industrial TFT dashboard
  CPU:      NORVI XN-MAIN (onboard ST7789 240x320 display, LovyanGFX)
  Modules:  NORVI X-AI4 (4-20 mA level sensor, input 1)  I2C 0x49  DIP1 ON, others OFF
            NORVI X-R4  (pump relay, relay 1)            I2C 0x73  DIP1 OFF, DIP2 OFF
            NORVI X-DI4 (float switches etc.)            GPIO 5, 6, 7, 10

  Digital inputs (contact CLOSED = active, see DI_CLOSED_LEVEL below):
    DI1  spare (only in di_raw)
    DI2  tank high float       (closed = tank full, pump blocked)
    DI3  pump overload contact (closed = overload tripped, pump blocked)
    DI4  spare (only published)

  Cloud fields:    water_level (%), sensor_status (text), di_raw, pump_state, tank_status,
                   tank_full, pump_overload, and a JSON with connection info
  Command:         pump  ->  on | off  (no auto mode, the pump only starts from a command)
  Settings:        low_level, critical_level, full_level, max_run_min
  tank_status:     0 = OK, 1 = low, 2 = critical, 3 = sensor fault

  Display: tank graphic with marker lines on the left: L = low level (amber),
           C = critical level (red), F = full level (green).
           Right side: level %, sensor mA, pump state and mode. Bottom: full
           and overload indicators and a status banner. Header shows cloud state.

  Board settings (Arduino IDE): USB CDC On Boot = Disabled (required by the Norvi library),
  Partition Scheme = Minimal SPIFFS (1.9MB APP w/ OTA / 190KB SPIFFS), PSRAM = QSPI PSRAM.
  Libraries: Adafruit ADS1X15, Adafruit BusIO, PCA9538, LovyanGFX (1.2.25, from the NORVI repository).
  Do not use Serial.print in this sketch.
*/

#include <Norvi.h>
#include <Wire.h>
#include <SPI.h>
#include <Adafruit_ADS1X15.h>
#include <PCA9538.h>

// Set to 1 only if the display stays blank. XN shares the reset line between the
// display and the touch controller, and the NORVI reference initializes touch first.
#define INIT_TOUCH 0
#if INIT_TOUCH
#include <CST816S.h>
CST816S touch(8, 9, 47, 48);   // SDA, SCL, RST, IRQ
#endif

// ===================== LovyanGFX display (board-fixed XN configuration) =====================
#define LGFX_USE_V1
#include <LovyanGFX.hpp>

class LGFX : public lgfx::LGFX_Device {
  lgfx::Panel_ST7789 _panel;
  lgfx::Bus_SPI      _bus;
public:
  LGFX(void) {
    { auto c = _bus.config();
      c.spi_host    = SPI2_HOST;
      c.spi_mode    = 0;
      c.freq_write  = 27000000;
      c.freq_read   = 16000000;
      c.spi_3wire   = false;
      c.use_lock    = true;
      c.dma_channel = SPI_DMA_CH_AUTO;
      c.pin_sclk    = 12;
      c.pin_mosi    = 11;
      c.pin_miso    = 13;
      c.pin_dc      = 46;
      _bus.config(c);
      _panel.setBus(&_bus);
    }
    { auto c = _panel.config();
      c.pin_cs   = 45;
      c.pin_rst  = 47;
      c.pin_busy = -1;
      c.panel_width  = 240;
      c.panel_height = 320;
      c.offset_x = 0;
      c.offset_y = 0;
      c.offset_rotation = 0;
      c.readable   = false;
      c.invert     = true;
      c.rgb_order  = false;
      c.dlen_16bit = false;
      c.bus_shared = true;
      _panel.config(c);
    }
    setPanel(&_panel);
  }
};
LGFX tft;

// ---------------- HARDWARE ----------------
#define PORT_RST_PIN    38     // expander reset on the XN, must be HIGH before using I2C expanders
#define PCA_RESET_PIN   21     // X-R4 PCA9538 reset
#define SDA_PIN         8
#define SCL_PIN         9
#define SPI_SCLK_PIN    12
#define SPI_MISO_PIN    13
#define SPI_MOSI_PIN    11
#define TFT_CS_PIN      45
#define SD_CS_PIN       42
#define ETH_CS_PIN      1
#define ADS_ADDR        0x49   // X-AI4
#define R4_ADDR         0x73   // X-R4
#define PUMP_RELAY_PIN  1      // PCA9538 pin of relay 1

const int DI_PIN[4] = {5, 6, 7, 10};   // X-DI4 inputs 1..4

// IMPORTANT: check this on the bench. Publish shows "di_raw" (bit0 = DI1 ...).
// Close a contact and see whether its bit goes to 0 or 1, then set this to match.
const int DI_CLOSED_LEVEL = LOW;

// 4-20 mA sensor
const float MA_FACTOR   = 4.096f / 3269.826f;  // from the NORVI X-AI4 example (GAIN_ONE)
const float MA_FAULT_LO = 3.5f;                // below this = broken wire / sensor fault
const float MA_FAULT_HI = 21.0f;               // above this = sensor fault

Adafruit_ADS1115 ads;
PCA9538 io(R4_ADDR);

// ---------------- STATE ----------------
float levelPct    = 0;
float sensorMa    = 0;
bool  sensorFault = false;

// watched variables (must be global)
bool pumpOn       = false;
int  tankStatus   = 0;
bool tankFull     = false;
bool pumpOverload = false;

// settings from the cloud
float lowLevel      = 30.0f;
float criticalLevel = 15.0f;
float fullLevel     = 90.0f;   // refreshed from Norvi.settingFloat("full_level") in controlPump()

bool cloudOnline = false;

unsigned long pumpStartMs = 0;
unsigned long lastLevelMs = 0;
unsigned long lastPubMs   = 0;
unsigned long lastInfoMs  = 0;
unsigned long lastInfoTry = 0;
unsigned long lastDispMs  = 0;
bool infoSent = false;
int  diRaw = 0;

// ---------------- DEBOUNCE ----------------
struct Debounced {
  bool state = false;
  bool raw = false;
  unsigned long since = 0;
};
Debounced dbFull, dbOverload;

bool debounce(Debounced& d, bool reading) {
  if (reading != d.raw) {
    d.raw = reading;
    d.since = millis();
  }
  if (millis() - d.since >= 300) d.state = d.raw;
  return d.state;
}

bool contactClosed(int index) {
  return digitalRead(DI_PIN[index]) == DI_CLOSED_LEVEL;
}

// ---------------- PUMP / INPUT HELPERS ----------------
void setPump(bool on) {
  if (on == pumpOn) return;
  io.digitalWrite(PUMP_RELAY_PIN, on ? HIGH : LOW);
  pumpOn = on;
  if (on) pumpStartMs = millis();
}

// Returns nullptr when the pump may run, otherwise the reason it is blocked
const char* interlockReason() {
  if (pumpOverload)  return "pump overload";
  if (tankFull)      return "tank full";
  return nullptr;
}

void readInputs() {
  diRaw = 0;
  for (int i = 0; i < 4; i++) {
    if (digitalRead(DI_PIN[i])) diRaw |= (1 << i);
  }
  tankFull     = debounce(dbFull,     contactClosed(1));
  pumpOverload = debounce(dbOverload, contactClosed(2));
}

void readLevel() {
  long sum = 0;
  for (int i = 0; i < 8; i++) sum += ads.readADC_SingleEnded(0);
  float adc = sum / 8.0f;
  sensorMa = adc * MA_FACTOR;
  sensorFault = (sensorMa < MA_FAULT_LO || sensorMa > MA_FAULT_HI);

  float pct = (sensorMa - 4.0f) * 100.0f / 16.0f;
  if (pct < 0) pct = 0;
  if (pct > 100) pct = 100;
  levelPct = pct;
}

// Text published as "sensor_status"
const char* sensorMessage() {
  if (sensorMa < 1.0f)           return "no signal";
  if (sensorFault)               return "sensor fault";
  if (levelPct <= 2.0f)          return "tank empty";
  if (levelPct <= criticalLevel) return "tank critical";
  if (levelPct <= lowLevel)      return "tank low";
  if (levelPct >= fullLevel)     return "tank full";
  return "tank normal";
}

void updateStatusAndAlerts() {
  if (sensorFault) {
    tankStatus = 3;
    Norvi.alert("sensor_fault", "Level sensor fault, check 4-20mA wiring", NORVI_CRITICAL);
  } else if (levelPct <= criticalLevel) {
    tankStatus = 2;
    Norvi.alert("tank_critical", "Tank level is critical", NORVI_CRITICAL);
  } else if (levelPct <= lowLevel) {
    tankStatus = 1;
    Norvi.alert("tank_low", "Tank level is low", NORVI_WARN);
  } else {
    tankStatus = 0;
  }

  if (pumpOverload) {
    Norvi.alert("pump_overload", "Pump overload tripped", NORVI_CRITICAL);
  }
  if (tankFull) {
    Norvi.alert("tank_full", "Tank is full, pump stopped", NORVI_INFO);
  }
}

void controlPump() {
  fullLevel = Norvi.settingFloat("full_level", 90.0f);   // display marker
  int maxRunMin = Norvi.setting("max_run_min", "120").toInt();
  if (maxRunMin < 1) maxRunMin = 1;

  if (!pumpOn) return;   // the pump is only started by the "on" command

  // Safety stop: stays off until a new "on" command
  if (interlockReason()) {
    setPump(false);
    return;
  }

  if ((millis() - pumpStartMs) > (unsigned long)maxRunMin * 60000UL) {
    setPump(false);
    Norvi.alert("pump_timeout", "Pump stopped: max run time reached", NORVI_WARN);
  }
}

// ===================== DISPLAY =====================
#define RGB565(r, g, b) ((uint16_t)((((r) & 0xF8) << 8) | (((g) & 0xFC) << 3) | ((b) >> 3)))

const uint16_t C_BG    = RGB565(10, 14, 20);
const uint16_t C_PANEL = RGB565(28, 36, 48);
const uint16_t C_TEXT  = RGB565(235, 240, 245);
const uint16_t C_DIM   = RGB565(130, 140, 155);
const uint16_t C_GREEN = RGB565(30, 170, 80);
const uint16_t C_AMBER = RGB565(240, 170, 20);
const uint16_t C_RED   = RGB565(210, 40, 40);
const uint16_t C_BLUE  = RGB565(30, 120, 220);
const uint16_t C_HDR   = RGB565(14, 60, 110);
const uint16_t C_BLACK = RGB565(0, 0, 0);

// Layout (240 x 320, portrait)
const int TANK_X = 28, TANK_Y = 42, TANK_W = 90, TANK_H = 200;
const int IN_X = TANK_X + 3, IN_Y = TANK_Y + 3, IN_W = TANK_W - 6, IN_H = TANK_H - 6;
const int RP_X = 130;                    // right panel x

int levelToY(float pct) {
  if (pct < 0) pct = 0;
  if (pct > 100) pct = 100;
  return IN_Y + IN_H - (int)(pct * IN_H / 100.0f + 0.5f);
}

void drawStaticScreen() {
  tft.fillScreen(C_BG);

  // header
  tft.fillRect(0, 0, 240, 30, C_HDR);
  tft.setFont(&fonts::FreeSansBold12pt7b);
  tft.setTextDatum(lgfx::textdatum_t::middle_left);
  tft.setTextColor(C_TEXT, C_HDR);
  tft.drawString("WATER TANK", 8, 15);

  // tank frame
  tft.drawRect(TANK_X, TANK_Y, TANK_W, TANK_H, C_TEXT);
  tft.drawRect(TANK_X + 1, TANK_Y + 1, TANK_W - 2, TANK_H - 2, C_TEXT);

  // captions
  tft.setFont(&fonts::Font2);
  tft.setTextDatum(lgfx::textdatum_t::top_left);
  tft.setTextColor(C_DIM, C_BG);
  tft.drawString("LEVEL", RP_X, 46);
  tft.drawString("PUMP", RP_X, 134);
}

void drawCloudState(bool online) {
  tft.fillRect(150, 0, 90, 30, C_HDR);
  tft.fillCircle(224, 15, 6, online ? C_GREEN : C_RED);
  tft.setFont(&fonts::Font2);
  tft.setTextDatum(lgfx::textdatum_t::middle_right);
  tft.setTextColor(C_TEXT, C_HDR);
  tft.drawString(online ? "ONLINE" : "OFFLINE", 214, 15);
}

void drawTank() {
  float pct = levelPct;
  int waterTop = levelToY(pct);
  uint16_t wc = (sensorFault || tankStatus == 2) ? C_RED : (tankStatus == 1 ? C_AMBER : C_BLUE);

  tft.fillRect(IN_X, IN_Y, IN_W, waterTop - IN_Y, C_PANEL);
  tft.fillRect(IN_X, waterTop, IN_W, IN_Y + IN_H - waterTop, wc);

  // marker lines inside the tank and labels on the left
  tft.fillRect(0, TANK_Y, TANK_X - 1, TANK_H, C_BG);
  tft.setFont(&fonts::Font2);
  tft.setTextDatum(lgfx::textdatum_t::middle_right);

  struct Marker { float pct; uint16_t color; const char* label; };
  Marker markers[3] = {
    { criticalLevel, C_RED,   "C" },
    { lowLevel,      C_AMBER, "L" },
    { fullLevel,     C_GREEN, "F" }
  };
  for (int i = 0; i < 3; i++) {
    int y = levelToY(markers[i].pct);
    tft.drawFastHLine(IN_X, y, IN_W, markers[i].color);
    tft.setTextColor(markers[i].color, C_BG);
    tft.drawString(markers[i].label, TANK_X - 4, y);
  }
}

void drawLevelText() {
  tft.fillRect(RP_X, 62, 108, 40, C_BG);
  char buf[8];
  snprintf(buf, sizeof(buf), "%d", (int)(levelPct + 0.5f));
  tft.setFont(&fonts::FreeSansBold24pt7b);
  tft.setTextDatum(lgfx::textdatum_t::top_left);
  tft.setTextColor(C_TEXT, C_BG);
  int w = tft.drawString(buf, RP_X, 62);
  tft.setFont(&fonts::FreeSansBold12pt7b);
  tft.drawString("%", RP_X + w + 2, 76);
}

void drawSensorText() {
  tft.fillRect(RP_X, 108, 108, 18, C_BG);
  char buf[20];
  if (sensorFault) {
    snprintf(buf, sizeof(buf), "SENSOR FAULT");
  } else {
    snprintf(buf, sizeof(buf), "%.2f mA", sensorMa);
  }
  tft.setFont(&fonts::Font2);
  tft.setTextDatum(lgfx::textdatum_t::top_left);
  tft.setTextColor(sensorFault ? C_RED : C_DIM, C_BG);
  tft.drawString(buf, RP_X, 110);
}

void drawPump() {
  uint16_t bg = pumpOn ? C_GREEN : C_PANEL;
  tft.fillRoundRect(RP_X, 152, 104, 40, 6, bg);
  tft.setFont(&fonts::FreeSansBold12pt7b);
  tft.setTextDatum(lgfx::textdatum_t::middle_center);
  tft.setTextColor(C_TEXT, bg);
  tft.drawString(pumpOn ? "RUNNING" : "STOPPED", RP_X + 52, 172);
}

void drawIndicator(int x, uint16_t bg, const char* label) {
  tft.fillRoundRect(x, 250, 111, 24, 4, bg);
  tft.setFont(&fonts::FreeSansBold9pt7b);
  tft.setTextDatum(lgfx::textdatum_t::middle_center);
  tft.setTextColor(C_TEXT, bg);
  tft.drawString(label, x + 55, 262);
}

void drawIndicators() {
  drawIndicator(6,   tankFull ? C_BLUE : C_PANEL,      "FULL");
  drawIndicator(123, pumpOverload ? C_RED : C_PANEL,   "OVERLOAD");
}

void drawBanner(const char* text, uint16_t bg, uint16_t fg) {
  tft.fillRoundRect(6, 282, 228, 34, 6, bg);
  tft.setFont(&fonts::FreeSansBold12pt7b);
  tft.setTextDatum(lgfx::textdatum_t::middle_center);
  tft.setTextColor(fg, bg);
  tft.drawString(text, 120, 299);
}

int bannerCodeNow(const char*& text, uint16_t& bg, uint16_t& fg) {
  fg = C_TEXT;
  if (pumpOverload)        { text = "PUMP OVERLOAD";  bg = C_RED;   return 1; }
  if (sensorFault)         { text = "SENSOR FAULT";   bg = C_RED;   return 3; }
  if (tankStatus == 2)     { text = "CRITICAL LEVEL"; bg = C_RED;   return 4; }
  if (tankStatus == 1)     { text = "LOW LEVEL";      bg = C_AMBER; fg = C_BLACK; return 5; }
  if (tankFull)            { text = "TANK FULL";      bg = C_BLUE;  return 6; }
  text = "NORMAL"; bg = C_GREEN; return 0;
}

// Redraws only what changed, called a few times per second
void updateDisplay() {
  static int   lastWaterTop = -1;
  static int   lastTankStatus = -99;
  static bool  lastFault = false;
  static float lastLow = -1, lastCrit = -1, lastFull = -1;
  static int   lastPct = -1;
  static int   lastMa100 = -1;
  static bool  lastSensorFaultText = false;
  static int   lastPump = -1;
  static int   lastOnline = -1;
  static int   lastIndicators = -1;
  static int   lastBanner = -1;

  int waterTop = levelToY(levelPct);
  if (waterTop != lastWaterTop || tankStatus != lastTankStatus || sensorFault != lastFault ||
      lowLevel != lastLow || criticalLevel != lastCrit || fullLevel != lastFull) {
    drawTank();
    lastWaterTop = waterTop;
    lastTankStatus = tankStatus;
    lastFault = sensorFault;
    lastLow = lowLevel;
    lastCrit = criticalLevel;
    lastFull = fullLevel;
  }

  int pct = (int)(levelPct + 0.5f);
  if (pct != lastPct) {
    drawLevelText();
    lastPct = pct;
  }

  int ma100 = (int)(sensorMa * 100.0f);
  if (ma100 != lastMa100 || sensorFault != lastSensorFaultText) {
    drawSensorText();
    lastMa100 = ma100;
    lastSensorFaultText = sensorFault;
  }

  int pumpNow = pumpOn ? 1 : 0;
  if (pumpNow != lastPump) {
    drawPump();
    lastPump = pumpNow;
  }

  int onlineNow = cloudOnline ? 1 : 0;
  if (onlineNow != lastOnline) {
    drawCloudState(cloudOnline);
    lastOnline = onlineNow;
  }

  int indNow = (tankFull ? 1 : 0) | (pumpOverload ? 2 : 0);
  if (indNow != lastIndicators) {
    drawIndicators();
    lastIndicators = indNow;
  }

  const char* bannerText; uint16_t bannerBg, bannerFg;
  int bannerNow = bannerCodeNow(bannerText, bannerBg, bannerFg);
  if (bannerNow != lastBanner) {
    drawBanner(bannerText, bannerBg, bannerFg);
    lastBanner = bannerNow;
  }
}

// ---------------- SETUP ----------------
void setup() {
  Norvi.begin(115200);

  // Expander reset lines (XN requires PORT_RST HIGH before the I2C expanders)
  pinMode(PORT_RST_PIN, OUTPUT);
  digitalWrite(PORT_RST_PIN, HIGH);
  pinMode(PCA_RESET_PIN, OUTPUT);
  digitalWrite(PCA_RESET_PIN, HIGH);
  delay(100);

  Wire.begin(SDA_PIN, SCL_PIN);

  // Shared SPI bus: start it, then drive every chip select HIGH before using the display
  SPI.begin(SPI_SCLK_PIN, SPI_MISO_PIN, SPI_MOSI_PIN);
  pinMode(TFT_CS_PIN, OUTPUT);  digitalWrite(TFT_CS_PIN, HIGH);
  pinMode(SD_CS_PIN, OUTPUT);   digitalWrite(SD_CS_PIN, HIGH);
  pinMode(ETH_CS_PIN, OUTPUT);  digitalWrite(ETH_CS_PIN, HIGH);

#if INIT_TOUCH
  touch.begin();      // must run before tft.init() (shared reset line)
#endif

  tft.init();
  tft.setRotation(0);
  drawStaticScreen();

  // X-AI4
  ads.begin(ADS_ADDR);
  ads.setGain(GAIN_ONE);
  ads.setDataRate(RATE_ADS1115_860SPS);

  // X-R4
  io.pinMode(PUMP_RELAY_PIN, OUTPUT);
  io.digitalWrite(PUMP_RELAY_PIN, LOW);

  // X-DI4
  for (int i = 0; i < 4; i++) pinMode(DI_PIN[i], INPUT);

  // Command: pump on | off
  Norvi.onCommand("pump", [](const String& argument) {
    if (argument == "on") {
      const char* blocked = interlockReason();
      if (blocked) {
        Norvi.setResultMessage(blocked);
        return 2;
      }
      setPump(true);
      Norvi.setResultMessage("pump on");
      return 0;
    }
    if (argument == "off") {
      setPump(false);
      Norvi.setResultMessage("pump off");
      return 0;
    }
    Norvi.setResultMessage("use on or off");
    return 1;
  });

  // Settings: critical levels and limits from the cloud
  Norvi.onSetting("low_level", [](float value) {
    if (value < 0) value = 0;
    if (value > 100) value = 100;
    lowLevel = value;
  });
  Norvi.onSetting("critical_level", [](float value) {
    if (value < 0) value = 0;
    if (value > 100) value = 100;
    criticalLevel = value;
  });
  // These two are read later with settingFloat() and setting()
  Norvi.onSetting("full_level",   [](float value) { (void)value; });
  Norvi.onSetting("max_run_min",  [](const String& value) { (void)value; });

  // Watch: sent automatically
  Norvi.watch("pump_state",    pumpOn,       30, 0.5f);
  Norvi.watch("tank_status",   tankStatus,   30, 0.5f);
  Norvi.watch("tank_full",     tankFull,     60, 0.5f);
  Norvi.watch("pump_overload", pumpOverload, 60, 0.5f);

  // Start the time / device ID / connection requests
  Norvi.time();
  Norvi.deviceId();
  cloudOnline = Norvi.connected();
}

// ---------------- LOOP ----------------
void loop() {
  Norvi.loop();   // keep this on every pass, no long delays

  readInputs();

  if (millis() - lastLevelMs >= 500) {
    lastLevelMs = millis();
    readLevel();
    updateStatusAndAlerts();
  }

  controlPump();

  // Display refresh, 4 times per second
  if (millis() - lastDispMs >= 250) {
    lastDispMs = millis();
    updateDisplay();
  }

  // Publish: water level and diagnostics every 5 seconds
  if (millis() - lastPubMs >= 5000) {
    lastPubMs = millis();
    cloudOnline = Norvi.connected();
    Norvi.publish("water_level", levelPct, "%");
    Norvi.publish(String("{\"sensor_status\":\"") + sensorMessage() + "\"}");
    Norvi.publish("di_raw", diRaw);
  }

  // Publish: connection, device ID and time in one JSON, then once per minute
  if ((!infoSent && millis() - lastInfoTry >= 2000) ||
      (infoSent && millis() - lastInfoMs >= 60000)) {
    lastInfoTry = millis();
    uint32_t now = Norvi.time();
    String id = Norvi.deviceId();
    bool online = Norvi.connected();

    if (Norvi.timeValid() && id.length() > 0) {
      String json = "{\"connected\":";
      json += online ? "true" : "false";
      json += ",\"device_id\":\"" + id + "\"";
      json += ",\"timestamp\":" + String(now);
      json += ",\"uptime_s\":" + String(millis() / 1000);
      json += "}";
      if (Norvi.publish(json)) {
        infoSent = true;
        lastInfoMs = millis();
      }
    }
  }
}