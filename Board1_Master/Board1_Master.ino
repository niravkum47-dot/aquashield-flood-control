/*
 * ============================================================================
 *  AquaShield Dual-ESP8266 Automated Flood Defence System (v3.0 Pro Firmware)
 *  FIRMWARE: Board 1 — Master Sensor, Warning Pump, City Siren & Dual-Web Hub
 * ============================================================================
 *  Target Board : NodeMCU ESP8266 (ESP-12E / CH340)
 *  Wiring       : 100% UNCHANGED from your existing setup!
 *
 *  Key Upgrades in v3.0:
 *    1) True Open-Drain 5V Relay Driver (+ Live 1-Tap Relay Polarity Selector:
 *       Open-Drain Active-LOW / Push-Pull Active-LOW / Active-HIGH) synced to
 *       BOTH Master (D3) & Active Defence (D6, D7, D0) — fixes 5V PNP relays
 *       staying stuck ON when turned OFF from the website!
 *    2) Instant 1-Click Pump & Gate Override (tapping any pump/gate in Admin App
 *       works immediately without fighting Auto Mode) + Emergency "ALL PUMPS OFF"!
 *    3) Upgraded Multi-Stage Flood Simulation Engine:
 *       - Wet Flood Sim (12V Pump surge + Smart Overflow Auto-Stop once Flood hits)
 *       - Guided 4-Stage Choreographed Showcase Sim (Storm -> Warning -> Flood ->
 *         All-Clear Recovery — works even dry without water for judge demos!)
 *    4) Direct Ultrasonic Distance Calibration (Lower cm = Higher Water):
 *       - NORMAL  : > Warning Level          (default > 6.3 cm)
 *       - WARNING : Warning -> Flood Limit   (default 6.3 - 4.0 cm)
 *       - FLOOD   : Flood Limit -> 0.0 cm    (default 4.0 - 0.0 cm)
 *
 *  Board 1 Pin Mapping (UNCHANGED):
 *    D1 (GPIO5)  -> GY-68 BMP180 SCL (3V3)
 *    D2 (GPIO4)  -> GY-68 BMP180 SDA (3V3)
 *    A0 (ADC0)   -> Rain Drop Sensor AO (3V3)
 *    D0 (GPIO16) -> HC-SR04 TRIG
 *    D6 (GPIO12) -> HC-SR04 ECHO (1k/2k divider: 5V -> 3.3V)
 *    D5 (GPIO14) -> RGB LED Red   (220-330 ohm)
 *    D7 (GPIO13) -> RGB LED Green (220-330 ohm)
 *    D4 (GPIO2)  -> RGB LED Blue  (470 ohm)
 *    D8 (GPIO15) -> 5V Passive Piezoelectric Buzzer (+) (150 ohm)
 *    D3 (GPIO0)  -> Master Warning Pump Relay IN
 * ============================================================================
 */

#include <Arduino.h>
#include <Wire.h>
#include <EEPROM.h>
#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>
#include <WiFiUdp.h>
#include <Adafruit_BMP085.h>
#include <math.h>

#ifndef IRAM_ATTR
#define IRAM_ATTR ICACHE_RAM_ATTR
#endif

IRAM_ATTR void handleEchoISR();

// ============================================================================
// 1. NETWORK, PIN & HARDWARE CONSTANTS
// ============================================================================

const char* AP_SSID           = "AquaShield_Hub";
const char* AP_PASS           = "aquashield123";
const char* DEFAULT_ADMIN_PIN = "1234";
const uint8_t AP_CHANNEL      = 6;

const IPAddress AP_IP(192, 168, 4, 1);
const IPAddress AP_GATEWAY(192, 168, 4, 1);
const IPAddress AP_SUBNET(255, 255, 255, 0);
const IPAddress AP_BCAST_IP(192, 168, 4, 255);

const uint16_t UDP_CMD_PORT         = 4210;
const uint16_t UDP_ACK_PORT         = 4211;
const uint32_t UDP_SYNC_INTERVAL_MS = 280;
const uint32_t SLAVE_TIMEOUT_MS     = 5000;

// --- Board 1 Pins (100% Unchanged) ---
const uint8_t PIN_I2C_SCL         = D1;  // GPIO5
const uint8_t PIN_I2C_SDA         = D2;  // GPIO4
const uint8_t PIN_RAIN_AO         = A0;  // ADC0
const uint8_t PIN_TRIG            = D0;  // GPIO16
const uint8_t PIN_ECHO            = D6;  // GPIO12
const uint8_t PIN_LED_R           = D5;  // GPIO14
const uint8_t PIN_LED_G           = D7;  // GPIO13
const uint8_t PIN_LED_B           = D4;  // GPIO2
const uint8_t PIN_BUZZER          = D8;  // GPIO15 (5V Passive Buzzer)
const uint8_t PIN_RELAY_WARN_PUMP = D3;  // GPIO0  (Master Warning Pump Relay)

// --- Relay Hardware Drive Modes ---
enum RelayDriveMode : uint8_t {
  RELAY_DRIVE_OPENDRAIN_LOW = 0,  // ON = OUTPUT LOW, OFF = INPUT High-Z (Fixes 5V PNP relays on 3.3V!)
  RELAY_DRIVE_PUSHPULL_LOW  = 1,  // ON = OUTPUT LOW, OFF = OUTPUT HIGH
  RELAY_DRIVE_ACTIVE_HIGH   = 2   // ON = OUTPUT HIGH, OFF = OUTPUT LOW
};

void driveRelayPin(uint8_t pin, bool turnOn, uint8_t driveMode) {
  if (driveMode == RELAY_DRIVE_ACTIVE_HIGH) {
    digitalWrite(pin, turnOn ? HIGH : LOW);
    pinMode(pin, OUTPUT);
  } else if (driveMode == RELAY_DRIVE_PUSHPULL_LOW) {
    digitalWrite(pin, turnOn ? LOW : HIGH);
    pinMode(pin, OUTPUT);
  } else {
    // Open-Drain Active-LOW: High-Z INPUT when OFF stops 5V->3.3V base current leak!
    if (turnOn) {
      digitalWrite(pin, LOW);
      pinMode(pin, OUTPUT);
    } else {
      pinMode(pin, INPUT);
    }
  }
}

// --- Rain Sensor Raw ADC Range (3.3V powered: Dry ~1000, Wet ~250) ---
const int RAIN_RAW_DRY = 1000;
const int RAIN_RAW_WET = 250;

// RGB LED Polarity: Common-Anode (Common pin on 3.3V -> LOW = ON, HIGH = OFF)
#define RGB_COMMON_ANODE     true
// Warning LED Color: false = Yellow (Red + Green), true = Pure Blue
#define WARNING_LED_USE_BLUE false
const uint8_t LED_ON  = RGB_COMMON_ANODE ? LOW  : HIGH;
const uint8_t LED_OFF = RGB_COMMON_ANODE ? HIGH : LOW;

// --- Servo Gate Angle Presets (0-180 deg) ---
const uint8_t URBAN_OPEN_ANGLE      = 0;
const uint8_t URBAN_CLOSED_ANGLE    = 90;
const uint8_t RURAL_OPEN_ANGLE      = 0;
const uint8_t RURAL_CLOSED_ANGLE    = 90;
const uint8_t STORAGE_STANDBY_ANGLE = 0;
const uint8_t STORAGE_DIVERT_ANGLE  = 45;
const uint8_t STORAGE_OPEN_ANGLE    = 90;

// --- Board 2 Relay Bit Masks ---
const uint8_t RELAY_BIT_RIVER1      = (1 << 0);  // Board 2 D6: Normal River Pump 1
const uint8_t RELAY_BIT_RIVER2      = (1 << 1);  // Board 2 D7: Normal River Pump 2
const uint8_t RELAY_BIT_FLOOD_MAKER = (1 << 2);  // Board 2 D0: 12V Flood-Maker Pump

// --- Timing & Passive Buzzer Constants ---
const uint32_t ULTRASONIC_INTERVAL_MS = 95;
const uint32_t RAIN_INTERVAL_MS       = 250;
const uint32_t BMP_INTERVAL_MS        = 1800;
const uint32_t SERIAL_LOG_INTERVAL_MS = 2000;
const uint32_t ESCALATE_DEBOUNCE_MS   = 320;
const uint32_t DEESCALATE_DEBOUNCE_MS = 1800;
const uint32_t GATE_TEST_DURATION_MS  = 8000;
const uint32_t SIREN_TEST_DURATION_MS = 2200;

// Choreographed 4-Stage Showcase Simulation Total Duration (24 seconds)
const uint32_t SHOWCASE_STAGE1_MS     = 4000;   // 0-4s   : Storm Front Approaching
const uint32_t SHOWCASE_STAGE2_MS     = 11000;  // 4-11s  : Warning Zone (Divert 45 deg)
const uint32_t SHOWCASE_STAGE3_MS     = 20000;  // 11-20s : Critical Flood (Walls Closed)
const uint32_t SHOWCASE_TOTAL_MS      = 24000;  // 20-24s : All-Clear Recovery

const uint16_t BUZZER_WARN_FREQ_HZ    = 2200;
const uint32_t BUZZER_WARN_ON_MS      = 240;
const uint32_t BUZZER_WARN_OFF_MS     = 760;
const uint16_t BUZZER_FLOOD_FREQ_LOW  = 2400;
const uint16_t BUZZER_FLOOD_FREQ_HIGH = 3200;
const uint32_t BUZZER_FLOOD_SWEEP_MS  = 260;

// ============================================================================
// 2. EEPROM-PERSISTED CALIBRATION, RELAY MODE & ADMIN PIN CONFIG
// ============================================================================

const uint32_t CFG_MAGIC = 0xA55A2030UL;

struct __attribute__((packed)) CalibrationConfig {
  uint32_t magic;
  float    warnDistCm;            // Warning threshold distance (e.g. 6.3 cm: 6.3 -> 4.0 = WARNING)
  float    floodDistCm;           // Flood threshold distance   (e.g. 4.0 cm: 4.0 -> 0.0 = FLOOD)
  float    hystCm;                // Step-down hysteresis (cm)
  float    rainDetectPct;         // Rain threshold % to flag RAINING
  float    pressDropWarnHpa;      // Barometric drop (hPa) for storm warning
  uint16_t floodSimSec;           // Max runtime for 12V Wet Flood Sim pump (sec)
  uint8_t  normalFlowEnabled;     // 1 = Run 2x Normal River Pumps in Normal/Warning, 0 = OFF
  uint8_t  visitorButtonsEnabled; // 1 = Visitor Push Buttons active, 0 = Locked
  uint8_t  relayDriveMode;        // 0 = Open-Drain LOW (default), 1 = Push-Pull LOW, 2 = Active-HIGH
  uint8_t  autoCutSimOnFlood;     // 1 = Auto-stop 12V inflow 3s after Flood hits (prevents overflow!)
  uint8_t  visBtn1ShowcaseMode;   // 0 = Btn1 runs Wet 12V Sim, 1 = Btn1 runs 4-Stage Showcase Sim
  uint8_t  showcaseUsePumps;      // 0 = Safe Dry Showcase (gates/lights/siren only), 1 = Run pumps too
  char     adminPin[16];          // Custom Admin App PIN (4-12 chars)
  uint8_t  checksum;
};

CalibrationConfig cfg;

uint8_t computeChecksum(const uint8_t* data, size_t len) {
  uint8_t cs = 0;
  for (size_t i = 0; i < len; i++) cs ^= data[i];
  return cs;
}

void setDefaultCalibrationValues() {
  cfg.magic                 = CFG_MAGIC;
  cfg.warnDistCm            = 6.3f;
  cfg.floodDistCm           = 4.0f;
  cfg.hystCm                = 0.4f;
  cfg.rainDetectPct         = 35.0f;
  cfg.pressDropWarnHpa      = 1.5f;
  cfg.floodSimSec           = 15;
  cfg.normalFlowEnabled     = 0;   // Start OFF safely until Admin enables river pumps!
  cfg.visitorButtonsEnabled = 1;
  cfg.relayDriveMode        = RELAY_DRIVE_OPENDRAIN_LOW;
  cfg.autoCutSimOnFlood     = 1;   // Prevent tabletop water overflow!
  cfg.visBtn1ShowcaseMode   = 0;
  cfg.showcaseUsePumps      = 0;
}

void setDefaultConfig() {
  setDefaultCalibrationValues();
  memset(cfg.adminPin, 0, sizeof(cfg.adminPin));
  strncpy(cfg.adminPin, DEFAULT_ADMIN_PIN, sizeof(cfg.adminPin) - 1);
  cfg.checksum = computeChecksum(reinterpret_cast<const uint8_t*>(&cfg), sizeof(cfg) - 1);
}

void saveConfigToEEPROM() {
  cfg.magic            = CFG_MAGIC;
  cfg.floodDistCm      = constrain(cfg.floodDistCm, 0.5f, 150.0f);
  cfg.warnDistCm       = constrain(cfg.warnDistCm,  cfg.floodDistCm + 0.3f, 200.0f);
  cfg.hystCm           = constrain(cfg.hystCm,      0.1f, 5.0f);
  cfg.rainDetectPct    = constrain(cfg.rainDetectPct, 10.0f, 95.0f);
  cfg.pressDropWarnHpa = constrain(cfg.pressDropWarnHpa, 0.2f, 20.0f);
  cfg.floodSimSec      = constrain(cfg.floodSimSec, (uint16_t)3, (uint16_t)120);
  if (cfg.relayDriveMode > 2) cfg.relayDriveMode = RELAY_DRIVE_OPENDRAIN_LOW;
  cfg.adminPin[sizeof(cfg.adminPin) - 1] = '\0';
  if (strlen(cfg.adminPin) < 4) {
    memset(cfg.adminPin, 0, sizeof(cfg.adminPin));
    strncpy(cfg.adminPin, DEFAULT_ADMIN_PIN, sizeof(cfg.adminPin) - 1);
  }
  cfg.checksum = computeChecksum(reinterpret_cast<const uint8_t*>(&cfg), sizeof(cfg) - 1);
  EEPROM.put(0, cfg);
  EEPROM.commit();
}

void loadConfigFromEEPROM() {
  EEPROM.get(0, cfg);
  uint8_t expected = computeChecksum(reinterpret_cast<const uint8_t*>(&cfg), sizeof(cfg) - 1);
  cfg.adminPin[sizeof(cfg.adminPin) - 1] = '\0';
  size_t pinLen = strlen(cfg.adminPin);
  if (cfg.magic != CFG_MAGIC || cfg.checksum != expected ||
      isnan(cfg.warnDistCm) || isnan(cfg.floodDistCm) ||
      cfg.warnDistCm <= cfg.floodDistCm || cfg.floodDistCm < 0.5f ||
      pinLen < 4 || pinLen > 12) {
    setDefaultConfig();
    saveConfigToEEPROM();
  }
}

// ============================================================================
// 3. SHARED INTER-BOARD UDP PROTOCOL (Exact Match with Board2_Slave.ino)
// ============================================================================

enum SystemMode : uint8_t {
  MODE_AUTO   = 0,
  MODE_MANUAL = 1
};

enum ThreatLevel : uint8_t {
  THREAT_SAFE    = 0,
  THREAT_WARNING = 1,
  THREAT_FLOOD   = 2
};

enum FloodSimType : uint8_t {
  SIM_NONE     = 0,
  SIM_WET_PUMP = 1,  // Real 12V water surge + sensor-driven response + overflow protection
  SIM_SHOWCASE = 2   // Choreographed 4-stage storm->warn->flood->recovery showcase
};

struct __attribute__((packed)) ControlPacket {
  uint8_t  magic1;          // 0xA5
  uint8_t  magic2;          // 0x5A
  uint16_t seq;
  uint8_t  mode;            // 0=AUTO, 1=MANUAL
  uint8_t  threatLevel;     // 0=SAFE, 1=WARNING, 2=FLOOD
  uint8_t  urbanAngle;      // Gates 1 & 2 (0-180)
  uint8_t  ruralAngle;      // Gates 3 & 4 (0-180)
  uint8_t  storageAngle;    // Storage 2x Gates (0-180)
  uint8_t  relayMask;       // bit0=River1, bit1=River2, bit2=12V Pump
  uint8_t  relayDriveMode;  // 0=OpenDrain LOW, 1=PushPull LOW, 2=Active-HIGH
  uint8_t  checksum;
};

struct __attribute__((packed)) TelemetryAckPacket {
  uint8_t  magic1;          // 0x5A
  uint8_t  magic2;          // 0xA5
  uint16_t ackSeq;
  uint8_t  appliedMode;
  uint8_t  appliedThreat;
  uint8_t  curUrbanAngle;
  uint8_t  curRuralAngle;
  uint8_t  curStorageAngle;
  uint8_t  curRelayMask;
  uint8_t  curDriveMode;
  int8_t   wifiRssi;
  uint8_t  buttonPressId;   // 0=none, 1..4=Visitor Push Button 1..4
  uint16_t buttonEventSeq;
  uint8_t  buttonLiveMask;
  uint32_t slaveUptimeSec;
  uint8_t  checksum;
};

// ============================================================================
// 4. GLOBAL OBJECTS & RUNTIME STATE
// ============================================================================

ESP8266WebServer server(80);
WiFiUDP udp;
Adafruit_BMP085 bmp;

// --- Ultrasonic Non-Blocking ISR ---
volatile uint32_t echoStartUs  = 0;
volatile uint32_t echoPulseUs  = 0;
volatile bool     echoHighSeen = false;
volatile bool     echoReady    = false;
bool              echoPending  = false;
uint32_t          lastTrigMs   = 0;

float   distSamples[5]  = { 25.0f, 25.0f, 25.0f, 25.0f, 25.0f };
uint8_t distSampleIdx   = 0;
bool    ultrasonicValid = false;
float   waterDistCm     = 25.0f;

// --- Rain Sensor ---
uint32_t lastRainMs   = 0;
int      rainRawAdc   = RAIN_RAW_DRY;
float    rainPercent  = 0.0f;
bool     isRaining    = false;
bool     rainInitDone = false;

// --- BMP180 ---
bool     bmpAvailable        = false;
uint32_t lastBmpMs           = 0;
float    pressureHpa         = 1013.25f;
float    baselinePressureHpa = 1013.25f;
float    pressureDropHpa     = 0.0f;
float    temperatureC        = 25.0f;
uint8_t  baselineCount       = 0;
float    baselineAccum       = 0.0f;

// --- Automation & Simulation Engine ---
SystemMode   systemMode        = MODE_AUTO;
ThreatLevel  threatLevel       = THREAT_SAFE;
ThreatLevel  pendingThreat     = THREAT_SAFE;
uint32_t     pendingSinceMs    = 0;
bool         pumpsForceKilled  = false;  // Emergency "ALL PUMPS OFF" override!
char         triggerReason[96] = "Normal River Flow";

FloodSimType simType           = SIM_NONE;
uint32_t     simStartMs        = 0;
uint32_t     simEndMs          = 0;
uint32_t     simFloodHitMs     = 0;
bool         simInflowCut      = false;
uint8_t      showcaseStage     = 0;      // 1..4 during SIM_SHOWCASE
char         simStageLabel[64] = "Idle";

bool         gateTestActive    = false;
uint32_t     gateTestEndMs     = 0;
bool         sirenTestActive   = false;
uint32_t     sirenTestEndMs    = 0;

// Commanded targets
uint8_t cmdUrbanAngle      = URBAN_OPEN_ANGLE;
uint8_t cmdRuralAngle      = RURAL_OPEN_ANGLE;
uint8_t cmdStorageAngle    = STORAGE_STANDBY_ANGLE;
uint8_t cmdRelayMask       = 0;
bool    cmdMasterWarnPump  = false;
uint8_t appliedMasterDrive = 255;

// Manual override targets
uint8_t manUrbanAngle      = URBAN_OPEN_ANGLE;
uint8_t manRuralAngle      = RURAL_OPEN_ANGLE;
uint8_t manStorageAngle    = STORAGE_STANDBY_ANGLE;
uint8_t manRelayMask       = 0;
bool    manMasterWarnPump  = false;

// Passive Buzzer & Alert state
bool     buzzerMuted        = false;
bool     buzzerIsOn         = false;
uint16_t activeToneFreq     = 0;
uint32_t lastBuzzerToggleMs = 0;
bool     sirenHighPitch     = false;

// Active Flood Defence (Board 2) Link State
IPAddress slaveIP             = AP_BCAST_IP;
bool      slaveIpLearned      = false;
uint16_t  txSeq               = 0;
uint32_t  lastUdpSendMs       = 0;
bool      cmdDirty            = true;

bool      slaveOnline         = false;
uint32_t  lastSlaveAckMs      = 0;
uint8_t   slaveUrbanAngle     = 0;
uint8_t   slaveRuralAngle     = 0;
uint8_t   slaveStorageAngle   = 0;
uint8_t   slaveRelayMask      = 0;
int8_t    slaveRssi           = 0;
uint32_t  slaveUptimeSec      = 0;
uint16_t  lastProcessedBtnSeq = 0;
bool      btnSeqSynced        = false;
char      lastVisitorAction[56] = "Ready for visitor interaction";

uint32_t  lastSerialLogMs     = 0;
char      serialCmdBuf[24];
uint8_t   serialCmdLen        = 0;

// ============================================================================
// 5. PUBLIC VISITOR EXHIBITION WEBSITE (http://192.168.4.1/)
// ============================================================================

static const char VISITOR_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1.0">
<title>AquaShield — Active Flood Defence Live Display</title>
<style>
  :root{
    --bg:#08111f;--card:#101c30;--card2:#162540;--border:#233758;
    --text:#eaf2ff;--muted:#90a6c9;--accent:#38bdf8;
    --safe:#22c55e;--warn:#f59e0b;--flood:#ef4444;
  }
  *{box-sizing:border-box;margin:0;padding:0;font-family:system-ui,-apple-system,Segoe UI,Roboto,sans-serif;}
  body{background:var(--bg);color:var(--text);padding:16px;max-width:980px;margin:auto;line-height:1.45;}
  header{display:flex;flex-wrap:wrap;justify-content:space-between;align-items:center;gap:10px;
    background:linear-gradient(135deg,#10203a,#0d172a);border:1px solid var(--border);
    border-radius:16px;padding:16px 20px;margin-bottom:14px;}
  header h1{font-size:1.32rem;letter-spacing:.3px;}
  header p{font-size:.83rem;color:var(--muted);}
  .hdr-badges{display:flex;flex-wrap:wrap;gap:8px;align-items:center;}
  .pill{padding:6px 12px;border-radius:999px;font-size:.76rem;font-weight:800;letter-spacing:.4px;border:1px solid var(--border);}
  .pill.on{background:rgba(34,197,94,.16);border-color:rgba(34,197,94,.55);color:var(--safe);}
  .pill.off{background:rgba(239,68,68,.16);border-color:rgba(239,68,68,.55);color:#ff7b7b;}
  .pill.live{background:rgba(56,189,248,.14);border-color:rgba(56,189,248,.45);color:var(--accent);}

  /* SIMULATION PROGRESS BAR */
  #simBanner{display:none;background:rgba(56,189,248,.13);border:1px solid rgba(56,189,248,.5);
    border-radius:14px;padding:12px 16px;margin-bottom:14px;}
  .sim-top{display:flex;justify-content:space-between;align-items:center;font-size:.85rem;font-weight:700;color:var(--accent);margin-bottom:6px;}
  .sim-bar{height:7px;background:#0a1526;border-radius:99px;overflow:hidden;}
  .sim-fill{height:100%;background:var(--accent);width:0%;transition:width .4s;}

  /* WARNING ALERT SECTION */
  #warnSection{display:none;margin-bottom:16px;}
  .warn-banner{background:rgba(245,158,11,.18);border:2px solid var(--warn);border-radius:16px;padding:17px 20px;}
  .warn-badge{display:inline-block;background:var(--warn);color:#1d1200;font-size:.75rem;font-weight:800;
    padding:4px 10px;border-radius:999px;letter-spacing:.7px;margin-bottom:8px;}
  .warn-banner h2{font-size:1.25rem;color:#fcd34d;margin-bottom:5px;}
  .warn-banner p{font-size:.92rem;color:#fef3c7;}

  /* FLOOD EMERGENCY SECTION */
  #floodSection{display:none;margin-bottom:16px;}
  .flood-banner{background:rgba(239,68,68,.22);border:2px solid var(--flood);border-radius:16px;
    padding:18px 20px;margin-bottom:12px;animation:alarmGlow 1.1s infinite;}
  @keyframes alarmGlow{0%,100%{box-shadow:0 0 0 0 rgba(239,68,68,.4);}50%{box-shadow:0 0 24px 3px rgba(239,68,68,.6);}}
  .flood-badge{display:inline-block;background:var(--flood);color:#fff;font-size:.75rem;font-weight:800;
    padding:4px 10px;border-radius:999px;letter-spacing:.8px;margin-bottom:8px;}
  .flood-banner h2{font-size:1.35rem;color:#ff8080;margin-bottom:6px;}
  .flood-banner p{font-size:.95rem;color:#ffe2e2;}
  .todo-card{background:#1b1218;border:1px solid rgba(239,68,68,.55);border-radius:16px;padding:18px 20px;}
  .todo-card h3{font-size:1.05rem;color:#fca5a5;margin-bottom:10px;letter-spacing:.3px;}
  .todo-grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(210px,1fr));gap:10px;}
  .todo-item{background:rgba(239,68,68,.1);border:1px solid rgba(239,68,68,.3);border-radius:12px;padding:11px 13px;}
  .todo-item b{display:block;font-size:.88rem;color:#fff;margin-bottom:3px;}
  .todo-item span{font-size:.8rem;color:#f3c4c4;}

  .grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(205px,1fr));gap:12px;margin-bottom:16px;}
  .card{background:var(--card);border:1px solid var(--border);border-radius:15px;padding:16px;}
  .card h3{font-size:.78rem;text-transform:uppercase;letter-spacing:.8px;color:var(--muted);margin-bottom:8px;}
  .metric{font-size:2rem;font-weight:800;letter-spacing:-.5px;}
  .unit{font-size:.95rem;color:var(--muted);font-weight:500;margin-left:3px;}
  .meta{font-size:.8rem;color:var(--muted);margin-top:6px;}
  .rain-yes{color:#38bdf8;font-weight:800;}
  .rain-no{color:var(--safe);font-weight:800;}

  .panel{background:var(--card);border:1px solid var(--border);border-radius:16px;padding:18px;margin-bottom:16px;}
  .panel h2{font-size:1.02rem;margin-bottom:12px;display:flex;justify-content:space-between;align-items:center;flex-wrap:wrap;gap:8px;}
  .gates{display:grid;grid-template-columns:repeat(auto-fit,minmax(175px,1fr));gap:10px;}
  .gate{background:var(--card2);border:1px solid var(--border);border-radius:12px;padding:12px;}
  .gate-name{font-size:.86rem;font-weight:700;margin-bottom:5px;}
  .gate-zone{font-size:.74rem;color:var(--muted);margin-bottom:8px;}
  .gbadge{display:inline-block;padding:4px 10px;border-radius:999px;font-size:.74rem;font-weight:800;}
  .g-open{background:rgba(34,197,94,.16);color:var(--safe);border:1px solid rgba(34,197,94,.45);}
  .g-closed{background:rgba(239,68,68,.18);color:#ff7b7b;border:1px solid rgba(239,68,68,.5);}
  .g-divert{background:rgba(56,189,248,.18);color:var(--accent);border:1px solid rgba(56,189,248,.5);}
  .g-standby{background:rgba(148,163,184,.16);color:#cbd5e1;border:1px solid rgba(148,163,184,.35);}

  .btn-guide{display:grid;grid-template-columns:repeat(auto-fit,minmax(190px,1fr));gap:9px;margin-top:8px;}
  .bchip{background:var(--card2);border:1px solid var(--border);border-radius:10px;padding:10px 12px;font-size:.8rem;}
  .bchip b{color:var(--accent);display:block;margin-bottom:2px;}
  footer{display:flex;justify-content:space-between;flex-wrap:wrap;gap:8px;font-size:.78rem;color:var(--muted);padding:4px 2px;}
  footer a{color:var(--accent);text-decoration:none;font-weight:600;}
</style>
</head>
<body>
<header>
  <div>
    <h1>&#x1F30A; AquaShield Automated Flood Defence</h1>
    <p>Live Environmental Telemetry &amp; Smart Flood-Gate Exhibition Display</p>
  </div>
  <div class="hdr-badges">
    <span id="defBadge" class="pill off">ACTIVE FLOOD DEFENCE: OFFLINE</span>
    <span id="liveBadge" class="pill live">NORMAL FLOW</span>
  </div>
</header>

<!-- LIVE FLOOD SIMULATION PROGRESS BANNER -->
<section id="simBanner">
  <div class="sim-top">
    <span id="simTitle">&#x26C8;&#xFE0F; Live Flood Simulation Active</span>
    <span id="simRemTxt">--s</span>
  </div>
  <div class="sim-bar"><div id="simFill" class="sim-fill"></div></div>
</section>

<!-- WARNING ALERT -->
<section id="warnSection">
  <div class="warn-banner">
    <span class="warn-badge">WARNING LEVEL REACHED</span>
    <h2>&#x26A0;&#xFE0F; FLOOD WARNING — RISING WATER DETECTED</h2>
    <p id="warnMsg">Water level has entered the Warning Zone! The Warning Drainage Pump is ON, Storage Area diversion gates are open halfway (45&deg;), and city alerts are active.</p>
  </div>
</section>

<!-- CRITICAL FLOOD ALERT + WHAT TO DO -->
<section id="floodSection">
  <div class="flood-banner">
    <span class="flood-badge">FLOOD STATE: CRITICAL EMERGENCY</span>
    <h2>&#x1F6A8; CRITICAL FLOOD ALERT — ALL DEFENCES ACTIVE</h2>
    <p id="alertMsg">Flood limit crossed! All 4 Urban &amp; Rural flood walls are CLOSED, Storage Area gates are FULLY OPEN, ALL water pumps are ON, and the City Siren is active.</p>
  </div>
  <div class="todo-card">
    <h3>&#x1F6DF; WHAT TO DO RIGHT NOW — CITIZEN SAFETY INSTRUCTIONS</h3>
    <div class="todo-grid">
      <div class="todo-item">
        <b>1. Move to Higher Ground</b>
        <span>Immediately evacuate low-lying Red Zone and riverbank areas toward elevated safe terrain.</span>
      </div>
      <div class="todo-item">
        <b>2. Stay Clear of Gates &amp; Spillways</b>
        <span>Do not approach closed Urban/Rural flood walls, the Glory Hole diversion, or the Storage Basin.</span>
      </div>
      <div class="todo-item">
        <b>3. Avoid Water &amp; Electricity</b>
        <span>Never walk or drive through moving floodwater. Turn off home main power switches if safe.</span>
      </div>
      <div class="todo-item">
        <b>4. Wait for Official All-Clear</b>
        <span>Keep drinking water, torch, and phone ready. Return home only after AquaShield clears the alert.</span>
      </div>
    </div>
  </div>
</section>

<section class="grid">
  <div class="card">
    <h3>Temperature (BMP180)</h3>
    <div><span id="tempVal" class="metric">--</span><span class="unit">&deg;C</span></div>
    <div class="meta">Live ambient air temperature</div>
  </div>
  <div class="card">
    <h3>Atmospheric Pressure</h3>
    <div><span id="pressVal" class="metric">--</span><span class="unit">hPa</span></div>
    <div id="pressMeta" class="meta">Barometric baseline steady</div>
  </div>
  <div class="card">
    <h3>Rainfall Sensor</h3>
    <div><span id="rainState" class="metric" style="font-size:1.55rem">CHECKING...</span></div>
    <div id="rainMeta" class="meta">Intensity: 0%</div>
  </div>
  <div class="card">
    <h3>Water Sensor Distance</h3>
    <div><span id="waterVal" class="metric">--</span><span class="unit">cm</span></div>
    <div id="waterMeta" class="meta">Lower cm = Higher water</div>
  </div>
</section>

<section class="panel">
  <h2>All Flood &amp; Storage Gate Status <span id="flowTag" style="font-size:.78rem;color:var(--muted)">Standby</span></h2>
  <div class="gates">
    <div class="gate"><div class="gate-name">Gate 1 — Urban North</div><div class="gate-zone">Urban Flood Wall (Servo 1)</div><span id="g1" class="gbadge g-open">OPEN (0&deg;)</span></div>
    <div class="gate"><div class="gate-name">Gate 2 — Urban South</div><div class="gate-zone">Urban Flood Wall (Servo 2)</div><span id="g2" class="gbadge g-open">OPEN (0&deg;)</span></div>
    <div class="gate"><div class="gate-name">Gate 3 — Rural West</div><div class="gate-zone">Rural Flood Wall (Servo 3)</div><span id="g3" class="gbadge g-open">OPEN (0&deg;)</span></div>
    <div class="gate"><div class="gate-name">Gate 4 — Rural East</div><div class="gate-zone">Rural Flood Wall (Servo 4)</div><span id="g4" class="gbadge g-open">OPEN (0&deg;)</span></div>
    <div class="gate"><div class="gate-name">Storage Gate A</div><div class="gate-zone">AquaShield Deep Basin (Servo 5)</div><span id="g5" class="gbadge g-standby">STANDBY (0&deg;)</span></div>
    <div class="gate"><div class="gate-name">Storage Gate B</div><div class="gate-zone">Glory Hole Intake (Servo 6)</div><span id="g6" class="gbadge g-standby">STANDBY (0&deg;)</span></div>
  </div>
</section>

<section class="panel">
  <h2>Try the Interactive Model Buttons! <span id="lastBtnTxt" style="font-size:.76rem;color:var(--accent)"></span></h2>
  <div class="btn-guide">
    <div class="bchip"><b>Button 1: Simulate Flood</b>Triggers a live flood simulation so you can watch AquaShield defend the city!</div>
    <div class="bchip"><b>Button 2: Normal River / Reset</b>Stops flood simulation and restores calm normal river state.</div>
    <div class="bchip"><b>Button 3: Test All Gates</b>Demonstrates all 4 Flood Walls closing and 2 Storage Gates opening.</div>
    <div class="bchip"><b>Button 4: City Alarm Test / Mute</b>Tests the city passive buzzer siren or mutes an active alarm.</div>
  </div>
</section>

<footer>
  <span>AquaShield Smart Flood Defence Exhibition Portal</span>
  <a href="/admin">Admin App Login &rarr;</a>
</footer>

<script>
let busy = false;
function setWallGate(id, deg){
  const el = document.getElementById(id);
  if(deg >= 60){ el.textContent = 'CLOSED — PROTECTING ('+deg+'\u00b0)'; el.className = 'gbadge g-closed'; }
  else if(deg >= 20){ el.textContent = 'PARTIAL ('+deg+'\u00b0)'; el.className = 'gbadge g-divert'; }
  else { el.textContent = 'OPEN ('+deg+'\u00b0)'; el.className = 'gbadge g-open'; }
}
function setStorageGate(id, deg){
  const el = document.getElementById(id);
  if(deg >= 65){ el.textContent = 'FULLY OPEN — STORING ('+deg+'\u00b0)'; el.className = 'gbadge g-divert'; }
  else if(deg >= 20){ el.textContent = 'DIVERTING ('+deg+'\u00b0)'; el.className = 'gbadge g-divert'; }
  else { el.textContent = 'STANDBY ('+deg+'\u00b0)'; el.className = 'gbadge g-standby'; }
}

async function pollVisitor(){
  if(busy) return;
  busy = true;
  try{
    const r = await fetch('/api/visitor', {cache:'no-store'});
    if(r.ok){
      const d = await r.json();
      const db = document.getElementById('defBadge');
      db.textContent = d.defenceOnline ? 'ACTIVE FLOOD DEFENCE: ONLINE' : 'ACTIVE FLOOD DEFENCE: OFFLINE';
      db.className = 'pill ' + (d.defenceOnline ? 'on' : 'off');

      document.getElementById('simBanner').style.display = d.simActive ? 'block' : 'none';
      if(d.simActive){
        document.getElementById('simTitle').textContent = '\u26C8\uFE0F ' + d.simLabel;
        document.getElementById('simRemTxt').textContent = d.simRem + 's left';
        document.getElementById('simFill').style.width = d.simPct + '%';
      }

      document.getElementById('tempVal').textContent = d.bmpOk ? d.tempC.toFixed(1) : 'N/A';
      document.getElementById('pressVal').textContent = d.bmpOk ? d.pressHpa.toFixed(1) : 'N/A';
      document.getElementById('pressMeta').textContent = d.bmpOk
        ? ('Change vs baseline: ' + (d.pressDrop > 0 ? '-' : '+') + Math.abs(d.pressDrop).toFixed(2) + ' hPa')
        : 'BMP180 disconnected';

      const rs = document.getElementById('rainState');
      rs.textContent = d.isRaining ? 'RAINING' : 'NO RAIN';
      rs.className = 'metric ' + (d.isRaining ? 'rain-yes' : 'rain-no');
      rs.style.fontSize = '1.55rem';
      document.getElementById('rainMeta').textContent = 'Rain intensity: ' + Math.round(d.rainPct) + '%';

      document.getElementById('waterVal').textContent = d.distValid ? d.distCm.toFixed(1) : '--';
      document.getElementById('waterMeta').textContent =
        'Warn: ' + d.warnCm.toFixed(1) + '-' + d.floodCm.toFixed(1) + ' cm | Flood: ' + d.floodCm.toFixed(1) + '-0 cm';

      document.getElementById('warnSection').style.display  = (d.threat === 1) ? 'block' : 'none';
      document.getElementById('floodSection').style.display = (d.threat === 2) ? 'block' : 'none';

      const lb = document.getElementById('liveBadge');
      if(d.threat === 2){
        document.getElementById('alertMsg').textContent = d.alertMsg;
        lb.textContent = 'CRITICAL FLOOD'; lb.className = 'pill off'; lb.style.color=''; lb.style.borderColor='';
      } else if(d.threat === 1){
        document.getElementById('warnMsg').textContent = d.alertMsg;
        lb.textContent = 'WARNING ALERT'; lb.className = 'pill live'; lb.style.color='#fcd34d'; lb.style.borderColor='#f59e0b';
      } else {
        lb.textContent = d.simActive ? 'SIMULATION ACTIVE' : 'NORMAL FLOW';
        lb.className = 'pill live'; lb.style.color=''; lb.style.borderColor='';
      }

      setWallGate('g1', d.urban); setWallGate('g2', d.urban);
      setWallGate('g3', d.rural); setWallGate('g4', d.rural);
      setStorageGate('g5', d.storage); setStorageGate('g6', d.storage);

      document.getElementById('flowTag').textContent = d.pumpsKilled ? 'All Pumps Paused'
        : (d.threat === 2 ? 'ALL PUMPS ACTIVE (FLOOD)'
        : (d.warnPumpOn ? 'Warning Pump Active' : (d.normalPumpsOn ? 'Normal River Flow Active' : 'Pumps Standby')));
      document.getElementById('lastBtnTxt').textContent = d.lastBtnMsg;
    }
  }catch(e){}
  busy = false;
}
pollVisitor();
setInterval(pollVisitor, 650);
</script>
</body>
</html>
)rawliteral";

// ============================================================================
// 6. INSTALLABLE ADMIN CONTROL APP (PWA — http://192.168.4.1/admin)
// ============================================================================

static const char MANIFEST_JSON[] PROGMEM = R"rawliteral(
{
  "name": "AquaShield Admin",
  "short_name": "AquaAdmin",
  "start_url": "/admin",
  "display": "standalone",
  "background_color": "#09101d",
  "theme_color": "#0ea5e9"
}
)rawliteral";

static const char ADMIN_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1.0,maximum-scale=1.0,user-scalable=no">
<meta name="theme-color" content="#0ea5e9">
<meta name="apple-mobile-web-app-capable" content="yes">
<link rel="manifest" href="/manifest.json">
<title>AquaShield Admin App</title>
<style>
  :root{
    --bg:#09101d;--card:#111b2e;--card2:#182640;--border:#243757;
    --text:#eaf2ff;--muted:#8fa5c7;--accent:#0ea5e9;
    --safe:#22c55e;--warn:#f59e0b;--flood:#ef4444;
  }
  *{box-sizing:border-box;margin:0;padding:0;font-family:system-ui,-apple-system,Segoe UI,Roboto,sans-serif;}
  body{background:var(--bg);color:var(--text);padding-bottom:78px;max-width:760px;margin:auto;}
  .topbar{position:sticky;top:0;z-index:20;background:rgba(9,16,29,.95);backdrop-filter:blur(8px);
    border-bottom:1px solid var(--border);padding:12px 15px;display:flex;justify-content:space-between;align-items:center;gap:8px;}
  .topbar h1{font-size:1.05rem;}
  .pill{padding:4px 10px;border-radius:999px;font-size:.7rem;font-weight:800;border:1px solid var(--border);background:var(--card2);}
  .pill.ok{color:var(--safe);border-color:rgba(34,197,94,.5);}
  .pill.err{color:var(--flood);border-color:rgba(239,68,68,.5);}
  .wrap{padding:14px;}
  .card{background:var(--card);border:1px solid var(--border);border-radius:14px;padding:14px;margin-bottom:12px;}
  .card h2{font-size:.8rem;text-transform:uppercase;letter-spacing:.7px;color:var(--muted);margin-bottom:10px;display:flex;justify-content:space-between;align-items:center;}
  .row{display:flex;justify-content:space-between;align-items:center;gap:10px;margin-bottom:9px;}
  .row:last-child{margin-bottom:0;}
  .btn{background:var(--card2);color:var(--text);border:1px solid var(--border);border-radius:10px;
    padding:9px 12px;font-size:.8rem;font-weight:700;cursor:pointer;}
  .btn.pri{background:var(--accent);color:#041320;border-color:var(--accent);}
  .btn.ok{background:var(--safe);color:#052210;border-color:var(--safe);}
  .btn.warn{background:var(--warn);color:#1f1302;border-color:var(--warn);}
  .btn.danger{background:var(--flood);color:#fff;border-color:var(--flood);}
  .seg{display:grid;grid-template-columns:1fr 1fr;gap:6px;background:#070d18;padding:4px;border-radius:11px;border:1px solid var(--border);}
  .seg button{padding:9px;border-radius:8px;border:none;background:transparent;color:var(--muted);font-weight:800;font-size:.8rem;cursor:pointer;}
  .seg button.active{background:var(--accent);color:#041320;}
  input[type=range]{width:100%;accent-color:var(--accent);margin:7px 0;}
  input[type=number],input[type=password],select{width:100%;padding:9px 11px;border-radius:9px;border:1px solid var(--border);
    background:#08101e;color:var(--text);font-size:.88rem;}
  .grid2{display:grid;grid-template-columns:1fr 1fr;gap:8px;}
  .kpi{background:var(--card2);border:1px solid var(--border);border-radius:11px;padding:10px 12px;}
  .kpi small{display:block;font-size:.72rem;color:var(--muted);}
  .kpi b{font-size:1.2rem;}
  .zonebar{display:grid;grid-template-columns:1fr 1fr 1fr;gap:6px;margin:10px 0;}
  .zbox{border-radius:9px;padding:8px;text-align:center;font-size:.74rem;font-weight:700;border:1px solid var(--border);}
  .small{font-size:.75rem;color:var(--muted);}
  .qrow{display:flex;gap:6px;margin-top:4px;}
  .qrow .btn{flex:1;padding:6px;font-size:.74rem;}
  .tabpane{display:none;}
  .tabpane.active{display:block;}
  .bottomnav{position:fixed;bottom:0;left:0;right:0;max-width:760px;margin:auto;background:#0c1526;
    border-top:1px solid var(--border);display:grid;grid-template-columns:repeat(3,1fr);padding:6px 8px;gap:6px;z-index:25;}
  .bottomnav button{background:transparent;border:none;color:var(--muted);padding:8px 4px;border-radius:10px;font-size:.78rem;font-weight:700;cursor:pointer;}
  .bottomnav button.active{background:rgba(14,165,233,.18);color:var(--accent);}
  #loginBox{max-width:340px;margin:70px auto;padding:22px;}
  .toast{position:fixed;top:60px;left:50%;transform:translateX(-50%);background:#132b46;border:1px solid var(--accent);
    color:#fff;padding:8px 16px;border-radius:999px;font-size:.8rem;font-weight:700;display:none;z-index:50;}
</style>
</head>
<body>
<div id="toast" class="toast">Saved!</div>

<div id="loginScreen">
  <div id="loginBox" class="card">
    <h2 style="justify-content:center;font-size:1rem;color:var(--text);margin-bottom:6px">&#x1F510; AquaShield Admin App</h2>
    <p class="small" style="text-align:center;margin-bottom:14px">Enter Admin PIN to manage gates, pumps &amp; calibration.</p>
    <input id="pinInput" type="password" inputmode="numeric" placeholder="Admin PIN (default: 1234)" style="margin-bottom:10px;text-align:center;font-size:1.1rem;letter-spacing:4px">
    <button class="btn pri" style="width:100%" onclick="doLogin()">Unlock Admin App</button>
    <p id="loginErr" class="small" style="color:var(--flood);text-align:center;margin-top:8px"></p>
    <p class="small" style="text-align:center;margin-top:14px"><a href="/" style="color:var(--accent);text-decoration:none">&larr; Back to Visitor Website</a></p>
  </div>
</div>

<div id="appShell" style="display:none">
  <div class="topbar">
    <div>
      <h1>&#x1F6E1;&#xFE0F; AquaShield Admin</h1>
      <div id="subThreat" class="small">State: NORMAL</div>
    </div>
    <div style="display:flex;gap:6px;align-items:center">
      <span id="defPill" class="pill err">DEFENCE OFF</span>
      <a href="/" class="btn" style="padding:5px 9px;font-size:.72rem;text-decoration:none">Visitor UI</a>
    </div>
  </div>

  <div class="wrap">
    <!-- TAB 1: CONTROL & UPGRADED FLOOD SIMULATION -->
    <div id="pane-ctrl" class="tabpane active">
      <div class="card">
        <h2>Mode &amp; Emergency Master Controls</h2>
        <div class="seg" style="margin-bottom:10px">
          <button id="mAuto" class="active" onclick="apiPost('/api/mode',{mode:0})">AUTO DEFENCE</button>
          <button id="mMan" onclick="apiPost('/api/mode',{mode:1})">MANUAL OVERRIDE</button>
        </div>
        <div class="grid2">
          <button id="killBtn" class="btn" onclick="toggleKillPumps()">&#x26D4; All Pumps: ALLOWED</button>
          <button id="muteBtn" class="btn" onclick="toggleMute()">&#x1F50A; City Siren: ON</button>
        </div>
        <div class="grid2" style="margin-top:8px">
          <button id="normFlowBtn" class="btn" onclick="toggleNormalFlow()">Normal River: OFF</button>
          <button id="visLockBtn" class="btn" onclick="toggleVisButtons()">Visitor Btns: UNLOCKED</button>
        </div>
      </div>

      <div class="card">
        <h2>&#x26C8;&#xFE0F; Flood Simulation Studio <span id="simTag" class="small" style="color:var(--accent)">IDLE</span></h2>
        <div class="grid2" style="margin-bottom:8px">
          <button id="wetSimBtn" class="btn danger" onclick="startSim(1)">&#x1F4A7; Wet 12V Pump Sim</button>
          <button id="showSimBtn" class="btn pri" onclick="startSim(2)">&#x1F3AC; 4-Stage Showcase Sim</button>
        </div>
        <p id="simDesc" class="small"><b>Wet Sim:</b> Surges 12V pump with automatic overflow cutoff. <b>Showcase Sim:</b> Full 24s Storm &rarr; Warning &rarr; Flood &rarr; Recovery demo (works even without water!).</p>
      </div>

      <div class="card">
        <h2>All 4 Water Pumps (Tap Any Button Anytime!) <span id="modeLock1" class="small">AUTO</span></h2>
        <div class="row">
          <div><b>Master Warning Pump (Board 1 — D3)</b><div class="small">ON in Warning &amp; Flood</div></div>
          <button id="rmBtn" class="btn" onclick="toggleMasterPump()">OFF</button>
        </div>
        <div class="row">
          <div><b>Relay 1: Normal River Pump 1 (D6)</b><div class="small">3-5V Submersible</div></div>
          <button id="r1Btn" class="btn" onclick="toggleRelay(0)">OFF</button>
        </div>
        <div class="row">
          <div><b>Relay 2: Normal River Pump 2 (D7)</b><div class="small">3-5V Submersible</div></div>
          <button id="r2Btn" class="btn" onclick="toggleRelay(1)">OFF</button>
        </div>
        <div class="row">
          <div><b>Relay 3: 12V High-Pressure Pump (D0)</b><div class="small">Flood-Maker / Defence</div></div>
          <button id="r3Btn" class="btn" onclick="toggleRelay(2)">OFF</button>
        </div>
      </div>

      <div class="card">
        <h2>6x Servo Gates (Tap or Slide Anytime!) <span id="modeLock2" class="small">AUTO</span></h2>
        <div style="margin-bottom:12px">
          <div class="row" style="margin-bottom:2px"><b>Urban Flood Gates 1 &amp; 2 (D1)</b><b id="uAng" style="color:var(--accent)">0&deg;</b></div>
          <input id="uSl" type="range" min="0" max="180" value="0" oninput="uAng.innerHTML=this.value+'&deg;'" onchange="apiPost('/api/manual',{autoMan:1,urban:this.value})">
          <div class="qrow">
            <button class="btn" onclick="setGate('urban',0)">Open 0&deg;</button>
            <button class="btn" onclick="setGate('urban',45)">45&deg;</button>
            <button class="btn" onclick="setGate('urban',90)">Close 90&deg;</button>
          </div>
        </div>
        <div style="margin-bottom:12px">
          <div class="row" style="margin-bottom:2px"><b>Rural Flood Gates 3 &amp; 4 (D2)</b><b id="rAng" style="color:var(--accent)">0&deg;</b></div>
          <input id="rSl" type="range" min="0" max="180" value="0" oninput="rAng.innerHTML=this.value+'&deg;'" onchange="apiPost('/api/manual',{autoMan:1,rural:this.value})">
          <div class="qrow">
            <button class="btn" onclick="setGate('rural',0)">Open 0&deg;</button>
            <button class="btn" onclick="setGate('rural',45)">45&deg;</button>
            <button class="btn" onclick="setGate('rural',90)">Close 90&deg;</button>
          </div>
        </div>
        <div>
          <div class="row" style="margin-bottom:2px"><b>Storage Area Gates A &amp; B (D5)</b><b id="sAng" style="color:var(--accent)">0&deg;</b></div>
          <input id="sSl" type="range" min="0" max="180" value="0" oninput="sAng.innerHTML=this.value+'&deg;'" onchange="apiPost('/api/manual',{autoMan:1,storage:this.value})">
          <div class="qrow">
            <button class="btn" onclick="setGate('storage',0)">Standby 0&deg;</button>
            <button class="btn" onclick="setGate('storage',45)">Divert 45&deg;</button>
            <button class="btn" onclick="setGate('storage',90)">Full Open 90&deg;</button>
          </div>
        </div>
      </div>
    </div>

    <!-- TAB 2: CALIBRATION & SIMULATION SETTINGS -->
    <div id="pane-cal" class="tabpane">
      <div class="card">
        <h2>Live Ultrasonic Distance (Lower cm = Higher Water!)</h2>
        <div class="grid2" style="margin-bottom:8px">
          <div class="kpi"><small>Live Sensor Distance</small><b id="calLiveDist" style="color:var(--accent)">-- cm</b></div>
          <div class="kpi"><small>Active Zone Right Now</small><b id="calZoneNow">NORMAL</b></div>
        </div>
        <div class="zonebar">
          <div class="zbox" style="background:rgba(34,197,94,.14);border-color:rgba(34,197,94,.4);color:var(--safe)">NORMAL<br><span id="zNorm">&gt; 6.3 cm</span></div>
          <div class="zbox" style="background:rgba(245,158,11,.15);border-color:rgba(245,158,11,.45);color:var(--warn)">WARNING<br><span id="zWarn">6.3 - 4.0 cm</span></div>
          <div class="zbox" style="background:rgba(239,68,68,.18);border-color:rgba(239,68,68,.5);color:#ff8080">FLOOD<br><span id="zFlood">4.0 - 0.0 cm</span></div>
        </div>
        <div class="grid2">
          <button class="btn warn" onclick="quickCal('warn')">&#x1F4CF; Capture WARNING Level</button>
          <button class="btn danger" onclick="quickCal('flood')">&#x1F6A8; Capture FLOOD Limit</button>
        </div>
      </div>

      <div class="card">
        <h2>Set Exact Limits &amp; Flood Sim Options (EEPROM Saved)</h2>
        <div class="grid2" style="margin-bottom:8px">
          <div><label class="small">Warning Level (cm, e.g. 6.3)</label><input id="inWarn" type="number" step="0.1"></div>
          <div><label class="small">Flood Limit (cm, e.g. 4.0 &rarr; 0)</label><input id="inFlood" type="number" step="0.1"></div>
          <div><label class="small">Hysteresis Band (cm)</label><input id="inHyst" type="number" step="0.1"></div>
          <div><label class="small">Rain Trigger (%)</label><input id="inRain" type="number" step="1"></div>
          <div><label class="small">Pressure Drop Warn (hPa)</label><input id="inPress" type="number" step="0.1"></div>
          <div><label class="small">Wet Sim Max Time (sec)</label><input id="inSimSec" type="number" step="1"></div>
        </div>
        <div class="grid2" style="margin-bottom:8px">
          <div>
            <label class="small">Wet Sim Overflow Auto-Cut</label>
            <select id="inAutoCut"><option value="1">Auto-Stop 12V When Flood Hits</option><option value="0">Run Full Timer</option></select>
          </div>
          <div>
            <label class="small">Visitor Button 1 Action</label>
            <select id="inBtn1Mode"><option value="0">Wet 12V Pump Sim</option><option value="1">4-Stage Showcase Sim</option></select>
          </div>
        </div>
        <div style="margin-bottom:10px">
          <label class="small">4-Stage Showcase Pump Mode</label>
          <select id="inShowPumps"><option value="0">Dry-Safe Showcase (Gates, Lights &amp; Siren Only)</option><option value="1">Wet Showcase (Run Pumps Too)</option></select>
        </div>
        <div class="grid2">
          <button class="btn ok" onclick="saveManualCal()">&#x1F4BE; Save All Settings</button>
          <button class="btn" onclick="apiPost('/api/rezero',{ok:1},'BMP180 Re-Zeroed!')">Re-Zero BMP180</button>
        </div>
      </div>
    </div>

    <!-- TAB 3: RELAY HARDWARE FIX, PIN CHANGER & DIAGNOSTICS -->
    <div id="pane-diag" class="tabpane">
      <div class="card">
        <h2>&#x26A1; Relay Signal Polarity Fix (No Rewiring Needed!)</h2>
        <p class="small" style="margin-bottom:8px">If your 5V relay LED stays ON when switched OFF, keep <b>Open-Drain Active-LOW</b> selected (or switch to <b>Active-HIGH</b> if your relay triggers on HIGH).</p>
        <select id="relayModeSel" onchange="changeRelayMode(this.value)">
          <option value="0">Open-Drain Active-LOW (Recommended Fix for 5V Relays!)</option>
          <option value="2">Active-HIGH (HIGH = ON, LOW = OFF)</option>
          <option value="1">Standard Push-Pull Active-LOW</option>
        </select>
      </div>

      <div class="card">
        <h2>&#x1F511; Change Admin PIN (Saved in Flash)</h2>
        <div style="display:grid;gap:8px;margin-bottom:10px">
          <div><label class="small">Current PIN</label><input id="curPinIn" type="password" inputmode="numeric" placeholder="Enter current PIN"></div>
          <div class="grid2">
            <div><label class="small">New PIN (4-12 chars)</label><input id="newPinIn" type="password" inputmode="numeric" maxlength="12" placeholder="New PIN"></div>
            <div><label class="small">Confirm New PIN</label><input id="cnfPinIn" type="password" inputmode="numeric" maxlength="12" placeholder="Confirm PIN"></div>
          </div>
        </div>
        <div class="grid2">
          <button class="btn pri" onclick="changeAdminPin()">Update Admin PIN</button>
          <button class="btn danger" onclick="doLogout()">&#x1F512; Lock / Logout</button>
        </div>
        <p id="pinMsg" class="small" style="margin-top:8px">Forgot PIN? Connect Board 1 to USB Serial Monitor (115200) and send <b>RESETPIN</b>.</p>
      </div>

      <div class="card">
        <h2>Sensors &amp; Active Flood Defence Diagnostics</h2>
        <div class="grid2">
          <div class="kpi"><small>Ultrasonic Distance</small><b id="dWater">--</b></div>
          <div class="kpi"><small>Rain Sensor (ADC)</small><b id="dRain">--</b></div>
          <div class="kpi"><small>Temperature</small><b id="dTemp">--</b></div>
          <div class="kpi"><small>Pressure (&Delta; Drop)</small><b id="dPress">--</b></div>
          <div class="kpi"><small>Defence Unit &amp; RSSI</small><b id="dDef" style="font-size:.95rem">--</b></div>
          <div class="kpi"><small>Last Visitor Button</small><b id="dBtn" style="font-size:.88rem">--</b></div>
        </div>
        <p id="dReason" class="small" style="margin-top:10px">Reason: --</p>
      </div>
    </div>
  </div>

  <nav class="bottomnav">
    <button id="nav-ctrl" class="active" onclick="openTab('ctrl')">&#x1F3AE; Control</button>
    <button id="nav-cal"  onclick="openTab('cal')">&#x1F4CF; Calibration</button>
    <button id="nav-diag" onclick="openTab('diag')">&#x2699;&#xFE0F; Relay &amp; PIN</button>
  </nav>
</div>

<script>
let PIN = sessionStorage.getItem('aq_pin') || '';
let st = {mode:0, muted:false, relays:0, warnPump:false, simType:0, normFlow:0, visBtns:1, killed:false};
let calLoaded = false, pollBusy = false, actionSeq = 0;
let drag = {u:false, r:false, s:false};

[['uSl','u'],['rSl','r'],['sSl','s']].forEach(([id,k])=>{
  const el = document.getElementById(id);
  el.addEventListener('pointerdown', ()=>drag[k]=true);
  el.addEventListener('pointerup',   ()=>setTimeout(()=>drag[k]=false, 250));
  el.addEventListener('pointercancel', ()=>drag[k]=false);
});

function showToast(msg){
  const t = document.getElementById('toast');
  t.textContent = msg; t.style.display = 'block';
  setTimeout(()=>t.style.display='none', 1900);
}

function openTab(name){
  ['ctrl','cal','diag'].forEach(t=>{
    document.getElementById('pane-'+t).classList.toggle('active', t===name);
    document.getElementById('nav-'+t).classList.toggle('active', t===name);
  });
}

async function doLogin(){
  const p = document.getElementById('pinInput').value.trim();
  const r = await fetch('/api/admin/status?pin=' + encodeURIComponent(p));
  if(r.ok){
    PIN = p; sessionStorage.setItem('aq_pin', PIN);
    loginScreen.style.display = 'none'; appShell.style.display = 'block';
    updateAdminUI(await r.json());
  } else {
    loginErr.textContent = 'Incorrect Admin PIN!';
  }
}

async function apiPost(url, obj, toastMsg){
  actionSeq++;
  obj.pin = PIN;
  const body = new URLSearchParams(obj).toString();
  try{
    const r = await fetch(url, {method:'POST', headers:{'Content-Type':'application/x-www-form-urlencoded'}, body});
    if(r.ok){
      if(toastMsg) showToast(toastMsg);
      calLoaded = false;
      await pollAdmin(true);
    }
  }catch(e){}
}

// Instant 1-tap override: switches cleanly to Manual Mode if currently in Auto!
function setGate(k, val){ const p = {autoMan:1}; p[k] = val; apiPost('/api/manual', p); }
function toggleMasterPump(){ apiPost('/api/manual', {autoMan:1, rm: st.warnPump ? 0 : 1}); }
function toggleRelay(bit){
  const next = ((st.relays >> bit) & 1) ? 0 : 1;
  const p = {autoMan:1}; p['r'+(bit+1)] = next;
  apiPost('/api/manual', p);
}
function toggleKillPumps(){
  apiPost('/api/settings', {killPumps: st.killed ? 0 : 1}, st.killed ? 'Pumps Re-Enabled' : 'ALL PUMPS FORCE STOPPED!');
}
function startSim(type){
  const stop = (st.simType === type);
  apiPost('/api/sim', {type: stop ? 0 : type}, stop ? 'Simulation Stopped' : 'Flood Simulation Started!');
}
function toggleMute(){ apiPost('/api/mute', {muted: st.muted ? 0 : 1}); }
function toggleNormalFlow(){ apiPost('/api/settings', {normalFlow: st.normFlow ? 0 : 1}, 'Normal River Flow Updated'); }
function toggleVisButtons(){ apiPost('/api/settings', {visBtns: st.visBtns ? 0 : 1}, 'Visitor Buttons Updated'); }
function changeRelayMode(m){ apiPost('/api/settings', {relayMode: m}, 'Relay Drive Mode Updated!'); }

function quickCal(action){ apiPost('/api/calibrate', {capture: action}, 'Captured & Saved!'); }
function saveManualCal(){
  apiPost('/api/calibrate', {
    warn: inWarn.value, flood: inFlood.value, hyst: inHyst.value,
    rain: inRain.value, press: inPress.value, simSec: inSimSec.value,
    autoCut: inAutoCut.value, btn1Mode: inBtn1Mode.value, showPumps: inShowPumps.value
  }, 'Settings Saved to Flash!');
}

function doLogout(){
  PIN = ''; sessionStorage.removeItem('aq_pin');
  pinInput.value = ''; loginErr.textContent = '';
  appShell.style.display = 'none'; loginScreen.style.display = 'block';
}

async function changeAdminPin(){
  const cur = curPinIn.value.trim(), np = newPinIn.value.trim(), cnf = cnfPinIn.value.trim();
  if(cur !== PIN){ pinMsg.style.color='var(--flood)'; pinMsg.textContent='Current PIN does not match!'; return; }
  if(np.length < 4 || np.length > 12){ pinMsg.style.color='var(--flood)'; pinMsg.textContent='New PIN must be 4 to 12 characters.'; return; }
  if(np !== cnf){ pinMsg.style.color='var(--flood)'; pinMsg.textContent='New PIN and Confirm PIN do not match!'; return; }
  const body = new URLSearchParams({pin: cur, newPin: np}).toString();
  const r = await fetch('/api/changepin', {method:'POST', headers:{'Content-Type':'application/x-www-form-urlencoded'}, body});
  if(r.ok){
    PIN = np; sessionStorage.setItem('aq_pin', PIN);
    curPinIn.value = ''; newPinIn.value = ''; cnfPinIn.value = '';
    pinMsg.style.color = 'var(--safe)'; pinMsg.textContent = 'Admin PIN updated & saved!';
    showToast('Admin PIN Updated!');
  } else {
    pinMsg.style.color = 'var(--flood)'; pinMsg.textContent = 'Failed to update PIN.';
  }
}

function updateAdminUI(d){
  st = {mode:d.mode, muted:d.muted, relays:d.relays, warnPump:d.warnPump, simType:d.simType, normFlow:d.normFlow, visBtns:d.visBtns, killed:d.pumpsKilled};
  defPill.textContent = d.defenceOnline ? 'DEFENCE: ONLINE' : 'DEFENCE: OFFLINE';
  defPill.className = 'pill ' + (d.defenceOnline ? 'ok' : 'err');
  const names = ['NORMAL','WARNING','CRITICAL FLOOD'];
  subThreat.textContent = 'State: ' + names[d.threat] + ' | Dist: ' + (d.distValid ? d.distCm.toFixed(1)+' cm' : '--');

  const isMan = (d.mode === 1);
  mAuto.className = isMan ? '' : 'active';
  mMan.className  = isMan ? 'active' : '';
  modeLock1.textContent = isMan ? 'MANUAL ACTIVE' : 'AUTO (Tap to Override)';
  modeLock2.textContent = isMan ? 'MANUAL ACTIVE' : 'AUTO (Tap to Override)';

  killBtn.textContent = d.pumpsKilled ? '\u26D4 PUMPS FORCE OFF (Tap to Enable)' : '\u2705 All Pumps: ALLOWED';
  killBtn.className = d.pumpsKilled ? 'btn danger' : 'btn';

  muteBtn.textContent = d.muted ? '\uD83D\uDD07 City Siren: MUTED' : '\uD83D\uDD0A City Siren: ON';
  muteBtn.className = d.muted ? 'btn warn' : 'btn';
  normFlowBtn.textContent = d.normFlow ? 'Normal River: ON' : 'Normal River: OFF';
  normFlowBtn.className = d.normFlow ? 'btn ok' : 'btn';
  visLockBtn.textContent = d.visBtns ? 'Visitor Btns: UNLOCKED' : 'Visitor Btns: LOCKED';
  visLockBtn.className = d.visBtns ? 'btn' : 'btn warn';

  simTag.textContent = d.simType === 0 ? 'IDLE' : (d.simLabel + ' (' + d.simRem + 's)');
  wetSimBtn.textContent  = (d.simType === 1) ? '\u23F9 Stop Wet Sim ('+d.simRem+'s)' : '\uD83D\uDCA7 Wet 12V Pump Sim';
  showSimBtn.textContent = (d.simType === 2) ? '\u23F9 Stop Showcase ('+d.simRem+'s)' : '\uD83C\uDFAC 4-Stage Showcase Sim';

  rmBtn.textContent = d.warnPump ? 'ON' : 'OFF';
  rmBtn.className = 'btn ' + (d.warnPump ? 'warn' : '');
  for(let i=0;i<3;i++){
    const on = ((d.relays >> i) & 1) === 1;
    const b = document.getElementById('r'+(i+1)+'Btn');
    b.textContent = on ? 'ON' : 'OFF';
    b.className = 'btn ' + (on ? (i===2 ? 'danger' : 'ok') : '');
  }

  if(!drag.u){ uSl.value = d.urban;   uAng.innerHTML = d.urban + '&deg;'; }
  if(!drag.r){ rSl.value = d.rural;   rAng.innerHTML = d.rural + '&deg;'; }
  if(!drag.s){ sSl.value = d.storage; sAng.innerHTML = d.storage + '&deg;'; }

  calLiveDist.textContent = d.distValid ? (d.distCm.toFixed(1) + ' cm') : 'NO ECHO';
  calZoneNow.textContent  = names[d.threat];
  calZoneNow.style.color  = d.threat===2 ? 'var(--flood)' : (d.threat===1 ? 'var(--warn)' : 'var(--safe)');
  zNorm.textContent  = '> ' + d.warnCm.toFixed(1) + ' cm';
  zWarn.textContent  = d.warnCm.toFixed(1) + ' - ' + d.floodCm.toFixed(1) + ' cm';
  zFlood.textContent = d.floodCm.toFixed(1) + ' - 0.0 cm';

  if(!calLoaded){
    inWarn.value      = d.warnCm.toFixed(1);
    inFlood.value     = d.floodCm.toFixed(1);
    inHyst.value      = d.hystCm.toFixed(1);
    inRain.value      = Math.round(d.rainTh);
    inPress.value     = d.pressTh.toFixed(1);
    inSimSec.value    = d.simSec;
    inAutoCut.value   = d.autoCut;
    inBtn1Mode.value  = d.btn1Mode;
    inShowPumps.value = d.showPumps;
    relayModeSel.value = d.relayMode;
    calLoaded = true;
  }

  dWater.textContent = d.distValid ? (d.distCm.toFixed(1) + ' cm') : 'NO ECHO';
  dRain.textContent  = (d.isRaining ? 'RAIN ' : 'DRY ') + Math.round(d.rainPct) + '% (' + d.rainRaw + ')';
  dTemp.textContent  = d.bmpOk ? (d.tempC.toFixed(1) + ' \u00b0C') : 'N/A';
  dPress.textContent = d.bmpOk ? (d.pressHpa.toFixed(1) + ' (\u0394 ' + d.pressDrop.toFixed(2) + ')') : 'N/A';
  dDef.textContent   = d.defenceOnline ? ('ONLINE (' + d.rssi + ' dBm, ' + d.slaveUptime + 's)') : 'OFFLINE';
  dBtn.textContent   = d.lastBtnMsg;
  dReason.textContent = 'Trigger: ' + d.reason;
}

async function pollAdmin(force){
  if(!PIN || (pollBusy && !force)) return;
  pollBusy = true;
  const mySeq = actionSeq;
  try{
    const r = await fetch('/api/admin/status?pin=' + encodeURIComponent(PIN), {cache:'no-store'});
    if(r.ok){
      const data = await r.json();
      if(mySeq === actionSeq || force) updateAdminUI(data);
    }
  }catch(e){}
  pollBusy = false;
}

if(PIN){ pinInput.value = PIN; doLogin(); }
setInterval(()=>pollAdmin(false), 700);
</script>
</body>
</html>
)rawliteral";

// ============================================================================
// 7. SENSOR DRIVERS (NON-BLOCKING + MEDIAN FILTER)
// ============================================================================

IRAM_ATTR void handleEchoISR() {
  if (digitalRead(PIN_ECHO) == HIGH) {
    echoStartUs  = micros();
    echoHighSeen = true;
  } else if (echoHighSeen) {
    echoPulseUs  = (uint32_t)(micros() - echoStartUs);
    echoHighSeen = false;
    echoReady    = true;
  }
}

float computeMedian5(const float samples[5]) {
  float tmp[5];
  memcpy(tmp, samples, sizeof(tmp));
  for (int i = 0; i < 4; i++) {
    for (int j = i + 1; j < 5; j++) {
      if (tmp[j] < tmp[i]) {
        float t = tmp[i]; tmp[i] = tmp[j]; tmp[j] = t;
      }
    }
  }
  return tmp[2];
}

void updateUltrasonic(uint32_t now) {
  bool ready = false;
  uint32_t pulseUs = 0;
  noInterrupts();
  if (echoReady) {
    ready = true;
    pulseUs = echoPulseUs;
    echoReady = false;
  }
  interrupts();

  if (ready) {
    echoPending = false;
    if (pulseUs >= 10 && pulseUs <= 24000) {
      float measuredCm = (pulseUs * 0.0343f) * 0.5f;
      if (measuredCm < 0.0f) measuredCm = 0.0f;
      distSamples[distSampleIdx] = measuredCm;
      distSampleIdx = (distSampleIdx + 1) % 5;
      waterDistCm = computeMedian5(distSamples);
      ultrasonicValid = true;
    }
  }

  if (echoPending && (uint32_t)(now - lastTrigMs) >= 38) {
    echoPending = false;
    noInterrupts();
    echoHighSeen = false;
    echoReady = false;
    interrupts();
  }

  if (!echoPending && (uint32_t)(now - lastTrigMs) >= ULTRASONIC_INTERVAL_MS) {
    lastTrigMs = now;
    echoPending = true;
    noInterrupts();
    echoHighSeen = false;
    echoReady = false;
    interrupts();

    digitalWrite(PIN_TRIG, LOW);
    delayMicroseconds(2);
    digitalWrite(PIN_TRIG, HIGH);
    delayMicroseconds(10);
    digitalWrite(PIN_TRIG, LOW);
  }
}

void updateRainSensor(uint32_t now) {
  if ((uint32_t)(now - lastRainMs) < RAIN_INTERVAL_MS) return;
  lastRainMs = now;

  rainRawAdc = analogRead(PIN_RAIN_AO);
  float clamped = constrain((float)rainRawAdc, (float)RAIN_RAW_WET, (float)RAIN_RAW_DRY);
  float instantPct = ((float)RAIN_RAW_DRY - clamped) * 100.0f / (float)(RAIN_RAW_DRY - RAIN_RAW_WET);
  instantPct = constrain(instantPct, 0.0f, 100.0f);

  if (!rainInitDone) {
    rainPercent = instantPct;
    rainInitDone = true;
  } else {
    rainPercent = (0.25f * instantPct) + (0.75f * rainPercent);
  }
  isRaining = (rainPercent >= cfg.rainDetectPct);
}

void updateBmpSensor(uint32_t now) {
  if (!bmpAvailable) return;
  if ((uint32_t)(now - lastBmpMs) < BMP_INTERVAL_MS) return;
  lastBmpMs = now;

  int32_t rawPa = bmp.readPressure();
  float temp = bmp.readTemperature();
  if (rawPa > 30000 && rawPa < 120000 && !isnan(temp)) {
    pressureHpa = rawPa / 100.0f;
    temperatureC = temp;
    if (baselineCount < 3) {
      baselineAccum += pressureHpa;
      baselineCount++;
      baselinePressureHpa = baselineAccum / (float)baselineCount;
    }
    pressureDropHpa = baselinePressureHpa - pressureHpa;
  }
}

// ============================================================================
// 8. MULTI-STAGE FLOOD SIMULATION ENGINE & AUTOMATION LOGIC
// ============================================================================

void startFloodSimulation(uint8_t typeRaw, uint32_t now) {
  FloodSimType type = (FloodSimType)typeRaw;
  if (type == SIM_NONE) {
    simType = SIM_NONE;
    simInflowCut = false;
    simFloodHitMs = 0;
    showcaseStage = 0;
    snprintf(simStageLabel, sizeof(simStageLabel), "Idle");
    cmdDirty = true;
    Serial.println("[SIM] Flood Simulation STOPPED.");
    return;
  }

  systemMode = MODE_AUTO;
  pumpsForceKilled = false;
  gateTestActive = false;
  simType = type;
  simStartMs = now;
  simInflowCut = false;
  simFloodHitMs = 0;

  if (type == SIM_WET_PUMP) {
    simEndMs = now + ((uint32_t)cfg.floodSimSec * 1000UL);
    snprintf(simStageLabel, sizeof(simStageLabel), "Wet Flood Surge (12V Pump)");
    Serial.printf("[SIM] Started WET 12V Flood Sim (%us max)\n", cfg.floodSimSec);
  } else {
    simEndMs = now + SHOWCASE_TOTAL_MS;
    showcaseStage = 1;
    snprintf(simStageLabel, sizeof(simStageLabel), "Stage 1/4: Storm Approaching");
    Serial.println("[SIM] Started 4-Stage Choreographed Showcase Sim (24s)");
  }
  cmdDirty = true;
}

void handleVisitorButtonEvent(uint8_t btnId, uint32_t now) {
  if (!cfg.visitorButtonsEnabled) {
    snprintf(lastVisitorAction, sizeof(lastVisitorAction), "Button %u ignored (Locked)", btnId);
    return;
  }
  switch (btnId) {
    case 1: {
      FloodSimType desiredType = cfg.visBtn1ShowcaseMode ? SIM_SHOWCASE : SIM_WET_PUMP;
      if (simType != SIM_NONE) {
        startFloodSimulation(SIM_NONE, now);
        snprintf(lastVisitorAction, sizeof(lastVisitorAction), "Btn 1: Flood Sim Stopped");
      } else {
        startFloodSimulation(desiredType, now);
        snprintf(lastVisitorAction, sizeof(lastVisitorAction),
                 (desiredType == SIM_SHOWCASE) ? "Btn 1: 4-Stage Showcase Started!" : "Btn 1: Live Flood Sim Started!");
      }
      break;
    }
    case 2:
      startFloodSimulation(SIM_NONE, now);
      gateTestActive = false;
      sirenTestActive = false;
      systemMode = MODE_AUTO;
      cmdDirty = true;
      snprintf(lastVisitorAction, sizeof(lastVisitorAction), "Btn 2: Reset to Auto Monitoring");
      break;
    case 3:
      if (threatLevel != THREAT_FLOOD) {
        gateTestActive = !gateTestActive;
        gateTestEndMs = now + GATE_TEST_DURATION_MS;
        cmdDirty = true;
        snprintf(lastVisitorAction, sizeof(lastVisitorAction),
                 gateTestActive ? "Btn 3: Testing All 6 Gates" : "Btn 3: Gate Test Ended");
      } else {
        snprintf(lastVisitorAction, sizeof(lastVisitorAction), "Btn 3: Gates Locked for Flood Safety");
      }
      break;
    case 4:
      if (threatLevel == THREAT_FLOOD || threatLevel == THREAT_WARNING) {
        buzzerMuted = !buzzerMuted;
        snprintf(lastVisitorAction, sizeof(lastVisitorAction),
                 buzzerMuted ? "Btn 4: City Siren Muted" : "Btn 4: City Siren Unmuted");
      } else {
        buzzerMuted = false;
        sirenTestActive = true;
        sirenTestEndMs = now + SIREN_TEST_DURATION_MS;
        snprintf(lastVisitorAction, sizeof(lastVisitorAction), "Btn 4: City Siren Test");
      }
      break;
  }
  Serial.printf("[VISITOR] %s\n", lastVisitorAction);
}

void updateExhibitionTimers(uint32_t now) {
  if (simType != SIM_NONE) {
    if ((int32_t)(now - simEndMs) >= 0) {
      startFloodSimulation(SIM_NONE, now);
    } else if (simType == SIM_SHOWCASE) {
      uint32_t elapsed = now - simStartMs;
      if (elapsed < SHOWCASE_STAGE1_MS) {
        showcaseStage = 1;
        snprintf(simStageLabel, sizeof(simStageLabel), "Stage 1/4: Storm Surge Incoming");
      } else if (elapsed < SHOWCASE_STAGE2_MS) {
        showcaseStage = 2;
        snprintf(simStageLabel, sizeof(simStageLabel), "Stage 2/4: Warning Zone — Diverting");
      } else if (elapsed < SHOWCASE_STAGE3_MS) {
        showcaseStage = 3;
        snprintf(simStageLabel, sizeof(simStageLabel), "Stage 3/4: Critical Flood — Walls Sealed!");
      } else {
        showcaseStage = 4;
        snprintf(simStageLabel, sizeof(simStageLabel), "Stage 4/4: Flood Receding — All Clear");
      }
    } else if (simType == SIM_WET_PUMP) {
      // Smart Overflow Auto-Cut: once real water hits FLOOD, hold 2.5s crest then stop 12V inflow!
      if (cfg.autoCutSimOnFlood && threatLevel == THREAT_FLOOD) {
        if (simFloodHitMs == 0) simFloodHitMs = now;
        if (!simInflowCut && (uint32_t)(now - simFloodHitMs) >= 2500) {
          simInflowCut = true;
          snprintf(simStageLabel, sizeof(simStageLabel), "Flood Reached — Overflow Cut Active!");
          cmdDirty = true;
        }
      } else if (!simInflowCut) {
        snprintf(simStageLabel, sizeof(simStageLabel), "Wet Flood Surge — Rising River");
      }
    }
  }

  if (gateTestActive && (int32_t)(now - gateTestEndMs) >= 0) {
    gateTestActive = false;
    cmdDirty = true;
  }
  if (sirenTestActive && (int32_t)(now - sirenTestEndMs) >= 0) {
    sirenTestActive = false;
  }
}

// Effective telemetry (supports real sensors + 4-stage Showcase overlay!)
float getEffectiveDistCm() {
  if (simType == SIM_SHOWCASE) {
    if (showcaseStage == 1) return cfg.warnDistCm + 1.8f;
    if (showcaseStage == 2) return (cfg.warnDistCm + cfg.floodDistCm) * 0.5f;
    if (showcaseStage == 3) return max(0.5f, cfg.floodDistCm * 0.55f);
    return cfg.warnDistCm + 3.0f;
  }
  return waterDistCm;
}

bool getEffectiveDistValid() {
  return (simType == SIM_SHOWCASE) ? true : ultrasonicValid;
}

void evaluateThreatLevel(uint32_t now) {
  // Choreographed Showcase drives clean deterministic stages
  if (simType == SIM_SHOWCASE) {
    ThreatLevel stageThreat = THREAT_SAFE;
    const char* stageReason = "Showcase Stage 1: Storm Approaching";
    if (showcaseStage == 2) {
      stageThreat = THREAT_WARNING;
      stageReason = "Showcase Stage 2: Warning Level Reached";
    } else if (showcaseStage == 3) {
      stageThreat = THREAT_FLOOD;
      stageReason = "Showcase Stage 3: Critical Flood Defence!";
    } else if (showcaseStage == 4) {
      stageThreat = THREAT_SAFE;
      stageReason = "Showcase Stage 4: Flood Receding — Safe";
    }
    if (stageThreat != threatLevel) {
      threatLevel = stageThreat;
      cmdDirty = true;
    }
    snprintf(triggerReason, sizeof(triggerReason), "%s", stageReason);
    return;
  }

  ThreatLevel desired = threatLevel;
  const char* reason  = "Normal River Flow";

  bool floodTrig  = ultrasonicValid && (waterDistCm <= cfg.floodDistCm);
  bool floodClear = !ultrasonicValid || (waterDistCm >= (cfg.floodDistCm + cfg.hystCm));

  bool warnDistTrig  = ultrasonicValid && (waterDistCm <= cfg.warnDistCm);
  bool warnDistClear = !ultrasonicValid || (waterDistCm >= (cfg.warnDistCm + cfg.hystCm));

  bool stormTrig  = isRaining && (bmpAvailable && pressureDropHpa >= cfg.pressDropWarnHpa);
  bool stormClear = !isRaining || (!bmpAvailable || pressureDropHpa <= (cfg.pressDropWarnHpa - 0.3f));

  if (floodTrig || (threatLevel == THREAT_FLOOD && !floodClear)) {
    desired = THREAT_FLOOD;
    reason  = "Critical Flood Zone Reached (<= Flood Limit)";
    gateTestActive = false;
  } else if (warnDistTrig || stormTrig ||
             (threatLevel == THREAT_WARNING && (!warnDistClear || !stormClear))) {
    desired = THREAT_WARNING;
    reason  = warnDistTrig ? "Water Level in Warning Zone" : "Rain + Barometric Pressure Drop";
  } else {
    desired = THREAT_SAFE;
    reason  = "Normal River Flow";
  }

  if (desired != threatLevel) {
    if (desired != pendingThreat) {
      pendingThreat = desired;
      pendingSinceMs = now;
    }
    uint32_t reqMs = (desired > threatLevel) ? ESCALATE_DEBOUNCE_MS : DEESCALATE_DEBOUNCE_MS;
    if ((uint32_t)(now - pendingSinceMs) >= reqMs) {
      threatLevel = desired;
      cmdDirty = true;
      Serial.printf("[STATE] Threat -> %u (%s | Dist=%.1fcm)\n", (uint8_t)threatLevel, reason, waterDistCm);
    }
  } else {
    pendingThreat = threatLevel;
  }

  if (systemMode == MODE_MANUAL) {
    snprintf(triggerReason, sizeof(triggerReason), "Admin Manual Override (%s)", reason);
  } else {
    snprintf(triggerReason, sizeof(triggerReason), "%s", reason);
  }
}

void resolveActuatorTargets() {
  uint8_t nextUrban      = cmdUrbanAngle;
  uint8_t nextRural      = cmdRuralAngle;
  uint8_t nextStorage    = cmdStorageAngle;
  uint8_t nextRelays     = cmdRelayMask;
  bool    nextMasterPump = cmdMasterWarnPump;

  if (systemMode == MODE_AUTO) {
    bool allowSimPumps = (simType != SIM_SHOWCASE) || (cfg.showcaseUsePumps != 0);

    if (threatLevel == THREAT_FLOOD) {
      nextUrban      = URBAN_CLOSED_ANGLE;
      nextRural      = RURAL_CLOSED_ANGLE;
      nextStorage    = STORAGE_OPEN_ANGLE;
      nextMasterPump = allowSimPumps;
      if (allowSimPumps) {
        nextRelays = RELAY_BIT_RIVER1 | RELAY_BIT_RIVER2;
        // Turn 12V pump ON in Flood UNLESS Wet Sim overflow cut just tripped!
        if (!(simType == SIM_WET_PUMP && simInflowCut)) {
          nextRelays |= RELAY_BIT_FLOOD_MAKER;
        }
      } else {
        nextRelays = 0;
      }
    } else if (threatLevel == THREAT_WARNING) {
      nextUrban      = gateTestActive ? URBAN_CLOSED_ANGLE : URBAN_OPEN_ANGLE;
      nextRural      = gateTestActive ? RURAL_CLOSED_ANGLE : RURAL_OPEN_ANGLE;
      nextStorage    = gateTestActive ? STORAGE_OPEN_ANGLE : STORAGE_DIVERT_ANGLE;
      nextMasterPump = allowSimPumps;
      nextRelays     = 0;
      if (cfg.normalFlowEnabled && allowSimPumps) nextRelays |= (RELAY_BIT_RIVER1 | RELAY_BIT_RIVER2);
      if (simType == SIM_WET_PUMP && !simInflowCut) nextRelays |= RELAY_BIT_FLOOD_MAKER;
    } else {
      nextUrban      = gateTestActive ? URBAN_CLOSED_ANGLE : URBAN_OPEN_ANGLE;
      nextRural      = gateTestActive ? RURAL_CLOSED_ANGLE : RURAL_OPEN_ANGLE;
      nextStorage    = gateTestActive ? STORAGE_OPEN_ANGLE : STORAGE_STANDBY_ANGLE;
      nextMasterPump = false;
      nextRelays     = 0;
      if (cfg.normalFlowEnabled && allowSimPumps) nextRelays |= (RELAY_BIT_RIVER1 | RELAY_BIT_RIVER2);
      if (simType == SIM_WET_PUMP && !simInflowCut) nextRelays |= RELAY_BIT_FLOOD_MAKER;
    }
  } else {
    nextUrban      = manUrbanAngle;
    nextRural      = manRuralAngle;
    nextStorage    = manStorageAngle;
    nextRelays     = manRelayMask;
    nextMasterPump = manMasterWarnPump;
  }

  // Master Emergency Cut-Off overrides ALL pumps in both Auto & Manual!
  if (pumpsForceKilled) {
    nextMasterPump = false;
    nextRelays     = 0;
  }

  if (nextMasterPump != cmdMasterWarnPump || appliedMasterDrive != cfg.relayDriveMode) {
    cmdMasterWarnPump  = nextMasterPump;
    appliedMasterDrive = cfg.relayDriveMode;
    driveRelayPin(PIN_RELAY_WARN_PUMP, cmdMasterWarnPump, cfg.relayDriveMode);
  }

  if (nextUrban != cmdUrbanAngle || nextRural != cmdRuralAngle ||
      nextStorage != cmdStorageAngle || nextRelays != cmdRelayMask) {
    cmdUrbanAngle   = nextUrban;
    cmdRuralAngle   = nextRural;
    cmdStorageAngle = nextStorage;
    cmdRelayMask    = nextRelays;
    cmdDirty        = true;
  }
}

// ============================================================================
// 9. RGB LED & 5V PASSIVE BUZZER (NON-BLOCKING)
// ============================================================================

void setRgbLed(bool r, bool g, bool b) {
  digitalWrite(PIN_LED_R, r ? LED_ON : LED_OFF);
  digitalWrite(PIN_LED_G, g ? LED_ON : LED_OFF);
  digitalWrite(PIN_LED_B, b ? LED_ON : LED_OFF);
}

void setBuzzerTone(bool on, uint16_t freqHz) {
  if (!on || buzzerMuted) {
    if (buzzerIsOn) {
      noTone(PIN_BUZZER);
      digitalWrite(PIN_BUZZER, LOW);
      buzzerIsOn = false;
      activeToneFreq = 0;
    }
    return;
  }
  if (!buzzerIsOn || activeToneFreq != freqHz) {
    tone(PIN_BUZZER, freqHz);
    buzzerIsOn = true;
    activeToneFreq = freqHz;
  }
}

void updateAlerts(uint32_t now) {
  if (threatLevel == THREAT_FLOOD) {
    setRgbLed(true, false, false);
    if (buzzerMuted) {
      setBuzzerTone(false, 0);
    } else {
      if ((uint32_t)(now - lastBuzzerToggleMs) >= BUZZER_FLOOD_SWEEP_MS) {
        lastBuzzerToggleMs = now;
        sirenHighPitch = !sirenHighPitch;
      }
      setBuzzerTone(true, sirenHighPitch ? BUZZER_FLOOD_FREQ_HIGH : BUZZER_FLOOD_FREQ_LOW);
    }
  } else if (threatLevel == THREAT_WARNING) {
#if WARNING_LED_USE_BLUE
    setRgbLed(false, false, true);
#else
    setRgbLed(true, true, false);
#endif
    if (buzzerMuted) {
      setBuzzerTone(false, 0);
    } else {
      uint32_t period = buzzerIsOn ? BUZZER_WARN_ON_MS : BUZZER_WARN_OFF_MS;
      if ((uint32_t)(now - lastBuzzerToggleMs) >= period) {
        lastBuzzerToggleMs = now;
        setBuzzerTone(!buzzerIsOn, BUZZER_WARN_FREQ_HZ);
      }
    }
  } else {
    if (simType != SIM_NONE && showcaseStage == 1) {
      setRgbLed(false, true, true);  // Cyan storm-approaching cue
    } else {
      setRgbLed(false, true, false); // Green
    }
    setBuzzerTone(sirenTestActive, BUZZER_WARN_FREQ_HZ);
  }
}

// ============================================================================
// 10. INTER-BOARD UDP MASTER COMMUNICATION
// ============================================================================

void sendCommandToSlave(uint32_t now) {
  ControlPacket pkt;
  pkt.magic1         = 0xA5;
  pkt.magic2         = 0x5A;
  pkt.seq            = ++txSeq;
  pkt.mode           = (uint8_t)systemMode;
  pkt.threatLevel    = (uint8_t)threatLevel;
  pkt.urbanAngle     = cmdUrbanAngle;
  pkt.ruralAngle     = cmdRuralAngle;
  pkt.storageAngle   = cmdStorageAngle;
  pkt.relayMask      = cmdRelayMask;
  pkt.relayDriveMode = cfg.relayDriveMode;
  pkt.checksum       = computeChecksum(reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt) - 1);

  IPAddress dest = (slaveOnline && slaveIpLearned) ? slaveIP : AP_BCAST_IP;
  udp.beginPacket(dest, UDP_CMD_PORT);
  udp.write(reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt));
  udp.endPacket();

  lastUdpSendMs = now;
  cmdDirty = false;
}

void pollSlaveAck(uint32_t now) {
  int packetSize = udp.parsePacket();
  while (packetSize > 0) {
    if (packetSize == (int)sizeof(TelemetryAckPacket)) {
      TelemetryAckPacket ack;
      int len = udp.read(reinterpret_cast<uint8_t*>(&ack), sizeof(ack));
      if (len == (int)sizeof(ack) && ack.magic1 == 0x5A && ack.magic2 == 0xA5) {
        uint8_t expected = computeChecksum(reinterpret_cast<const uint8_t*>(&ack), sizeof(ack) - 1);
        if (ack.checksum == expected) {
          bool wasOffline   = !slaveOnline;
          slaveIP           = udp.remoteIP();
          slaveIpLearned    = true;
          slaveUrbanAngle   = ack.curUrbanAngle;
          slaveRuralAngle   = ack.curRuralAngle;
          slaveStorageAngle = ack.curStorageAngle;
          slaveRelayMask    = ack.curRelayMask;
          slaveRssi         = ack.wifiRssi;
          slaveUptimeSec    = ack.slaveUptimeSec;
          lastSlaveAckMs    = now;
          slaveOnline       = true;

          if (wasOffline) {
            Serial.printf("[LINK] Active Flood Defence ONLINE at %s (%d dBm)\n",
                          slaveIP.toString().c_str(), (int)slaveRssi);
            cmdDirty = true;
          }

          if (!btnSeqSynced) {
            lastProcessedBtnSeq = ack.buttonEventSeq;
            btnSeqSynced = true;
          } else if (ack.buttonEventSeq != lastProcessedBtnSeq && ack.buttonPressId >= 1 && ack.buttonPressId <= 4) {
            lastProcessedBtnSeq = ack.buttonEventSeq;
            handleVisitorButtonEvent(ack.buttonPressId, now);
          }
        }
      }
    } else {
      while (udp.available()) udp.read();
    }
    packetSize = udp.parsePacket();
  }

  if (slaveOnline && (uint32_t)(now - lastSlaveAckMs) > SLAVE_TIMEOUT_MS) {
    slaveOnline = false;
    Serial.println("[LINK] WARNING: Active Flood Defence unit went OFFLINE!");
  }
}

// ============================================================================
// 11. HTTP ROUTES
// ============================================================================

bool checkAdminAuth() {
  if (!server.hasArg("pin") || server.arg("pin") != String(cfg.adminPin)) {
    server.send(401, "application/json", "{\"err\":\"unauthorized\"}");
    return false;
  }
  return true;
}

void handleVisitorPage()  { server.send_P(200, "text/html", VISITOR_HTML); }
void handleAdminPage()    { server.send_P(200, "text/html", ADMIN_HTML); }
void handleManifestJson() { server.send_P(200, "application/manifest+json", MANIFEST_JSON); }

void handleApiVisitor() {
  uint32_t now = millis();
  float effDist = getEffectiveDistCm();
  bool  effValid = getEffectiveDistValid();
  bool  effRain = (simType == SIM_SHOWCASE && showcaseStage <= 3) ? true : isRaining;
  float effRainPct = (simType == SIM_SHOWCASE && showcaseStage <= 3) ? 84.0f : rainPercent;
  float effDrop = (simType == SIM_SHOWCASE && showcaseStage <= 3) ? 2.4f : pressureDropHpa;

  uint32_t simRem = 0, simPct = 0;
  if (simType != SIM_NONE && (int32_t)(simEndMs - now) > 0) {
    uint32_t totalMs = (simType == SIM_SHOWCASE) ? SHOWCASE_TOTAL_MS : ((uint32_t)cfg.floodSimSec * 1000UL);
    uint32_t elapsed = now - simStartMs;
    simRem = (simEndMs - now + 999UL) / 1000UL;
    simPct = constrain((elapsed * 100UL) / max(1UL, (unsigned long)totalMs), 0UL, 100UL);
  }

  bool normalOn = ((cmdRelayMask & (RELAY_BIT_RIVER1 | RELAY_BIT_RIVER2)) != 0);
  char alertMessage[220];
  if (threatLevel == THREAT_FLOOD) {
    snprintf(alertMessage, sizeof(alertMessage),
             "CRITICAL FLOOD (%.1f cm <= %.1f cm)! All 4 Urban & Rural flood walls are CLOSED, Storage Area gates are FULLY OPEN, flood pumps are active, and the City Siren is sounding.",
             effDist, cfg.floodDistCm);
  } else if (threatLevel == THREAT_WARNING) {
    snprintf(alertMessage, sizeof(alertMessage),
             "WARNING ALERT (%.1f cm in %.1f - %.1f cm zone)! Warning Pump is ON, Storage Area gates are diverting water (45 deg), and city warning beep is active.",
             effDist, cfg.warnDistCm, cfg.floodDistCm);
  } else {
    alertMessage[0] = '\0';
  }

  char json[1024];
  snprintf(
    json, sizeof(json),
    "{\"bmpOk\":%s,\"tempC\":%.1f,\"pressHpa\":%.1f,\"pressDrop\":%.2f,"
    "\"isRaining\":%s,\"rainPct\":%.1f,\"distValid\":%s,\"distCm\":%.1f,"
    "\"warnCm\":%.1f,\"floodCm\":%.1f,\"threat\":%u,"
    "\"simActive\":%s,\"simRem\":%lu,\"simPct\":%lu,\"simLabel\":\"%s\","
    "\"defenceOnline\":%s,\"pumpsKilled\":%s,\"warnPumpOn\":%s,\"normalPumpsOn\":%s,"
    "\"urban\":%u,\"rural\":%u,\"storage\":%u,"
    "\"alertMsg\":\"%s\",\"lastBtnMsg\":\"%s\"}",
    (bmpAvailable || simType == SIM_SHOWCASE) ? "true" : "false",
    temperatureC, pressureHpa, effDrop,
    effRain ? "true" : "false", effRainPct,
    effValid ? "true" : "false", effDist,
    cfg.warnDistCm, cfg.floodDistCm, (uint8_t)threatLevel,
    (simType != SIM_NONE) ? "true" : "false",
    (unsigned long)simRem, (unsigned long)simPct, simStageLabel,
    slaveOnline ? "true" : "false",
    pumpsForceKilled ? "true" : "false",
    cmdMasterWarnPump ? "true" : "false",
    normalOn ? "true" : "false",
    cmdUrbanAngle, cmdRuralAngle, cmdStorageAngle,
    alertMessage, lastVisitorAction
  );
  server.send(200, "application/json", json);
}

void handleApiAdminStatus() {
  if (!checkAdminAuth()) return;
  uint32_t now = millis();
  uint32_t simRem = (simType != SIM_NONE && (int32_t)(simEndMs - now) > 0)
                      ? ((simEndMs - now + 999UL) / 1000UL) : 0;

  char json[1080];
  snprintf(
    json, sizeof(json),
    "{\"distCm\":%.1f,\"distValid\":%s,\"warnCm\":%.1f,\"floodCm\":%.1f,\"hystCm\":%.1f,"
    "\"rainPct\":%.1f,\"rainRaw\":%d,\"isRaining\":%s,\"rainTh\":%.0f,"
    "\"bmpOk\":%s,\"pressHpa\":%.2f,\"pressDrop\":%.2f,\"pressTh\":%.1f,\"tempC\":%.1f,"
    "\"threat\":%u,\"mode\":%u,\"muted\":%s,\"pumpsKilled\":%s,\"reason\":\"%s\","
    "\"urban\":%u,\"rural\":%u,\"storage\":%u,\"relays\":%u,\"warnPump\":%s,"
    "\"simType\":%u,\"simRem\":%lu,\"simSec\":%u,\"simLabel\":\"%s\","
    "\"autoCut\":%u,\"btn1Mode\":%u,\"showPumps\":%u,\"relayMode\":%u,"
    "\"normFlow\":%u,\"visBtns\":%u,\"lastBtnMsg\":\"%s\","
    "\"defenceOnline\":%s,\"rssi\":%d,\"slaveUptime\":%lu}",
    getEffectiveDistCm(), getEffectiveDistValid() ? "true" : "false",
    cfg.warnDistCm, cfg.floodDistCm, cfg.hystCm,
    rainPercent, rainRawAdc, isRaining ? "true" : "false", cfg.rainDetectPct,
    bmpAvailable ? "true" : "false", pressureHpa, pressureDropHpa, cfg.pressDropWarnHpa, temperatureC,
    (uint8_t)threatLevel, (uint8_t)systemMode,
    buzzerMuted ? "true" : "false", pumpsForceKilled ? "true" : "false", triggerReason,
    cmdUrbanAngle, cmdRuralAngle, cmdStorageAngle, cmdRelayMask, cmdMasterWarnPump ? "true" : "false",
    (uint8_t)simType, (unsigned long)simRem, cfg.floodSimSec, simStageLabel,
    cfg.autoCutSimOnFlood, cfg.visBtn1ShowcaseMode, cfg.showcaseUsePumps, cfg.relayDriveMode,
    cfg.normalFlowEnabled, cfg.visitorButtonsEnabled, lastVisitorAction,
    slaveOnline ? "true" : "false", (int)slaveRssi, (unsigned long)slaveUptimeSec
  );
  server.send(200, "application/json", json);
}

void handleApiMode() {
  if (!checkAdminAuth()) return;
  if (!server.hasArg("mode")) { server.send(400, "application/json", "{\"err\":\"missing mode\"}"); return; }
  uint8_t nextMode = (uint8_t)constrain(server.arg("mode").toInt(), 0L, 1L);
  if (nextMode == MODE_MANUAL && systemMode == MODE_AUTO) {
    manUrbanAngle     = cmdUrbanAngle;
    manRuralAngle     = cmdRuralAngle;
    manStorageAngle   = cmdStorageAngle;
    manRelayMask      = cmdRelayMask;
    manMasterWarnPump = cmdMasterWarnPump;
    startFloodSimulation(SIM_NONE, millis());
    gateTestActive    = false;
  }
  systemMode = (SystemMode)nextMode;
  resolveActuatorTargets();
  cmdDirty = true;
  server.send(200, "application/json", "{\"ok\":true}");
}

void handleApiManual() {
  if (!checkAdminAuth()) return;

  // Auto-enter Manual Override seamlessly when user taps any pump/gate directly!
  if (systemMode == MODE_AUTO && server.hasArg("autoMan")) {
    manUrbanAngle     = cmdUrbanAngle;
    manRuralAngle     = cmdRuralAngle;
    manStorageAngle   = cmdStorageAngle;
    manRelayMask      = cmdRelayMask;
    manMasterWarnPump = cmdMasterWarnPump;
    startFloodSimulation(SIM_NONE, millis());
    gateTestActive    = false;
    systemMode        = MODE_MANUAL;
  }
  if (systemMode != MODE_MANUAL) {
    server.send(409, "application/json", "{\"err\":\"manual mode required\"}");
    return;
  }

  // If user explicitly turns a pump ON manually, release emergency pump kill
  if ((server.hasArg("rm") && server.arg("rm").toInt() != 0) ||
      (server.hasArg("r1") && server.arg("r1").toInt() != 0) ||
      (server.hasArg("r2") && server.arg("r2").toInt() != 0) ||
      (server.hasArg("r3") && server.arg("r3").toInt() != 0)) {
    pumpsForceKilled = false;
  }

  if (server.hasArg("urban"))   manUrbanAngle     = (uint8_t)constrain(server.arg("urban").toInt(),   0L, 180L);
  if (server.hasArg("rural"))   manRuralAngle     = (uint8_t)constrain(server.arg("rural").toInt(),   0L, 180L);
  if (server.hasArg("storage")) manStorageAngle   = (uint8_t)constrain(server.arg("storage").toInt(), 0L, 180L);
  if (server.hasArg("rm"))      manMasterWarnPump = (server.arg("rm").toInt() != 0);

  if (server.hasArg("r1")) {
    if (server.arg("r1").toInt() != 0) manRelayMask |= RELAY_BIT_RIVER1;
    else                               manRelayMask &= ~RELAY_BIT_RIVER1;
  }
  if (server.hasArg("r2")) {
    if (server.arg("r2").toInt() != 0) manRelayMask |= RELAY_BIT_RIVER2;
    else                               manRelayMask &= ~RELAY_BIT_RIVER2;
  }
  if (server.hasArg("r3")) {
    if (server.arg("r3").toInt() != 0) manRelayMask |= RELAY_BIT_FLOOD_MAKER;
    else                               manRelayMask &= ~RELAY_BIT_FLOOD_MAKER;
  }
  resolveActuatorTargets();
  cmdDirty = true;
  server.send(200, "application/json", "{\"ok\":true}");
}

void handleApiSim() {
  if (!checkAdminAuth()) return;
  uint8_t t = server.hasArg("type") ? (uint8_t)constrain(server.arg("type").toInt(), 0L, 2L) : 0;
  startFloodSimulation((FloodSimType)t, millis());
  resolveActuatorTargets();
  cmdDirty = true;
  server.send(200, "application/json", "{\"ok\":true}");
}

void handleApiMute() {
  if (!checkAdminAuth()) return;
  if (server.hasArg("muted")) {
    buzzerMuted = (server.arg("muted").toInt() != 0);
    if (buzzerMuted) setBuzzerTone(false, 0);
  }
  server.send(200, "application/json", "{\"ok\":true}");
}

void handleApiSettings() {
  if (!checkAdminAuth()) return;
  bool saveNeeded = false;
  if (server.hasArg("killPumps")) {
    pumpsForceKilled = (server.arg("killPumps").toInt() != 0);
    if (pumpsForceKilled && simType == SIM_WET_PUMP) startFloodSimulation(SIM_NONE, millis());
  }
  if (server.hasArg("normalFlow")) {
    cfg.normalFlowEnabled = (server.arg("normalFlow").toInt() != 0) ? 1 : 0;
    if (cfg.normalFlowEnabled) pumpsForceKilled = false;
    saveNeeded = true;
  }
  if (server.hasArg("visBtns")) {
    cfg.visitorButtonsEnabled = (server.arg("visBtns").toInt() != 0) ? 1 : 0;
    saveNeeded = true;
  }
  if (server.hasArg("relayMode")) {
    cfg.relayDriveMode = (uint8_t)constrain(server.arg("relayMode").toInt(), 0L, 2L);
    saveNeeded = true;
  }
  if (saveNeeded) saveConfigToEEPROM();
  resolveActuatorTargets();
  cmdDirty = true;
  server.send(200, "application/json", "{\"ok\":true}");
}

void handleApiCalibrate() {
  if (!checkAdminAuth()) return;

  if (server.hasArg("reset")) {
    setDefaultCalibrationValues();
    saveConfigToEEPROM();
    resolveActuatorTargets();
    cmdDirty = true;
    server.send(200, "application/json", "{\"ok\":true}");
    return;
  }

  if (server.hasArg("capture")) {
    String cap = server.arg("capture");
    if (ultrasonicValid) {
      if (cap == "warn") {
        cfg.warnDistCm = waterDistCm;
        if (cfg.floodDistCm >= cfg.warnDistCm - 0.3f) cfg.floodDistCm = max(0.5f, cfg.warnDistCm - 1.5f);
      } else if (cap == "flood") {
        cfg.floodDistCm = waterDistCm;
        if (cfg.warnDistCm <= cfg.floodDistCm + 0.3f) cfg.warnDistCm = cfg.floodDistCm + 1.5f;
      }
      saveConfigToEEPROM();
    }
    server.send(200, "application/json", "{\"ok\":true}");
    return;
  }

  if (server.hasArg("warn"))      cfg.warnDistCm         = server.arg("warn").toFloat();
  if (server.hasArg("flood"))     cfg.floodDistCm        = server.arg("flood").toFloat();
  if (server.hasArg("hyst"))      cfg.hystCm             = server.arg("hyst").toFloat();
  if (server.hasArg("rain"))      cfg.rainDetectPct      = server.arg("rain").toFloat();
  if (server.hasArg("press"))     cfg.pressDropWarnHpa   = server.arg("press").toFloat();
  if (server.hasArg("simSec"))    cfg.floodSimSec        = (uint16_t)constrain(server.arg("simSec").toInt(), 3L, 120L);
  if (server.hasArg("autoCut"))   cfg.autoCutSimOnFlood  = (server.arg("autoCut").toInt() != 0) ? 1 : 0;
  if (server.hasArg("btn1Mode"))  cfg.visBtn1ShowcaseMode = (server.arg("btn1Mode").toInt() != 0) ? 1 : 0;
  if (server.hasArg("showPumps")) cfg.showcaseUsePumps   = (server.arg("showPumps").toInt() != 0) ? 1 : 0;
  saveConfigToEEPROM();
  server.send(200, "application/json", "{\"ok\":true}");
}

void handleApiRezero() {
  if (!checkAdminAuth()) return;
  if (bmpAvailable) {
    baselinePressureHpa = pressureHpa;
    pressureDropHpa = 0.0f;
    baselineCount = 3;
  }
  server.send(200, "application/json", "{\"ok\":true}");
}

void handleApiChangePin() {
  if (!checkAdminAuth()) return;
  if (!server.hasArg("newPin")) { server.send(400, "application/json", "{\"err\":\"missing newPin\"}"); return; }
  String np = server.arg("newPin");
  np.trim();
  if (np.length() < 4 || np.length() > 12) { server.send(400, "application/json", "{\"err\":\"4-12 chars\"}"); return; }
  for (size_t i = 0; i < np.length(); i++) {
    char c = np.charAt(i);
    if (c < 33 || c > 126) { server.send(400, "application/json", "{\"err\":\"invalid chars\"}"); return; }
  }
  memset(cfg.adminPin, 0, sizeof(cfg.adminPin));
  strncpy(cfg.adminPin, np.c_str(), sizeof(cfg.adminPin) - 1);
  saveConfigToEEPROM();
  server.send(200, "application/json", "{\"ok\":true}");
}

void pollSerialCommands() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (serialCmdLen > 0) {
        serialCmdBuf[serialCmdLen] = '\0';
        if (strcasecmp(serialCmdBuf, "RESETPIN") == 0) {
          memset(cfg.adminPin, 0, sizeof(cfg.adminPin));
          strncpy(cfg.adminPin, DEFAULT_ADMIN_PIN, sizeof(cfg.adminPin) - 1);
          saveConfigToEEPROM();
          Serial.printf("[ADMIN] PIN reset to default: %s\n", DEFAULT_ADMIN_PIN);
        }
        serialCmdLen = 0;
      }
    } else if (serialCmdLen < sizeof(serialCmdBuf) - 1) {
      serialCmdBuf[serialCmdLen++] = c;
    }
  }
}

// ============================================================================
// 12. SETUP & MAIN NON-BLOCKING LOOP
// ============================================================================

void setup() {
  // Start Master Warning Pump Relay in safe High-Z OFF immediately at boot!
  pinMode(PIN_RELAY_WARN_PUMP, INPUT);

  digitalWrite(PIN_LED_R, LED_OFF);
  digitalWrite(PIN_LED_G, LED_OFF);
  digitalWrite(PIN_LED_B, LED_OFF);
  pinMode(PIN_LED_R, OUTPUT);
  pinMode(PIN_LED_G, OUTPUT);
  pinMode(PIN_LED_B, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);
  setRgbLed(false, false, true);

  Serial.begin(115200);
  Serial.println("\n====================================================");
  Serial.println(" AquaShield Master v3.0 (Open-Drain Relay + Pro Sim)");
  Serial.println("====================================================");

  EEPROM.begin(sizeof(CalibrationConfig) + 16);
  loadConfigFromEEPROM();
  driveRelayPin(PIN_RELAY_WARN_PUMP, false, cfg.relayDriveMode);
  appliedMasterDrive = cfg.relayDriveMode;

  pinMode(PIN_TRIG, OUTPUT);
  digitalWrite(PIN_TRIG, LOW);
  pinMode(PIN_ECHO, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_ECHO), handleEchoISR, CHANGE);

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  if (bmp.begin(BMP085_STANDARD)) {
    bmpAvailable = true;
    Serial.println("[BMP180] Initialized OK.");
  } else {
    bmpAvailable = false;
    Serial.println("[BMP180] Not detected — continuing.");
  }

  WiFi.persistent(false);
  WiFi.mode(WIFI_AP);
  WiFi.setSleepMode(WIFI_NONE_SLEEP);
  WiFi.softAPConfig(AP_IP, AP_GATEWAY, AP_SUBNET);
  WiFi.softAP(AP_SSID, AP_PASS, AP_CHANNEL, false, 8);
  Serial.printf("[WiFi] SoftAP READY | SSID: %s | IP: %s\n",
                AP_SSID, WiFi.softAPIP().toString().c_str());

  udp.begin(UDP_ACK_PORT);

  server.on("/",                 HTTP_GET,  handleVisitorPage);
  server.on("/admin",            HTTP_GET,  handleAdminPage);
  server.on("/manifest.json",    HTTP_GET,  handleManifestJson);
  server.on("/api/visitor",      HTTP_GET,  handleApiVisitor);
  server.on("/api/admin/status", HTTP_GET,  handleApiAdminStatus);
  server.on("/api/mode",         HTTP_POST, handleApiMode);
  server.on("/api/manual",       HTTP_POST, handleApiManual);
  server.on("/api/sim",          HTTP_POST, handleApiSim);
  server.on("/api/mute",         HTTP_POST, handleApiMute);
  server.on("/api/settings",     HTTP_POST, handleApiSettings);
  server.on("/api/calibrate",    HTTP_POST, handleApiCalibrate);
  server.on("/api/rezero",       HTTP_POST, handleApiRezero);
  server.on("/api/changepin",    HTTP_POST, handleApiChangePin);
  server.begin();

  setRgbLed(false, true, false);
}

void loop() {
  uint32_t now = millis();

  server.handleClient();
  pollSerialCommands();

  updateUltrasonic(now);
  updateRainSensor(now);
  updateBmpSensor(now);
  updateExhibitionTimers(now);

  evaluateThreatLevel(now);
  resolveActuatorTargets();
  updateAlerts(now);

  if (cmdDirty || (uint32_t)(now - lastUdpSendMs) >= UDP_SYNC_INTERVAL_MS) {
    sendCommandToSlave(now);
  }
  pollSlaveAck(now);

  if ((uint32_t)(now - lastSerialLogMs) >= SERIAL_LOG_INTERVAL_MS) {
    lastSerialLogMs = now;
    Serial.printf("[TEL] Dist:%.1fcm | WarnPump:%u Relays:%u(drv=%u) | Sim:%u | Threat:%u | Defence:%s\n",
                  getEffectiveDistCm(), cmdMasterWarnPump ? 1 : 0, cmdRelayMask, cfg.relayDriveMode,
                  (uint8_t)simType, (uint8_t)threatLevel,
                  slaveOnline ? "ONLINE" : "OFFLINE");
  }
}
