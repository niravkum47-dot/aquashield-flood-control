/*
 * ============================================================================
 *  AquaShield Dual-ESP8266 Automated Flood Defence System (v3.0 Pro Firmware)
 *  FIRMWARE: Board 2 — Active Flood Defence Unit (Gates, Pumps & 4 Buttons)
 * ============================================================================
 *  Target Board : NodeMCU ESP8266 (ESP-12E / CH340)
 *  Wiring       : 100% UNCHANGED from your existing setup!
 *
 *  Key Upgrades in v3.0:
 *    1) True Open-Drain 5V Relay Driver (`INPUT` High-Z when OFF, `OUTPUT LOW`
 *       when ON) + Live Relay Drive Mode synced from Master (`Open-Drain LOW`,
 *       `Push-Pull LOW`, or `Active-HIGH`) — stops 5V PNP relays from staying
 *       stuck ON when switched OFF from the website!
 *    2) Staggered Smooth Servo Motion — prevents 6-servo simultaneous current
 *       spikes while producing realistic hydraulic floodgate movement.
 *    3) Live Wi-Fi RSSI reporting + RF-safe throttled A0 button polling.
 *
 *  Pin Mapping (100% Unchanged):
 *    D1 (GPIO5)  -> Urban Flood Gates 1 & 2 (2x SG90 paired)
 *    D2 (GPIO4)  -> Rural Flood Gates 3 & 4 (2x SG90 paired)
 *    D5 (GPIO14) -> Storage Area Gates A & B (2x SG90 paired)
 *    D6 (GPIO12) -> Relay 1: Normal River Flow Pump 1 (3V-5V Submersible)
 *    D7 (GPIO13) -> Relay 2: Normal River Flow Pump 2 (3V-5V Submersible)
 *    D0 (GPIO16) -> Relay 3: 12V High-Pressure Pump
 *    D3 (GPIO0)  -> Visitor Button 1: Simulate Flood     (Momentary to GND)
 *    D4 (GPIO2)  -> Visitor Button 2: Normal River/Reset (Momentary to GND)
 *    D8 (GPIO15) -> Visitor Button 3: Test All 6 Gates   (Momentary to 3V3)
 *    A0 (ADC0)   -> Visitor Button 4: Alarm Test / Mute  (Momentary to 3V3)
 * ============================================================================
 */

#include <Arduino.h>
#include <ESP8266WiFi.h>
#include <WiFiUdp.h>
#include <Servo.h>

// ============================================================================
// 1. CONFIGURATION CONSTANTS
// ============================================================================

const char* AP_SSID = "AquaShield_Hub";
const char* AP_PASS = "aquashield123";

const IPAddress FALLBACK_MASTER_IP(192, 168, 4, 1);
const uint16_t UDP_CMD_PORT = 4210;
const uint16_t UDP_ACK_PORT = 4211;

// --- Servo Pins (Unchanged) ---
const uint8_t PIN_SERVO_URBAN   = D1;  // GPIO5
const uint8_t PIN_SERVO_RURAL   = D2;  // GPIO4
const uint8_t PIN_SERVO_STORAGE = D5;  // GPIO14

// --- Relay Pins (Unchanged) ---
const uint8_t PIN_RELAY_RIVER1      = D6;  // GPIO12
const uint8_t PIN_RELAY_RIVER2      = D7;  // GPIO13
const uint8_t PIN_RELAY_FLOOD_MAKER = D0;  // GPIO16

// --- 4x Visitor Push Button Pins (Unchanged) ---
const uint8_t PIN_BTN1_FLOOD_SIM = D3;  // GPIO0  -> Momentary to GND
const uint8_t PIN_BTN2_RESET     = D4;  // GPIO2  -> Momentary to GND
const uint8_t PIN_BTN3_GATE_TEST = D8;  // GPIO15 -> Momentary to 3V3
const uint8_t PIN_BTN4_ALARM     = A0;  // ADC0   -> Momentary to 3V3

enum RelayDriveMode : uint8_t {
  RELAY_DRIVE_OPENDRAIN_LOW = 0,  // ON = OUTPUT LOW, OFF = INPUT High-Z (Fixes 5V PNP relays!)
  RELAY_DRIVE_PUSHPULL_LOW  = 1,  // ON = OUTPUT LOW, OFF = OUTPUT HIGH
  RELAY_DRIVE_ACTIVE_HIGH   = 2   // ON = OUTPUT HIGH, OFF = OUTPUT LOW
};

const uint8_t RELAY_BIT_RIVER1      = (1 << 0);
const uint8_t RELAY_BIT_RIVER2      = (1 << 1);
const uint8_t RELAY_BIT_FLOOD_MAKER = (1 << 2);

// --- Servo Motion Tuning ---
const int      SERVO_MIN_US         = 544;
const int      SERVO_MAX_US         = 2400;
const uint32_t SERVO_RAMP_MS        = 18;
const uint8_t  SERVO_STEP_DEG       = 2;
const bool     INVERT_URBAN_SERVO   = false;
const bool     INVERT_RURAL_SERVO   = false;
const bool     INVERT_STORAGE_SERVO = false;

// --- Timers ---
const uint32_t BTN_POLL_INTERVAL_MS   = 40;
const uint32_t BTN_DEBOUNCE_MS        = 60;
const uint32_t HEARTBEAT_INTERVAL_MS  = 450;
const uint32_t MASTER_TIMEOUT_MS      = 15000;
const uint32_t WIFI_RETRY_INTERVAL_MS = 12000;
const uint32_t SERIAL_LOG_INTERVAL_MS = 2000;

// ============================================================================
// 2. SHARED INTER-BOARD UDP PROTOCOL (Exact Match with Board1_Master.ino)
// ============================================================================

struct __attribute__((packed)) ControlPacket {
  uint8_t  magic1;          // 0xA5
  uint8_t  magic2;          // 0x5A
  uint16_t seq;
  uint8_t  mode;
  uint8_t  threatLevel;
  uint8_t  urbanAngle;
  uint8_t  ruralAngle;
  uint8_t  storageAngle;
  uint8_t  relayMask;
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
  uint8_t  buttonPressId;
  uint16_t buttonEventSeq;
  uint8_t  buttonLiveMask;
  uint32_t slaveUptimeSec;
  uint8_t  checksum;
};

uint8_t computeChecksum(const uint8_t* data, size_t len) {
  uint8_t cs = 0;
  for (size_t i = 0; i < len; i++) cs ^= data[i];
  return cs;
}

// ============================================================================
// 3. GLOBAL OBJECTS & RUNTIME STATE
// ============================================================================

WiFiUDP udp;
Servo servoUrban;
Servo servoRural;
Servo servoStorage;

uint8_t targetUrbanAngle   = 0;
uint8_t targetRuralAngle   = 0;
uint8_t targetStorageAngle = 0;

uint8_t currentUrbanAngle   = 0;
uint8_t currentRuralAngle   = 0;
uint8_t currentStorageAngle = 0;

uint8_t  appliedMode      = 0;
uint8_t  appliedThreat    = 0;
uint8_t  currentRelayMask = 0;
uint8_t  currentDriveMode = RELAY_DRIVE_OPENDRAIN_LOW;
uint16_t lastRxSeq        = 0;

bool     btnLastRaw[4]     = { false, false, false, false };
bool     btnStable[4]      = { false, false, false, false };
uint32_t btnChangedMs[4]   = { 0, 0, 0, 0 };
uint8_t  lastButtonPressId = 0;
uint16_t buttonEventSeq    = 0;
uint8_t  buttonLiveMask    = 0;
bool     pendingBtnRepeat  = false;
uint32_t btnRepeatAtMs     = 0;

uint32_t lastBtnPollMs     = 0;
uint32_t lastAdcPollMs     = 0;
bool     lastBtn4AdcState  = false;
uint32_t lastServoStepMs   = 0;
uint32_t ruralStartAfterMs = 0;
uint32_t storStartAfterMs  = 0;
uint32_t lastHeartbeatMs   = 0;
uint32_t lastMasterRxMs    = 0;
uint32_t lastWifiRetryMs   = 0;
uint32_t lastSerialLogMs   = 0;
bool     masterLinked      = false;
bool     failsafeTriggered = false;
bool     udpStarted        = false;
WiFiEventHandler discHandler;

// ============================================================================
// 4. RELAY DRIVER (OPEN-DRAIN / PUSH-PULL / ACTIVE-HIGH) & STAGGERED SERVOS
// ============================================================================

void driveRelayPin(uint8_t pin, bool turnOn, uint8_t driveMode) {
  if (driveMode == RELAY_DRIVE_ACTIVE_HIGH) {
    digitalWrite(pin, turnOn ? HIGH : LOW);
    pinMode(pin, OUTPUT);
  } else if (driveMode == RELAY_DRIVE_PUSHPULL_LOW) {
    digitalWrite(pin, turnOn ? LOW : HIGH);
    pinMode(pin, OUTPUT);
  } else {
    // Open-Drain Active-LOW: High-Z INPUT when OFF completely stops 5V PNP relay leak!
    if (turnOn) {
      digitalWrite(pin, LOW);
      pinMode(pin, OUTPUT);
    } else {
      pinMode(pin, INPUT);
    }
  }
}

void applyRelays(uint8_t mask, uint8_t driveMode) {
  currentRelayMask = mask & 0x07;
  currentDriveMode = (driveMode <= 2) ? driveMode : RELAY_DRIVE_OPENDRAIN_LOW;
  driveRelayPin(PIN_RELAY_RIVER1,      (currentRelayMask & RELAY_BIT_RIVER1)      != 0, currentDriveMode);
  driveRelayPin(PIN_RELAY_RIVER2,      (currentRelayMask & RELAY_BIT_RIVER2)      != 0, currentDriveMode);
  driveRelayPin(PIN_RELAY_FLOOD_MAKER, (currentRelayMask & RELAY_BIT_FLOOD_MAKER) != 0, currentDriveMode);
}

void writeServoAngle(Servo& s, uint8_t logicalAngle, bool invert) {
  uint8_t clamped  = constrain(logicalAngle, (uint8_t)0, (uint8_t)180);
  uint8_t physical = invert ? (uint8_t)(180 - clamped) : clamped;
  s.write(physical);
}

uint8_t stepToward(uint8_t current, uint8_t target, uint8_t step) {
  if (current < target) return (target - current <= step) ? target : (uint8_t)(current + step);
  if (current > target) return (current - target <= step) ? target : (uint8_t)(current - step);
  return current;
}

void updateServosSmooth(uint32_t now) {
  if ((uint32_t)(now - lastServoStepMs) < SERVO_RAMP_MS) return;
  lastServoStepMs = now;

  if (currentUrbanAngle != targetUrbanAngle) {
    currentUrbanAngle = stepToward(currentUrbanAngle, targetUrbanAngle, SERVO_STEP_DEG);
    writeServoAngle(servoUrban, currentUrbanAngle, INVERT_URBAN_SERVO);
  }
  if (currentRuralAngle != targetRuralAngle && (int32_t)(now - ruralStartAfterMs) >= 0) {
    currentRuralAngle = stepToward(currentRuralAngle, targetRuralAngle, SERVO_STEP_DEG);
    writeServoAngle(servoRural, currentRuralAngle, INVERT_RURAL_SERVO);
  }
  if (currentStorageAngle != targetStorageAngle && (int32_t)(now - storStartAfterMs) >= 0) {
    currentStorageAngle = stepToward(currentStorageAngle, targetStorageAngle, SERVO_STEP_DEG);
    writeServoAngle(servoStorage, currentStorageAngle, INVERT_STORAGE_SERVO);
  }
}

// ============================================================================
// 5. WI-FI (DHCP) & UDP LINK
// ============================================================================

IPAddress getMasterTargetIP() {
  IPAddress gw = WiFi.gatewayIP();
  if (gw[0] == 0) return FALLBACK_MASTER_IP;
  return gw;
}

void sendAckToMaster(uint32_t now) {
  if (WiFi.status() != WL_CONNECTED || !udpStarted) return;

  TelemetryAckPacket ack;
  ack.magic1          = 0x5A;
  ack.magic2          = 0xA5;
  ack.ackSeq          = lastRxSeq;
  ack.appliedMode     = appliedMode;
  ack.appliedThreat   = appliedThreat;
  ack.curUrbanAngle   = currentUrbanAngle;
  ack.curRuralAngle   = currentRuralAngle;
  ack.curStorageAngle = currentStorageAngle;
  ack.curRelayMask    = currentRelayMask;
  ack.curDriveMode    = currentDriveMode;
  ack.wifiRssi        = (int8_t)constrain(WiFi.RSSI(), -120, 0);
  ack.buttonPressId   = lastButtonPressId;
  ack.buttonEventSeq  = buttonEventSeq;
  ack.buttonLiveMask  = buttonLiveMask;
  ack.slaveUptimeSec  = now / 1000UL;
  ack.checksum        = computeChecksum(reinterpret_cast<const uint8_t*>(&ack), sizeof(ack) - 1);

  udp.beginPacket(getMasterTargetIP(), UDP_ACK_PORT);
  udp.write(reinterpret_cast<const uint8_t*>(&ack), sizeof(ack));
  udp.endPacket();

  lastHeartbeatMs = now;
}

void pollMasterCommands(uint32_t now) {
  if (!udpStarted) return;

  int packetSize = udp.parsePacket();
  while (packetSize > 0) {
    if (packetSize == (int)sizeof(ControlPacket)) {
      ControlPacket pkt;
      int len = udp.read(reinterpret_cast<uint8_t*>(&pkt), sizeof(pkt));
      if (len == (int)sizeof(pkt) && pkt.magic1 == 0xA5 && pkt.magic2 == 0x5A) {
        uint8_t expected = computeChecksum(reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt) - 1);
        if (pkt.checksum == expected) {
          uint8_t nextU = constrain(pkt.urbanAngle,   (uint8_t)0, (uint8_t)180);
          uint8_t nextR = constrain(pkt.ruralAngle,   (uint8_t)0, (uint8_t)180);
          uint8_t nextS = constrain(pkt.storageAngle, (uint8_t)0, (uint8_t)180);

          // Stagger multi-gate start by 60ms/120ms to halve peak servo inrush current!
          if (nextR != targetRuralAngle && nextU != targetUrbanAngle) ruralStartAfterMs = now + 60;
          if (nextS != targetStorageAngle && (nextU != targetUrbanAngle || nextR != targetRuralAngle)) storStartAfterMs = now + 120;

          lastRxSeq          = pkt.seq;
          appliedMode        = pkt.mode;
          appliedThreat      = pkt.threatLevel;
          targetUrbanAngle   = nextU;
          targetRuralAngle   = nextR;
          targetStorageAngle = nextS;
          applyRelays(pkt.relayMask, pkt.relayDriveMode);

          lastMasterRxMs    = now;
          masterLinked      = true;
          failsafeTriggered = false;
          sendAckToMaster(now);
        }
      }
    } else {
      while (udp.available()) udp.read();
    }
    packetSize = udp.parsePacket();
  }
}

void maintainWifiNonBlocking(uint32_t now) {
  if (WiFi.status() == WL_CONNECTED) {
    if (!udpStarted) {
      udp.begin(UDP_CMD_PORT);
      udpStarted = true;
      Serial.printf("[WiFi] CONNECTED to %s | IP: %s | RSSI: %d dBm\n",
                    AP_SSID, WiFi.localIP().toString().c_str(), WiFi.RSSI());
      sendAckToMaster(now);
    }
    return;
  }

  if (udpStarted) {
    udp.stop();
    udpStarted = false;
  }

  if ((uint32_t)(now - lastWifiRetryMs) >= WIFI_RETRY_INTERVAL_MS) {
    lastWifiRetryMs = now;
    WiFi.disconnect(false);
    WiFi.begin(AP_SSID, AP_PASS);
  }
}

// ============================================================================
// 6. 4x VISITOR PUSH BUTTONS (RF-SAFE THROTTLED POLLING)
// ============================================================================

void pollVisitorButtons(uint32_t now) {
  if ((uint32_t)(now - lastBtnPollMs) < BTN_POLL_INTERVAL_MS) return;
  lastBtnPollMs = now;

  bool raw[4];
  raw[0] = (digitalRead(PIN_BTN1_FLOOD_SIM) == LOW);
  raw[1] = (digitalRead(PIN_BTN2_RESET)     == LOW);
  raw[2] = (digitalRead(PIN_BTN3_GATE_TEST) == HIGH);

  if (WiFi.status() == WL_CONNECTED) {
    if ((uint32_t)(now - lastAdcPollMs) >= 150) {
      lastAdcPollMs = now;
      lastBtn4AdcState = (analogRead(PIN_BTN4_ALARM) > 700);
    }
    raw[3] = lastBtn4AdcState;
  } else {
    lastBtn4AdcState = false;
    raw[3] = false;
  }

  uint8_t live = 0;
  for (uint8_t i = 0; i < 4; i++) {
    if (raw[i] != btnLastRaw[i]) {
      btnLastRaw[i] = raw[i];
      btnChangedMs[i] = now;
    }
    if ((uint32_t)(now - btnChangedMs[i]) >= BTN_DEBOUNCE_MS) {
      if (raw[i] != btnStable[i]) {
        btnStable[i] = raw[i];
        if (btnStable[i]) {
          lastButtonPressId = i + 1;
          buttonEventSeq++;
          Serial.printf("[BTN] Visitor pressed Button %u (seq=%u)\n", lastButtonPressId, buttonEventSeq);
          sendAckToMaster(now);
          pendingBtnRepeat = true;
          btnRepeatAtMs = now + 80;
        }
      }
    }
    if (btnStable[i]) live |= (1 << i);
  }
  buttonLiveMask = live;

  if (pendingBtnRepeat && (int32_t)(now - btnRepeatAtMs) >= 0) {
    pendingBtnRepeat = false;
    sendAckToMaster(now);
  }
}

void checkFailsafe(uint32_t now) {
  if (masterLinked && (uint32_t)(now - lastMasterRxMs) >= MASTER_TIMEOUT_MS) {
    masterLinked = false;
    if (!failsafeTriggered) {
      failsafeTriggered = true;
      applyRelays(0, currentDriveMode);
      Serial.println("[FAILSAFE] Master timeout! Holding gates; all pumps OFF.");
    }
  }
}

// ============================================================================
// 7. SETUP & MAIN NON-BLOCKING LOOP
// ============================================================================

void setup() {
  // 1. Start all 3 relays in True High-Z OFF (`INPUT`) — zero boot chatter & zero 5V leak!
  applyRelays(0, RELAY_DRIVE_OPENDRAIN_LOW);

  // 2. Configure 4 Visitor Push Buttons
  pinMode(PIN_BTN1_FLOOD_SIM, INPUT_PULLUP);
  pinMode(PIN_BTN2_RESET,     INPUT_PULLUP);
  pinMode(PIN_BTN3_GATE_TEST, INPUT);

  Serial.begin(115200);
  Serial.println("\n====================================================");
  Serial.println(" AquaShield Active Flood Defence v3.0 (Board 2)");
  Serial.println("====================================================");

  servoUrban.attach(PIN_SERVO_URBAN,     SERVO_MIN_US, SERVO_MAX_US);
  servoRural.attach(PIN_SERVO_RURAL,     SERVO_MIN_US, SERVO_MAX_US);
  servoStorage.attach(PIN_SERVO_STORAGE, SERVO_MIN_US, SERVO_MAX_US);
  writeServoAngle(servoUrban,   0, INVERT_URBAN_SERVO);
  writeServoAngle(servoRural,   0, INVERT_RURAL_SERVO);
  writeServoAngle(servoStorage, 0, INVERT_STORAGE_SERVO);

  discHandler = WiFi.onStationModeDisconnected([](const WiFiEventStationModeDisconnected& evt) {
    Serial.printf("[WiFi] Disconnected (reason=%d)\n", (int)evt.reason);
  });
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.setSleepMode(WIFI_NONE_SLEEP);
  WiFi.setAutoReconnect(true);
  WiFi.hostname("AquaShield-Defence");
  WiFi.begin(AP_SSID, AP_PASS);
  lastWifiRetryMs = millis();
}

void loop() {
  uint32_t now = millis();

  maintainWifiNonBlocking(now);
  pollMasterCommands(now);
  pollVisitorButtons(now);
  updateServosSmooth(now);

  if (udpStarted && (uint32_t)(now - lastHeartbeatMs) >= HEARTBEAT_INTERVAL_MS) {
    sendAckToMaster(now);
  }

  checkFailsafe(now);

  if ((uint32_t)(now - lastSerialLogMs) >= SERIAL_LOG_INTERVAL_MS) {
    lastSerialLogMs = now;
    Serial.printf("[DEFENCE] WiFi:%s IP:%s Link:%s | Gates(U:%u R:%u S:%u) | Pumps(R1:%u R2:%u 12V:%u drv=%u)\n",
                  (WiFi.status() == WL_CONNECTED) ? "UP" : "DOWN",
                  WiFi.localIP().toString().c_str(),
                  masterLinked ? "SYNC" : "WAIT",
                  currentUrbanAngle, currentRuralAngle, currentStorageAngle,
                  (currentRelayMask & RELAY_BIT_RIVER1)      ? 1 : 0,
                  (currentRelayMask & RELAY_BIT_RIVER2)      ? 1 : 0,
                  (currentRelayMask & RELAY_BIT_FLOOD_MAKER) ? 1 : 0,
                  currentDriveMode);
  }
}
