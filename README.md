# AQUASHIELD – AI-Assisted Hydraulic Flood Management Network

> **Predict. Store. Divert. Protect.**  
> An intelligent, multi-node flood prediction and automated water management system designed for high-risk river basins (such as the Ganga River Basin in Bihar, India).

---

## 🚀 Overview

**AQUASHIELD** is an advanced flood-management concept and working IoT prototype designed to mitigate catastrophic riverine flooding. By combining real-time environmental telemetry (water level ultrasonic sensors, barometric pressure, rainfall detection) with automated local actuation (drainage pumps, spillway gates, and dynamic RGB warning indicators), AQUASHIELD bridges the gap between early warning and active hydraulic control.

The project features a **Master-Slave ESP8266 IoT architecture** communicating over local Wi-Fi / ESP-NOW, paired with a web dashboard for remote monitoring and manual override.

---

## 🛠️ System Architecture & Features

```
[ Sensor Nodes / Slave ESP8266 ] --(Wi-Fi / MQTT / HTTP)---> [ Master ESP8266 Hub ]
                                                                     |
                                      +------------------------------+------------------------------+
                                      |                              |                              |
                             [ OLED Display ]               [ Common-Anode RGB LED ]        [ Relay Actuators ]
                           (Real-time Telemetry)           (Warning / Flood States)         (Pumps & Gates)
```

1. **Dual-Node ESP8266 Network:** Master unit aggregates sensor readings and hosts the local web server; Slave unit extends sensor coverage across retention basins or diversion channels.
2. **Intelligent LED State Machine:** Custom Common-Anode RGB LED logic providing distinct visual feedback:
   - **Green:** Normal operating conditions.
   - **Yellow / Amber:** Warning state (elevated water level / heavy rain detected).
   - **Red:** Critical flood state (automated actuation triggered).
3. **Web Dashboard & Manual Override:** Responsive web interface allowing remote monitoring and safe relay control with immediate state synchronization.
4. **Hydraulic Simulation Concept:** Conceptual scalability towards basin-wide reservoir storage, morning-glory spillway diversion, and automated floodplain zoning.

---

## 📂 Repository Structure

```text
├── Board1_Master/               # Master ESP8266 firmware (Web Server, Sensor Hub, Relay & LED Control)
├── Board2_Slave/                # Slave ESP8266 firmware (Remote telemetry node)
├── AQUASHIELD_Presentation.pptx # 18-Slide professional exhibition presentation (Widescreen 16:9)
├── AQUASHIELD_Presentation.pdf  # PDF export of the presentation
├── AQUASHIELD_Project_Documentation.pdf # Exact 10-page comprehensive technical project report
├── AQUASHIELD_Presentation_Speech.pdf   # Two-presenter viva voce speech and judges Q&A script
└── WIRING_AND_SETUP.md          # Detailed hardware wiring, pinout, and library installation guide
```

---

## 📋 Hardware Requirements (Prototype)

- **Microcontrollers:** 2x NodeMCU ESP8266 Wi-Fi Development Boards
- **Water Level Sensor:** Ultrasonic Distance Sensor (HC-SR04)
- **Environmental Sensor:** BMP180 / BME280 Barometric Pressure & Temperature Sensor
- **Actuators:** 2-Channel 5V Relay Module (connected to drainage pumps/valves)
- **Indicators:** 0.96" I2C OLED Display (128x64) & Common-Anode RGB LED (3.3V common VCC, RGB tied to GPIO sink pins)

---

## ⚙️ Getting Started & Installation

### 1. Arduino IDE Setup
1. Install [Arduino IDE](https://www.arduino.cc/).
2. Add ESP8266 board manager URL in Preferences: `http://arduino.esp8266.com/stable/package_esp8266com_index.json`
3. Install required libraries via Library Manager:
   - `ESP8266WiFi`
   - `ESP8266WebServer`
   - `Adafruit_GFX`
   - `Adafruit_SSD1306`
   - `NewPing` (or standard ultrasonic timing)

### 2. Uploading Firmware
- **Important:** As per system specifications, upload **`Board1_Master`** code to your Master ESP8266 board. Ensure Wi-Fi credentials in the source code match your local access point or AP mode configuration.

---

## 📄 Documentation & Exhibition Package

All presentation slides, technical reports, and viva voce scripts are included directly in the repository root for science exhibitions and engineering evaluations:
- **Project Report:** See `AQUASHIELD_Project_Documentation.pdf` (10 pages of in-depth hydraulic and software design).
- **Presentation Deck:** See `AQUASHIELD_Presentation.pptx` / `AQUASHIELD_Presentation.pdf`.
- **Speech Script:** See `AQUASHIELD_Presentation_Speech.pdf`.

---

## 📜 License & Attribution
Developed for science exhibitions and flood resilience research. All technical documentation, code, and presentation materials are open under the MIT License. See `CREDITS.md` for stock photography and research acknowledgments.
