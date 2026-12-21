<div align="center">

<img src="assets/hero_flood_barrier.jpg" alt="AQUASHIELD Hydraulic Flood Management" width="100%" />

# AQUASHIELD
### AI-Assisted Hydraulic Flood Management Network
**Predict. Store. Divert. Protect.**

[![Live Website](https://img.shields.io/badge/Live%20Website-GitHub%20Pages-06B6D4?style=for-the-badge&logo=github)](https://niravkum47-dot.github.io/aquashield-flood-control/)
[![Platform](https://img.shields.io/badge/Hardware-Dual%20ESP8266-0B1F3A?style=for-the-badge&logo=espressif)](WIRING_AND_SETUP.md)
[![Documentation](https://img.shields.io/badge/Report-10--Page%20PDF-0891B2?style=for-the-badge&logo=adobeacrobatreader)](AQUASHIELD_Project_Documentation.pdf)
[![License: MIT](https://img.shields.io/badge/License-MIT-22C55E?style=for-the-badge)](LICENSE)

[🌐 Live Website](https://niravkum47-dot.github.io/aquashield-flood-control/) • [📐 Architecture](#-system-architecture) • [📸 Photo Gallery](#-visual-showcase) • [🔌 Wiring Guide](WIRING_AND_SETUP.md) • [📄 Exhibition Package](#-exhibition--documentation-package)

</div>

---

## 🌊 Overview

**AQUASHIELD** is a science exhibition engineering project and working **Dual-ESP8266 IoT flood-defence prototype** designed to mitigate catastrophic riverine flooding—with a regional focus on the **Ganga River Basin in Bihar, India** (where ~73% of the geographical area is flood-prone).

The project combines:
1. **Operational IoT Prototype (v3.0 Pro Firmware):** Real-time ultrasonic water-level monitoring, barometric & rain sensing, automated 6-servo floodgates, 4-pump relay control (with Open-Drain Active-LOW hardware fix), Common-Anode RGB LED alert states, passive buzzer siren, and a dual-portal Wi-Fi web dashboard.
2. **Hydraulic Concept & Physical Model:** Triangular current reducers, boat passage lane, morning-glory (glory-hole) spillway diversion, off-stream retention storage, and urban/rural floodwalls.
3. **Proposed Basin-Scale AI Extension:** Conceptual LSTM time-series flood forecasting integrating IMD rainfall and CWC river-gauge telemetry.

---

## 🏗️ System Architecture

```mermaid
flowchart LR
    subgraph B1["Board 1: Master Hub (ESP8266)"]
        S1["HC-SR04 Ultrasonic\nWater Level"]
        S2["GY-68 BMP180\nPressure & Temp"]
        S3["Rain Drop Sensor\n(ADC0)"]
        LED["Common-Anode RGB LED\nGreen / Yellow / Red"]
        BUZ["5V Passive Buzzer\nWarning & Flood Siren"]
        R0["Master Warning Pump Relay"]
        WEB["Wi-Fi AP: AquaShield_Hub\n192.168.4.1 (/ & /admin)"]
        S1 & S2 & S3 --> WEB
        WEB --> LED & BUZ & R0
    end

    subgraph B2["Board 2: Active Flood Defence (ESP8266 Slave)"]
        G1["6x SG90 Servo Gates\n(Urban, Rural, Storage)"]
        P1["3x Pump Relays\n(2x Normal + 12V Surge)"]
        BTN["4x Visitor Buttons\n(Sim, Reset, Test, Siren)"]
    end

    WEB <-->|"ESP-NOW / Wi-Fi Sync"| B2
```

---

## 📸 Visual Showcase

| Component | Status | Visual |
| :--- | :---: | :---: |
| **Dual-ESP8266 IoT Sensor Hub**<br/>Real-time water level, rainfall, pressure telemetry, and web control | `Implemented` | <img src="assets/smart_iot_sensor_hub.jpg" width="260" alt="IoT Sensor Hub" /> |
| **Morning-Glory Spillway Diversion**<br/>Passive vertical drop-shaft diversion once crest elevation is exceeded | `Physical Model` | <img src="assets/glory_hole_spillway.jpg" width="260" alt="Morning-Glory Spillway" /> |
| **Triangular Current Reducers**<br/>Staggered upstream energy dissipators with dedicated boat passage | `Physical Model` | <img src="assets/river_current_breakers.jpg" width="260" alt="Current Reducers" /> |
| **Retention Basins & Storage**<br/>Off-stream reservoirs to attenuate peak monsoon discharge | `Proposed` | <img src="assets/water_reservoir_harvesting.jpg" width="260" alt="Retention Reservoir" /> |
| **Urban Floodwalls & Gates**<br/>Automated sluice gates protecting dense urban & rural zones | `Proposed` | <img src="assets/urban_floodwall_city.jpg" width="260" alt="Urban Floodwall" /> |

<details>
<summary><b>📸 View All 15 3D Model &amp; Fluid Simulation Photos (<code>photos/</code>)</b></summary>

| | | |
| :---: | :---: | :---: |
| <img src="photos/Screenshot%202026-10-29%20213554.png" width="260" /> | <img src="photos/Screenshot%202026-10-29%20215713.png" width="260" /> | <img src="photos/Screenshot%202026-10-29%20215729.png" width="260" /> |
| <img src="photos/Screenshot%202026-10-29%20215742.png" width="260" /> | <img src="photos/Screenshot%202026-10-29%20222513.png" width="260" /> | <img src="photos/Screenshot%202026-10-29%20222617.png" width="260" /> |
| <img src="photos/Screenshot%202026-10-29%20222628.png" width="260" /> | <img src="photos/Screenshot%202026-10-29%20222702.png" width="260" /> | <img src="photos/Screenshot%202026-10-29%20222849%20-%20Copy.png" width="260" /> |
| <img src="photos/Screenshot%202026-10-29%20222908%20-%20Copy.png" width="260" /> | <img src="photos/Screenshot%202026-10-29%20222930%20-%20Copy.png" width="260" /> | <img src="photos/Screenshot%202026-10-29%20222942%20-%20Copy.png" width="260" /> |
| <img src="photos/Screenshot%202026-10-29%20231609.png" width="260" /> | <img src="photos/Screenshot%202026-10-29%20233444.png" width="260" /> | <img src="photos/Screenshot%202026-10-29%20233517.png" width="260" /> |

</details>

---

## ⚖️ Engineering Scope: Implemented vs. Proposed

| Feature / Subsystem | Status | Details |
| :--- | :--- | :--- |
| **Dual-ESP8266 Master–Slave Firmware** | ✅ **Implemented** | `Board1_Master` & `Board2_Slave` with live telemetry sync and `192.168.4.1` portals |
| **Open-Drain 5V Relay Fix & Polarity Switch** | ✅ **Implemented** | Fixes 5V PNP relay "stuck ON" bug on 3.3V ESP8266 GPIOs with zero rewiring |
| **Common-Anode RGB LED State Machine** | ✅ **Implemented** | `Green` (Normal) → `Yellow` (Warning) → `Red` (Flood) |
| **Wet + Dry 4-Stage Flood Simulation Studio** | ✅ **Implemented** | 12V pump surge with Smart Overflow Auto-Cut + 24s choreographed dry demo |
| **Current Reducers & Spillway Layout** | 🧪 **Physical Model** | Scaled demonstration of flow deceleration, diversion outflow, and storage |
| **AI LSTM Flood Prediction** | 🔭 **Proposed** | Basin-scale forecasting using CWC river-level and IMD rainfall datasets |

---

## 📂 Repository Structure

```text
├── assets/                                # Exhibition photography used on the live website & README
├── photos/                                # 3D hydraulic model & fluid simulation screenshots (15 photos)
├── Board1_Master/                         # Master ESP8266 firmware (Sensors, RGB LED, Buzzer, Web Server)
├── Board2_Slave/                          # Slave ESP8266 firmware (6x Servo Gates, 3x Pump Relays, 4x Buttons)
├── index.html                             # Responsive GitHub Pages project showcase website
├── WIRING_AND_SETUP.md                    # Complete pinout tables, safety notes & v3.0 firmware guide
├── AQUASHIELD_Project_Documentation.pdf   # Exact 10-page technical engineering report
├── AQUASHIELD_Presentation.pptx           # 18-slide editable widescreen presentation (16:9)
├── AQUASHIELD_Presentation.pdf            # High-resolution PDF export of the presentation
├── AQUASHIELD_Presentation_Speech.pdf     # Two-presenter 4–6 min speech + 5 judges' Q&As
├── CREDITS.md                             # Hydrological data sources & stock image attributions
└── LICENSE                                # MIT License
```

---

## 🚀 Quick Start (Firmware & Web Portal)

1. **Wire Hardware:** Follow the pinout tables in [`WIRING_AND_SETUP.md`](WIRING_AND_SETUP.md) (ensure common `GND` across Board 1, Board 2, and the external `5V ≥ 3A` servo PSU).
2. **Flash Firmware:** Open `Board1_Master/Board1_Master.ino` and `Board2_Slave/Board2_Slave.ino` in **Arduino IDE** with the ESP8266 board package installed.
3. **Connect to Portal:**
   - **Wi-Fi SSID:** `AquaShield_Hub` | **Password:** `aquashield123`
   - **Visitor Display:** `http://192.168.4.1/`
   - **Admin Control App:** `http://192.168.4.1/admin` *(Default PIN: `1234`)*

---

## 📄 Exhibition & Documentation Package

- 📘 **[Technical Project Documentation (10 Pages)](AQUASHIELD_Project_Documentation.pdf)** — Problem statement, Bihar/Ganga basin analysis, hydraulic principles, architecture, and references.
- 📊 **[Exhibition Presentation (PDF)](AQUASHIELD_Presentation.pdf)** / **[Editable (PPTX)](AQUASHIELD_Presentation.pptx)** — 18-slide widescreen deck.
- 🎤 **[Presentation Speech & Judges Q&A (PDF)](AQUASHIELD_Presentation_Speech.pdf)** — Two-presenter script with 30s intro and 5 technical Q&As.

---

<div align="center">
  <sub>Built for Science Exhibition &amp; Flood Resilience Research · Licensed under <a href="LICENSE">MIT</a> · <a href="CREDITS.md">Credits &amp; Attributions</a></sub>
</div>
