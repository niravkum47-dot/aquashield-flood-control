# AquaShield Dual-ESP8266 Automated Flood Defence System (v3.0 Pro Firmware)

## 1. What's New in v3.0 (Zero Wiring Changes!)

1. **5V Relay "Stuck ON" Fix (True Open-Drain Driver + Live Polarity Selector):**
   - Standard 5V PNP relay modules (`MOD-QC0305`) stay ON when an ESP8266 outputs `3.3V HIGH` because $5.0\text{V} - 3.3\text{V} = 1.7\text{V}$ still drives the relay's transistor base.
   - Both boards now default to **Open-Drain Active-LOW** (`OUTPUT LOW` = ON, High-Impedance `INPUT` = OFF) — turning 5V relays 100% OFF without changing a single wire!
   - If any relay module uses **Active-HIGH** logic (`HIGH` = ON, `LOW` = OFF), you can switch it live with 1 tap in the Admin App under **`Relay & PIN` → Relay Signal Polarity Fix** (synced automatically to both boards and saved in EEPROM).
2. **Instant 1-Tap Pump & Gate Control + Emergency Master Cut-Off:**
   - Tapping any pump `ON/OFF` button or moving any gate slider in the Admin App now works **immediately on the first click** (seamlessly entering Manual Override without ignoring clicks).
   - Added a master **`All Pumps: ALLOWED / FORCE OFF`** safety switch that stops all pumps across both boards in any mode.
   - `Normal River` pumps now start **OFF** by default on fresh setup so relays stay quiet on a dry table until you turn them ON.
3. **Upgraded Flood Simulation Studio (Wet + Dry Modes):**
   - **Wet 12V Pump Sim:** Surges real water via the 12V pump with **Smart Overflow Auto-Cut** (automatically cuts the 12V inflow 2.5s after water hits the Flood Limit so your exhibition table never overflows!).
   - **4-Stage Choreographed Showcase Sim (24s):** Walks judges automatically through **Stage 1 (Storm Surge)** → **Stage 2 (Warning Zone + `45°` Diversion)** → **Stage 3 (Critical Flood + Sealed Walls + Siren + What-To-Do Guide)** → **Stage 4 (All-Clear Recovery)** — works even **completely dry without water**!
4. **Staggered Hydraulic Servo Motion & Live Wi-Fi RSSI:**
   - Multi-gate movements stagger start times by `60 ms` / `120 ms` to cut 5V servo inrush current spikes in half while moving smoothly at `2° / 18 ms`.

---

## 2. Complete Wiring Pinout Tables (100% Unchanged)

### Board 1: Master Hub (Sensors, Warning Pump Relay, City Passive Buzzer & Web Server)

| NodeMCU Pin | GPIO | Component & Pin | Electrical / Safety Notes |
| :--- | :--- | :--- | :--- |
| **`D1`** | `GPIO5` | **GY-68 BMP180** `SCL` | I2C Clock — power BMP180 from **`3V3`**. |
| **`D2`** | `GPIO4` | **GY-68 BMP180** `SDA` | I2C Data. |
| **`A0`** | `ADC0` | **Rain Drop Sensor** `AO` | **Power Rain Module from `3V3` (NOT `5V`)** to stay within `0–3.3V`. |
| **`D0`** | `GPIO16` | **HC-SR04** `TRIG` | Ultrasonic trigger output. |
| **`D6`** | `GPIO12` | **HC-SR04** `ECHO` | **Voltage Divider Required:** `ECHO → 1kΩ → D6 → 2kΩ → GND` (drops `5V` to `3.3V`). Power HC-SR04 `VCC` from `Vin (5V)`. |
| **`D5`** | `GPIO14` | **RGB LED** Red (`R`) | Common Anode (`3.3V` common, `LOW = ON`): `220Ω–330Ω` resistor. |
| **`D7`** | `GPIO13` | **RGB LED** Green (`G`) | `220Ω–330Ω` resistor (Green = Normal, Yellow `R+G` = Warning, Red = Flood). |
| **`D4`** | `GPIO2` | **RGB LED** Blue (`B`) | `470Ω` resistor. |
| **`D8`** | `GPIO15` | **5V Passive Buzzer (`+`)** | `150Ω` series resistor; `-` to `GND` (plays intermittent beep in Warning & dual-tone siren in Flood). |
| **`D3`** | `GPIO0` | **Master Warning Pump Relay (`IN`)** | Open-Drain Active-LOW (`D3` temporarily unplugged only if USB upload fails to sync). |

---

### Board 2: Active Flood Defence Unit (6x Servo Gates, 3x Pump Relays & 4x Visitor Buttons)

| NodeMCU Pin | GPIO | Component & Pin | Wiring / Power Notes |
| :--- | :--- | :--- | :--- |
| **`D1`** | `GPIO5` | **Gates 1 & 2 (2x SG90 Paired)** — Urban Flood Wall | Signal Y-split; power from **External 5V ≥ 3A**. |
| **`D2`** | `GPIO4` | **Gates 3 & 4 (2x SG90 Paired)** — Rural Flood Wall | Signal Y-split; power from **External 5V ≥ 3A**. |
| **`D5`** | `GPIO14` | **Storage Gates A & B (2x SG90 Paired)** — Storage Area | Signal Y-split; power from **External 5V ≥ 3A**. |
| **`D6`** | `GPIO12` | **Relay 1 (`IN`)** — Normal River Pump 1 (`3V–5V`) | Open-Drain Active-LOW (or selectable Active-HIGH in Admin App). |
| **`D7`** | `GPIO13` | **Relay 2 (`IN`)** — Normal River Pump 2 (`3V–5V`) | Open-Drain Active-LOW. |
| **`D0`** | `GPIO16` | **Relay 3 (`IN`)** — **12V High-Pressure Pump** | Open-Drain Active-LOW. |
| **`D3`** | `GPIO0` | **Visitor Button 1** (*Simulate Flood*) | Momentary push button between **`D3` and `GND`**. |
| **`D4`** | `GPIO2` | **Visitor Button 2** (*Normal River / Reset*) | Momentary push button between **`D4` and `GND`**. |
| **`D8`** | `GPIO15` | **Visitor Button 3** (*Test All 6 Gates*) | Momentary push button between **`D8` and `3V3`**. |
| **`A0`** | `ADC0` | **Visitor Button 4** (*City Siren Test / Mute*) | Momentary push button between **`A0` and `3V3`** (optional `10kΩ` to `GND`). |
| **`GND`** | Ground | **Common Ground Bus** | **MANDATORY:** Tie Board 1 `GND`, Board 2 `GND`, and External `5V PSU GND`! |

---

## 3. Web Portals & Calibration

- **Wi-Fi Hotspot:** `AquaShield_Hub` | **Password:** `aquashield123`
- **Public Visitor Display:** `http://192.168.4.1/`
- **Admin App:** `http://192.168.4.1/admin` *(Default PIN: **`1234`**, or type `RESETPIN` in USB Serial Monitor at `115200` baud if forgotten)*
