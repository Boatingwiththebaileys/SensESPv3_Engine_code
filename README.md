# Boating With The Baileys — ESP32 Engine Monitor
# Feb 2026

A [SensESP v3](https://github.com/SignalK/SensESP) firmware for an ESP32 that monitors a marine engine and engine room, publishing all data to a [Signal K](https://signalk.org/) server over WiFi.

---

## What It Does

The device reads data from multiple sensors, processes it, and streams live values to Signal K as standard marine data paths. All sensor parameters are configurable via the SensESP web UI without reflashing.

---

## Sensors & Signal K Paths

| Sensor | Hardware | Signal K Path |
|---|---|---|
| Exhaust temperature | Dallas OneWire (pin 17) | `propulsion.engine.exhaustTemperature` |
| Oil temperature | Dallas OneWire (pin 17) | `propulsion.engine.oilTemperature` |
| Engine RPM | Digital pulse counter (pin 16) | `propulsion.engine.revolutions` |
| Fuel consumption rate | Digital pulse counter (pin 16) | `propulsion.engine.fuel.rate` |
| Coolant temperature | Resistive sender via ADC (pin 36) | `propulsion.engine.temperature` |
| Coolant sender resistance | Resistive sender via ADC (pin 36) | `propulsion.engine.temperature.senderResistance` |
| Bilge water present | Digital input (pin 25) | `propulsion.engine.bilge` |
| Engine room temperature | BMP280 I2C | `propulsion.engineRoom.temperature` |
| Engine room pressure | BMP280 I2C | `propulsion.engineRoom.pressure` |

---

## Hardware

- **MCU**: ESP32 (Denky32 / WROOM-32)
- **OneWire temperature sensors**: Dallas DS18B20 — exhaust and oil galleries (pin 17)
- **RPM / fuel pulse input**: Hall effect or reed switch, active-low (pin 16)
- **Coolant temperature sender**: Resistive NTC sender — voltage divider with 120Ω series resistor, fed into ESP32 ADC pin 36
- **Bilge float switch**: Digital input with internal pull-up (pin 25)
- **BMP280**: I2C barometric pressure and temperature sensor — engine room ambient
- **Signal K server**: Raspberry Pi or similar at `192.168.0.215:3000`

---

## Software

- **Framework**: Arduino (PlatformIO)
- **Target board**: `denky32`
- **Main library**: [SensESP v3](https://github.com/SignalK/SensESP) `>=3.0.0-beta.6`
- **WebSocket transport**: Custom compatibility shim (`lib/esp_websocket_compat`) wrapping [arduinoWebSockets](https://github.com/Links2004/arduinoWebSockets) to satisfy the SensESP IDF WebSocket client API
- **Signal K authentication**: JWT token passed in the WebSocket upgrade handshake header

---

## Configuration

Once the device is on the network, browse to its IP address to access the SensESP config UI. Parameters are grouped by sensor:

1. **Exhaust Temp** — OneWire device ID, calibration, SK path
2. **Oil Temp** — OneWire device ID, calibration, SK path
3. **Engine RPM** — frequency multiplier, moving average, SK path
4. **Fuel Rate** — moving average, RPM→flow curve, SK path
5. **Coolant Temp** — voltage divider values (R1, Vin), ohm→Kelvin curve, calibration, moving average, SK paths

Changes take effect immediately without reflashing.

---

## Building & Flashing

```bash
# Build
pio run

# Flash
pio run --target upload

# Monitor serial output
pio device monitor
```

---

## Project

Part of the **Boating With The Baileys** boat projects
