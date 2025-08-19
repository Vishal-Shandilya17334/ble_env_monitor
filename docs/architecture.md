# Architecture

## Purpose
This project demonstrates a **BLE-based environment monitoring system** on ESP32.  
It will broadcast sensor readings via BLE advertising packets.

## Modules
1. **BLE Stack Integration** - Using ESP-IDF BLE APIs
2. **Sensor Interface** - Simulated first, later real I2C-based sensors
3. **Data Encoding** - Custom BLE service/characteristics
4. **Power Management** - Future scope for IoT battery devices

## Data Flow
App Main → BLE Init → Sensor Data Fetch → BLE Advertising
