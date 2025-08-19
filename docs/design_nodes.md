# Design Notes

- The project uses **ESP-IDF v5.5**.
- Initially, we simulate sensor values instead of connecting hardware.
- BLE advertising will carry:
  - Temperature
  - Humidity
- Later stages: add real sensor over I2C (e.g., DHT11, BME280).
- Future enhancement: OTA updates and mobile app integration.
