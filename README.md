# ski-tracker
ESP32-based ski tracker with BMP280, LSM6DS3 accelerometer/gyroscope, GPS, MicroSD logging, and a TM1637 display showing elapsed uptime in `HH:MM`.

The LSM6DS3 shares the I2C bus with the BMP280. Sensor telemetry is sampled at 10 Hz; acceleration is in g and gyroscope readings are in degrees per second. Samples are printed to Serial and added to each CSV record. The firmware tries both common LSM6DS3 I2C addresses (`0x6A` and `0x6B`).

Set `KNOWN_TRUE_ELEVATION_M` and `PRESSURE_OFFSET_HPA` near the top of `src/main.cpp` for the installation. BMP temperature is logged without an offset. Startup calibration averages 200 stationary IMU/barometer samples. GPS latitude and longitude are logged raw; GPS altitude is not used.
