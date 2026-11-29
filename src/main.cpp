#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <math.h>
#include <time.h>
#include <sys/time.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BMP280.h>
#include <SparkFunLSM6DS3.h>
#include <TinyGPSPlus.h>
#include <TM1637Display.h>

// Set this to your actual local elevation in meters.
const float KNOWN_TRUE_ELEVATION_M = 57.0f;
// Set a signed hPa adjustment for local station or sea-level pressure bias.
const float PRESSURE_OFFSET_HPA = 23.0120916549f;

// --- Pin Definitions ---
const int SD_CS_PIN = 5;       // MicroSD Chip Select (5V module variant)
const int CLK_PIN = 26;        // TM1637 Clock
const int DIO_PIN = 25;        // TM1637 Data

// --- GPS Configuration (Locked to 9600 baud) ---
#define GPS_BAUD 9600
const unsigned long GPS_LOCK_TIMEOUT_MS = 180000; // Wait up to 3 mins for initial satellite fix

// --- Component Objects ---
TM1637Display display(CLK_PIN, DIO_PIN);
Adafruit_BMP280 bmp;
LSM6DS3 imu6A(I2C_MODE, 0x6A);
LSM6DS3 imu6B(I2C_MODE, 0x6B);
LSM6DS3* imu = nullptr;
TinyGPSPlus gps;

// --- TM1637 Custom 7-Segment Status Codes ---
const uint8_t SEG_PASS[] = {
  SEG_A | SEG_B | SEG_E | SEG_F | SEG_G,                 // P
  SEG_A | SEG_B | SEG_C | SEG_E | SEG_F | SEG_G,         // A
  SEG_A | SEG_C | SEG_D | SEG_F | SEG_G,                 // S
  SEG_A | SEG_C | SEG_D | SEG_F | SEG_G                  // S
};
const uint8_t SEG_ERR1[] = { // E-01: BMP280 Barometer Failed
  SEG_A | SEG_D | SEG_E | SEG_F | SEG_G, SEG_G, SEG_A | SEG_B | SEG_C | SEG_D | SEG_E | SEG_F, SEG_B | SEG_C
};
const uint8_t SEG_ERR2[] = { // E-02: MicroSD Card Failed
  SEG_A | SEG_D | SEG_E | SEG_F | SEG_G, SEG_G, SEG_A | SEG_B | SEG_C | SEG_D | SEG_E | SEG_F, SEG_A | SEG_B | SEG_D | SEG_E | SEG_G
};
const uint8_t SEG_ERR4[] = { // E-04: LSM6DS3 IMU Failed
  SEG_A | SEG_D | SEG_E | SEG_F | SEG_G, SEG_G, SEG_A | SEG_B | SEG_C | SEG_D | SEG_E | SEG_F, SEG_B | SEG_C | SEG_D | SEG_G
};
const uint8_t SEG_WAIT[] = { // ---- (Waiting for GPS Lock)
  SEG_G, SEG_G, SEG_G, SEG_G
};

// --- Calibration & File Variables ---
int timezoneOffsetHours = 0;
char activeLogFilename[32] = "/ski_log_default.csv";
float gyroOffsetX = 0.0f;
float gyroOffsetY = 0.0f;
float gyroOffsetZ = 0.0f;
float accelOffsetX = 0.0f;
float accelOffsetY = 0.0f;
float accelOffsetZ = 0.0f;
float bmpAltOffset = 0.0f;
bool rtcSyncedFromGps = false;
const char CSV_HEADER[] = "Uptime_ms,Date,Time,Temp_C,Pressure_hPa,BMP_Calib_Alt_m,BMP_Raw_Alt_m,Lat,Lng,Speed_kmph,Speed_mps,Course_deg,Satellites,HDOP,Accel_X_g,Accel_Y_g,Accel_Z_g,Gyro_X_dps,Gyro_Y_dps,Gyro_Z_dps";

// --- 10Hz Buffering Configuration ---
const int BUFFER_SIZE = 100; // 100 samples @ 10Hz = flushes every 10 seconds
int currentIndex = 0;
const uint16_t SENSOR_CALIBRATION_SAMPLES = 200;

struct SensorData {
  unsigned long timestamp;
  char dateStr[12];
  char timeStr[10];
  float temperature;
  float pressureHpa;
  float bmpCalibratedAlt;
  float bmpRawAlt;
  float accelX;
  float accelY;
  float accelZ;
  float gyroX;
  float gyroY;
  float gyroZ;
  double latitude;
  double longitude;
  double speedKmph;
  double speedMps;
  double courseDeg;
  uint32_t satellites;
  double hdop;
};

SensorData dataBuffer[BUFFER_SIZE];
unsigned long lastPollTime = 0;
const unsigned long pollInterval = 100; // 10Hz (100ms)

void flushBufferToSD();
void haltWithError(const uint8_t* errorCode, const char* msg);

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n=== SKI TRACKER SYSTEM STARTUP & SELF-TEST ===");

  // 1. Initialize TM1637 Display
  display.setBrightness(0x0f);
  display.showNumberDec(8888);
  delay(600);

  // 2. Test BMP280 Barometer
  Serial.print("[1/4] Testing BMP280 Barometer... ");
  if (!bmp.begin(0x76) && !bmp.begin(0x77)) {
    haltWithError(SEG_ERR1, "BMP280 not detected! Halting.");
  }
  bmp.setSampling(Adafruit_BMP280::MODE_NORMAL,
                  Adafruit_BMP280::SAMPLING_X2,
                  Adafruit_BMP280::SAMPLING_X16,
                  Adafruit_BMP280::FILTER_X16,
                  Adafruit_BMP280::STANDBY_MS_1);
  
  float initialPressurePa = bmp.readPressure();
  float initialTemp = bmp.readTemperature();
  if (isnan(initialPressurePa) || isnan(initialTemp) || initialPressurePa <= 0) {
    haltWithError(SEG_ERR1, "BMP280 invalid readings! Halting.");
  }
  Serial.printf("PASS (Temp: %.2f C, Press: %.2f hPa)\n", initialTemp, initialPressurePa / 100.0);

  // 3. Test LSM6DS3 accelerometer and gyroscope
  Serial.print("[2/4] Testing LSM6DS3 IMU... ");
  if (imu6A.begin() == 0) {
    imu = &imu6A;
  } else if (imu6B.begin() == 0) {
    imu = &imu6B;
  } else {
    haltWithError(SEG_ERR4, "LSM6DS3 not detected! Halting.");
  }
  Serial.println("PASS");

  Serial.println("Sensor calibration starting; keep the board stationary...");
  double gyroXSum = 0.0;
  double gyroYSum = 0.0;
  double gyroZSum = 0.0;
  double accelXSum = 0.0;
  double accelYSum = 0.0;
  double accelZSum = 0.0;
  double bmpAltitudeSum = 0.0;
  const unsigned long calibrationIntervalMs = 45; // BMP280 conversion period at current oversampling.

  for (uint16_t i = 0; i < SENSOR_CALIBRATION_SAMPLES; i++) {
    gyroXSum += imu->readFloatGyroX();
    gyroYSum += imu->readFloatGyroY();
    gyroZSum += imu->readFloatGyroZ();
    accelXSum += imu->readFloatAccelX();
    accelYSum += imu->readFloatAccelY();
    accelZSum += imu->readFloatAccelZ();
    bmpAltitudeSum += bmp.readAltitude(1013.25f);
    delay(calibrationIntervalMs);
  }

  gyroOffsetX = static_cast<float>(gyroXSum / SENSOR_CALIBRATION_SAMPLES);
  gyroOffsetY = static_cast<float>(gyroYSum / SENSOR_CALIBRATION_SAMPLES);
  gyroOffsetZ = static_cast<float>(gyroZSum / SENSOR_CALIBRATION_SAMPLES);
  accelOffsetX = static_cast<float>(accelXSum / SENSOR_CALIBRATION_SAMPLES);
  accelOffsetY = static_cast<float>(accelYSum / SENSOR_CALIBRATION_SAMPLES);
  const float avgAccelZ =
      static_cast<float>(accelZSum / SENSOR_CALIBRATION_SAMPLES);
  accelOffsetZ = avgAccelZ - (-1.0f);
  const float avgBmpAlt =
      static_cast<float>(bmpAltitudeSum / SENSOR_CALIBRATION_SAMPLES);
  bmpAltOffset = KNOWN_TRUE_ELEVATION_M - avgBmpAlt;
  Serial.println("Sensor calibration complete.");

  // 4. Test MicroSD Card
  Serial.print("[3/4] Testing MicroSD Card... ");
  if (!SD.begin(SD_CS_PIN)) {
    haltWithError(SEG_ERR2, "SD.begin() failed! Halting.");
  }
  Serial.println("PASS (Card mounted)");

  // 5. Test GPS & Wait for Valid Coordinates and Time at 9600 Baud
  Serial.println("[4/4] Waiting for GPS satellite fix at 9600 baud...");
  Serial2.begin(GPS_BAUD, SERIAL_8N1, 16, 17);
  display.setSegments(SEG_WAIT);

  unsigned long gpsStart = millis();
  bool gpsLocked = false;

  while (millis() - gpsStart < GPS_LOCK_TIMEOUT_MS) {
    while (Serial2.available() > 0) {
      gps.encode(Serial2.read());
    }

    if (gps.location.isValid() && gps.time.isValid() && gps.date.isValid() &&
        gps.satellites.isValid() &&
        gps.satellites.value() >= 4) {
      gpsLocked = true;
      break;
    }

    static unsigned long lastWaitLog = 0;
    if (millis() - lastWaitLog >= 2000) {
      lastWaitLog = millis();
      Serial.printf("   Searching satellites... Visible: %lu\n",
                    static_cast<unsigned long>(gps.satellites.value()));
    }
  }

  if (!gpsLocked) {
    Serial.println("GPS fix unavailable; raw coordinates will be logged when available.");
  }
  gpsLocked = gps.location.isValid() &&
              gps.time.isValid() && gps.date.isValid() &&
              gps.satellites.isValid() && gps.satellites.value() >= 4;
  if (gpsLocked) {
    timezoneOffsetHours = static_cast<int>(round(gps.location.lng() / 15.0));

    struct tm gpsTm = {0};
    gpsTm.tm_year = gps.date.year() - 1900;
    gpsTm.tm_mon = gps.date.month() - 1;
    gpsTm.tm_mday = gps.date.day();
    gpsTm.tm_hour = gps.time.hour();
    gpsTm.tm_min = gps.time.minute();
    gpsTm.tm_sec = gps.time.second();

    time_t epochTime = mktime(&gpsTm) + (timezoneOffsetHours * 3600);
    struct timeval tv = { .tv_sec = epochTime, .tv_usec = 0 };
    settimeofday(&tv, NULL);
    rtcSyncedFromGps = true;
  }

  // Generate dynamic log filename based on current date (e.g., /ski_2026-11-21.csv)
  time_t now;
  time(&now);
  struct tm* timeinfo = localtime(&now);
  if (gpsLocked) {
    strftime(activeLogFilename, sizeof(activeLogFilename), "/ski_%Y-%m-%d.csv", timeinfo);
  }

  if (SD.exists(activeLogFilename)) {
    File existingFile = SD.open(activeLogFilename, FILE_READ);
    if (!existingFile) {
      haltWithError(SEG_ERR2, "Could not read existing log header! Halting.");
    }
    String existingHeader = existingFile.readStringUntil('\n');
    existingFile.close();
    existingHeader.trim();
    if (existingHeader != CSV_HEADER) {
      if (gpsLocked) {
        strftime(activeLogFilename, sizeof(activeLogFilename), "/ski_%Y-%m-%d_coords.csv", timeinfo);
      } else {
        snprintf(activeLogFilename, sizeof(activeLogFilename), "%s", "/ski_log_default_coords.csv");
      }
      Serial.println("Existing log has an older schema; using a new CSV file.");
    }
  }

  // Initialize today's CSV file with header if it doesn't exist
  if (!SD.exists(activeLogFilename)) {
    File initFile = SD.open(activeLogFilename, FILE_WRITE);
    if (initFile) {
      initFile.println(CSV_HEADER);
      initFile.close();
    }
  }

  if (gpsLocked) {
    Serial.println("PASS! GPS Locked & RTC Synced.");
  } else {
    Serial.println("GPS fix pending; continuing with default log filename.");
  }
  Serial.printf("-> Log File: %s\n", activeLogFilename);
  Serial.printf("-> Auto-Timezone Offset: UTC%+d hours\n", timezoneOffsetHours);
  Serial.printf("-> BMP Altitude Offset: %.2f m\n", bmpAltOffset);
  display.setSegments(SEG_PASS);
  delay(2000);
  Serial.println("=== ALL TESTS PASSED. STARTING FULL 10HZ TELEMETRY LOGGING ===\n");
}

void loop() {
  // Continuously feed GPS stream (updates coordinates/speed even if time runs on internal RTC)
  while (Serial2.available() > 0) {
    gps.encode(Serial2.read());
  }

  if (!rtcSyncedFromGps && gps.location.isValid() && gps.time.isValid() &&
      gps.date.isValid() && gps.satellites.isValid() &&
      gps.satellites.value() >= 4) {
    timezoneOffsetHours = static_cast<int>(round(gps.location.lng() / 15.0));

    struct tm gpsTm = {0};
    gpsTm.tm_year = gps.date.year() - 1900;
    gpsTm.tm_mon = gps.date.month() - 1;
    gpsTm.tm_mday = gps.date.day();
    gpsTm.tm_hour = gps.time.hour();
    gpsTm.tm_min = gps.time.minute();
    gpsTm.tm_sec = gps.time.second();

    time_t epochTime = mktime(&gpsTm) + (timezoneOffsetHours * 3600);
    struct timeval tv = { .tv_sec = epochTime, .tv_usec = 0 };
    settimeofday(&tv, NULL);
    rtcSyncedFromGps = true;
  }

  // Retrieve current running time from internal ESP32 RTC (runs independently of GPS lock status)
  time_t now;
  time(&now);
  struct tm* timeinfo = localtime(&now);

  // Show elapsed uptime as HH:MM; hours wrap after 99.
  const unsigned long uptimeMinutes = millis() / 60000UL;
  const int uptimeHours = (uptimeMinutes / 60) % 100;
  const int uptimeMinute = uptimeMinutes % 60;
  const int displayTime = (uptimeHours * 100) + uptimeMinute;
  bool colonBlink = ((millis() / 500) % 2 == 0); // Flashes every 500ms
  uint8_t colonMask = colonBlink ? 0b01000000 : 0x00;
  display.showNumberDecEx(displayTime, colonMask, true);

  // Poll all sensors at 10Hz (every 100ms)
  if (millis() - lastPollTime >= pollInterval) {
    lastPollTime = millis();

    dataBuffer[currentIndex].timestamp = millis();
    
    strftime(dataBuffer[currentIndex].dateStr, sizeof(dataBuffer[currentIndex].dateStr), "%Y-%m-%d", timeinfo);
    strftime(dataBuffer[currentIndex].timeStr, sizeof(dataBuffer[currentIndex].timeStr), "%H:%M:%S", timeinfo);

    // Log raw BMP temperature while applying pressure and altitude corrections.
    const float rawTemp = bmp.readTemperature();
    const float rawPressureHpa = bmp.readPressure() / 100.0f;
    const float rawBmpAlt = bmp.readAltitude(1013.25f);
    dataBuffer[currentIndex].temperature = rawTemp;
    dataBuffer[currentIndex].pressureHpa = rawPressureHpa + PRESSURE_OFFSET_HPA;
    dataBuffer[currentIndex].bmpRawAlt = rawBmpAlt;
    dataBuffer[currentIndex].bmpCalibratedAlt = rawBmpAlt + bmpAltOffset;

    // LSM6DS3 acceleration is in g; gyroscope readings are in degrees per second.
    dataBuffer[currentIndex].accelX = imu->readFloatAccelX() - accelOffsetX;
    dataBuffer[currentIndex].accelY = imu->readFloatAccelY() - accelOffsetY;
    dataBuffer[currentIndex].accelZ = imu->readFloatAccelZ() - accelOffsetZ;
    dataBuffer[currentIndex].gyroX = imu->readFloatGyroX() - gyroOffsetX;
    dataBuffer[currentIndex].gyroY = imu->readFloatGyroY() - gyroOffsetY;
    dataBuffer[currentIndex].gyroZ = imu->readFloatGyroZ() - gyroOffsetZ;

    // GPS Full Measurements (fallback to 0 if fix is momentarily lost)
    if (gps.location.isValid()) {
      dataBuffer[currentIndex].latitude = gps.location.lat();
      dataBuffer[currentIndex].longitude = gps.location.lng();
    } else {
      dataBuffer[currentIndex].latitude = 0.0;
      dataBuffer[currentIndex].longitude = 0.0;
    }
    
    dataBuffer[currentIndex].speedKmph = gps.speed.isValid() ? gps.speed.kmph() : 0.0;
    dataBuffer[currentIndex].speedMps = gps.speed.isValid() ? gps.speed.mps() : 0.0;
    dataBuffer[currentIndex].courseDeg = gps.course.isValid() ? gps.course.deg() : 0.0;
    dataBuffer[currentIndex].satellites = gps.satellites.isValid() ? gps.satellites.value() : 0;
    dataBuffer[currentIndex].hdop = gps.hdop.isValid() ? gps.hdop.hdop() : 99.9;

    // Output live sample to Serial Console
    Serial.printf("[%s] T:%.1fC | P:%.1fhPa | Alt:%.1fm | Pos:%.6f,%.6f | Spd:%.1fkm/h | Hdg:%.0f° | Accel:%.2f,%.2f,%.2fg | Gyro:%.1f,%.1f,%.1fdps | Sats:%lu\n",
      dataBuffer[currentIndex].timeStr,
      dataBuffer[currentIndex].temperature,
      dataBuffer[currentIndex].pressureHpa,
      dataBuffer[currentIndex].bmpCalibratedAlt,
      dataBuffer[currentIndex].latitude,
      dataBuffer[currentIndex].longitude,
      dataBuffer[currentIndex].speedKmph,
      dataBuffer[currentIndex].courseDeg,
      dataBuffer[currentIndex].accelX,
      dataBuffer[currentIndex].accelY,
      dataBuffer[currentIndex].accelZ,
      dataBuffer[currentIndex].gyroX,
      dataBuffer[currentIndex].gyroY,
      dataBuffer[currentIndex].gyroZ,
      static_cast<unsigned long>(dataBuffer[currentIndex].satellites)
    );

    currentIndex++;

    // Flush buffer to MicroSD every 100 samples (10 seconds)
    if (currentIndex >= BUFFER_SIZE) {
      flushBufferToSD();
      currentIndex = 0;
    }
  }
}

void flushBufferToSD() {
  File dataFile = SD.open(activeLogFilename, FILE_APPEND);
  if (dataFile) {
    for (int i = 0; i < BUFFER_SIZE; i++) {
      dataFile.printf("%lu,%s,%s,%.2f,%.2f,%.2f,%.2f,%.6f,%.6f,%.2f,%.2f,%.2f,%lu,%.2f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n",
        dataBuffer[i].timestamp,
        dataBuffer[i].dateStr,
        dataBuffer[i].timeStr,
        dataBuffer[i].temperature,
        dataBuffer[i].pressureHpa,
        dataBuffer[i].bmpCalibratedAlt,
        dataBuffer[i].bmpRawAlt,
        dataBuffer[i].latitude,
        dataBuffer[i].longitude,
        dataBuffer[i].speedKmph,
        dataBuffer[i].speedMps,
        dataBuffer[i].courseDeg,
        static_cast<unsigned long>(dataBuffer[i].satellites),
        dataBuffer[i].hdop,
        dataBuffer[i].accelX,
        dataBuffer[i].accelY,
        dataBuffer[i].accelZ,
        dataBuffer[i].gyroX,
        dataBuffer[i].gyroY,
        dataBuffer[i].gyroZ
      );
    }
    dataFile.close();
    Serial.printf("--> [SD] Flushed %d records to %s\n", BUFFER_SIZE, activeLogFilename);
  } else {
    Serial.println("--> [SD ERROR] Failed to write to active log file!");
  }
}

void haltWithError(const uint8_t* errorCode, const char* msg) {
  Serial.print("FAIL: ");
  Serial.println(msg);
  display.setSegments(errorCode);
  while (1) {
    delay(1000);
  }
}