#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <math.h>
#include <time.h>
#include <sys/time.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BMP280.h>
#include <TinyGPSPlus.h>
#include <TM1637Display.h>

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
const uint8_t SEG_ERR3[] = { // E-03: GPS Fix / Time Timeout
  SEG_A | SEG_D | SEG_E | SEG_F | SEG_G, SEG_G, SEG_A | SEG_B | SEG_C | SEG_D | SEG_E | SEG_F, SEG_A | SEG_B | SEG_C | SEG_D | SEG_G
};
const uint8_t SEG_WAIT[] = { // ---- (Waiting for GPS Lock)
  SEG_G, SEG_G, SEG_G, SEG_G
};

// --- Calibration & File Variables ---
float calibratedSeaLevelHpa = 1013.25;
int timezoneOffsetHours = 0;
char activeLogFilename[32] = "/ski_log_default.csv";

// --- 5Hz Buffering Configuration ---
const int BUFFER_SIZE = 50; // 50 samples @ 5Hz = flushes every 10 seconds
int currentIndex = 0;

struct SensorData {
  unsigned long timestamp;
  char dateStr[12];
  char timeStr[10];
  float temperature;
  float pressureHpa;
  float bmpCalibratedAlt;
  float bmpRawAlt;
  double latitude;
  double longitude;
  double gpsAltitude;
  double speedKmph;
  double speedMps;
  double courseDeg;
  uint32_t satellites;
  double hdop;
};

SensorData dataBuffer[BUFFER_SIZE];
unsigned long lastPollTime = 0;
const unsigned long pollInterval = 200; // 5Hz (200ms)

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
  Serial.print("[1/3] Testing BMP280 Barometer... ");
  if (!bmp.begin(0x76) && !bmp.begin(0x77)) {
    haltWithError(SEG_ERR1, "BMP280 not detected! Halting.");
  }
  bmp.setSampling(Adafruit_BMP280::MODE_NORMAL,
                  Adafruit_BMP280::SAMPLING_X2,
                  Adafruit_BMP280::SAMPLING_X16,
                  Adafruit_BMP280::FILTER_X16,
                  Adafruit_BMP280::STANDBY_MS_500);
  
  float initialPressurePa = bmp.readPressure();
  float initialTemp = bmp.readTemperature();
  if (isnan(initialPressurePa) || isnan(initialTemp) || initialPressurePa <= 0) {
    haltWithError(SEG_ERR1, "BMP280 invalid readings! Halting.");
  }
  Serial.printf("PASS (Temp: %.2f C, Press: %.2f hPa)\n", initialTemp, initialPressurePa / 100.0);

  // 3. Test MicroSD Card
  Serial.print("[2/3] Testing MicroSD Card... ");
  if (!SD.begin(SD_CS_PIN)) {
    haltWithError(SEG_ERR2, "SD.begin() failed! Halting.");
  }
  Serial.println("PASS (Card mounted)");

  // 4. Test GPS & Wait for Valid Coordinates, Altitude, and Time at 9600 Baud
  Serial.println("[3/3] Waiting for GPS satellite fix at 9600 baud...");
  Serial2.begin(GPS_BAUD, SERIAL_8N1, 16, 17);
  display.setSegments(SEG_WAIT);

  unsigned long gpsStart = millis();
  bool gpsLocked = false;

  while (millis() - gpsStart < GPS_LOCK_TIMEOUT_MS) {
    while (Serial2.available() > 0) {
      gps.encode(Serial2.read());
    }

    if (gps.location.isValid() && gps.altitude.isValid() && gps.time.isValid() && gps.date.isValid() && gps.satellites.value() >= 3) {
      gpsLocked = true;
      break;
    }

    static unsigned long lastWaitLog = 0;
    if (millis() - lastWaitLog >= 2000) {
      lastWaitLog = millis();
      Serial.printf("   Searching satellites... Visible: %d\n", gps.satellites.value());
    }
  }

  if (!gpsLocked) {
    haltWithError(SEG_ERR3, "GPS lock timed out! Halting.");
  }

  // --- Post-Lock Calibration & Internal RTC Sync ---
  double lat = gps.location.lat();
  double lng = gps.location.lng();
  double gpsAlt = gps.altitude.meters();

  // Auto-calculate Solar Timezone Offset from Longitude (15 degrees per hour)
  timezoneOffsetHours = (int)round(lng / 15.0);

  // Set ESP32 internal RTC clock using GPS UTC time + timezone offset
  struct tm gpsTm = {0};
  gpsTm.tm_year = gps.date.year() - 1900;
  gpsTm.tm_mon  = gps.date.month() - 1;
  gpsTm.tm_mday = gps.date.day();
  gpsTm.tm_hour = gps.time.hour();
  gpsTm.tm_min  = gps.time.minute();
  gpsTm.tm_sec  = gps.time.second();
  
  time_t epochTime = mktime(&gpsTm) + (timezoneOffsetHours * 3600);
  struct timeval tv = { .tv_sec = epochTime, .tv_usec = 0 };
  settimeofday(&tv, NULL);

  // Generate dynamic log filename based on current date (e.g., /ski_2026-11-21.csv)
  time_t now;
  time(&now);
  struct tm* timeinfo = localtime(&now);
  strftime(activeLogFilename, sizeof(activeLogFilename), "/ski_%Y-%m-%d.csv", timeinfo);

  // Initialize today's CSV file with header if it doesn't exist
  if (!SD.exists(activeLogFilename)) {
    File initFile = SD.open(activeLogFilename, FILE_WRITE);
    if (initFile) {
      initFile.println("Uptime_ms,Date,Time,Temp_C,Pressure_hPa,BMP_Calib_Alt_m,BMP_Raw_Alt_m,Lat,Lng,GPS_Alt_m,Speed_kmph,Speed_mps,Course_deg,Satellites,HDOP");
      initFile.close();
    }
  }

  // Calibrate BMP280 Sea-Level Pressure to match initial GPS altitude
  float currentPressHpa = bmp.readPressure() / 100.0;
  calibratedSeaLevelHpa = currentPressHpa / pow(1.0 - (gpsAlt / 44330.0), 5.255);

  Serial.printf("PASS! GPS Locked & RTC Synced.\n");
  Serial.printf("-> Log File: %s\n", activeLogFilename);
  Serial.printf("-> Auto-Timezone Offset: UTC%+d hours\n", timezoneOffsetHours);
  Serial.printf("-> BMP280 Calibrated Sea-Level Pressure: %.2f hPa\n", calibratedSeaLevelHpa);

  display.setSegments(SEG_PASS);
  delay(2000);
  Serial.println("=== ALL TESTS PASSED. STARTING FULL 5HZ TELEMETRY LOGGING ===\n");
}

void loop() {
  // Continuously feed GPS stream (updates coordinates/speed even if time runs on internal RTC)
  while (Serial2.available() > 0) {
    gps.encode(Serial2.read());
  }

  // Retrieve current running time from internal ESP32 RTC (runs independently of GPS lock status)
  time_t now;
  time(&now);
  struct tm* timeinfo = localtime(&now);

  // Update TM1637 Display with Local 24-Hour Time (HH:MM) and Flashing Colon Heartbeat
  int displayTime = (timeinfo->tm_hour * 100) + timeinfo->tm_min;
  bool colonBlink = ((millis() / 500) % 2 == 0); // Flashes every 500ms
  uint8_t colonMask = colonBlink ? 0b01000000 : 0x00;
  display.showNumberDecEx(displayTime, colonMask, true);

  // Poll all sensors at 5Hz (every 200ms)
  if (millis() - lastPollTime >= pollInterval) {
    lastPollTime = millis();

    dataBuffer[currentIndex].timestamp = millis();
    
    strftime(dataBuffer[currentIndex].dateStr, sizeof(dataBuffer[currentIndex].dateStr), "%Y-%m-%d", timeinfo);
    strftime(dataBuffer[currentIndex].timeStr, sizeof(dataBuffer[currentIndex].timeStr), "%H:%M:%S", timeinfo);

    // BMP280 Full Measurements
    dataBuffer[currentIndex].temperature = bmp.readTemperature();
    dataBuffer[currentIndex].pressureHpa = bmp.readPressure() / 100.0;
    dataBuffer[currentIndex].bmpCalibratedAlt = bmp.readAltitude(calibratedSeaLevelHpa);
    dataBuffer[currentIndex].bmpRawAlt = bmp.readAltitude(1013.25);

    // GPS Full Measurements (fallback to 0 if fix is momentarily lost)
    if (gps.location.isValid()) {
      dataBuffer[currentIndex].latitude = gps.location.lat();
      dataBuffer[currentIndex].longitude = gps.location.lng();
    } else {
      dataBuffer[currentIndex].latitude = 0.0;
      dataBuffer[currentIndex].longitude = 0.0;
    }
    
    dataBuffer[currentIndex].gpsAltitude = gps.altitude.isValid() ? gps.altitude.meters() : 0.0;
    dataBuffer[currentIndex].speedKmph = gps.speed.isValid() ? gps.speed.kmph() : 0.0;
    dataBuffer[currentIndex].speedMps = gps.speed.isValid() ? gps.speed.mps() : 0.0;
    dataBuffer[currentIndex].courseDeg = gps.course.isValid() ? gps.course.deg() : 0.0;
    dataBuffer[currentIndex].satellites = gps.satellites.isValid() ? gps.satellites.value() : 0;
    dataBuffer[currentIndex].hdop = gps.hdop.isValid() ? gps.hdop.hdop() : 99.9;

    // Output live sample to Serial Console
    Serial.printf("[%s] T:%.1fC | P:%.1fhPa | Alt(Cal/GPS):%.1f/%.1fm | Spd:%.1fkm/h | Hdg:%.0f° | Sats:%u\n",
      dataBuffer[currentIndex].timeStr,
      dataBuffer[currentIndex].temperature,
      dataBuffer[currentIndex].pressureHpa,
      dataBuffer[currentIndex].bmpCalibratedAlt,
      dataBuffer[currentIndex].gpsAltitude,
      dataBuffer[currentIndex].speedKmph,
      dataBuffer[currentIndex].courseDeg,
      dataBuffer[currentIndex].satellites
    );

    currentIndex++;

    // Flush buffer to MicroSD every 50 samples (10 seconds)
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
      dataFile.printf("%lu,%s,%s,%.2f,%.2f,%.2f,%.2f,%.6f,%.6f,%.2f,%.2f,%.2f,%.2f,%u,%.2f\n",
        dataBuffer[i].timestamp,
        dataBuffer[i].dateStr,
        dataBuffer[i].timeStr,
        dataBuffer[i].temperature,
        dataBuffer[i].pressureHpa,
        dataBuffer[i].bmpCalibratedAlt,
        dataBuffer[i].bmpRawAlt,
        dataBuffer[i].latitude,
        dataBuffer[i].longitude,
        dataBuffer[i].gpsAltitude,
        dataBuffer[i].speedKmph,
        dataBuffer[i].speedMps,
        dataBuffer[i].courseDeg,
        dataBuffer[i].satellites,
        dataBuffer[i].hdop
      );
    }
    dataFile.close();
    Serial.printf("--> [SD] Flushed 50 records to %s\n", activeLogFilename);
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