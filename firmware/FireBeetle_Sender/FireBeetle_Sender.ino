#include <WiFi.h>
#include <WiFiUdp.h>
#include <Wire.h>
#include <Adafruit_BMP3XX.h>
#include <math.h>
#include <LittleFS.h>

constexpr char NETWORK[] = "IMU-Bench";
// Set the same local Wi-Fi passphrase on both boards before uploading.
constexpr char PASSWORD[] = "REPLACE_WITH_LOCAL_PASSPHRASE";
constexpr uint16_t PORT = 4210;
constexpr unsigned long SAMPLE_INTERVAL_MS = 50;
uint8_t mpuAddress = 0x68;
const IPAddress RECEIVER(192, 168, 4, 1);
WiFiUDP udp;
Adafruit_BMP3XX barometer;
bool barometerReady = false;

uint8_t probeAddress(uint8_t address) {
  Wire.beginTransmission(address);
  return Wire.endTransmission();
}

void printBusStatus(const char *stage) {
  Serial.printf("I2C %s (0 means answered):\n", stage);
  const uint8_t addresses[] = {0x68, 0x69, 0x77, 0x76};
  for (uint8_t address : addresses) {
    Serial.printf("  0x%02X -> %u\n", address, probeAddress(address));
  }
}

void setupBarometer() {
  barometerReady = barometer.begin_I2C(0x77, &Wire) || barometer.begin_I2C(0x76, &Wire);
  if (!barometerReady) {
    Serial.println("BMP388 unavailable. Sending IMU readings only.");
    return;
  }
  barometer.setTemperatureOversampling(BMP3_NO_OVERSAMPLING);
  barometer.setPressureOversampling(BMP3_OVERSAMPLING_2X);
  barometer.setOutputDataRate(BMP3_ODR_50_HZ);
  Serial.println("BMP388 ready. Appending pressure (Pa) and temperature (C).");
}
bool live = false;
unsigned long lastSample = 0;
unsigned long sequence = 0;
constexpr size_t MAX_LOG_BYTES = 384 * 1024;
constexpr size_t LOG_FREE_RESERVE = 64 * 1024;
File logFile;
bool logMounted = false;
bool logStarted = false;
size_t loggedBytes = 0;
unsigned long lastFlush = 0;
bool wifiWasConnected = false;
unsigned long lastBarometerWarning = 0;

void mountLog() {
  logMounted = LittleFS.begin(false);
  if (!logMounted) Serial.println("Onboard logging unavailable. See LOG INIT in the setup instructions.");
}

void listLogs() {
  if (!logMounted) {
    Serial.println("Onboard logging is unavailable.");
    return;
  }
  File root = LittleFS.open("/");
  Serial.println("Saved logs:");
  for (File log = root.openNextFile(); log; log = root.openNextFile()) {
    if (!log.isDirectory() && String(log.name()).startsWith("run_")) {
      Serial.printf("  %s (%u bytes)\n", log.name(), static_cast<unsigned>(log.size()));
    }
  }
}

void readLog(const String &value) {
  if (!logMounted || value.length() != 3 ||
      value[0] < '0' || value[0] > '9' ||
      value[1] < '0' || value[1] > '9' ||
      value[2] < '0' || value[2] > '9') {
    Serial.println("Use LOG READ followed by the three digits in a saved log name.");
    return;
  }
  if (logFile) logFile.flush();
  const String path = "/run_" + value + ".csv";
  File saved = LittleFS.open(path, FILE_READ);
  if (!saved) {
    Serial.println("Log not found. Send LOG LIST.");
    return;
  }

  // Exporting over USB pauses sampling, so do this after the test.
  Serial.printf("BEGIN %s\n", path.c_str());
  uint8_t bytes[256];
  while (saved.available()) {
    const size_t count = saved.read(bytes, sizeof(bytes));
    if (!count) break;
    Serial.write(bytes, count);
  }
  Serial.println("END LOG");
}

void appendLog(const char *row, bool connected, bool imuOK, unsigned long now) {
  if (!logMounted) return;
  if (!logStarted) {
    logStarted = true;
    if (LittleFS.totalBytes() - LittleFS.usedBytes() <= MAX_LOG_BYTES + LOG_FREE_RESERVE) {
      Serial.println("Not enough onboard log space. Previous recordings are kept.");
      return;
    }
    for (int index = 1; index <= 999; ++index) {
      char path[20];
      snprintf(path, sizeof(path), "/run_%03d.csv", index);
      if (LittleFS.exists(path)) continue;
      logFile = LittleFS.open(path, FILE_WRITE);
      if (logFile) {
        loggedBytes = logFile.println("sequence,sender_ms,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,pressure_pa,barometer_temp_c,wifi_connected,imu_ok");
        lastFlush = now;
        Serial.printf("Recording onboard to %s\n", path);
      }
      break;
    }
  }
  if (!logFile) return;

  const size_t count = logFile.printf("%s,%u,%u\n", row, connected ? 1U : 0U, imuOK ? 1U : 0U);
  loggedBytes += count;
  if (count != strlen(row) + 5 || loggedBytes >= MAX_LOG_BYTES) {
    logFile.close();
    Serial.println("Onboard log stopped (write error or run size limit). Live telemetry can continue.");
  } else if (now - lastFlush >= 1000) {
    logFile.flush();
    lastFlush = now;
  }
}

bool setRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(mpuAddress);
  Wire.write(reg);
  Wire.write(value);
  const uint8_t result = Wire.endTransmission();
  if (result != 0) {
    Serial.printf("MPU register 0x%02X write failed at 0x%02X (I2C status %u).\n",
                  reg, mpuAddress, result);
  }
  return result == 0;
}

int16_t readAxis() {
  const uint16_t high = Wire.read();
  const uint16_t low = Wire.read();
  return static_cast<int16_t>((high << 8) | low);
}

void startLive() {
  mpuAddress = 0x68;
  if (probeAddress(mpuAddress) != 0 && probeAddress(0x69) == 0) mpuAddress = 0x69;
  live = setRegister(0x6B, 0) && setRegister(0x1C, 0) && setRegister(0x1B, 0);
  if (live) {
    lastSample = millis();
    Serial.printf("MPU ready at 0x%02X. Sending live readings when Wi-Fi connects.\n", mpuAddress);
  } else {
    Serial.println("MPU setup failed. Continuing with test packets.");
  }
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(100);
  Serial.println("Starting FireBeetle I2C diagnostics");
  if (!Wire.begin(21, 22, 100000)) {
    Serial.println("Could not start I2C on GPIO 21 and 22.");
    return;
  }
  Wire.setTimeOut(25);
  delay(100);
  printBusStatus("before BMP388 setup");
  setupBarometer();
  printBusStatus("after BMP388 setup");
  startLive();
  mountLog();
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(NETWORK, PASSWORD);
  Serial.println("Joining IMU-Bench. Send LIVE for MPU data, TEST for test packets.");
}

void loop() {
  if (Serial.available()) {
    String command = Serial.readStringUntil('\n');
    command.trim();
    if (command == "TEST") live = false;
    if (command == "LIVE") {
      printBusStatus("after LIVE command");
      startLive();
    }
    if (command == "LOG LIST") listLogs();
    if (command.startsWith("LOG READ ")) readLog(command.substring(9));
    if (command == "LOG STOP" && logFile) {
      logFile.close();
      Serial.println("Onboard log saved. Send LOG LIST to find its number.");
    }
    if (command == "LOG INIT" && !logMounted) {
      // Only format on an explicit serial command, never automatically.
      logMounted = LittleFS.begin(true);
      Serial.println(logMounted ? "Onboard log storage ready." : "Could not initialize onboard log storage.");
    }
  }

  const unsigned long now = millis();
  if (now - lastSample < SAMPLE_INTERVAL_MS) return;
  lastSample = now;

  const bool connected = WiFi.status() == WL_CONNECTED;
  if (connected != wifiWasConnected) {
    Serial.println(connected ? "Wi-Fi connected." : "Wi-Fi disconnected. Sampling continues.");
    wifiWasConnected = connected;
  }

  char packet[144];
  const unsigned long sampleNumber = sequence++;
  if (live) {
    Wire.beginTransmission(mpuAddress);
    Wire.write(0x3B);
    const bool imuOK = Wire.endTransmission(false) == 0 && Wire.requestFrom(mpuAddress, 14) == 14;
    int length;
    if (imuOK) {
      const int16_t ax = readAxis();
      const int16_t ay = readAxis();
      const int16_t az = readAxis();
      readAxis(); // Skip MPU temperature. The BMP388 supplies temperature.
      const int16_t gx = readAxis();
      const int16_t gy = readAxis();
      const int16_t gz = readAxis();
      length = snprintf(packet, sizeof(packet), "IMU,%lu,%lu,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f",
                        sampleNumber, now, ax/16384.0, ay/16384.0, az/16384.0,
                        gx/131.0, gy/131.0, gz/131.0);
    } else {
      while (Wire.available()) Wire.read();
      length = snprintf(packet, sizeof(packet), "IMU,%lu,%lu,,,,,,", sampleNumber, now);
    }
    if (length < 0 || length >= static_cast<int>(sizeof(packet))) return;
    const bool bmpOK = barometerReady && barometer.performReading()
        && isfinite(barometer.pressure) && barometer.pressure > 0 && isfinite(barometer.temperature);
    if (barometerReady && !bmpOK && now - lastBarometerWarning >= 1000) {
      Serial.println("BMP388 reading failed. Leaving pressure and temperature blank.");
      lastBarometerWarning = now;
    }
    const size_t space = sizeof(packet) - length;
    const int added = bmpOK
      ? snprintf(packet + length, space, ",%.2f,%.2f", barometer.pressure, barometer.temperature)
      : snprintf(packet + length, space, ",,");
    if (added < 0 || static_cast<size_t>(added) >= space) return;
    appendLog(packet + 4, connected, imuOK, now);
    if (!imuOK) return; // A missing MPU sample is shown as a gap, never invented.
  } else {
    snprintf(packet, sizeof(packet), "TEST,%lu,%lu", sampleNumber, now);
  }

  if (!connected) return;
  if (!udp.beginPacket(RECEIVER, PORT)) {
    Serial.println("UDP packet could not be started.");
    return;
  }
  udp.print(packet);
  if (udp.endPacket() == 1) Serial.println(packet);
  else Serial.println("UDP send failed.");
}