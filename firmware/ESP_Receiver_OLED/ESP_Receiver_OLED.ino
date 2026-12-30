#include <WiFi.h>
#include <WiFiUdp.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <math.h>

constexpr char NETWORK[] = "IMU-Bench";
// Set the same local Wi-Fi passphrase on both boards before uploading.
constexpr char PASSWORD[] = "REPLACE_WITH_LOCAL_PASSPHRASE";
constexpr uint16_t PORT = 4210;
const IPAddress ADDRESS(192, 168, 4, 1);
const IPAddress MASK(255, 255, 255, 0);
WiFiUDP udp;
bool ready = false;

constexpr unsigned long LIVE_TIMEOUT_MS = 1000;
constexpr unsigned long REFRESH_MS = 250;
Adafruit_SSD1306 oled(128, 64, &Wire, -1);
bool oledReady = false;
bool seenImu = false;
bool seenTest = false;
unsigned long lastImu = 0;
unsigned long lastSequence = 0;
unsigned long lastSenderTime = 0;
unsigned long lastRefresh = 0;
unsigned long lastBarometer = 0;
float referencePressure = 0;
float pressurePa = 0;
float altitude = 0;
float peakAltitude = 0;
float acceleration = 0;
float turnRate = 0;

void beginDisplay() {
  if (!Wire.begin(21, 22)) return;
  Wire.setTimeOut(10);
  for (uint8_t address : {0x3C, 0x3D}) {
    Wire.beginTransmission(address);
    if (Wire.endTransmission() == 0) {
      oledReady = oled.begin(SSD1306_SWITCHCAPVCC, address, false, false);
      break;
    }
  }
  if (!oledReady) Serial.println("OLED unavailable. USB telemetry is still supported.");
}

void notePacket(const char *packet, unsigned long now) {
  unsigned long sequence, senderTime;
  float ax, ay, az, gx, gy, gz, pressure, temperature;
  const int fields = sscanf(packet, "IMU,%lu,%lu,%f,%f,%f,%f,%f,%f,%f,%f",
      &sequence, &senderTime, &ax, &ay, &az, &gx, &gy, &gz, &pressure, &temperature);
  if (fields < 8) {
    if (sscanf(packet, "TEST,%lu,%lu", &sequence, &senderTime) == 2) seenTest = true;
    return;
  }

  const float nextAcceleration = sqrtf(ax*ax + ay*ay + az*az);
  const float nextTurnRate = sqrtf(gx*gx + gy*gy + gz*gz);
  if (!isfinite(nextAcceleration) || !isfinite(nextTurnRate)) return;
  if (seenImu && senderTime >= lastSenderTime && sequence <= lastSequence) return;

  seenImu = true;
  lastImu = now;
  lastSequence = sequence;
  lastSenderTime = senderTime;
  acceleration = nextAcceleration;
  turnRate = nextTurnRate;

  if (fields == 10 && isfinite(pressure) && pressure > 0 && isfinite(temperature)) {
    if (referencePressure == 0) referencePressure = pressure;
    altitude = 44330.0f * (1.0f - powf(pressure / referencePressure, 1.0f / 5.255f));
    if (altitude > peakAltitude) peakAltitude = altitude;
    pressurePa = pressure;
    lastBarometer = now;
  }
}

void centerText(int y, uint8_t size, const char *text) {
  oled.setTextSize(size);
  const int width = static_cast<int>(strlen(text)) * 6 * size;
  oled.setCursor(width < oled.width() ? (oled.width() - width) / 2 : 0, y);
  oled.print(text);
}

void displayRow(int y, const char *label, const char *value) {
  oled.setCursor(0, y);
  oled.print(label);
  const int valueX = oled.width() - 6 * static_cast<int>(strlen(value));
  const int afterLabel = 6 * (static_cast<int>(strlen(label)) + 1);
  oled.setCursor(valueX > afterLabel ? valueX : afterLabel, y);
  oled.print(value);
}

void refreshDisplay(unsigned long now, bool force = false) {
  if (!oledReady || (!force && now - lastRefresh < REFRESH_MS)) return;
  lastRefresh = now;
  const bool live = ready && seenImu && now - lastImu < LIVE_TIMEOUT_MS;
  const bool barometerFresh = live && referencePressure > 0 &&
                              now - lastBarometer < LIVE_TIMEOUT_MS;

  oled.clearDisplay();
  oled.setTextColor(SSD1306_WHITE);
  oled.setTextWrap(false);
  oled.cp437(true);
  const char *status = !ready ? "RECEIVER ERROR" : live ? "LIVE IMU"
      : seenImu ? "NO RECENT DATA" : seenTest ? "TEST MODE" : "WAITING FOR IMU";
  centerText(4, 1, status);

  char value[24];
  if (barometerFresh) snprintf(value, sizeof(value), "%.1f m", altitude);
  centerText(16, 2, barometerFresh ? value : "-- m");

  oled.setTextSize(1);
  if (referencePressure > 0) snprintf(value, sizeof(value), "%.1f m", peakAltitude);
  displayRow(32, "Peak", referencePressure > 0 ? value : "--");
  if (barometerFresh) snprintf(value, sizeof(value), "%.2f hPa", pressurePa / 100.0f);
  displayRow(40, "Pressure", barometerFresh ? value : "--");
  if (live) snprintf(value, sizeof(value), "%.2f g", acceleration);
  displayRow(48, "Accel", live ? value : "--");
  if (live) snprintf(value, sizeof(value), "%.0f %c/s", turnRate, 248);
  displayRow(56, "Turn", live ? value : "--");
  oled.display();
}

void setup() {
  Serial.begin(115200);
  WiFi.mode(WIFI_AP);
  ready = WiFi.softAPConfig(ADDRESS, ADDRESS, MASK)
       && WiFi.softAP(NETWORK, PASSWORD)
       && udp.begin(PORT);
  beginDisplay();
  refreshDisplay(millis(), true);
  if (!ready) {
    Serial.println("Receiver setup failed.");
    return;
  }
  Serial.println("Receiver ready. Waiting for FireBeetle packets.");
  Serial.println("TEST,seq,ms");
  Serial.println("IMU,seq,ms,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,pressure_pa,barometer_temp_c");
}

void receivePacket() {
  if (!ready) return;
  const int size = udp.parsePacket();
  if (size <= 0) return;
  char packet[144];
  const int count = udp.read(packet, sizeof(packet) - 1);
  if (count != size) {
    while (udp.available()) udp.read();
    Serial.println("Incomplete or oversized packet.");
    return;
  }
  packet[count] = '\0';
  Serial.println(packet);
  if (oledReady) notePacket(packet, millis());
}

void loop() {
  receivePacket();
  refreshDisplay(millis());
}
