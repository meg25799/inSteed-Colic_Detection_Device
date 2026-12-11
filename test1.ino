/*
  Horse band bring-up test: LILYGO T-Beam v1.2 (AXP2101, SX1276, 915 MHz)

  Tests, in one pass at boot and then once per second:
    PMU (battery), I2C scan, MPU6050, MAX32664 (alive check only),
    AD8232 ECG on GPIO36 + LO+ on GPIO39, microSD on its own SPI bus,
    LoRa transmit of one short packet per second.

  Arduino setup: Board = ESP32 Dev Module, PSRAM Enabled, Partition = Huge APP.
  Libraries (Library Manager): XPowersLib, RadioLib.  SD, SPI, Wire are built in.

  Serial monitor: 115200 baud.  Send 'p' to toggle raw ECG plotter mode
  (use Tools > Serial Plotter, close the Serial Monitor first).

  ATTACH THE ANTENNA BEFORE POWERING THE BOARD (transmitting without one can damage the radio).
  Not compiled by the author: if XPowersLib calls fail to compile, compare with
  LilyGO's example examples/PMU/... (API names vary slightly between versions).
*/

#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <RadioLib.h>
#define XPOWERS_CHIP_AXP2101
#include <XPowersLib.h>

// ---------- Pins (match your wiring schematic) ----------
const int PIN_SDA      = 21;
const int PIN_SCL      = 22;
const int PIN_ECG      = 36;   // AD8232 OUTPUT (ADC1)
const int PIN_LO_P     = 39;   // AD8232 LO+  (input-only)
const int PIN_SD_CS    = 4;    // shares the on-board red IO4 LED
const int PIN_SD_SCK   = 14;
const int PIN_SD_MISO  = 15;
const int PIN_SD_MOSI  = 13;
const int PIN_MAX_RST  = 2;    // MAX32664 RST (unplug while flashing)
const int PIN_MAX_MFIO = 25;   // MAX32664 MFIO

// ---------- LoRa settings (must match the receiver) ----------
const float LORA_FREQ = 915.0;
const float LORA_BW   = 125.0;
const int   LORA_SF   = 9;
const int   LORA_CR   = 7;      // 4/7
const int   LORA_SYNC = 0x12;
const int   LORA_PWR  = 10;     // dBm, keep low for bench tests

// T-Beam v1.2 SX1276: CS 18, DIO0 26, RST 23, DIO1 33.  SPI SCK 5, MISO 19, MOSI 27.
SX1276 radio = new Module(18, 26, 23, 33);

XPowersPMU PMU;
SPIClass sdSPI(HSPI);

bool pmuOK = false, mpuOK = false, sdOK = false, loraOK = false;
int  maxMode = -1;              // -1 = no reply, 0 = application mode, 8 = bootloader
bool plotMode = false;
uint32_t seq = 0;

// ---------- helpers ----------
bool readRegs(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t n) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)addr, (int)n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

void i2cScan() {
  Serial.print("I2C devices: ");
  int found = 0;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      Serial.printf("0x%02X ", a);
      found++;
    }
  }
  if (!found) Serial.print("NONE");
  Serial.println("   (expect 0x34 PMU, 0x68 MPU6050, 0x55 MAX32664)");
}

bool mpuInit() {
  uint8_t who;
  if (!readRegs(0x68, 0x75, &who, 1)) return false;
  Serial.printf("MPU6050 WHO_AM_I = 0x%02X (0x68 typical, clones may differ)\n", who);
  Wire.beginTransmission(0x68);
  Wire.write(0x6B);            // PWR_MGMT_1: wake up
  Wire.write(0x00);
  return Wire.endTransmission() == 0;
}

bool mpuRead(float &ax, float &ay, float &az, float &gx, float &gy, float &gz, float &tc) {
  uint8_t b[14];
  if (!readRegs(0x68, 0x3B, b, 14)) return false;
  auto s16 = [&](int i) { return (int16_t)((b[i] << 8) | b[i + 1]); };
  ax = s16(0) / 16384.0f;  ay = s16(2) / 16384.0f;  az = s16(4) / 16384.0f;   // g
  tc = s16(6) / 340.0f + 36.53f;                                             // deg C
  gx = s16(8) / 131.0f;    gy = s16(10) / 131.0f;   gz = s16(12) / 131.0f;   // deg/s
  return true;
}

// Resets the MAX32664 into application mode and reads its device-mode byte.
int maxCheck() {
  pinMode(PIN_MAX_RST, OUTPUT);
  pinMode(PIN_MAX_MFIO, OUTPUT);
  digitalWrite(PIN_MAX_MFIO, HIGH);   // MFIO high at reset release = application mode
  digitalWrite(PIN_MAX_RST, LOW);
  delay(10);
  digitalWrite(PIN_MAX_RST, HIGH);
  delay(1000);
  pinMode(PIN_MAX_MFIO, INPUT_PULLUP);

  Wire.beginTransmission(0x55);
  Wire.write(0x02);                   // family: read device mode
  Wire.write(0x00);
  if (Wire.endTransmission() != 0) return -1;
  delay(5);
  if (Wire.requestFrom(0x55, 2) != 2) return -1;
  uint8_t status = Wire.read();
  uint8_t mode = Wire.read();
  return (status == 0x00) ? mode : -1;
}

bool sdInit() {
  pinMode(PIN_SD_CS, OUTPUT);
  digitalWrite(PIN_SD_CS, HIGH);      // drive CS high before anything else
  sdSPI.begin(PIN_SD_SCK, PIN_SD_MISO, PIN_SD_MOSI, PIN_SD_CS);
  if (!SD.begin(PIN_SD_CS, sdSPI, 4000000)) return false;

  File f = SD.open("/test.txt", FILE_WRITE);
  if (!f) return false;
  f.println("horse band sd test");
  f.close();
  f = SD.open("/test.txt", FILE_READ);
  if (!f) return false;
  String line = f.readStringUntil('\n');
  f.close();
  Serial.printf("SD card: %llu MB, read back: \"%s\"\n",
                SD.cardSize() / (1024ULL * 1024ULL), line.c_str());
  return line.startsWith("horse band");
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.println("\n=== Horse band bring-up ===");

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);

  // 1. PMU: radio rail on (ALDO2), GPS rail off (ALDO3). Never touch DC1 (it powers the ESP32).
  pmuOK = PMU.begin(Wire, AXP2101_SLAVE_ADDRESS, PIN_SDA, PIN_SCL);
  if (pmuOK) {
    PMU.disableTSPinMeasure();                      // no battery thermistor on a bare 18650
    PMU.setPowerChannelVoltage(XPOWERS_ALDO2, 3300);
    PMU.enablePowerOutput(XPOWERS_ALDO2);
    PMU.disablePowerOutput(XPOWERS_ALDO3);
    PMU.enableBattVoltageMeasure();
    Serial.println("PMU: OK (radio rail on, GPS rail off)");
  } else {
    Serial.println("PMU: FAIL (check I2C wiring on GPIO21/22)");
  }
  delay(100);

  // 2. I2C scan
  i2cScan();

  // 3. MPU6050
  mpuOK = mpuInit();
  Serial.println(mpuOK ? "MPU6050: OK" : "MPU6050: FAIL (no reply at 0x68)");

  // 4. MAX32664 alive check
  maxMode = maxCheck();
  if (maxMode == 0)      Serial.println("MAX32664: OK (application mode)");
  else if (maxMode == 8) Serial.println("MAX32664: in bootloader mode (replies, but not in app mode)");
  else                   Serial.println("MAX32664: no reply at 0x55 (check RST/MFIO/3V3, or skip: optional)");

  // 5. microSD
  sdOK = sdInit();
  Serial.println(sdOK ? "SD: OK" : "SD: FAIL (check wiring, 10k pull-ups, FAT32 card <=32 GB)");

  // 6. ECG pin setup
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_ECG, ADC_11db);
  pinMode(PIN_LO_P, INPUT);

  // 7. LoRa
  SPI.begin(5, 19, 27, 18);
  int st = radio.begin(LORA_FREQ, LORA_BW, LORA_SF, LORA_CR, LORA_SYNC, LORA_PWR, 8, 0);
  loraOK = (st == RADIOLIB_ERR_NONE);
  Serial.printf("LoRa SX1276: %s (code %d)\n", loraOK ? "OK" : "FAIL", st);

  Serial.println("--- running, one line per second. Send 'p' for ECG plotter mode ---");
}

void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'p') { plotMode = !plotMode; if (!plotMode) Serial.println("plotter mode off"); }
  }

  // --- ECG: 250 samples at 250 Hz (this also paces the loop to about 1 s) ---
  int ecgMin = 4095, ecgMax = 0, loHigh = 0;
  long sum = 0;
  uint32_t t0 = micros();
  for (int i = 0; i < 250; i++) {
    uint32_t target = t0 + (uint32_t)i * 4000;
    while ((int32_t)(micros() - target) < 0) {}
    int v = analogRead(PIN_ECG);
    if (v < ecgMin) ecgMin = v;
    if (v > ecgMax) ecgMax = v;
    sum += v;
    if (digitalRead(PIN_LO_P)) loHigh++;
    if (plotMode) Serial.println(v);
  }
  if (plotMode) return;
  int ecgMean = sum / 250;
  int ecgP2P = ecgMax - ecgMin;
  bool leadOff = loHigh > 125;

  // --- IMU ---
  float ax = 0, ay = 0, az = 0, gx = 0, gy = 0, gz = 0, tc = 0;
  bool imuRead = mpuOK && mpuRead(ax, ay, az, gx, gy, gz, tc);
  float aMag = sqrtf(ax * ax + ay * ay + az * az);

  // --- Battery ---
  int batmV = 0, batPct = -1;
  bool charging = false, batPresent = false;
  if (pmuOK) {
    batPresent = PMU.isBatteryConnect();
    batmV = PMU.getBattVoltage();
    batPct = PMU.getBatteryPercent();
    charging = PMU.isCharging();
  }

  // --- Report ---
  Serial.printf("#%lu ECG mean %d min %d max %d p2p %d | LO+ %s | ",
                (unsigned long)seq, ecgMean, ecgMin, ecgMax, ecgP2P, leadOff ? "OFF(leads off)" : "ok");
  if (imuRead) Serial.printf("IMU |a| %.2f g  gyro %.1f/%.1f/%.1f dps  %.1fC | ", aMag, gx, gy, gz, tc);
  else         Serial.print("IMU n/a | ");
  if (pmuOK)   Serial.printf("BAT %s %d mV %d%% %s\n",
                             batPresent ? "present" : "absent", batmV, batPct, charging ? "charging" : "");
  else         Serial.println("BAT n/a");

  // --- SD log ---
  if (sdOK) {
    File f = SD.open("/log.csv", FILE_APPEND);
    if (f) {
      if (f.size() == 0) f.println("ms,seq,ecg_min,ecg_max,ecg_p2p,lo_plus,accel_g,bat_mV");
      f.printf("%lu,%lu,%d,%d,%d,%d,%.3f,%d\n", millis(), (unsigned long)seq,
               ecgMin, ecgMax, ecgP2P, leadOff ? 1 : 0, aMag, batmV);
      f.close();
    } else {
      Serial.println("  SD: could not open /log.csv");
    }
  }

  // --- LoRa packet ---
  if (loraOK) {
    char pkt[64];
    snprintf(pkt, sizeof(pkt), "T,%lu,%d,%d,%d,%d", (unsigned long)seq, batmV, ecgP2P, leadOff ? 1 : 0, (int)(aMag * 1000));
    int st = radio.transmit(pkt);
    if (st != RADIOLIB_ERR_NONE) Serial.printf("  LoRa TX error %d\n", st);
  }
  seq++;
}
