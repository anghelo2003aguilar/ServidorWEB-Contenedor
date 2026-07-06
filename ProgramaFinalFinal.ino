/*
 * ============================================================
 *  MAX30102 + GPS NEO-7M + TTN + OLED — MKR WAN 1310
 * ============================================================
 */

#include <MKRWAN.h>
#include <Wire.h>
#include "MAX30105.h"
#include "heartRate.h"
#include "spo2_algorithm.h"
#include <TinyGPSPlus.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// ───────────────────────────────────────────────────────────
// OLED
// ───────────────────────────────────────────────────────────
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_ADDR 0x3C
#define OLED_RESET -1

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

// ───────────────────────────────────────────────────────────
// TTN CREDENTIALS
// ───────────────────────────────────────────────────────────
const char* TTN_JOIN_EUI = "A8610A35392E6F0F";
const char* TTN_DEV_EUI  = "A8610A35392E6F0F";
const char* TTN_APP_KEY  = "11158BF9A0CB9FEF757947E26A139C4A";

// ───────────────────────────────────────────────────────────
// CONFIG
// ───────────────────────────────────────────────────────────
#define LORA_BAND US915
#define SEND_INTERVAL 30000UL
#define FINGER_THRESHOLD 50000
#define RATE_SIZE 4
#define GPS_BAUD 9600

// ───────────────────────────────────────────────────────────
// OBJECTS
// ───────────────────────────────────────────────────────────
LoRaModem modem;
MAX30105 sensor;
TinyGPSPlus gps;

// ───────────────────────────────────────────────────────────
// BPM
// ───────────────────────────────────────────────────────────
byte rates[RATE_SIZE];
byte rateSpot = 0;
long lastBeat = 0;

float bpmInstant = 0;
int bpmAvg = 0;

bool fingerOn = false;

// ───────────────────────────────────────────────────────────
// SPO2
// ───────────────────────────────────────────────────────────
uint32_t irBuf[100];
uint32_t redBuf[100];

int32_t spo2Result = 0;
int8_t validSPO2 = 0;

int32_t hrFromAlgo = 0;
int8_t validHR = 0;

// ───────────────────────────────────────────────────────────
// CONTROL
// ───────────────────────────────────────────────────────────
unsigned long lastSendTime = 0;
unsigned long lastDisplayTime = 0;

bool loraOK = false;
bool lastSendOK = false;

int lastTTNError = 0;

// ===========================================================
// SETUP
// ===========================================================
void setup() {

  Serial.begin(115200);
  Serial1.begin(GPS_BAUD);

  delay(1000);

  setupOLED();

  showSplash();
  delay(3000);

  Serial.println("==================================");
  Serial.println(" MAX30102 + GPS + TTN + OLED");
  Serial.println("==================================");

  setupLoRa();
  setupMAX30102();

  showSystemReady();
  delay(2000);

  Serial.println("Sistema listo");
}

// ===========================================================
// LOOP
// ===========================================================
void loop() {

  if (!loraOK) {
    showTTNStatus("TTN DESCONECTADO", "Sistema detenido");
    Serial.println("[ERROR] Sin TTN - sistema detenido");
    delay(5000);
    return;
  }

  feedGPS();
  readHeartBeat();

  if (millis() - lastDisplayTime >= 1000) {
    lastDisplayTime = millis();
    showSensorScreen();
  }

  if (millis() - lastSendTime >= SEND_INTERVAL) {

    lastSendTime = millis();

    showTTNStatus("Midiendo SpO2", "Espere...");
    measureSpO2();

    showTTNStatus("Enviando datos", "Hacia TTN...");
    transmit();

    delay(1500);
  }
}

// ===========================================================
// OLED
// ===========================================================
void setupOLED() {

  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
    Serial.println("[OLED] Error al iniciar pantalla");
    while (true);
  }

  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.display();
}

void showSplash() {

  display.clearDisplay();

  display.setTextSize(2);
  display.setCursor(20, 12);
  display.println("TIC");

  display.setTextSize(1);
  display.setCursor(15, 38);
  display.println("Anghelo Aguilar");

  display.setCursor(18, 52);
  display.println("Sistema LoRaWAN");

  display.display();
}

void showTTNStatus(String line1, String line2) {

  display.clearDisplay();

  display.setTextSize(1);
  display.setCursor(0, 0);
  display.println("Conexion TTN");

  display.drawLine(0, 12, 127, 12, SSD1306_WHITE);

  display.setCursor(0, 24);
  display.println(line1);

  display.setCursor(0, 40);
  display.println(line2);

  display.display();
}

void showSystemReady() {

  display.clearDisplay();

  display.setTextSize(1);
  display.setCursor(0, 0);
  display.println("Sistema listo");

  display.drawLine(0, 12, 127, 12, SSD1306_WHITE);

  display.setCursor(0, 24);
  display.println("MAX30102: OK");

  display.setCursor(0, 36);
  display.println("GPS: Activo");

  display.setCursor(0, 48);
  display.println("TTN: Conectado");

  display.display();
}

void showSensorScreen() {

  uint8_t bpmFinal = (validHR && hrFromAlgo > 0)
    ? constrain(hrFromAlgo, 0, 255)
    : constrain(bpmAvg, 0, 255);

  uint8_t spo2Final = (validSPO2 && spo2Result > 0)
    ? constrain(spo2Result, 0, 100)
    : 0;

  display.clearDisplay();

  display.setTextSize(1);
  display.setCursor(0, 0);
  display.println("Signos Vitales");

  display.drawLine(0, 10, 127, 10, SSD1306_WHITE);

  display.setCursor(0, 15);
  display.print("BPM : ");
  if (fingerOn) display.println(bpmFinal);
  else display.println("Sin dedo");

  display.setCursor(0, 27);
  display.print("SpO2: ");
  if (spo2Final > 0) {
    display.print(spo2Final);
    display.println(" %");
  } else {
    display.println("--");
  }

  display.setCursor(0, 39);
  display.print("GPS : ");
  if (gps.location.isValid()) {
    display.println("OK");
  } else {
    display.println("Buscando");
  }

  display.setCursor(0, 51);
  display.print("TTN : ");
  if (lastSendOK) {
    display.println("Envio OK");
  } else {
    display.println("Pendiente");
  }

  display.display();
}

// ===========================================================
// MAX30102
// ===========================================================
void setupMAX30102() {

  Serial.print("[MAX30102] Iniciando... ");

  if (!sensor.begin(Wire, I2C_SPEED_FAST)) {
    Serial.println("ERROR");

    display.clearDisplay();
    display.setCursor(0, 20);
    display.println("ERROR MAX30102");
    display.display();

    while (true);
  }

  sensor.setup(60, 4, 2, 100, 411, 4096);
  sensor.setPulseAmplitudeRed(0x0A);
  sensor.setPulseAmplitudeGreen(0);

  Serial.println("OK");
}

// ===========================================================
// LORA
// ===========================================================
void setupLoRa() {

  showTTNStatus("Iniciando modem", "Espere...");

  Serial.print("[LoRa] Iniciando modem... ");

  if (!modem.begin(LORA_BAND)) {
    Serial.println("ERROR MODEM");

    showTTNStatus("ERROR MODEM", "Revise LoRa");

    while (true);
  }

  Serial.println("OK");

  while (!loraOK) {

    Serial.println("[LoRa] Intentando OTAA...");
    showTTNStatus("Intentando OTAA", "Conectando...");

    loraOK = modem.joinOTAA(
      TTN_JOIN_EUI,
      TTN_APP_KEY,
      TTN_DEV_EUI
    );

    if (!loraOK) {
      Serial.println("[LoRa] Fallo conexion. Reintentando en 10s...");
      showTTNStatus("Fallo conexion", "Reintento en 10s");
      delay(10000);
    }
  }

  Serial.println("[LoRa] CONECTADO A TTN");

  showTTNStatus("TTN conectado", "OTAA exitoso");
  delay(2000);

  modem.sendMask("ff000001f000ffff00020000");
  modem.setADR(true);
  modem.setPort(1);
}

// ===========================================================
// GPS
// ===========================================================
void feedGPS() {

  unsigned long t = millis();

  while (millis() - t < 10) {
    while (Serial1.available()) {
      gps.encode(Serial1.read());
    }
  }
}

// ===========================================================
// HEART RATE
// ===========================================================
void readHeartBeat() {

  long ir = sensor.getIR();
  fingerOn = (ir >= FINGER_THRESHOLD);

  if (!fingerOn) {
    bpmInstant = 0;
    bpmAvg = 0;
    return;
  }

  if (checkForBeat(ir)) {

    long delta = millis() - lastBeat;
    lastBeat = millis();

    bpmInstant = 60.0 / (delta / 1000.0);

    if (bpmInstant > 20 && bpmInstant < 220) {

      rates[rateSpot++] = (byte)bpmInstant;
      rateSpot %= RATE_SIZE;

      bpmAvg = 0;
      for (byte i = 0; i < RATE_SIZE; i++) bpmAvg += rates[i];
      bpmAvg /= RATE_SIZE;
    }
  }
}

// ===========================================================
// SPO2
// ===========================================================
void measureSpO2() {

  if (!fingerOn) {
    Serial.println("[SpO2] Sin dedo");
    return;
  }

  Serial.println("[SpO2] Midiendo...");

  for (byte i = 0; i < 100; i++) {
    while (!sensor.available()) sensor.check();
    redBuf[i] = sensor.getRed();
    irBuf[i] = sensor.getIR();
    sensor.nextSample();
  }

  maxim_heart_rate_and_oxygen_saturation(
    irBuf, 100, redBuf,
    &spo2Result, &validSPO2,
    &hrFromAlgo, &validHR
  );
}

// ===========================================================
// TRANSMIT
// ===========================================================
void transmit() {

  uint8_t bpmFinal = (validHR && hrFromAlgo > 0)
    ? constrain(hrFromAlgo, 0, 255)
    : constrain(bpmAvg, 0, 255);

  uint8_t spo2Final = (validSPO2 && spo2Result > 0)
    ? constrain(spo2Result, 0, 100)
    : 0;

  int16_t lat = 0;
  int16_t lon = 0;

  if (gps.location.isValid()) {
    lat = gps.location.lat() * 10000;
    lon = gps.location.lng() * 10000;
  }

  byte payload[6];

  payload[0] = bpmFinal;
  payload[1] = spo2Final;

  payload[2] = (lat >> 8) & 0xFF;
  payload[3] = lat & 0xFF;

  payload[4] = (lon >> 8) & 0xFF;
  payload[5] = lon & 0xFF;

  Serial.println("--------------------");
  Serial.println("ENVIANDO A TTN");
  Serial.println("--------------------");

  Serial.print("BPM : "); Serial.println(bpmFinal);
  Serial.print("SpO2: "); Serial.println(spo2Final);
  Serial.print("Lat : "); Serial.println(lat);
  Serial.print("Lon : "); Serial.println(lon);

  modem.beginPacket();
  modem.write(payload, sizeof(payload));

  int err = modem.endPacket(false);

  if (err > 0) {
    Serial.println("[TTN] Envio correcto");
    lastSendOK = true;
    lastTTNError = 0;

    showTTNStatus("Envio correcto", "Paquete enviado");
  } else {
    Serial.print("[TTN] Error: ");
    Serial.println(err);

    lastSendOK = false;
    lastTTNError = err;

    showTTNStatus("Error envio TTN", "Revise conexion");
  }

  Serial.println("--------------------");
}