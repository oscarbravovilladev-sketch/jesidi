/*
 * lab_9.ino — MR60BHA2 Meditative Mind Instrument
 *
 * Kit:      Seeed MR60BHA2 60GHz mmWave (XIAO ESP32C6)
 * Sensores: Respiracion + ritmo cardiaco (radar) + BH1750 (luz)
 * Salida:   MQTT JSON + LED sincronizado con respiracion
 *
 * Librerias:
 *   - Seeed mmWave:     github.com/Love4yzp/Seeed-mmWave-library
 *   - hp_BH1750
 *   - Adafruit NeoPixel
 *   - WiFiManager (tzapu)
 *   - PubSubClient
 */

#include <Arduino.h>
#include <HardwareSerial.h>
#include <WiFi.h>
#include <WiFiManager.h>
#include <PubSubClient.h>
#include <Adafruit_NeoPixel.h>
#include <hp_BH1750.h>
#include <Wire.h>
#include "Seeed_Arduino_mmWave.h"

// --- mmWave MR60BHA2 (UART0 conectado al sensor en el kit) ---
HardwareSerial mmWaveSerial(0);
SEEED_MR60BHA2 mmWave;

// --- BH1750 luz ambiente (I2C) ---
hp_BH1750 lightMeter;

// --- WS2812 (1 pixel en D1 del kit) ---
#define LED_PIN    D1
#define LED_COUNT  1
Adafruit_NeoPixel pixel(LED_COUNT, LED_PIN, NEO_GRB + NEO_KHZ800);

// --- MQTT ---
WiFiClient espClient;
PubSubClient mqtt(espClient);
const char* miID = "JESIDI-MEDMIND-60GHZ";
const char* mqtt_server = "broker.hivemq.com";

// --- Estado sensores ---
float heartRate = 0, breathRate = 0;
float sensorDist = 0;
float totalPhase = 0, breathPhase = 0, heartPhase = 0;
float lux = 0;
bool humanPresent = false;

// --- Timers ---
unsigned long lastPublish = 0;
unsigned long lastReconnect = 0;
unsigned long lastLuxRead = 0;
const long PUBLISH_INTERVAL = 1000; // ms entre publishes MQTT
const long LUX_INTERVAL = 500;    // ms entre lecturas de luz

// --- MQTT buffer ---
char mqttBuf[256];

// ==================== MQTT ====================

bool mqttReconnect() {
  if (mqtt.connect(miID)) {
    Serial.println("MQTT: OK");
    return true;
  }
  Serial.printf("MQTT fail rc=%d\n", mqtt.state());
  return false;
}

// ==================== LED respiracion meditativa ====================

void ledBreathing() {
  if (!humanPresent || breathRate < 1) {
    pixel.setPixelColor(0, pixel.Color(5, 2, 8)); // violeta tenue = standby
    pixel.show();
    return;
  }

  // Onda sinusoidal sincronizada con la respiracion detectada
  unsigned long breathPeriodMs = (unsigned long)(60000.0 / breathRate);
  if (breathPeriodMs < 1000) breathPeriodMs = 1000;
  float phase = (millis() % breathPeriodMs) / (float)breathPeriodMs;
  float wave = (sin(phase * 2.0 * PI - PI / 2.0) + 1.0) / 2.0; // 0..1

  // Color segun heart rate: relajado=indigo, normal=turquesa, elevado=ambar
  uint8_t r, g, b;
  if (heartRate < 65) {
    r = 0;
    g = (uint8_t)(wave * 60);
    b = (uint8_t)(wave * 180);
  } else if (heartRate < 80) {
    r = (uint8_t)(wave * 20);
    g = (uint8_t)(wave * 180);
    b = (uint8_t)(wave * 80);
  } else {
    r = (uint8_t)(wave * 180);
    g = (uint8_t)(wave * 60);
    b = (uint8_t)(wave * 10);
  }

  // Atenuar segun luz ambiente (cuarto oscuro meditacion = LED suave)
  float luxScale = constrain(1.0 - (lux / 500.0), 0.15, 1.0);
  r = (uint8_t)(r * luxScale);
  g = (uint8_t)(g * luxScale);
  b = (uint8_t)(b * luxScale);

  pixel.setPixelColor(0, pixel.Color(r, g, b));
  pixel.show();
}

// ==================== BH1750 ====================

void updateLux() {
  unsigned long now = millis();
  if (now - lastLuxRead < LUX_INTERVAL) return;
  lastLuxRead = now;
  if (lightMeter.hasValue()) {
    lux = lightMeter.getLux();
    lightMeter.start();
  }
}

// ==================== SETUP ====================

void setup() {
  Serial.begin(115200);
  delay(300);

  // LED init
  pixel.begin();
  pixel.setBrightness(30);
  pixel.setPixelColor(0, pixel.Color(255, 0, 0)); // rojo = iniciando
  pixel.show();

  // mmWave sensor (UART0 pre-conectado en el kit)
  mmWave.begin(&mmWaveSerial);
  Serial.println("mmWave MR60BHA2: OK");

  // BH1750 luz (I2C default del kit)
  Wire.begin();
  if (lightMeter.begin(BH1750_TO_GROUND)) {
    lightMeter.start();
    Serial.println("BH1750: OK");
  } else {
    Serial.println("BH1750: FAIL - continuando sin luz");
  }

  // WiFi con portal cautivo
  pixel.setPixelColor(0, pixel.Color(255, 100, 0)); // naranja = WiFi
  pixel.show();
  WiFiManager wm;
  wm.setConfigPortalTimeout(30);
  if (!wm.autoConnect("JESIDI-MEDMIND")) {
    Serial.println("WiFi fail, reiniciando...");
    pixel.setPixelColor(0, pixel.Color(255, 0, 0));
    pixel.show();
    delay(3000);
    ESP.restart();
  }
  Serial.printf("WiFi OK — IP: %s\n", WiFi.localIP().toString().c_str());

  // MQTT
  mqtt.setServer(mqtt_server, 1883);
  mqtt.setBufferSize(512);

  pixel.setPixelColor(0, pixel.Color(0, 255, 100)); // verde = listo
  pixel.show();
  delay(500);
  Serial.println("=== MEDITATIVE MIND INSTRUMENT ===");
}

// ==================== LOOP ====================

void loop() {
  // MQTT reconnect no bloqueante
  if (!mqtt.connected()) {
    unsigned long now = millis();
    if (now - lastReconnect > 5000) {
      lastReconnect = now;
      if (mqttReconnect()) lastReconnect = 0;
    }
  } else {
    mqtt.loop();
  }

  // Leer luz ambiente
  updateLux();

  // Leer mmWave (respiracion, cardiaco, distancia, fases)
  if (mmWave.update(100)) {
    float br, hr, dist, tp, bp, hp;

    if (mmWave.getBreathRate(br))  breathRate = br;
    if (mmWave.getHeartRate(hr))   heartRate = hr;
    if (mmWave.getDistance(dist)) {
      sensorDist = dist;
      humanPresent = (dist > 0 && dist < 150);
    }
    if (mmWave.getHeartBreathPhases(tp, bp, hp)) {
      totalPhase = tp;
      breathPhase = bp;
      heartPhase = hp;
    }
  }

  // LED meditativo (respira con el usuario)
  ledBreathing();

  // Publicar MQTT
  unsigned long now = millis();
  if (now - lastPublish >= PUBLISH_INTERVAL && mqtt.connected()) {
    lastPublish = now;

    // JSON con biometricos + fases + luz
    // hr=heart rate, br=breath rate, dist=distancia cm
    // bp/hp/tp=fases en tiempo real (modulacion FM en el navegador)
    // lux=luz ambiente, human=presencia
    snprintf(mqttBuf, sizeof(mqttBuf),
      "{\"hr\":%.1f,\"br\":%.1f,\"dist\":%.1f,\"lux\":%.0f,"
      "\"human\":%d,\"bp\":%.2f,\"hp\":%.2f,\"tp\":%.2f}",
      heartRate, breathRate, sensorDist, lux,
      humanPresent ? 1 : 0, breathPhase, heartPhase, totalPhase);

    mqtt.publish(miID, mqttBuf);
    Serial.println(mqttBuf);
  }
}
