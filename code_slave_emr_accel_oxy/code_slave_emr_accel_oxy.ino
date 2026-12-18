#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <math.h>
#include <string.h>
#include "DFRobot_BloodOxygen_S.h"

// =====================================
// 0. CONFIGURATION DU MODE TINYML
// =====================================
// 0 = Normal (capteurs + MQTT + MAX30102 + Diag I2C, sans IA)
// 1 = Collecte Data Forwarder (CSV pur 50 Hz : ax,ay,az,emg_raw)
// 2 = Inférence Edge Impulse temps réel + MQTT JSON + MAX30102 + Diag I2C
#define MODE_EDGE_IMPULSE 2

// Paramètres d'alarme TinyML (à adapter à tes vrais noms de classes Edge Impulse)
#define CRITICAL_CLASS_LABEL "mauvais_poignet"
#define ALARM_CONF_THRESHOLD 0.75f

#if MODE_EDGE_IMPULSE == 2
  // Remplace par le nom exact du fichier .h présent dans ta bibliothèque .zip Edge Impulse
  #include <Reeducation_EMG_inferencing.h>

  #if EI_CLASSIFIER_RAW_SAMPLES_PER_FRAME != 4
    #error "Le modèle Edge Impulse doit avoir exactement 4 axes : accX, accY, accZ, emg"
  #endif
#endif

// =====================================
// 1. CONFIGURATION DES BROCHES & BUS I2C
// =====================================
// Bus Wire (IO21/IO22) -> Esclave I2C pour l'ESP32 Master (Diagnostic)
#define I2C_SLAVE_ADDR 0x55

// Bus Wire1 (D3=IO26, D4=IO27) -> Maître I2C partagé (MAX30102 + Accéléromètre)
#define WIRE1_SDA      26
#define WIRE1_SCL      27
#define MAX30102_ADDR  0x57

// Adresses principales et secondaires des accéléromètres I2C courants
#define ADDR_ADXL345_A  0x53
#define ADDR_ADXL345_B  0x1D
#define ADDR_LIS3DH_A   0x19
#define ADDR_LIS3DH_B   0x18
#define ADDR_MMA7660    0x4C
#define ADDR_MPU6050_A  0x68
#define ADDR_MPU6050_B  0x69

// Capteur EMG sur A2 (IO34, ADC1 compatible WiFi)
const int EMG_PIN = 34;

// Cadence fixe de 50 Hz (20 000 µs) partagée entre la collecte et l'inférence
const unsigned long SAMPLE_INTERVAL_US = 20000UL;

enum AccelType {
  ACCEL_NONE = 0,
  ACCEL_ADXL345,
  ACCEL_LIS3DHTR,
  ACCEL_MMA7660,
  ACCEL_MPU6050
};

DFRobot_BloodOxygen_S_I2C MAX30102(&Wire1, MAX30102_ADDR);
bool max30102Ready  = false;
uint8_t accelAddr   = 0;
AccelType accelType = ACCEL_NONE;

// =====================================
// 2. TABLE DES CODES ERREUR (DIAGNOSTIC I2C)
// =====================================
#define ERR_NONE              0
#define ERR_WIFI_LOST         1
#define ERR_SENSOR_DISCONNECT 2
#define ERR_SENSOR_READ       3
#define ERR_TEMP_LIMIT        4
#define ERR_LOW_VOLTAGE       5
#define ERR_SERIAL_LOST       6
#define ERR_LOW_MEMORY        7
#define ERR_I2C               8
#define ERR_WATCHDOG          9
#define ERR_UNKNOWN           10

volatile uint8_t errorCode = ERR_NONE;

bool flagMaxDisconnected   = false;
bool flagAccelDisconnected = false;
bool flagWifiLost          = false;

void updateErrorCode() {
  if (flagMaxDisconnected || flagAccelDisconnected) {
    errorCode = ERR_SENSOR_DISCONNECT;
  } else if (flagWifiLost) {
    errorCode = ERR_WIFI_LOST;
  } else {
    errorCode = ERR_NONE;
  }
}

// =====================================
// 3. VARIABLES EMG (PRINCIPE GROVE)
// =====================================
int max_analog_dta    = 0;
int min_analog_dta    = 4095;
int static_analog_dta = 0;
int emgLevel          = 5; // Niveau lissé de 0 à 10

// Moyennage strictement identique en mode 1 (collecte) et mode 2 (inférence)
int getAnalogEMG(int pin) {
  long sum = 0;
  for (int i = 0; i < 32; i++) {
    sum += analogRead(pin);
  }
  int dta = sum >> 5;

  if (dta > max_analog_dta) max_analog_dta = dta;
  if (dta < min_analog_dta) min_analog_dta = dta;

  return dta;
}

// =====================================
// 4. ACCÉLÉROMÈTRE 3 AXES & DIAGNOSTIC I2C
// =====================================
int16_t lastAx = 0, lastAy = 0, lastAz = 0;
float armAngleDeg    = 0.0f;
float lateralTiltDeg = 0.0f;
float gx0 = 0.0f, gy0 = 0.0f, gz0 = 1.0f, gNorm0 = 1.0f;
float rollOffset = 0.0f;

bool checkI2CDevice(uint8_t addr) {
  Wire1.beginTransmission(addr);
  return (Wire1.endTransmission() == 0);
}

void scanWire1() {
  int found = 0;
  Serial.println("[Scan Wire1 D3=IO26/SDA, D4=IO27/SCL]");
  for (uint8_t addr = 1; addr < 127; addr++) {
    if (checkI2CDevice(addr)) {
      Serial.printf("  -> Périphérique détecté : 0x%02X\n", addr);
      found++;
    }
  }
  if (found == 0) {
    Serial.println("  -> Aucun périphérique I2C détecté (vérifie VCC/3V3, GND, SDA/SCL).");
  }
}

const char *accelTypeName() {
  switch (accelType) {
    case ACCEL_ADXL345:  return "ADXL345";
    case ACCEL_LIS3DHTR: return "LIS3DHTR";
    case ACCEL_MMA7660:  return "MMA7660";
    case ACCEL_MPU6050:  return "MPU6050";
    default:             return "AUCUN";
  }
}

bool initAccelerometer() {
  if (checkI2CDevice(ADDR_ADXL345_A) || checkI2CDevice(ADDR_ADXL345_B)) {
    accelAddr = checkI2CDevice(ADDR_ADXL345_A) ? ADDR_ADXL345_A : ADDR_ADXL345_B;
    Wire1.beginTransmission(accelAddr);
    Wire1.write(0x2D); // POWER_CTL
    Wire1.write(0x08); // Mode mesure
    Wire1.endTransmission();
    accelType = ACCEL_ADXL345;
    return true;
  }

  if (checkI2CDevice(ADDR_LIS3DH_A) || checkI2CDevice(ADDR_LIS3DH_B)) {
    accelAddr = checkI2CDevice(ADDR_LIS3DH_A) ? ADDR_LIS3DH_A : ADDR_LIS3DH_B;
    Wire1.beginTransmission(accelAddr);
    Wire1.write(0x20); // CTRL_REG1
    Wire1.write(0x57); // 100 Hz, axes X/Y/Z activés
    Wire1.endTransmission();
    accelType = ACCEL_LIS3DHTR;
    return true;
  }

  if (checkI2CDevice(ADDR_MMA7660)) {
    accelAddr = ADDR_MMA7660;
    Wire1.beginTransmission(accelAddr);
    Wire1.write(0x07); // MODE
    Wire1.write(0x01); // Mode actif
    Wire1.endTransmission();
    accelType = ACCEL_MMA7660;
    return true;
  }

  if (checkI2CDevice(ADDR_MPU6050_A) || checkI2CDevice(ADDR_MPU6050_B)) {
    accelAddr = checkI2CDevice(ADDR_MPU6050_A) ? ADDR_MPU6050_A : ADDR_MPU6050_B;
    Wire1.beginTransmission(accelAddr);
    Wire1.write(0x6B); // PWR_MGMT_1
    Wire1.write(0x00); // Réveil du capteur
    Wire1.endTransmission();
    accelType = ACCEL_MPU6050;
    return true;
  }

  accelAddr = 0;
  accelType = ACCEL_NONE;
  return false;
}

bool readRawAccel(int16_t &ax, int16_t &ay, int16_t &az) {
  if (accelType == ACCEL_NONE || accelAddr == 0) return false;

  if (accelType == ACCEL_ADXL345) {
    Wire1.beginTransmission(accelAddr);
    Wire1.write(0x32); // DATAX0
    if (Wire1.endTransmission(false) != 0) return false;
    if (Wire1.requestFrom((uint8_t)accelAddr, (uint8_t)6) < 6) return false;
    ax = (int16_t)(Wire1.read() | (Wire1.read() << 8));
    ay = (int16_t)(Wire1.read() | (Wire1.read() << 8));
    az = (int16_t)(Wire1.read() | (Wire1.read() << 8));
    return true;
  }

  if (accelType == ACCEL_LIS3DHTR) {
    Wire1.beginTransmission(accelAddr);
    Wire1.write(0x28 | 0x80); // OUT_X_L avec auto-incrément
    if (Wire1.endTransmission(false) != 0) return false;
    if (Wire1.requestFrom((uint8_t)accelAddr, (uint8_t)6) < 6) return false;
    ax = (int16_t)(Wire1.read() | (Wire1.read() << 8));
    ay = (int16_t)(Wire1.read() | (Wire1.read() << 8));
    az = (int16_t)(Wire1.read() | (Wire1.read() << 8));
    return true;
  }

  if (accelType == ACCEL_MMA7660) {
    Wire1.beginTransmission(accelAddr);
    Wire1.write(0x00); // XOUT
    if (Wire1.endTransmission(false) != 0) return false;
    if (Wire1.requestFrom((uint8_t)accelAddr, (uint8_t)3) < 3) return false;
    uint8_t rx = Wire1.read() & 0x3F;
    uint8_t ry = Wire1.read() & 0x3F;
    uint8_t rz = Wire1.read() & 0x3F;
    ax = (rx & 0x20) ? (rx - 64) : rx;
    ay = (ry & 0x20) ? (ry - 64) : ry;
    az = (rz & 0x20) ? (rz - 64) : rz;
    return true;
  }

  if (accelType == ACCEL_MPU6050) {
    Wire1.beginTransmission(accelAddr);
    Wire1.write(0x3B); // ACCEL_XOUT_H
    if (Wire1.endTransmission(false) != 0) return false;
    if (Wire1.requestFrom((uint8_t)accelAddr, (uint8_t)6) < 6) return false;
    ax = (int16_t)((Wire1.read() << 8) | Wire1.read());
    ay = (int16_t)((Wire1.read() << 8) | Wire1.read());
    az = (int16_t)((Wire1.read() << 8) | Wire1.read());
    return true;
  }

  return false;
}

bool updateArmPosition(bool resetZero = false) {
  int16_t ax = 0, ay = 0, az = 0;

  if (resetZero) {
    long sx = 0, sy = 0, sz = 0;
    int valid = 0;
    for (int i = 0; i < 20; i++) {
      if (readRawAccel(ax, ay, az)) {
        sx += ax;
        sy += ay;
        sz += az;
        valid++;
      }
      delay(10);
    }
    if (valid == 0) return false;

    gx0 = (float)sx / valid;
    gy0 = (float)sy / valid;
    gz0 = (float)sz / valid;
    gNorm0 = sqrtf(gx0 * gx0 + gy0 * gy0 + gz0 * gz0);
    rollOffset = atan2f(gx0, sqrtf(gy0 * gy0 + gz0 * gz0)) * 180.0f / PI;
    armAngleDeg = 0.0f;
    lateralTiltDeg = 0.0f;
    return true;
  }

  if (!readRawAccel(ax, ay, az)) return false;

  lastAx = ax;
  lastAy = ay;
  lastAz = az;

  float norm = sqrtf((float)ax * ax + (float)ay * ay + (float)az * az);
  if (norm < 1.0f || gNorm0 < 1.0f) return false;

  // Angle 3D absolu par rapport à la position de départ (insensible à la prise en main)
  float dot = (float)ax * gx0 + (float)ay * gy0 + (float)az * gz0;
  float cosTheta = constrain(dot / (norm * gNorm0), -1.0f, 1.0f);
  float currentAngle = acosf(cosTheta) * 180.0f / PI;

  // Torsion latérale du poignet par rapport au départ
  float currentRoll  = atan2f((float)ax, sqrtf((float)ay * ay + (float)az * az)) * 180.0f / PI;
  float currentTwist = fabsf(currentRoll - rollOffset);

  armAngleDeg    = 0.80f * armAngleDeg + 0.20f * currentAngle;
  lateralTiltDeg = 0.80f * lateralTiltDeg + 0.20f * currentTwist;

  return true;
}

// =====================================
// 5. INFÉRENCE EDGE IMPULSE TEMPS RÉEL
// =====================================
#if MODE_EDGE_IMPULSE == 2
float eiBuffer[EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE];
float eiSnapshot[EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE]; // Copie protégée pour le DSP
int eiSamplesCollected  = 0;
int eiSamplesSinceInfer = 0;
const int EI_INFER_EVERY_SAMPLES = 25; // Inférence toutes les 500 ms (25 x 20 ms)

const char *aiBestLabel = "initialisation";
float aiBestConf        = 0.0f;
int aiDspMs             = 0;
int aiClassMs           = 0;
int aiAnomalyMs         = 0;
int aiInferenceMs       = 0;
bool aiAlarmActive      = false;
char aiScoresJson[180]  = "{}";

bool pushAndClassifyEI(int16_t ax, int16_t ay, int16_t az, int emgRaw) {
  // Décalage du tampon glissant (ordre chronologique strict)
  memmove(eiBuffer,
          eiBuffer + EI_CLASSIFIER_RAW_SAMPLES_PER_FRAME,
          (EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE - EI_CLASSIFIER_RAW_SAMPLES_PER_FRAME) * sizeof(float));

  eiBuffer[EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE - 4] = (float)ax;
  eiBuffer[EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE - 3] = (float)ay;
  eiBuffer[EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE - 2] = (float)az;
  eiBuffer[EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE - 1] = (float)emgRaw;

  if (eiSamplesCollected < EI_CLASSIFIER_RAW_SAMPLE_COUNT) {
    eiSamplesCollected++;
    return false;
  }

  eiSamplesSinceInfer++;
  if (eiSamplesSinceInfer < EI_INFER_EVERY_SAMPLES) return false;
  eiSamplesSinceInfer = 0;

  memcpy(eiSnapshot, eiBuffer, sizeof(eiBuffer));

  signal_t signal;
  int err = numpy::signal_from_buffer(eiSnapshot, EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE, &signal);
  if (err != 0) {
    Serial.printf("[TinyML] Erreur préparation signal : %d\n", err);
    return false;
  }

  ei_impulse_result_t result = { 0 };
  EI_IMPULSE_ERROR res = run_classifier(&signal, &result, false);
  if (res != EI_IMPULSE_OK) {
    Serial.printf("[TinyML] Erreur run_classifier : %d\n", res);
    return false;
  }

  // Extraction du temps d'inférence réel (DSP + classification + anomalie éventuelle)
  aiDspMs       = result.timing.dsp;
  aiClassMs     = result.timing.classification;
  aiAnomalyMs   = result.timing.anomaly;
  aiInferenceMs = aiDspMs + aiClassMs + aiAnomalyMs;

  // Sélection de la classe majoritaire et construction sécurisée du JSON des probabilités
  size_t bestIx = 0;
  float bestVal = -1.0f;
  size_t pos = 0;
  bool jsonOk = true;

  int w = snprintf(aiScoresJson + pos, sizeof(aiScoresJson) - pos, "{");
  if (w < 0 || (size_t)w >= sizeof(aiScoresJson) - pos) jsonOk = false;
  else pos += (size_t)w;

  for (size_t ix = 0; ix < EI_CLASSIFIER_LABEL_COUNT; ix++) {
    float val = result.classification[ix].value;
    if (val > bestVal) {
      bestVal = val;
      bestIx  = ix;
    }
    if (jsonOk) {
      w = snprintf(aiScoresJson + pos, sizeof(aiScoresJson) - pos,
                   "%s\"%s\":%.2f",
                   (ix > 0) ? "," : "",
                   result.classification[ix].label,
                   val);
      if (w < 0 || (size_t)w >= sizeof(aiScoresJson) - pos) jsonOk = false;
      else pos += (size_t)w;
    }
  }

  if (jsonOk) {
    w = snprintf(aiScoresJson + pos, sizeof(aiScoresJson) - pos, "}");
    if (w < 0 || (size_t)w >= sizeof(aiScoresJson) - pos) jsonOk = false;
  }
  if (!jsonOk) {
    snprintf(aiScoresJson, sizeof(aiScoresJson), "{}");
  }

  aiBestLabel   = result.classification[bestIx].label;
  aiBestConf    = bestVal;
  aiAlarmActive = (strcmp(aiBestLabel, CRITICAL_CLASS_LABEL) == 0) &&
                  (aiBestConf >= ALARM_CONF_THRESHOLD);

  // Sortie série exigée par la grille (classe, confiance, temps d'inférence en ms)
  Serial.printf("[TinyML] Classe: %s | Confiance: %.1f%% | Inference: %d ms (DSP: %d ms, Classif: %d ms) | Alarme: %s | RAM libre: %lu o\n",
                aiBestLabel,
                aiBestConf * 100.0f,
                aiInferenceMs,
                aiDspMs,
                aiClassMs,
                aiAlarmActive ? "OUI" : "NON",
                (unsigned long)ESP.getFreeHeap());

  return true;
}
#endif

// =====================================
// 6. CONFIGURATION WIFI & MQTT
// =====================================
const char *ssid        = "iot";
const char *password    = "iotisis;";
const char *mqtt_server = "172.18.32.46";

WiFiClient espClient;
PubSubClient client(espClient);

unsigned long lastSensorLoopUs  = 0;
unsigned long lastMqttRehabPub  = 0;
unsigned long lastMaxMsg        = 0;
unsigned long lastMqttReconnect = 0;

// =====================================
// CALLBACKS I2C SLAVE (DIAGNOSTIC 0x55)
// =====================================
void onReceive(int len) {
  while (Wire.available()) {
    char c = Wire.read();
#if MODE_EDGE_IMPULSE != 1
    Serial.write(c);
#else
    (void)c;
#endif
  }
}

// Callback d'interruption : pas de Serial.print ici pour éviter les blocages I2C
void onRequest() {
  Wire.write(errorCode);
}

// =====================================
// CONNEXION WIFI & MQTT
// =====================================
void setup_wifi() {
  delay(10);
  Serial.printf("Connexion au WiFi %s", ssid);

  WiFi.begin(ssid, password);
  int attempts = 0;
  while (WiFi.status() != WL_CONNECTED && attempts < 20) {
    delay(500);
    Serial.print(".");
    attempts++;
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("\nWiFi connecté - IP : ");
    Serial.println(WiFi.localIP());
    flagWifiLost = false;
  } else {
    Serial.println("\nÉchec connexion WiFi (mode hors-ligne temporaire)");
    flagWifiLost = true;
  }
  updateErrorCode();
}

void reconnectMQTT() {
  if (WiFi.status() != WL_CONNECTED) {
    flagWifiLost = true;
    updateErrorCode();
    WiFi.reconnect();
    return;
  }

  flagWifiLost = false;
  updateErrorCode();

  if (client.connect("ESP32Client_Slave_Rehab")) {
    Serial.println("MQTT connecté au broker");
  }
}

// =====================================
// INITIALISATION
// =====================================
void setup() {
  Serial.begin(115200);
  analogReadResolution(12); // 0 à 4095 sur A2 (IO34)
  delay(1000);              // Laisse le port USB série se stabiliser après ouverture

  // Bus I2C Maître partagé (MAX30102 + Accéléromètre sur D3/IO26 et D4/IO27)
  Wire1.begin(WIRE1_SDA, WIRE1_SCL);
  Wire1.setTimeOut(50);
  Wire1.begin(WIRE1_SDA, WIRE1_SCL, 100000);
  Wire1.setTimeOut(50);

#if MODE_EDGE_IMPULSE == 1
  // Mode collecte : tant que l'accéléromètre est absent, affiche un diagnostic clair.
  // Dès qu'il est détecté, plus aucun texte parasite n'est envoyé : CSV pur à 50 Hz.
  while (!initAccelerometer()) {
    Serial.println("ERREUR : Accéléromètre introuvable sur Wire1 (D3=IO26/SDA, D4=IO27/SCL).");
    scanWire1();
    delay(1500);
  }
  lastSensorLoopUs = micros();
  return;
#else
  Serial.println("===================================================");
  Serial.printf("Démarrage ESP32 Slave | Mode Edge Impulse : %d\n", MODE_EDGE_IMPULSE);
  Serial.printf("RAM libre au démarrage : %lu octets (min: %lu)\n",
                (unsigned long)ESP.getFreeHeap(),
                (unsigned long)ESP.getMinFreeHeap());
#if MODE_EDGE_IMPULSE == 2
  Serial.printf("Modèle EI : %d échantillons @ %.1f Hz | %d classes | Seuil alarme '%s' >= %.0f%%\n",
                EI_CLASSIFIER_RAW_SAMPLE_COUNT,
                (double)EI_CLASSIFIER_FREQUENCY,
                EI_CLASSIFIER_LABEL_COUNT,
                CRITICAL_CLASS_LABEL,
                ALARM_CONF_THRESHOLD * 100.0f);
#endif
  Serial.println("===================================================");

  // 1. Bus I2C Esclave (Diagnostic sur IO21/IO22)
  Wire.onReceive(onReceive);
  Wire.onRequest(onRequest);
  Wire.begin((uint8_t)I2C_SLAVE_ADDR);

  // 2. Détection et calibration 0° de l'accéléromètre
  if (initAccelerometer()) {
    flagAccelDisconnected = false;
    updateArmPosition(true);
    Serial.printf("Accéléromètre %s détecté à 0x%02X (0° calibré)\n", accelTypeName(), accelAddr);
  } else {
    flagAccelDisconnected = true;
    Serial.println("ALERTE : Accéléromètre non détecté sur Wire1 !");
    scanWire1();
  }

  // 3. Initialisation de l'oxymètre MAX30102
  int sensorTries = 0;
  while (!MAX30102.begin() && sensorTries < 5) {
    delay(500);
    sensorTries++;
  }
  if (sensorTries < 5) {
    MAX30102.sensorStartCollect();
    max30102Ready = true;
    flagMaxDisconnected = false;
    Serial.println("MAX30102 initialisé (0x57)");
  } else {
    max30102Ready = false;
    flagMaxDisconnected = true;
    Serial.println("ALERTE : MAX30102 non détecté !");
  }
  updateErrorCode();

  // 4. Calibration au repos du capteur EMG (principe Grove)
  Serial.println("Calibration EMG au repos (garde le bras détendu)...");
  long sum = 0;
  for (int i = 0; i <= 10; i++) {
    for (int j = 0; j < 100; j++) {
      sum += getAnalogEMG(EMG_PIN);
      delay(1);
    }
    Serial.printf("  Calibration EMG : %d\n", 10 - i);
  }
  static_analog_dta = sum / 1100;
  max_analog_dta = static_analog_dta + 150;
  min_analog_dta = (static_analog_dta > 150) ? (static_analog_dta - 150) : 0;
  Serial.printf("EMG calibré -> static_analog_dta = %d\n", static_analog_dta);

  // 5. WiFi & MQTT (buffer augmenté à 512 octets pour ne pas couper les trames JSON)
  setup_wifi();
  client.setServer(mqtt_server, 1883);
  client.setBufferSize(512);

  lastSensorLoopUs = micros();
#endif
}

// =====================================
// BOUCLE PRINCIPALE
// =====================================
void loop() {
  unsigned long nowUs = micros();

#if MODE_EDGE_IMPULSE == 1
  // Flux strict 50 Hz vers edge-impulse-data-forwarder (accX, accY, accZ, emg)
  if (nowUs - lastSensorLoopUs >= SAMPLE_INTERVAL_US) {
    lastSensorLoopUs += SAMPLE_INTERVAL_US;
    if (nowUs - lastSensorLoopUs >= SAMPLE_INTERVAL_US) lastSensorLoopUs = nowUs;

    int16_t ax = 0, ay = 0, az = 0;
    if (readRawAccel(ax, ay, az)) {
      int emgRaw = getAnalogEMG(EMG_PIN);
      Serial.printf("%d,%d,%d,%d\n", ax, ay, az, emgRaw);
    } else {
      initAccelerometer();
    }
  }
  return;
#else
  unsigned long now = millis();

  // Surveillance continue WiFi & MQTT
  if (WiFi.status() != WL_CONNECTED) {
    if (!flagWifiLost) {
      flagWifiLost = true;
      updateErrorCode();
      Serial.println("ALERTE : Connexion WiFi perdue !");
    }
  } else if (flagWifiLost) {
    flagWifiLost = false;
    updateErrorCode();
    Serial.println("WiFi rétabli !");
  }

  if (!client.connected()) {
    if (now - lastMqttReconnect >= 5000) {
      lastMqttReconnect = now;
      reconnectMQTT();
    }
  } else {
    client.loop();
  }

  // Tâche 1 (50 Hz exacts) : Acquisition EMG + Accéléromètre (+ Inférence TinyML)
  if (nowUs - lastSensorLoopUs >= SAMPLE_INTERVAL_US) {
    lastSensorLoopUs += SAMPLE_INTERVAL_US;
    if (nowUs - lastSensorLoopUs >= SAMPLE_INTERVAL_US) lastSensorLoopUs = nowUs;

    // A. Calcul du niveau EMG (0 à 10)
    int valEmg = getAnalogEMG(EMG_PIN);
    int targetLevel = 5;
    if (valEmg > static_analog_dta && max_analog_dta > static_analog_dta) {
      targetLevel = 5 + map(valEmg, static_analog_dta, max_analog_dta, 0, 5);
    } else if (static_analog_dta > min_analog_dta) {
      targetLevel = 5 - map(valEmg, min_analog_dta, static_analog_dta, 0, 5);
    }
    targetLevel = constrain(targetLevel, 0, 10);

    if (targetLevel > emgLevel) emgLevel++;
    else if (targetLevel < emgLevel) emgLevel--;

    // B. Lecture de la position du bras (Accéléromètre)
    bool accelOk = updateArmPosition(false);
    if (accelOk) {
      if (flagAccelDisconnected) {
        Serial.printf("Accéléromètre %s (0x%02X) reconnecté !\n", accelTypeName(), accelAddr);
      }
      flagAccelDisconnected = false;
    } else {
      if (!flagAccelDisconnected) {
        Serial.println("ALERTE : Accéléromètre déconnecté !");
      }
      flagAccelDisconnected = true;
      initAccelerometer();
    }
    updateErrorCode();

#if MODE_EDGE_IMPULSE == 2
    // C. Fenêtre glissante 2 s + inférence toutes les 500 ms
    if (accelOk) {
      bool newInference = pushAndClassifyEI(lastAx, lastAy, lastAz, valEmg);

      // Publication MQTT dédiée à chaque nouvelle inférence (évite les doublons d'historique Node-RED)
      if (newInference && client.connected()) {
        client.publish("esp32/rehab/ai_label", aiBestLabel);
        client.publish("esp32/rehab/ai_confidence", String(aiBestConf, 2).c_str());
        client.publish("esp32/rehab/ai_inference_ms", String(aiInferenceMs).c_str());

        char tinymlPayload[360];
        snprintf(tinymlPayload, sizeof(tinymlPayload),
                 "{\"label\":\"%s\",\"conf\":%.2f,\"inference_ms\":%d,\"dsp_ms\":%d,\"class_ms\":%d,\"alarm\":%s,\"free_heap\":%lu,\"scores\":%s}",
                 aiBestLabel,
                 aiBestConf,
                 aiInferenceMs,
                 aiDspMs,
                 aiClassMs,
                 aiAlarmActive ? "true" : "false",
                 (unsigned long)ESP.getFreeHeap(),
                 aiScoresJson);
        client.publish("esp32/rehab/tinyml", tinymlPayload);
      }
    }
#endif

    // D. Envoi du double jeu de données biomécanique toutes les 250 ms
    if (now - lastMqttRehabPub >= 250) {
      lastMqttRehabPub = now;

#if MODE_EDGE_IMPULSE != 2
      Serial.printf("REHAB -> Angle: %.1f° | Torsion: %.1f° | EMG: %d/10 (Brut: %d)\n",
                    armAngleDeg, lateralTiltDeg, emgLevel, valEmg);
#endif

      if (client.connected()) {
        client.publish("esp32/rehab/emg_level", String(emgLevel).c_str());
        client.publish("esp32/rehab/emg_raw", String(valEmg).c_str());
        client.publish("esp32/rehab/arm_angle", String(armAngleDeg, 1).c_str());
        client.publish("esp32/rehab/arm_tilt", String(lateralTiltDeg, 1).c_str());

#if MODE_EDGE_IMPULSE == 2
        char jsonPayload[220];
        snprintf(jsonPayload, sizeof(jsonPayload),
                 "{\"angle\":%.1f,\"tilt\":%.1f,\"emg_level\":%d,\"emg_raw\":%d,\"ai_label\":\"%s\",\"ai_conf\":%.2f,\"inference_ms\":%d,\"alarm\":%s}",
                 armAngleDeg,
                 lateralTiltDeg,
                 emgLevel,
                 valEmg,
                 aiBestLabel,
                 aiBestConf,
                 aiInferenceMs,
                 aiAlarmActive ? "true" : "false");
#else
        char jsonPayload[128];
        snprintf(jsonPayload, sizeof(jsonPayload),
                 "{\"angle\":%.1f,\"tilt\":%.1f,\"emg_level\":%d,\"emg_raw\":%d}",
                 armAngleDeg, lateralTiltDeg, emgLevel, valEmg);
#endif
        client.publish("esp32/rehab/dataset", jsonPayload);
      }
    }
  }

  // Tâche 2 (toutes les 4 s) : Détection et lecture directe MAX30102
  if (now - lastMaxMsg >= 4000) {
    lastMaxMsg = now;

    if (!checkI2CDevice(MAX30102_ADDR)) {
      if (max30102Ready || !flagMaxDisconnected) {
        Serial.println("ALERTE : Oxymètre MAX30102 déconnecté !");
      }
      max30102Ready = false;
      flagMaxDisconnected = true;
    } else {
      if (!max30102Ready) {
        if (MAX30102.begin()) {
          MAX30102.sensorStartCollect();
          max30102Ready = true;
          Serial.println("Oxymètre MAX30102 reconnecté !");
        }
      }

      if (max30102Ready) {
        flagMaxDisconnected = false;

        MAX30102.getHeartbeatSPO2();
        int spo2 = MAX30102._sHeartbeatSPO2.SPO2;
        int heartbeat = MAX30102._sHeartbeatSPO2.Heartbeat;
        float boardTemp = MAX30102.getTemperature_C();

        Serial.printf("MAX30102 -> SPO2: %d %% | BPM: %d | Temp carte: %.1f °C\n",
                      spo2, heartbeat, boardTemp);

        if (client.connected()) {
          if (spo2 > 0 && heartbeat > 0) {
            client.publish("esp32/MAX30102/spo2", String(spo2).c_str());
            client.publish("esp32/MAX30102/heartbeat", String(heartbeat).c_str());
          }
          client.publish("esp32/MAX30102/temperature", String(boardTemp).c_str());
        }
      }
    }
    updateErrorCode();
  }
#endif
}