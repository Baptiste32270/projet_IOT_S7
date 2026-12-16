#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <math.h>
#include "DFRobot_BloodOxygen_S.h"

// =====================================
// 1. CONFIGURATION DES BROCHES & BUS I2C
// =====================================
// Bus Wire (IO21/IO22) -> Esclave I2C pour l'ESP32 Diagnostic
#define I2C_SLAVE_ADDR 0x55

// Bus Wire1 (D3=IO26, D4=IO27) -> Maître I2C partagé (MAX30102 + Accéléromètre)
#define WIRE1_SDA      26
#define WIRE1_SCL      27
#define MAX30102_ADDR  0x57

// Adresses des accéléromètres I2C courants (détection automatique)
#define ADDR_ADXL345   0x53
#define ADDR_LIS3DHTR  0x19
#define ADDR_MMA7660   0x4C
#define ADDR_MPU6050   0x68

// Capteur EMG sur A2 (IO34)
const int EMG_PIN = 34;

DFRobot_BloodOxygen_S_I2C MAX30102(&Wire1, MAX30102_ADDR);
bool max30102Ready = false;
uint8_t accelAddr  = 0;

// =====================================
// 2. TABLE DES CODES ERREUR (DIAGNOSTIC)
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
// 4. GESTION DE L'ACCÉLÉROMÈTRE (PRISE EN MAIN)
// =====================================
float armAngleDeg    = 0.0; // Angle 3D de flexion du coude par rapport au repos (en degrés)
float lateralTiltDeg = 0.0; // Torsion / inclinaison latérale du poignet par rapport au repos
float gx0 = 0.0, gy0 = 0.0, gz0 = 1.0, gNorm0 = 1.0;
float rollOffset = 0.0;

bool checkI2CDevice(uint8_t addr) {
  Wire1.beginTransmission(addr);
  return (Wire1.endTransmission() == 0);
}

bool initAccelerometer() {
  if (checkI2CDevice(ADDR_ADXL345)) {
    Wire1.beginTransmission(ADDR_ADXL345);
    Wire1.write(0x2D); // Registre POWER_CTL
    Wire1.write(0x08); // Mode mesure
    Wire1.endTransmission();
    accelAddr = ADDR_ADXL345;
    return true;
  }
  if (checkI2CDevice(ADDR_LIS3DHTR)) {
    Wire1.beginTransmission(ADDR_LIS3DHTR);
    Wire1.write(0x20); // Registre CTRL_REG1
    Wire1.write(0x57); // 100 Hz, axes X/Y/Z activés
    Wire1.endTransmission();
    accelAddr = ADDR_LIS3DHTR;
    return true;
  }
  if (checkI2CDevice(ADDR_MMA7660)) {
    Wire1.beginTransmission(ADDR_MMA7660);
    Wire1.write(0x07); // Registre MODE
    Wire1.write(0x01); // Mode actif
    Wire1.endTransmission();
    accelAddr = ADDR_MMA7660;
    return true;
  }
  if (checkI2CDevice(ADDR_MPU6050)) {
    Wire1.beginTransmission(ADDR_MPU6050);
    Wire1.write(0x6B); // Registre PWR_MGMT_1
    Wire1.write(0x00); // Réveil du capteur
    Wire1.endTransmission();
    accelAddr = ADDR_MPU6050;
    return true;
  }
  accelAddr = 0;
  return false;
}

bool readRawAccel(int16_t &ax, int16_t &ay, int16_t &az) {
  if (accelAddr == 0) return false;

  if (accelAddr == ADDR_ADXL345) {
    Wire1.beginTransmission(ADDR_ADXL345);
    Wire1.write(0x32); // DATAX0
    if (Wire1.endTransmission(false) != 0) return false;
    if (Wire1.requestFrom((uint8_t)ADDR_ADXL345, (uint8_t)6) < 6) return false;
    ax = (int16_t)(Wire1.read() | (Wire1.read() << 8));
    ay = (int16_t)(Wire1.read() | (Wire1.read() << 8));
    az = (int16_t)(Wire1.read() | (Wire1.read() << 8));
    return true;
  }

  if (accelAddr == ADDR_LIS3DHTR) {
    Wire1.beginTransmission(ADDR_LIS3DHTR);
    Wire1.write(0x28 | 0x80); // OUT_X_L avec auto-incrément
    if (Wire1.endTransmission(false) != 0) return false;
    if (Wire1.requestFrom((uint8_t)ADDR_LIS3DHTR, (uint8_t)6) < 6) return false;
    ax = (int16_t)(Wire1.read() | (Wire1.read() << 8));
    ay = (int16_t)(Wire1.read() | (Wire1.read() << 8));
    az = (int16_t)(Wire1.read() | (Wire1.read() << 8));
    return true;
  }

  if (accelAddr == ADDR_MMA7660) {
    Wire1.beginTransmission(ADDR_MMA7660);
    Wire1.write(0x00); // XOUT
    if (Wire1.endTransmission(false) != 0) return false;
    if (Wire1.requestFrom((uint8_t)ADDR_MMA7660, (uint8_t)3) < 3) return false;
    uint8_t rx = Wire1.read() & 0x3F;
    uint8_t ry = Wire1.read() & 0x3F;
    uint8_t rz = Wire1.read() & 0x3F;
    ax = (rx & 0x20) ? (rx - 64) : rx;
    ay = (ry & 0x20) ? (ry - 64) : ry;
    az = (rz & 0x20) ? (rz - 64) : rz;
    return true;
  }

  if (accelAddr == ADDR_MPU6050) {
    Wire1.beginTransmission(ADDR_MPU6050);
    Wire1.write(0x3B); // ACCEL_XOUT_H
    if (Wire1.endTransmission(false) != 0) return false;
    if (Wire1.requestFrom((uint8_t)ADDR_MPU6050, (uint8_t)6) < 6) return false;
    ax = (int16_t)((Wire1.read() << 8) | Wire1.read());
    ay = (int16_t)((Wire1.read() << 8) | Wire1.read());
    az = (int16_t)((Wire1.read() << 8) | Wire1.read());
    return true;
  }

  return false;
}

bool updateArmPosition(bool resetZero = false) {
  int16_t ax = 0, ay = 0, az = 0;

  // Calibration de la position de repos (bras tendu avec capteur en main)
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
    gNorm0 = sqrt(gx0 * gx0 + gy0 * gy0 + gz0 * gz0);
    rollOffset = atan2(gx0, sqrt(gy0 * gy0 + gz0 * gz0)) * 180.0 / PI;
    armAngleDeg = 0.0;
    lateralTiltDeg = 0.0;
    return true;
  }

  if (!readRawAccel(ax, ay, az)) return false;

  float norm = sqrt((float)ax * ax + (float)ay * ay + (float)az * az);
  if (norm < 1.0 || gNorm0 < 1.0) return false;

  // Angle 3D absolu par rapport à la position de repos (insensible à l'orientation dans la main)
  float dot = (float)ax * gx0 + (float)ay * gy0 + (float)az * gz0;
  float cosTheta = constrain(dot / (norm * gNorm0), -1.0f, 1.0f);
  float currentAngle = acos(cosTheta) * 180.0 / PI;

  // Écart de torsion latérale du poignet par rapport au repos
  float currentRoll = atan2((float)ax, sqrt((float)ay * ay + (float)az * az)) * 180.0 / PI;
  float currentTwist = abs(currentRoll - rollOffset);

  // Lissage passe-bas
  armAngleDeg    = 0.80 * armAngleDeg + 0.20 * currentAngle;
  lateralTiltDeg = 0.80 * lateralTiltDeg + 0.20 * currentTwist;

  return true;
}

// =====================================
// 5. CONFIGURATION WIFI & MQTT
// =====================================
const char *ssid = "iot";
const char *password = "iotisis;";
const char *mqtt_server = "172.18.32.46";

WiFiClient espClient;
PubSubClient client(espClient);

// Timers non-bloquants
unsigned long lastSensorLoop    = 0;
unsigned long lastMqttRehabPub  = 0;
unsigned long lastMaxMsg        = 0;
unsigned long lastMqttReconnect = 0;

// =====================================
// CALLBACKS I2C SLAVE (DIAGNOSTIC)
// =====================================
void onReceive(int len) {
  Serial.print("Commande reçue du Master I2C : ");
  while (Wire.available()) {
    Serial.write(Wire.read());
  }
  Serial.println();
}

void onRequest() {
  Wire.write(errorCode);
  if (errorCode == ERR_NONE) {
    Serial.println("Statut transmis au Master I2C : OK (0)");
  } else {
    Serial.print("Code erreur transmis au Master I2C : ");
    Serial.println(errorCode);
  }
}

// =====================================
// CONNEXION WIFI & MQTT
// =====================================
void setup_wifi() {
  delay(10);
  Serial.print("Connexion au WiFi ");
  Serial.println(ssid);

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
    Serial.println("\nÉchec connexion WiFi");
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
  analogReadResolution(12); // Résolution 12 bits (0 à 4095) sur A2
  delay(500);

  // 1. Bus I2C Esclave (Diagnostic sur IO21/IO22)
  Wire.onReceive(onReceive);
  Wire.onRequest(onRequest);
  Wire.begin((uint8_t)I2C_SLAVE_ADDR);

  // 2. Bus I2C Maître partagé (MAX30102 + Accéléromètre sur D3/IO26 et D4/IO27)
  Wire1.begin(WIRE1_SDA, WIRE1_SCL);
  Wire1.setTimeOut(50);
  pinMode(WIRE1_SDA, INPUT_PULLUP);
  pinMode(WIRE1_SCL, INPUT_PULLUP);

  // Détection et initialisation de l'accéléromètre
  if (initAccelerometer()) {
    flagAccelDisconnected = false;
    updateArmPosition(true); // Définit la position initiale en main comme 0°
    Serial.printf("Accéléromètre détecté à l'adresse 0x%02X (0° calibré)\n", accelAddr);
  } else {
    flagAccelDisconnected = true;
    Serial.println("ALERTE : Accéléromètre non détecté sur Wire1 !");
  }

  // Initialisation de l'oxymètre MAX30102
  int sensorTries = 0;
  while (!MAX30102.begin() && sensorTries < 5) {
    delay(500);
    sensorTries++;
  }
  if (sensorTries < 5) {
    MAX30102.sensorStartCollect();
    max30102Ready = true;
    flagMaxDisconnected = false;
    Serial.println("MAX30102 initialisé");
  } else {
    max30102Ready = false;
    flagMaxDisconnected = true;
    Serial.println("ALERTE : MAX30102 non détecté !");
  }
  updateErrorCode();

  // 3. Calibration au repos du capteur EMG (principe Grove)
  Serial.println("Calibration EMG au repos (gardez le bras détendu)...");
  long sum = 0;
  for (int i = 0; i <= 10; i++) {
    for (int j = 0; j < 100; j++) {
      sum += getAnalogEMG(EMG_PIN);
      delay(1);
    }
    Serial.printf("Calibration EMG : %d\n", 10 - i);
  }
  static_analog_dta = sum / 1100;
  max_analog_dta = static_analog_dta + 150;
  min_analog_dta = (static_analog_dta > 150) ? (static_analog_dta - 150) : 0;
  Serial.printf("EMG calibré -> static_analog_dta = %d\n", static_analog_dta);

  // 4. WiFi & MQTT
  setup_wifi();
  client.setServer(mqtt_server, 1883);
}

// =====================================
// BOUCLE PRINCIPALE
// =====================================
void loop() {
  unsigned long now = millis();

  // Surveillance WiFi & MQTT
  if (WiFi.status() != WL_CONNECTED) {
    if (!flagWifiLost) {
      flagWifiLost = true;
      updateErrorCode();
    }
  } else if (flagWifiLost) {
    flagWifiLost = false;
    updateErrorCode();
  }

  if (!client.connected()) {
    if (now - lastMqttReconnect >= 5000) {
      lastMqttReconnect = now;
      reconnectMQTT();
    }
  } else {
    client.loop();
  }

  // Tâche 1 (toutes les 20 ms) : Acquisition EMG + Accéléromètre
  if (now - lastSensorLoop >= 20) {
    lastSensorLoop = now;

    // A. Calcul du niveau EMG (0 à 10 selon le code Grove)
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
    if (updateArmPosition(false)) {
      if (flagAccelDisconnected) {
        Serial.printf("Accéléromètre (0x%02X) reconnecté !\n", accelAddr);
      }
      flagAccelDisconnected = false;
    } else {
      if (!flagAccelDisconnected) {
        Serial.println("ALERTE : Accéléromètre déconnecté !");
      }
      flagAccelDisconnected = true;
      initAccelerometer(); // Tente une reconnexion automatique
    }
    updateErrorCode();

    // C. Envoi du double jeu de données vers Node-RED toutes les 200 ms
    if (now - lastMqttRehabPub >= 200) {
      lastMqttRehabPub = now;

      Serial.printf("REHAB -> Angle coude: %.1f° | Torsion poignet: %.1f° | EMG Niveau: %d/10 (Brut: %d)\n",
                    armAngleDeg, lateralTiltDeg, emgLevel, valEmg);

      if (client.connected()) {
        // Topics individuels
        client.publish("esp32/rehab/emg_level", String(emgLevel).c_str());
        client.publish("esp32/rehab/emg_raw", String(valEmg).c_str());
        client.publish("esp32/rehab/arm_angle", String(armAngleDeg, 1).c_str());
        client.publish("esp32/rehab/arm_tilt", String(lateralTiltDeg, 1).c_str());

        // Topic JSON synchronisé (position du bras + contraction musculaire)
        char jsonPayload[128];
        snprintf(jsonPayload, sizeof(jsonPayload),
                 "{\"angle\":%.1f,\"tilt\":%.1f,\"emg_level\":%d,\"emg_raw\":%d}",
                 armAngleDeg, lateralTiltDeg, emgLevel, valEmg);
        client.publish("esp32/rehab/dataset", jsonPayload);
      }
    }
  }

  // Tâche 2 (toutes les 4 s) : Détection et lecture directe de l'oxymètre MAX30102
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
}