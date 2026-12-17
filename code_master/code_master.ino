#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <PubSubClient.h>

// =====================================
// 1. BROCHES & CONFIGURATION MATÉRIELLE
// =====================================
#define I2C_DEV_ADDR 0x55

// LEDs déportées hors IO1/IO3 pour ne pas interférer avec le Moniteur série
const int LED_VERTE_PIN = 4;   // DO (IO4)  - Mouvement valide
const int LED_ROUGE_PIN = 16;  // DI (IO16) - Mouvement incorrect / Alarme
const int BTN_TEST_PIN  = 13;  // D7 (IO13) - Bouton alarme (ou test 2 LEDs)
const int BTN_START_PIN = 5;   // D8 (IO5)  - Bascule Début / Fin de séance

// 1 = maintien D7 déclenche l'alarme (LED rouge clignotante + MQTT)
// 0 = maintien D7 allume les 2 LEDs fixes (test matériel)
#define D7_MODE_ALARME_ROUGE 1

// =====================================
// 2. CONFIGURATION WIFI & MQTT
// =====================================
const char *ssid        = "iot";
const char *password    = "iotisis;";
const char *mqtt_server = "172.18.32.46";

const char *TOPIC_LED_CMD     = "esp32/rehab/led";     // Node-RED -> Master ("BON", "MAUVAIS", "ALARME", "OFF")
const char *TOPIC_SESSION_PUB = "esp32/rehab/session"; // Master -> Node-RED ("ON" / "OFF")
const char *TOPIC_ALARM_PUB   = "esp32/rehab/alarm";   // Master -> Node-RED (JSON bouton D7)
const char *TOPIC_DIAG_PUB    = "esp32/diag/status";   // Master -> Node-RED (JSON diagnostic I2C)

WiFiClient espClient;
PubSubClient client(espClient);

// =====================================
// 3. TABLE DES CODES ERREUR (IDENTIQUE AU SLAVE)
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

int16_t lastErrorCode = -1; // -1 = inconnu, -2 = perte de réponse I2C
unsigned long lastPollTime = 0;
const unsigned long POLL_INTERVAL = 2000;

// =====================================
// 4. VARIABLES D'ÉTAT (UI & RÉSEAU)
// =====================================
bool sessionActive = false;
int ledOrderFromNodeRed = 0; // 0 = éteint, 1 = vert, 2 = rouge fixe, 3 = rouge clignotant (alarme)

// Anti-rebond D8 (Début / Fin de séance)
int lastStartBtnState = HIGH;
int stableStartBtnState = HIGH;
unsigned long lastStartDebounce = 0;

// Anti-rebond D7 (Alarme / Test LEDs)
int lastTestBtnState = HIGH;
int stableTestBtnState = HIGH;
unsigned long lastTestDebounce = 0;

const unsigned long DEBOUNCE_DELAY = 50;

// Clignotement de la LED d'alarme
unsigned long lastBlinkTime = 0;
bool blinkState = true;
const unsigned long BLINK_INTERVAL_MS = 250;

// Reconnexions non bloquantes
unsigned long lastWifiReconnect = 0;
unsigned long lastMqttReconnect = 0;

// =====================================
// CORRESPONDANCE CODE / DIAGNOSTIC
// =====================================
const char* getSeverityLabel(uint8_t code) {
  switch (code) {
    case ERR_NONE:
      return "OK";
    case ERR_TEMP_LIMIT:
    case ERR_LOW_VOLTAGE:
    case ERR_LOW_MEMORY:
      return "ALERTE";
    default:
      return "CRITIQUE";
  }
}

const char* getErrorMessage(uint8_t code) {
  switch (code) {
    case ERR_NONE:
      return "Fonctionnement nominal : acquisition capteur en cours";
    case ERR_WIFI_LOST:
      return "Impossible de se connecter au Wifi";
    case ERR_SENSOR_DISCONNECT:
      return "Probleme liaison capteur (capteur deconnecte)";
    case ERR_SENSOR_READ:
      return "Probleme liaison capteur (erreur de lecture)";
    case ERR_TEMP_LIMIT:
      return "Alerte thermique : temperature hors limites";
    case ERR_LOW_VOLTAGE:
      return "Defaut alimentation : tension insuffisante";
    case ERR_SERIAL_LOST:
      return "Defaut communication : perte liaison serie";
    case ERR_LOW_MEMORY:
      return "Alerte systeme : memoire insuffisante";
    case ERR_I2C:
      return "Defaut bus interne : erreur communication I2C";
    case ERR_WATCHDOG:
      return "Defaut systeme : Watchdog declenche";
    case ERR_UNKNOWN:
      return "Erreur systeme inconnue";
    default:
      return "Code defaut non repertorie";
  }
}

void publishDiagStatus(int16_t code) {
  if (!client.connected() || code == -1) return;

  char payload[192];
  if (code == -2) {
    snprintf(payload, sizeof(payload),
             "{\"online\":false,\"code\":-1,\"severity\":\"CRITIQUE\",\"message\":\"Aucune reponse du Noeud Principal\"}");
  } else {
    uint8_t c = (uint8_t)code;
    snprintf(payload, sizeof(payload),
             "{\"online\":true,\"code\":%u,\"severity\":\"%s\",\"message\":\"%s\"}",
             c, getSeverityLabel(c), getErrorMessage(c));
  }
  client.publish(TOPIC_DIAG_PUB, payload);
}

// =====================================
// WIFI & MQTT (NON BLOQUANT)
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
    Serial.print("\nWiFi connecte - IP : ");
    Serial.println(WiFi.localIP());
  } else {
    Serial.println("\nWiFi indisponible : diagnostic I2C et boutons actifs hors ligne");
  }
}

void callback(char *topic, byte *message, unsigned int length) {
  String msg;
  msg.reserve(length);
  for (unsigned int i = 0; i < length; i++) {
    msg += (char)message[i];
  }
  msg.trim();
  msg.toUpperCase();

  if (String(topic) == TOPIC_LED_CMD) {
    if (msg == "BON" || msg == "VERT" || msg == "GOOD" || msg == "1") {
      ledOrderFromNodeRed = 1;
    } else if (msg == "MAUVAIS" || msg == "ROUGE" || msg == "BAD" || msg == "2") {
      ledOrderFromNodeRed = 2;
    } else if (msg == "ALARME" || msg == "ALARM" || msg == "CRITIQUE" || msg == "3") {
      ledOrderFromNodeRed = 3;
      blinkState = true;
      lastBlinkTime = millis();
    } else {
      ledOrderFromNodeRed = 0;
    }
    Serial.printf("[MQTT] Commande LED recue : %s (mode %d)\n", msg.c_str(), ledOrderFromNodeRed);
  }
}

void reconnectMQTT() {
  if (WiFi.status() != WL_CONNECTED) return;

  if (client.connect("ESP32Client_Rehab_UI")) {
    Serial.println("[MQTT] Connecte au broker.");
    client.subscribe(TOPIC_LED_CMD);
    client.publish(TOPIC_SESSION_PUB, sessionActive ? "ON" : "OFF");
    publishDiagStatus(lastErrorCode);
  }
}

// =====================================
// INITIALISATION
// =====================================
void setup() {
  Serial.begin(115200);
  delay(500);

  pinMode(LED_VERTE_PIN, OUTPUT);
  pinMode(LED_ROUGE_PIN, OUTPUT);
  digitalWrite(LED_VERTE_PIN, LOW);
  digitalWrite(LED_ROUGE_PIN, LOW);

  pinMode(BTN_TEST_PIN, INPUT_PULLUP);
  pinMode(BTN_START_PIN, INPUT_PULLUP);

  Wire.begin();         // SDA = IO21, SCL = IO22
  Wire.setTimeOut(50);  // Évite un gel de boucle si le Slave est débranché

  setup_wifi();
  client.setServer(mqtt_server, 1883);
  client.setBufferSize(512);
  client.setCallback(callback);

  Serial.println("==================================================");
  Serial.println("  ESP32 MASTER - PILOTAGE & DIAGNOSTIC (I2C 0x55) ");
  Serial.println("  D8 : debut/fin de seance | D7 : alarme manuelle ");
  Serial.println("  Tapez un message pour l'envoyer au Slave (I2C)  ");
  Serial.println("==================================================");
}

// =====================================
// BOUCLE PRINCIPALE
// =====================================
void loop() {
  unsigned long now = millis();

  // 1. Maintien non bloquant WiFi & MQTT
  if (WiFi.status() != WL_CONNECTED) {
    if (now - lastWifiReconnect >= 10000) {
      lastWifiReconnect = now;
      WiFi.reconnect();
    }
  } else if (!client.connected()) {
    if (now - lastMqttReconnect >= 5000) {
      lastMqttReconnect = now;
      reconnectMQTT();
    }
  } else {
    client.loop();
  }

  // 2. Bouton D8 : bascule Début / Fin de séance
  int readingStartBtn = digitalRead(BTN_START_PIN);
  if (readingStartBtn != lastStartBtnState) {
    lastStartDebounce = now;
  }
  if ((now - lastStartDebounce) > DEBOUNCE_DELAY) {
    if (readingStartBtn != stableStartBtnState) {
      stableStartBtnState = readingStartBtn;
      if (stableStartBtnState == LOW) {
        sessionActive = !sessionActive;
        if (sessionActive) {
          Serial.println(">>> DEBUT DE SEANCE DE REEDUCATION <<<");
        } else {
          ledOrderFromNodeRed = 0;
          Serial.println(">>> FIN DE SEANCE DE REEDUCATION <<<");
        }
        if (client.connected()) {
          client.publish(TOPIC_SESSION_PUB, sessionActive ? "ON" : "OFF");
        }
      }
    }
  }
  lastStartBtnState = readingStartBtn;

  // 3. Bouton D7 : alarme manuelle (ou test 2 LEDs), avec anti-rebond
  int readingTestBtn = digitalRead(BTN_TEST_PIN);
  if (readingTestBtn != lastTestBtnState) {
    lastTestDebounce = now;
  }
  if ((now - lastTestDebounce) > DEBOUNCE_DELAY) {
    if (readingTestBtn != stableTestBtnState) {
      stableTestBtnState = readingTestBtn;
      bool btnActive = (stableTestBtnState == LOW);

      if (btnActive) {
        blinkState = true;
        lastBlinkTime = now;
        Serial.println(D7_MODE_ALARME_ROUGE
          ? ">>> ALARME MANUELLE ACTIVEE (BOUTON D7) <<<"
          : ">>> TEST DES 2 LEDS ACTIF (BOUTON D7) <<<");
      } else {
        Serial.println(D7_MODE_ALARME_ROUGE
          ? ">>> ALARME MANUELLE DESACTIVEE <<<"
          : ">>> FIN DU TEST DES 2 LEDS <<<");
      }

      if (client.connected()) {
        client.publish(TOPIC_ALARM_PUB, btnActive
          ? "{\"source\":\"bouton_d7\",\"active\":true}"
          : "{\"source\":\"bouton_d7\",\"active\":false}");
      }
    }
  }
  lastTestBtnState = readingTestBtn;

  // 4. Pilotage des LEDs (priorité au bouton D7, puis état de séance)
  if (now - lastBlinkTime >= BLINK_INTERVAL_MS) {
    lastBlinkTime = now;
    blinkState = !blinkState;
  }

  bool manualAlarm = (stableTestBtnState == LOW);
  if (manualAlarm) {
#if D7_MODE_ALARME_ROUGE
    digitalWrite(LED_VERTE_PIN, LOW);
    digitalWrite(LED_ROUGE_PIN, blinkState ? HIGH : LOW);
#else
    digitalWrite(LED_VERTE_PIN, HIGH);
    digitalWrite(LED_ROUGE_PIN, HIGH);
#endif
  } else if (!sessionActive) {
    digitalWrite(LED_VERTE_PIN, LOW);
    digitalWrite(LED_ROUGE_PIN, LOW);
  } else if (ledOrderFromNodeRed == 1) {
    digitalWrite(LED_VERTE_PIN, HIGH);
    digitalWrite(LED_ROUGE_PIN, LOW);
  } else if (ledOrderFromNodeRed == 2) {
    digitalWrite(LED_VERTE_PIN, LOW);
    digitalWrite(LED_ROUGE_PIN, HIGH);
  } else if (ledOrderFromNodeRed == 3) {
    digitalWrite(LED_VERTE_PIN, LOW);
    digitalWrite(LED_ROUGE_PIN, blinkState ? HIGH : LOW);
  } else {
    digitalWrite(LED_VERTE_PIN, LOW);
    digitalWrite(LED_ROUGE_PIN, LOW);
  }

  // 5. Envoi d'une commande série au Slave via I2C (0x55)
  if (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    if (cmd.length() > 0) {
      Wire.beginTransmission((uint8_t)I2C_DEV_ADDR);
      Wire.write((const uint8_t*)cmd.c_str(), cmd.length());
      uint8_t status = Wire.endTransmission();

      Serial.print(">> Envoi commande au Noeud Principal [");
      Serial.print(cmd);
      Serial.println(status == 0 ? "] : SUCCES" : "] : ECHEC I2C");
    }
  }

  // 6. Interrogation périodique de l'état du Slave (I2C 0x55)
  if (now - lastPollTime >= POLL_INTERVAL) {
    lastPollTime = now;

    uint8_t bytesReceived = Wire.requestFrom((uint8_t)I2C_DEV_ADDR, (uint8_t)1);

    if (bytesReceived == 1 && Wire.available()) {
      uint8_t receivedCode = Wire.read();

      if (receivedCode != lastErrorCode) {
        Serial.println("\n>>> CHANGEMENT D'ETAT DETECTE <<<");
        lastErrorCode = receivedCode;
        publishDiagStatus(lastErrorCode);
      }

      Serial.println("--------------------------------------------------");
      Serial.printf("Statut     : [%s] (Code 0x%02X)\n", getSeverityLabel(receivedCode), receivedCode);
      Serial.print("Diagnostic : ");
      Serial.println(getErrorMessage(receivedCode));
      Serial.println("--------------------------------------------------");
    } else {
      if (lastErrorCode != -2) {
        Serial.println("\n>>> PERTE DE LIAISON DIAGNOSTIC <<<");
        lastErrorCode = -2;
        publishDiagStatus(lastErrorCode);
      }
      Serial.println("--------------------------------------------------");
      Serial.println("Statut     : [CRITIQUE]");
      Serial.println("Diagnostic : Aucune reponse du Noeud Principal (verifier bus I2C / alimentation)");
      Serial.println("--------------------------------------------------");
    }
  }
}