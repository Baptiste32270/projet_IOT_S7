#include <Arduino.h>
#include <WiFi.h>
#include <PubSubClient.h>

// =====================================
// 1. BROCHES DES LEDS ET BOUTONS
// =====================================
// Recommandé avec le Moniteur Série actif : IO4 (DO) et IO16 (DI)
// (Si vous gardez IO3 et IO1, la LED rouge sur IO1 restera allumée par le port TX)
const int LED_VERTE_PIN = 4;   // Broche DO (IO4) - ou 3 (D0/RXD) sans Serial
const int LED_ROUGE_PIN = 16;  // Broche DI (IO16) - ou 1 (D1/TXD) sans Serial
const int BTN_TEST_PIN  = 13;  // Broche D7 (IO13) - Maintien pour tester les 2 LEDs
const int BTN_START_PIN = 5;   // Broche D8 (IO5)  - Bascule Début / Fin de séance

// =====================================
// 2. CONFIGURATION WIFI & MQTT
// =====================================
const char *ssid = "iot";
const char *password = "iotisis;";
const char *mqtt_server = "172.18.32.46";

const char *TOPIC_LED_CMD     = "esp32/rehab/led";     // Node-RED -> ESP32 ("BON", "MAUVAIS", "OFF")
const char *TOPIC_SESSION_PUB = "esp32/rehab/session"; // ESP32 -> Node-RED ("ON" ou "OFF")

WiFiClient espClient;
PubSubClient client(espClient);

// =====================================
// 3. VARIABLES D'ÉTAT
// =====================================
bool sessionActive = false;    // Arrêté par défaut au démarrage
int ledOrderFromNodeRed = 0;   // 0 = éteint, 1 = vert (bon), 2 = rouge (pas bon)

// Anti-rebond pour le bouton Début / Fin de séance
int lastStartBtnState = HIGH;
int stableStartBtnState = HIGH;
unsigned long lastDebounceTime = 0;
const unsigned long DEBOUNCE_DELAY = 50;

unsigned long lastMqttReconnect = 0;

// =====================================
// CONNEXION WIFI & MQTT
// =====================================
void setup_wifi() {
  delay(10);
  Serial.print("Connexion au WiFi ");
  Serial.println(ssid);

  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }

  Serial.print("\nWiFi connecté - IP : ");
  Serial.println(WiFi.localIP());
}

void callback(char *topic, byte *message, unsigned int length) {
  String msg;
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
    } else {
      ledOrderFromNodeRed = 0;
    }
  }
}

void reconnectMQTT() {
  if (WiFi.status() != WL_CONNECTED) return;

  if (client.connect("ESP32Client_Rehab_UI")) {
    Serial.println("MQTT connecté au broker.");
    client.subscribe(TOPIC_LED_CMD);
    client.publish(TOPIC_SESSION_PUB, sessionActive ? "ON" : "OFF");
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

  setup_wifi();
  client.setServer(mqtt_server, 1883);
  client.setCallback(callback);

  Serial.println("==========================================");
  Serial.println("Système prêt (en attente de début de séance)");
  Serial.println("Appuyez sur le bouton D8 pour démarrer.");
  Serial.println("==========================================");
}

// =====================================
// BOUCLE PRINCIPALE
// =====================================
void loop() {
  unsigned long now = millis();

  // Maintien non-bloquant de la connexion MQTT
  if (!client.connected()) {
    if (now - lastMqttReconnect >= 5000) {
      lastMqttReconnect = now;
      reconnectMQTT();
    }
  } else {
    client.loop();
  }

  // 1. Gestion du Bouton 2 : Début / Fin de séance (Bascule)
  int readingStartBtn = digitalRead(BTN_START_PIN);
  if (readingStartBtn != lastStartBtnState) {
    lastDebounceTime = now;
  }

  if ((now - lastDebounceTime) > DEBOUNCE_DELAY) {
    if (readingStartBtn != stableStartBtnState) {
      stableStartBtnState = readingStartBtn;

      // Détection de l'appui (passage à LOW)
      if (stableStartBtnState == LOW) {
        sessionActive = !sessionActive;

        if (sessionActive) {
          Serial.println(">>> DEBUT DE SEANCE DE REEDUCATION <<<");
        } else {
          ledOrderFromNodeRed = 0; // Réinitialise la consigne à l'arrêt
          Serial.println(">>> FIN DE SEANCE DE REEDUCATION <<<");
        }

        if (client.connected()) {
          client.publish(TOPIC_SESSION_PUB, sessionActive ? "ON" : "OFF");
        }
      }
    }
  }
  lastStartBtnState = readingStartBtn;

  // 2. Gestion du Bouton 1 : Test des 2 LEDs (Maintien appuyé)
  bool testPressed = (digitalRead(BTN_TEST_PIN) == LOW);

  // 3. Pilotage final des 2 LEDs selon la priorité
  if (testPressed) {
    digitalWrite(LED_VERTE_PIN, HIGH);
    digitalWrite(LED_ROUGE_PIN, HIGH);
  } else if (!sessionActive) {
    digitalWrite(LED_VERTE_PIN, LOW);
    digitalWrite(LED_ROUGE_PIN, LOW);
  } else {
    if (ledOrderFromNodeRed == 1) {
      digitalWrite(LED_VERTE_PIN, HIGH);
      digitalWrite(LED_ROUGE_PIN, LOW);
    } else if (ledOrderFromNodeRed == 2) {
      digitalWrite(LED_VERTE_PIN, LOW);
      digitalWrite(LED_ROUGE_PIN, HIGH);
    } else {
      digitalWrite(LED_VERTE_PIN, LOW);
      digitalWrite(LED_ROUGE_PIN, LOW);
    }
  }
}