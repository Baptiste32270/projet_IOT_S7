#include <Arduino.h>
#include <WiFi.h>
#include <PubSubClient.h>

// =====================================
// 1. BROCHES DES LEDS ET BOUTONS
// =====================================
const int LED_VERTE_PIN = 4;   // Broche DO (IO4) - vérifie le câblage physique
const int LED_ROUGE_PIN = 16;  // Broche DI (IO16) - vérifie le câblage physique
const int BTN_TEST_PIN  = 13;  // Broche D7 (IO13) - Maintien pour tester les 2 LEDs
const int BTN_START_PIN = 5;   // Broche D8 (IO5)  - Bascule Début / Fin de séance

// =====================================
// 2. CONFIGURATION WIFI & MQTT
// =====================================
const char *ssid        = "iot";
const char *password    = "iotisis;";
const char *mqtt_server = "172.18.32.46";

const char *TOPIC_LED_CMD     = "esp32/rehab/led";     // Node-RED -> ESP32
const char *TOPIC_SESSION_PUB = "esp32/rehab/session"; // ESP32 -> Node-RED ("ON" ou "OFF")

WiFiClient espClient;
PubSubClient client(espClient);

// =====================================
// 3. VARIABLES D'ÉTAT
// =====================================
bool sessionActive      = false; // Arrêté par défaut au démarrage
int ledOrderFromNodeRed = 0;     // 0 = éteint, 1 = vert (bon), 2 = rouge (alarme/mauvais)

// Anti-rebond pour le bouton Début / Fin de séance
int lastStartBtnState        = HIGH;
int stableStartBtnState      = HIGH;
unsigned long lastDebounceTime = 0;
const unsigned long DEBOUNCE_DELAY = 50;

unsigned long lastMqttReconnect = 0;
unsigned long lastWifiRetry     = 0;
unsigned long lastHeartbeat     = 0;

// =====================================
// CONNEXION WIFI & MQTT (non bloquante)
// =====================================
void setup_wifi() {
  Serial.print("Connexion au WiFi ");
  Serial.println(ssid);

  WiFi.mode(WIFI_STA);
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
  } else {
    Serial.println("\nWiFi non connecté (D7 et D8 restent actifs en local).");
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

  Serial.printf("[MQTT] Reçu sur %s : '%s'\n", topic, msg.c_str());

  if (String(topic) == TOPIC_LED_CMD) {
    if (msg == "BON" || msg == "VERT" || msg == "GOOD" || msg == "1") {
      ledOrderFromNodeRed = 1;
    } else if (msg == "ALARME" || msg == "ALARM" || msg == "MAUVAIS" || msg == "ROUGE" || msg == "BAD" || msg == "2") {
      ledOrderFromNodeRed = 2;
    } else {
      ledOrderFromNodeRed = 0;
    }
  }
}

void reconnectMQTT() {
  if (WiFi.status() != WL_CONNECTED) {
    if (millis() - lastWifiRetry >= 10000) {
      lastWifiRetry = millis();
      Serial.println("Tentative de reconnexion WiFi...");
      WiFi.reconnect();
    }
    return;
  }

  if (client.connect("ESP32Client_Rehab_UI")) {
    Serial.println("MQTT connecté au broker.");
    client.subscribe(TOPIC_LED_CMD);
    client.publish(TOPIC_SESSION_PUB, sessionActive ? "ON" : "OFF");
  } else {
    Serial.printf("Échec connexion MQTT (state = %d)\n", client.state());
  }
}

// =====================================
// INITIALISATION
// =====================================
void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n=== DÉMARRAGE ESP32 LEDs & BOUTONS ===");

  pinMode(LED_VERTE_PIN, OUTPUT);
  pinMode(LED_ROUGE_PIN, OUTPUT);
  digitalWrite(LED_VERTE_PIN, LOW);
  digitalWrite(LED_ROUGE_PIN, LOW);

  pinMode(BTN_TEST_PIN, INPUT_PULLUP);
  pinMode(BTN_START_PIN, INPUT_PULLUP);

  // Flash de test au démarrage pour vérifier le câblage des 2 LEDs
  digitalWrite(LED_VERTE_PIN, HIGH);
  digitalWrite(LED_ROUGE_PIN, HIGH);
  delay(300);
  digitalWrite(LED_VERTE_PIN, LOW);
  digitalWrite(LED_ROUGE_PIN, LOW);

  espClient.setTimeout(2);
  client.setServer(mqtt_server, 1883);
  client.setCallback(callback);

  setup_wifi();

  Serial.println("==========================================");
  Serial.println("Système prêt (en attente de début de séance)");
  Serial.println("D7 (IO13) = test LEDs | D8 (IO5) = Début/Fin");
  Serial.println("==========================================");
}

// =====================================
// BOUCLE PRINCIPALE
// =====================================
void loop() {
  unsigned long now = millis();

  // Maintien non-bloquant du WiFi et du MQTT
  if (!client.connected()) {
    if (now - lastMqttReconnect >= 5000) {
      lastMqttReconnect = now;
      reconnectMQTT();
    }
  } else {
    client.loop();
  }

  // Diagnostic périodique toutes les 3 s
  if (now - lastHeartbeat >= 3000) {
    lastHeartbeat = now;
    Serial.printf("[OK] Séance: %s | Ordre LED: %d | WiFi: %s | MQTT: %s | D7=%d D8=%d\n",
                  sessionActive ? "ON" : "OFF",
                  ledOrderFromNodeRed,
                  (WiFi.status() == WL_CONNECTED) ? "OK" : "NON",
                  client.connected() ? "OK" : "NON",
                  digitalRead(BTN_TEST_PIN),
                  digitalRead(BTN_START_PIN));
  }

  // 1. Gestion du Bouton 2 : Début / Fin de séance (Bascule)
  int readingStartBtn = digitalRead(BTN_START_PIN);
  if (readingStartBtn != lastStartBtnState) {
    lastDebounceTime = now;
  }

  if ((now - lastDebounceTime) > DEBOUNCE_DELAY) {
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