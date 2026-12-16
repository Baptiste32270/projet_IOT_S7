#include <Arduino.h>

// Broche du capteur EMG (34 = A2/IO34 sur FireBeetle, ou 36 = A0/IO36)
const int EMG_PIN = 34;

int max_analog_dta    = 0;    // Valeur analogique max
int min_analog_dta    = 4095; // Valeur analogique min
int static_analog_dta = 0;    // Valeur au repos (calibrée au démarrage)

// Lecture moyennée sur 32 échantillons (identique au code Grove)
int getAnalog(int pin) {
  long sum = 0;

  for (int i = 0; i < 32; i++) {
    sum += analogRead(pin);
  }

  int dta = sum >> 5; // Division par 32

  if (dta > max_analog_dta) max_analog_dta = dta;
  if (dta < min_analog_dta) min_analog_dta = dta;

  return dta;
}

// Remplace bar.setLevel(level) par un affichage dans le Moniteur Série
void afficherBarreSerie(int level, int val) {
  Serial.print("Niveau : ");
  if (level < 10) Serial.print(" ");
  Serial.print(level);
  Serial.print("/10  [");

  for (int i = 1; i <= 10; i++) {
    if (i <= level) {
      Serial.print("#");
    } else {
      Serial.print("-");
    }
  }

  Serial.print("]  (Brut : ");
  Serial.print(val);
  Serial.println(")");
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println("Calibration au repos (gardez le muscle detendu)...");

  long sum = 0;

  for (int i = 0; i <= 10; i++) {
    for (int j = 0; j < 100; j++) {
      sum += getAnalog(EMG_PIN);
      delay(1);
    }

    // Remplace bar.setLevel(10 - i)
    Serial.print("Calibration : ");
    Serial.println(10 - i);
  }

  sum /= 1100;
  static_analog_dta = sum;

  // Initialisation des bornes min/max autour du repos pour l'ADC 12 bits de l'ESP32
  max_analog_dta = static_analog_dta + 150;
  min_analog_dta = (static_analog_dta > 150) ? (static_analog_dta - 150) : 0;

  Serial.print("static_analog_dta = ");
  Serial.println(static_analog_dta);
  Serial.println("--------------------------------------------------");
}

int level     = 5;
int level_buf = 5;

void loop() {
  int val = getAnalog(EMG_PIN);
  int level2;

  if (val > static_analog_dta) {
    level2 = 5 + map(val, static_analog_dta, max_analog_dta, 0, 5);
  } else {
    level2 = 5 - map(val, min_analog_dta, static_analog_dta, 0, 5);
  }

  level2 = constrain(level2, 0, 10);

  // Lissage identique au code Grove
  if (level2 > level) {
    level++;
  } else if (level2 < level) {
    level--;
  }

  if (level != level_buf) {
    level_buf = level;
    afficherBarreSerie(level, val);
  }

  delay(100);
}