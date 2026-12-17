
#include <projet_iot_micro_inferencing.h>
#include <WiFi.h>
#include <PubSubClient.h>

// ==================================================
// CONFIGURATION MICROPHONE
// ==================================================

#define PIN_MIC 34

#define GAIN_MICRO 16
#define SEUIL_CONFIANCE 0.60f

static int amplitudeMicro = 0;

const uint32_t PERIODE_ECH_US =
    1000000UL / EI_CLASSIFIER_FREQUENCY;

static int16_t audio[EI_CLASSIFIER_RAW_SAMPLE_COUNT];

// ==================================================
// CONFIGURATION WIFI
// ==================================================

const char *ssid = "iot";
const char *password = "iotisis;";

// ==================================================
// CONFIGURATION MQTT - RASPBERRY PI
// ==================================================

const char *mqtt_server = "172.18.32.40";

const char *TOPIC_DONNEES = "inhalateur/audio";
const char *TOPIC_ETAT = "inhalateur/audio/etat";

WiFiClient espClient;
PubSubClient mqtt(espClient);

unsigned long dernierEssaiMqtt = 0;

// ==================================================
// ENREGISTREMENT AUDIO
// ==================================================

void enregistrerAudio() {

  int valMin = 4095;
  int valMax = 0;
  long somme = 0;

  uint32_t prochain = micros();

  for (size_t i = 0; i < EI_CLASSIFIER_RAW_SAMPLE_COUNT; i++) {

    while ((int32_t)(micros() - prochain) < 0) {}

    prochain += PERIODE_ECH_US;

    int val = analogRead(PIN_MIC);

    audio[i] = val;

    somme += val;

    if (val < valMin) valMin = val;
    if (val > valMax) valMax = val;
  }

  amplitudeMicro = valMax - valMin;

  int moyenne = somme / (long)EI_CLASSIFIER_RAW_SAMPLE_COUNT;

  for (size_t i = 0; i < EI_CLASSIFIER_RAW_SAMPLE_COUNT; i++) {

    long v = (long)(audio[i] - moyenne) * GAIN_MICRO;

    audio[i] = constrain(v, -32768L, 32767L);
  }
}

// ==================================================
// LECTURE SIGNAL AUDIO
// ==================================================

int lireSignalAudio(size_t offset, size_t length, float *out) {

  return numpy::int16_to_float(&audio[offset], out, length);
}

// ==================================================
// CONNEXION WIFI ET MQTT
// ==================================================

void maintenirConnexion() {

  if (WiFi.status() != WL_CONNECTED) {
    return;
  }

  if (mqtt.connected()) {
    return;
  }

  if (dernierEssaiMqtt != 0 &&
      millis() - dernierEssaiMqtt < 5000) {
    return;
  }

  dernierEssaiMqtt = millis();

  String id = "inhalateur-audio-" +
              String((uint32_t)ESP.getEfuseMac(), HEX);

  if (mqtt.connect(id.c_str(), TOPIC_ETAT, 0, true, "hors ligne")) {

    mqtt.publish(TOPIC_ETAT, "en ligne", true);

    Serial.println("[OK] MQTT connecte au Raspberry Pi.");

  } else {

    Serial.print("[ATTENTION] MQTT echec : ");
    Serial.println(mqtt.state());
  }
}

// ==================================================
// PUBLICATION DES DONNEES MQTT
// ==================================================

void publierDonnees(
    const ei_impulse_result_t &result,
    const char *classe,
    float score
) {

  if (!mqtt.connected()) return;

  float anomalie = 0;

#if EI_CLASSIFIER_HAS_ANOMALY
  anomalie = result.anomaly;
#endif

  // Construction des probabilites
  String probas;

  for (size_t i = 0; i < EI_CLASSIFIER_LABEL_COUNT; i++) {

    if (i) probas += ",";

    probas += "\"";
    probas += result.classification[i].label;
    probas += "\":";

    probas += String(
        result.classification[i].value * 100.0f, 1
    );
  }

  // Construction JSON
  char json[768];

  snprintf(
    json,
    sizeof(json),

    "{\"classe\":\"%s\","
    "\"score\":%.1f,"
    "\"micro\":%d,"
    "\"anomalie\":%.3f,"
    "\"probas\":{%s},"
    "\"dsp\":%d,"
    "\"classification\":%d}",

    classe,
    score * 100.0f,
    amplitudeMicro,
    anomalie,
    probas.c_str(),
    (int)result.timing.dsp,
    (int)result.timing.classification
  );

  if (mqtt.publish(TOPIC_DONNEES, json)) {

    Serial.println("[OK] Donnees envoyees vers Node-RED.");

  } else {

    Serial.println("[ERREUR] Publication MQTT echouee.");
  }
}

// ==================================================
// CLASSIFICATION AUDIO
// ==================================================

void classifierAudio() {

  signal_t signal;

  signal.total_length = EI_CLASSIFIER_RAW_SAMPLE_COUNT;

  signal.get_data = &lireSignalAudio;

  ei_impulse_result_t result = {0};

  EI_IMPULSE_ERROR err =
      run_classifier(&signal, &result, false);

  if (err != EI_IMPULSE_OK) {

    Serial.print("[ERREUR] run_classifier : ");
    Serial.println((int)err);

    return;
  }

  size_t meilleur = 0;

  Serial.println("\n===== RESULTATS EDGE IMPULSE =====");

  for (size_t i = 0; i < EI_CLASSIFIER_LABEL_COUNT; i++) {

    Serial.printf("  %-14s %5.1f %%\n",
                  result.classification[i].label,
                  result.classification[i].value * 100.0f);

    if (result.classification[i].value >
        result.classification[meilleur].value) {

      meilleur = i;
    }
  }

#if EI_CLASSIFIER_HAS_ANOMALY

  Serial.print("Score anomalie : ");
  Serial.println(result.anomaly, 3);

#endif

  const char *classe =
      result.classification[meilleur].label;

  float score =
      result.classification[meilleur].value;

  if (score < SEUIL_CONFIANCE) {
    classe = "incertain";
  }

  Serial.println("--------------------------------");

  Serial.print(">>> Detection : ");
  Serial.println(classe);

  Serial.print(">>> Confiance : ");
  Serial.print(score * 100.0f);
  Serial.println(" %");

  Serial.printf("DSP : %d ms | Classification : %d ms\n",
                (int)result.timing.dsp,
                (int)result.timing.classification);

  Serial.println("================================");

  // Envoi vers Raspberry Pi / Node-RED
  publierDonnees(result, classe, score);
}

// ==================================================
// SETUP
// ==================================================

void setup() {

  Serial.begin(115200);

  delay(800);

  Serial.println("\n=== ESP32 MICROPHONE + EDGE IMPULSE + MQTT ===");

  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  pinMode(PIN_MIC, INPUT);

  // Connexion Wi-Fi
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(ssid, password);

  Serial.print("Connexion Wi-Fi");

  for (int i = 0;
       i < 30 && WiFi.status() != WL_CONNECTED;
       i++) {

    delay(500);
    Serial.print(".");
  }

  if (WiFi.status() == WL_CONNECTED) {

    Serial.println(" OK");

    Serial.print("Adresse IP ESP32 : ");
    Serial.println(WiFi.localIP());

  } else {

    Serial.println(" ECHEC");
    Serial.println("Nouvelle tentative pendant le fonctionnement.");
  }

  // Configuration MQTT
  mqtt.setServer(mqtt_server, 1883);
  mqtt.setBufferSize(768);

  maintenirConnexion();

  Serial.println("[OK] Microphone sur GPIO 34.");

  Serial.printf("[OK] Modele : %d Hz, %d classes.\n",
                (int)EI_CLASSIFIER_FREQUENCY,
                (int)EI_CLASSIFIER_LABEL_COUNT);

  Serial.println("[OK] Systeme pret !");
}

// ==================================================
// LOOP
// ==================================================

void loop() {

  maintenirConnexion();

  mqtt.loop();

  enregistrerAudio();

  classifierAudio();
}
