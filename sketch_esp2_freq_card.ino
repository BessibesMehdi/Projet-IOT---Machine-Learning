// ESP32 n°2 : force, oxymetre, LED, buzzer + modele de risque (pouls, SpO2)
#include <projet_2_iot_inferencing.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <Wire.h>
#include "DFRobot_BloodOxygen_S.h"
// ===== A REMPLIR : recopier les memes valeurs que dans le code du micro =====
const char *ssid = "iot";
const char *password = "iotisis;";
const char *mqtt_server = "172.18.32.40";
// ===== BROCHES =====
#define PIN_FORCE 36
#define PIN_BUZZER 18
#define PIN_SDA 25
#define PIN_SCL 26
#define PIN_LED_JAUNE 27 // clignote : risque ou toux repetee
#define PIN_LED_ROUGE 13 // fixe : prise en cours, clignote : mauvais geste
#define PIN_LED_VERTE 5 // bonne prise
// ===== SEUILS (a regler) =====
#define FORCE_APPUI 2000 // au-dessus : cartouche appuyee
#define FORCE_RELACHE 1500 // en dessous : cartouche relachee
#define CONFIANCE_MIN 60 // confiance minimale du modele (%)
#define SPO2_RISQUE 92 // en dessous : risque, meme si le modele dit non
#define SPO2_NORMAL 94 // il faut au moins ca pour arreter l'alerte
#define DUREE_PRISE 5000 // temps laisse pour inspirer (ms)
DFRobot_BloodOxygen_S_I2C oximetre(&Wire, 0x57);
WiFiClient espClient;
PubSubClient mqtt(espClient);
// Mesures
bool oximetreOK = false;
int force = 0, bpm = -1, spo2 = -1, doses = 0;
// Resultat du modele
const char *etat = "EN_ATTENTE"; // High_Risque, Low_Risque ou EN_ATTENTE
float confiance = 0;
// Alertes
bool risque = false, silence = false, alarmeToux = false;
int mesures = 0;
// Prise de l'inhalateur
bool appuye = false, priseEnCours = false;
unsigned long debutPrise = 0, derniereInspiration = 0;
unsigned long finVerte = 0, finErreur = 0;
unsigned long dernierOxi = 0, dernierEnvoi = 0, dernierMqtt = 0, dernierBip = 0;
void conseil(const char *texte) {
Serial.println(texte);
mqtt.publish("inhalateur/conseil", texte);
}
// ===== PRISE DE L'INHALATEUR =====
void bonnePrise() {
priseEnCours = false;
finVerte = millis() + 5000;
tone(PIN_BUZZER, 1500, 150);
conseil("Bonne prise");
}
void mauvaisePrise(const char *texte) {
priseEnCours = false;
finErreur = millis() + 3000;
conseil(texte);
}
void lireForce() {
force = analogRead(PIN_FORCE);
if (!appuye && force > FORCE_APPUI) {
appuye = true;
doses++;
// L'inspiration a pu commencer juste avant l'appui
if (derniereInspiration != 0 && millis() - derniereInspiration < 2000) {
bonnePrise();
} else {
priseEnCours = true;
debutPrise = millis();
}
}
if (appuye && force < FORCE_RELACHE) appuye = false;
if (priseEnCours && millis() - debutPrise > DUREE_PRISE) {
mauvaisePrise("Dose perdue : recommencez en inspirant");
}
}
// ===== MESSAGES MQTT RECUS =====
void recevoir(char *topic, byte *payload, unsigned int taille) {
String msg;
for (unsigned int i = 0; i < taille; i++) msg += (char)payload[i];
if (strcmp(topic, "inhalateur/acquittement") == 0) {
silence = true; // bouton : on coupe le son
} else if (strcmp(topic, "inhalateur/alarme") == 0) {
alarmeToux = (msg == "ON"); // toux repetee, decidee par Node-RED
} else if (msg.indexOf("\"classe\":\"inspiration\"") >= 0) {
derniereInspiration = millis();
if (priseEnCours) bonnePrise();
} else if (msg.indexOf("\"classe\":\"expiration\"") >= 0) {
if (priseEnCours) mauvaisePrise("N'expirez pas : inspirez en appuyant");
}
}
// ===== MODELE EDGE IMPULSE (pouls + SpO2) =====
bool classerRisque() {
float entree[EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE] = { (float)bpm, (float)spo2 };
signal_t signal;
numpy::signal_from_buffer(entree, EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE, &signal);
ei_impulse_result_t result = { 0 };
unsigned long debut = micros();
if (run_classifier(&signal, &result, false) != EI_IMPULSE_OK) {
Serial.println("[ERREUR] run_classifier");
return false;
}
float duree = (micros() - debut) / 1000.0f;
size_t meilleur = 0;
for (size_t i = 1; i < EI_CLASSIFIER_LABEL_COUNT; i++) {
if (result.classification[i].value > result.classification[meilleur].value) meilleur = i;
}
// Le modele repond "high_risk_clean (1)" ou "low_risk_clean (1)"
bool haut = strncmp(result.classification[meilleur].label, "high", 4) == 0;
etat = haut ? "High_Risque" : "Low_Risque";
confiance = result.classification[meilleur].value * 100.0f;
Serial.printf("[IA] %s | confiance %.1f %% | inference %.2f ms\n", etat, confiance, duree);
return true;
}
void lireOxymetre() {
if (!oximetreOK || millis() - dernierOxi < 4000) return;
dernierOxi = millis();
oximetre.getHeartbeatSPO2();
bpm = oximetre._sHeartbeatSPO2.Heartbeat;
spo2 = oximetre._sHeartbeatSPO2.SPO2;
if (bpm <= 0 || spo2 <= 0) { // pas de doigt : pas de prediction
etat = "EN_ATTENTE";
confiance = 0;
mesures = 0;
return;
}
if (!classerRisque()) return;
bool iaRisque = strcmp(etat, "High_Risque") == 0 && confiance >= CONFIANCE_MIN;
bool mauvais = iaRisque || spo2 < SPO2_RISQUE;
bool normal = !iaRisque && spo2 >= SPO2_NORMAL;
// Il faut 2 mesures de suite pour changer d'etat
mesures = (risque ? normal : mauvais) ? mesures + 1 : 0;
if (mesures >= 2) {
risque = !risque;
mesures = 0;
silence = false;
conseil(risque ? "Risque detecte : reposez-vous" : "Retour a la normale");
}
}
// ===== LED ET BUZZER =====
void gererSignaux() {
unsigned long t = millis();
bool clignote = (t / 300) % 2;
digitalWrite(PIN_LED_VERTE, t < finVerte);
digitalWrite(PIN_LED_ROUGE, priseEnCours || (t < finErreur && clignote));
digitalWrite(PIN_LED_JAUNE, (risque || alarmeToux) && clignote);
// Le buzzer sonne tant que le risque est present
if (risque && !silence && t - dernierBip > 1000) {
dernierBip = t;
tone(PIN_BUZZER, 2600, 400);
}
}
// ===== WIFI ET MQTT =====
void maintenirMqtt() {
if (WiFi.status() != WL_CONNECTED || mqtt.connected()) return;
if (dernierMqtt != 0 && millis() - dernierMqtt < 5000) return;
dernierMqtt = millis();
if (mqtt.connect("inhalateur-capteurs", "inhalateur/capteurs/etat", 0, true, "hors ligne")) {
mqtt.publish("inhalateur/capteurs/etat", "en ligne", true);
mqtt.subscribe("inhalateur/audio");
mqtt.subscribe("inhalateur/alarme");
mqtt.subscribe("inhalateur/acquittement");
Serial.println("[OK] MQTT connecte au Raspberry Pi.");
} else {
Serial.printf("[ATTENTION] MQTT echec : %d\n", mqtt.state());
}
}
void envoyerMesures() {
if (millis() - dernierEnvoi < 1000) return;
dernierEnvoi = millis();
char json[220];
snprintf(json, sizeof(json),
"{\"force\":%d,\"doses\":%d,\"bpm\":%d,\"spo2\":%d,"
"\"classe\":\"%s\",\"confiance\":%.1f,\"risque\":%s}",
force, doses, bpm, spo2, etat, confiance, risque ? "true" : "false");
Serial.println(json);
mqtt.publish("inhalateur/capteurs", json);
}
// ===== DEMARRAGE =====
void setup() {
Serial.begin(115200);
delay(500);
Serial.println("\n=== ESP32 CAPTEURS + EDGE IMPULSE + MQTT ===");
analogReadResolution(12);
pinMode(PIN_BUZZER, OUTPUT);
pinMode(PIN_LED_JAUNE, OUTPUT);
pinMode(PIN_LED_ROUGE, OUTPUT);
pinMode(PIN_LED_VERTE, OUTPUT);
// Test : les 3 LED s'allument et le buzzer sonne
digitalWrite(PIN_LED_JAUNE, HIGH);
digitalWrite(PIN_LED_ROUGE, HIGH);
digitalWrite(PIN_LED_VERTE, HIGH);
tone(PIN_BUZZER, 1200, 150);
delay(600);
Wire.begin(PIN_SDA, PIN_SCL);
for (int i = 0; i < 3 && !oximetreOK; i++) {
oximetreOK = oximetre.begin();
if (!oximetreOK) delay(400);
}
if (oximetreOK) oximetre.sensorStartCollect();
Serial.println(oximetreOK ? "[OK] Oxymetre detecte" : "[ATTENTION] Oxymetre non detecte");
WiFi.mode(WIFI_STA);
WiFi.begin(ssid, password);
Serial.print("Adresse MAC : ");
Serial.println(WiFi.macAddress());
Serial.print("Connexion Wi-Fi");
for (int i = 0; i < 30 && WiFi.status() != WL_CONNECTED; i++) {
delay(500);
Serial.print(".");
}
Serial.println(WiFi.status() == WL_CONNECTED ? " OK" : " ECHEC");
mqtt.setServer(mqtt_server, 1883);
mqtt.setCallback(recevoir);
mqtt.setBufferSize(768); // les messages du micro depassent 256 octets
mqtt.setSocketTimeout(2);
}
void loop() {
maintenirMqtt();
mqtt.loop();
lireForce();
lireOxymetre();
gererSignaux();
envoyerMesures();
}