/*
  NiveauESP32C3 - Capteur de niveau de contenant (ESP32-C3 Super Mini + HC-SR04)
  ------------------------------------------------------------------------------
  Carte Arduino IDE : "ESP32C3 Dev Module" (core esp32 >= 3.x), USB CDC On Boot : Enabled

  Câblage :
    HC-SR04 VCC  -> 5V de la Super Mini
    HC-SR04 GND  -> GND
    HC-SR04 TRIG -> GPIO4
    HC-SR04 ECHO -> pont diviseur (1 kOhm / 2 kOhm) -> GPIO5
    LED externe (optionnelle) : GPIO7 -> résistance 220 Ohm -> LED (+) ; LED (-) -> GND
    La LED bleue intégrée (GPIO8) suit la même commande.
    Bouton BOOT (GPIO9) maintenu 5 s après le démarrage = effacer le Wi-Fi.

  Fonctionnement :
    1. Pas de Wi-Fi enregistré (ou Wi-Fi introuvable) : la carte crée le réseau
       "Niveau-XXXX" (mot de passe niveau1234) ; configuration sur http://192.168.4.1
       (utilisée par l'appli Android).
    2. Ensuite elle rejoint le Wi-Fi de la maison, s'annonce en mDNS
       (niveau-xxxx.local, service _niveau._tcp) et répond sur :
         GET  /             page web simple
         GET  /api/info     identité et réglages
         GET  /api/level    mesure actuelle + alerte + LED (JSON)
         POST /api/settings name, empty_cm, full_cm, alert_pct
         POST /api/led      mode = 0 (éteinte) | 1 (allumée) | 2 (auto : allumée en alerte)
         POST /api/reset    efface le Wi-Fi et redémarre en mode configuration
*/

#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <DNSServer.h>
#include <Preferences.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>

// ----------------------------------------------------------------- Réglages
#define FW_VERSION      "2.1.4"
#define PIN_TRIG        4
#define PIN_ECHO        5
#define PIN_LED_EXT     7      // LED externe (active à l'état haut)
#define PIN_LED_BOARD   8      // LED bleue intégrée
#define LED_BOARD_ON    HIGH   // sur cette Super Mini, la LED intégrée s allume à l état haut
#define PIN_BUTTON      9      // bouton BOOT
#define AP_PASSWORD     "niveau1234"
#define STA_TIMEOUT_MS  30000UL
#define AP_RETRY_MS     300000UL
#define MEASURE_EVERY   2000UL

struct Config {
  String ssid;
  String pass;
  String name;
  float emptyCm;
  float fullCm;
  int alertPct;   // seuil d'alerte en %
  String ntfyTopic; // sujet ntfy.sh pour l'alerte à distance ("" = désactivé)
  int ledMode;    // 0 éteinte, 1 allumée, 2 auto (alerte)
  bool ledInvert; // inverse l'allumage (selon la carte / le branchement)
};

Config cfg;
Preferences prefs;
WebServer server(80);
DNSServer dns;
bool apMode = false;
unsigned long apStartedAt = 0;
unsigned long lastMeasure = 0;
float lastDistance = -1;
String deviceId;
unsigned long lastEchoUs = 0;
int lastEchoState = -1;  // 0 ok, 1 pas de réponse, 2 écho bloqué haut, 3 écho trop long
String scanCache = "[]";
bool rebootPending = false;
unsigned long rebootAt = 0;

// ----------------------------------------------------------------- Outils
String jsonEscape(const String &s) {
  String o;
  o.reserve(s.length() + 4);
  for (unsigned int i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '"' || c == '\\') { o += '\\'; o += c; }
    else if ((uint8_t)c < 0x20) { o += ' '; }
    else o += c;
  }
  return o;
}

void loadConfig() {
  prefs.begin("niveau", true);
  cfg.ssid = prefs.getString("ssid", "");
  cfg.pass = prefs.getString("pass", "");
  cfg.name = prefs.getString("name", "Mon contenant");
  cfg.emptyCm = prefs.getFloat("empty", 100);
  cfg.fullCm = prefs.getFloat("full", 20);
  cfg.alertPct = prefs.getInt("alert", 20);
  cfg.ntfyTopic = prefs.getString("ntfy", "");
  cfg.ledMode = prefs.getInt("led", 2);
  cfg.ledInvert = prefs.getBool("ledinv", false);
  prefs.end();
  if (!(cfg.emptyCm > 0) || cfg.emptyCm > 450) cfg.emptyCm = 100;
  if (!(cfg.fullCm >= 0) || cfg.fullCm >= cfg.emptyCm) cfg.fullCm = 20;
  if (cfg.alertPct < 0 || cfg.alertPct > 100) cfg.alertPct = 20;
  if (cfg.ledMode < 0 || cfg.ledMode > 2) cfg.ledMode = 2;
}

void saveConfig() {
  prefs.begin("niveau", false);
  prefs.putString("ssid", cfg.ssid);
  prefs.putString("pass", cfg.pass);
  prefs.putString("name", cfg.name);
  prefs.putFloat("empty", cfg.emptyCm);
  prefs.putFloat("full", cfg.fullCm);
  prefs.putInt("alert", cfg.alertPct);
  prefs.putString("ntfy", cfg.ntfyTopic);
  prefs.putInt("led", cfg.ledMode);
  prefs.putBool("ledinv", cfg.ledInvert);
  prefs.end();
}

void scheduleReboot(unsigned long inMs) {
  rebootPending = true;
  rebootAt = millis() + inMs;
}

// ----------------------------------------------------------------- Mesure
// Mesure faite "à la main" (sans pulseIn) : plus fiable avec le Wi-Fi actif sur ESP32-C3
float readOnceCm() {
  const unsigned long TIMEOUT = 40000UL;
  unsigned long t0 = micros();
  // l'écho doit être au repos (bas) avant de tirer
  while (digitalRead(PIN_ECHO) == HIGH) {
    if (micros() - t0 > TIMEOUT) { lastEchoState = 2; return -1; }
  }
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(4);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(12);
  digitalWrite(PIN_TRIG, LOW);
  t0 = micros();
  while (digitalRead(PIN_ECHO) == LOW) {
    if (micros() - t0 > TIMEOUT) { lastEchoState = 1; return -1; }
  }
  unsigned long start = micros();
  while (digitalRead(PIN_ECHO) == HIGH) {
    if (micros() - start > TIMEOUT) { lastEchoState = 3; return -1; }
  }
  unsigned long us = micros() - start;
  lastEchoUs = us;
  lastEchoState = 0;
  float cm = us * 0.0343f / 2.0f;
  if (cm < 2 || cm > 450) return -1;
  return cm;
}

float measureCm() {
  const int N = 7;
  float v[N];
  int n = 0;
  for (int i = 0; i < N; i++) {
    float d = readOnceCm();
    if (d > 0) v[n++] = d;
    delay(60);
  }
  if (n == 0) return -1;
  for (int i = 0; i < n - 1; i++)
    for (int j = i + 1; j < n; j++)
      if (v[j] < v[i]) { float t = v[i]; v[i] = v[j]; v[j] = t; }
  return v[n / 2];
}

int percentFromDistance(float d) {
  if (d < 0) return -1;
  float span = cfg.emptyCm - cfg.fullCm;
  if (span <= 0) return -1;
  float p = (cfg.emptyCm - d) * 100.0f / span;
  if (p < 0) p = 0;
  if (p > 100) p = 100;
  return (int)(p + 0.5f);
}

bool inAlert() {
  int p = percentFromDistance(lastDistance);
  return p >= 0 && p <= cfg.alertPct;
}

// ----------------------------------------------------------------- Alerte à distance (ntfy.sh)
// Le capteur publie une notification sur https://ntfy.sh/<sujet> ; l'appli gratuite
// « ntfy » abonnée à ce sujet la reçoit partout (Wi-Fi ou 4G).
bool remoteNotified = false;      // alerte déjà envoyée pour cette baisse
bool remotePending = false;       // envoi à refaire (échec réseau)
unsigned long lastRemoteTry = 0;
unsigned long lowSince = 0;       // depuis quand le niveau est sous le seuil (0 = non)
unsigned long settingsChangedAt = 0;
// Le niveau doit rester sous le seuil 2 minutes (et 2 minutes après un réglage) avant
// l'envoi : on n'alerte pas pendant qu'on joue avec le curseur, et l'envoi (lent avec
// un Wi-Fi faible) ne bloque pas le capteur à chaque essai.
#define REMOTE_DELAY_MS 120000UL
String lastNtfyResult = "";

bool validTopic(const String &t) {
  if (t.length() < 1 || t.length() > 64) return false;
  for (unsigned int i = 0; i < t.length(); i++) {
    char c = t[i];
    if (!(isalnum((unsigned char)c) || c == '-' || c == '_')) return false;
  }
  return true;
}

bool sendNtfy(const String &title, const String &message, int priority) {
  if (apMode || cfg.ntfyTopic.length() == 0 || WiFi.status() != WL_CONNECTED) {
    lastNtfyResult = "non envoye (pas de sujet ou pas de Wi-Fi)";
    return false;
  }
  WiFiClientSecure client;
  client.setInsecure();  // contenu non sensible (un niveau) ; évite de gérer les certificats
  client.setHandshakeTimeout(6);
  HTTPClient http;
  http.setConnectTimeout(4000);
  http.setTimeout(4000);
  if (!http.begin(client, "https://ntfy.sh/")) { lastNtfyResult = "connexion impossible"; return false; }
  http.addHeader("Content-Type", "application/json");
  String body = "{\"topic\":\"" + cfg.ntfyTopic + "\",\"title\":\"" + jsonEscape(title) +
                "\",\"message\":\"" + jsonEscape(message) + "\",\"priority\":" + String(priority) +
                ",\"tags\":[\"warning\"]}";
  int code = http.POST(body);
  http.end();
  lastNtfyResult = "HTTP " + String(code);
  Serial.println("ntfy : " + lastNtfyResult);
  return code >= 200 && code < 300;
}

int percentFromDistance(float d);

void checkRemoteAlert() {
  int p = percentFromDistance(lastDistance);
  if (p < 0 || cfg.ntfyTopic.length() == 0) return;
  if (p <= cfg.alertPct) {
    if (lowSince == 0) lowSince = millis();
  } else {
    lowSince = 0;
  }
  bool settled = millis() - settingsChangedAt > REMOTE_DELAY_MS;
  if (lowSince != 0 && millis() - lowSince > REMOTE_DELAY_MS && settled && !remoteNotified) {
    remoteNotified = true;
    remotePending = true;
  } else if (p > cfg.alertPct + 3 && remoteNotified) {
    remoteNotified = false;  // niveau remonté : l'alerte est réarmée
    remotePending = false;
  }
  if (remotePending && p > cfg.alertPct) remotePending = false;  // plus en alerte : rien à envoyer
  if (remotePending && (lastRemoteTry == 0 || millis() - lastRemoteTry > 60000UL)) {
    lastRemoteTry = millis();
    if (sendNtfy("Niveau bas : " + cfg.name,
                 "Il reste " + String(p) + " % (seuil d'alerte : " + String(cfg.alertPct) + " %)", 5))
      remotePending = false;
  }
}

bool ledIsOn() {
  if (cfg.ledMode == 1) return true;
  if (cfg.ledMode == 2) return inAlert();
  return false;
}

void applyLed() {
  bool on = ledIsOn();
  if (cfg.ledInvert) on = !on;
  digitalWrite(PIN_LED_EXT, on ? HIGH : LOW);
  digitalWrite(PIN_LED_BOARD, on ? LED_BOARD_ON : !LED_BOARD_ON);
}

// ----------------------------------------------------------------- JSON
String infoJson() {
  String s = "{";
  s += "\"id\":\"" + deviceId + "\",";
  s += "\"name\":\"" + jsonEscape(cfg.name) + "\",";
  s += "\"mode\":\"" + String(apMode ? "setup" : "normal") + "\",";
  s += "\"ssid\":\"" + jsonEscape(cfg.ssid) + "\",";
  s += "\"empty_cm\":" + String(cfg.emptyCm, 1) + ",";
  s += "\"full_cm\":" + String(cfg.fullCm, 1) + ",";
  s += "\"alert_pct\":" + String(cfg.alertPct) + ",";
  s += "\"ntfy_topic\":\"" + cfg.ntfyTopic + "\",";
  s += "\"ntfy_last\":\"" + jsonEscape(lastNtfyResult) + "\",";
  s += "\"led_mode\":" + String(cfg.ledMode) + ",";
  s += "\"ip\":\"" + (apMode ? WiFi.softAPIP().toString() : WiFi.localIP().toString()) + "\",";
  s += "\"board\":\"esp32c3\",";
  s += "\"version\":\"" FW_VERSION "\"";
  s += "}";
  return s;
}

String levelJson() {
  int p = percentFromDistance(lastDistance);
  String s = "{";
  s += "\"id\":\"" + deviceId + "\",";
  s += "\"name\":\"" + jsonEscape(cfg.name) + "\",";
  s += "\"ok\":" + String(lastDistance > 0 ? "true" : "false") + ",";
  s += "\"distance_cm\":" + String(lastDistance, 1) + ",";
  s += "\"percent\":" + String(p) + ",";
  s += "\"empty_cm\":" + String(cfg.emptyCm, 1) + ",";
  s += "\"full_cm\":" + String(cfg.fullCm, 1) + ",";
  s += "\"alert_pct\":" + String(cfg.alertPct) + ",";
  s += "\"alert\":" + String(inAlert() ? "true" : "false") + ",";
  s += "\"led_mode\":" + String(cfg.ledMode) + ",";
  s += "\"led_on\":" + String(ledIsOn() ? "true" : "false") + ",";
  s += "\"led_invert\":" + String(cfg.ledInvert ? "true" : "false") + ",";
  s += "\"echo_us\":" + String(lastEchoUs) + ",";
  s += "\"echo_state\":" + String(lastEchoState) + ",";
  s += "\"rssi\":" + String(apMode ? 0 : WiFi.RSSI());
  s += "}";
  return s;
}

void doScan() {
  int n = WiFi.scanNetworks(false, false);
  String s = "[";
  int count = 0;
  for (int i = 0; i < n && count < 25; i++) {
    String ssid = WiFi.SSID(i);
    if (ssid.length() == 0) continue;
    bool dup = false;
    for (int j = 0; j < i; j++) if (WiFi.SSID(j) == ssid) { dup = true; break; }
    if (dup) continue;
    if (count++) s += ",";
    s += "{\"ssid\":\"" + jsonEscape(ssid) + "\",\"rssi\":" + String(WiFi.RSSI(i)) +
         ",\"open\":" + String(WiFi.encryptionType(i) == WIFI_AUTH_OPEN ? "true" : "false") + "}";
  }
  s += "]";
  WiFi.scanDelete();
  scanCache = s;
}

// ----------------------------------------------------------------- Pages web
const char PAGE_SETUP[] = R"HTML(<!DOCTYPE html><html lang="fr"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Configuration capteur</title>
<style>body{font-family:sans-serif;max-width:480px;margin:auto;padding:16px;background:#f4f6f8}
h1{font-size:1.3em}label{display:block;margin-top:12px;font-weight:bold}
input,select{width:100%;padding:10px;font-size:1em;box-sizing:border-box;margin-top:4px}
button{margin-top:18px;width:100%;padding:14px;font-size:1.1em;background:#1565c0;color:#fff;border:0;border-radius:6px}
.small{color:#555;font-size:.85em}</style></head><body>
<h1>Configuration du capteur de niveau</h1>
<p class="small">Conseil : utilisez plutôt l'appli Android « Niveau Contenant ».</p>
<form method="POST" action="/api/wifi">
<label>Réseau Wi-Fi</label><select id="list" onchange="document.getElementById('ssid').value=this.value"><option value="">Recherche...</option></select>
<input id="ssid" name="ssid" placeholder="Nom du Wi-Fi (SSID)" required>
<label>Mot de passe Wi-Fi</label><input name="pass" type="password" placeholder="Mot de passe">
<label>Nom du contenant</label><input name="name" value="Mon contenant" maxlength="31">
<label>Distance capteur → fond (vide), en cm</label><input name="empty_cm" type="number" step="0.5" value="100">
<label>Distance capteur → surface quand plein, en cm</label><input name="full_cm" type="number" step="0.5" value="20">
<label>Seuil d'alerte (%)</label><input name="alert_pct" type="number" min="0" max="100" value="20">
<button type="submit">Enregistrer et connecter</button></form>
<script>fetch('/api/scan').then(r=>r.json()).then(l=>{var s=document.getElementById('list');s.innerHTML='<option value="">-- choisir --</option>';
l.forEach(n=>{var o=document.createElement('option');o.value=n.ssid;o.textContent=n.ssid+' ('+n.rssi+' dBm)';s.appendChild(o);});});</script>
</body></html>)HTML";

const char PAGE_LEVEL[] = R"HTML(<!DOCTYPE html><html lang="fr"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Niveau</title>
<style>body{font-family:sans-serif;text-align:center;background:#f4f6f8;padding:16px}
.tank{width:140px;height:220px;border:4px solid #333;border-radius:10px;margin:20px auto;position:relative;overflow:hidden;background:#fff}
.fill{position:absolute;bottom:0;width:100%;background:#43a047;transition:height .6s}
.p{font-size:3em;font-weight:bold}</style></head><body>
<h2 id="n">...</h2><div class="tank"><div class="fill" id="f" style="height:0"></div></div>
<div class="p" id="p">--</div><div id="d"></div>
<script>function u(){fetch('/api/level').then(r=>r.json()).then(j=>{document.getElementById('n').textContent=j.name;
if(j.ok){document.getElementById('p').textContent=j.percent+' %';var f=document.getElementById('f');f.style.height=j.percent+'%';
f.style.background=j.alert?'#e53935':'#43a047';document.getElementById('d').textContent='Distance : '+j.distance_cm+' cm · alerte sous '+j.alert_pct+' %';}
else{document.getElementById('p').textContent='?';document.getElementById('d').textContent='Pas d\'écho : vérifiez le capteur';}});}
u();setInterval(u,5000);</script></body></html>)HTML";

// ----------------------------------------------------------------- Handlers
void sendJson(int code, const String &body) {
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.sendHeader("Cache-Control", "no-store");
  server.send(code, "application/json", body);
}

void handleInfo() { sendJson(200, infoJson()); }
void handleLevel() { sendJson(200, levelJson()); }

bool readSettingsArgs(String &err) {
  if (server.hasArg("name") && server.arg("name").length() > 0) {
    String n = server.arg("name");
    if (n.length() > 31) n = n.substring(0, 31);
    cfg.name = n;
  }
  float e = cfg.emptyCm, f = cfg.fullCm;
  if (server.hasArg("empty_cm") && server.arg("empty_cm").length() > 0) e = server.arg("empty_cm").toFloat();
  if (server.hasArg("full_cm") && server.arg("full_cm").length() > 0) f = server.arg("full_cm").toFloat();
  if (!(e > 0) || e > 450) { err = "distance vide invalide (1 a 450 cm)"; return false; }
  if (!(f >= 0) || f >= e) { err = "la distance plein doit etre plus petite que la distance vide"; return false; }
  if (server.hasArg("alert_pct") && server.arg("alert_pct").length() > 0) {
    int a = server.arg("alert_pct").toInt();
    if (a < 0 || a > 100) { err = "seuil d'alerte invalide (0 a 100)"; return false; }
    cfg.alertPct = a;
  }
  if (server.hasArg("ntfy_topic")) {
    String t = server.arg("ntfy_topic");
    t.trim();
    if (t.length() > 0 && !validTopic(t)) { err = "sujet ntfy invalide (lettres, chiffres, - et _)"; return false; }
    cfg.ntfyTopic = t;
    remoteNotified = false;
    remotePending = false;
  }
  if (server.hasArg("led_invert") && server.arg("led_invert").length() > 0)
    cfg.ledInvert = server.arg("led_invert") == "1";
  cfg.emptyCm = e;
  cfg.fullCm = f;
  return true;
}

void handleSettings() {
  String err;
  if (!readSettingsArgs(err)) { sendJson(400, "{\"ok\":false,\"error\":\"" + err + "\"}"); return; }
  saveConfig();
  settingsChangedAt = millis();
  applyLed();
  sendJson(200, "{\"ok\":true}");
}

void handleNtfyTest() {
  int p = percentFromDistance(lastDistance);
  bool ok = sendNtfy("Test : " + cfg.name,
                     "Les alertes fonctionnent. Niveau actuel : " + (p >= 0 ? String(p) + " %" : String("inconnu")), 3);
  sendJson(ok ? 200 : 502, "{\"ok\":" + String(ok ? "true" : "false") + ",\"result\":\"" + jsonEscape(lastNtfyResult) + "\"}");
}

void handleLed() {
  int m = server.arg("mode").toInt();
  if (!server.hasArg("mode") || m < 0 || m > 2) { sendJson(400, "{\"ok\":false,\"error\":\"mode invalide\"}"); return; }
  cfg.ledMode = m;
  saveConfig();
  applyLed();
  sendJson(200, levelJson());
}

void handleReset() {
  cfg.ssid = "";
  cfg.pass = "";
  saveConfig();
  sendJson(200, "{\"ok\":true,\"message\":\"Wi-Fi efface, redemarrage en mode configuration\"}");
  scheduleReboot(1500);
}

void handleWifi() {
  String ssid = server.arg("ssid");
  ssid.trim();
  if (ssid.length() == 0 || ssid.length() > 32) { sendJson(400, "{\"ok\":false,\"error\":\"nom de Wi-Fi invalide\"}"); return; }
  if (server.arg("pass").length() > 64) { sendJson(400, "{\"ok\":false,\"error\":\"mot de passe trop long\"}"); return; }
  String err;
  if (!readSettingsArgs(err)) { sendJson(400, "{\"ok\":false,\"error\":\"" + err + "\"}"); return; }
  cfg.ssid = ssid;
  cfg.pass = server.arg("pass");
  saveConfig();
  if (server.hasArg("app")) {
    sendJson(200, "{\"ok\":true,\"id\":\"" + deviceId + "\"}");
  } else {
    server.send(200, "text/html; charset=utf-8",
      "<!DOCTYPE html><html><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'></head>"
      "<body style='font-family:sans-serif;padding:20px'><h2>Enregistré !</h2><p>Le capteur redémarre et rejoint <b>" + jsonEscape(ssid) +
      "</b>.</p><p>Reconnectez votre téléphone à votre Wi-Fi habituel puis ouvrez l'appli.</p></body></html>");
  }
  scheduleReboot(2000);
}

void handleScan() {
  if (server.hasArg("refresh")) doScan();
  sendJson(200, scanCache);
}

void handleNotFound() {
  if (apMode) {
    server.sendHeader("Location", "http://192.168.4.1/", true);
    server.send(302, "text/plain", "");
  } else {
    server.send(404, "text/plain", "Not found");
  }
}

void registerCommonRoutes() {
  server.on("/api/info", HTTP_GET, handleInfo);
  server.on("/api/level", HTTP_GET, handleLevel);
  server.on("/api/led", HTTP_POST, handleLed);
  server.on("/api/settings", HTTP_POST, handleSettings);
  server.onNotFound(handleNotFound);
}

// ----------------------------------------------------------------- Modes
void startSetupMode() {
  apMode = true;
  WiFi.disconnect(true);
  delay(100);
  WiFi.mode(WIFI_AP_STA);
  // Les ESP32-C3 Super Mini ont souvent une antenne faible : puissance réduite = Wi-Fi plus stable
  WiFi.setTxPower(WIFI_POWER_8_5dBm);
  doScan();
  String suffix = deviceId.substring(7);
  suffix.toUpperCase();
  String apName = "Niveau-" + suffix;
  IPAddress ip(192, 168, 4, 1);
  WiFi.softAPConfig(ip, ip, IPAddress(255, 255, 255, 0));
  WiFi.softAP(apName.c_str(), AP_PASSWORD);
  dns.start(53, "*", ip);
  apStartedAt = millis();

  server.on("/", HTTP_GET, []() { server.send(200, "text/html; charset=utf-8", PAGE_SETUP); });
  server.on("/api/scan", HTTP_GET, handleScan);
  server.on("/api/wifi", HTTP_POST, handleWifi);
  registerCommonRoutes();
  server.begin();
  Serial.println("Mode configuration : " + apName + " / " AP_PASSWORD " -> http://192.168.4.1");
}

bool connectStation() {
  WiFi.mode(WIFI_STA);
  WiFi.setHostname(deviceId.c_str());
  WiFi.setTxPower(WIFI_POWER_8_5dBm);
  WiFi.begin(cfg.ssid.c_str(), cfg.pass.c_str());
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < STA_TIMEOUT_MS) {
    delay(250);
    Serial.print('.');
  }
  Serial.println();
  return WiFi.status() == WL_CONNECTED;
}

void startNormalMode() {
  apMode = false;
  WiFi.setAutoReconnect(true);
  // Pas de mise en veille du Wi-Fi : le capteur répond tout de suite et décroche moins
  WiFi.setSleep(false);
  // Connexion faite à puissance réduite (fiable sur ce modèle), puis un peu plus de
  // puissance pour tenir la liaison quand le signal est faible
  WiFi.setTxPower(WIFI_POWER_11dBm);
  if (MDNS.begin(deviceId.c_str())) {
    MDNS.addService("niveau", "tcp", 80);
    MDNS.addServiceTxt("niveau", "tcp", "id", deviceId);
    MDNS.addServiceTxt("niveau", "tcp", "name", cfg.name);
  }
  server.on("/", HTTP_GET, []() { server.send(200, "text/html; charset=utf-8", PAGE_LEVEL); });
  server.on("/api/reset", HTTP_POST, handleReset);
  server.on("/api/ntfy_test", HTTP_POST, handleNtfyTest);
  registerCommonRoutes();
  server.begin();
  Serial.println("Connecte : http://" + WiFi.localIP().toString() + "  (http://" + deviceId + ".local)");
}

// ----------------------------------------------------------------- Bouton BOOT
void checkButton() {
  static unsigned long pressedSince = 0;
  if (digitalRead(PIN_BUTTON) == LOW) {
    if (pressedSince == 0) pressedSince = millis();
    else if (millis() - pressedSince > 5000) {
      Serial.println("Bouton : effacement du Wi-Fi");
      cfg.ssid = "";
      cfg.pass = "";
      saveConfig();
      // clignote pour confirmer
      for (int i = 0; i < 6; i++) { digitalWrite(PIN_LED_BOARD, i % 2); delay(150); }
      ESP.restart();
    }
  } else {
    pressedSince = 0;
  }
}

// ----------------------------------------------------------------- Setup / loop
void setup() {
  Serial.begin(115200);
  delay(300);
  pinMode(PIN_TRIG, OUTPUT);
  digitalWrite(PIN_TRIG, LOW);
  pinMode(PIN_ECHO, INPUT);
  pinMode(PIN_LED_EXT, OUTPUT);
  pinMode(PIN_LED_BOARD, OUTPUT);
  pinMode(PIN_BUTTON, INPUT_PULLUP);
  digitalWrite(PIN_LED_EXT, LOW);
  digitalWrite(PIN_LED_BOARD, !LED_BOARD_ON);

  uint64_t mac = ESP.getEfuseMac();
  char buf[16];
  snprintf(buf, sizeof(buf), "niveau-%04x", (unsigned int)((mac >> 32) & 0xFFFF));
  deviceId = buf;

  Serial.println();
  Serial.println("NiveauESP32C3 " FW_VERSION " - " + deviceId);
  loadConfig();
  WiFi.persistent(false);

  if (cfg.ssid.length() > 0 && connectStation()) startNormalMode();
  else startSetupMode();

  lastDistance = measureCm();
  lastMeasure = millis();
  applyLed();
}

// Surveille le Wi-Fi : se reconnecte vite après une coupure, redémarre si ça ne revient pas
void checkWifi() {
  static unsigned long lostSince = 0, lastTry = 0;
  if (apMode) return;
  if (WiFi.status() == WL_CONNECTED) {
    if (lostSince != 0) {
      Serial.println("Wi-Fi revenu : " + WiFi.localIP().toString());
      WiFi.setTxPower(WIFI_POWER_11dBm);
      MDNS.end();
      if (MDNS.begin(deviceId.c_str())) {
        MDNS.addService("niveau", "tcp", 80);
        MDNS.addServiceTxt("niveau", "tcp", "id", deviceId);
        MDNS.addServiceTxt("niveau", "tcp", "name", cfg.name);
      }
    }
    lostSince = 0;
    return;
  }
  if (lostSince == 0) { lostSince = millis(); lastTry = millis(); Serial.println("Wi-Fi perdu"); }
  if (millis() - lastTry > 15000UL) {
    lastTry = millis();
    WiFi.setTxPower(WIFI_POWER_8_5dBm);
    WiFi.disconnect();
    WiFi.begin(cfg.ssid.c_str(), cfg.pass.c_str());
  }
  if (millis() - lostSince > 120000UL) ESP.restart();
}

void loop() {
  server.handleClient();
  checkWifi();
  if (apMode) {
    dns.processNextRequest();
    if (cfg.ssid.length() > 0 && millis() - apStartedAt > AP_RETRY_MS && WiFi.softAPgetStationNum() == 0) {
      Serial.println("Nouvel essai de connexion au Wi-Fi...");
      ESP.restart();
    }
  }

  if (millis() - lastMeasure > MEASURE_EVERY) {
    lastDistance = measureCm();
    lastMeasure = millis();
    applyLed();
    if (!apMode) checkRemoteAlert();
  }

  checkButton();

  if (rebootPending && (long)(millis() - rebootAt) >= 0) {
    delay(100);
    ESP.restart();
  }
}
