/*
  Pont Precor C846i -> Zwift, version 2 (ESP32)
  ---------------------------------------------
  - Pilote la console en CSAFE (maître) : la met en IN_USE automatiquement.
  - Lit la cadence (0xA5), le niveau (0xA9) et le temps (0xA0).
  - Calcule les watts à partir du niveau et des RPM (table de calibration ci-dessous),
    parce que la valeur 0xB4 de la console n'est pas en watts.
  - Se présente à Zwift comme home-trainer intelligent (Bluetooth FTMS, Indoor Bike) :
      * mode parcours : la pente de la route devient un niveau de résistance (SETGEAR 0x29)
      * mode ERG : le niveau est choisi pour tenir la puissance demandée à votre cadence
  - Page de suivi par Wi-Fi : réseau « Precor-Pont » (mot de passe precor1234), http://192.168.4.1
  - Wi-Fi maison (facultatif) : entrez son nom et son mot de passe au bas de la page de suivi.
    L'ESP32 s'y connecte ensuite à chaque démarrage. Depuis n'importe quel appareil de la maison :
    http://precor-pont.local (ou l'adresse IP affichée sur la page). Le réseau « Precor-Pont »
    reste disponible en secours.

  Branchement : GPIO16 (RX2) et GPIO17 (TX2) vers le MAX3232, + 3V3 et GND.
  Avec votre module : RX2 -> RXD et TX2 -> TXD (si la console reste MUETTE, inversez-les).
  Côté console : RJ45 4 -> DB9 3, RJ45 3 -> DB9 2, RJ45 7 -> DB9 5, RJ45 5 non branché.
  Alimentation : USB (chargeur ou batterie).

  Bibliothèque : NimBLE-Arduino 2.x (h2zero).
  Carte : ESP32 Dev Module.
  IMPORTANT pour la mise à jour sans fil :
    Outils -> Partition Scheme -> « Minimal SPIFFS (1.9MB APP with OTA) ».
    (Ne pas choisir « Huge APP » : ce schéma n'a pas de place pour les mises à jour sans fil.)

  Mise à jour sans fil (une fois cette version installée par USB) :
    Méthode A, navigateur : Croquis -> Exporter les binaires compilés, puis, connecté au Wi-Fi
      « Precor-Pont », ouvrez http://192.168.4.1/update et envoyez le fichier .bin
      (celui SANS « bootloader », « partitions » ni « merged » dans son nom).
    Méthode B, IDE : connecté au Wi-Fi « Precor-Pont », choisissez le port réseau
      « precor-pont » dans Outils -> Port, puis téléversez. Mot de passe : precor1234.

  Utilisation :
    1. Branchez l'ESP32 AVANT de pédaler.
    2. Pédalez sans toucher la console : le pont la met en IN_USE tout seul.
    3. Dans Zwift : appairez « Precor C846i » pour Power Source, Cadence et Controllable.
*/

#include <Arduino.h>
#include <NimBLEDevice.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <ArduinoOTA.h>
#include <Update.h>
#include <ESPmDNS.h>
#include <stdarg.h>
#include <math.h>

// ================= Réglages =================
#define RX_PIN 16
#define TX_PIN 17
const char* DEVICE_NAME = "Precor C846i";
const char* AP_SSID = "Precor-Pont";
const char* AP_PASS = "precor1234";

const int LEVEL_MIN = 1;
const int LEVEL_MAX = 25;
const uint32_t POLL_MS = 500;           // interrogation de la console
const uint32_t NOTIFY_MS = 1000;        // envoi à Zwift
const uint32_t GEAR_MIN_INTERVAL = 1500; // délai minimal entre deux changements de niveau

// ================= Calibration =================
// Tirée de vos vidéos de la console (≈ 200 lectures, niveaux 1 à 25, 40 à 88 RPM).
// Pour chaque niveau mesuré : watts affichés à 60 et à 80 RPM.
// Entre les deux (et au-delà), la puissance suit une loi W = W60 x (rpm/60)^n,
// où n est calculé à partir de ces deux valeurs. Les niveaux intermédiaires sont interpolés.
struct CalLevel { uint8_t level; float w60; float w80; };
const CalLevel CAL[] = {
  { 1,  30,  41},
  { 3,  56,  82},
  { 5,  64, 116},
  { 8,  82, 137},
  {10, 102, 161},
  {13, 131, 225},
  {15, 157, 237},
  {18, 190, 294},
  {20, 221, 338},
  {23, 251, 400},
  {25, 287, 467},
};
const int NCAL = sizeof(CAL) / sizeof(CAL[0]);

float wattsAt(const CalLevel& c, float rpm) {
  float n = logf(c.w80 / c.w60) / logf(80.0f / 60.0f);
  return c.w60 * powf(rpm / 60.0f, n);
}

// Puissance estimée pour un niveau et une cadence donnés.
float estimateWatts(float level, float rpm) {
  if (rpm < 5) return 0;
  if (level <= CAL[0].level) return wattsAt(CAL[0], rpm);
  for (int i = 1; i < NCAL; i++) {
    if (level <= CAL[i].level) {
      float t = (level - CAL[i - 1].level) / float(CAL[i].level - CAL[i - 1].level);
      float a = wattsAt(CAL[i - 1], rpm), b = wattsAt(CAL[i], rpm);
      return a + t * (b - a);
    }
  }
  return wattsAt(CAL[NCAL - 1], rpm);
}

// Niveau qui donne la puissance cible à la cadence actuelle (mode ERG).
int levelForPower(float targetW, float rpm) {
  if (rpm < 20) rpm = 20;
  int best = LEVEL_MIN;
  float bestErr = 1e9;
  for (int l = LEVEL_MIN; l <= LEVEL_MAX; l++) {
    float err = fabsf(estimateWatts(l, rpm) - targetW);
    if (err < bestErr) { bestErr = err; best = l; }
  }
  return best;
}

// ================= Journal + Wi-Fi =================
String logBuf;
void logLine(const char* fmt, ...) {
  char line[256];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(line, sizeof(line), fmt, ap);
  va_end(ap);
  char stamp[16];
  snprintf(stamp, sizeof(stamp), "[%6.1f] ", millis() / 1000.0);
  logBuf += stamp; logBuf += line; logBuf += '\n';
  Serial.print(stamp); Serial.println(line);
  if (logBuf.length() > 16000) logBuf = logBuf.substring(logBuf.indexOf('\n', 4000) + 1);
}

WebServer server(80);
Preferences prefs;

// Réglages du mode parcours, modifiables depuis la page web et gardés en mémoire
float flatLevel = 5;       // niveau sur le plat (pente 0 %)
float levelsPerPct = 1.5;  // niveaux ajoutés par % de pente

// ================= État partagé =================
volatile int consoleState = -1;   // -1 = muette
volatile int cadence = 0;         // RPM
volatile int consoleLevel = 1;    // niveau relu
volatile uint32_t workSeconds = 0;
volatile float powerW = 0;

enum Mode { MODE_NONE, MODE_SIM, MODE_ERG, MODE_RES };
volatile Mode mode = MODE_NONE;
volatile float simGradePct = 0;
volatile float ergTargetW = 0;
volatile int resTargetLevel = 0;
int targetLevel = 0;              // niveau voulu (0 = on ne touche pas)
int lastSentLevel = 0;
uint32_t lastGearMs = 0;

// ================= CSAFE =================
HardwareSerial CSAFE(2);

void csafeSend(const uint8_t* cmds, size_t n) {
  uint8_t buf[64];
  size_t k = 0;
  uint8_t cs = 0;
  auto put = [&](uint8_t b) {
    if (b >= 0xF0 && b <= 0xF3) { buf[k++] = 0xF3; buf[k++] = b - 0xF0; }
    else buf[k++] = b;
  };
  buf[k++] = 0xF1;
  for (size_t i = 0; i < n; i++) { cs ^= cmds[i]; put(cmds[i]); }
  put(cs);
  buf[k++] = 0xF2;
  while (CSAFE.available()) CSAFE.read();
  CSAFE.write(buf, k);
}

int csafeRead(uint8_t* out, size_t maxLen, uint32_t timeoutMs) {
  uint32_t t0 = millis();
  bool inFrame = false, esc = false;
  size_t n = 0;
  while (millis() - t0 < timeoutMs) {
    if (!CSAFE.available()) { delay(1); continue; }
    uint8_t b = CSAFE.read();
    if (b == 0xF1) { inFrame = true; n = 0; esc = false; continue; }
    if (!inFrame) continue;
    if (b == 0xF2) {
      if (n < 2) return -1;
      uint8_t cs = 0;
      for (size_t i = 0; i < n - 1; i++) cs ^= out[i];
      if (cs != out[n - 1]) return -2;
      return (int)(n - 1);
    }
    if (esc) { b += 0xF0; esc = false; }
    else if (b == 0xF3) { esc = true; continue; }
    if (n < maxLen) out[n++] = b;
  }
  return -3;
}

int csafeExchange(const uint8_t* cmds, size_t n, uint8_t* resp, size_t maxLen) {
  csafeSend(cmds, n);
  int r = csafeRead(resp, maxLen, 250);
  delay(30);   // laisse respirer la console entre deux trames
  return r;
}

const char* stateName(int s) {
  switch (s) {
    case -1: return "MUETTE"; case 1: return "READY"; case 2: return "IDLE"; case 3: return "HAVEID";
    case 5: return "IN_USE"; case 6: return "PAUSED"; case 7: return "FINISHED";
    case 8: return "MANUAL"; case 9: return "OFFLINE"; default: return "?";
  }
}

void pollConsole() {
  uint8_t r[64];
  const uint8_t q[] = {0xA0, 0xA5, 0xA9};
  int n = csafeExchange(q, sizeof(q), r, sizeof(r));
  int st = n > 0 ? (r[0] & 0x0F) : -1;

  if (st != consoleState) {
    logLine("Console : %s -> %s", stateName(consoleState), stateName(st));
    if (st == 8 || st == 9) logLine("Mode manuel : la resistance ne peut pas etre pilotee. Arretez, attendez l'extinction et repedalez sans toucher la console.");
    consoleState = st;
    lastSentLevel = 0;   // force un nouvel envoi du niveau
  }
  if (st < 0) { cadence = 0; powerW = 0; return; }

  // Mise en route automatique de la séance : même séquence et mêmes délais que la sonde,
  // qui a fait passer la console en IN_USE (GOIDLE, pause, GOHAVEID, pause, GOINUSE).
  if (st == 1 || st == 2) {
    static uint32_t lastStartMs = 0;
    if (millis() - lastStartMs < 2000) return;   // une tentative toutes les 2 s au plus
    lastStartMs = millis();
    const uint8_t seq[] = {0x82, 0x83, 0x85};
    const char* names[] = {"GOIDLE", "GOHAVEID", "GOINUSE"};
    char line[160];
    int k = snprintf(line, sizeof(line), "Mise en route :");
    for (int i = 0; i < 3; i++) {
      int n2 = csafeExchange(&seq[i], 1, r, sizeof(r));
      k += snprintf(line + k, sizeof(line) - k, " %s->%s", names[i], n2 > 0 ? stateName(r[0] & 0x0F) : "rien");
      delay(250);
    }
    logLine("%s", line);
    return;
  }

  for (int i = 1; i + 1 < n;) {
    uint8_t id = r[i], len = r[i + 1];
    if (i + 2 + len > n) break;
    const uint8_t* v = r + i + 2;
    if (id == 0xA0 && len >= 3) workSeconds = v[0] * 3600UL + v[1] * 60UL + v[2];
    if (id == 0xA5 && len >= 2) cadence = v[0] | (v[1] << 8);
    if (id == 0xA9 && len >= 1 && v[0] >= LEVEL_MIN && v[0] <= LEVEL_MAX) consoleLevel = v[0];
    i += 2 + len;
  }
  if (st != 5 && st != 8 && st != 9) cadence = 0;
  powerW = estimateWatts(consoleLevel, cadence);
}

// « Vitesses » : les flèches RESISTANCE de la console décalent le niveau demandé par Zwift.
// Le pont repère un changement fait à la main (niveau relu différent du dernier niveau envoyé
// et déjà confirmé) et le garde comme décalage, au lieu de l'annuler.
volatile int gearOffset = 0;
bool gearConfirmed = false;

void detectManualShift() {
  if (consoleState != 5 || lastSentLevel == 0) return;
  if (consoleLevel == lastSentLevel) { gearConfirmed = true; return; }
  if (!gearConfirmed || millis() - lastGearMs < 2500) return;
  if (mode != MODE_SIM && mode != MODE_RES) return;   // en ERG, c'est Zwift qui gère le niveau
  int delta = consoleLevel - lastSentLevel;
  gearOffset = constrain(gearOffset + delta, -(LEVEL_MAX - LEVEL_MIN), LEVEL_MAX - LEVEL_MIN);
  lastSentLevel = consoleLevel;
  logLine("Vitesse %+d (fleches console) : decalage total %+d", delta, (int)gearOffset);
}

void applyTarget() {
  if (consoleState != 5) return;   // seul IN_USE accepte SETGEAR
  detectManualShift();
  int want = 0;
  switch (mode) {
    case MODE_SIM: want = lroundf(flatLevel + simGradePct * levelsPerPct) + gearOffset; break;
    case MODE_ERG: want = cadence > 20 ? levelForPower(ergTargetW, cadence) : 0; break;
    case MODE_RES: want = resTargetLevel + gearOffset; break;
    default: break;
  }
  if (mode == MODE_NONE || (mode == MODE_ERG && want == 0)) return;
  want = constrain(want, LEVEL_MIN, LEVEL_MAX);
  targetLevel = want;
  if (want == lastSentLevel && want == consoleLevel) return;
  if (millis() - lastGearMs < GEAR_MIN_INTERVAL) return;
  // SETGEAR suivi de GETGEAR dans la même trame : c'est la forme qui a fonctionné avec la sonde
  // (la console ne répond pas toujours à une trame qui ne contient qu'une commande de réglage).
  uint8_t cmd[] = {0x29, 0x01, (uint8_t)want, 0xA9};
  uint8_t r[32];
  int n = csafeExchange(cmd, sizeof(cmd), r, sizeof(r));
  lastGearMs = millis();
  if (want != lastSentLevel) gearConfirmed = false;
  if (want != lastSentLevel) logLine("Niveau -> %d (%s)%s", want,
      mode == MODE_SIM ? "pente" : mode == MODE_ERG ? "ERG" : "resistance",
      n < 0 ? " : pas de reponse" : "");
  lastSentLevel = want;
}

// ================= Bluetooth FTMS =================
NimBLECharacteristic* bikeData = nullptr;
NimBLECharacteristic* controlPoint = nullptr;
NimBLECharacteristic* machineStatus = nullptr;
bool bleConnected = false;

class ServerCB : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer*, NimBLEConnInfo&) override {
    bleConnected = true;
    logLine("Zwift connecte");
  }
  void onDisconnect(NimBLEServer*, NimBLEConnInfo&, int) override {
    bleConnected = false;
    mode = MODE_NONE;
    logLine("Zwift deconnecte");
    NimBLEDevice::startAdvertising();
  }
};

void cpRespond(uint8_t op, uint8_t result) {
  uint8_t r[3] = {0x80, op, result};
  controlPoint->setValue(r, 3);
  controlPoint->indicate();
}

void statusNotify(const uint8_t* d, size_t n) {
  machineStatus->setValue(d, n);
  machineStatus->notify();
}

class ControlPointCB : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* c, NimBLEConnInfo&) override {
    NimBLEAttValue v = c->getValue();
    const uint8_t* d = v.data();
    size_t n = v.length();
    if (n < 1) return;
    uint8_t op = d[0];
    switch (op) {
      case 0x00:  // Request Control
      case 0x01:  // Reset
      case 0x07:  // Start / Resume
      case 0x08:  // Stop / Pause
        cpRespond(op, 0x01);
        break;
      case 0x04:  // Set Target Resistance Level (0.1)
        if (n >= 2) {
          resTargetLevel = constrain((int)lroundf(d[1] / 10.0f), LEVEL_MIN, LEVEL_MAX);
          mode = MODE_RES;
          cpRespond(op, 0x01);
          uint8_t s[] = {0x07, d[1]};
          statusNotify(s, 2);
        } else cpRespond(op, 0x03);
        break;
      case 0x05:  // Set Target Power (W)
        if (n >= 3) {
          ergTargetW = (int16_t)(d[1] | (d[2] << 8));
          mode = MODE_ERG;
          cpRespond(op, 0x01);
          uint8_t s[] = {0x08, d[1], d[2]};
          statusNotify(s, 3);
        } else cpRespond(op, 0x03);
        break;
      case 0x11:  // Set Indoor Bike Simulation Parameters
        if (n >= 7) {
          simGradePct = (int16_t)(d[3] | (d[4] << 8)) / 100.0f;
          mode = MODE_SIM;
          cpRespond(op, 0x01);
          uint8_t s[8] = {0x12};
          memcpy(s + 1, d + 1, 6);
          statusNotify(s, 7);
        } else cpRespond(op, 0x03);
        break;
      default:
        cpRespond(op, 0x02);  // non supporté
    }
  }
};

void setupBle() {
  NimBLEDevice::init(DEVICE_NAME);
  NimBLEServer* server = NimBLEDevice::createServer();
  server->setCallbacks(new ServerCB());

  NimBLEService* ftms = server->createService("1826");

  // Fitness Machine Feature : cadence, niveau de résistance, puissance ;
  // cibles : résistance, puissance, simulation.
  NimBLECharacteristic* feat = ftms->createCharacteristic("2ACC", NIMBLE_PROPERTY::READ);
  uint32_t mf = (1 << 1) | (1 << 7) | (1 << 14);
  uint32_t tf = (1 << 2) | (1 << 3) | (1 << 13);
  uint8_t fv[8] = {
    (uint8_t)mf, (uint8_t)(mf >> 8), (uint8_t)(mf >> 16), (uint8_t)(mf >> 24),
    (uint8_t)tf, (uint8_t)(tf >> 8), (uint8_t)(tf >> 16), (uint8_t)(tf >> 24)};
  feat->setValue(fv, 8);

  bikeData = ftms->createCharacteristic("2AD2", NIMBLE_PROPERTY::NOTIFY);

  NimBLECharacteristic* resRange = ftms->createCharacteristic("2AD6", NIMBLE_PROPERTY::READ);
  int16_t rmin = LEVEL_MIN * 10, rmax = LEVEL_MAX * 10;
  uint16_t rinc = 10;
  uint8_t rr[6] = {(uint8_t)rmin, (uint8_t)(rmin >> 8), (uint8_t)rmax, (uint8_t)(rmax >> 8),
                   (uint8_t)rinc, (uint8_t)(rinc >> 8)};
  resRange->setValue(rr, 6);

  NimBLECharacteristic* pwRange = ftms->createCharacteristic("2AD8", NIMBLE_PROPERTY::READ);
  int16_t pmin = 20, pmax = 500;
  uint16_t pinc = 1;
  uint8_t pr[6] = {(uint8_t)pmin, (uint8_t)(pmin >> 8), (uint8_t)pmax, (uint8_t)(pmax >> 8),
                   (uint8_t)pinc, (uint8_t)(pinc >> 8)};
  pwRange->setValue(pr, 6);

  controlPoint = ftms->createCharacteristic("2AD9", NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::INDICATE);
  controlPoint->setCallbacks(new ControlPointCB());

  machineStatus = ftms->createCharacteristic("2ADA", NIMBLE_PROPERTY::NOTIFY);

  ftms->start();

  NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
  adv->addServiceUUID("1826");
  const uint8_t sd[3] = {0x01, 0x20, 0x00};   // machine disponible, type « vélo d'intérieur »
  adv->setServiceData(NimBLEUUID("1826"), std::string((const char*)sd, 3));
  adv->setName(DEVICE_NAME);
  adv->start();
  logLine("Bluetooth : annonce lancee (%s)", DEVICE_NAME);
}

void notifyZwift() {
  uint16_t flags = (1 << 2) | (1 << 5) | (1 << 6);  // cadence, résistance, puissance (+ vitesse)
  uint16_t speed = (uint16_t)(cadence * 0.35f * 100);  // vitesse indicative, km/h x100
  uint16_t cad = (uint16_t)(cadence * 2);              // résolution 0,5 RPM
  int16_t res = consoleLevel * 10;
  int16_t pw = (int16_t)lroundf(powerW);
  uint8_t p[10] = {
    (uint8_t)flags, (uint8_t)(flags >> 8),
    (uint8_t)speed, (uint8_t)(speed >> 8),
    (uint8_t)cad, (uint8_t)(cad >> 8),
    (uint8_t)res, (uint8_t)(res >> 8),
    (uint8_t)pw, (uint8_t)(pw >> 8)};
  bikeData->setValue(p, sizeof(p));
  bikeData->notify();
}

// ================= Page web =================
const char PAGE[] PROGMEM = R"HTML(<!DOCTYPE html>
<html lang="fr"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Pont Precor</title>
<style>
body{font-family:-apple-system,system-ui,sans-serif;margin:0;padding:12px;background:#111;color:#eee}
.grid{display:grid;grid-template-columns:1fr 1fr;gap:8px;margin-bottom:10px}
.card{background:#222;border-radius:8px;padding:10px}
.v{font-size:28px;font-weight:600}.l{font-size:12px;color:#aaa}
.row{display:flex;gap:8px;margin-bottom:8px}
input{flex:1;padding:12px;font-size:16px;border-radius:8px;border:1px solid #555;background:#222;color:#eee}
button{flex:1;padding:12px;font-size:16px;border:0;border-radius:8px;background:#2b6cb0;color:#fff}
pre{background:#000;padding:8px;border-radius:8px;font-size:11px;white-space:pre-wrap;height:35vh;overflow:auto}
</style></head><body>
<div class="grid">
<div class="card"><div class="v" id="pw">-</div><div class="l">watts (calcul)</div></div>
<div class="card"><div class="v" id="cad">-</div><div class="l">RPM</div></div>
<div class="card"><div class="v" id="lvl">-</div><div class="l">niveau console / voulu (vitesse <span id="off">0</span>)</div></div>
<div class="card"><div class="v" id="mode">-</div><div class="l">mode Zwift</div></div>
<div class="card"><div class="v" id="st">-</div><div class="l">console</div></div>
<div class="card"><div class="v" id="ble">-</div><div class="l">Zwift</div></div>
</div>
<div class="card" style="margin-bottom:10px"><div class="v" id="net" style="font-size:18px">-</div><div class="l">Wi-Fi maison</div></div>
<div class="row"><input id="flat" type="number" step="1" placeholder="Niveau sur le plat"><input id="slope" type="number" step="0.1" placeholder="Niveaux par %"></div>
<div class="row"><button onclick="save()">Enregistrer les reglages pente</button></div>
<div class="row"><button onclick="fetch('/shift?d=-1')">Vitesse -</button><button onclick="fetch('/shift?d=0')" style="background:#555">Vitesse 0</button><button onclick="fetch('/shift?d=1')">Vitesse +</button></div>
<div class="row"><button onclick="location.href='/update'" style="background:#555">Mise a jour du programme</button></div>
<div class="row"><input id="ssid" placeholder="Nom du Wi-Fi maison"><input id="wpass" type="password" placeholder="Mot de passe"></div>
<div class="row"><button onclick="wifi()" style="background:#555">Enregistrer le Wi-Fi maison</button></div>
<pre id="log"></pre>
<script>
async function tick(){try{
const s=await (await fetch('/status')).json();
pw.textContent=s.watts;cad.textContent=s.rpm;lvl.textContent=s.level+' / '+(s.target||'-');off.textContent=(s.offset>0?'+':'')+s.offset;
mode.textContent=s.mode;st.textContent=s.state;ble.textContent=s.ble?'connecte':'non';
net.textContent=s.ip?('connecte : '+s.ip+' (precor-pont.local)'):(s.ssid?'en attente de '+s.ssid:'non configure');
if(!flat.value)flat.value=s.flat;if(!slope.value)slope.value=s.slope;
const t=await (await fetch('/log.txt')).text();if(log.textContent!==t){log.textContent=t;log.scrollTop=log.scrollHeight}
}catch(e){}}
function wifi(){const b=new URLSearchParams();b.append('ssid',ssid.value);b.append('pass',wpass.value);
fetch('/wifi',{method:'POST',body:b});wpass.value='';alert('Enregistre. Connexion en cours, voir le journal.')}
function save(){fetch('/set?flat='+flat.value+'&slope='+slope.value)}
setInterval(tick,1000);tick();
</script></body></html>)HTML";

String homeSsid, homePass;

void connectHome() {
  if (homeSsid.isEmpty()) return;
  logLine("Wi-Fi maison : connexion a \"%s\"...", homeSsid.c_str());
  WiFi.disconnect();
  WiFi.begin(homeSsid.c_str(), homePass.c_str());
}

void setupWeb() {
  // Le réseau « Precor-Pont » reste toujours disponible, même si le Wi-Fi maison est configuré :
  // il sert de secours si le Wi-Fi maison change ou ne répond pas.
  WiFi.mode(WIFI_AP_STA);
  WiFi.setAutoReconnect(true);
  WiFi.softAP(AP_SSID, AP_PASS);
  WiFi.onEvent([](WiFiEvent_t e, WiFiEventInfo_t) {
    if (e == ARDUINO_EVENT_WIFI_STA_GOT_IP)
      logLine("Wi-Fi maison : connecte, adresse http://%s (ou http://precor-pont.local)", WiFi.localIP().toString().c_str());
    else if (e == ARDUINO_EVENT_WIFI_STA_DISCONNECTED) {
      static uint32_t lastMsg = 0;
      if (millis() - lastMsg > 60000) { lastMsg = millis(); logLine("Wi-Fi maison : non connecte (nouvel essai automatique)"); }
    }
  });
  homeSsid = prefs.getString("ssid", "");
  homePass = prefs.getString("pass", "");
  connectHome();
  server.on("/wifi", HTTP_POST, []() {
    homeSsid = server.arg("ssid");
    homeSsid.trim();
    homePass = server.arg("pass");
    prefs.putString("ssid", homeSsid);
    prefs.putString("pass", homePass);
    server.send(200, "text/plain", "ok");
    if (homeSsid.isEmpty()) { WiFi.disconnect(); logLine("Wi-Fi maison : efface"); }
    else connectHome();
  });
  server.on("/", []() { server.send_P(200, "text/html; charset=utf-8", PAGE); });
  server.on("/log.txt", []() { server.send(200, "text/plain; charset=utf-8", logBuf); });
  server.on("/status", []() {
    const char* m = mode == MODE_SIM ? "pente" : mode == MODE_ERG ? "ERG" : mode == MODE_RES ? "resistance" : "-";
    char mtxt[24];
    if (mode == MODE_SIM) snprintf(mtxt, sizeof(mtxt), "pente %.1f%%", simGradePct);
    else if (mode == MODE_ERG) snprintf(mtxt, sizeof(mtxt), "ERG %d W", (int)ergTargetW);
    else snprintf(mtxt, sizeof(mtxt), "%s", m);
    char ip[20] = "";
    if (WiFi.status() == WL_CONNECTED) snprintf(ip, sizeof(ip), "%s", WiFi.localIP().toString().c_str());
    String ss = homeSsid;
    ss.replace("\\", "\\\\");
    ss.replace("\"", "\\\"");
    char j[448];
    snprintf(j, sizeof(j),
      "{\"watts\":%d,\"rpm\":%d,\"level\":%d,\"target\":%d,\"mode\":\"%s\",\"state\":\"%s\",\"ble\":%s,\"flat\":%.0f,\"slope\":%.1f,\"ip\":\"%s\",\"ssid\":\"%s\",\"offset\":%d}",
      (int)lroundf(powerW), cadence, consoleLevel, targetLevel, mtxt, stateName(consoleState),
      bleConnected ? "true" : "false", flatLevel, levelsPerPct, ip, ss.c_str(), (int)gearOffset);
    server.send(200, "application/json", j);
  });
  server.on("/shift", []() {
    int d = server.arg("d").toInt();
    if (d == 0) gearOffset = 0;
    else gearOffset = constrain(gearOffset + d, -(LEVEL_MAX - LEVEL_MIN), LEVEL_MAX - LEVEL_MIN);
    logLine("Vitesse (page) : decalage %+d", (int)gearOffset);
    server.send(200, "text/plain", "ok");
  });
  server.on("/set", []() {
    if (server.hasArg("flat")) flatLevel = constrain(server.arg("flat").toFloat(), (float)LEVEL_MIN, (float)LEVEL_MAX);
    if (server.hasArg("slope")) levelsPerPct = constrain(server.arg("slope").toFloat(), 0.1f, 10.0f);
    prefs.putFloat("flat", flatLevel);
    prefs.putFloat("slope", levelsPerPct);
    logLine("Reglages pente : plat = niveau %.0f, %.1f niveaux par %%", flatLevel, levelsPerPct);
    server.send(200, "text/plain", "ok");
  });
  // Mise à jour par le navigateur
  server.on("/update", HTTP_GET, []() {
    server.send(200, "text/html; charset=utf-8",
      "<html><head><meta name='viewport' content='width=device-width,initial-scale=1'></head>"
      "<body style='font-family:sans-serif;background:#111;color:#eee;padding:16px'>"
      "<h3>Mise a jour du pont</h3><p>Choisissez le fichier .bin exporte par l'IDE "
      "(sans bootloader, partitions ni merged dans le nom).</p>"
      "<form method='POST' action='/update' enctype='multipart/form-data'>"
      "<input type='file' name='bin' accept='.bin'><br><br>"
      "<input type='submit' value='Envoyer' style='padding:12px 24px;font-size:16px'></form>"
      "<p><a href='/' style='color:#8cf'>Retour</a></p></body></html>");
  });
  server.on("/update", HTTP_POST, []() {
    bool ok = !Update.hasError();
    server.send(200, "text/html; charset=utf-8", ok
      ? "<body style='font-family:sans-serif'>Mise a jour reussie. Redemarrage...</body>"
      : "<body style='font-family:sans-serif'>ECHEC de la mise a jour. Le programme actuel est conserve.</body>");
    delay(800);
    if (ok) ESP.restart();
  }, []() {
    HTTPUpload& up = server.upload();
    if (up.status == UPLOAD_FILE_START) {
      logLine("Mise a jour : reception de %s", up.filename.c_str());
      if (!Update.begin(UPDATE_SIZE_UNKNOWN)) logLine("Mise a jour : pas assez de place (schema de partition ?)");
    } else if (up.status == UPLOAD_FILE_WRITE) {
      if (Update.write(up.buf, up.currentSize) != up.currentSize) logLine("Mise a jour : erreur d'ecriture");
    } else if (up.status == UPLOAD_FILE_END) {
      if (Update.end(true)) logLine("Mise a jour : %u octets recus, OK", up.totalSize);
      else logLine("Mise a jour : echec (%s)", Update.errorString());
    }
  });

  // Mise à jour depuis l'IDE Arduino (port réseau)
  ArduinoOTA.setHostname("precor-pont");
  ArduinoOTA.setPassword(AP_PASS);
  ArduinoOTA.onStart([]() { logLine("Mise a jour IDE : debut"); });
  ArduinoOTA.onEnd([]() { logLine("Mise a jour IDE : terminee, redemarrage"); });
  ArduinoOTA.onError([](ota_error_t e) { logLine("Mise a jour IDE : erreur %u", (unsigned)e); });
  ArduinoOTA.begin();   // démarre aussi le nom precor-pont.local
  MDNS.addService("http", "tcp", 80);

  server.begin();
  logLine("Wi-Fi \"%s\" -> http://%s", AP_SSID, WiFi.softAPIP().toString().c_str());
}

// ================= Programme principal =================
uint32_t lastPoll = 0, lastNotify = 0;

void setup() {
  Serial.begin(115200);
  CSAFE.begin(9600, SERIAL_8N1, RX_PIN, TX_PIN);
  prefs.begin("pont", false);
  flatLevel = prefs.getFloat("flat", 5);
  levelsPerPct = prefs.getFloat("slope", 1.5);
  setupWeb();
  setupBle();
}

void loop() {
  server.handleClient();
  ArduinoOTA.handle();
  uint32_t now = millis();
  if (now - lastPoll >= POLL_MS) {
    lastPoll = now;
    pollConsole();
    applyTarget();
  }
  if (bleConnected && now - lastNotify >= NOTIFY_MS) {
    lastNotify = now;
    notifyZwift();
  }
  delay(2);
}
