/*
  Sonde CSAFE sans fil pour Precor C846i (ESP32)
  ----------------------------------------------
  Même rôle que la sonde USB, mais pilotée depuis un téléphone :
  l'ESP32 crée son propre réseau Wi-Fi et sert une page web avec des boutons
  et le journal des réponses de la console.

  1. Connectez le téléphone au réseau Wi-Fi « Precor-Sonde », mot de passe « precor1234 ».
  2. Ouvrez http://192.168.4.1 dans Safari ou Chrome.
     (Si le téléphone dit « pas d'Internet », restez connecté quand même.)

  Branchement (identique au pont) :
    ESP32 P16 (RX2) <- MAX3232 TXD     ESP32 P17 (TX2) -> MAX3232 RXD
    ESP32 3V3 -> MAX3232 VCC           ESP32 GND -> MAX3232 GND
    RJ45 4 -> DB9 3    RJ45 3 -> DB9 2    RJ45 7 -> DB9 5    RJ45 5 : NE PAS BRANCHER
  Alimentation : chargeur USB de téléphone ou batterie externe.

  Le journal est aussi lisible en texte brut à http://192.168.4.1/log.txt
  (pratique pour tout copier et me l'envoyer).
*/

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <stdarg.h>

#define RX_PIN 16
#define TX_PIN 17
const char* AP_SSID = "Precor-Sonde";
const char* AP_PASS = "precor1234";

HardwareSerial CSAFE(2);
WebServer server(80);

// ---------- Journal ----------
String logBuf;
const size_t LOG_MAX = 24000;

void logLine(const char* fmt, ...) {
  char line[320];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(line, sizeof(line), fmt, ap);
  va_end(ap);
  char stamp[16];
  snprintf(stamp, sizeof(stamp), "[%6.1f] ", millis() / 1000.0);
  logBuf += stamp;
  logBuf += line;
  logBuf += '\n';
  Serial.print(stamp);
  Serial.println(line);
  if (logBuf.length() > LOG_MAX) {
    int cut = logBuf.indexOf('\n', logBuf.length() - LOG_MAX * 3 / 4);
    logBuf = logBuf.substring(cut + 1);
  }
}

// ---------- Trames CSAFE ----------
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

const char* stateName(uint8_t s) {
  switch (s & 0x0F) {
    case 0x00: return "ERROR";   case 0x01: return "READY";   case 0x02: return "IDLE";
    case 0x03: return "HAVEID";  case 0x05: return "IN_USE";  case 0x06: return "PAUSED";
    case 0x07: return "FINISHED"; case 0x08: return "MANUAL"; case 0x09: return "OFFLINE";
    default:   return "?";
  }
}

const char* prevFrameName(uint8_t s) {
  switch ((s >> 4) & 0x03) {
    case 0: return "OK";
    case 1: return "REJETEE";
    case 2: return "INVALIDE";
    default: return "PAS PRETE";
  }
}

int exchange(const char* label, const uint8_t* cmds, size_t n, uint8_t* resp, size_t maxLen) {
  csafeSend(cmds, n);
  int r = csafeRead(resp, maxLen, 300);
  char line[300];
  int k = snprintf(line, sizeof(line), "%-14s ->", label);
  for (size_t i = 0; i < n && k < 120; i++) k += snprintf(line + k, sizeof(line) - k, " %02X", cmds[i]);
  if (r < 0) {
    const char* why = r == -3 ? "aucune reponse" : r == -2 ? "checksum invalide" : "trame trop courte";
    snprintf(line + k, sizeof(line) - k, "  <- %s", why);
  } else {
    k += snprintf(line + k, sizeof(line) - k, "  <-");
    for (int i = 0; i < r && k < 260; i++) k += snprintf(line + k, sizeof(line) - k, " %02X", resp[i]);
    snprintf(line + k, sizeof(line) - k, "  [%s, trame prec. %s]", stateName(resp[0]), prevFrameName(resp[0]));
  }
  logLine("%s", line);
  return r;
}

// ---------- Tests ----------
struct Cmd { uint8_t id; const char* name; };
const Cmd GETS[] = {
  {0x80, "GETSTATUS"},   {0x91, "GETVERSION"},  {0x92, "GETID"},       {0x93, "GETUNITS"},
  {0x94, "GETSERIAL"},   {0x99, "GETUTIL"},     {0x9B, "GETODOMETER"}, {0x9C, "GETERRORCODE"},
  {0xA0, "GETTWORK"},    {0xA1, "GETHORIZ"},    {0xA2, "GETVERTICAL"}, {0xA3, "GETCALORIES"},
  {0xA4, "GETPROGRAM"},  {0xA5, "GETSPEED"},    {0xA6, "GETPACE"},     {0xA7, "GETCADENCE"},
  {0xA8, "GETGRADE"},    {0xA9, "GETGEAR"},     {0xAA, "GETUPLIST"},   {0xAB, "GETUSERINFO"},
  {0xAC, "GETTORQUE"},   {0xB0, "GETHRCUR"},    {0xB2, "GETHRTZONE"},  {0xB3, "GETMETS"},
  {0xB4, "GETPOWER"},    {0xB5, "GETHRAVG"},    {0xB6, "GETHRMAX"},
};

void probe() {
  uint8_t resp[64];
  logLine("=== SONDE : debut ===");
  for (const Cmd& c : GETS) {
    exchange(c.name, &c.id, 1, resp, sizeof(resp));
    delay(150);
    server.handleClient();   // garde la page réactive pendant la sonde
  }
  for (uint8_t cap = 0; cap <= 2; cap++) {
    char name[16];
    snprintf(name, sizeof(name), "GETCAPS %u", cap);
    uint8_t cmd[] = {0x70, 0x01, cap};
    exchange(name, cmd, 3, resp, sizeof(resp));
    delay(150);
    server.handleClient();
  }
  logLine("=== SONDE : fin ===");
}

bool watching = false;
uint32_t lastWatch = 0;

// ---------- Mode maître ----------
// Interroge la console en continu pour qu'elle détecte un maître CSAFE dès son démarrage,
// et la fait avancer : READY -> GOIDLE, HAVEID -> lit l'ID puis GOINUSE.
bool masterMode = false;
uint32_t lastMaster = 0;
int lastState = -2;

void masterTick() {
  uint8_t c = 0x80, r[64];
  csafeSend(&c, 1);
  int n = csafeRead(r, sizeof(r), 250);
  int st = n > 0 ? (r[0] & 0x0F) : -1;
  if (st != lastState) {
    if (st < 0) logLine("MAITRE : console muette (eteinte ?)");
    else logLine("MAITRE : etat -> %s (0x%02X)", stateName(r[0]), r[0]);
    lastState = st;
  }
  if (st == 0x01) {                       // READY : on annonce le maître
    uint8_t g = 0x82;
    exchange("GOIDLE", &g, 1, r, sizeof(r));
  } else if (st == 0x03) {                // HAVEID : l'utilisateur a entré un ID
    uint8_t id = 0x92;
    exchange("GETID", &id, 1, r, sizeof(r));
    uint8_t go = 0x85;
    exchange("GOINUSE", &go, 1, r, sizeof(r));
  }
}

void watchTick() {
  uint8_t cmds[] = {0xA0, 0xA5, 0xB4, 0xA9, 0xB0};   // A5 = cadence sur ce Precor (GETCADENCE ne répond pas)
  csafeSend(cmds, sizeof(cmds));
  uint8_t r[64];
  int n = csafeRead(r, sizeof(r), 300);
  if (n < 0) { logLine("WATCH : pas de reponse (%d)", n); return; }
  int t = -1, cad = -1, cadU = -1, pw = -1, pwU = -1, lvl = -1, hr = -1;
  for (int i = 1; i + 1 < n;) {
    uint8_t id = r[i], len = r[i + 1];
    if (i + 2 + len > n) break;
    const uint8_t* v = r + i + 2;
    if (id == 0xA0 && len >= 3) t = v[0] * 3600 + v[1] * 60 + v[2];
    if (id == 0xA5 && len >= 2) { cad = v[0] | (v[1] << 8); if (len >= 3) cadU = v[2]; }
    if (id == 0xB4 && len >= 2) { pw = (int16_t)(v[0] | (v[1] << 8)); if (len >= 3) pwU = v[2]; }
    if (id == 0xA9 && len >= 1) lvl = v[0];
    if (id == 0xB0 && len >= 1) hr = v[0];
    i += 2 + len;
  }
  char raw[200];
  int k = 0;
  for (int i = 0; i < n && k < 190; i++) k += snprintf(raw + k, sizeof(raw) - k, " %02X", r[i]);
  logLine("WATCH [%s] temps %d s | cadence %d (u%02X) | puissance %d (u%02X) | niveau %d | pouls %d  (brut:%s)",
       stateName(r[0]), t, cad, cadU, pw, pwU, lvl, hr, raw);
}

void runCommand(String line) {
  line.trim();
  if (line.isEmpty()) return;
  String lower = line;
  lower.toLowerCase();
  uint8_t resp[64];
  logLine("> %s", line.c_str());

  if (lower == "probe") {
    probe();
  } else if (lower == "status") {
    uint8_t c = 0x80;
    exchange("GETSTATUS", &c, 1, resp, sizeof(resp));
  } else if (lower == "master") {
    masterMode = !masterMode;
    lastState = -2;
    logLine(masterMode ? "Mode maitre ACTIVE" : "Mode maitre arrete");
  } else if (lower == "watch") {
    watching = !watching;
    logLine(watching ? "Surveillance activee" : "Surveillance arretee");
  } else if (lower.startsWith("raw ")) {
    uint8_t cmds[32];
    size_t n = 0;
    String rest = line.substring(4);
    rest.trim();
    while (rest.length() && n < sizeof(cmds)) {
      int sp = rest.indexOf(' ');
      String tok = sp < 0 ? rest : rest.substring(0, sp);
      cmds[n++] = (uint8_t)strtol(tok.c_str(), nullptr, 16);
      rest = sp < 0 ? "" : rest.substring(sp + 1);
      rest.trim();
    }
    exchange("RAW", cmds, n, resp, sizeof(resp));
  } else if (lower.startsWith("level ")) {
    uint8_t lvl = (uint8_t)line.substring(6).toInt();
    uint8_t cmds[] = {0x2D, 0x01, lvl, 0x80};
    char name[16];
    snprintf(name, sizeof(name), "SETLEVEL %u", lvl);
    exchange(name, cmds, sizeof(cmds), resp, sizeof(resp));
  } else if (lower.startsWith("power ")) {
    uint16_t w = (uint16_t)line.substring(6).toInt();
    uint8_t cmds[] = {0x34, 0x03, (uint8_t)(w & 0xFF), (uint8_t)(w >> 8), 0x58, 0x80};
    char name[16];
    snprintf(name, sizeof(name), "SETPOWER %u", w);
    exchange(name, cmds, sizeof(cmds), resp, sizeof(resp));
  } else if (lower.startsWith("gear ")) {
    uint8_t g = (uint8_t)line.substring(5).toInt();
    uint8_t cmds[] = {0x29, 0x01, g, 0xA9};   // SETGEAR puis GETGEAR pour relire
    char name[16];
    snprintf(name, sizeof(name), "SETGEAR %u", g);
    exchange(name, cmds, sizeof(cmds), resp, sizeof(resp));
  } else if (lower == "level" || lower == "power" || lower == "gear" || lower == "raw") {
    logLine("Entrez d'abord une valeur dans le champ, puis touchez le bouton.");
  } else if (lower == "inuse") {
    const uint8_t seq[] = {0x82, 0x83, 0x85};
    const char* names[] = {"GOIDLE", "GOHAVEID", "GOINUSE"};
    for (int i = 0; i < 3; i++) { exchange(names[i], &seq[i], 1, resp, sizeof(resp)); delay(200); }
  } else if (lower == "note") {
    // rien : sert seulement à marquer le journal
  } else if (lower.startsWith("note ")) {
    logLine("NOTE : %s", line.substring(5).c_str());
  } else if (lower == "clear") {
    logBuf = "";
    logLine("Journal efface");
  } else {
    logLine("Commande inconnue : %s", line.c_str());
  }
}

// ---------- Page web ----------
const char PAGE[] PROGMEM = R"HTML(<!DOCTYPE html>
<html lang="fr"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Sonde Precor</title>
<style>
body{font-family:-apple-system,system-ui,sans-serif;margin:0;padding:12px;background:#111;color:#eee}
h1{font-size:18px;margin:0 0 10px}
.row{display:flex;gap:8px;flex-wrap:wrap;margin-bottom:8px}
button{flex:1 1 30%;padding:14px 8px;font-size:16px;border:0;border-radius:8px;background:#2b6cb0;color:#fff}
button.alt{background:#555}
input{flex:1 1 40%;padding:12px;font-size:16px;border-radius:8px;border:1px solid #555;background:#222;color:#eee}
pre{background:#000;padding:8px;border-radius:8px;font-size:11px;white-space:pre-wrap;word-break:break-all;height:55vh;overflow:auto}
</style></head><body>
<h1>Sonde CSAFE &middot; Precor C846i</h1>
<div class="row">
<button onclick="send('status')">Status</button>
<button onclick="send('probe')">Probe</button>
<button onclick="send('watch')">Watch on/off</button>
</div>
<div class="row">
<input id="lvl" type="number" placeholder="Niveau (ex. 10)">
<button onclick="send('level '+val('lvl'))">Level</button>
</div>
<div class="row">
<input id="gear" type="number" placeholder="Gear (ex. 10)">
<button onclick="send('gear '+val('gear'))">Gear</button>
</div>
<div class="row">
<input id="pw" type="number" placeholder="Watts (ex. 150)">
<button onclick="send('power '+val('pw'))">Power</button>
</div>
<div class="row">
<input id="raw" placeholder="raw hex (ex. A7 B4)">
<button onclick="send('raw '+val('raw'))">Raw</button>
</div>
<div class="row">
<input id="note" placeholder="Note (ex. console niveau 10)">
<button onclick="send('note '+val('note'))">Note</button>
</div>
<div class="row">
<button class="alt" onclick="send('inuse')">InUse</button>
<button class="alt" onclick="send('master')">Maitre on/off</button>
<button class="alt" onclick="location.href='/log.txt'">Journal texte</button>
<button class="alt" onclick="if(confirm('Effacer le journal ?'))send('clear')">Effacer</button>
</div>
<pre id="log">Chargement...</pre>
<script>
function val(id){return document.getElementById(id).value.trim()}
function send(c){fetch('/cmd?c='+encodeURIComponent(c))}
let atBottom=true;const L=document.getElementById('log');
L.addEventListener('scroll',()=>{atBottom=L.scrollTop+L.clientHeight>=L.scrollHeight-20});
async function refresh(){try{const t=await (await fetch('/log.txt')).text();
if(L.textContent!==t){L.textContent=t;if(atBottom)L.scrollTop=L.scrollHeight}}catch(e){}}
setInterval(refresh,1000);refresh();
</script></body></html>)HTML";

String pending;   // commande reçue de la page, exécutée dans loop()

void setupWeb() {
  server.on("/", []() { server.send_P(200, "text/html; charset=utf-8", PAGE); });
  server.on("/log.txt", []() { server.send(200, "text/plain; charset=utf-8", logBuf); });
  server.on("/cmd", []() {
    if (server.hasArg("c") && pending.isEmpty()) pending = server.arg("c");
    server.send(200, "text/plain", "ok");
  });
  server.begin();
}

void setup() {
  Serial.begin(115200);
  CSAFE.begin(9600, SERIAL_8N1, RX_PIN, TX_PIN);
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  setupWeb();
  logLine("Sonde prete. Wi-Fi \"%s\", page http://%s", AP_SSID, WiFi.softAPIP().toString().c_str());
  delay(1500);
  uint8_t c = 0x80, resp[64];
  exchange("GETSTATUS", &c, 1, resp, sizeof(resp));   // premier contact automatique
}

void loop() {
  server.handleClient();
  if (pending.length()) { String c = pending; pending = ""; runCommand(c); }
  if (masterMode && millis() - lastMaster >= 500) { lastMaster = millis(); masterTick(); }
  if (watching && millis() - lastWatch >= 1000) { lastWatch = millis(); watchTick(); }
  delay(2);
}
