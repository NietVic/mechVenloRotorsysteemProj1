#include <Arduino.h>
#include <math.h>
#include <ctype.h>
#include <stdarg.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <EEPROM.h>      // STM32duino: flash-emulatie, schrijven met eeprom_buffer_flush()
#include "Encoder.h"

// ============================================================
//  PROTOCOL MET ROTOR STUDIO (alles regelgebaseerd, 115200 baud)
//
//  Controller -> PC
//    D,<ms>,<pos>,<doel>,<verschil>,<pwm>,<richting>,<nul>,<noodstop>,
//      <wacht>,<bezocht>,<nulFout>,<vul1..6>,<aanwezig1..6>   telemetrie
//    E,<ms>,<tekst>                  event
//    R,<ms>,RX|TX,<code>             RS485 verkeer
//    P,<ms>,<naam>,<waarde>,<min>,<max>,<standaard>   een instelling
//    A,<ms>,OK|ERR,<tekst>           antwoord op een commando
//    I,<ms>,<firmwareversie>,<instellingen_geldig>    info
//
//  PC -> controller (afgesloten met newline)
//    x / r / 0..6        noodstop / reset noodstop / ga naar positie
//    PING                -> I + A
//    GET                 -> P voor alle instellingen + A
//    SET <naam> <waarde> -> wijzigt direct (RAM), nog niet bewaard
//    SAVE                -> bewaart instellingen in flash
//    DEFAULT             -> zet standaardwaarden (RAM)
//    SYSRESET            -> herstart de microcontroller
// ============================================================
#define DEBUG_LOG 1
const uint16_t FW_VERSIE = 2;

// Forward declarations
void rs485ReceiveMode();
void rs485TransmitMode();
void rs485send(uint16_t msg);
bool nulSensorActief();
bool bakAanwezig(int doel);
bool bakVol(int doel);
void stopMotor();
void activeerNoodstop();
void resetNoodstop();
int  rs485Lees();
void resetLegeBakken();
void telemetrie(bool forceer = false);
void logEventf(const char* fmt, ...);
int  leesSeriel();

const int NOODSTOP_CODE = 4096;
const int NOODSTOP_RESET_CODE = 4097;

const int b1 = PC13; // k2.5
const int b2 = PA15; // k2.2
const int b3 = PD2;  // k4.8
const int b4 = PC0;  // k3.5
const int b5 = PC2;  // k3.2
const int b6 = PC1;  // k3.1

const int bakken[6] {b1, b2, b3, b4, b5, b6};
int bakVulNiveau[6] {0, 0, 0, 0, 0, 0};

int bezochteBak = 0;

// 3,4
const int PWM_PIN = PB8;
const int DIR_PIN = PB7;
const int DIR2_PIN = PC5;

const int NULSENSOR = PB0; //k1.2

const uint32_t RS485_DIR_PIN = PC8;

float pos = 0;
int doelPos = 0;
float verschil = 0;
int vorigDoel = 0;

int pwm = 0;
int richtingWaarde = 0;   // -1 = links, 0 = stil, +1 = rechts (alleen voor debug)

bool nulFout = false;
bool noodstop = false;
bool wachtOpAankomst = false;

Uart RS485(UART4);

Encoder encoder(
    TIM3,
    GPIOA, GPIO_PIN_6,
    GPIOA, GPIO_PIN_7,
    1820
);


// ============================================================
//  INSTELLINGEN (blijven bewaard in flash)
// ============================================================

const uint32_t CFG_MAGIC  = 0x524F544F;  // "ROTO"
const uint16_t CFG_VERSIE = 1;           // ophogen als de struct verandert

struct Instellingen {
  uint32_t magic;
  uint16_t versie;
  uint16_t reserve;
  uint16_t pwmHoming;        // pwm tijdens het zoeken van de nulsensor
  uint16_t pwmMin;           // pwm-offset tijdens bewegen
  uint16_t pwmMax;           // maximale pwm
  uint16_t homingMaxRev;     // max. omwentelingen voordat nulFout volgt
  float    pwmGain;          // pwm per positie-verschil
  float    tolerantie;       // "aangekomen" als |verschil| <= tolerantie
  uint16_t vulMax[6];        // max. vulniveau per bak
  uint16_t rs485Vertraging;  // ms wachttijd voor en na verzenden
  uint16_t rs485Timeout;     // ms voordat een halve boodschap vervalt
  uint16_t telemetrieMs;     // interval telemetrie
  uint16_t dirInvert;        // 1 = draairichting omkeren
  uint32_t crc;              // moet laatste veld zijn
};

// Let op: types moeten boven de eerste functie staan, anders maakt de Arduino IDE
// zijn automatische prototypes te vroeg aan.
struct Param {
  const char* naam;
  bool isFloat;
  void* ptr;       // wijst naar het veld in cfg
  float min;
  float max;
};

Instellingen cfg;
Instellingen standaardCfg;
bool cfgGeldig = false;      // waren de instellingen in flash geldig bij het opstarten?

void vulStandaard(Instellingen& c) {
  memset(&c, 0, sizeof(c));
  c.magic = CFG_MAGIC;
  c.versie = CFG_VERSIE;
  c.pwmHoming = 58;
  c.pwmMin = 55;
  c.pwmMax = 180;
  c.homingMaxRev = 2;
  c.pwmGain = 10.0f;
  c.tolerantie = 0.10f;
  const uint16_t vm[6] = {5, 4, 8, 4, 5, 8};
  for (int i = 0; i < 6; i++) c.vulMax[i] = vm[i];
  c.rs485Vertraging = 50;
  c.rs485Timeout = 20;
  c.telemetrieMs = 50;
  c.dirInvert = 0;
}

Param params[] = {
  {"pwmHoming",       false, &cfg.pwmHoming,       0,     255},
  {"pwmMin",          false, &cfg.pwmMin,          0,     255},
  {"pwmMax",          false, &cfg.pwmMax,          0,     255},
  {"pwmGain",         true,  &cfg.pwmGain,         0,     100},
  {"tolerantie",      true,  &cfg.tolerantie,      0.005, 1},
  {"homingMaxRev",    false, &cfg.homingMaxRev,    1,     10},
  {"dirInvert",       false, &cfg.dirInvert,       0,     1},
  {"vulMax1",         false, &cfg.vulMax[0],       1,     255},
  {"vulMax2",         false, &cfg.vulMax[1],       1,     255},
  {"vulMax3",         false, &cfg.vulMax[2],       1,     255},
  {"vulMax4",         false, &cfg.vulMax[3],       1,     255},
  {"vulMax5",         false, &cfg.vulMax[4],       1,     255},
  {"vulMax6",         false, &cfg.vulMax[5],       1,     255},
  {"rs485Vertraging", false, &cfg.rs485Vertraging, 0,     500},
  {"rs485Timeout",    false, &cfg.rs485Timeout,    5,     500},
  {"telemetrieMs",    false, &cfg.telemetrieMs,    10,    1000},
};
const int N_PARAMS = sizeof(params) / sizeof(params[0]);

uint32_t crc32(const uint8_t* d, size_t n) {
  uint32_t c = 0xFFFFFFFF;
  while (n--) {
    c ^= *d++;
    for (int i = 0; i < 8; i++) c = (c & 1) ? (c >> 1) ^ 0xEDB88320 : (c >> 1);
  }
  return ~c;
}

bool laadInstellingen() {
  eeprom_buffer_fill();
  Instellingen tmp;
  EEPROM.get(0, tmp);
  if (tmp.magic != CFG_MAGIC || tmp.versie != CFG_VERSIE) return false;
  if (tmp.crc != crc32((const uint8_t*)&tmp, offsetof(Instellingen, crc))) return false;
  cfg = tmp;
  return true;
}

// Let op: het wissen/schrijven van flash legt de processor even stil.
bool slaInstellingenOp() {
  cfg.magic = CFG_MAGIC;
  cfg.versie = CFG_VERSIE;
  cfg.crc = crc32((const uint8_t*)&cfg, offsetof(Instellingen, crc));
  EEPROM.put(0, cfg);
  eeprom_buffer_flush();

  // Controle: opnieuw uit flash lezen en vergelijken
  eeprom_buffer_fill();
  Instellingen chk;
  EEPROM.get(0, chk);
  return memcmp(&chk, &cfg, sizeof(cfg)) == 0;
}

float leesParam(const Param& p, const Instellingen& basis) {
  const uint8_t* adr = (const uint8_t*)&basis + ((const uint8_t*)p.ptr - (const uint8_t*)&cfg);
  if (p.isFloat) { float f; memcpy(&f, adr, sizeof(f)); return f; }
  uint16_t u; memcpy(&u, adr, sizeof(u)); return u;
}

void zetParam(const Param& p, float v) {
  if (p.isFloat) *(float*)p.ptr = v;
  else *(uint16_t*)p.ptr = (uint16_t)(v + 0.5f);
}

const Param* zoekParam(const char* naam) {
  for (int i = 0; i < N_PARAMS; i++) if (strcmp(params[i].naam, naam) == 0) return &params[i];
  return NULL;
}

void printWaarde(const Param& p, float v) {
  if (p.isFloat) Serial.print(v, 4);
  else Serial.print((long)(v + 0.5f));
}

void printParam(const Param& p) {
  Serial.print("P,");
  Serial.print(millis());
  Serial.print(',');
  Serial.print(p.naam);              Serial.print(',');
  printWaarde(p, leesParam(p, cfg)); Serial.print(',');
  printWaarde(p, p.min);             Serial.print(',');
  printWaarde(p, p.max);             Serial.print(',');
  printWaarde(p, leesParam(p, standaardCfg));
  Serial.println();
}

void antwoord(const char* status, const char* tekst) {
  Serial.print("A,");
  Serial.print(millis());
  Serial.print(',');
  Serial.print(status);
  Serial.print(',');
  Serial.println(tekst);
}

void stuurInfo() {
  Serial.print("I,");
  Serial.print(millis());
  Serial.print(',');
  Serial.print(FW_VERSIE);
  Serial.print(',');
  Serial.println(cfgGeldig ? 1 : 0);
}

void voerCommandoUit(char* regel) {
  char* cmd = strtok(regel, " ");
  if (!cmd) return;
  for (char* c = cmd; *c; c++) *c = toupper(*c);

  if (!strcmp(cmd, "PING")) {
    stuurInfo();
    antwoord("OK", "PING");
  }
  else if (!strcmp(cmd, "GET")) {
    for (int i = 0; i < N_PARAMS; i++) printParam(params[i]);
    antwoord("OK", "GET");
  }
  else if (!strcmp(cmd, "SET")) {
    char* naam = strtok(NULL, " ");
    char* w = strtok(NULL, " ");
    if (!naam || !w) { antwoord("ERR", "gebruik: SET naam waarde"); return; }
    const Param* p = zoekParam(naam);
    if (!p) { antwoord("ERR", "onbekende parameter"); return; }
    char* eind;
    float v = strtod(w, &eind);
    if (*eind != 0 || eind == w) { antwoord("ERR", "geen geldig getal"); return; }
    if (v < p->min || v > p->max) { antwoord("ERR", "waarde buiten bereik"); return; }
    zetParam(*p, v);
    printParam(*p);
    logEventf("instelling %s = %s", naam, w);
    antwoord("OK", "SET");
  }
  else if (!strcmp(cmd, "SAVE")) {
    if (pwm != 0) { antwoord("ERR", "motor draait, wacht tot hij stilstaat"); return; }
    stopMotor();
    if (slaInstellingenOp()) { logEventf("instellingen opgeslagen in flash"); antwoord("OK", "SAVE"); }
    else antwoord("ERR", "schrijven naar flash mislukt");
  }
  else if (!strcmp(cmd, "DEFAULT")) {
    cfg = standaardCfg;
    for (int i = 0; i < N_PARAMS; i++) printParam(params[i]);
    logEventf("standaardwaarden geladen (nog niet opgeslagen)");
    antwoord("OK", "DEFAULT");
  }
  else if (!strcmp(cmd, "SYSRESET")) {
    antwoord("OK", "SYSRESET");
    Serial.flush();
    NVIC_SystemReset();
  }
  else {
    antwoord("ERR", "onbekend commando");
  }
}

// Leest de seriele poort. Geeft een los toetsteken terug (x, r, 0-6) of -1.
// Regels die met een ander teken beginnen worden als commando uitgevoerd.
int leesSeriel() {
  static char buf[64];
  static uint8_t len = 0;

  while (Serial.available()) {
    int c = Serial.read();

    if (len == 0) {
      if (c == '\n' || c == '\r' || c == ' ') continue;
      if (c == 'x' || c == 'X' || c == 'r' || c == 'R' || (c >= '0' && c <= '6')) return c;
    }

    if (c == '\n' || c == '\r') {
      buf[len] = 0;
      len = 0;
      voerCommandoUit(buf);
      continue;
    }

    if (len < sizeof(buf) - 1) buf[len++] = c;
    else len = 0;   // te lang: weggooien
  }
  return -1;
}


// ============================================================
//  DEBUG FUNCTIES
// ============================================================

void logEventf(const char* fmt, ...) {
  if (!DEBUG_LOG) return;
  char buf[96];
  va_list a;
  va_start(a, fmt);
  vsnprintf(buf, sizeof(buf), fmt, a);
  va_end(a);
  Serial.print("E,");
  Serial.print(millis());
  Serial.print(',');
  Serial.println(buf);
}

// Logt automatisch elke verandering van een belangrijke variabele
void logVeranderingen() {
  static int vNood = -1, vNulFout = -1, vWacht = -1, vNul = -1;
  static int vDoel = -1, vBezocht = -1;
  static int vVul[6] = {-1, -1, -1, -1, -1, -1};
  static int vAanw[6] = {-1, -1, -1, -1, -1, -1};

  if (vNood != (int)noodstop)            { vNood = noodstop;           logEventf("noodstop = %d", vNood); }
  if (vNulFout != (int)nulFout)          { vNulFout = nulFout;         logEventf("nulFout = %d", vNulFout); }
  if (vWacht != (int)wachtOpAankomst)    { vWacht = wachtOpAankomst;   logEventf("wachtOpAankomst = %d", vWacht); }
  if (vNul != (int)nulSensorActief())    { vNul = nulSensorActief();   logEventf("nulsensor = %d", vNul); }
  if (vDoel != doelPos)                  { logEventf("doelPos %d -> %d", vDoel, doelPos); vDoel = doelPos; }
  if (vBezocht != bezochteBak)           { logEventf("bezochteBak %d -> %d", vBezocht, bezochteBak); vBezocht = bezochteBak; }

  for (int i = 0; i < 6; i++) {
    if (vVul[i] != bakVulNiveau[i]) {
      logEventf("bak %d vulniveau %d/%d", i + 1, bakVulNiveau[i], cfg.vulMax[i]);
      vVul[i] = bakVulNiveau[i];
    }
    int aanw = bakAanwezig(i + 1) ? 1 : 0;
    if (vAanw[i] != aanw) {
      logEventf("bak %d %s", i + 1, aanw ? "aanwezig" : "ONTBREEKT");
      vAanw[i] = aanw;
    }
  }
}

// Stuurt een regel met de volledige toestand (max. elke cfg.telemetrieMs)
void telemetrie(bool forceer) {
  if (!DEBUG_LOG) return;

  logVeranderingen();

  static uint32_t laatste = 0;
  uint32_t nu = millis();
  if (!forceer && (nu - laatste) < cfg.telemetrieMs) return;
  laatste = nu;

  // Verse berekening, zodat ook tijdens noodstop / homing de waarden kloppen
  float p = float(encoder.getPosition()) / 1820 * 7;
  float v = doelPos - p;
  if (v > 3.5) v -= 7.0;
  else if (v < -3.5) v += 7.0;

  Serial.print("D,");
  Serial.print(nu);               Serial.print(',');
  Serial.print(p, 3);             Serial.print(',');
  Serial.print(doelPos);          Serial.print(',');
  Serial.print(v, 3);             Serial.print(',');
  Serial.print(pwm);              Serial.print(',');
  Serial.print(richtingWaarde);   Serial.print(',');
  Serial.print(nulSensorActief());Serial.print(',');
  Serial.print(noodstop);         Serial.print(',');
  Serial.print(wachtOpAankomst);  Serial.print(',');
  Serial.print(bezochteBak);      Serial.print(',');
  Serial.print(nulFout);
  for (int i = 0; i < 6; i++) { Serial.print(','); Serial.print(bakVulNiveau[i]); }
  for (int i = 0; i < 6; i++) { Serial.print(','); Serial.print(bakAanwezig(i + 1) ? 1 : 0); }
  Serial.println();
}


// ============================================================
//  SETUP
// ============================================================

void setup() {
    Serial.begin(115200);

    vulStandaard(standaardCfg);
    cfgGeldig = laadInstellingen();
    if (!cfgGeldig) cfg = standaardCfg;

    logEventf("Rotorsysteem start, firmware v%d", FW_VERSIE);
    logEventf(cfgGeldig ? "instellingen geladen uit flash" : "GEEN geldige instellingen in flash, standaardwaarden gebruikt");
    stuurInfo();

    RS485.setRx(PA1);
    RS485.setTx(PA0);
    RS485.begin(115200);
    pinMode(RS485_DIR_PIN, OUTPUT);
    rs485ReceiveMode();
    logEventf("RS485 gestart");

    encoder.init();
    logEventf("Encoder gestart");

    pinMode(PWM_PIN, OUTPUT);
    pinMode(DIR_PIN, OUTPUT);
    pinMode(DIR2_PIN, OUTPUT);
    analogWriteResolution(8);
    logEventf("Motor output ingesteld");

    pinMode(NULSENSOR, INPUT_PULLUP);
    logEventf("Nulsensor ingesteld");

    pinMode(b1, INPUT_PULLUP);
    pinMode(b2, INPUT_PULLUP);
    pinMode(b3, INPUT_PULLUP);
    pinMode(b4, INPUT_PULLUP);
    pinMode(b5, INPUT_PULLUP);
    pinMode(b6, INPUT_PULLUP);
    logEventf("Bak schakelaars ingesteld");
}


// ============================================================
//  LOOP
// ============================================================

void loop() {
  telemetrie();

  int input_rs485 = rs485Lees();

  if (input_rs485 >= 0) {
    Serial.print("R,");
    Serial.print(millis());
    Serial.print(",RX,");
    Serial.println(input_rs485);
  }

  int input = leesSeriel();

  if (input_rs485 == NOODSTOP_CODE || input == 'x' || input == 'X') {
    activeerNoodstop();
  }

  if (noodstop) {
    if (input_rs485 == NOODSTOP_RESET_CODE || input == 'r' || input == 'R') {
      resetNoodstop();
    } else {
      stopMotor();
      return;
    }
  }

  // Doelpositie handmatig kiezen via Rotor Studio (toets 0-6)
  if (input >= '0' && input <= '6') {
    vorigDoel = doelPos;
    doelPos = input - '0';
    wachtOpAankomst = true;
    logEventf("handmatig doel %d via serial", doelPos);
  }

  resetLegeBakken();

  if (input_rs485 >= 10 && input_rs485 <= 16) {
    vorigDoel = doelPos;
    doelPos = input_rs485 - 10;
    wachtOpAankomst = true;
    logEventf("opdracht via RS485: doel %d", doelPos);
  }

  if (!bakAanwezig(doelPos)) {
    logEventf("FOUT: bak %d ontbreekt, 404 versturen", doelPos);

    bakVulNiveau[doelPos - 1] = 0;
    if (bezochteBak == doelPos) bezochteBak = 0;

    rs485send(404);
    wachtOpAankomst = false;
    doelPos = 0;
  }

  if (doelPos > 0 && bakVol(doelPos)) {
    logEventf("FOUT: bak %d is vol (%d/%d)", doelPos,
              bakVulNiveau[doelPos - 1], cfg.vulMax[doelPos - 1]);

    rs485send(doelPos + 20);
    wachtOpAankomst = false;
    doelPos = 0;
  }

  {
    int m = rs485Lees();
    if (m >= 0) {
      Serial.print("R,");
      Serial.print(millis());
      Serial.print(",RX,");
      Serial.println(m);
    }
    if (m == NOODSTOP_CODE) { activeerNoodstop(); return; }
    if (m >= 10 && m <= 16) {
      vorigDoel = doelPos;
      doelPos = m - 10;
      wachtOpAankomst = true;
      logEventf("opdracht via RS485 (2e lees): doel %d", doelPos);
    }
    input_rs485 = m;
  }

  if (nulFout) {
    stopMotor();
    return;
  }

  if (nulSensorActief()) encoder.reset();

  pos = float(encoder.getPosition()) / 1820 * 7;

  verschil = doelPos - pos;

  if (verschil > 3.5) {
    verschil -= 7.0;
  }
  else if (verschil < -3.5) {
    verschil += 7.0;
  }

  bool rechts = verschil > 0;
  richtingWaarde = rechts ? 1 : -1;
  if (cfg.dirInvert) rechts = !rechts;

  if (rechts) {
    digitalWrite(DIR_PIN, HIGH);
    digitalWrite(DIR2_PIN, LOW);
  } else {
    digitalWrite(DIR_PIN, LOW);
    digitalWrite(DIR2_PIN, HIGH);
  }

  bool motorGestopt;

  // ---- Homing: zoek de nulsensor ----
  if (!nulSensorActief() && doelPos == 0 && !nulFout && !noodstop) {
    logEventf("homing gestart");
    encoder.reset();
    while (!nulSensorActief() && doelPos == 0 && !nulFout && !noodstop) {

      int m = rs485Lees();
      int s = leesSeriel();
      if (m == NOODSTOP_CODE || s == 'x' || s == 'X') {
        activeerNoodstop();
        return;
      }

      pwm = cfg.pwmHoming;
      analogWrite(PWM_PIN, pwm);
      telemetrie();

      if (nulSensorActief()) {
        logEventf("homing: nulsensor gevonden");
        stopMotor();
        return;
      }

      if (abs(encoder.getRevolutions()) >= cfg.homingMaxRev) {
        nulFout = true;
        stopMotor();
        logEventf("FOUT: kan nulPos niet vinden (>= %d omwentelingen)", cfg.homingMaxRev);
      }
    }
  }

  if (noodstop) {
    stopMotor();
    return;
  }

  motorGestopt = fabs(verschil) <= cfg.tolerantie;

  if (motorGestopt && doelPos > 0) {
    bezochteBak = doelPos;
  }

  if (motorGestopt && doelPos == 0 && bezochteBak > 0) {
    bakVulNiveau[bezochteBak - 1]++;

    if (bakVulNiveau[bezochteBak - 1] >= cfg.vulMax[bezochteBak - 1]) {
      logEventf("bak %d is vol, signaal verstuurd", bezochteBak);
      rs485send(bezochteBak + 20);
    }

    bezochteBak = 0;
  }

  if (motorGestopt) {
    stopMotor();
  } else {
    pwm = int(fabs(verschil) * cfg.pwmGain + cfg.pwmMin);
    pwm = constrain(pwm, 0, (int)cfg.pwmMax);

    analogWrite(PWM_PIN, pwm);
  }

  if (wachtOpAankomst && motorGestopt) {
    wachtOpAankomst = false;
    logEventf("aangekomen op doel, 200 versturen");
    rs485send(200);
  }
}


// ============================================================
//  HULPFUNCTIES
// ============================================================

void stopMotor() {
  pwm = 0;
  richtingWaarde = 0;
  analogWrite(PWM_PIN, 0);
  digitalWrite(DIR_PIN, HIGH);
  digitalWrite(DIR2_PIN, HIGH);
}

void activeerNoodstop() {
  noodstop = true;
  wachtOpAankomst = false;
  stopMotor();
  logEventf("NOODSTOP geactiveerd");
}

void resetNoodstop() {
  noodstop = false;
  stopMotor();
  doelPos = 0;
  bezochteBak = 0;
  logEventf("noodstop gereset");
}


int rs485Lees() {
  static int hoogByte = -1;
  static uint32_t tijdHoog = 0;

  if (hoogByte >= 0 && (millis() - tijdHoog) > cfg.rs485Timeout) {
    logEventf("RS485 timeout: halve boodschap 0x%02X weggegooid", hoogByte);
    hoogByte = -1;
  }

  while (RS485.available()) {
    int b = RS485.read();
    if (hoogByte < 0) {
      hoogByte = b;
      tijdHoog = millis();
    } else {
      int msg = (hoogByte << 8) | b;
      hoogByte = -1;
      return msg;
    }
  }
  return -1;
}


bool bakAanwezig(int doel) {
  if (doel == 0) return true;
  if (digitalRead(bakken[doel - 1])) return false;
  return true;
}

bool bakVol(int doel) {
  doel--;
  return bakVulNiveau[doel] >= cfg.vulMax[doel];
}

void rs485ReceiveMode()  {
  digitalWrite(RS485_DIR_PIN, LOW);
}

void rs485TransmitMode() {
  digitalWrite(RS485_DIR_PIN, HIGH);
}

void rs485send(uint16_t msg) {
  Serial.print("R,");
  Serial.print(millis());
  Serial.print(",TX,");
  Serial.println(msg);

  rs485TransmitMode();
  delay(cfg.rs485Vertraging);
  RS485.write((msg >> 8) & 0xff);
  RS485.write(msg & 0xff);
  RS485.flush();
  delay(cfg.rs485Vertraging);
  rs485ReceiveMode();
}

bool nulSensorActief() {
  return digitalRead(NULSENSOR);
}

// Als een bak ontbreekt wordt het vulniveau gereset
void resetLegeBakken() {
  for (int i = 0; i < 6; i++) {
    if (!bakAanwezig(i + 1)) {
      bakVulNiveau[i] = 0;
    }
  }
}