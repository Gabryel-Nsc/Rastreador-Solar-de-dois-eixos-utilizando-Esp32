// ==========================================================
// config.h - pinos, limites e parametros de sintonia
// ==========================================================
#pragma once
#include <Arduino.h>

// ---------- WIFI (mova para secrets.h e coloque no .gitignore) ----------
const char* WIFI_SSID = "GABRIEL";
const char* WIFI_PASS = "Biel_32150757";

// ---------- PINOS ----------
const int PINO_LDR_CE  = 33;
const int PINO_LDR_CD  = 35;
const int PINO_LDR_BE  = 32;
const int PINO_LDR_BD  = 34;

const int PINO_SERVO_AZ = 14;
const int PINO_SERVO_EL = 13;
const int PINO_SDA       = 21;
const int PINO_SCL       = 22;

// ---------- LIMITES MECANICOS ----------
const int LIM_MIN_AZ = 15;
const int LIM_MAX_AZ = 165;
const int LIM_MIN_EL = 5;
const int LIM_MAX_EL = 90;   // antes era 120 no firmware e 90 no slider

// ---------- AQUISICAO / FILTRO ----------
const uint32_t PERIODO_AQUISICAO_MS = 20;
const uint32_t PERIODO_LCD_MS       = 300;
const uint32_t T_SPLASH_MS          = 2000;
float alfaFiltro = 0.08f;   // tau ~= 250 ms  (alpha=0.01 dava tau=2 s)

// ---------- FSM: TEMPOS ----------
const uint32_t T_CALIBRACAO_MS    = 1500;   // 75 amostras a 20 ms
const uint32_t T_ASSENTAMENTO_MS  = 600;    // ~3*tau: servo + filtro assentam
const uint32_t T_REAVALIAR_MS     = 400;
const uint32_t T_NOITE_MS         = 5000;
const uint32_t T_RECONEXAO_MS     = 10000;

// ---------- FSM: LIMIARES ----------
const float TOL_ENTRA = 0.025f;  // 2,5% da luz total: entra em ALINHADO
const float TOL_SAI   = 0.045f;  // histerese: so sai acima disso
const float RAZAO_HISTERESE = TOL_SAI / TOL_ENTRA;
const int   LUZ_MIN_SOMA = 600;  // soma dos 4 LDRs abaixo disso = noite

// ---------- FSM: PASSO QUANTIZADO (substitui o termo P) ----------
const int PASSO_FINO  = 2;
const int PASSO_MEDIO = 5;
const int PASSO_GRANDE = 10;
const float LIMIAR_PASSO_MEDIO  = 0.08f;
const float LIMIAR_PASSO_GRANDE = 0.20f;

// ---------- SENTIDO DE ROTACAO ----------
// Se um eixo girar ao contrario, troque o sinal AQUI e em nenhum outro lugar.
// +1 = aumentar o angulo faz a leitura do lado "positivo" crescer.
const int8_t SENTIDO_AZ = -1;
const int8_t SENTIDO_EL = +1;

// ---------- AUTENTICACAO ----------
const char* AUTH_USER = "admin";
const char* AUTH_PASS = "1234";

// ---------- TIPOS COMPARTILHADOS ----------
enum class Estado : uint8_t {
  CALIBRANDO, ASSENTANDO, AVALIANDO,
  MOVENDO_AZ, MOVENDO_EL, ALINHADO,
  LIMITE, NOITE, MANUAL
};

enum Ldr : uint8_t { LDR_CE = 0, LDR_CD = 1, LDR_BE = 2, LDR_BD = 3 };

const char* nomeEstado(Estado e);
RastreadorSolar.ino
// ==========================================================
// Rastreador Solar - controle por MAQUINA DE ESTADOS
// ==========================================================
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <ESP32Servo.h>
#include <Preferences.h>

#include "config.h"
#include "web_server.h"

// ---------- OBJETOS ----------
WebServer server(80);
Servo servoAz;
Servo servoEl;
LiquidCrystal_I2C lcd(0x27, 16, 2);
Preferences prefs;

// ---------- SENSORES ----------
int   raw[4];        // leitura crua      (CE, CD, BE, BD)
int   val[4];        // filtrada e sem offset
int   offset[4];
float filt[4];

int64_t  accCal[4];
uint16_t nCal = 0;

// ---------- ATUADORES ----------
int posicaoAzimutal = 90;
int posicaoVertical = 45;

// ---------- ESTADO DA MAQUINA ----------
Estado   estadoAtual    = Estado::ASSENTANDO;
uint32_t tEntradaEstado = 0;

float errH = 0.0f, errV = 0.0f;   // normalizados em [-1, +1]
int   luzTotal   = 0;
int   passoAtual = 0;
int8_t sentidoAtual = 0;          // sinal do erro no eixo que esta se movendo
uint8_t eixoTravado = 0;          // 0 = azimute, 1 = elevacao
uint32_t acionamentos = 0;

// ---------- PARAMETROS AJUSTAVEIS PELA WEB ----------
float    tolEntra = TOL_ENTRA;
float    tolSai   = TOL_SAI;
uint32_t tAssentamentoMs = T_ASSENTAMENTO_MS;

// ---------- MODO ----------
bool modoManualAtivo = false;
bool modoUmEixo      = false;

// ---------- PERIFERICOS ----------
bool lcdConectado   = false;
bool lcdEmSplash    = false;
bool wifiNotificado = false;

uint32_t tUltimaAquisicao = 0;
uint32_t tUltimoLCD       = 0;
uint32_t tInicioLCD       = 0;
uint32_t tUltimoWiFi      = 0;

const char* CHAVES_OFFSET[4] = { "oCE", "oCD", "oBE", "oBD" };

// ---------- PROTOTIPOS ----------
void inicializarServos();
void inicializarLCD();
bool carregarOffsets();
void salvarOffsets();
void iniciarCalibracao(uint32_t now);
void finalizarCalibracao();
void entrar(Estado novo, uint32_t now);
void atualizarFSM(uint32_t now);
void adquirirSensores(uint32_t now);
void calcularErros();
int  passoPara(float erro);
bool moverAz(int delta);
bool moverEl(int delta);
void manterWiFi(uint32_t now);
void atualizarLCD(uint32_t now);
void configurarRotasWeb();

// ==========================================================
// SETUP
// ==========================================================
void setup() {
  Serial.begin(115200);

  inicializarServos();
  inicializarLCD();

  for (uint8_t i = 0; i < 4; i++) { raw[i] = 0; val[i] = 0; filt[i] = 0.0f; offset[i] = 0; }

  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  configurarRotasWeb();
  server.begin();

  uint32_t now = millis();
  if (carregarOffsets()) {
    Serial.println("Offsets carregados da NVS.");
    entrar(Estado::ASSENTANDO, now);
  } else {
    Serial.println("Sem offsets salvos: calibrando no boot.");
    iniciarCalibracao(now);
  }
}

// ==========================================================
// LOOP
// ==========================================================
void loop() {
  server.handleClient();
  uint32_t now = millis();

  manterWiFi(now);
  adquirirSensores(now);
  atualizarFSM(now);
  atualizarLCD(now);
}

// ==========================================================
// INICIALIZACAO DE HARDWARE
// ==========================================================
void inicializarServos() {
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);

  servoAz.setPeriodHertz(50);
  servoEl.setPeriodHertz(50);
  servoAz.attach(PINO_SERVO_AZ, 500, 2400);
  servoEl.attach(PINO_SERVO_EL, 500, 2400);

  servoAz.write(posicaoAzimutal);
  servoEl.write(posicaoVertical);
}

void inicializarLCD() {
  Wire.begin(PINO_SDA, PINO_SCL);
  Wire.beginTransmission(0x27);
  if (Wire.endTransmission() != 0) return;

  lcdConectado = true;
  lcd.init();
  lcd.backlight();
  lcd.setCursor(0, 0);
  lcd.print("TRACKER SOLAR");
  lcd.setCursor(0, 1);
  lcd.print("Iniciando...");
  lcdEmSplash  = true;
  tInicioLCD   = millis();
}

// ==========================================================
// OFFSETS NA NVS
// ==========================================================
bool carregarOffsets() {
  prefs.begin("solar", true);
  bool ok = prefs.getBool("ok", false);
  if (ok) for (uint8_t i = 0; i < 4; i++) offset[i] = prefs.getInt(CHAVES_OFFSET[i], 0);
  prefs.end();
  return ok;
}

void salvarOffsets() {
  prefs.begin("solar", false);
  for (uint8_t i = 0; i < 4; i++) prefs.putInt(CHAVES_OFFSET[i], offset[i]);
  prefs.putBool("ok", true);
  prefs.end();
}

// ==========================================================
// AQUISICAO + FILTRO EMA  (unico ponto que le os LDRs)
// ==========================================================
void adquirirSensores(uint32_t now) {
  if (now - tUltimaAquisicao < PERIODO_AQUISICAO_MS) return;
  tUltimaAquisicao = now;

  raw[LDR_CE] = analogRead(PINO_LDR_CE);
  raw[LDR_CD] = analogRead(PINO_LDR_CD);
  raw[LDR_BE] = analogRead(PINO_LDR_BE);
  raw[LDR_BD] = analogRead(PINO_LDR_BD);

  for (uint8_t i = 0; i < 4; i++) {
    float alvo = (float)(raw[i] - offset[i]);
    filt[i] += alfaFiltro * (alvo - filt[i]);
    val[i] = constrain((int)filt[i], 0, 4095);
  }

  // amostras de calibracao: cru, sem filtro e sem offset
  if (estadoAtual == Estado::CALIBRANDO) {
    for (uint8_t i = 0; i < 4; i++) accCal[i] += raw[i];
    nCal++;
  }
}

// ==========================================================
// CALIBRACAO (nao bloqueante)
// ==========================================================
void iniciarCalibracao(uint32_t now) {
  for (uint8_t i = 0; i < 4; i++) accCal[i] = 0;
  nCal = 0;
  entrar(Estado::CALIBRANDO, now);
}

void finalizarCalibracao() {
  if (nCal < 10) {
    Serial.println("Calibracao cancelada: poucas amostras.");
    return;
  }
  int media[4];
  for (uint8_t i = 0; i < 4; i++) media[i] = (int)(accCal[i] / nCal);
  int geral = (media[0] + media[1] + media[2] + media[3]) / 4;

  for (uint8_t i = 0; i < 4; i++) {
    offset[i] = media[i] - geral;
    filt[i]   = (float)(media[i] - offset[i]);
    val[i]    = (int)filt[i];
  }
  salvarOffsets();
  Serial.printf("Offsets: %d %d %d %d\n", offset[0], offset[1], offset[2], offset[3]);
}

// ==========================================================
// WI-FI NAO BLOQUEANTE
// ==========================================================
void manterWiFi(uint32_t now) {
  if (WiFi.status() == WL_CONNECTED) {
    if (!wifiNotificado) {
      wifiNotificado = true;
      Serial.print("WiFi OK: "); Serial.println(WiFi.localIP());
      if (lcdConectado && lcdEmSplash) {
        lcd.setCursor(0, 1);
        lcd.print("                ");
        lcd.setCursor(0, 1);
        lcd.print(WiFi.localIP());
      }
    }
    return;
  }
  wifiNotificado = false;
  if (now - tUltimoWiFi >= T_RECONEXAO_MS) {
    tUltimoWiFi = now;
    WiFi.reconnect();
  }
}

// ==========================================================
// MAQUINA DE ESTADOS
// ==========================================================
const char* nomeEstado(Estado e) {
  switch (e) {
    case Estado::CALIBRANDO: return "CALIBRANDO";
    case Estado::ASSENTANDO: return "ASSENTANDO";
    case Estado::AVALIANDO:  return "AVALIANDO";
    case Estado::MOVENDO_AZ: return "MOVENDO_AZ";
    case Estado::MOVENDO_EL: return "MOVENDO_EL";
    case Estado::ALINHADO:   return "ALINHADO";
    case Estado::LIMITE:     return "LIMITE";
    case Estado::NOITE:      return "NOITE";
    case Estado::MANUAL:     return "MANUAL";
  }
  return "?";
}

void entrar(Estado novo, uint32_t now) {
  if (novo != estadoAtual) Serial.printf("[%lu] %s -> %s\n",
      (unsigned long)now, nomeEstado(estadoAtual), nomeEstado(novo));
  estadoAtual    = novo;
  tEntradaEstado = now;
}

void calcularErros() {
  luzTotal = val[LDR_CE] + val[LDR_CD] + val[LDR_BE] + val[LDR_BD];
  if (luzTotal <= 0) { errH = 0.0f; errV = 0.0f; return; }

  // erros adimensionais: independem do nivel de luz do dia
  errH = (float)(val[LDR_CE] + val[LDR_BE] - val[LDR_CD] - val[LDR_BD]) / (float)luzTotal;  // + = esq mais claro
  errV = (float)(val[LDR_CE] + val[LDR_CD] - val[LDR_BE] - val[LDR_BD]) / (float)luzTotal;  // + = cima mais claro
}

int passoPara(float erro) {
  float a = fabsf(erro);
  if (a > LIMIAR_PASSO_GRANDE) return PASSO_GRANDE;
  if (a > LIMIAR_PASSO_MEDIO)  return PASSO_MEDIO;
  return PASSO_FINO;
}

bool moverAz(int delta) {
  int novo = constrain(posicaoAzimutal + delta, LIM_MIN_AZ, LIM_MAX_AZ);
  if (novo == posicaoAzimutal) return false;
  posicaoAzimutal = novo;
  servoAz.write(novo);
  acionamentos++;
  return true;
}

bool moverEl(int delta) {
  int novo = constrain(posicaoVertical + delta, LIM_MIN_EL, LIM_MAX_EL);
  if (novo == posicaoVertical) return false;
  posicaoVertical = novo;
  servoEl.write(novo);
  acionamentos++;
  return true;
}

void atualizarFSM(uint32_t now) {
  // 1) calibracao em curso nunca e interrompida pela metade
  if (estadoAtual == Estado::CALIBRANDO) {
    if (now - tEntradaEstado >= T_CALIBRACAO_MS) {
      finalizarCalibracao();
      entrar(modoManualAtivo ? Estado::MANUAL : Estado::ASSENTANDO, now);
    }
    return;
  }

  // 2) manual tem prioridade absoluta sobre o rastreamento
  if (modoManualAtivo) {
    if (estadoAtual != Estado::MANUAL) entrar(Estado::MANUAL, now);
    return;
  }

  // 3) volta do manual: reavalia a partir de uma leitura assentada
  if (estadoAtual == Estado::MANUAL) {
    entrar(Estado::ASSENTANDO, now);
    return;
  }

  switch (estadoAtual) {

    case Estado::ASSENTANDO:
      if (now - tEntradaEstado >= tAssentamentoMs) entrar(Estado::AVALIANDO, now);
      break;

    case Estado::AVALIANDO: {
      calcularErros();
      if (luzTotal < LUZ_MIN_SOMA) { entrar(Estado::NOITE, now); break; }

      bool okH = fabsf(errH) <= tolEntra;
      bool okV = modoUmEixo || fabsf(errV) <= tolEntra;

      if (okH && okV) { entrar(Estado::ALINHADO, now); break; }

      // um eixo por vez, sempre o de maior desvio
      if (!okH && (modoUmEixo || fabsf(errH) >= fabsf(errV))) {
        passoAtual   = passoPara(errH);
        sentidoAtual = (errH > 0) ? +1 : -1;
        entrar(Estado::MOVENDO_AZ, now);
      } else if (!okV) {
        passoAtual   = passoPara(errV);
        sentidoAtual = (errV > 0) ? +1 : -1;
        entrar(Estado::MOVENDO_EL, now);
      } else {
        entrar(Estado::ALINHADO, now);
      }
      break;
    }

    case Estado::MOVENDO_AZ:
      if (moverAz(SENTIDO_AZ * sentidoAtual * passoAtual)) {
        entrar(Estado::ASSENTANDO, now);
      } else {
        eixoTravado = 0;               // fim de curso: nao insiste
        entrar(Estado::LIMITE, now);
      }
      break;

    case Estado::MOVENDO_EL:
      if (moverEl(SENTIDO_EL * sentidoAtual * passoAtual)) {
        entrar(Estado::ASSENTANDO, now);
      } else {
        eixoTravado = 1;
        entrar(Estado::LIMITE, now);
      }
      break;

    case Estado::ALINHADO:
      if (now - tEntradaEstado >= T_REAVALIAR_MS) {
        calcularErros();
        if (luzTotal < LUZ_MIN_SOMA) { entrar(Estado::NOITE, now); break; }

        bool saiu = (fabsf(errH) > tolSai) || (!modoUmEixo && fabsf(errV) > tolSai);
        if (saiu) entrar(Estado::AVALIANDO, now);
        else      tEntradaEstado = now;   // segue alinhado
      }
      break;

    case Estado::LIMITE:
      if (now - tEntradaEstado >= T_REAVALIAR_MS) {
        calcularErros();
        if (luzTotal < LUZ_MIN_SOMA) { entrar(Estado::NOITE, now); break; }

        float e = (eixoTravado == 0) ? errH : errV;
        int8_t demanda = (e > 0) ? +1 : -1;
        if (fabsf(e) <= tolSai || demanda != sentidoAtual) entrar(Estado::AVALIANDO, now);
        else tEntradaEstado = now;
      }
      break;

    case Estado::NOITE:
      if (now - tEntradaEstado >= T_NOITE_MS) {
        if (val[LDR_CE] + val[LDR_CD] + val[LDR_BE] + val[LDR_BD] >= LUZ_MIN_SOMA)
          entrar(Estado::ASSENTANDO, now);
        else
          tEntradaEstado = now;
      }
      break;

    case Estado::MANUAL:
    case Estado::CALIBRANDO:
      break;
  }
}

// ==========================================================
// LCD
// ==========================================================
void atualizarLCD(uint32_t now) {
  if (!lcdConectado) return;

  if (lcdEmSplash) {
    if (now - tInicioLCD < T_SPLASH_MS) return;
    lcdEmSplash = false;
    lcd.clear();
  }

  if (now - tUltimoLCD < PERIODO_LCD_MS) return;
  tUltimoLCD = now;

  char l0[17], l1[17];
  snprintf(l0, sizeof(l0), "%-16s", nomeEstado(estadoAtual));
  snprintf(l1, sizeof(l1), "H:%3d V:%3d %s",
           posicaoAzimutal, posicaoVertical, modoUmEixo ? "1E" : "2E");

  lcd.setCursor(0, 0); lcd.print(l0);
  lcd.setCursor(0, 1); lcd.print(l1);
}

// ==========================================================
// ROTAS E HANDLERS WEB
// ==========================================================
void configurarRotasWeb() {
  server.on("/",              handleRoot);
  server.on("/login",  HTTP_POST, handleLogin);
  server.on("/logout",        handleLogout);
  server.on("/setModo",       handleSetModo);
  server.on("/setEixos",      handleSetEixos);
  server.on("/controlManual", handleControlManual);
  server.on("/setParametros", handleSetParametros);
  server.on("/calibrar",      handleCalibrar);
  server.on("/dados",         enviarDadosJSON);
}

void handleRoot() {
  if (autenticado) server.send(200, "text/html", RASTREADOR_HTML);
  else             server.send(200, "text/html", LOGIN_HTML);
}

void handleLogin() {
  autenticado = (server.arg("username") == AUTH_USER && server.arg("password") == AUTH_PASS);
  server.sendHeader("Location", "/");
  server.send(303);
}

void handleLogout() {
  autenticado = false;
  server.sendHeader("Location", "/");
  server.send(303);
}

void handleSetModo() {
  if (!exigirLogin()) return;
  modoManualAtivo = server.arg("manual").toInt() == 1;
  server.send(200, "text/plain", "OK");
}

void handleSetEixos() {
  if (!exigirLogin()) return;
  modoUmEixo = server.arg("um").toInt() == 1;
  server.send(200, "text/plain", "OK");
}

void handleControlManual() {
  if (!exigirLogin()) return;
  if (modoManualAtivo) {
    if (server.hasArg("h")) {
      int h = constrain(server.arg("h").toInt(), LIM_MIN_AZ, LIM_MAX_AZ);
      if (h != posicaoAzimutal) { posicaoAzimutal = h; servoAz.write(h); }
    }
    if (server.hasArg("v")) {
      int v = constrain(server.arg("v").toInt(), LIM_MIN_EL, LIM_MAX_EL);
      if (v != posicaoVertical) { posicaoVertical = v; servoEl.write(v); }
    }
  }
  server.send(200, "text/plain", "OK");
}

void handleSetParametros() {
  if (!exigirLogin()) return;

  if (server.hasArg("alfa")) {
    alfaFiltro = constrain(server.arg("alfa").toFloat(), 0.01f, 1.0f);
  }
  if (server.hasArg("tol")) {                 // recebido em %
    tolEntra = constrain(server.arg("tol").toFloat() / 100.0f, 0.005f, 0.20f);
    tolSai   = tolEntra * RAZAO_HISTERESE;
  }
  if (server.hasArg("assent")) {
    tAssentamentoMs = constrain(server.arg("assent").toInt(), 200, 2000);
  }
  server.send(200, "text/plain", "OK");
}

void handleCalibrar() {
  if (!exigirLogin()) return;
  iniciarCalibracao(millis());        // retorna na hora: nao trava o servidor
  server.send(200, "text/plain", "OK");
}
web_server.h
// ==========================================================
// web_server.h - interface web + JSON de telemetria
// ==========================================================
#ifndef WEB_SERVER_H
#define WEB_SERVER_H

#include <Arduino.h>
#include <WebServer.h>
#include "config.h"

// ---------- COMPARTILHADOS COM O .INO ----------
extern WebServer server;

extern int   val[4];
extern int   offset[4];
extern int   posicaoAzimutal;
extern int   posicaoVertical;
extern bool  modoManualAtivo;
extern bool  modoUmEixo;

extern Estado estadoAtual;
extern float  errH, errV;
extern int    luzTotal;
extern int    passoAtual;
extern uint32_t acionamentos;

extern float    tolEntra, tolSai, alfaFiltro;
extern uint32_t tAssentamentoMs;

// ---------- SESSAO (uma unica estacao; sem estado por cliente) ----------
inline bool autenticado = false;

inline bool exigirLogin() {
  if (autenticado) return true;
  server.send(401, "text/plain", "NAO AUTENTICADO");
  return false;
}

// ---------- HTML ----------
const char LOGIN_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="pt-BR">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Login - Solar Tracker</title>
<style>
  body{font-family:'Segoe UI',sans-serif;background:#0f172a;color:#fff;display:flex;justify-content:center;align-items:center;height:100vh;margin:0}
  .box{background:#1e293b;padding:40px;border-radius:12px;border:1px solid #334155;box-shadow:0 10px 25px rgba(0,0,0,.5);text-align:center;width:320px}
  h2{margin:0 0 20px;color:#e2e8f0;font-size:22px;letter-spacing:1px}
  input{width:90%;padding:12px;margin:10px 0;border:1px solid #475569;border-radius:8px;background:#0f172a;color:#fff;font-size:16px;outline:none}
  input:focus{border-color:#f59e0b}
  button{width:100%;padding:12px;background:#f59e0b;color:#1e293b;border:none;border-radius:8px;font-weight:bold;font-size:16px;cursor:pointer}
  button:hover{background:#d97706}
</style>
</head>
<body>
<div class="box">
  <h2>SOLAR TRACKER</h2>
  <form method="POST" action="/login">
    <input type="text" name="username" placeholder="Usuário" required>
    <input type="password" name="password" placeholder="Senha" required>
    <button type="submit">Acessar Sistema</button>
  </form>
</div>
</body>
</html>
)rawliteral";

const char RASTREADOR_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="pt-BR">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Solar Tracker - Máquina de Estados</title>
<script src="https://cdnjs.cloudflare.com/ajax/libs/three.js/r128/three.min.js"></script>
<script src="https://cdn.jsdelivr.net/npm/chart.js"></script>
<style>
  :root{--bg:#0f172a;--card:#1e293b;--line:#334155;--primary:#f59e0b;--text:#f8fafc;--muted:#94a3b8}
  body{font-family:'Segoe UI',Tahoma,sans-serif;background:var(--bg);color:var(--text);margin:0;padding:20px;text-align:center}
  .container{max-width:1000px;margin:0 auto}
  h1{margin:0 0 4px;font-size:1.9rem;letter-spacing:1.5px;text-transform:uppercase;color:#e2e8f0}
  h2{font-size:.85rem;color:var(--primary);font-weight:normal;margin:0 0 20px;letter-spacing:3px;text-transform:uppercase}
  .card{background:var(--card);padding:18px;border-radius:12px;margin-bottom:18px;border:1px solid var(--line);box-shadow:0 4px 15px rgba(0,0,0,.3)}
  .top{display:grid;grid-template-columns:360px 1fr;gap:18px;margin-bottom:18px}
  @media(max-width:850px){.top{grid-template-columns:1fr}}
  #canvas3d{width:100%;height:38vh;min-height:240px;background:var(--bg);border-radius:10px;overflow:hidden;border:1px solid var(--line);box-shadow:inset 0 0 20px rgba(0,0,0,.5)}
  .fsm-map{display:flex;flex-wrap:wrap;gap:6px;margin:14px 0 4px}
  .pill{flex:1 1 auto;padding:6px 8px;border-radius:6px;font-size:.66rem;font-weight:700;letter-spacing:.5px;background:#0f172a;color:#64748b;border:1px solid #1e293b;transition:.25s}
  .pill.on{background:var(--primary);color:#0f172a;border-color:var(--primary);box-shadow:0 0 14px rgba(245,158,11,.5)}
  .grid2{display:grid;grid-template-columns:1fr 1fr;gap:10px}
  @media(max-width:600px){.grid2{grid-template-columns:1fr}}
  .row{display:flex;justify-content:space-between;align-items:center;background:var(--bg);padding:10px 12px;border-radius:8px;border:1px solid var(--line);margin-bottom:8px;font-size:.9rem}
  .row b{color:#fff}
  .tabs{display:flex;justify-content:center;gap:10px;margin-bottom:18px;flex-wrap:wrap}
  .tab-btn{background:var(--card);color:var(--muted);border:2px solid transparent;padding:11px 22px;border-radius:8px;font-size:14px;font-weight:600;cursor:pointer}
  .tab-btn:hover{color:var(--text);background:#27354c}
  .tab-btn.active{background:#27354c;color:var(--primary);border-bottom:2px solid var(--primary)}
  .tab-content{display:none}
  .tab-content.active{display:block;animation:fadeIn .35s}
  @keyframes fadeIn{from{opacity:0;transform:translateY(5px)}to{opacity:1;transform:none}}
  .btn{padding:12px 22px;border-radius:8px;border:none;font-weight:bold;font-size:14px;cursor:pointer;color:#fff;transition:.3s}
  .btn-on{background:#16a34a}.btn-on:hover{background:#15803d}
  .btn-off{background:#dc2626}.btn-off:hover{background:#b91c1c}
  .btn-cal{background:#0284c7}.btn-cal:hover{background:#0369a1}
  .btn-group{display:flex;justify-content:center;gap:15px;margin-top:12px;flex-wrap:wrap}
  .slider-container{text-align:left;margin-bottom:18px}
  .slider-container label{font-size:1rem;font-weight:600;color:#cbd5e1}
  .slider-val{float:right;color:var(--primary);font-weight:bold}
  input[type=range]{width:100%;margin-top:9px;accent-color:var(--primary);cursor:pointer}
  .plots{display:grid;grid-template-columns:1fr 1fr;gap:14px;margin-bottom:14px}
  @media(max-width:600px){.plots{grid-template-columns:1fr}}
  .plot{background:var(--bg);padding:12px;border-radius:10px;border:1px solid var(--line);text-align:left}
  .plot-head{display:flex;justify-content:space-between;margin-bottom:8px;font-size:.85rem;font-weight:bold;color:var(--muted);text-transform:uppercase}
  .plot-val{color:var(--primary);font-size:1.1rem}
  .cv{position:relative;height:125px;width:100%}
  .foot{color:var(--muted);text-decoration:none;font-size:13px;display:inline-block;margin-top:6px}
</style>
</head>
<body>
<div class="container">
  <h1>Solar Tracker</h1>
  <h2>Controle por Máquina de Estados</h2>

  <div class="top">
    <div class="card" style="margin:0">
      <div style="text-align:left;font-size:.75rem;letter-spacing:1.5px;color:var(--muted);text-transform:uppercase">Estado Atual</div>
      <div id="estadoTxt" style="text-align:left;font-size:1.6rem;font-weight:800;color:var(--primary);letter-spacing:1px;margin:2px 0 10px">--</div>
      <div class="fsm-map" id="fsmMap"></div>

      <div style="margin-top:14px">
        <div class="row"><span>Erro Horizontal</span><b id="errH">--</b></div>
        <div class="row"><span>Erro Vertical</span><b id="errV">--</b></div>
        <div class="row"><span>Luz Total (4 LDR)</span><b id="luz">--</b></div>
        <div class="row"><span>Passo / Acionamentos</span><b id="passo">--</b></div>
        <div class="row"><span>Modo</span><b id="modoTxt">--</b></div>
      </div>
    </div>

    <div class="card" style="margin:0;padding:14px">
      <div id="canvas3d"></div>
      <div style="font-size:.9rem;margin-top:8px;color:var(--muted)">
        Posição: <b style="color:var(--primary)" id="posTxt">--</b>
      </div>
    </div>
  </div>

  <div class="tabs">
    <button class="tab-btn active" onclick="openTab('tab-acoes',this)">Modo de Operação</button>
    <button class="tab-btn" onclick="openTab('tab-manual',this)">Controle Manual</button>
    <button class="tab-btn" onclick="openTab('tab-sensores',this)">Telemetria</button>
    <button class="tab-btn" onclick="openTab('tab-config',this)">Ajustes da FSM</button>
  </div>

  <div id="tab-acoes" class="tab-content active">
    <div class="card">
      <p style="color:var(--muted);margin-top:0">Alterne o modo de funcionamento.</p>
      <div class="btn-group">
        <button id="btnAuto" class="btn btn-on" onclick="setModo(0)">AUTOMÁTICO</button>
        <button id="btnMan" class="btn btn-off" onclick="setModo(1)">MANUAL</button>
      </div>
    </div>
    <div class="card">
      <p style="color:var(--muted);margin-top:0">Configuração de rastreamento.</p>
      <div class="btn-group">
        <button id="btn1Eixo" class="btn btn-off" onclick="setEixos(1)">1 EIXO (AZIMUTAL)</button>
        <button id="btn2Eixos" class="btn btn-on" onclick="setEixos(0)">2 EIXOS</button>
      </div>
    </div>
  </div>

  <div id="tab-manual" class="tab-content">
    <div class="card" style="max-width:600px;margin:0 auto">
      <p style="color:var(--muted);margin-top:0">Disponível apenas no modo MANUAL.</p>
      <div class="slider-container">
        <label>Base Rotativa (Azimute)</label>
        <span class="slider-val"><span id="lblH">90</span>°</span>
        <input type="range" id="rngH" min="15" max="165" value="90" oninput="updateSliders()">
      </div>
      <div class="slider-container">
        <label>Inclinação (Elevação)</label>
        <span class="slider-val"><span id="lblV">45</span>°</span>
        <input type="range" id="rngV" min="5" max="90" value="45" oninput="updateSliders()">
      </div>
    </div>
  </div>

  <div id="tab-sensores" class="tab-content">
    <div class="card">
      <h3 style="color:var(--primary);margin-top:0;font-size:1rem;text-align:left">Sensores Individuais (LDR)</h3>
      <div class="plots">
        <div class="plot"><div class="plot-head"><span>Cima Esq.</span><span class="plot-val" id="txtCE">--</span></div><div class="cv"><canvas id="chartCE"></canvas></div></div>
        <div class="plot"><div class="plot-head"><span>Cima Dir.</span><span class="plot-val" id="txtCD">--</span></div><div class="cv"><canvas id="chartCD"></canvas></div></div>
        <div class="plot"><div class="plot-head"><span>Baixo Esq.</span><span class="plot-val" id="txtBE">--</span></div><div class="cv"><canvas id="chartBE"></canvas></div></div>
        <div class="plot"><div class="plot-head"><span>Baixo Dir.</span><span class="plot-val" id="txtBD">--</span></div><div class="cv"><canvas id="chartBD"></canvas></div></div>
      </div>
      <h3 style="color:var(--primary);font-size:1rem;text-align:left;border-top:1px solid var(--line);padding-top:14px">Atuação dos Servos</h3>
      <div class="plots">
        <div class="plot"><div class="plot-head"><span>Azimute</span><span class="plot-val"><span id="txtPosH">--</span>°</span></div><div class="cv"><canvas id="chartPosH"></canvas></div></div>
        <div class="plot"><div class="plot-head"><span>Elevação</span><span class="plot-val"><span id="txtPosV">--</span>°</span></div><div class="cv"><canvas id="chartPosV"></canvas></div></div>
      </div>
    </div>
  </div>

  <div id="tab-config" class="tab-content">
    <div class="card" style="max-width:620px;margin:0 auto">
      <h3 style="color:#e2e8f0;margin-top:0;text-align:left">Ajustes da Máquina de Estados</h3>
      <p style="color:var(--muted);font-size:.88rem;text-align:left;margin-top:0">
        O PID foi substituído por decisões discretas: passo quantizado + histerese + tempo de assentamento.
      </p>

      <div class="slider-container">
        <label>Tolerância de entrada <span style="color:var(--muted);font-size:.8rem">(histerese 1,8×)</span></label>
        <span class="slider-val"><span id="lblTol">2.5</span>%</span>
        <input type="range" id="rngTol" min="0.5" max="10" step="0.5" value="2.5" oninput="updateParametros()">
      </div>

      <div class="slider-container">
        <label>Filtro EMA (alfa)</label>
        <span class="slider-val"><span id="lblAlfa">0.08</span></span>
        <input type="range" id="rngAlfa" min="0.01" max="0.5" step="0.01" value="0.08" oninput="updateParametros()">
      </div>

      <div class="slider-container">
        <label>Tempo de assentamento</label>
        <span class="slider-val"><span id="lblAssent">600</span> ms</span>
        <input type="range" id="rngAssent" min="200" max="1500" step="50" value="600" oninput="updateParametros()">
      </div>

      <div style="background:var(--bg);padding:12px;border-radius:8px;border:1px solid var(--line);margin-bottom:18px;text-align:left;font-size:.85rem;color:var(--muted)">
        Zona morta: <b style="color:var(--primary)" id="lblTolZona">--</b> ·
        Saída: <b style="color:var(--primary)" id="lblTolSai">--</b> ·
        Constante de tempo τ ≈ <b style="color:var(--primary)" id="lblTau">--</b> ms
      </div>

      <p style="color:var(--muted);font-size:.85rem;margin-bottom:14px;text-align:left">
        Offsets salvos na NVS — CE: <b id="offCE">0</b> | CD: <b id="offCD">0</b> | BE: <b id="offBE">0</b> | BD: <b id="offBD">0</b>
      </p>

      <button class="btn btn-cal" style="width:100%" onclick="executarCalibracaoWeb()">RECALIBRAR OFFSETS DOS LDRs</button>
    </div>
  </div>

  <a href__="/logout" class="foot">Sair com segurança</a>
</div>

<script>
const ESTADOS = ["CALIBRANDO","ASSENTANDO","AVALIANDO","MOVENDO_AZ","MOVENDO_EL","ALINHADO","LIMITE","NOITE","MANUAL"];
const fsmMap = document.getElementById('fsmMap');
ESTADOS.forEach(e => {
  const d = document.createElement('div');
  d.className = 'pill';
  d.id = 'pill-' + e;
  d.innerText = e.replace('_',' ');
  fsmMap.appendChild(d);
});

function openTab(id, el){
  document.querySelectorAll('.tab-content').forEach(t => t.classList.remove('active'));
  document.querySelectorAll('.tab-btn').forEach(b => b.classList.remove('active'));
  document.getElementById(id).classList.add('active');
  el.classList.add('active');
}

const MAXP = 20;
function criarGrafico(id, cor, minV, maxV){
  const ctx = document.getElementById(id).getContext('2d');
  return new Chart(ctx, {
    type:'line',
    data:{ labels:Array(MAXP).fill(''),
      datasets:[{ data:Array(MAXP).fill(0), borderColor:cor, borderWidth:2, pointRadius:0,
                  tension:0.3, fill:true, backgroundColor:cor+'15' }]},
    options:{ responsive:true, maintainAspectRatio:false, animation:false,
      plugins:{legend:{display:false}},
      scales:{ x:{display:false},
               y:{grid:{color:'#334155'}, ticks:{color:'#94a3b8', font:{size:10}}, min:minV, max:maxV} }}
  });
}
const cCE = criarGrafico('chartCE','#38bdf8',0,4095);
const cCD = criarGrafico('chartCD','#f59e0b',0,4095);
const cBE = criarGrafico('chartBE','#10b981',0,4095);
const cBD = criarGrafico('chartBD','#ec4899',0,4095);
const cPH = criarGrafico('chartPosH','#8b5cf6',15,165);
const cPV = criarGrafico('chartPosV','#ef4444',5,90);

function push(ch, v, txtId){
  ch.data.datasets[0].data.push(v);
  ch.data.datasets[0].data.shift();
  ch.update();
  if(txtId) document.getElementById(txtId).innerText = v;
}

/* ---------- Three.js ---------- */
const container = document.getElementById('canvas3d');
const scene = new THREE.Scene();
scene.background = new THREE.Color(0x1a2942);
const camera = new THREE.PerspectiveCamera(45, container.clientWidth/container.clientHeight, 0.1, 1000);
camera.position.set(0,8,14);
camera.lookAt(0,1.5,0);
const renderer = new THREE.WebGLRenderer({antialias:true});
renderer.setSize(container.clientWidth, container.clientHeight);
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
container.appendChild(renderer.domElement);

const plane = new THREE.Mesh(new THREE.PlaneGeometry(30,30),
  new THREE.MeshStandardMaterial({color:0x223655, roughness:0.9}));
plane.rotation.x = -Math.PI/2; plane.position.y = -1.5; plane.receiveShadow = true;
scene.add(plane);
const grid = new THREE.GridHelper(30,30,0x475569,0x334155);
grid.position.y = -1.49; scene.add(grid);
scene.add(new THREE.AmbientLight(0xffffff,0.7));

const sunMesh = new THREE.Mesh(new THREE.SphereGeometry(0.8,32,32),
  new THREE.MeshBasicMaterial({color:0xffe600}));
scene.add(sunMesh);
const sunLight = new THREE.DirectionalLight(0xfffaea,1.8);
sunLight.castShadow = true;
sunLight.shadow.mapSize.width = 2048;
sunLight.shadow.mapSize.height = 2048;
scene.add(sunLight);

const distSol = 9;
const beamGeo = new THREE.CylinderGeometry(3,3,distSol,32,1,true);
beamGeo.translate(0,distSol/2,0);
const beam = new THREE.Mesh(beamGeo, new THREE.MeshBasicMaterial({
  color:0xfffaea, transparent:true, opacity:0.05,
  blending:THREE.AdditiveBlending, depthWrite:false, side:THREE.DoubleSide}));
scene.add(beam);

const matChassi  = new THREE.MeshStandardMaterial({color:0x1e2228, roughness:0.4, metalness:0.3});
const matDetalhe = new THREE.MeshStandardMaterial({color:0x111317, roughness:0.3, metalness:0.5});
const matPainel  = new THREE.MeshStandardMaterial({color:0x2b303a, roughness:0.5, metalness:0.2});

const baseFixa = new THREE.Group();
baseFixa.position.y = -1.5;
const corpoBase = new THREE.Mesh(new THREE.BoxGeometry(2.2,0.8,2.2), matChassi);
corpoBase.position.y = 0.4; corpoBase.castShadow = corpoBase.receiveShadow = true;
baseFixa.add(corpoBase);
[[-1.1,-1.1],[1.1,-1.1],[-1.1,1.1],[1.1,1.1]].forEach(p => {
  const pe = new THREE.Mesh(new THREE.CylinderGeometry(0.25,0.4,0.5,16), matChassi);
  pe.position.set(p[0],0.2,p[1]); pe.castShadow = pe.receiveShadow = true;
  baseFixa.add(pe);
});
const torre = new THREE.Mesh(new THREE.CylinderGeometry(0.9,1.1,0.8,32), matChassi);
torre.position.y = 1.2; torre.castShadow = torre.receiveShadow = true;
baseFixa.add(torre);
scene.add(baseFixa);

const grupoAz = new THREE.Group();
grupoAz.position.y = 0.1; scene.add(grupoAz);
const cabeca = new THREE.Mesh(new THREE.CylinderGeometry(0.85,0.85,0.9,32), matDetalhe);
cabeca.castShadow = cabeca.receiveShadow = true; grupoAz.add(cabeca);
const bracos = new THREE.Mesh(new THREE.BoxGeometry(1.6,0.8,1.0), matChassi);
bracos.position.y = 0.5; bracos.castShadow = bracos.receiveShadow = true; grupoAz.add(bracos);

const grupoEl = new THREE.Group();
grupoEl.position.y = 0.9; grupoAz.add(grupoEl);
const junta = new THREE.Mesh(new THREE.CylinderGeometry(0.35,0.35,1.4,24), matDetalhe);
junta.rotation.z = Math.PI/2; junta.castShadow = true; grupoEl.add(junta);
const suporte = new THREE.Mesh(new THREE.BoxGeometry(0.8,0.6,0.8), matChassi);
suporte.position.y = 0.3; suporte.castShadow = true; grupoEl.add(suporte);

const placa = new THREE.Group();
placa.position.y = 0.6; grupoEl.add(placa);
const shape = new THREE.Shape();
shape.moveTo(-2.2,-1.2); shape.lineTo(2.2,-1.2); shape.lineTo(3.0,-0.4); shape.lineTo(3.0,0.8);
shape.lineTo(2.0,1.6); shape.lineTo(-2.0,1.6); shape.lineTo(-3.0,0.8); shape.lineTo(-3.0,-0.4);
shape.closePath();
const placaMesh = new THREE.Mesh(new THREE.ExtrudeGeometry(shape,
  {depth:0.1, bevelEnabled:true, bevelSegments:2, steps:1, bevelSize:0.03, bevelThickness:0.03}), matPainel);
placaMesh.rotation.x = Math.PI/2;
placaMesh.castShadow = placaMesh.receiveShadow = true;
placa.add(placaMesh);
const divisor = new THREE.Mesh(new THREE.CylinderGeometry(0.3,0.4,0.7,4), matDetalhe);
divisor.position.set(0,0.35,-0.8); divisor.rotation.y = Math.PI/4; divisor.castShadow = true;
placa.add(divisor);

(function render3D(){
  requestAnimationFrame(render3D);
  renderer.render(scene, camera);
})();

function atualizarPosicao3D(az, el){
  const radAz = (az - 90) * Math.PI/180;
  const radEl = (el - 90) * Math.PI/180;
  grupoAz.rotation.y = radAz;
  grupoEl.rotation.x = radEl;

  const normal = new THREE.Vector3(0,1,0);
  normal.applyEuler(new THREE.Euler(radEl,0,0,'XYZ'));
  normal.applyEuler(new THREE.Euler(0,radAz,0,'XYZ'));
  const dir = normal.clone().normalize();

  const origem = new THREE.Vector3();
  grupoEl.getWorldPosition(origem);

  sunMesh.position.copy(origem).add(normal.multiplyScalar(distSol));
  sunLight.position.copy(sunMesh.position);
  sunLight.target = baseFixa;

  beam.position.copy(origem);
  beam.quaternion.setFromUnitVectors(new THREE.Vector3(0,1,0), dir);
}

window.addEventListener('resize', () => {
  if(container.clientWidth > 0){
    camera.aspect = container.clientWidth/container.clientHeight;
    camera.updateProjectionMatrix();
    renderer.setSize(container.clientWidth, container.clientHeight);
  }
});

/* ---------- Telemetria ---------- */
let userEditing = false;
let timerEnvio = null;

function updateData(){
  fetch('/dados').then(r => r.json()).then(d => {
    push(cCE,d.ce,'txtCE'); push(cCD,d.cd,'txtCD');
    push(cBE,d.be,'txtBE'); push(cBD,d.bd,'txtBD');
    push(cPH,d.posH,'txtPosH'); push(cPV,d.posV,'txtPosV');

    document.getElementById('estadoTxt').innerText = d.estado;
    ESTADOS.forEach(e => {
      document.getElementById('pill-'+e).classList.toggle('on', e === d.estado);
    });

    document.getElementById('errH').innerText = (d.errH*100).toFixed(1) + ' %';
    document.getElementById('errV').innerText = (d.errV*100).toFixed(1) + ' %';
    document.getElementById('luz').innerText = d.luz;
    document.getElementById('passo').innerText = d.passo + '° / ' + d.acionamentos;
    document.getElementById('posTxt').innerText = 'H ' + d.posH + '° · V ' + d.posV + '°';

    let m = d.manual ? 'MANUAL' : 'AUTOMÁTICO';
    if(!d.manual) m += d.umEixo ? ' · 1 EIXO' : ' · 2 EIXOS';
    document.getElementById('modoTxt').innerText = m;

    document.getElementById('btnAuto').className = d.manual ? 'btn btn-off' : 'btn btn-on';
    document.getElementById('btnMan').className  = d.manual ? 'btn btn-on'  : 'btn btn-off';
    document.getElementById('btn1Eixo').className  = d.umEixo ? 'btn btn-on' : 'btn btn-off';
    document.getElementById('btn2Eixos').className = d.umEixo ? 'btn btn-off': 'btn btn-on';

    document.getElementById('lblTolZona').innerText = (d.tolEntra*100).toFixed(1) + ' %';
    document.getElementById('lblTolSai').innerText  = (d.tolSai*100).toFixed(1) + ' %';
    document.getElementById('lblTau').innerText     = Math.round(20/d.alfa);
    document.getElementById('offCE').innerText = d.offCE;
    document.getElementById('offCD').innerText = d.offCD;
    document.getElementById('offBE').innerText = d.offBE;
    document.getElementById('offBD').innerText = d.offBD;

    if(!userEditing){
      document.getElementById('rngTol').value    = (d.tolEntra*100).toFixed(1);
      document.getElementById('lblTol').innerText= (d.tolEntra*100).toFixed(1);
      document.getElementById('rngAlfa').value   = d.alfa;
      document.getElementById('lblAlfa').innerText = d.alfa.toFixed(2);
      document.getElementById('rngAssent').value = d.assent;
      document.getElementById('lblAssent').innerText = d.assent;
    }

    if(!d.manual){
      document.getElementById('rngH').value = d.posH;
      document.getElementById('rngV').value = d.posV;
      document.getElementById('lblH').innerText = d.posH;
      document.getElementById('lblV').innerText = d.posV;
    }

    atualizarPosicao3D(d.posH, d.posV);
  }).catch(() => {});
}

function setModo(m){ fetch('/setModo?manual='+m); setTimeout(updateData,120); }
function setEixos(e){ fetch('/setEixos?um='+e); setTimeout(updateData,120); }

function updateSliders(){
  const h = document.getElementById('rngH').value;
  const v = document.getElementById('rngV').value;
  document.getElementById('lblH').innerText = h;
  document.getElementById('lblV').innerText = v;
  if(timerEnvio !== null) return;
  timerEnvio = setTimeout(() => {
    fetch(`/controlManual?h=${h}&v=${v}`);
    timerEnvio = null;
  }, 100);
}

function updateParametros(){
  userEditing = true;
  const tol = document.getElementById('rngTol').value;
  const alfa = document.getElementById('rngAlfa').value;
  const assent = document.getElementById('rngAssent').value;

  document.getElementById('lblTol').innerText = tol;
  document.getElementById('lblAlfa').innerText = alfa;
  document.getElementById('lblAssent').innerText = assent;

  fetch(`/setParametros?tol=${tol}&alfa=${alfa}&assent=${assent}`);
  setTimeout(() => { userEditing = false; }, 1500);
}

function executarCalibracaoWeb(){
  fetch('/calibrar');
  alert('Calibração iniciada (1,5 s). Mantenha iluminação uniforme sobre os 4 LDRs.');
}

setInterval(updateData, 200);
</script>
</body>
</html>
)rawliteral";

// ==========================================================
// JSON DE TELEMETRIA
// ==========================================================
inline void enviarDadosJSON() {
  if (!autenticado) { server.send(401, "application/json", "{}"); return; }

  char jsonBuffer[640];
  snprintf(jsonBuffer, sizeof(jsonBuffer),
    "{\"ce\":%d,\"cd\":%d,\"be\":%d,\"bd\":%d,\"posH\":%d,\"posV\":%d,"
    "\"manual\":%d,\"umEixo\":%d,\"estado\":\"%s\","
    "\"errH\":%.4f,\"errV\":%.4f,\"luz\":%d,\"passo\":%d,\"acionamentos\":%u,"
    "\"tolEntra\":%.4f,\"tolSai\":%.4f,\"alfa\":%.2f,\"assent\":%u,"
    "\"offCE\":%d,\"offCD\":%d,\"offBE\":%d,\"offBD\":%d,\"luzMin\":%d}",
    val[LDR_CE], val[LDR_CD], val[LDR_BE], val[LDR_BD],
    posicaoAzimutal, posicaoVertical,
    modoManualAtivo ? 1 : 0, modoUmEixo ? 1 : 0,
    nomeEstado(estadoAtual),
    errH, errV, luzTotal, passoAtual, (unsigned)acionamentos,
    tolEntra, tolSai, alfaFiltro, (unsigned)tAssentamentoMs,
    offset[LDR_CE], offset[LDR_CD], offset[LDR_BE], offset[LDR_BD],
    LUZ_MIN_SOMA);

  server.send(200, "application/json", jsonBuffer);
}

#endif // WEB_SERVER_H