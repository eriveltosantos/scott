/*******************************************************************************
* Master Kit - Conversando com o ESP8266
* Conexao WebSocket nativa com o Robo Scott (scott_robo.c) e controle por joystick
*******************************************************************************/

#include "SoftwareSerial.h"
#include <math.h>
#include <stdlib.h>
#include <stdio.h>

//Joystick
const int VRX = A4;
const int VRY = A5;
const int SW = 2;
int leitura_botao = 0, leitura_VRX, leitura_VRY;
int centroVRX = 512, centroVRY = 512;


SoftwareSerial ESP_Serial(10, 11); // RX = 10, TX = 11 (conforme circuito Master Kit)

// Credenciais e endereço do AP gerado pelo scott_robo.c
const char WIFI_SSID[] = "Scott-89:B9";
const char WIFI_PASS[] = "Lucas@15";
const char ROBO_IP[]   = "192.168.4.1";
const int  ROBO_PORT   = 80;

// Handshake WebSocket RFC 6455 para o endpoint /ws do ESPAsyncWebServer
const char WS_HANDSHAKE[] =
  "GET /ws HTTP/1.1\r\n"
  "Host: 192.168.4.1\r\n"
  "Upgrade: websocket\r\n"
  "Connection: Upgrade\r\n"
  "Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n"
  "Sec-WebSocket-Version: 13\r\n"
  "\r\n";

bool modoTransparente = false;

void enviaComandoWebSocket(const char* json);

const long BAUD_ESP = 38400;
const unsigned long TIMEOUT_SEM_TELEMETRIA_MS = 10000;
unsigned long tUltimoRx = 0;
unsigned long tUltimoFechaChave = 0;
unsigned long tUltimoEnvioGlobal = 0;
uint16_t conexaoAtualId = 0;

// Le 1 byte da ESP_Serial e atualiza tUltimoRx e tUltimoFechaChave
char leByteESP() {
  char c = (char)ESP_Serial.read();
  tUltimoRx = millis();
  if (c == '}') {
    tUltimoFechaChave = tUltimoRx;
  }
  return c;
}

// Descarta rapidamente bytes pendentes sem bloquear no Serial.write(9600)
void drenaSerial(unsigned long maxMs = 150) {
  unsigned long t = millis();
  while (millis() - t < maxMs) {
    if (ESP_Serial.available()) {
      leByteESP();
    }
  }
}

// Drena bytes antigos do buffer RX e aproveita janela recem-aberta apos '}' ou aguarda
// o proximo fim de pacote JSON de telemetria ('}' seguido de 3 ms de silencio).
void aguardaJanelaSilencioESP() {
  while (ESP_Serial.available()) {
    leByteESP();
  }
  unsigned long silencio = millis() - tUltimoRx;
  unsigned long desdeFechaChave = millis() - tUltimoFechaChave;
  if (silencio >= 3 && desdeFechaChave >= 3 && desdeFechaChave <= 20) {
    return;
  }
  unsigned long tInicio = millis();
  bool viuFimJson = false;
  while (millis() - tInicio < 95) {
    while (ESP_Serial.available()) {
      char c = leByteESP();
      if (c == '}') viuFimJson = true;
    }
    if (viuFimJson && (millis() - tUltimoRx >= 3)) {
      return;
    }
  }
}

// Aguarda um token na resposta do ESP8266 e drena os bytes finais por drenaFinalMs
bool aguardaTokenESP(const char* tokenSucesso, unsigned long timeoutMs, unsigned long drenaFinalMs = 50) {
  char janela[16];
  memset(janela, 0, sizeof(janela));
  size_t tamToken = tokenSucesso ? strlen(tokenSucesso) : 0;

  unsigned long t = millis();
  while (millis() - t < timeoutMs) {
    if (ESP_Serial.available()) {
      char c = leByteESP();
      Serial.write((uint8_t)c);

      if (tamToken > 0 && tamToken < sizeof(janela)) {
        memmove(janela, janela + 1, tamToken - 1);
        janela[tamToken - 1] = c;
        janela[tamToken] = '\0';
        if (strcmp(janela, tokenSucesso) == 0) {
          unsigned long tFim = millis();
          while (millis() - tFim < drenaFinalMs) {
            if (ESP_Serial.available()) {
              Serial.write((uint8_t)leByteESP());
            }
          }
          return true;
        }
      }
    }
  }
  return false;
}

// Envia comando AT e aguarda token esperado (ex: "OK") ou timeout estrito
bool enviaAT(const char* cmd, unsigned long timeoutMs, const char* tokenSucesso = "OK") {
  drenaSerial(50);
  Serial.print(F(">> "));
  Serial.println(cmd);
  ESP_Serial.println(cmd);
  return aguardaTokenESP(tokenSucesso, timeoutMs, 50);
}

// Reset de hardware do ESP8266 (pino RST ligado ao pino 4). Nunca em nivel alto: o modulo e de 3,3 V.
const int PINO_RST_ESP = 4;
void resetaHardwareESP() {
  pinMode(PINO_RST_ESP, OUTPUT);
  digitalWrite(PINO_RST_ESP, LOW);
  delay(100);
  pinMode(PINO_RST_ESP, INPUT);
  delay(2500);  // aguarda o boot do modulo
}

// Envia sequencia de saida do modo transparente respeitando o tempo de guarda de 1 s (sem CR/LF)
void saiModoTransparente() {
  delay(1100);
  ESP_Serial.print(F("+++"));
  delay(1100);
  drenaSerial(100);
}

// Garante o ESP8266 em 38400 bps (necessario para absorver a telemetria sem saturar) e em modo de comando limpo
void sincronizaBaudESP() {
  ESP_Serial.begin(BAUD_ESP);
  ESP_Serial.println();
  drenaSerial(100);

  bool ok = enviaAT("AT", 800, "OK");
  if (!ok) ok = enviaAT("AT", 800, "OK");

  if (!ok) {
    // Fallback caso o pino 4 (RST) nao tenha resetado e o modulo ainda esteja em modo transparente a 38400
    saiModoTransparente();
    ok = enviaAT("AT", 800, "OK");
  }

  if (!ok) {
    // Fallback caso o modulo esteja em 9600 (ex.: fabrica ou teste anterior): migra para 38400
    ESP_Serial.begin(9600);
    drenaSerial(100);
    if (!enviaAT("AT", 800, "OK")) {
      saiModoTransparente();
      ok = enviaAT("AT", 800, "OK");
    } else {
      ok = true;
    }

    if (ok) {
      enviaAT("AT+UART_DEF=38400,8,1,0,0", 1000, "OK");
      enviaAT("AT+CIOBAUD=38400", 1000, "OK");
      delay(200);
    }

    ESP_Serial.begin(BAUD_ESP);
    drenaSerial(200);
    enviaAT("AT", 1000, "OK");
  }

  enviaAT("ATE0", 1000, "OK");
  enviaAT("AT+CIPMODE=0", 1000, "OK");
}

// Escreve um frame na SoftwareSerial mascarando PCIE0 (pino 10) para a telemetria nao interromper o TX
void escreveESPProtegido(const uint8_t* dados, size_t tamanho) {
  uint8_t oldPCICR = PCICR;
  PCICR &= ~_BV(PCIE0);
  ESP_Serial.write(dados, tamanho);
  PCIFR |= _BV(PCIF0);
  PCICR = oldPCICR;
}

// Envia bytes via TCP (suporta Modo Transparente CIPMODE=1 e fallback CIPSEND=<len>)
bool enviaBytesTCP(const uint8_t* dados, size_t tamanho, bool drenarApos = true) {
  aguardaJanelaSilencioESP();

  if (modoTransparente) {
    escreveESPProtegido(dados, tamanho);
    if (drenarApos) {
      drenaSerial(25);
    }
    return true;
  }

  // Fallback caso CIPMODE=1 não esteja ativo
  ESP_Serial.print(F("AT+CIPSEND="));
  ESP_Serial.println(tamanho);

  unsigned long t = millis();
  bool promptRecebido = false;
  while (millis() - t < 2500) {
    if (ESP_Serial.available()) {
      char c = leByteESP();
      if (c == '>') {
        promptRecebido = true;
        break;
      }
    }
  }

  if (!promptRecebido) {
    Serial.println(F("\n[ERRO] ESP8266 nao retornou '>'."));
    return false;
  }

  escreveESPProtegido(dados, tamanho);

  if (drenarApos) {
    drenaSerial(150);
  }
  return true;
}

const unsigned long INTERVALO_MIN_MS = 180; // nunca envia mais rapido para nao colidir com a telemetria

// Converte a posicao do joystick em degraus de velocidade (55..100%) e 8 setores de 45 graus,
// evitando duty cycles baixos de PWM (que apitam/travam os motores) e enviando so em mudancas.
void calculaVelocidade(int leitura_VRX, int leitura_VRY){
  static int ultimaVel = 0;
  static int ultimoAngulo = 0;
  static unsigned long tUltimoEnvio = 0;
  static uint8_t paradasRestantes = 0;
  static bool confirmarMovimento = false;
  static uint16_t ultimaConexaoId = 0;

  if (ultimaConexaoId != conexaoAtualId) {
    ultimaConexaoId = conexaoAtualId;
    ultimaVel = 0;
    ultimoAngulo = 0;
    tUltimoEnvio = 0;
    paradasRestantes = 0;
    confirmarMovimento = false;
  }

  const int zonaMorta = 45;
  const int deslocamentoMaximo = 505;
  int eixoX = leitura_VRX - centroVRX;
  int eixoY = centroVRY - leitura_VRY;
  unsigned long agora = millis();

  if (abs(eixoX) <= zonaMorta && abs(eixoY) <= zonaMorta) {
    confirmarMovimento = false;
    if (ultimaVel != 0) {
      if ((agora - tUltimoEnvio >= INTERVALO_MIN_MS) &&
          (agora - tUltimoEnvioGlobal >= INTERVALO_MIN_MS)) {
        enviaComandoWebSocket("{\"velocidade\":0,\"angulo\":0}");
        ultimaVel = 0;
        ultimoAngulo = 0;
        tUltimoEnvio = millis();
        paradasRestantes = 2;
      }
    } else if (paradasRestantes > 0 &&
               (agora - tUltimoEnvio >= 250) &&
               (agora - tUltimoEnvioGlobal >= INTERVALO_MIN_MS)) {
      enviaComandoWebSocket("{\"velocidade\":0,\"angulo\":0}");
      tUltimoEnvio = millis();
      paradasRestantes--;
    }
    return;
  }

  paradasRestantes = 0;

  float distancia = sqrtf((float)eixoX * eixoX + (float)eixoY * eixoY);
  float fracao = (distancia - zonaMorta) / (float)(deslocamentoMaximo - zonaMorta);
  if (fracao < 0.0f) fracao = 0.0f;
  if (fracao > 1.0f) fracao = 1.0f;
  int degrau = (int)(fracao * 3.99f); // 0..3 -> degraus 55, 70, 85, 100
  int velocidade = 55 + degrau * 15;

  float anguloGraus = atan2f((float)eixoY, (float)eixoX) * 180.0f / 3.14159265f;
  if (anguloGraus < 0) anguloGraus += 360.0f;
  int anguloBruto = (int)lroundf(anguloGraus);
  if (anguloBruto >= 360) anguloBruto -= 360;
  int angulo = (((anguloBruto + 22) / 45) * 45) % 360;

  bool mudou = (velocidade != ultimaVel || angulo != ultimoAngulo);

  if (mudou) {
    if ((agora - tUltimoEnvio >= INTERVALO_MIN_MS) &&
        (agora - tUltimoEnvioGlobal >= INTERVALO_MIN_MS)) {
      char comando[48];
      snprintf(comando, sizeof(comando),
               "{\"velocidade\":%d,\"angulo\":%d}", velocidade, angulo);
      enviaComandoWebSocket(comando);
      ultimaVel = velocidade;
      ultimoAngulo = angulo;
      tUltimoEnvio = millis();
      confirmarMovimento = true;
    }
  } else if (confirmarMovimento &&
             (agora - tUltimoEnvio >= 300) &&
             (agora - tUltimoEnvioGlobal >= INTERVALO_MIN_MS)) {
    char comando[48];
    snprintf(comando, sizeof(comando),
             "{\"velocidade\":%d,\"angulo\":%d}", velocidade, angulo);
    enviaComandoWebSocket(comando);
    tUltimoEnvio = millis();
    confirmarMovimento = false;
  }
}

// Monta e envia um frame WebSocket RFC 6455 (FIN=1, Opcode=0x1 Texto, MASK=1)
void enviaComandoWebSocket(const char* json) {
  size_t len = strlen(json);
  uint8_t frame[64];
  if (len > sizeof(frame) - 6) return;

  frame[0] = 0x81;                // FIN (0x80) + Opcode Texto (0x01)
  frame[1] = 0x80 | (uint8_t)len; // Bit MASK (0x80) + tamanho do payload

  const uint8_t mask[4] = { 0x11, 0x22, 0x33, 0x44 };
  frame[2] = mask[0];
  frame[3] = mask[1];
  frame[4] = mask[2];
  frame[5] = mask[3];

  for (size_t i = 0; i < len; i++) {
    frame[6 + i] = (uint8_t)(json[i] ^ mask[i % 4]);
  }

  enviaBytesTCP(frame, 6 + len, true);
  tUltimoEnvioGlobal = millis();
  Serial.print(F("[WS] "));
  Serial.println(json);
}

// Sequencia completa: ESP8266 -> Wi-Fi -> TCP -> handshake WebSocket
void conectaRobo() {
  if (conexaoAtualId > 0) {
    saiModoTransparente();
    enviaAT("AT+CIPCLOSE", 800, "OK");
  }
  modoTransparente = false;

  Serial.println(F("\n=============================================="));
  Serial.println(F("1. Inicializando ESP8266..."));
  resetaHardwareESP();
  sincronizaBaudESP();
  enviaAT("AT+CWMODE=1", 1500, "OK");

  Serial.println(F("\n2. Conectando ao Wi-Fi do Robo (Scott-89:B9)..."));
  char cmdWifi[64];
  snprintf(cmdWifi, sizeof(cmdWifi), "AT+CWJAP=\"%s\",\"%s\"", WIFI_SSID, WIFI_PASS);
  if (!enviaAT(cmdWifi, 15000, "OK")) {
    Serial.println(F("\n[AVISO] Retentando conexao Wi-Fi..."));
    enviaAT(cmdWifi, 15000, "OK");
  }
  delay(500);
  drenaSerial(300);

  Serial.println(F("\n3. Conectando via TCP ao Robo (192.168.4.1:80)..."));
  enviaAT("AT+CIPMUX=0", 1500, "OK");

  char cmdTcp[64];
  snprintf(cmdTcp, sizeof(cmdTcp), "AT+CIPSTART=\"TCP\",\"%s\",%d", ROBO_IP, ROBO_PORT);
  if (!enviaAT(cmdTcp, 5000, "OK")) {
    enviaAT("AT+CIPCLOSE", 1000, "OK");
    enviaAT(cmdTcp, 5000, "OK");
  }
  delay(200);
  drenaSerial(100);

  // Ativa o modo transparente antes do handshake (enquanto o robô ainda não envia telemetria)
  if (enviaAT("AT+CIPMODE=1", 1500, "OK") && enviaAT("AT+CIPSEND", 2000, ">")) {
    delay(50);
    modoTransparente = true;
    Serial.println(F("\n[OK] Modo transparente ativo!"));
  } else {
    modoTransparente = false;
    Serial.println(F("\n[INFO] Usando modo de pacotes CIPSEND."));
  }

  Serial.println(F("\n4. Realizando Handshake WebSocket (/ws)..."));
  bool enviado = enviaBytesTCP((const uint8_t*)WS_HANDSHAKE, strlen(WS_HANDSHAKE), false);
  bool handshakeOk = enviado && aguardaTokenESP("101", 2500, 250);
  if (handshakeOk) {
    Serial.println(F("\n[OK] WebSocket conectado; controle pelo joystick ativo."));
  } else {
    Serial.println(F("\n[ERRO] Handshake WebSocket nao retornou HTTP 101."));
  }

  conexaoAtualId++;
  unsigned long agora = millis();
  tUltimoRx = agora;
  tUltimoEnvioGlobal = agora;
}

void calibraCentroJoystick() {
  long somaX = 0, somaY = 0;
  const int amostras = 16;
  for (int i = 0; i < amostras; i++) {
    somaX += analogRead(VRX);
    somaY += analogRead(VRY);
    delay(5);
  }
  int mediaX = (int)(somaX / amostras);
  int mediaY = (int)(somaY / amostras);
  centroVRX = (mediaX >= 350 && mediaX <= 670) ? mediaX : 512;
  centroVRY = (mediaY >= 350 && mediaY <= 670) ? mediaY : 512;
}

void setup() {
  Serial.begin(9600);
  delay(1000);

  //joystick
  pinMode(VRX, INPUT);
  pinMode(VRY, INPUT);
  pinMode(SW, INPUT_PULLUP);
  calibraCentroJoystick();

  conectaRobo();
}

void loop() {
  while (ESP_Serial.available()) {
    leByteESP();
  }

  //Leitura do Joystick
  leitura_VRX = analogRead(VRX);
  leitura_VRY = analogRead(VRY);
  leitura_botao = digitalRead(SW);
  calculaVelocidade(leitura_VRX, leitura_VRY);

  // Drena continuamente por 10 ms entre leituras do joystick para evitar overflow na SoftwareSerial
  drenaSerial(10);

  // O robo transmite telemetria continuamente; silencio prolongado = conexao caiu
  if (millis() - tUltimoRx > TIMEOUT_SEM_TELEMETRIA_MS) {
    Serial.println(F("\n[AVISO] Sem telemetria; reconectando..."));
    conectaRobo();
  }

 /*  Serial.print("Leitura em VRX: ");
  Serial.print("\t");
  Serial.print(leitura_VRX);
  Serial.print("\t");
  Serial.print("Leitura em VRY: ");
  Serial.print("\t");
  Serial.print(leitura_VRY);
  Serial.print("\t");
  Serial.print("Leitura do botao: ");
  Serial.println(leitura_botao); */

}
