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

// Descarta rapidamente bytes pendentes sem bloquear no Serial.write(9600)
void drenaSerial(unsigned long maxMs = 150) {
  unsigned long t = millis();
  while (millis() - t < maxMs) {
    if (ESP_Serial.available()) {
      ESP_Serial.read();
    }
  }
}

// Envia comando AT e aguarda token esperado (ex: "OK") ou timeout estrito
bool enviaAT(const char* cmd, unsigned long timeoutMs, const char* tokenSucesso = "OK") {
  drenaSerial(50);
  Serial.print(F(">> "));
  Serial.println(cmd);
  ESP_Serial.println(cmd);

  char janela[16];
  memset(janela, 0, sizeof(janela));
  size_t tamToken = tokenSucesso ? strlen(tokenSucesso) : 0;

  unsigned long t = millis();
  while (millis() - t < timeoutMs) {
    if (ESP_Serial.available()) {
      char c = (char)ESP_Serial.read();
      Serial.write(c);

      if (tamToken > 0 && tamToken < sizeof(janela)) {
        memmove(janela, janela + 1, tamToken - 1);
        janela[tamToken - 1] = c;
        janela[tamToken] = '\0';
        if (strcmp(janela, tokenSucesso) == 0) {
          // Drena o \r\n restante da resposta
          unsigned long tFim = millis();
          while (millis() - tFim < 50) {
            if (ESP_Serial.available()) Serial.write(ESP_Serial.read());
          }
          return true;
        }
      }
    }
  }
  return false;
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

// Garante o ESP8266 em BAUD_ESP: tenta o baud alto (ja gravado) e, se nao responder, migra de 9600
void configuraBaudESP() {
  ESP_Serial.begin(BAUD_ESP);
  ESP_Serial.print(F("+++"));  // sai de eventual modo transparente deixado pela execucao anterior
  delay(1100);
  ESP_Serial.println();
  delay(200);
  drenaSerial(200);
  if (enviaAT("AT", 500, "OK")) return;
  ESP_Serial.begin(9600);
  ESP_Serial.print(F("AT+CIOBAUD="));
  ESP_Serial.println(BAUD_ESP);
  delay(300);
  ESP_Serial.begin(BAUD_ESP);
  drenaSerial(200);
}

// Garante que o ESP8266 saia de eventual modo transparente/conexão anterior
// caso o Arduino tenha sido resetado pelo Monitor Serial
void resetaEstadoESP() {
  ESP_Serial.print(F("+++"));
  delay(1100);
  ESP_Serial.println();
  delay(200);
  drenaSerial(200);

  enviaAT("AT", 1000, "OK");
  enviaAT("ATE0", 1000, "OK");
  enviaAT("AT+CIPMODE=0", 1000, "OK");
  enviaAT("AT+CIPCLOSE", 1000, "OK");
}

// Envia bytes via TCP (suporta Modo Transparente CIPMODE=1 e fallback CIPSEND=<len>)
bool enviaBytesTCP(const uint8_t* dados, size_t tamanho, bool aguardarResposta = false, unsigned long tempoRespostaMs = 600) {
  if (modoTransparente) {
    ESP_Serial.write(dados, tamanho);
    if (aguardarResposta) {
      unsigned long t = millis();
      while (millis() - t < tempoRespostaMs) {
        if (ESP_Serial.available()) {
          Serial.write(ESP_Serial.read());
        }
      }
    }
    return true;
  }

  // Fallback caso CIPMODE=1 não esteja ativo
  drenaSerial(100);
  ESP_Serial.print(F("AT+CIPSEND="));
  ESP_Serial.println(tamanho);

  unsigned long t = millis();
  bool promptRecebido = false;
  while (millis() - t < 2500) {
    if (ESP_Serial.available()) {
      char c = (char)ESP_Serial.read();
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

  for (size_t i = 0; i < tamanho; i++) {
    ESP_Serial.write(dados[i]);
    delay(1);
  }

  drenaSerial(aguardarResposta ? tempoRespostaMs : 150);
  return true;
}

// Envia o comando so quando muda, com reenvio periodico (mantem o robo ativo e reduz a carga no ESP8266)
const unsigned long INTERVALO_MIN_MS = 100;     // nunca envia mais rapido (acima disso o link com o robo cai)
const unsigned long INTERVALO_REENVIO_MS = 150;
void enviaSeMudou(const char* json) {
  static char ultimo[48] = "";
  static unsigned long tUltimo = 0;
  unsigned long decorrido = millis() - tUltimo;
  if (decorrido < INTERVALO_MIN_MS) return;
  if (strcmp(json, ultimo) == 0 && decorrido < INTERVALO_REENVIO_MS) return;
  strncpy(ultimo, json, sizeof(ultimo) - 1);
  tUltimo = millis();
  enviaComandoWebSocket(json);
}

// Converte a posicao do joystick em velocidade e angulo para o robo
void calculaVelocidade(int leitura_VRX, int leitura_VRY){
  const int centro = 505;
  const int zonaMorta = 20;
  const int velocidadeMaxima = 100;
  const int deslocamentoMaximo = 505;
  int eixoX = leitura_VRX - centro;
  int eixoY = centro - leitura_VRY;

  if (abs(eixoX) <= zonaMorta && abs(eixoY) <= zonaMorta) {
    enviaSeMudou("{\"velocidade\":0,\"angulo\":0}");
    return;
  }

  float distancia = sqrtf((float)eixoX * eixoX + (float)eixoY * eixoY);
  int velocidade = (int)(distancia * velocidadeMaxima / deslocamentoMaximo);
  if (velocidade > velocidadeMaxima) velocidade = velocidadeMaxima;

  float anguloGraus = atan2f((float)eixoY, (float)eixoX) * 180.0f / 3.14159265f;
  if (anguloGraus < 0) anguloGraus += 360.0f;
  int angulo = (int)lroundf(anguloGraus);
  if (angulo >= 360) angulo -= 360;

  char comando[48];
  snprintf(comando, sizeof(comando),
           "{\"velocidade\":%d,\"angulo\":%d}", velocidade, angulo);
  enviaSeMudou(comando);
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

  enviaBytesTCP(frame, 6 + len, false);
}

unsigned long tUltimoRx = 0;

// Sequencia completa: ESP8266 -> Wi-Fi -> TCP -> handshake WebSocket
void conectaRobo() {
  Serial.println(F("\n=============================================="));
  Serial.println(F("1. Inicializando ESP8266..."));
  resetaHardwareESP();
  configuraBaudESP();
  resetaEstadoESP();
  enviaAT("AT+CWMODE=1", 1500, "OK");

  Serial.println(F("\n2. Conectando ao Wi-Fi do Robo (Scott-89:B9)..."));
  char cmdWifi[64];
  snprintf(cmdWifi, sizeof(cmdWifi), "AT+CWJAP=\"%s\",\"%s\"", WIFI_SSID, WIFI_PASS);
  if (!enviaAT(cmdWifi, 10000, "OK")) {
    Serial.println(F("\n[AVISO] Retentando conexao Wi-Fi..."));
    enviaAT(cmdWifi, 10000, "OK");
  }
  delay(500);
  drenaSerial(300);

  Serial.println(F("\n3. Conectando via TCP ao Robo (192.168.4.1:80)..."));
  enviaAT("AT+CIPMUX=0", 1500, "OK");

  char cmdTcp[64];
  snprintf(cmdTcp, sizeof(cmdTcp), "AT+CIPSTART=\"TCP\",\"%s\",%d", ROBO_IP, ROBO_PORT);
  enviaAT(cmdTcp, 4000, "OK");

  // Ativa o modo transparente antes do handshake (enquanto o robô ainda não envia telemetria)
  if (enviaAT("AT+CIPMODE=1", 1500, "OK") && enviaAT("AT+CIPSEND", 2000, ">")) {
    modoTransparente = true;
    Serial.println(F("\n[OK] Modo transparente ativo!"));
  } else {
    modoTransparente = false;
    Serial.println(F("\n[INFO] Usando modo de pacotes CIPSEND."));
  }

  Serial.println(F("\n4. Realizando Handshake WebSocket (/ws)..."));
  if (enviaBytesTCP((const uint8_t*)WS_HANDSHAKE, strlen(WS_HANDSHAKE), true, 800)) {
    Serial.println(F("\n[OK] WebSocket conectado; controle pelo joystick ativo."));
  }

  Serial.println(F("\n--- Sequencia Finalizada com Sucesso! ---"));
  tUltimoRx = millis();
}

void setup() {
  Serial.begin(9600);
  delay(1000);

  //joystick
  pinMode(VRX, INPUT);
  pinMode(VRY, INPUT);
  pinMode(SW, INPUT_PULLUP);

  conectaRobo();
}

void loop() {


  //Leitura do Joystick
  leitura_VRX = analogRead(VRX);
  leitura_VRY = analogRead(VRY);
  leitura_botao = digitalRead(SW);
  calculaVelocidade(leitura_VRX, leitura_VRY);

  // Descarta telemetria recebida sem interromper o controle WebSocket
  while (ESP_Serial.available()) {
    ESP_Serial.read();
    tUltimoRx = millis();
  }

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

  delay(10); 

}
