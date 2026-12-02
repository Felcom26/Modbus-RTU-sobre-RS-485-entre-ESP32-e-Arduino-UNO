/*
 * ============================================================================
 *  ESCRAVO MODBUS RTU - Arduino UNO
 *
 *  Funções atendidas:
 *    01 (0x01) Lê bobinas              05 (0x05) Escreve 1 bobina
 *    02 (0x02) Lê contatos             15 (0x0F) Escreve várias bobinas
 *    03 (0x03) Lê saídas analógicas    06 (0x06) Escreve 1 saída analógica
 *    04 (0x04) Lê registradores        16 (0x10) Escreve várias saídas analógicas
 *
 *  Ligação do módulo MAX485:
 *    RO -> D10    DI -> D11    DE e RE (juntos) -> D2    VCC -> 5V   GND -> GND
 *
 *  Pinos do UNO ligados às tabelas:
 *    Bobinas 0..3            -> LEDs em D13 (da placa), D12, D8, A2
 *    Contatos 0..1           <- botões em D4 e D7 (para o GND)
 *    Saídas analógicas 0..3  -> LEDs com PWM em D3, D5, D6, D9 (0 a 255)
 *    Registradores 0..1      <- A0, A1      Registrador 2 = segundos ligado
 *
 *  Serial do RS485: 9600 bps, 8 bits, sem paridade, 1 stop (8N1)
 *  Serial USB (Monitor Serial): 115200 - mostra os bytes recebidos e enviados
 * ============================================================================
 */
#include <SoftwareSerial.h>

#define ID_ESCRAVO  1      // endereço deste escravo no barramento
#define PINO_DE     2      // HIGH = transmite, LOW = recebe

SoftwareSerial rs485(10, 11);   // RX, TX

// ---------------------- MEMÓRIA DO ESCRAVO (as 4 tabelas) --------------------
bool     bobinas[16];           // saídas digitais    -> funções 01, 05, 15
bool     contatos[16];          // entradas digitais  -> função 02
uint16_t saidasAnalogicas[16];  // registradores R/W  -> funções 03, 06, 16
uint16_t registradores[8];      // registradores R    -> função 04

// ------------------------------- BUFFERS --------------------------------------
uint8_t quadro[64];             // bytes recebidos do mestre
uint8_t tamanho = 0;
unsigned long tempoUltimoByte = 0;

uint8_t resposta[64];           // resposta montada para o mestre
uint8_t tamResp = 0;

// ------------------------- PINOS DAS SAÍDAS -----------------------------------
const uint8_t PINOS_BOBINAS[] = {13, 12, 8, A2};   // bobinas 0, 1, 2 e 3 (A2 como pino digital)
const uint8_t PINOS_PWM[]     = {3, 5, 6, 9};      // saídas analógicas 0, 1, 2 e 3

// ============================================================================
//  CRC-16 do Modbus: começa em 0xFFFF; para cada byte faz XOR e 8 deslocamentos.
//  Quando o bit que sai é 1, aplica XOR com 0xA001 (polinômio do Modbus).
// ============================================================================
uint16_t calculaCRC(uint8_t *dados, uint16_t n) {
  uint16_t crc = 0xFFFF;
  for (uint16_t i = 0; i < n; i++) {
    crc ^= dados[i];
    for (uint8_t b = 0; b < 8; b++) {
      if (crc & 1) crc = (crc >> 1) ^ 0xA001;
      else         crc = crc >> 1;
    }
  }
  return crc;
}

// Junta 2 bytes em um número de 16 bits (byte alto vem primeiro)
uint16_t le16(uint8_t pos) {
  return ((uint16_t)quadro[pos] << 8) | quadro[pos + 1];
}

// Mostra um quadro em hexadecimal no Monitor Serial
void mostra(const char *titulo, uint8_t *dados, uint16_t n) {
  Serial.print(titulo);
  for (uint16_t i = 0; i < n; i++) {
    Serial.print(' ');
    if (dados[i] < 0x10) Serial.print('0');
    Serial.print(dados[i], HEX);
  }
  Serial.println();
}

// ============================================================================
//  RESPOSTAS
// ============================================================================
// Exceção: função + 0x80 e o código do erro
//   01 = função não existe   02 = endereço não existe   03 = valor inválido
void respondeExcecao(uint8_t codigo) {
  resposta[1] = quadro[1] | 0x80;
  resposta[2] = codigo;
  tamResp = 3;
}

// Funções 05 e 06 respondem repetindo o pedido (eco).
// Funções 15 e 16 respondem com endereço inicial e quantidade.
// Nos dois casos são os 6 primeiros bytes do pedido.
void respondeEco() {
  for (uint8_t i = 0; i < 6; i++) resposta[i] = quadro[i];
  tamResp = 6;
}

void enviaResposta() {
  uint16_t crc = calculaCRC(resposta, tamResp);
  resposta[tamResp++] = crc & 0xFF;     // CRC vai com o byte BAIXO primeiro
  resposta[tamResp++] = crc >> 8;

  digitalWrite(PINO_DE, HIGH);          // MAX485 em modo transmissão
  rs485.write(resposta, tamResp);       // SoftwareSerial só retorna depois do último bit
  digitalWrite(PINO_DE, LOW);           // volta a escutar o barramento

  mostra("TX:", resposta, tamResp);
}

// ============================================================================
//  FUNÇÕES MODBUS
// ============================================================================
// 01 e 02 - leitura de bits. Cada byte da resposta leva 8 bits; o bit 0 do
// primeiro byte é o primeiro endereço pedido.
void lerBits(bool *tabela, uint16_t total, uint16_t endereco, uint16_t qtd) {
  if (qtd < 1 || qtd > 2000)           { respondeExcecao(3); return; }
  if ((long)endereco + qtd > total)    { respondeExcecao(2); return; }

  uint8_t nBytes = (qtd + 7) / 8;
  resposta[2] = nBytes;
  for (uint8_t i = 0; i < nBytes; i++) resposta[3 + i] = 0;
  for (uint16_t i = 0; i < qtd; i++) {
    if (tabela[endereco + i]) resposta[3 + i / 8] |= (1 << (i % 8));
  }
  tamResp = 3 + nBytes;
}

// 03 e 04 - leitura de registradores (cada um vai em 2 bytes, alto primeiro)
void lerRegistradores(uint16_t *tabela, uint16_t total, uint16_t endereco, uint16_t qtd) {
  if (qtd < 1 || qtd > 125)            { respondeExcecao(3); return; }
  if ((long)endereco + qtd > total)    { respondeExcecao(2); return; }

  resposta[2] = qtd * 2;
  for (uint16_t i = 0; i < qtd; i++) {
    resposta[3 + 2 * i] = tabela[endereco + i] >> 8;
    resposta[4 + 2 * i] = tabela[endereco + i] & 0xFF;
  }
  tamResp = 3 + qtd * 2;
}

// 05 - escreve 1 bobina. Só aceita FF00 (liga) ou 0000 (desliga).
void escreveBobina(uint16_t endereco, uint16_t valor) {
  if (valor != 0xFF00 && valor != 0x0000) { respondeExcecao(3); return; }
  if (endereco >= 16)                     { respondeExcecao(2); return; }

  bobinas[endereco] = (valor == 0xFF00);
  respondeEco();
}

// 06 - escreve 1 saída analógica
void escreveSaidaAnalogica(uint16_t endereco, uint16_t valor) {
  if (endereco >= 16) { respondeExcecao(2); return; }

  saidasAnalogicas[endereco] = valor;
  respondeEco();
}

// 15 (0x0F) - escreve várias bobinas. Os bits chegam empacotados a partir do byte 7.
void escreveBobinas(uint16_t endereco, uint16_t qtd) {
  uint8_t nBytes = quadro[6];
  if (qtd < 1 || qtd > 1968 || nBytes != (qtd + 7) / 8 || tamanho != 9 + nBytes) {
    respondeExcecao(3); return;
  }
  if ((long)endereco + qtd > 16) { respondeExcecao(2); return; }

  for (uint16_t i = 0; i < qtd; i++) {
    bobinas[endereco + i] = (quadro[7 + i / 8] >> (i % 8)) & 1;
  }
  respondeEco();
}

// 16 (0x10) - escreve várias saídas analógicas (2 bytes cada, a partir do byte 7)
void escreveSaidasAnalogicas(uint16_t endereco, uint16_t qtd) {
  uint8_t nBytes = quadro[6];
  if (qtd < 1 || qtd > 123 || nBytes != qtd * 2 || tamanho != 9 + nBytes) {
    respondeExcecao(3); return;
  }
  if ((long)endereco + qtd > 16) { respondeExcecao(2); return; }

  for (uint16_t i = 0; i < qtd; i++) {
    saidasAnalogicas[endereco + i] = le16(7 + 2 * i);
  }
  respondeEco();
}

// ============================================================================
//  TRATAMENTO DE UM QUADRO COMPLETO
// ============================================================================
void processaQuadro() {
  mostra("RX:", quadro, tamanho);

  if (tamanho < 4) return;                        // pequeno demais: ignora
  if (quadro[0] != ID_ESCRAVO) return;            // é para outro escravo: ignora

  uint16_t crcRecebido = quadro[tamanho - 2] | ((uint16_t)quadro[tamanho - 1] << 8);
  if (calculaCRC(quadro, tamanho - 2) != crcRecebido) {
    Serial.println("CRC errado - quadro descartado, sem resposta");
    return;
  }

  uint8_t  funcao   = quadro[1];
  uint16_t endereco = le16(2);   // bytes 2 e 3
  uint16_t valor    = le16(4);   // bytes 4 e 5: quantidade (ou valor, nas funções 05 e 06)

  resposta[0] = ID_ESCRAVO;
  resposta[1] = funcao;

  switch (funcao) {
    case 0x01: lerBits(bobinas, 16, endereco, valor);                  break;
    case 0x02: lerBits(contatos, 16, endereco, valor);                 break;
    case 0x03: lerRegistradores(saidasAnalogicas, 16, endereco, valor); break;
    case 0x04: lerRegistradores(registradores, 8, endereco, valor);    break;
    case 0x05: escreveBobina(endereco, valor);                         break;
    case 0x06: escreveSaidaAnalogica(endereco, valor);                 break;
    case 0x0F: escreveBobinas(endereco, valor);                        break;
    case 0x10: escreveSaidasAnalogicas(endereco, valor);               break;
    default:   respondeExcecao(1);                                     break;  // função não existe
  }

  enviaResposta();
}

// ============================================================================
//  LIGAÇÃO COM O MUNDO FÍSICO
// ============================================================================
void atualizaEntradas() {
  contatos[0] = (digitalRead(4) == LOW);   // botão no D4 (para o GND)
  contatos[1] = (digitalRead(7) == LOW);   // botão no D7 (para o GND)
  registradores[0] = analogRead(A0);
  registradores[1] = analogRead(A1);
  registradores[2] = millis() / 1000;      // segundos desde que ligou
}

void atualizaSaidas() {
  for (uint8_t i = 0; i < 4; i++) {
    digitalWrite(PINOS_BOBINAS[i], bobinas[i]);             // bobina ligada = LED aceso

    uint16_t v = saidasAnalogicas[i];
    analogWrite(PINOS_PWM[i], v > 255 ? 255 : v);           // PWM vai de 0 a 255
  }
}

// ============================================================================
void setup() {
  Serial.begin(115200);
  rs485.begin(9600);

  pinMode(PINO_DE, OUTPUT);
  digitalWrite(PINO_DE, LOW);              // começa recebendo
  for (uint8_t i = 0; i < 4; i++) {
    pinMode(PINOS_BOBINAS[i], OUTPUT);
    pinMode(PINOS_PWM[i], OUTPUT);
  }
  pinMode(4, INPUT_PULLUP);
  pinMode(7, INPUT_PULLUP);

  Serial.println("Escravo Modbus RTU - ID 1 - 9600 8N1");
}

void loop() {
  // 1) Guarda cada byte que chega e anota a hora em que chegou
  while (rs485.available()) {
    uint8_t b = rs485.read();
    if (tamanho < sizeof(quadro)) quadro[tamanho++] = b;
    tempoUltimoByte = micros();
  }

  // 2) Fim do quadro: linha em silêncio por 3,5 caracteres (cerca de 4 ms a 9600)
  if (tamanho > 0 && micros() - tempoUltimoByte > 4000) {
    atualizaEntradas();
    processaQuadro();
    atualizaSaidas();
    tamanho = 0;                           // pronto para o próximo quadro
  }
}
