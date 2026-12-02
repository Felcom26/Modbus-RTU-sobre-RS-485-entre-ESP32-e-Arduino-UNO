/*
 * ============================================================================
 *  MESTRE MODBUS RTU - ESP32
 *
 *  Digite no Monitor Serial (115200, "Nova linha"):
 *     funcao escravo endereco quantidade
 *
 *  A função vai em DECIMAL: 1, 2, 3, 4, 5, 6, 15 (=0x0F) e 16 (=0x10)
 *     3 1 0 4          lê 4 saídas analógicas do escravo 1, a partir do endereço 0
 *     1 1 0 8          lê 8 bobinas
 *     5 1 0 1          liga a bobina 0      (5 1 0 0 desliga)
 *     6 1 0 128        saída analógica 0 = 128
 *     15 1 0 4 1 0 1 1 escreve 4 bobinas: 1, 0, 1, 1
 *     16 1 0 2 100 200 escreve 2 saídas analógicas: 100 e 200
 *     7 1 0 1          função que não existe -> o escravo responde exceção 01
 *
 *  Ligação do módulo MAX485:
 *    RO -> GPIO16 (com divisor 1k/2k: o MAX485 é 5 V e o ESP32 é 3,3 V)
 *    DI -> GPIO17     DE e RE (juntos) -> GPIO4     VCC -> 5V    GND -> GND
 * ============================================================================
 */
#define PINO_RX  16
#define PINO_TX  17
#define PINO_DE  4          // HIGH = transmite, LOW = recebe

uint8_t  pedido[256];
uint16_t tamPedido = 0;
uint8_t  resposta[256];
uint16_t tamResp = 0;
uint16_t qtdPedida = 0;     // guardada para interpretar a resposta das funções 01 e 02

// ============================================================================
//  CRC-16 do Modbus (mesmo cálculo do escravo)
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
//  1) MONTA O PEDIDO: endereço do escravo | função | dados
// ============================================================================
void montaPedido(uint8_t funcao, uint8_t escravo, uint16_t endereco, uint16_t qtd) {
  pedido[0] = escravo;
  pedido[1] = funcao;
  pedido[2] = endereco >> 8;           // endereço inicial (2 bytes, alto primeiro)
  pedido[3] = endereco & 0xFF;
  qtdPedida = qtd;

  if (funcao == 5) {                   // 05: 1 = FF00 (liga), 0 = 0000 (desliga)
    uint16_t valor = qtd ? 0xFF00 : 0x0000;
    pedido[4] = valor >> 8;
    pedido[5] = valor & 0xFF;
    tamPedido = 6;
  }
  else if (funcao == 15) {             // 0x0F: quantidade, nº de bytes, bits empacotados
    if (qtd > 1968) qtd = 1968;        // limite da spec (e do buffer)
    uint8_t nBytes = (qtd + 7) / 8;
    pedido[4] = qtd >> 8;
    pedido[5] = qtd & 0xFF;
    pedido[6] = nBytes;
    for (uint8_t i = 0; i < nBytes; i++) pedido[7 + i] = 0;
    for (uint16_t i = 0; i < qtd; i++) {
      if (Serial.parseInt()) pedido[7 + i / 8] |= (1 << (i % 8));
    }
    tamPedido = 7 + nBytes;
  }
  else if (funcao == 16) {             // 0x10: quantidade, nº de bytes, valores (2 bytes cada)
    if (qtd > 123) qtd = 123;          // limite da spec (e do buffer)
    pedido[4] = qtd >> 8;
    pedido[5] = qtd & 0xFF;
    pedido[6] = qtd * 2;
    for (uint16_t i = 0; i < qtd; i++) {
      uint16_t v = Serial.parseInt();
      pedido[7 + 2 * i] = v >> 8;
      pedido[8 + 2 * i] = v & 0xFF;
    }
    tamPedido = 7 + qtd * 2;
  }
  else {                               // 01, 02, 03, 04, 06 (e qualquer outra, p/ testar exceção)
    pedido[4] = qtd >> 8;              // quantidade, ou o valor na função 06
    pedido[5] = qtd & 0xFF;
    tamPedido = 6;
  }
}

// ============================================================================
//  2) ENVIA: acrescenta o CRC e transmite com o MAX485 em modo transmissão
// ============================================================================
void enviaPedido() {
  uint16_t crc = calculaCRC(pedido, tamPedido);
  pedido[tamPedido++] = crc & 0xFF;    // CRC: byte baixo primeiro
  pedido[tamPedido++] = crc >> 8;

  while (Serial2.available()) Serial2.read();   // limpa restos da linha

  digitalWrite(PINO_DE, HIGH);
  Serial2.write(pedido, tamPedido);
  Serial2.flush();                     // espera o último bit sair da UART
  digitalWrite(PINO_DE, LOW);          // volta a escutar

  mostra("TX:", pedido, tamPedido);
}

// ============================================================================
//  3) RECEBE: espera até 1 s pelo primeiro byte; o quadro termina quando a
//     linha fica 10 ms sem receber nada
// ============================================================================
bool recebeResposta() {
  tamResp = 0;
  unsigned long inicio = millis();
  while (!Serial2.available()) {
    if (millis() - inicio > 1000) {
      Serial.println("Sem resposta (timeout)");
      return false;
    }
    delay(1);
  }

  unsigned long ultimo = millis();
  while (millis() - ultimo < 10) {
    if (Serial2.available()) {
      uint8_t b = Serial2.read();
      if (tamResp < sizeof(resposta)) resposta[tamResp++] = b;
      ultimo = millis();
    }
  }
  mostra("RX:", resposta, tamResp);

  if (tamResp < 5) {
    Serial.println("Resposta curta demais");
    return false;
  }
  uint16_t crcRecebido = resposta[tamResp - 2] | ((uint16_t)resposta[tamResp - 1] << 8);
  if (calculaCRC(resposta, tamResp - 2) != crcRecebido) {
    Serial.println("CRC errado na resposta");
    return false;
  }
  if (resposta[0] != pedido[0]) {
    Serial.println("Resposta veio de outro escravo");
    return false;
  }
  return true;
}

// ============================================================================
//  4) INTERPRETA A RESPOSTA
// ============================================================================
void interpretaResposta() {
  uint8_t funcao = resposta[1];
  uint16_t endereco = ((uint16_t)pedido[2] << 8) | pedido[3];

  if (funcao & 0x80) {                 // bit 7 ligado = exceção
    Serial.print("EXCECAO ");
    Serial.print(resposta[2]);
    if (resposta[2] == 1) Serial.println(": funcao nao suportada");
    else if (resposta[2] == 2) Serial.println(": endereco nao existe");
    else if (resposta[2] == 3) Serial.println(": valor/quantidade invalida");
    else Serial.println();
    return;
  }

  switch (funcao) {
    case 1:
    case 2:                            // bits: o bit 0 do 1º byte é o 1º endereço
      for (uint16_t i = 0; i < qtdPedida; i++) {
        Serial.print(funcao == 1 ? "Bobina " : "Contato ");
        Serial.print(endereco + i);
        Serial.print(" = ");
        Serial.println((resposta[3 + i / 8] >> (i % 8)) & 1);
      }
      break;

    case 3:
    case 4:                            // registradores: 2 bytes cada, alto primeiro
      for (uint8_t i = 0; i < resposta[2] / 2; i++) {
        uint16_t v = ((uint16_t)resposta[3 + 2 * i] << 8) | resposta[4 + 2 * i];
        Serial.print(funcao == 3 ? "Saida analogica " : "Registrador ");
        Serial.print(endereco + i);
        Serial.print(" = ");
        Serial.println(v);
      }
      break;

    default:                           // 05, 06, 15, 16
      Serial.println("Escrita confirmada pelo escravo");
      break;
  }
}

// ============================================================================
void setup() {
  Serial.begin(115200);
  Serial2.begin(9600, SERIAL_8N1, PINO_RX, PINO_TX);
  pinMode(PINO_DE, OUTPUT);
  digitalWrite(PINO_DE, LOW);

  delay(500);
  Serial.println("Mestre Modbus RTU - 9600 8N1");
  Serial.println("Digite: funcao escravo endereco quantidade [valores]");
  Serial.println("Ex.: 3 1 0 4  |  5 1 0 1  |  15 1 0 4 1 0 1 1  |  16 1 0 2 100 200");
}

void loop() {
  if (Serial.available()) {
    int funcao   = Serial.parseInt();
    int escravo  = Serial.parseInt();
    int endereco = Serial.parseInt();
    int qtd      = Serial.parseInt();  // na função 05 é 0/1; na 06 é o valor

    montaPedido(funcao, escravo, endereco, qtd);   // 15 e 16 leem os valores aqui dentro
    delay(10);
    while (Serial.available()) Serial.read();      // descarta o resto da linha

    Serial.println();
    enviaPedido();
    if (recebeResposta()) interpretaResposta();
  }
}
