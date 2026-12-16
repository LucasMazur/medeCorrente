// === Arduino: detecção por corrente RMS (5 canais) ===
// A0 -> 1A
// A1 -> 2A
// A2 -> 1B
// A3 -> 2B
// A4 -> 3B
// A5 -> Vbias
// D2 -> botão RESET (active HIGH)
// Saída serial: delta1A,delta2A,delta1B,delta2B,delta3B,corr1A,corr2A,corr1B,corr2B,corr3B

const int pino1A = A0;
const int pino2A = A1;
const int pino1B = A2;
const int pino2B = A3;
const int pino3B = A4;
const int pinoVbias = A5;
const int btnReset = 2;

const float VCC = 5.0;
const int amostras = 200;           // número de amostras para RMS
const int delay_us = 200;           // espaçamento entre amostras
const float sensibilidade = 0.1076; // V per A (burden 270Ω, valor medido)

const float limiteAcionamento = 8.0; // A

// fatores de correção (I_real = a * I_lida + b)
const float a1 = 1.03; const float b1 = -0.06; // 1A
const float a2 = 1.01; const float b2 = -0.08; // 2A
const float a3 = 1.03; const float b3 = -0.25; // 1B
const float a4 = 1.02; const float b4 = -0.22; // 2B
const float a5 = 1.03; const float b5 = -0.23; // 3B

// estados e contadores
bool estadoAnterior1A = false, estadoAnterior2A = false, estadoAnterior1B = false;
bool estadoAnterior2B = false, estadoAnterior3B = false;

int contador1A = 0, contador2A = 0, contador1B = 0, contador2B = 0, contador3B = 0;
int ultimo1A = 0, ultimo2A = 0, ultimo1B = 0, ultimo2B = 0, ultimo3B = 0;

float corr1A = 0, corr2A = 0, corr1B = 0, corr2B = 0, corr3B = 0;

unsigned long lastBtnMillis = 0;
unsigned long lastTelemetryMillis = 0;
const unsigned long telemetryIntervalMs = 500;

void setup() {
  Serial.begin(115200);
  pinMode(btnReset, INPUT);
  // leitura inicial Vbias para estabilizar ADC (não usada diretamente)
  delay(200);
}

float calculaIrms(int pino) {
  // lê Vbias atual para centralizar (cada chamada pode ler, mas é rápido)
  float leituraVbias = analogRead(pinoVbias);
  float Vbias = (leituraVbias * VCC) / 1023.0;

  float maxd = -1e6;
  float mind = 1e6;

  for (int i = 0; i < amostras; i++) {
    int raw = analogRead(pino);
    float tensao = (raw * VCC) / 1023.0;
    float d = tensao - Vbias; // sinal centrado
    if (d > maxd) maxd = d;
    if (d < mind) mind = d;
    delayMicroseconds(delay_us);
  }

  float amplitude = (maxd - mind) / 2.0; // pico
  float Vrms = amplitude * 0.70710678;   // pico -> RMS (senoide ideal)
  float Irms = Vrms / sensibilidade;
  if (Irms < 0) Irms = 0;
  return Irms;
}

void aplicaCalibracao(float &I, int canal) {
  // aplica correção linear por canal
  switch (canal) {
    case 1: I = a1 * I + b1; break;
    case 2: I = a2 * I + b2; break;
    case 3: I = a3 * I + b3; break;
    case 4: I = a4 * I + b4; break;
    case 5: I = a5 * I + b5; break;
  }
  if (I < 0.0) I = 0.0;
}

void zeraEEnviaRESET() {
  contador1A = contador2A = contador1B = contador2B = contador3B = 0;
  ultimo1A = ultimo2A = ultimo1B = ultimo2B = ultimo3B = 0;
  corr1A = corr2A = corr1B = corr2B = corr3B = 0.0;
  Serial.println("RESET");
  lastTelemetryMillis = millis();
}

void loop() {
  // botão reset (active HIGH on your existing wiring)
  if (digitalRead(btnReset) == HIGH && millis() - lastBtnMillis > 500) {
    lastBtnMillis = millis();
    zeraEEnviaRESET();
    delay(200);
  }

  // calcula Irms por canal
  float Ir1 = calculaIrms(pino1A);
  float Ir2 = calculaIrms(pino2A);
  float Ir3 = calculaIrms(pino1B);
  float Ir4 = calculaIrms(pino2B);
  float Ir5 = calculaIrms(pino3B);

  // aplica calibração por canal
  aplicaCalibracao(Ir1, 1);
  aplicaCalibracao(Ir2, 2);
  aplicaCalibracao(Ir3, 3);
  aplicaCalibracao(Ir4, 4);
  aplicaCalibracao(Ir5, 5);

  corr1A = Ir1; corr2A = Ir2; corr1B = Ir3; corr2B = Ir4; corr3B = Ir5;

  // detecta presença por limite de corrente
  bool pres1 = (corr1A >= limiteAcionamento);
  bool pres2 = (corr2A >= limiteAcionamento);
  bool pres3 = (corr1B >= limiteAcionamento);
  bool pres4 = (corr2B >= limiteAcionamento);
  bool pres5 = (corr3B >= limiteAcionamento);

  if (pres1 && !estadoAnterior1A) contador1A++;
  if (pres2 && !estadoAnterior2A) contador2A++;
  if (pres3 && !estadoAnterior1B) contador1B++;
  if (pres4 && !estadoAnterior2B) contador2B++;
  if (pres5 && !estadoAnterior3B) contador3B++;

  estadoAnterior1A = pres1;
  estadoAnterior2A = pres2;
  estadoAnterior1B = pres3;
  estadoAnterior2B = pres4;
  estadoAnterior3B = pres5;

  // Envia imediatamente quando houver incremento e envia heartbeat de corrente a cada 500 ms.
  bool houveIncremento = contador1A != ultimo1A || contador2A != ultimo2A ||
    contador1B != ultimo1B || contador2B != ultimo2B || contador3B != ultimo3B;
  if (houveIncremento || millis() - lastTelemetryMillis >= telemetryIntervalMs) {
    Serial.print(contador1A - ultimo1A); Serial.print(",");
    Serial.print(contador2A - ultimo2A); Serial.print(",");
    Serial.print(contador1B - ultimo1B); Serial.print(",");
    Serial.print(contador2B - ultimo2B); Serial.print(",");
    Serial.print(contador3B - ultimo3B); Serial.print(",");
    Serial.print(corr1A, 2); Serial.print(",");
    Serial.print(corr2A, 2); Serial.print(",");
    Serial.print(corr1B, 2); Serial.print(",");
    Serial.print(corr2B, 2); Serial.print(",");
    Serial.println(corr3B, 2);

    ultimo1A = contador1A; ultimo2A = contador2A;
    ultimo1B = contador1B; ultimo2B = contador2B; ultimo3B = contador3B;
    lastTelemetryMillis = millis();
  }

  // pequeno atraso para estabilidade (já bastante tempo gasto em amostragem)
  delay(50);
}
