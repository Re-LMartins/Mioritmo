/*
  emg_musculo.h  -  Sensor muscular (AD8232) como entrada do jogo

  Substitui o botão de "Start / contração". O pipeline do sinal é o mesmo do seu
  analg_esp.ino (já testado):

    ADC 12 bits @ 1000 Hz
      -> Passa-alta 20 Hz -> Passa-baixa 150 Hz
      -> Retificação -> Passa-baixa 5 Hz (envelope)
      -> Limiar com histerese (calibrado com o músculo relaxado)

  Como funciona dentro do jogo (Robôs Exploradores):
    - Uma tarefa FreeRTOS própria (núcleo 1, prioridade acima do loop()) amostra a
      exatamente 1 kHz. A tela e o WiFi ficam no núcleo 0 e não atrasam a amostragem.
    - emgContraindo    -> nível do músculo (true = contraído), mostrado no dashboard
    - ultimoInicioContracao -> instante do início da contração (ms). Declarada no .ino.
    - emgInicios       -> contador de inícios de contração. O loop do jogo compara com o
      último valor visto: cada incremento é UMA contração nova (o pulo do Bip).

  Ligação: Sensor OUTPUT -> IO34 | Sensor 3.3V -> 3V3 | Sensor GND -> GND
*/
#pragma once
#include <Arduino.h>
#include <math.h>

// ================= CONFIGURAÇÕES =================
#define EMG_PINO          34        // IO34 (ADC1_CH6; ADC1 funciona junto com o WiFi)
#define EMG_FS            1000      // Hz (a tarefa usa 1 tick de 1 ms)

#define EMG_FC_PASSA_ALTA   20.0f   // Hz
#define EMG_FC_PASSA_BAIXA  150.0f  // Hz
#define EMG_FC_ENVELOPE     5.0f    // Hz (menor = mais suave, porém mais lento)

#define EMG_K_LIGA          5.0f    // limiar liga    = média_repouso + K_LIGA    * desvio
#define EMG_K_DESLIGA       3.0f    // limiar desliga = média_repouso + K_DESLIGA * desvio

#define EMG_T_ESTABILIZAR_MS 1500   // espera os filtros estabilizarem
#define EMG_T_CALIBRAR_MS    3000   // tempo medindo o repouso

// O envelope (passa-baixa 5 Hz) atrasa a detecção em algumas dezenas de ms.
// Este valor é SUBTRAÍDO do instante da contração. Comece com 0 e ajuste depois
// de medir (ver instruções). Positivo = "a detecção chega atrasada".
#define EMG_LATENCIA_MS      0

// A contração só é dada como terminada se o envelope ficar abaixo do limiar de
// desligar por este tempo. Evita que uma contração oscilando "pique" em várias.
#define EMG_MIN_SOLTAR_MS    60

// 1 = imprime Envelope/Limiar/Contracao a 20 Hz (Serial Plotter)
#define EMG_DEBUG_PLOT       0      // o Monitor Serial do jogo já usa 115200

#if configTICK_RATE_HZ < 1000
#error "emg_musculo.h precisa de FreeRTOS com tick de 1 ms (padrao do Arduino-ESP32)"
#endif

// ================= ESTADO PÚBLICO =================
volatile bool     emgContraindo  = false;  // nível "botão apertado"
volatile bool     emgCalibrado   = false;  // false enquanto calibra (mantenha relaxado)
volatile float    emgEnvelopeAtual = 0;    // para diagnóstico / dashboard
volatile float    emgLimiarLigaAtual = 0;
volatile uint32_t emgInicios     = 0;      // +1 a cada início de contração (gravado depois do instante)

// Declarada no .ino do jogo; a tarefa grava aqui o instante do início da contração
extern volatile uint32_t ultimoInicioContracao;

// ================= FILTRO BIQUAD =================
struct EmgBiquad {
  float b0 = 1, b1 = 0, b2 = 0, a1 = 0, a2 = 0;
  float z1 = 0, z2 = 0;

  void passaBaixa(float fs, float fc, float Q = 0.7071f) {
    float w0 = 2.0f * PI * fc / fs;
    float c = cosf(w0), alpha = sinf(w0) / (2.0f * Q);
    float a0 = 1.0f + alpha;
    b0 = ((1.0f - c) / 2.0f) / a0;
    b1 = (1.0f - c) / a0;
    b2 = b0;
    a1 = (-2.0f * c) / a0;
    a2 = (1.0f - alpha) / a0;
  }

  void passaAlta(float fs, float fc, float Q = 0.7071f) {
    float w0 = 2.0f * PI * fc / fs;
    float c = cosf(w0), alpha = sinf(w0) / (2.0f * Q);
    float a0 = 1.0f + alpha;
    b0 = ((1.0f + c) / 2.0f) / a0;
    b1 = (-(1.0f + c)) / a0;
    b2 = b0;
    a1 = (-2.0f * c) / a0;
    a2 = (1.0f - alpha) / a0;
  }

  float processa(float x) {
    float y = b0 * x + z1;
    z1 = b1 * x - a1 * y + z2;
    z2 = b2 * x - a2 * y;
    return y;
  }
};

static EmgBiquad emgPassaAlta, emgPassaBaixa, emgFiltroEnvelope;

// ================= ESTADO INTERNO (só a tarefa EMG mexe) =================
static volatile bool emgPedidoCalibrar = false;
static bool     emgCalibrando   = true;
static uint32_t emgAmostrasCal  = 0;      // amostras desde o início da calibração
static long     emgNCal         = 0;
static float    emgMediaCal     = 0, emgM2Cal = 0;   // Welford
static float    emgLimiarLiga   = 1e9f, emgLimiarDesliga = 1e9f;
static uint16_t emgAmostrasAbaixo = 0;
static uint16_t emgContadorPlot = 0;

static void emgIniciarCalibracao() {
  emgCalibrando = true;
  emgCalibrado = false;
  emgContraindo = false;
  emgAmostrasCal = 0;
  emgNCal = 0; emgMediaCal = 0; emgM2Cal = 0;
  emgLimiarLiga = emgLimiarDesliga = 1e9f;
  emgLimiarLigaAtual = 0;
  emgAmostrasAbaixo = 0;
  Serial.println("# EMG: calibrando, mantenha o musculo relaxado...");
}

// Pede recalibração (pode ser chamada de qualquer lugar; a tarefa executa)
void emgRecalibrar() { emgPedidoCalibrar = true; }

// Processa UMA amostra bruta do ADC (chamada a 1 kHz pela tarefa).
// Separada da leitura do pino para poder ser testada com sinais sintéticos.
static void emgProcessar(float bruto) {
  if (emgPedidoCalibrar) { emgPedidoCalibrar = false; emgIniciarCalibracao(); }

  // 1) filtros
  float filtrado = emgPassaAlta.processa(bruto);
  filtrado = emgPassaBaixa.processa(filtrado);

  // 2) retifica e extrai envelope
  float envelope = emgFiltroEnvelope.processa(fabsf(filtrado));
  if (envelope < 0) envelope = 0;
  emgEnvelopeAtual = envelope;

  // 3) calibração do repouso / detecção
  if (emgCalibrando) {
    emgAmostrasCal++;
    if (emgAmostrasCal > EMG_T_ESTABILIZAR_MS) {
      emgNCal++;
      float d = envelope - emgMediaCal;
      emgMediaCal += d / emgNCal;
      emgM2Cal += d * (envelope - emgMediaCal);
    }
    if (emgAmostrasCal > (uint32_t)(EMG_T_ESTABILIZAR_MS + EMG_T_CALIBRAR_MS) && emgNCal > 10) {
      float desvio = sqrtf(emgM2Cal / (emgNCal - 1));
      if (desvio < 1.0f) desvio = 1.0f;  // evita limiar colado na média
      emgLimiarLiga    = emgMediaCal + EMG_K_LIGA * desvio;
      emgLimiarDesliga = emgMediaCal + EMG_K_DESLIGA * desvio;
      emgLimiarLigaAtual = emgLimiarLiga;
      emgCalibrando = false;
      emgCalibrado = true;
      Serial.print("# EMG calibrado. Limiar liga = ");
      Serial.print(emgLimiarLiga);
      Serial.print(" | desliga = ");
      Serial.println(emgLimiarDesliga);
    }
  } else {
    if (!emgContraindo) {
      if (envelope > emgLimiarLiga) {
        // início da contração: grava o instante ANTES de subir o nível
        ultimoInicioContracao = millis() - EMG_LATENCIA_MS;
        emgContraindo = true;
        emgInicios++;                 // depois do instante: o loop sempre lê um instante válido
        emgAmostrasAbaixo = 0;
      }
    } else {
      if (envelope < emgLimiarDesliga) {
        if (++emgAmostrasAbaixo >= EMG_MIN_SOLTAR_MS) emgContraindo = false;
      } else {
        emgAmostrasAbaixo = 0;
      }
    }
  }

#if EMG_DEBUG_PLOT
  if (++emgContadorPlot >= 50) {   // 20 Hz
    emgContadorPlot = 0;
    Serial.print("Envelope:"); Serial.print(envelope);
    Serial.print(",Limiar:");  Serial.print(emgCalibrando ? 0 : emgLimiarLiga);
    Serial.print(",Contracao:"); Serial.println(emgContraindo ? emgLimiarLiga * 1.3f : 0);
  }
#endif
}

static void emgTarefa(void*) {
  TickType_t ultimo = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&ultimo, 1);           // 1 tick = 1 ms -> 1000 Hz
    emgProcessar((float)analogRead(EMG_PINO));
  }
}

// Chame uma vez no setup(), depois de iniciar Serial e antes de mostrar a tela inicial
void emgIniciar() {
  analogReadResolution(12);                       // 0..4095
  analogSetPinAttenuation(EMG_PINO, ADC_11db);    // faixa ~0..3.3 V
  pinMode(EMG_PINO, INPUT);

  emgPassaAlta.passaAlta((float)EMG_FS, EMG_FC_PASSA_ALTA);
  emgPassaBaixa.passaBaixa((float)EMG_FS, EMG_FC_PASSA_BAIXA);
  emgFiltroEnvelope.passaBaixa((float)EMG_FS, EMG_FC_ENVELOPE);

  emgIniciarCalibracao();

  // Núcleo 1 (o mesmo do loop do jogo), prioridade 3 > loop (1): mantém o período de
  // amostragem fixo. A renderização da tela e o WiFi ficam no núcleo 0.
  xTaskCreatePinnedToCore(emgTarefa, "emg", 4096, nullptr, 3, nullptr, 1);
}
