/* =====================================================================================
 *  TCC - FISIORITMO: jogo de ritmo "ROBOS EXPLORADORES" controlado por sensor muscular
 *  ESP32-WROOM-32D + display ILI9341 2.8" (320x240) + mini alto-falante + 3 LEDs + 2 botoes
 *  + sensor muscular AD8232 (IO34) + dashboard clinico via WiFi (LittleFS)
 *
 *  HISTORIA
 *   Tres robozinhos exploradores (Faisca, Bloco e Bip) acabaram de pousar num planeta novo.
 *   Eles caminham em fila e atravessam portais de energia para recarregar as baterias.
 *   O paciente e o Bip (azul): cada contracao muscular no tempo certo faz o Bip saltar pelo portal.
 *
 *  MECANICA
 *   - Cada ciclo e um compasso de 8 colcheias. Nele tocam 4 notas, uma por "posicao" da fase:
 *       1a  Faisca salta pelo portal  -> voz grave
 *       2a  Bloco salta pelo portal   -> voz media
 *       3a  Bip avisa "e a sua vez"   -> voz aguda (antena e LED do Bip acendem)
 *       4a  PULO do jogador           -> o Bip atravessa o portal e toca a nota que completa a melodia
 *   - O paciente deve contrair o musculo no instante da 4a nota (= 1 PORTAL = 1 alvo).
 *       |desvio| <= JANELA_PERFEITO -> PERFEITO!  (+2 de energia)          dashboard: P
 *       |desvio| <= JANELA_BOM      -> BOM!       (+1 de energia)          dashboard: E (antes) / L (depois)
 *       antes da janela             -> CEDO!   (portal perdido)            dashboard: C
 *       depois da janela            -> TARDE!  (portal perdido)            dashboard: T
 *       sem contracao               -> OPS!    (portal perdido)            dashboard: M
 *       contracao fora da vez       -> erro "fora do tempo" (antes do aviso do Bip ou depois da vez)  dashboard: X
 *   - Botao NIVEL (toque curto) alterna entre as 4 fases (cada uma com bioma, BPM, ritmo e acordes):
 *       1 Aquecimento  84 BPM | 2 Progressao  96 BPM | 3 Contratempo 108 BPM | 4 Final 120 BPM
 *     Durante o jogo a troca vale a partir do proximo ciclo.
 *     Segurar NIVEL 1,5 s durante o jogo  -> encerra e salva a sessao.
 *     Segurar NIVEL 2 s na tela inicial   -> recalibra o repouso do sensor e reinicia o display.
 *   - A sessao termina sozinha apos N portais (padrao 60; ajustavel no dashboard, 0 = sem fim),
 *     pelo botao "Encerrar sessao agora" do dashboard ou segurando NIVEL. Ela e salva com data e hora.
 *
 *  DIVISAO DO TRABALHO ENTRE OS NUCLEOS DO ESP32
 *   Nucleo 1 (tempo critico): sensor muscular a 1 kHz (tarefa EMG, prioridade 3), logica do
 *            ritmo, LEDs e som (loop). Nada aqui espera pela tela nem pela rede.
 *   Nucleo 0: renderizacao da tela (framebuffer de 8 bits + paleta) e WiFi/servidor do dashboard.
 *   O instante de cada contracao e o instante em que o envelope do EMG cruza o limiar
 *   (gravado pela propria tarefa EMG), com resolucao de 1 ms.
 *
 *  MEMORIA (ESP32-WROOM-32D, sem PSRAM)
 *   - Framebuffer 320x240x8 bits = 76,8 KB: reservado logo no inicio do setup(), antes do WiFi,
 *     enquanto existe um bloco continuo grande o bastante.
 *   - Eventos da sessao: 8 bytes cada (MAX_EVENTOS = 1200 -> 9,6 KB).
 *   - Gravacao na flash (LittleFS/Preferences) so acontece com o jogo parado: escrever na flash
 *     congela os dois nucleos por dezenas de ms e atrapalharia o ritmo e a medicao.
 *
 *  Bibliotecas: Adafruit GFX e Adafruit ILI9341. WiFi, WebServer, ESPmDNS, LittleFS e Preferences
 *  ja vem com o pacote ESP32. Funciona no core ESP32 do Arduino 2.x e 3.x.
 * ===================================================================================== */

#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ILI9341.h>
#include <math.h>

// ===================== REDE / DASHBOARD =====================
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <LittleFS.h>
#include <Preferences.h>
#include <time.h>
#include <sys/time.h>
#include <esp_system.h>
#include "dashboard_html.h"   // pagina do dashboard (fica na mesma pasta do .ino)
#include "emg_musculo.h"      // sensor muscular (filtros + deteccao da contracao)

// ============ CONFIGURACAO WiFi ============
const char* ssid = "SUA_REDE";
const char* password = "SUA_SENHA";
const char* NOME_HOST = "fisioritmo";   // acesso alternativo: http://fisioritmo.local

// Entrada do jogo: 1 = sensor muscular (EMG, IO34) | 0 = botao PLAY no pino 16 (teste sem eletrodos)
#define ENTRADA_EMG 1
// 1 = liga WiFi/dashboard | 0 = jogo sozinho (use para testar se o problema e a rede)
#define ATIVAR_WIFI 1
// Potencia de transmissao reduzida: diminui o pico de corrente do WiFi (evita queda de tensao)
#define POTENCIA_WIFI WIFI_POWER_11dBm
// 1 = reinicia o controlador da tela no inicio de cada sessao (protecao contra tela congelada).
// O fim da sessao, a conexao do WiFi e o botao NIVEL segurado na tela inicial sempre reiniciam.
#define REINICIAR_TELA_NA_SESSAO 1

// ===================================== PINOS ==========================================
// (mesmos do projeto anterior)
#define TFT_CS            5
#define TFT_DC            2
#define TFT_RST           4
// SPI de hardware (VSPI): MOSI 23, SCK 18, MISO 19

#define PINO_BUZZER       13
#define PINO_BOTAO_PLAY   25    // contracao no modo de teste (ENTRADA_EMG 0); era 16, agora LED do Faisca
#define PINO_BOTAO_NIVEL  27    // troca de fase / segurar = encerrar sessao ou recalibrar
// Sensor muscular: OUTPUT -> IO34 (definido em emg_musculo.h)

// LED de cada robo (use LEDs nas cores dos robos: amarelo, rosa e azul)
#define PINO_LED_FAISCA   16    // LED amarelo do Faisca (antes no 25)
#define PINO_LED_BLOCO    17    // era o LED "RE"
#define PINO_LED_BIP      26    // era o LED "MI" (paciente)

// ==================================== AJUSTES =========================================
#define SPI_FREQ_TFT        40000000UL  // se surgirem chuviscos/cores erradas com fios longos, use 27000000UL
// Ordem de cores do controlador: 1 = BGR (display antigo) | 0 = RGB (display novo).
// Com a ordem errada, vermelho e azul trocam de lugar (amarelo aparece azul, rosa aparece roxo).
#define DISPLAY_ORDEM_BGR   0
// Orientacao do display (registrador MADCTL, sem o bit de cor). Display novo: 0x80, achado
// pelo teste_sentido.ino (modo M6). Display antigo ILI9341: 0x20.
#define DISPLAY_MADCTL        0x80
// 1 = envia o jogo girado 90 graus por software (so para displays que exigem retrato).
#define DISPLAY_GIRO_SOFTWARE 0
// Se a imagem aparecer de cabeca para baixo, troque para 1 (gira 180 graus).
#define DISPLAY_GIRO_180      0
// Se a imagem aparecer espelhada (texto ao contrario), troque para 1.
#define DISPLAY_ESPELHAR      0
#define POSTURA_TTL_MS      2500        // aviso "corrija a postura" some sozinho se o painel parar de enviar
#define FRAME_MS            28          // intervalo minimo entre quadros (~30 quadros/s)
#define POSE_MS_MAX         66          // poses "em dois" (~15 poses/s)

#define N_FASES             4           // fases da melodia aprovada (= biomas)

#define JANELA_PERFEITO     0.15f       // fracao de 1 tempo (seminima) para cada lado do pulo ideal
#define JANELA_BOM          0.40f       // fora disso = CEDO ou TARDE (menor que 1 colcheia)
#define PONTOS_PERFEITO     2
#define PONTOS_BOM          1
#define DURACAO_FEEDBACK_MS 700
#define TEMPO_SEGURAR_SAIR  1500        // segurar NIVEL durante o jogo = encerrar e salvar
#define TEMPO_SEGURAR_CALIBRAR 2000     // segurar NIVEL na tela inicial = recalibrar o sensor
#define DEBOUNCE_MS         30
#define COMBO_ESPECIAL      5           // a cada 5 acertos seguidos: fanfarra e festa
#define DURACAO_FESTA_MS    1400

// Sessao / dashboard
#define PORTAIS_PADRAO      60          // portais (alvos) por sessao; 0 = sem fim automatico
#define MAX_EVENTOS         1200        // 8 bytes cada
#define GRACA_INICIO_MS     800         // contracoes logo apos o START sao ignoradas (o sinal ainda oscila)
#define BLOQUEIO_REINICIO_MS 3000       // pausa obrigatoria entre o fim de uma sessao e a proxima
#define FIM_APOS_ULTIMO_MS  1600        // depois do ultimo portal: deixa o Bip pousar e comemorar
// Protecao do display contra ruido/queda de tensao do WiFi
#define REFORCO_TELA_MS     500         // reenvia formato de cor/orientacao/tela ligada (custo ~0,1 ms)
#define ATRASO_REINICIO_WIFI_MS 3000    // reset completo da tela so depois que o radio acalma
#define ESPERA_SALVAR_MS    1500        // grava na flash so depois do arpejo final (evita "engasgar" o som)

#define TITULO_JOGO         "ROBOS EXPLORADORES"

// ===================================== TIPOS ==========================================
// (todos os tipos ficam antes de qualquer funcao por causa dos prototipos gerados pela IDE)
enum { T_GRAVE = 0, T_MEDIO, T_AGUDO, T_PULO, T_ERRO, T_UI, N_TIMBRES };

struct Nota {
  uint16_t freq;     // Hz (0 = pausa)
  uint16_t ms;       // duracao
  uint8_t  timbre;   // T_*
};

// Timbre de "maquina" feito so com a onda quadrada do LEDC
struct Timbre {
  uint16_t dutyIni;  // largura do pulso no ataque (0..512 em 10 bits; 512 = 50% = som cheio)
  uint16_t dutyFim;  // largura no fim da nota (o pulso afina = o som decai)
  float    chirp;    // a nota nasce em freq*chirp e escorrega ate a afinacao (1 = sem)
  uint8_t  chirpMs;
  float    queda;    // freq no fim da nota = freq*queda (1 = afinada ate o fim)
  uint8_t  tremHz;   // liga/desliga rapido do volume (zumbido de circuito); 0 = sem
  float    tremProf; // quanto o volume cai na metade "desligada"
  float    alt1;     // alterna rapidamente com freq*alt1 (0 = sem)
  float    alt2;     // terceira frequencia da alternancia (0 = sem)
  uint8_t  altMs;    // periodo da alternancia
  uint8_t  altAteMs; // alterna so no comeco da nota (0 = a nota toda)
};

// Um ciclo de portais = um acorde. Notas em numero MIDI (60 = Do central).
struct Acorde {
  uint8_t     grave;   // 1a nota (Faisca)
  uint8_t     medio;   // 2a nota (Bloco)
  uint8_t     agudo;   // 3a nota (Bip avisa)
  uint8_t     pulo;    // 4a nota (pulo do jogador)
  const char* nome;
};

struct Fase {
  const char* nome;
  uint8_t     bpm;
  uint8_t     passo[4];    // posicao de cada nota na grade de 8 colcheias (0..7)
  uint8_t     nAcordes;
  Acorde      acordes[4];
};

// Relogio da musica: de onde saem os instantes de cada nota (logica e desenho usam o mesmo).
struct Relogio {
  uint32_t inicio;   // instante em que comeca o ciclo "ancora"
  int32_t  ancora;
  float    passo;    // ms por colcheia
  uint8_t  fase;
};

enum { R_FAISCA = 0, R_BLOCO = 1, R_BIP = 2 };
enum { EV_NENHUM = 0, EV_ACERTO, EV_SEM, EV_CEDO, EV_TARDE };
enum { FB_NENHUM = 0, FB_PERFEITO, FB_BOM, FB_CEDO, FB_TARDE, FB_SEM, FB_COMBO };
enum { OLHO_NORMAL = 0, OLHO_PISCA, OLHO_FOCO, OLHO_ESFORCO, OLHO_FELIZ, OLHO_SURPRESO, OLHO_TONTO };
enum { EST_BIP = 0, EST_BLOCO, EST_FAISCA };

// efeitos extras de cada pose (mascara de bits)
#define FX_VELOC        0x01   // linhas de velocidade no impulso
#define FX_POEIRA       0x02   // poeira do pouso
#define FX_POEIRA_GRANDE 0x04  // poeira do pouso pesado (Bloco)
#define FX_PUFF         0x08   // poeirinha do passo do Bloco
#define FX_BRILHO       0x10   // brilhinhos de comemoracao
#define FX_SUOR         0x20   // gota de suor (cedo demais)
#define FX_ESTRELAS     0x40   // estrelinhas girando (tonto)

struct Estado {
  bool     ativo;
  uint8_t  nivel;          // fase atual (0..3) = bioma
  float    passoMs;        // ms por colcheia da fase atual
  uint32_t inicioCiclo;    // instante em que comecou o ciclo "cicloAncora"
  int32_t  cicloAncora;    // a fase/andamento atuais valem a partir deste ciclo
  int32_t  ciclo;          // ciclo atual (-1 = compasso de contagem antes do primeiro portal)
  uint8_t  vez;            // ultimo robo que cantou: 0 Faisca, 1 Bloco, 2 Bip, 3 nenhum
  int32_t  turnoCiclo;     // ciclo em que o Bip ja avisou (vez do jogador aberta), -1 = nenhum
  uint32_t turnoT;         // instante ideal do pulo desse ciclo
  uint8_t  bipEvento;      // ultimo evento do jogador (EV_*)
  bool     bipPerfeito;
  uint32_t bipT0;          // instante do evento
  uint32_t bipTFim;        // pouso do salto (acerto)
  int32_t  bipTurno;       // ciclo cuja vez do Bip ja foi resolvida
  int32_t  cicloApagado;   // ciclo cujo portal se apagou (falha do jogador)
  uint8_t  feedbackTipo;
  uint32_t feedbackAte;
  uint32_t festaAte;
  uint16_t energia;
  uint16_t acertos;
  uint16_t combo;
  uint16_t recorde;
  uint16_t erros;
  bool     temUltima;      // resumo da ultima sessao (tela inicial)
  uint16_t ultEnergia, ultAcertos, ultErros;
  uint16_t portaisFeitos;  // alvos ja resolvidos na sessao (mostrado no placar)
  uint16_t portaisMeta;    // portais por sessao (0 = sem fim)
  uint32_t versaoHud;      // muda sempre que o placar precisa ser reenviado
};

// ---------- Registro da sessao (dashboard) ----------
// r: P=Perfeito  E=Bom antecipado  L=Bom atrasado  C=Cedo  T=Tarde  M=sem contracao (OPS)
//    X=contracao fora da vez (nao e alvo)
struct Evento {
  uint32_t t;        // ms desde o inicio da sessao
  int16_t  dt;       // desvio (ms) em relacao ao instante ideal do pulo; negativo = antecipou
  uint8_t  fase;     // 0..3 (define o BPM: periodo = 60000 / bpm)
  char     r;
};

// Fila curta de eventos para o "Tempo real" do dashboard
struct EventoAoVivo {
  uint32_t seq; uint32_t t; int16_t dt; uint16_t periodo; uint16_t combo; uint16_t score; uint8_t fase; char r;
};

struct Estatistica {
  double soma = 0, soma2 = 0;
  int n = 0;
  void add(double x) { soma += x; soma2 += x * x; n++; }
  double media() const { return n ? soma / n : 0; }
  double dp() const {                     // desvio-padrao amostral
    if (n < 2) return 0;
    double m = media();
    double v = (soma2 - n * m * m) / (n - 1);
    return v > 0 ? sqrt(v) : 0;
  }
};

struct Pose {
  float   sx, sy;          // squash and stretch
  float   dy;              // altura acima do chao
  float   lag;             // atraso da ponta da antena (follow-through)
  float   giro;            // rodopio do visor do Bip (radianos)
  float   olhar;           // desloca as pupilas (negativo = para tras)
  uint8_t olhos;           // OLHO_*
  bool    lamp;            // antena acesa (espelha o LED fisico)
  bool    cima;            // bracos para cima
  bool    flash;           // quadro de impacto (corpo branco)
  bool    interrog;        // balao "?"
  bool    atravessa;       // esta saltando pelo portal (efeito de atravessar)
  uint8_t levE, levD;      // pe esquerdo / direito erguido (px)
  uint8_t fx;              // FX_*
  int8_t  bat;             // bateria sobre a cabeca (-1 = nao mostra; 0..3 segmentos)
  float   anel;            // 0 = nada; >0 = onda de recarga saindo do portal
};

// Personalidade do movimento de cada robo
struct Perso {
  float altura;            // altura do salto (px)
  float estX, estY;        // esticamento no impulso
  float pouX, pouY;        // achatamento no pouso
  float prepX, prepY;      // agachamento da antecipacao
};

// =============================== IDENTIDADE VISUAL ====================================
// Paleta indexada: o framebuffer guarda indices (1 byte por pixel) e a conversao para
// RGB565 acontece so no envio. Trocar o bioma = trocar algumas entradas da paleta.
enum : uint8_t {
  C_NAVY = 0, C_BRANCO, C_AZUL, C_AZUL_CLARO, C_ROSA, C_ROSA_CLARO, C_AMARELO, C_LARANJA,
  C_AMBAR, C_AMARELO_CLARO, C_CINZA_LAMP, C_CABECA, C_BAT_VAZIA,
  C_AZUL_APAG, C_ROSA_APAG, C_AMARELO_APAG,
  C_PDIM0, C_PDIM1, C_PDIM2, C_PDIM3, C_PDIM4,
  // cores do bioma (trocadas a cada nivel)
  C_CEU, C_PLANETA, C_ANEL_PLANETA, C_LONGE, C_PERTO, C_CHAO, C_CHAO_BORDA, C_CHAO_SOMBRA,
  C_ACENTO, C_POEIRA,
  N_CORES
};
#define N_FIXAS C_CEU

const uint32_t CORES_FIXAS[N_FIXAS] = {
  0x1E1B3A, 0xFFFFFF, 0x2F80FF, 0x9CC4FF, 0xFF4F8B, 0xFFC2D6, 0xFFC93C, 0xFF7A1A,
  0xFF9A3C, 0xFFF1B8, 0xB9B6CC, 0xEDEBFA, 0xE7E3F5,
  0x8FA6D1, 0xC98AA6, 0xD8C78E,
  0x6E6790, 0xE8C9B8, 0xEED6C6, 0xF2E3D2, 0xF7EEE4,
};

// ceu, planeta, anel do planeta, horizonte longe, horizonte perto, chao, borda do chao,
// sombra do chao, acento (cristais/cogumelos/pedras), poeira
const uint32_t CORES_BIOMA[N_FASES][N_CORES - N_FIXAS] = {
  { 0xF3E4FF, 0x9FE3D6, 0xFFC2D6, 0xE3D3FA, 0xCDB6F0, 0xA08BE6, 0xBBA9F2, 0x8570D6, 0x7FE0E8, 0xD6C2F5 },
  { 0xE0F7F1, 0xFFC2D6, 0xFF9DBE, 0xBDE8DC, 0x9ED9C8, 0x5FC4A8, 0x8FD9C4, 0x45A88D, 0xFF9DBE, 0xC8EEE2 },
  { 0xFFF3E0, 0xB9A8F5, 0xD9CFFA, 0xF4E1C0, 0xE9D0A6, 0xE3C79A, 0xEFD9B4, 0xCFAE7A, 0xA7C7E8, 0xF3E6CC },
  { 0xFFE8F0, 0x7FE0E8, 0xFFC93C, 0xF6CFE0, 0xEDB3CC, 0xD98AB0, 0xE8A9C6, 0xC06F96, 0x9CC4FF, 0xF3D0E0 },
};
// nome mostrado no placar (fase 1 planicie lilas, 2 vale dos cogumelos, 3 dunas douradas, 4 nebulosa rosa)
const char* NOMES_BIOMA[N_FASES] = { "AQUECIMENTO", "PROGRESSAO", "CONTRATEMPO", "FINAL" };

const uint8_t CORES_PORTAL[6]      = { C_NAVY, C_LARANJA, C_AMBAR, C_AMARELO, C_AMARELO_CLARO, C_BRANCO };
const uint8_t CORES_PORTAL_APAG[6] = { C_PDIM0, C_PDIM1, C_PDIM2, C_PDIM3, C_PDIM4, C_BRANCO };

const Perso PERS[3] = {
  // altura  estX   estY   pouX   pouY   prepX  prepY
  {  52.0f,  0.80f, 1.55f, 1.20f, 0.50f, 1.10f, 0.55f },   // Faisca: elastico, salta alto
  {  38.0f,  0.92f, 1.10f, 1.40f, 0.62f, 1.18f, 0.82f },   // Bloco: pesado, quase nao estica
  {  44.0f,  0.80f, 1.30f, 1.30f, 0.70f, 1.25f, 0.78f },   // Bip: o meio-termo, mais facil de ler
};

const uint8_t PINOS_LED[3] = { PINO_LED_FAISCA, PINO_LED_BLOCO, PINO_LED_BIP };

// ================================ LAYOUT DA TELA ======================================
#define LARG            320
#define ALT             240
#define Y_ANIM          40      // linhas 0..39 = placar (so reenviado quando muda)
#define CHAO_Y          206     // linha do chao
#define PASSO           90      // distancia entre robos = quanto o portal anda em 1 beat
#define X_FAISCA        250
#define X_BLOCO         (X_FAISCA - PASSO)
#define X_BIP           (X_FAISCA - 2 * PASSO)
#define PORTAL_Y        (CHAO_Y - 66)
#define ESC             1.25f   // escala de Faisca e Bloco em relacao ao estudo de animacao
#define LAND_MS         200     // duracao do pouso
#define CELEB_MS        700     // duracao da comemoracao
#define PERIODO         160     // periodo de repeticao dos elementos do cenario

const float PORTAL_R[6][2] = { {35, 60}, {32, 57}, {27, 49}, {19, 32}, {10, 17}, {4, 7} };

// =============================== IDENTIDADE SONORA ====================================
// MELODIA APROVADA (prototipo "coral de bips de robo")
//
//  Fase            BPM  Acordes (1 por ciclo)  Quando cada um toca                           Melodia do pulo
//  1 Aquecimento    84  C repetido             robos nos tempos 1, 2, 3 | pulo no 4            Do agudo, sempre
//  2 Progressao     96  C  G  Am F             robos nos tempos 1, 2, 3 | pulo no 4            Do Si La La
//  3 Contratempo   108  C  Am F  G             robos no 1, no "e" do 2 e no 3 | pulo no "e" do 4  Mi Do La Si
//  4 Final         120  Am F  C  G             robos no 1, 2 e "e" do 2 | pulo no 4            Do La Sol Si
//
//  Grade de 8 colcheias por ciclo: tempo 1 = 0, "e" do 1 = 1, tempo 2 = 2, "e" do 2 = 3 ... "e" do 4 = 7.
//  Todas as vozes sao BIPS LIMPOS: afinacao fixa do comeco ao fim e volume que decai suave
//  (sem escorregao de afinacao, sem tremido, sem alternancia = nada de "choque eletrico").
//  Os robos se diferenciam pela altura da nota (grave, media, aguda) e pela duracao do bip.
//  Erro = tres bips descendo fora do tom (Fa - Si - La#): quebra a harmonia sem zumbido.
#define REST      0
#define TRANSPOR  0     // semitons: use 12 se o alto-falante nao reproduzir bem as notas graves

#define DUR_GRAVE 200
#define DUR_MEDIO 250
#define DUR_AGUDO 170
#define DUR_PULO  450
#define DUR_ERRO  90     // cada um dos 3 bips do erro

const Timbre TIMBRES[N_TIMBRES] = {
  // dutyIni dutyFim chirp  chirpMs queda  tremHz tremProf alt1     alt2     altMs altAteMs
  {  512,    160,   1.00f, 0,      1.00f, 0,     0.00f,   0.0f,    0.0f,    0,    0  },  // T_GRAVE: bip cheio
  {  512,    160,   1.00f, 0,      1.00f, 0,     0.00f,   0.0f,    0.0f,    0,    0  },  // T_MEDIO: bip cheio
  {  512,    160,   1.00f, 0,      1.00f, 0,     0.00f,   0.0f,    0.0f,    0,    0  },  // T_AGUDO: bip cheio, mais curto
  {  512,    120,   1.00f, 0,      1.00f, 0,     0.00f,   0.0f,    0.0f,    0,    0  },  // T_PULO: bip longo que decai devagar
  {  400,    120,   1.00f, 0,      1.00f, 0,     0.00f,   0.0f,    0.0f,    0,    0  },  // T_ERRO: bips secos (notas fora do tom)
  {  256,    256,   1.00f, 0,      1.00f, 0,     0.00f,   0.0f,    0.0f,    0,    0  },  // T_UI: bip neutro dos menus
};

// MIDI: 41=Fa2 43=Sol2 45=La2 48=Do3 57=La3 59=Si3 60=Do4 64=Mi4 67=Sol4 69=La4 71=Si4 72=Do5 74=Re5 76=Mi5
const Fase FASES[N_FASES] = {
  //  nome           bpm  posicoes       acordes: {grave, medio, agudo, pulo}
  { "AQUECIMENTO",   84, {0, 2, 4, 6}, 1, { {48, 64, 67, 72, "C"} } },
  { "PROGRESSAO",    96, {0, 2, 4, 6}, 4, { {48, 64, 67, 72, "C"}, {43, 59, 74, 71, "G"},
                                            {45, 60, 76, 69, "Am"}, {41, 57, 72, 69, "F"} } },
  { "CONTRATEMPO",  108, {0, 3, 4, 7}, 4, { {48, 64, 67, 76, "C"}, {45, 60, 76, 72, "Am"},
                                            {41, 57, 72, 69, "F"}, {43, 59, 74, 71, "G"} } },
  { "FINAL",        120, {0, 2, 3, 6}, 4, { {45, 60, 76, 72, "Am"}, {41, 57, 72, 69, "F"},
                                            {48, 64, 72, 67, "C"}, {43, 59, 74, 71, "G"} } },
};

const Nota SOM_NIVEL[] = { {880, 45, T_UI}, {REST, 45, T_UI}, {880, 45, T_UI}, {REST, 45, T_UI},
                           {880, 45, T_UI}, {REST, 45, T_UI}, {880, 45, T_UI} };   // 1 a 4 bips = fase

#define QTD(arr) ((uint8_t)(sizeof(arr) / sizeof((arr)[0])))

// ================================= VARIAVEIS ==========================================
Adafruit_ILI9341 tft(TFT_CS, TFT_DC, TFT_RST);
GFXcanvas8* tela = nullptr;            // 320x240, 1 byte por pixel (indice da paleta)

uint16_t paleta[N_CORES];              // RGB565 ja com os bytes na ordem do display
uint16_t linhasEnvio[LARG * 8];        // 8 linhas convertidas por vez (5 KB)

// Estado do jogo: "jogo" pertence ao nucleo 1; "compartilhado" e a copia lida pelo nucleo 0.
Estado jogo;
Estado compartilhado;
portMUX_TYPE muxEstado = portMUX_INITIALIZER_UNLOCKED;
bool precisaPublicar = false;

// Logica (somente nucleo 1)
uint8_t  slotsTocados      = 0;        // notas do ciclo atual que ja tocaram (bits 0..2)
bool     errouFora         = false;    // ja contou um "fora do tempo" neste trecho
int8_t   fasePendente      = -1;       // fase escolhida durante o jogo (vale no proximo ciclo)
uint8_t  notaPulo          = 72;       // 4a nota do ciclo em que o Bip avisou
const char* acordeTurno    = "C";
int8_t   ledDemoAtual      = -1;

// Botoes
bool     playEstado        = HIGH;
uint32_t playUltimaBorda   = 0;
bool     nivelEstado       = HIGH;
uint32_t nivelUltimaMudanca = 0;
uint32_t nivelInicioPress  = 0;
bool     nivelLongoFeito   = false;

// Motor de som (somente nucleo 1)
#define MAX_NOTAS_SOM   16
#define AUDIO_PASSO_MS  3       // de quanto em quanto tempo o timbre e recalculado durante a nota
Nota     somBuf[MAX_NOTAS_SOM];
uint8_t  somTam      = 0;
uint8_t  somIdx      = 0;
bool     somAtivo    = false;
uint32_t notaInicio  = 0;
uint32_t notaDur     = 0;
float    somEscala   = 1.0f;
uint32_t audioUltimo = 0;
Nota     agBuf[MAX_NOTAS_SOM];         // som agendado para um instante da musica
uint8_t  agTam       = 0;
bool     agAtivo     = false;
uint32_t agQuando    = 0;
uint32_t agLimite    = 0;
Nota     montagem[MAX_NOTAS_SOM];      // rascunho para montar os sons
uint16_t hwFreq      = 0;
uint16_t hwDuty      = 0;

// Render (somente nucleo 0)
uint8_t  morroLonge[PERIODO];
uint32_t poseMs = POSE_MS_MAX;

// ---------- Contracao ----------
// Instante exato do inicio da contracao (ms). A tarefa EMG grava aqui (ver emg_musculo.h).
volatile uint32_t ultimoInicioContracao = 0;
volatile bool     contracaoAtiva = false;   // nivel atual (status em tempo real para o dashboard)
uint8_t  faseTurno = 0;                     // fase do ciclo em que o Bip avisou

// ---------- Registro da sessao ----------
Evento   eventos[MAX_EVENTOS];
volatile int      nEventos = 0;
volatile bool     sessaoAtiva = false;
uint32_t sessaoInicioMs = 0;
time_t   sessaoInicioEpoch = 0;
volatile uint32_t sessaoDuracaoMs = 0;
uint16_t sessaoEnergia = 0;
uint8_t  sessaoFaseInicial = 0;
volatile int      portaisPorSessao = PORTAIS_PADRAO;
volatile int      alvosSessao = 0;
volatile int      acertosSessao = 0;
volatile uint32_t ultimoIdSalvo = 0;
volatile bool     ultimaSalva = false;      // a ultima sessao ja esta gravada (texto da tela inicial)

// "OPS" (sem contracao) so vira evento depois de 1 tempo: se o paciente contrair logo depois,
// o jogo transforma em TARDE e registra o desvio real.
bool     missPendente = false;
int32_t  missCiclo = 0;
uint32_t missAlvoT = 0;
uint8_t  missFase = 0;

bool     encerrando = false;                // ultimo portal ja resolvido: termina em fimEm
uint32_t fimEm = 0;

volatile bool     salvarPendente = false;
volatile uint32_t salvarApos = 0;
volatile bool     pedidoEncerrar = false;
volatile uint32_t bloqueioInicioAte = 0;

volatile uint32_t seqAoVivo = 0;
const int TAM_FILA_AO_VIVO = 32;
EventoAoVivo filaAoVivo[TAM_FILA_AO_VIVO];
portMUX_TYPE muxAoVivo = portMUX_INITIALIZER_UNLOCKED;

// ---------- Tela / rede ----------
volatile bool     pedidoReiniciarTela = false;   // atendido pela tarefa de renderizacao
volatile uint32_t reiniciarTelaApos = 0;         // instante a partir do qual o reset pode ser feito
volatile bool     redeMudou = false;
volatile uint32_t ipAtual = 0;                   // 0 = sem WiFi
esp_reset_reason_t motivoReset = ESP_RST_UNKNOWN;
int  reiniciosAnormais = 0;
volatile bool modoSemRede = false;
bool contadorReiniciosZerado = false;

// ================================ AUDIO (LEDC) ========================================
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
void buzzerIniciar()          { ledcAttach(PINO_BUZZER, 2000, 10); ledcWrite(PINO_BUZZER, 0); }
void buzzerFreq(uint32_t f)   { ledcWriteTone(PINO_BUZZER, f); }   // tambem deixa a resolucao em 10 bits
void buzzerDuty(uint32_t d)   { ledcWrite(PINO_BUZZER, d); }
#else
#define CANAL_BUZZER 0
void buzzerIniciar()          { ledcSetup(CANAL_BUZZER, 2000, 10); ledcAttachPin(PINO_BUZZER, CANAL_BUZZER); ledcWrite(CANAL_BUZZER, 0); }
void buzzerFreq(uint32_t f)   { ledcWriteTone(CANAL_BUZZER, f); }
void buzzerDuty(uint32_t d)   { ledcWrite(CANAL_BUZZER, d); }
#endif

void buzzerSilencio() {
  if (hwDuty != 0) { buzzerDuty(0); hwDuty = 0; }
}

// Toca freq com largura de pulso duty (0..512). So reprograma o timer quando a frequencia
// muda de verdade (mais que ~0,3%), para evitar estalos.
void buzzerTocar(uint16_t freq, uint16_t duty) {
  if (freq < 40 || duty == 0) { buzzerSilencio(); return; }
  if (duty > 512) duty = 512;
  int32_t dif = (int32_t)freq - (int32_t)hwFreq;
  if (dif < 0) dif = -dif;
  if (hwFreq == 0 || dif * 300 > (int32_t)hwFreq) {
    buzzerFreq(freq);          // ledcWriteTone poe o pulso em 50%: a largura certa vem logo abaixo
    hwFreq = freq;
    hwDuty = 0xFFFF;
  }
  if (duty != hwDuty) { buzzerDuty(duty); hwDuty = duty; }
}

uint16_t freqMidi(uint8_t m) {
  return (uint16_t)lroundf(440.0f * powf(2.0f, ((int)m + TRANSPOR - 69) / 12.0f));
}

uint32_t duracaoTotal(const Nota* s, uint8_t n) {
  uint32_t total = 0;
  for (uint8_t i = 0; i < n; i++) total += s[i].ms;
  return total;
}

uint32_t duracaoEscalada(uint16_t ms) {
  uint32_t d = (uint32_t)(ms * somEscala);
  return d < 1 ? 1 : d;
}

void carregarSom(const Nota* s, uint8_t n, uint32_t agora, uint32_t limiteMs) {
  if (n == 0) return;
  if (n > MAX_NOTAS_SOM) n = MAX_NOTAS_SOM;
  memcpy(somBuf, s, n * sizeof(Nota));
  uint32_t total = duracaoTotal(somBuf, n);
  somEscala   = (limiteMs > 0 && total > limiteMs) ? (float)limiteMs / (float)total : 1.0f;
  somTam      = n;
  somIdx      = 0;
  somAtivo    = true;
  notaInicio  = agora;
  notaDur     = duracaoEscalada(somBuf[0].ms);
  audioUltimo = agora - AUDIO_PASSO_MS;
}

// Toca agora (substitui o som atual e cancela o agendado). limiteMs > 0 comprime o som.
void tocarSom(const Nota* som, uint8_t tam, uint32_t agora, uint32_t limiteMs) {
  agAtivo = false;
  carregarSom(som, tam, agora, limiteMs);
}

// Agenda um som para um instante exato do relogio da musica.
void agendarSom(const Nota* som, uint8_t tam, uint32_t quando, uint32_t limiteMs) {
  if (tam == 0) return;
  if (tam > MAX_NOTAS_SOM) tam = MAX_NOTAS_SOM;
  memcpy(agBuf, som, tam * sizeof(Nota));
  agTam    = tam;
  agQuando = quando;
  agLimite = limiteMs;
  agAtivo  = true;
}

void atualizarAudio(uint32_t agora) {
  if (agAtivo && (int32_t)(agora - agQuando) >= 0) {
    agAtivo = false;
    carregarSom(agBuf, agTam, agora, agLimite);
  }
  if (!somAtivo) return;

  bool trocou = false;
  while ((int32_t)(agora - (notaInicio + notaDur)) >= 0) {
    notaInicio += notaDur;
    if (++somIdx >= somTam) { somAtivo = false; buzzerSilencio(); return; }
    notaDur = duracaoEscalada(somBuf[somIdx].ms);
    if ((int32_t)(agora - notaInicio) > 50) notaInicio = agora;
    trocou = true;
  }
  if (!trocou && (agora - audioUltimo) < AUDIO_PASSO_MS) return;
  audioUltimo = agora;

  const Nota& n = somBuf[somIdx];
  uint32_t dt = agora - notaInicio;
  // pausa, ou os ultimos ms de cada nota (separa notas iguais seguidas)
  if (n.freq == 0 || (notaDur > 40 && dt + 6 >= notaDur)) { buzzerSilencio(); return; }

  const Timbre& t = TIMBRES[n.timbre < N_TIMBRES ? n.timbre : (uint8_t)T_UI];
  float x = (float)dt / (float)notaDur;
  if (x > 1.0f) x = 1.0f;

  float f = (float)n.freq * (1.0f + (t.queda - 1.0f) * x);
  if (t.chirpMs > 0 && dt < t.chirpMs) f *= powf(t.chirp, 1.0f - (float)dt / (float)t.chirpMs);
  if (t.altMs > 0 && (t.altAteMs == 0 || dt < t.altAteMs)) {
    uint8_t qtd = (t.alt2 > 0.0f) ? 3 : 2;
    uint8_t k = (uint8_t)((dt / t.altMs) % qtd);
    if (k == 1)      f *= t.alt1;
    else if (k == 2) f *= t.alt2;
  }

  float r = 1.0f - x;                                                   // decaimento curvo
  float d = (float)t.dutyFim + ((float)t.dutyIni - (float)t.dutyFim) * r * r;
  if (t.tremHz > 0 && fmodf((float)dt * 0.001f * t.tremHz, 1.0f) >= 0.5f) d *= (1.0f - t.tremProf);
  if (dt < 6) d *= 0.35f + 0.65f * (float)dt / 6.0f;                     // ataque suave (sem estalo)
  buzzerTocar((uint16_t)lroundf(f), (uint16_t)lroundf(d));
}

// ================================ LEDS / ESTADO =======================================
void acenderLed(int8_t indice) {
  for (uint8_t i = 0; i < 3; i++) digitalWrite(PINOS_LED[i], (i == indice) ? HIGH : LOW);
}

void marcarMudanca() {
  jogo.versaoHud++;
  precisaPublicar = true;
}

void publicarEstado() {
  portENTER_CRITICAL(&muxEstado);
  compartilhado = jogo;
  portEXIT_CRITICAL(&muxEstado);
}

// ================================ RELOGIO DA MUSICA ===================================
float passoDaFase(uint8_t f) { return 30000.0f / (float)FASES[f % N_FASES].bpm; }   // ms por colcheia

Relogio relogioDoJogo(const Estado& s) {
  Relogio r = { s.inicioCiclo, s.cicloAncora, s.passoMs, (uint8_t)(s.nivel % N_FASES) };
  return r;
}

// Na tela inicial os robos demonstram a fase escolhida, sem som.
Relogio relogioDemo(uint8_t fase) {
  Relogio r = { 0, 0, passoDaFase(fase), (uint8_t)(fase % N_FASES) };
  return r;
}

uint32_t inicioDoCiclo(const Relogio& r, int32_t k) {
  return r.inicio + (uint32_t)(int32_t)lroundf((float)(k - r.ancora) * 8.0f * r.passo);
}

// Instante de cada nota do ciclo k: 0 Faisca, 1 Bloco, 2 Bip avisa, 3 pulo.
// (meia colcheia de folga depois do inicio do ciclo)
uint32_t instanteSlot(const Relogio& r, int32_t k, uint8_t slot) {
  return inicioDoCiclo(r, k) + (uint32_t)lroundf(((float)FASES[r.fase].passo[slot] + 0.5f) * r.passo);
}

int32_t cicloEm(const Relogio& r, uint32_t t) {
  float c = (float)(int32_t)(t - r.inicio) / (8.0f * r.passo);
  return r.ancora + (int32_t)floorf(c);
}

// Ultimo robo que cantou no instante t (o pulo conta como vez do Bip).
uint8_t slotAtual(const Relogio& r, uint32_t t) {
  int32_t k = cicloEm(r, t);
  for (int8_t sl = 3; sl >= 0; sl--)
    if ((int32_t)(t - instanteSlot(r, k, (uint8_t)sl)) >= 0) return sl == 3 ? (uint8_t)R_BIP : (uint8_t)sl;
  return R_BIP;
}

// k = ciclos desde o inicio da fase (cada fase sempre comeca no seu primeiro acorde)
const Acorde& acordeDoCiclo(uint8_t fase, int32_t k) {
  const Fase& F = FASES[fase % N_FASES];
  if (k < 0) k = 0;
  return F.acordes[k % F.nAcordes];
}

float tempoMs() { return 2.0f * jogo.passoMs; }   // 1 tempo (seminima) da fase atual

// ================================ VOZES ===============================================
void cantarSlot(uint8_t slot, const Acorde& a, uint32_t agora) {
  if (slot == 0)      montagem[0] = { freqMidi(a.grave), DUR_GRAVE, T_GRAVE };
  else if (slot == 1) montagem[0] = { freqMidi(a.medio), DUR_MEDIO, T_MEDIO };
  else                montagem[0] = { freqMidi(a.agudo), DUR_AGUDO, T_AGUDO };
  tocarSom(montagem, 1, agora, 0);
}

void tocarErro(uint32_t agora) {
  montagem[0] = { freqMidi(65), DUR_ERRO,     T_ERRO };   // Fa
  montagem[1] = { REST,         25,           T_UI   };
  montagem[2] = { freqMidi(59), DUR_ERRO,     T_ERRO };   // Si   (tritono: briga com o Fa)
  montagem[3] = { REST,         25,           T_UI   };
  montagem[4] = { freqMidi(58), DUR_ERRO * 2, T_ERRO };   // La#  (fora do tom: meio tom abaixo do Si)
  tocarSom(montagem, 5, agora, 0);
}

// As 4 notas do primeiro acorde da fase, bem rapidas (inicio) ou de tras pra frente (fim).
void tocarArpejo(uint8_t fase, bool descendo, uint32_t agora, uint32_t limite) {
  const Acorde& a = FASES[fase % N_FASES].acordes[0];
  const uint8_t  m[4] = { a.grave, a.medio, a.agudo, a.pulo };
  const uint8_t  t[4] = { T_GRAVE, T_MEDIO, T_AGUDO, T_PULO };
  for (uint8_t i = 0; i < 4; i++) {
    uint8_t j = descendo ? 3 - i : i;
    montagem[i] = { freqMidi(m[j]), (uint16_t)(i == 3 ? 300 : 110), t[j] };
  }
  tocarSom(montagem, 4, agora, limite);
}

// Um ciclo da fase no andamento real (previa ao trocar de fase na tela inicial).
void agendarPreviaFase(uint8_t fase, uint32_t quando) {
  const Fase&   F = FASES[fase % N_FASES];
  const Acorde& a = F.acordes[0];
  float passo = passoDaFase(fase);
  const uint8_t  m[4]   = { a.grave, a.medio, a.agudo, a.pulo };
  const uint8_t  t[4]   = { T_GRAVE, T_MEDIO, T_AGUDO, T_PULO };
  const uint16_t dur[4] = { DUR_GRAVE, DUR_MEDIO, DUR_AGUDO, DUR_PULO };
  uint8_t n = 0;
  for (uint8_t i = 0; i < 4; i++) {
    uint32_t ini = (uint32_t)lroundf(F.passo[i] * passo);
    uint32_t fim = (i < 3) ? (uint32_t)lroundf(F.passo[i + 1] * passo) : ini + dur[3];
    uint32_t d   = (fim - ini < dur[i]) ? fim - ini : dur[i];
    montagem[n++] = { freqMidi(m[i]), (uint16_t)d, t[i] };
    if (fim - ini > d) montagem[n++] = { REST, (uint16_t)(fim - ini - d), T_UI };
  }
  agendarSom(montagem, n, quando, 0);
}

// Pede um reset completo do display (feito pela tarefa de renderizacao, dona do SPI da tela).
void pedirReinicioTela(uint32_t atrasoMs) {
  reiniciarTelaApos   = millis() + atrasoMs;
  pedidoReiniciarTela = true;
}

// ============================ REGISTRO DA SESSAO ======================================
static inline bool ehAcerto(char r) { return r == 'P' || r == 'E' || r == 'L'; }

// duracao de 1 tempo (seminima) da fase, em ms -> BPM = 60000 / periodo
uint16_t periodoDaFase(uint8_t f) { return (uint16_t)lroundf(60000.0f / (float)FASES[f % N_FASES].bpm); }

// quantos tempos o aviso do Bip acontece antes do pulo (1 nas fases 1 e 2; 1,5 nas fases 3 e 4)
float avisoEmTempos(uint8_t f) {
  const Fase& F = FASES[f % N_FASES];
  return (float)(F.passo[3] - F.passo[2]) / 2.0f;
}

// Grava um evento da sessao e o publica na fila do "Tempo real" (somente nucleo 1).
void registrarEvento(char r, int32_t dt, uint32_t instante, uint8_t fase) {
  if (!sessaoAtiva) return;
  if (r != 'X') {
    alvosSessao++;
    if (ehAcerto(r)) acertosSessao++;
    jogo.portaisFeitos = (uint16_t)alvosSessao;
    marcarMudanca();
  }
  uint32_t t = ((int32_t)(instante - sessaoInicioMs) > 0) ? instante - sessaoInicioMs : 0;
  int16_t  d = (int16_t)constrain(dt, -30000, 30000);
  if (nEventos < MAX_EVENTOS) {
    Evento& e = eventos[nEventos];
    e.t = t; e.dt = d; e.fase = fase; e.r = r;
    nEventos++;
  }
  portENTER_CRITICAL(&muxAoVivo);
  seqAoVivo++;
  EventoAoVivo& a = filaAoVivo[seqAoVivo % TAM_FILA_AO_VIVO];
  a.seq = seqAoVivo; a.t = t; a.dt = d; a.periodo = periodoDaFase(fase);
  a.combo = jogo.combo; a.score = jogo.energia; a.fase = fase; a.r = r;
  portEXIT_CRITICAL(&muxAoVivo);
}

// Ultimo portal da sessao ja resolvido: deixa o Bip pousar e comemorar, depois encerra.
void verificarFimPorPortais(uint32_t agora) {
  if (encerrando || jogo.portaisMeta == 0 || missPendente) return;   // meta fixada no START
  if (alvosSessao < (int)jogo.portaisMeta) return;
  encerrando = true;
  fimEm = jogo.turnoT + FIM_APOS_ULTIMO_MS;
  if ((int32_t)(fimEm - agora) < 300) fimEm = agora + 300;
}

// O "OPS" vira evento M quando passa 1 tempo do pulo sem contracao (ou no fim da sessao).
void finalizarMissPendente(uint32_t agora, bool forcar) {
  if (!missPendente) return;
  if (!forcar && (int32_t)(agora - missAlvoT) < (int32_t)tempoMs()) return;
  missPendente = false;
  registrarEvento('M', 0, missAlvoT, missFase);
  verificarFimPorPortais(agora);
}

// Desvio de uma contracao fora da vez em relacao ao pulo mais proximo (negativo = antecipou).
int32_t desvioAlvoMaisProximo(uint32_t instante) {
  Relogio r = relogioDoJogo(jogo);
  int32_t  melhor = 0;
  uint32_t melhorAbs = 0xFFFFFFFF;
  for (int32_t k = jogo.ciclo - 1; k <= jogo.ciclo + 1; k++) {
    if (k < 0) continue;
    int32_t  d = (int32_t)(instante - instanteSlot(r, k, 3));
    uint32_t a = (uint32_t)(d < 0 ? -d : d);
    if (a < melhorAbs) { melhorAbs = a; melhor = d; }
  }
  return melhor;
}

// ================================ LOGICA DO JOGO ======================================
void iniciarJogo(uint32_t agora) {
  jogo.ativo        = true;
  jogo.passoMs      = passoDaFase(jogo.nivel);
  jogo.ciclo        = -1;           // um compasso de contagem antes do primeiro portal
  jogo.cicloAncora  = 0;            // o ciclo 0 (primeiro acorde) comeca depois da contagem
  jogo.inicioCiclo  = agora + (uint32_t)lroundf(8.0f * jogo.passoMs);
  jogo.vez          = 3;
  jogo.turnoCiclo   = -1;
  jogo.turnoT       = agora;
  jogo.bipEvento    = EV_NENHUM;
  jogo.bipPerfeito  = false;
  jogo.bipT0        = agora;
  jogo.bipTFim      = agora;
  jogo.bipTurno     = -1;
  jogo.cicloApagado = -100;
  jogo.feedbackTipo = FB_NENHUM;
  jogo.feedbackAte  = agora;
  jogo.festaAte     = agora;
  jogo.energia      = 0;
  jogo.acertos      = 0;
  jogo.combo        = 0;
  jogo.erros        = 0;
  jogo.portaisFeitos = 0;
  jogo.portaisMeta  = (uint16_t)(portaisPorSessao > 0 ? portaisPorSessao : 0);

  slotsTocados = 0;
  errouFora    = false;
  fasePendente = -1;

  // nova sessao de registro
  nEventos          = 0;
  alvosSessao       = 0;
  acertosSessao     = 0;
  missPendente      = false;
  encerrando        = false;
  pedidoEncerrar    = false;
  ultimaSalva       = false;
  sessaoInicioMs    = agora;
  sessaoInicioEpoch = relogioValido() ? time(nullptr) : 0;
  sessaoFaseInicial = jogo.nivel;
  sessaoAtiva       = true;
#if REINICIAR_TELA_NA_SESSAO
  pedirReinicioTela(0);             // acontece durante o compasso de contagem
#endif

  acenderLed(-1);
  tocarArpejo(jogo.nivel, false, agora, (uint32_t)(8.0f * jogo.passoMs * 0.6f));
  marcarMudanca();
  Serial.printf("INICIO;fase=%u;%s;bpm=%u;portais=%d\n", jogo.nivel + 1, FASES[jogo.nivel].nome,
                FASES[jogo.nivel].bpm, portaisPorSessao);
}

void encerrarJogo(uint32_t agora) {
  Serial.printf("FIM;energia=%u;acertos=%u;erros=%u;recorde=%u\n",
                jogo.energia, jogo.acertos, jogo.erros, jogo.recorde);
  jogo.ativo      = false;
  jogo.temUltima  = true;
  jogo.ultEnergia = jogo.energia;
  jogo.ultAcertos = jogo.acertos;
  jogo.ultErros   = jogo.erros;
  if (fasePendente >= 0) { jogo.nivel = (uint8_t)fasePendente; fasePendente = -1; }
  jogo.passoMs    = passoDaFase(jogo.nivel);
  ledDemoAtual = -1;
  tocarArpejo(jogo.nivel, true, agora, 0);
  marcarMudanca();
}

// Fim da sessao (portais concluidos, dashboard ou botao NIVEL): fecha o registro e pede a gravacao.
void finalizarSessao(uint32_t agora) {
  finalizarMissPendente(agora, true);
  sessaoAtiva     = false;
  sessaoDuracaoMs = agora - sessaoInicioMs;
  sessaoEnergia   = jogo.energia;
  encerrando      = false;
  pedidoEncerrar  = false;
  encerrarJogo(agora);

  if (nEventos > 0) {                           // a tarefa de rede grava na flash
    salvarApos     = agora + ESPERA_SALVAR_MS;
    salvarPendente = true;
  }
  bloqueioInicioAte   = agora + BLOQUEIO_REINICIO_MS;   // precisa relaxar antes de recomecar
  pedirReinicioTela(0);
  Serial.printf("SESSAO;eventos=%d;alvos=%d;acertos=%d;duracao_ms=%lu\n", nEventos, alvosSessao,
                acertosSessao, (unsigned long)sessaoDuracaoMs);
}

void definirFeedback(uint8_t tipo, uint32_t agora) {
  jogo.feedbackTipo = tipo;
  jogo.feedbackAte  = agora + DURACAO_FEEDBACK_MS;
}

void registrarAcerto(uint32_t agora, int32_t desvioMs, int32_t ciclo, uint32_t instante) {
  bool perfeito = fabsf((float)desvioMs) <= JANELA_PERFEITO * tempoMs();

  jogo.acertos++;
  jogo.energia += perfeito ? PONTOS_PERFEITO : PONTOS_BOM;
  jogo.combo++;
  if (jogo.combo > jogo.recorde) jogo.recorde = jogo.combo;

  // o salto comeca agora e pousa 2 colcheias depois do instante ideal (como os outros robos)
  jogo.bipEvento   = EV_ACERTO;
  jogo.bipPerfeito = perfeito;
  jogo.bipT0       = agora;
  jogo.bipTFim     = jogo.turnoT + (uint32_t)(2.0f * jogo.passoMs);
  uint32_t minimo  = (uint32_t)(1.2f * jogo.passoMs);
  if ((int32_t)(jogo.bipTFim - agora) < (int32_t)minimo) jogo.bipTFim = agora + minimo;
  jogo.bipTurno    = ciclo;

  if ((jogo.combo % COMBO_ESPECIAL) == 0) {
    jogo.festaAte = agora + DURACAO_FESTA_MS;
    definirFeedback(FB_COMBO, agora);
  } else {
    definirFeedback(perfeito ? FB_PERFEITO : FB_BOM, agora);
  }

  // 4a nota: se contraiu um pouco antes, espera o tempo certo; se foi um pouco depois, toca ja
  montagem[0] = { freqMidi(notaPulo), DUR_PULO, T_PULO };
  if ((int32_t)(jogo.turnoT - agora) > 0) agendarSom(montagem, 1, jogo.turnoT, 0);
  else                                    tocarSom(montagem, 1, agora, 0);

  marcarMudanca();
  registrarEvento(perfeito ? 'P' : (desvioMs < 0 ? 'E' : 'L'), desvioMs, instante, faseTurno);
  verificarFimPorPortais(agora);
  Serial.printf("ACERTO;%s;ciclo=%ld;desvio_ms=%ld;combo=%u;energia=%u;acorde=%s\n",
                perfeito ? "PERFEITO" : "BOM", (long)ciclo, (long)desvioMs,
                jogo.combo, jogo.energia, acordeTurno);
}

// tipo = EV_SEM, EV_CEDO ou EV_TARDE. resolveTurno = consome a vez do Bip deste ciclo.
void registrarFalha(uint32_t agora, uint8_t tipo, int32_t ciclo, bool resolveTurno,
                    const char* motivo, int32_t desvioMs) {
  jogo.bipEvento = tipo;
  jogo.bipT0     = agora;
  jogo.combo     = 0;
  jogo.erros++;
  if (resolveTurno) {
    jogo.bipTurno     = ciclo;
    jogo.cicloApagado = ciclo;
  }
  if (tipo == EV_SEM)       definirFeedback(FB_SEM, agora);
  else if (tipo == EV_CEDO) definirFeedback(FB_CEDO, agora);
  else                      definirFeedback(FB_TARDE, agora);
  tocarErro(agora);
  marcarMudanca();
  Serial.printf("ERRO;%s;ciclo=%ld;desvio_ms=%ld;erros=%u\n", motivo, (long)ciclo,
                (long)desvioMs, jogo.erros);
}

// Contraiu logo depois de um "sem contracao": vira TARDE (nao conta um segundo erro).
void converterEmTarde(uint32_t agora, uint32_t instante) {
  jogo.bipEvento = EV_TARDE;
  jogo.bipT0     = agora;
  definirFeedback(FB_TARDE, agora);
  tocarErro(agora);
  marcarMudanca();
  if (missPendente && missCiclo == jogo.turnoCiclo) {
    missPendente = false;
    registrarEvento('T', (int32_t)(instante - missAlvoT), instante, missFase);
    verificarFimPorPortais(agora);
  }
  Serial.printf("ERRO;TARDE;ciclo=%ld;desvio_ms=%ld;erros=%u\n", (long)jogo.turnoCiclo,
                (long)(int32_t)(instante - jogo.turnoT), jogo.erros);
}

// contracaoNoQuadro: ha uma contracao para tratar nesta volta do loop. Nesse caso a checagem de
// "sem contracao" espera a contracao ser classificada (pelo instante real em que ela comecou).
void atualizarRitmo(uint32_t agora, bool contracaoNoQuadro) {
  Relogio r = relogioDoJogo(jogo);

  // virada de ciclo (sem deriva: os instantes saem sempre do mesmo relogio)
  while ((int32_t)(agora - inicioDoCiclo(r, jogo.ciclo + 1)) >= 0) {
    jogo.ciclo++;
    slotsTocados = 0;
    if (fasePendente >= 0) {                    // nova fase vale a partir deste ciclo
      jogo.inicioCiclo = inicioDoCiclo(r, jogo.ciclo);
      jogo.cicloAncora = jogo.ciclo;
      jogo.nivel       = (uint8_t)fasePendente;
      jogo.passoMs     = passoDaFase(jogo.nivel);
      fasePendente     = -1;
      r = relogioDoJogo(jogo);
      Serial.printf("FASE;%u;%s;bpm=%u\n", jogo.nivel + 1, FASES[jogo.nivel].nome, FASES[jogo.nivel].bpm);
    }
    marcarMudanca();
  }

  // as 3 notas dos robos, cada uma no seu instante (depois do ultimo portal da sessao, param)
  if (jogo.ciclo >= 0 && !(encerrando && jogo.ciclo > jogo.turnoCiclo)) {
    for (uint8_t sl = 0; sl < 3; sl++) {
      if (slotsTocados & (1 << sl)) continue;
      uint32_t ts = instanteSlot(r, jogo.ciclo, sl);
      if ((int32_t)(agora - ts) < 0) break;
      slotsTocados |= (uint8_t)(1 << sl);
      errouFora = false;
      jogo.vez  = sl;
      acenderLed(sl);
      const Acorde& a = acordeDoCiclo(jogo.nivel, jogo.ciclo - jogo.cicloAncora);
      if ((int32_t)(agora - ts) < 100) cantarSlot(sl, a, agora);
      if (sl == 2) {                            // Bip avisou: abre a vez do jogador
        finalizarMissPendente(agora, true);
        jogo.turnoCiclo = jogo.ciclo;
        jogo.turnoT     = instanteSlot(r, jogo.ciclo, 3);
        notaPulo        = a.pulo;
        acordeTurno     = a.nome;
        faseTurno       = jogo.nivel;
      }
      marcarMudanca();
    }
  }

  // a janela do pulo passou sem contracao
  if (!contracaoNoQuadro && jogo.turnoCiclo >= 0 && jogo.bipTurno != jogo.turnoCiclo &&
      (int32_t)(agora - jogo.turnoT) > (int32_t)(JANELA_BOM * tempoMs())) {
    registrarFalha(agora, EV_SEM, jogo.turnoCiclo, true, "SEM_CONTRACAO", (int32_t)(agora - jogo.turnoT));
    missPendente = true;
    missCiclo    = jogo.turnoCiclo;
    missAlvoT    = jogo.turnoT;
    missFase     = faseTurno;
  }

  finalizarMissPendente(agora, false);
}

// instante = quando a contracao comecou de fato (limiar do EMG); agora = quando o loop a viu.
void checarContracao(uint32_t agora, uint32_t instante) {
  int32_t jan    = (int32_t)(JANELA_BOM * tempoMs());
  int32_t d      = (int32_t)(instante - jogo.turnoT);
  bool    valido = jogo.turnoCiclo >= 0;

  if (valido && jogo.bipTurno != jogo.turnoCiclo) {                 // vez do jogador aberta
    if (d < -jan) {
      registrarFalha(agora, EV_CEDO, jogo.turnoCiclo, true, "CEDO", d);
      registrarEvento('C', d, instante, faseTurno);
      verificarFimPorPortais(agora);
    } else if (d > jan) {
      registrarFalha(agora, EV_TARDE, jogo.turnoCiclo, true, "TARDE", d);
      registrarEvento('T', d, instante, faseTurno);
      verificarFimPorPortais(agora);
    } else {
      registrarAcerto(agora, d, jogo.turnoCiclo, instante);
    }
  } else if (valido && jogo.bipEvento == EV_SEM && jogo.bipTurno == jogo.turnoCiclo &&
             d < (int32_t)tempoMs()) {
    converterEmTarde(agora, instante);                              // contraiu logo depois da vez
  } else if (valido && jogo.bipTurno == jogo.turnoCiclo && d <= jan) {
    // vez ja resolvida neste ciclo: contracoes extras sao ignoradas
  } else if (!errouFora) {
    errouFora = true;
    registrarFalha(agora, EV_CEDO, jogo.ciclo, false, "FORA_DO_TEMPO", 0);
    registrarEvento('X', desvioAlvoMaisProximo(instante), instante, jogo.nivel);
  }
}

void mudarNivel(uint32_t agora) {
  uint8_t atual = (fasePendente >= 0) ? (uint8_t)fasePendente : jogo.nivel;
  uint8_t prox  = (uint8_t)((atual + 1) % N_FASES);
  if (jogo.ativo) {
    fasePendente = (int8_t)prox;              // entra no proximo ciclo, sem quebrar o compasso
  } else {
    jogo.nivel   = prox;
    jogo.passoMs = passoDaFase(prox);
  }
  uint8_t qtd = (uint8_t)(2 * (prox + 1) - 1);
  tocarSom(SOM_NIVEL, qtd, agora, 0);
  if (!jogo.ativo) agendarPreviaFase(prox, agora + duracaoTotal(SOM_NIVEL, qtd) + 250);
  marcarMudanca();
  Serial.printf("NIVEL;%u;%s;bpm=%u\n", prox + 1, FASES[prox].nome, FASES[prox].bpm);
}

// Retorna true no instante em que uma contracao comeca e devolve em "instante" quando ela comecou.
bool detectarContracao(uint32_t agora, uint32_t& instante) {
  instante = agora;
#if ENTRADA_EMG
  // A tarefa EMG (1 kHz, mesmo nucleo) grava o instante do cruzamento do limiar e depois
  // incrementa o contador; o loop roda milhares de vezes por segundo e so le os dois.
  static uint32_t iniciosVistos = 0;
  contracaoAtiva = emgContraindo;
  uint32_t n = emgInicios;
  if (n == iniciosVistos) return false;
  iniciosVistos = n;
  uint32_t t = ultimoInicioContracao;
  if ((int32_t)(agora - t) >= 0 && (agora - t) < 250) instante = t;
  return true;
#else
  bool leitura = digitalRead(PINO_BOTAO_PLAY);
  contracaoAtiva = (playEstado == LOW);
  if (leitura != playEstado && (agora - playUltimaBorda) >= DEBOUNCE_MS) {
    playEstado = leitura;
    playUltimaBorda = agora;
    contracaoAtiva = (leitura == LOW);
    return leitura == LOW;
  }
  return false;
#endif
}

// Segurar NIVEL na tela inicial: recalibra o repouso do sensor e reinicia o display.
void acaoSegurarParado(uint32_t agora) {
#if ENTRADA_EMG
  emgRecalibrar();
#endif
  pedirReinicioTela(0);
  montagem[0] = { 660, 80, T_UI };
  montagem[1] = { REST, 40, T_UI };
  montagem[2] = { 440, 160, T_UI };
  tocarSom(montagem, 3, agora, 0);
  Serial.println("RECALIBRAR;tela reiniciada");
}

void verificarBotaoNivel(uint32_t agora) {
  bool leitura = digitalRead(PINO_BOTAO_NIVEL);
  if (leitura != nivelEstado && agora - nivelUltimaMudanca > DEBOUNCE_MS) {
    nivelUltimaMudanca = agora;
    nivelEstado = leitura;
    if (leitura == LOW) {
      nivelInicioPress = agora;
      nivelLongoFeito = false;
    } else if (!nivelLongoFeito) {
      mudarNivel(agora);
    }
  }
  if (nivelEstado == LOW && !nivelLongoFeito) {
    uint32_t segurando = agora - nivelInicioPress;
    if (jogo.ativo && segurando >= TEMPO_SEGURAR_SAIR) {
      nivelLongoFeito = true;
      finalizarSessao(agora);
    } else if (!jogo.ativo && segurando >= TEMPO_SEGURAR_CALIBRAR) {
      nivelLongoFeito = true;
      acaoSegurarParado(agora);
    }
  }
}

void atualizarLedsDemo(uint32_t agora) {
  int8_t a = (int8_t)slotAtual(relogioDemo(jogo.nivel), agora);
  if (a != ledDemoAtual) {
    ledDemoAtual = a;
    acenderLed(a);
  }
}

// ============================ AUXILIARES DE DESENHO ===================================
static inline int16_t ri(float v) { return (int16_t)lroundf(v); }
static inline float limitar(float v, float a, float b) { return v < a ? a : (v > b ? b : v); }

uint16_t rgb565Display(uint32_t hex) {
  uint8_t r = (hex >> 16) & 0xFF, g = (hex >> 8) & 0xFF, b = hex & 0xFF;
  uint16_t v = (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
  return (uint16_t)((v >> 8) | (v << 8));       // bytes ja na ordem enviada ao display
}

void aplicarPaleta(uint8_t bioma) {
  for (uint8_t i = 0; i < N_FIXAS; i++) paleta[i] = rgb565Display(CORES_FIXAS[i]);
  for (uint8_t i = N_FIXAS; i < N_CORES; i++) paleta[i] = rgb565Display(CORES_BIOMA[bioma][i - N_FIXAS]);
}

void elipseClip(float cx, float cy, float rx, float ry, uint8_t cor, int16_t xmin, int16_t xmax) {
  if (rx < 0.5f) rx = 0.5f;
  if (ry < 0.5f) ry = 0.5f;
  int16_t y0 = ri(cy - ry), y1 = ri(cy + ry);
  for (int16_t y = y0; y <= y1; y++) {
    float d = ((float)y - cy) / ry;
    float f = 1.0f - d * d;
    if (f < 0.0f) continue;
    float hw = rx * sqrtf(f);
    int16_t xa = ri(cx - hw), xb = ri(cx + hw);
    if (xa < xmin) xa = xmin;
    if (xb > xmax) xb = xmax;
    if (xb >= xa) tela->drawFastHLine(xa, y, xb - xa + 1, cor);
  }
}

void elipse(float cx, float cy, float rx, float ry, uint8_t cor) {
  elipseClip(cx, cy, rx, ry, cor, -32000, 32000);
}

void elipseBorda(float cx, float cy, float rx, float ry, uint8_t cor, uint8_t borda, float esp) {
  elipse(cx, cy, rx + esp, ry + esp, borda);
  elipse(cx, cy, rx, ry, cor);
}

void elipseTraco(float cx, float cy, float rx, float ry, uint8_t cor) {
  int n = (int)(6.2832f * (rx > ry ? rx : ry));
  for (int i = 0; i < n; i++) {
    float a = 6.2832f * i / n;
    int16_t x = ri(cx + cosf(a) * rx), y = ri(cy + sinf(a) * ry);
    tela->fillRect(x, y, 2, 2, cor);
  }
}

void linha(float x0, float y0, float x1, float y1, uint8_t esp, uint8_t cor) {
  int16_t a = ri(x0), b = ri(y0), c = ri(x1), d = ri(y1);
  if (esp <= 1) { tela->drawLine(a, b, c, d, cor); return; }
  int8_t r0 = -(int8_t)((esp - 1) / 2), r1 = (int8_t)(esp / 2);
  for (int8_t ox = r0; ox <= r1; ox++)
    for (int8_t oy = r0; oy <= r1; oy++) tela->drawLine(a + ox, b + oy, c + ox, d + oy, cor);
}

void tri(float x0, float y0, float x1, float y1, float x2, float y2, uint8_t cor) {
  tela->fillTriangle(ri(x0), ri(y0), ri(x1), ri(y1), ri(x2), ri(y2), cor);
}

// triangulo com contorno: um triangulo escuro um pouco maior por baixo
void triBorda(float x0, float y0, float x1, float y1, float x2, float y2, uint8_t cor, uint8_t borda, float esp) {
  float cx = (x0 + x1 + x2) / 3.0f, cy = (y0 + y1 + y2) / 3.0f;
  float px[3] = { x0, x1, x2 }, py[3] = { y0, y1, y2 };
  float ex[3], ey[3];
  for (int i = 0; i < 3; i++) {
    float dx = px[i] - cx, dy = py[i] - cy;
    float m = sqrtf(dx * dx + dy * dy);
    float f = (m > 0.1f) ? (m + esp * 1.8f) / m : 1.0f;
    ex[i] = cx + dx * f;
    ey[i] = cy + dy * f;
  }
  tri(ex[0], ey[0], ex[1], ey[1], ex[2], ey[2], borda);
  tri(x0, y0, x1, y1, x2, y2, cor);
}

void retR(float x, float y, float w, float h, float r, uint8_t cor) {
  int16_t W = ri(w), H = ri(h), R = ri(r);
  if (W < 1 || H < 1) return;
  int16_t m = (W < H ? W : H) / 2;
  if (R > m) R = m;
  tela->fillRoundRect(ri(x), ri(y), W, H, R, cor);
}

void retRBorda(float x, float y, float w, float h, float r, uint8_t cor, uint8_t borda, float esp) {
  retR(x - esp, y - esp, w + 2 * esp, h + 2 * esp, r + esp, borda);
  retR(x, y, w, h, r, cor);
}

void estrela(float x, float y, int16_t s, uint8_t cor) {
  int16_t X = ri(x), Y = ri(y);
  tela->drawFastHLine(X - s, Y, 2 * s + 1, cor);
  tela->drawFastVLine(X, Y - s, 2 * s + 1, cor);
  tela->fillRect(X - 1, Y - 1, 3, 3, cor);
}

void raios(float x, float y, float r0, float r1, uint8_t cor) {
  linha(x, y - r0, x, y - r1, 2, cor);
  linha(x - r0, y, x - r1, y, 2, cor);
  linha(x + r0, y, x + r1, y, 2, cor);
}

void bateria(float x, float y, int8_t n) {
  int16_t X = ri(x), Y = ri(y);
  tela->fillRoundRect(X - 1, Y - 1, 19, 12, 3, C_NAVY);
  tela->fillRoundRect(X, Y, 17, 10, 2, C_BRANCO);
  tela->fillRect(X + 18, Y + 3, 2, 4, C_NAVY);
  for (int8_t i = 0; i < 3; i++) tela->fillRect(X + 2 + i * 5, Y + 2, 4, 6, i < n ? C_AMBAR : C_BAT_VAZIA);
}

void textoCentro(const char* txt, int16_t cx, int16_t y, uint8_t tam, uint8_t cor) {
  int16_t w = (int16_t)strlen(txt) * 6 * tam - tam;
  tela->setTextSize(tam);
  tela->setTextColor(cor);
  tela->setCursor(cx - w / 2, y);
  tela->print(txt);
}

void pilula(const char* txt, int16_t cx, int16_t y, uint8_t tam, uint8_t fundo, uint8_t cor) {
  int16_t w = (int16_t)strlen(txt) * 6 * tam + 18;
  int16_t h = 8 * tam + 10;
  tela->fillRoundRect(cx - w / 2 - 2, y - 2, w + 4, h + 4, h / 2 + 2, C_NAVY);
  tela->fillRoundRect(cx - w / 2, y, w, h, h / 2, fundo);
  textoCentro(txt, cx, y + 5, tam, cor);
}

// ================================== OLHOS =============================================
void olhos(float cx, float cy, uint8_t tipo, float k, uint8_t cor, uint8_t estilo, float olhar) {
  uint8_t esp = (k >= 0.9f) ? 2 : 1;
  for (int s = -1; s <= 1; s += 2) {
    float x = cx + (5.0f * s + olhar) * k, y = cy;
    switch (tipo) {
      case OLHO_NORMAL:
        if (estilo == EST_BLOCO) {
          int16_t w = ri(5.2f * k), h = ri(2.2f * k);
          tela->fillRect(ri(x - 2.6f * k), ri(y - 1.1f * k), w < 1 ? 1 : w, h < 1 ? 1 : h, cor);
        } else {
          int16_t r = ri(2.8f * k);
          tela->fillCircle(ri(x), ri(y), r < 1 ? 1 : r, cor);
          if (estilo == EST_BIP) tela->fillRect(ri(x), ri(y) - 2, 2, 2, C_BRANCO);
        }
        break;
      case OLHO_PISCA:
        linha(x - 2.5f * k, y, x + 2.5f * k, y, esp, cor);
        break;
      case OLHO_FOCO:
        elipse(x, y, 3.0f * k, (1.2f * k < 0.6f) ? 0.6f : 1.2f * k, cor);
        break;
      case OLHO_ESFORCO: {
        float d = (s < 0) ? 1.0f : -1.0f;
        linha(x - 2 * d * k, y - 2.5f * k, x + 2 * d * k, y, esp, cor);
        linha(x + 2 * d * k, y, x - 2 * d * k, y + 2.5f * k, esp, cor);
        break;
      }
      case OLHO_FELIZ: {
        int16_t r = ri(2.6f * k);
        if (r < 1) r = 1;
        tela->drawCircleHelper(ri(x), ri(y + 1.2f * k), r, 0x3, cor);
        if (esp > 1 && r > 1) tela->drawCircleHelper(ri(x), ri(y + 1.2f * k), r - 1, 0x3, cor);
        break;
      }
      case OLHO_SURPRESO: {
        int16_t r = ri(3.2f * k);
        if (r < 1) r = 1;
        tela->drawCircle(ri(x), ri(y), r, cor);
        if (esp > 1 && r > 1) tela->drawCircle(ri(x), ri(y), r - 1, cor);
        break;
      }
      case OLHO_TONTO: {
        int16_t r = ri(3.0f * k), r2 = ri(1.3f * k);
        if (r < 1) r = 1;
        if (r2 < 1) r2 = 1;
        tela->drawCircleHelper(ri(x), ri(y), r, 0x7, cor);
        tela->drawCircleHelper(ri(x), ri(y), r2, 0x9, cor);
        break;
      }
    }
  }
}

// ================================== EFEITOS ===========================================
void efeitos(float X, float hw, float topo, float base, const Pose& p, uint32_t agora) {
  if (p.fx & FX_VELOC) {
    for (int i = -1; i <= 1; i++) linha(X + i * 8, base + 5, X + i * 8, base + 13, 2, C_BRANCO);
  }
  if (p.fx & FX_POEIRA) {
    elipse(X - hw - 6, CHAO_Y - 3, 4, 4, C_POEIRA);
    elipse(X + hw + 6, CHAO_Y - 3, 4, 4, C_POEIRA);
    elipse(X - hw - 1, CHAO_Y - 8, 2.5f, 2.5f, C_POEIRA);
  }
  if (p.fx & FX_POEIRA_GRANDE) {
    elipse(X - hw - 7, CHAO_Y - 4, 5.5f, 5.5f, C_POEIRA);
    elipse(X + hw + 7, CHAO_Y - 4, 5.5f, 5.5f, C_POEIRA);
    elipse(X - hw - 15, CHAO_Y - 3, 3.5f, 3.5f, C_POEIRA);
    elipse(X + hw + 15, CHAO_Y - 3, 3.5f, 3.5f, C_POEIRA);
  }
  if (p.fx & FX_PUFF) {
    elipse(X - 20, CHAO_Y - 2, 2.5f, 2.5f, C_POEIRA);
    elipse(X + 20, CHAO_Y - 2, 2.5f, 2.5f, C_POEIRA);
  }
  if (p.fx & FX_BRILHO) {
    int16_t f = (agora / POSE_MS_MAX) % 4;
    estrela(X - hw - 11, topo + 6 - f, 4, C_BRANCO);
    estrela(X + hw + 11, topo - 2 + (f % 3), 3, C_AMARELO);
  }
  if (p.fx & FX_SUOR) {
    float x = X + hw + 4, y = topo + 8;
    tela->fillCircle(ri(x), ri(y), 3, C_AZUL_CLARO);
    tri(x - 2.5f, y - 1, x + 2.5f, y - 1, x, y - 7, C_AZUL_CLARO);
  }
  if (p.fx & FX_ESTRELAS) {
    float t = agora * 0.008f;
    estrela(X + cosf(t) * 16, topo - 7 + sinf(t) * 3, 3, C_AMARELO);
    estrela(X + cosf(t + 3.1416f) * 16, topo - 7 + sinf(t + 3.1416f) * 3, 3, C_AMARELO);
  }
}

// ================================ OS TRES ROBOS =======================================
void desenharFaisca(float X, const Pose& p, uint32_t agora) {
  const float k = ESC;
  float bY  = CHAO_Y - p.dy;
  float L   = 11.0f * p.sy * k;                       // a mola faz o squash and stretch
  float tip = bY - 4 * k - L;
  float bw  = 22.0f * p.sx * k, bh = 20.0f * (0.85f + 0.15f * p.sy) * k;
  float top = tip - bh, hw = bw / 2;

  elipse(X, bY - 2 * k, 5.5f * k, 2.2f * k, C_NAVY);
  float px = X, py = bY - 3 * k;
  for (int j = 1; j <= 5; j++) {
    float nx = X + (j < 5 ? ((j % 2) ? -3.5f : 3.5f) * k : 0.0f);
    float ny = bY - 3 * k - L * j / 5.0f;
    linha(px, py, nx, ny, 2, C_NAVY);
    px = nx; py = ny;
  }
  float hx = p.cima ? hw + 5 * k : hw + 4 * k;
  float hy = p.cima ? top - 6 * k : top + 8 * k;
  linha(X - hw + 3 * k, top + 3 * k, X - hx, hy, 2, C_NAVY);
  linha(X + hw - 3 * k, top + 3 * k, X + hx, hy, 2, C_NAVY);
  elipseBorda(X - hx, hy, 2.3f * k, 2.3f * k, C_AMARELO, C_NAVY, 1);
  elipseBorda(X + hx, hy, 2.3f * k, 2.3f * k, C_AMARELO, C_NAVY, 1);

  triBorda(X - hw, top, X + hw, top, X, tip, p.flash ? C_BRANCO : C_AMARELO, C_NAVY, 1.5f);
  tri(X + 2 * k, top + 3 * k, X - 2.5f * k, top + 8.5f * k, X + 1 * k, top + 8.5f * k, C_LARANJA);
  tri(X - 1 * k, top + 6.5f * k, X + 3 * k, top + 6.5f * k, X - 1.2f * k, top + 13 * k, C_LARANJA);

  float ht = top - 11.5f * k, ta = ht - 5 * k + p.lag;
  linha(X, ht, X, ta + 2, 2, C_NAVY);
  if (p.lamp) raios(X, ta, 5 * k, 8 * k, C_AMARELO);
  elipseBorda(X, ta, 2.8f * k, 2.8f * k, p.lamp ? C_AMARELO : C_CINZA_LAMP, C_NAVY, 1);

  elipseBorda(X, top - 5 * k, 6.5f * k, 6.5f * k, C_CABECA, C_NAVY, 2);
  retR(X - 5 * k, top - 7.5f * k, 10 * k, 5 * k, 3, C_NAVY);
  olhos(X, top - 5 * k, p.olhos, 0.45f * k, C_AMARELO, EST_FAISCA, p.olhar);

  efeitos(X, hw, ta, bY, p, agora);
  if (p.bat >= 0) bateria(X - 9, ta - 6 * k - 12, p.bat);
}

void desenharBloco(float X, const Pose& p, uint32_t agora) {
  const float k = ESC;
  float bY = CHAO_Y - p.dy;
  float bw = 29.0f * p.sx * k, bh = 32.0f * p.sy * k, hw = bw / 2;
  float top = bY - 9 * k - bh;

  retR(X - 13 * k, bY - 5 * k - p.levE, 11 * k, 5 * k, 3, C_NAVY);
  retR(X + 2 * k,  bY - 5 * k - p.levD, 11 * k, 5 * k, 3, C_NAVY);
  tela->fillRect(ri(X - 9 * k), ri(bY - 9 * k - p.levE), ri(3 * k), ri(5 * k), C_NAVY);
  tela->fillRect(ri(X + 6 * k), ri(bY - 9 * k - p.levD), ri(3 * k), ri(5 * k), C_NAVY);

  float ay = p.cima ? top - 6 * k : top + 10 * k;
  retRBorda(X - hw - 4.5f * k, ay, 4.5f * k, 11 * k, 3, C_ROSA, C_NAVY, 1);
  retRBorda(X + hw,            ay, 4.5f * k, 11 * k, 3, C_ROSA, C_NAVY, 1);

  triBorda(X - hw + 1 * k, top + 1 * k, X - hw + 3.5f * k, top - 8 * k, X - hw + 7.5f * k, top + 1 * k, C_ROSA, C_NAVY, 1.5f);
  triBorda(X + hw - 7.5f * k, top + 1 * k, X + hw - 3.5f * k, top - 8 * k, X + hw - 1 * k, top + 1 * k, C_ROSA, C_NAVY, 1.5f);

  float ta = top - 7 * k + p.lag;
  linha(X, top, X, ta + 2, 2, C_NAVY);
  if (p.lamp) raios(X, ta, 5 * k, 8 * k, C_ROSA);
  elipseBorda(X, ta, 2.6f * k, 2.6f * k, p.lamp ? C_ROSA : C_CINZA_LAMP, C_NAVY, 1);

  retRBorda(X - hw, top, bw, bh, 4, p.flash ? C_BRANCO : C_ROSA, C_NAVY, 2);
  float sh = 12.0f * p.sy * k;
  retR(X - hw + 4 * k, top + 4 * k, bw - 8 * k, sh, 3, C_NAVY);
  retRBorda(X - 6 * k, top + bh * 0.62f, 12 * k, bh * 0.22f, 2, C_ROSA_CLARO, C_NAVY, 1);
  olhos(X + 1 * k, top + 4 * k + sh / 2, p.olhos, 0.8f * k, C_ROSA_CLARO, EST_BLOCO, p.olhar);

  efeitos(X, hw + 4, ta, bY, p, agora);
  if (p.bat >= 0) bateria(X - 9, ta - 6 * k - 12, p.bat);
}

void desenharBip(float X, const Pose& p, uint32_t agora) {
  const float R = 19.0f;
  float bw = R * p.sx, bh = R * p.sy;
  float cy = CHAO_Y - 7 - bh - p.dy;
  bool  noAr = p.dy > 0.5f;
  float fy = noAr ? cy + bh + 6 : CHAO_Y - 3;

  linha(X - 5, cy + bh - 2, X - 6, fy - p.levE, 3, C_NAVY);
  linha(X + 5, cy + bh - 2, X + 8, fy - p.levD, 3, C_NAVY);
  elipse(X - 7, fy - p.levE, 6.5f, 3.2f, C_NAVY);
  elipse(X + 9, fy - p.levD, 6.5f, 3.2f, C_NAVY);

  float ay = p.cima ? cy - bh * 0.45f : cy + 3;
  elipseBorda(X - bw - 1, ay, 3.2f, 5.5f, C_AZUL, C_NAVY, 2);
  elipseBorda(X + bw + 1, ay, 3.2f, 5.5f, C_AZUL, C_NAVY, 2);

  float top = cy - bh, tip = top - 11 + p.lag;
  linha(X, top, X, tip + 3, 2, C_NAVY);
  if (p.lamp) raios(X, tip, 6, 10, C_AZUL);
  elipseBorda(X, tip, 3.8f, 3.8f, p.lamp ? C_AZUL : C_CINZA_LAMP, C_NAVY, 2);

  elipseBorda(X, cy, bw, bh, p.flash ? C_BRANCO : C_AZUL, C_NAVY, 2);
  float r = (p.giro != 0.0f) ? 7.0f : 3.6f, a = -0.59f + p.giro;
  float vx = X + cosf(a) * r, vy = cy + sinf(a) * r;
  elipse(vx, vy, bw * 0.68f, bh * 0.5f, C_NAVY);
  olhos(vx + 1, vy, p.olhos, 1.0f, C_AZUL_CLARO, EST_BIP, p.olhar);

  efeitos(X, bw, tip, cy + bh + 6, p, agora);
  if (p.bat >= 0) bateria(X - 9, top - 32, p.bat);
  if (p.interrog) {
    int16_t bx = ri(X + 14), by = ri(top - 28);
    tela->fillRoundRect(bx - 1, by - 1, 18, 19, 5, C_NAVY);
    tela->fillRoundRect(bx, by, 16, 17, 4, C_BRANCO);
    tela->setTextSize(2);
    tela->setTextColor(C_NAVY);
    tela->setCursor(bx + 3, by + 2);
    tela->print('?');
  }
}

void desenharRobo(uint8_t id, const Pose& p, uint32_t agora) {
  if (id == R_FAISCA)     desenharFaisca(X_FAISCA, p, agora);
  else if (id == R_BLOCO) desenharBloco(X_BLOCO, p, agora);
  else                    desenharBip(X_BIP, p, agora);
}

// ================================ POSES ===============================================
Pose poseBase() {
  Pose p;
  p.sx = 1; p.sy = 1; p.dy = 0; p.lag = 0; p.giro = 0; p.olhar = 0;
  p.olhos = OLHO_NORMAL; p.lamp = false; p.cima = false; p.flash = false;
  p.interrog = false; p.atravessa = false; p.levE = 0; p.levD = 0; p.fx = 0; p.bat = -1; p.anel = 0;
  return p;
}

float frac(float v) { return v - floorf(v); }

void poseAndar(uint8_t id, float rolagem, uint32_t tq, Pose& p) {
  if (id == R_BIP) {                         // passinho: 2 poses por batida, contato na batida
    float f = frac(rolagem * 2.0f);
    bool  pe = ((int32_t)floorf(rolagem * 2.0f)) & 1;
    if (f < 0.45f) { p.sx = 1.06f; p.sy = 0.94f; }
    else { p.sx = 0.96f; p.sy = 1.04f; p.dy = 2; if (pe) p.levD = 4; else p.levE = 4; }
  } else if (id == R_FAISCA) {               // quica na mola uma vez por batida
    float f = frac(rolagem);
    if (f < 0.2f)       { p.sx = 1.12f; p.sy = 0.70f; }
    else if (f < 0.9f)  { float s = sinf(3.1416f * (f - 0.2f) / 0.7f);
                          p.sx = 0.94f; p.sy = 1.2f; p.dy = 9.0f * s; p.lag = (f < 0.55f) ? 2.0f : -2.0f; }
    else                { p.sx = 1.05f; p.sy = 0.85f; }
  } else {                                   // pisa firme, com poeirinha
    float f = frac(rolagem * 2.0f);
    bool  pe = ((int32_t)floorf(rolagem * 2.0f)) & 1;
    if (f < 0.12f)      { p.sx = 1.14f; p.sy = 0.86f; p.fx |= FX_PUFF; }
    else if (f < 0.45f) { p.sx = 1.06f; p.sy = 0.94f; }
    else { p.sx = 0.98f; p.sy = 1.02f; p.dy = 1; if (pe) p.levD = 4; else p.levE = 4; }
  }
  if (((tq / 100) + id * 13) % 30 == 0) p.olhos = OLHO_PISCA;   // piscada ocasional
}

void poseAntecipa(uint8_t id, Pose& p) {
  p.sx = PERS[id].prepX; p.sy = PERS[id].prepY;
  p.olhos = OLHO_FOCO; p.lamp = true;
}

// n = 0..1 do salto; durMs = duracao total do salto
void poseSalto(uint8_t id, float n, float durMs, Pose& p) {
  const Perso& q = PERS[id];
  n = limitar(n, 0.0f, 1.0f);
  p.dy = 4.0f * n * (1.0f - n) * q.altura;
  float n0 = limitar(n - (float)poseMs / (durMs > 1 ? durMs : 1), 0.0f, 1.0f);
  p.lag = limitar((p.dy - 4.0f * n0 * (1.0f - n0) * q.altura) * 0.5f, -5.0f, 5.0f);
  p.lamp = n < 0.5f;
  p.atravessa = true;
  if (n < 0.08f) {                           // quadro de impacto
    p.flash = true; p.sx = q.estX; p.sy = q.estY; p.olhos = OLHO_ESFORCO; p.fx |= FX_VELOC;
  } else if (n < 0.5f) {                     // subida
    float t = (n - 0.08f) / 0.42f;
    p.sx = q.estX + (1.0f - q.estX) * t;
    p.sy = q.estY + (1.0f - q.estY) * t;
    p.olhos = (n < 0.35f) ? OLHO_ESFORCO : OLHO_FELIZ;
    if (n < 0.22f) p.fx |= FX_VELOC;
  } else {                                   // descida
    float t = (n - 0.5f) / 0.5f;
    p.sx = 1.0f + (q.estX - 1.0f) * 0.6f * t;
    p.sy = 1.0f + (q.estY - 1.0f) * 0.6f * t;
    p.olhos = OLHO_FELIZ;
  }
  if (id != R_BLOCO && n > 0.3f && n < 0.7f) p.cima = true;
  if (n > 0.4f && n < 0.75f) p.anel = (n - 0.4f) / 0.35f;
}

void posePouso(uint8_t id, float t, Pose& p) {
  p.olhos = OLHO_FELIZ;
  if (t < LAND_MS * 0.5f) {
    p.sx = PERS[id].pouX; p.sy = PERS[id].pouY;
    p.fx |= (id == R_BLOCO) ? FX_POEIRA_GRANDE : FX_POEIRA;
  } else if (t < LAND_MS * 0.8f) {
    p.sx = 0.92f; p.sy = 1.1f; p.dy = 1;
  }
}

void poseComemora(uint8_t id, float t, bool extra, Pose& p) {
  p.olhos = OLHO_FELIZ;
  p.cima = true;
  p.fx |= FX_BRILHO;
  int8_t b = 1 + (int8_t)(t / (CELEB_MS / 4.0f));
  p.bat = b > 3 ? 3 : b;
  int32_t passo = (int32_t)(t / POSE_MS_MAX / 2);
  if (id == R_FAISCA)   { if (passo & 1) { p.sy = 1.25f; p.dy = 4; } else p.sy = 0.85f; }
  else if (id == R_BIP) { if (passo & 1) p.dy = 2; }
  if (extra) p.fx |= FX_ESTRELAS;
}

// Robo que sempre acerta (Faisca, Bloco, e o Bip na demonstracao).
// rel = "beats" de animacao (D = meio compasso) desde o inicio da antecipacao (negativo = andando).
void poseNPC(uint8_t id, float rel, uint32_t D, float rolagem, uint32_t tq, Pose& p) {
  if (rel < 0.0f) { poseAndar(id, rolagem, tq, p); return; }
  if (rel < 0.5f) { poseAntecipa(id, p); return; }
  if (rel < 1.0f) { poseSalto(id, (rel - 0.5f) / 0.5f, D * 0.5f, p); return; }
  float depois = (rel - 1.0f) * D;
  if (depois < LAND_MS)                 posePouso(id, depois, p);
  else if (depois < LAND_MS + CELEB_MS) poseComemora(id, depois - LAND_MS, false, p);
  else                                  poseAndar(id, rolagem, tq, p);
}

void poseBip(const Estado& s, uint32_t tq, float rolagem, Pose& p) {
  float   k  = limitar(4.0f * s.passoMs / 1000.0f, 0.6f, 1.2f);
  int32_t t  = (int32_t)(tq - s.bipT0);
  if (t < 0) t = 0;
  bool vezAberta = (s.turnoCiclo >= 0) && (s.bipTurno != s.turnoCiclo);   // Bip ja avisou

  if (vezAberta && !(s.bipEvento == EV_CEDO && t < 360 * k)) {
    poseAntecipa(R_BIP, p);                  // agachado, esperando a contracao
    return;
  }

  switch (s.bipEvento) {
    case EV_ACERTO: {
      int32_t dur = (int32_t)(s.bipTFim - s.bipT0);
      if (t < dur) {
        poseSalto(R_BIP, (float)t / (float)dur, (float)dur, p);
        return;
      }
      float depois = (float)(t - dur);
      if (depois < LAND_MS)                 { posePouso(R_BIP, depois, p); return; }
      if (depois < LAND_MS + CELEB_MS)      { poseComemora(R_BIP, depois - LAND_MS, s.bipPerfeito, p); return; }
      break;
    }
    case EV_SEM: {                           // surpresa, "?" e bateria vazia piscando
      if (t < 250 * k) { p.sx = 1.05f; p.sy = 0.95f; p.olhos = OLHO_SURPRESO; p.lamp = ((t / 80) % 3) == 1; return; }
      if (t < 900 * k) { p.olhos = OLHO_NORMAL; p.olhar = -2; p.interrog = true; return; }
      if (t < 1300 * k) { p.olhar = -2; p.bat = ((t / 130) % 2) ? 0 : -1; return; }
      break;
    }
    case EV_CEDO: {                          // pulinho fraco, olhando o portal que ainda vem
      float hop = 360 * k;
      if (t < hop) {
        float n = t / hop;
        p.dy = 4.0f * n * (1.0f - n) * 14.0f;
        p.sx = (n < 0.3f) ? 0.9f : 1.0f; p.sy = (n < 0.3f) ? 1.1f : 1.0f;
        p.olhos = (n < 0.3f) ? OLHO_ESFORCO : OLHO_SURPRESO;
        if (n >= 0.3f) { p.olhar = 2; p.fx |= FX_SUOR; }
        return;
      }
      if (t < hop + 100)  { p.sx = 1.2f; p.sy = 0.8f; p.olhos = OLHO_SURPRESO; p.olhar = 2; p.fx |= FX_SUOR | FX_POEIRA; return; }
      if (t < 900 * k)    { p.olhos = OLHO_SURPRESO; p.olhar = 2; p.fx |= FX_SUOR; return; }
      if (t < 1300 * k)   { p.olhos = OLHO_SURPRESO; p.fx |= FX_SUOR; p.bat = ((t / 130) % 2) ? 0 : -1; return; }
      break;
    }
    case EV_TARDE: {                         // salta no rastro do portal, rodopia e fica tonto
      float hop = 380 * k;
      if (t < hop) {
        float n = t / hop;
        p.dy = 4.0f * n * (1.0f - n) * 16.0f;
        p.giro = n * 6.2832f;
        p.olhos = (n < 0.15f) ? OLHO_ESFORCO : OLHO_TONTO;
        return;
      }
      if (t < hop + 120) { p.sx = 1.25f; p.sy = 0.75f; p.olhos = OLHO_TONTO; p.fx |= FX_POEIRA; return; }
      if (t < 1300 * k)  { p.olhos = OLHO_TONTO; p.fx |= FX_ESTRELAS; if (t > 900 * k) p.bat = ((t / 130) % 2) ? 0 : -1; return; }
      break;
    }
    default: break;
  }
  poseAndar(R_BIP, rolagem, tq, p);
}

// ================================ CENARIO =============================================
void prepararTabelas() {
  for (int x = 0; x < PERIODO; x++) {
    float a = 6.2832f * x / PERIODO;
    float h = 48.0f + 20.0f * sinf(a) + 12.0f * sinf(2.0f * a + 1.3f);
    morroLonge[x] = (uint8_t)limitar(h, 10.0f, 90.0f);
  }
}

void desenharCenario(uint8_t bioma, float rolagem) {
  // ceu
  tela->fillRect(0, 0, LARG, CHAO_Y, C_CEU);
  estrela(40, 52, 3, C_BRANCO);
  estrela(282, 58, 2, C_BRANCO);
  estrela(126, 96, 2, C_BRANCO);
  tela->drawPixel(150, 50, C_BRANCO);  tela->drawPixel(20, 92, C_BRANCO);
  tela->drawPixel(300, 98, C_BRANCO);  tela->drawPixel(236, 88, C_BRANCO);

  // planeta com anel e nave-mae (fixos: custo zero de animacao)
  tela->fillCircle(200, 62, 13, C_PLANETA);
  elipseTraco(200, 62, 22, 4, C_ANEL_PLANETA);
  elipse(58, 64, 9, 6, C_LONGE);
  elipse(58, 68, 18, 4.5f, C_PERTO);
  tela->drawPixel(46, 68, C_AMARELO); tela->drawPixel(58, 69, C_AMARELO); tela->drawPixel(70, 68, C_AMARELO);

  float v = rolagem * PASSO;                   // pixels percorridos pelo chao

  // morros distantes (rolam devagar)
  int16_t off = (int16_t)fmodf(v * 0.15f, (float)PERIODO);
  for (int16_t x = 0; x < LARG; x++) {
    uint8_t h = morroLonge[(x + off) % PERIODO];
    tela->drawFastVLine(x, CHAO_Y - h, h, C_LONGE);
  }

  // picos mais proximos (rolam um pouco mais rapido)
  const int16_t PICOS[5][3] = { {18, 13, 44}, {34, 8, 26}, {96, 10, 34}, {110, 15, 58}, {142, 8, 24} };
  off = (int16_t)fmodf(v * 0.35f, (float)PERIODO);
  for (int16_t b = -PERIODO; b < LARG + PERIODO; b += PERIODO) {
    for (int i = 0; i < 5; i++) {
      float x = b + PICOS[i][0] - off;
      if (x < -20 || x > LARG + 20) continue;
      tri(x - PICOS[i][1], CHAO_Y, x, CHAO_Y - PICOS[i][2], x + PICOS[i][1], CHAO_Y, C_PERTO);
    }
  }

  // pedrinhas flutuando (baixa gravidade)
  off = (int16_t)fmodf(v * 0.6f, (float)PERIODO);
  for (int16_t b = -PERIODO; b < LARG + PERIODO; b += PERIODO) {
    float x1 = b + 40 - off, x2 = b + 118 - off;
    if (x1 > -15 && x1 < LARG + 15) { elipse(x1, 120, 9, 5, C_CHAO_BORDA); elipse(x1, 123, 7, 2, C_POEIRA); }
    if (x2 > -15 && x2 < LARG + 15) { elipse(x2, 108, 6, 4, C_CHAO_BORDA); elipse(x2, 110, 4, 1.5f, C_POEIRA); }
  }

  // chao (rola na mesma velocidade do portal)
  tela->fillRect(0, CHAO_Y, LARG, ALT - CHAO_Y, C_CHAO);
  tela->fillRect(0, CHAO_Y, LARG, 4, C_CHAO_BORDA);
  off = (int16_t)fmodf(v, (float)PERIODO);
  for (int16_t b = -PERIODO; b < LARG + PERIODO; b += PERIODO) {
    float x = b - off;
    if (x + 160 < -30 || x > LARG + 30) continue;
    elipse(x + 60, CHAO_Y + 18, 22, 6, C_CHAO_BORDA);
    elipse(x + 60, CHAO_Y + 17, 18, 3.5f, C_CHAO_SOMBRA);
    tela->fillCircle(ri(x + 20), CHAO_Y + 27, 2, C_CHAO_SOMBRA);
    tela->fillCircle(ri(x + 112), CHAO_Y + 10, 2, C_CHAO_SOMBRA);

    float a = x + 130;                         // acento do bioma
    if (bioma == 0 || bioma == 3) {            // cristais
      tri(a - 6, CHAO_Y + 1, a, CHAO_Y - 15, a + 6, CHAO_Y + 1, C_ACENTO);
      tri(a + 3, CHAO_Y + 1, a + 8, CHAO_Y - 9, a + 13, CHAO_Y + 1, C_ACENTO);
    } else if (bioma == 1) {                   // cogumelos
      tela->fillRect(ri(a - 2), CHAO_Y - 11, 4, 11, C_POEIRA);
      elipse(a, CHAO_Y - 12, 9, 5, C_ACENTO);
      tela->fillRect(ri(a + 11), CHAO_Y - 6, 3, 6, C_POEIRA);
      elipse(a + 12, CHAO_Y - 7, 6, 3.5f, C_ACENTO);
    } else {                                   // pedras
      elipse(a, CHAO_Y - 4, 10, 6, C_ACENTO);
      elipse(a + 13, CHAO_Y - 2, 6, 4, C_ACENTO);
    }
  }
}

// Portal de energia. xmin/xmax recortam o desenho (usado para "atravessar").
void desenharPortal(float px, bool apagado, float angulo, int16_t xmin, int16_t xmax, bool comEmissor) {
  const uint8_t* cores = apagado ? CORES_PORTAL_APAG : CORES_PORTAL;
  for (int i = 0; i < 6; i++) elipseClip(px, PORTAL_Y, PORTAL_R[i][0], PORTAL_R[i][1], cores[i], xmin, xmax);
  for (int a = 0; a < 2; a++) {
    for (int j = 1; j <= 12; j++) {
      float t = j / 12.0f, th = angulo + a * 3.1416f + t * 4.6f;
      float x = px + cosf(th) * t * 26.0f, y = PORTAL_Y + sinf(th) * t * 45.0f;
      if (x < xmin || x > xmax) continue;
      tela->fillCircle(ri(x), ri(y), (int16_t)(1.0f + t * 1.8f), C_BRANCO);
    }
  }
  if (comEmissor) {
    retRBorda(px - 17, CHAO_Y - 10, 34, 10, 5, C_CABECA, C_NAVY, 1);
    for (int i = -1; i <= 1; i++) tela->fillCircle(ri(px + i * 8), CHAO_Y - 5, 1, apagado ? C_CINZA_LAMP : C_AMBAR);
  }
}

// =============================== PLACAR (TOPO) ========================================
void desenharPlacar(const Estado& s, uint8_t vez) {
  char buf[24];
  // energia
  tela->fillRoundRect(4, 4, 92, 32, 16, C_NAVY);
  tri(22, 9, 13, 23, 20, 23, C_AMBAR);
  tri(19, 18, 27, 18, 16, 32, C_AMBAR);
  snprintf(buf, sizeof(buf), "%u", s.energia);
  tela->setTextSize(2);
  tela->setTextColor(C_BRANCO);
  tela->setCursor(34, 13);
  tela->print(buf);

  // centro: nivel/bioma/combo ou titulo
  tela->fillRoundRect(98, 4, 126, 32, 16, C_NAVY);
  if (s.ativo) {
    if (s.portaisMeta > 0) snprintf(buf, sizeof(buf), "NIVEL %u  %u/%u", s.nivel + 1, s.portaisFeitos, s.portaisMeta);
    else                   snprintf(buf, sizeof(buf), "NIVEL %u", s.nivel + 1);
    textoCentro(buf, 161, 10, 1, C_BRANCO);
    if (s.combo >= 2) { snprintf(buf, sizeof(buf), "COMBO x%u", s.combo); textoCentro(buf, 161, 22, 1, C_AMARELO); }
    else              textoCentro(NOMES_BIOMA[s.nivel], 161, 22, 1, C_AMARELO_CLARO);
  } else {
    textoCentro(TITULO_JOGO, 161, 10, 1, C_BRANCO);
    snprintf(buf, sizeof(buf), "RECORDE x%u", s.recorde);
    textoCentro(buf, 161, 22, 1, C_AMARELO);
  }

  // lampadas na mesma ordem da fila: Bip, Bloco, Faisca (espelham os LEDs)
  tela->fillRoundRect(226, 4, 90, 32, 16, C_NAVY);
  const uint8_t ordem[3]  = { R_BIP, R_BLOCO, R_FAISCA };
  const uint8_t acesa[3]  = { C_AZUL, C_ROSA, C_AMARELO };
  const uint8_t apagada[3] = { C_AZUL_APAG, C_ROSA_APAG, C_AMARELO_APAG };
  for (int i = 0; i < 3; i++) {
    int16_t cx = 248 + i * 23;
    if (s.ativo && vez == ordem[i]) { tela->fillCircle(cx, 20, 9, C_BRANCO); tela->fillCircle(cx, 20, 7, acesa[i]); }
    else                              tela->fillCircle(cx, 20, 6, apagada[i]);
  }
}

// Posicao do portal do ciclo k no instante t. Ele chega a cada robo no meio do salto
// (1 colcheia depois do impulso) e anda mais rapido ou mais devagar conforme o ritmo da fase.
float xPortal(const Relogio& r, int32_t k, uint32_t t) {
  float off = r.passo;
  float a = (float)(int32_t)(instanteSlot(r, k, 0) - t) + off;   // tempo ate chegar na Faisca
  float b = (float)(int32_t)(instanteSlot(r, k, 1) - t) + off;   // ... no Bloco
  float c = (float)(int32_t)(instanteSlot(r, k, 3) - t) + off;   // ... no Bip (pulo)
  float v1 = PASSO / (b - a);
  float v2 = PASSO / (c - b);
  if (a >= 0.0f) return X_FAISCA + a * v1;
  if (b >= 0.0f) return X_BLOCO + b * v1;
  if (c >= 0.0f) return X_BIP + c * v2;
  return X_BIP + c * v2;
}

// rel do poseNPC para o robo que salta no slot dado: 0..0.5 antecipa, 0.5..1 salta, depois pousa.
float relNPC(const Relogio& r, int32_t ciclo, uint8_t slot, uint32_t tq, float D, bool ativo) {
  for (int32_t k = ciclo + 1; k >= ciclo - 1; k--) {
    if (ativo && k < 0) continue;
    float inicio = (float)(int32_t)(tq - instanteSlot(r, k, slot)) + D * 0.5f;
    if (inicio >= 0.0f) return inicio / D;
  }
  return -1.0f;
}

const char* motivoCurto(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_BROWNOUT: return "QUEDA DE TENSAO";
    case ESP_RST_PANIC:    return "ERRO (PANIC)";
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT:      return "ERRO (WATCHDOG)";
    default:               return "REINICIOS";
  }
}

uint8_t corTextoParado = C_NAVY;   // cor das linhas de texto da tela inicial
int16_t xTextoParado = 104;        // coluna das linhas (104 = a direita do "VOCE"; 73 = centralizado no visor)

// Tela inicial / fim de sessao: o que o paciente deve fazer + ultima sessao + endereco do painel.
void desenharMensagensParado(const Estado& s, uint32_t agora) {
  char buf[40];
  bool salvando   = salvarPendente;
  bool bloqueado  = (int32_t)(agora - bloqueioInicioAte) < 0;
#if ENTRADA_EMG
  bool calibrando = !emgCalibrado;
#else
  bool calibrando = false;
#endif

  if (calibrando)      pilula("RELAXE O MUSCULO", LARG / 2, 50, 2, C_BRANCO, C_NAVY);
  else if (salvando)   pilula("SALVANDO...", LARG / 2, 50, 2, C_BRANCO, C_NAVY);
  else if (bloqueado)  pilula("FIM DA SESSAO", LARG / 2, 50, 2, C_AMARELO, C_NAVY);
  else if ((agora / 500) % 2 == 0)
    pilula(ENTRADA_EMG ? "CONTRAIA P/ INICIAR" : "APERTE START", LARG / 2, 50, 2, C_AZUL, C_BRANCO);

  // tres linhas no chao, a direita do "VOCE"
  const int16_t X0 = xTextoParado;
  tela->setTextSize(1);
  tela->setTextColor(corTextoParado);
  if (s.temUltima) {
    snprintf(buf, sizeof(buf), "ULTIMA: %u ACERTOS  %u ERROS", s.ultAcertos, s.ultErros);
    tela->setCursor(X0, CHAO_Y + 6);  tela->print(buf);
    snprintf(buf, sizeof(buf), ultimaSalva ? "ENERGIA %u - SALVA NO PAINEL" : "ENERGIA %u", s.ultEnergia);
    tela->setCursor(X0, CHAO_Y + 16); tela->print(buf);
  } else {
    tela->setCursor(X0, CHAO_Y + 6);  tela->print("NIVEL: TROCA A FASE");
#if ENTRADA_EMG
    tela->setCursor(X0, CHAO_Y + 16); tela->print("SEGURE NIVEL: RECALIBRAR");
#endif
  }

  uint32_t ip = ipAtual;
  if (modoSemRede) {
    if (ATIVAR_WIFI) snprintf(buf, sizeof(buf), "WIFI DESLIGADO: %s", motivoCurto(motivoReset));
    else             snprintf(buf, sizeof(buf), "WIFI DESLIGADO (ATIVAR_WIFI 0)");
  } else if (ip == 0) {
    snprintf(buf, sizeof(buf), "PAINEL: CONECTANDO AO WIFI...");
  } else if ((agora / 4000) % 2 == 0) {
    snprintf(buf, sizeof(buf), "PAINEL: %u.%u.%u.%u", (unsigned)(ip & 0xFF), (unsigned)((ip >> 8) & 0xFF),
             (unsigned)((ip >> 16) & 0xFF), (unsigned)(ip >> 24));
  } else {
    snprintf(buf, sizeof(buf), "PAINEL: %s.LOCAL", "FISIORITMO");
  }
  tela->setCursor(X0, CHAO_Y + 26);
  tela->print(buf);
}

// ============================ TREINO SUPERVISIONADO ===================================
// O painel (navegador, com a camera) envia POST /api/postura com "incorreta" enquanto a postura
// estiver errada. Cada envio renova posturaAte; sem novos envios o aviso some sozinho.
volatile uint32_t posturaAte = 0;      // millis ate quando o aviso fica na tela (0 = sem aviso)

void desenharAvisoPostura(uint32_t agora) {
  if ((int32_t)(agora - posturaAte) >= 0) return;
  // pilula na faixa de baixo da tela (abaixo dos robos e do placar), em laranja com letras escuras
  pilula("CORRIJA A POSTURA", LARG / 2, ALT - 30, 2, C_LARANJA, C_NAVY);
}

// Fora do jogo (ligando, conectando, calibrando, "contraia p/ iniciar" e fim de sessao) a tela inteira
// vira o visor do Bloco: fundo azul-escuro com os olhos "^^". A case ja e rosa, entao o display mostra
// so o visor e as mensagens da tela inicial. O cenario do jogo aparece quando a sessao comeca.
bool telaRosto = false;            // true enquanto o visor do Bloco esta na tela

void desenharRostoBloco(uint32_t agora) {
  tela->fillScreen(C_NAVY);
  float pulo = ((agora / 600) % 2) ? 3.0f : 0.0f;              // olhos sobem e descem devagar
  float cy = ALT / 2 + 22 - pulo;
  for (int i = -1; i <= 1; i += 2) {
    float cx = LARG / 2 + i * 62;
    linha(cx - 30, cy, cx, cy - 32, 9, C_ROSA_CLARO);           // "^"
    linha(cx, cy - 32, cx + 30, cy, 9, C_ROSA_CLARO);
  }
}

void renderizar(const Estado& s, uint32_t agora) {
  telaRosto = !s.ativo;                         // fora do jogo: visor do Bloco com os olhos "^^"
  if (telaRosto) {
    desenharRostoBloco(agora);
    corTextoParado = C_ROSA_CLARO;              // texto claro sobre o visor escuro
    xTextoParado = 73;                          // linhas centralizadas (nao ha robo "VOCE" nesta tela)
    desenharMensagensParado(s, agora);
    corTextoParado = C_NAVY;
    xTextoParado = 104;
    return;
  }
  Relogio r = s.ativo ? relogioDoJogo(s) : relogioDemo(s.nivel);
  float D = 4.0f * r.passo;                      // "beat" de animacao = meio compasso
  poseMs = POSE_MS_MAX;
  if ((uint32_t)(D / 8.0f) < poseMs) poseMs = (uint32_t)(D / 8.0f);
  uint32_t tq = agora - (agora % poseMs);        // tempo "em dois" para as poses

  float   tempo    = 2.0f * r.passo;             // 1 tempo (seminima)
  float   rolagem  = (float)agora / tempo;       // cenario: suave
  float   rolagemQ = (float)tq / tempo;          // poses: "em dois" (passos no tempo da musica)
  int32_t ciclo    = cicloEm(r, agora);
  uint8_t vez      = s.ativo ? s.vez : slotAtual(r, agora);

  desenharCenario(s.nivel, rolagem * 0.75f);     // o chao anda 3 robos por ciclo de 4 tempos

  // ---- portais: um por ciclo ----
  float angulo = (float)tq * 0.006f;
  float px[3];
  bool  apag[3];
  for (int j = 0; j < 3; j++) {
    int32_t k = ciclo + j - 1;
    px[j]   = xPortal(r, k, agora);
    apag[j] = s.ativo && k == s.cicloApagado;
    if (s.ativo && k < 0) { px[j] = -1000.0f; apag[j] = true; continue; }
    if (px[j] > -40 && px[j] < LARG + 40) desenharPortal(px[j], apag[j], apag[j] ? 0.0f : angulo, -32000, 32000, true);
  }

  // ---- poses ----
  Pose p[3];
  for (uint8_t i = 0; i < 3; i++) {
    p[i] = poseBase();
    if (s.ativo && i == R_BIP) {
      poseBip(s, tq, rolagemQ, p[i]);
    } else {
      uint8_t slot = (i == R_BIP) ? 3 : i;       // na demonstracao o Bip salta no tempo do pulo
      poseNPC(i, relNPC(r, ciclo, slot, tq, D, s.ativo), (uint32_t)D, rolagemQ, tq, p[i]);
    }
  }

  // ---- marcador do jogador ----
  tri(X_BIP - 4, CHAO_Y + 10, X_BIP + 4, CHAO_Y + 10, X_BIP, CHAO_Y + 5, C_AZUL);
  textoCentro("VOCE", X_BIP, CHAO_Y + 13, 1, C_NAVY);

  // ---- robos e efeito de atravessar o portal ----
  const float XR[3] = { X_FAISCA, X_BLOCO, X_BIP };
  for (uint8_t i = 0; i < 3; i++) desenharRobo(i, p[i], agora);
  for (uint8_t i = 0; i < 3; i++) {
    if (!p[i].atravessa) continue;
    for (int j = 0; j < 3; j++) {
      if (apag[j] || fabsf(px[j] - XR[i]) > 62) continue;
      int16_t xa = ri(px[j] - 36), xb = ri(px[j]);
      if (xa < ri(XR[i] - 30)) xa = ri(XR[i] - 30);
      if (xb > xa) desenharPortal(px[j], false, angulo, xa, xb, false);   // metade de tras por cima
      if (p[i].anel > 0.0f) {
        float e = 1.0f + 0.35f * p[i].anel;
        elipseTraco(px[j], PORTAL_Y, 35 * e, 60 * e, C_BRANCO);
      }
    }
  }

  // ---- festa do combo ----
  if (s.ativo && (int32_t)(agora - s.festaAte) < 0) {
    const uint8_t cores[4] = { C_AMARELO, C_ROSA, C_AZUL, C_BRANCO };
    for (int i = 0; i < 10; i++) {
      int16_t x = (int16_t)((i * 37 + (agora / 9)) % LARG);
      int16_t y = 48 + (int16_t)(((agora / 7) + i * 29) % 110);
      estrela(x, y, 3, cores[i % 4]);
    }
  }

  // ---- mensagens ----
  char buf[28];
  if (!s.ativo) {
    desenharMensagensParado(s, agora);
  } else if ((int32_t)(agora - s.feedbackAte) < 0) {
    switch (s.feedbackTipo) {
      case FB_PERFEITO: pilula("PERFEITO!", LARG / 2, 50, 2, C_AMBAR, C_NAVY); break;
      case FB_BOM:      pilula("BOM!", LARG / 2, 50, 2, C_AZUL, C_BRANCO); break;
      case FB_CEDO:     pilula("CEDO!", LARG / 2, 50, 2, C_BRANCO, C_NAVY); break;
      case FB_TARDE:    pilula("TARDE!", LARG / 2, 50, 2, C_BRANCO, C_NAVY); break;
      case FB_SEM:      pilula("OPS!", LARG / 2, 50, 2, C_BRANCO, C_NAVY); break;
      case FB_COMBO:
        snprintf(buf, sizeof(buf), "COMBO x%u!", s.combo);
        pilula(buf, LARG / 2, 50, 2, C_AMARELO, C_NAVY);
        break;
      default: break;
    }
  }

  desenharPlacar(s, vez);
  desenharAvisoPostura(agora);
}

// Converte e envia as linhas y0..y1-1 do framebuffer (8 linhas por vez).
// Envia a janela de enderecos COMPLETA (colunas, linhas e escrita na memoria) sem usar o
// setAddrWindow da biblioteca: a Adafruit_ILI9341 1.6.x guarda a ultima janela e nao reenvia
// as colunas se nao mudaram. Depois de um reset do display (que volta para 240 colunas), a
// biblioteca continuava achando que eram 320 e a imagem ficava "embrulhada" em 3/4 da tela.
void janelaTela(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1) {
  tft.writeCommand(ILI9341_CASET);
  tft.spiWrite(x0 >> 8); tft.spiWrite(x0 & 0xFF); tft.spiWrite(x1 >> 8); tft.spiWrite(x1 & 0xFF);
  tft.writeCommand(ILI9341_PASET);
  tft.spiWrite(y0 >> 8); tft.spiWrite(y0 & 0xFF); tft.spiWrite(y1 >> 8); tft.spiWrite(y1 & 0xFF);
  tft.writeCommand(ILI9341_RAMWR);
}

void enviarLinhas(int16_t y0, int16_t y1) {
  const uint8_t* buf = tela->getBuffer();
#if DISPLAY_GIRO_SOFTWARE
  // Painel em retrato (240 colunas x 320 linhas). Cada linha do jogo (y) vira uma coluna
  // fisica e cada coluna do jogo (x) vira uma linha fisica. As linhas y0..y1-1 do jogo
  // ocupam as colunas fisicas pxA..pxB, em todas as 320 linhas fisicas.
  uint16_t pxA, pxB;
#if DISPLAY_ESPELHAR
  pxA = (uint16_t)y0; pxB = (uint16_t)(y1 - 1);
#else
  pxA = (uint16_t)((ALT - 1) - (y1 - 1)); pxB = (uint16_t)((ALT - 1) - y0);
#endif
  uint16_t n = pxB - pxA + 1;
  uint16_t porLote = (uint16_t)((sizeof(linhasEnvio) / sizeof(linhasEnvio[0])) / n);
  if (porLote == 0) porLote = 1;
  tft.startWrite();
  janelaTela(pxA, 0, pxB, LARG - 1);
  for (uint16_t gx = 0; gx < LARG; gx += porLote) {
    uint16_t m = (LARG - gx < porLote) ? (LARG - gx) : porLote;
    uint32_t k = 0;
    for (uint16_t j = 0; j < m; j++) {
      const uint8_t* col = buf + gx + j;
      for (uint16_t px = pxA; px <= pxB; px++) {
#if DISPLAY_ESPELHAR
        uint16_t gy = px;
#else
        uint16_t gy = (ALT - 1) - px;
#endif
        linhasEnvio[k++] = paleta[col[(int32_t)gy * LARG]];
      }
    }
    tft.writePixels(linhasEnvio, k, true, true);
  }
  tft.endWrite();
#else
  tft.startWrite();
  janelaTela(0, (uint16_t)y0, LARG - 1, (uint16_t)(y1 - 1));
  for (int16_t y = y0; y < y1; y += 8) {
    int16_t n = (y1 - y < 8) ? (y1 - y) : 8;
    const uint8_t* src = buf + (int32_t)y * LARG;
    uint32_t tot = (uint32_t)n * LARG;
    for (uint32_t i = 0; i < tot; i++) linhasEnvio[i] = paleta[src[i]];
    tft.writePixels(linhasEnvio, tot, true, true);   // bytes ja na ordem do display
  }
  tft.endWrite();
#endif
}

// Orientacao paisagem 320x240 com a ordem de cores certa. O setRotation() da biblioteca liga o
// bit BGR (0x08) do MADCTL, e por isso todo o setRotation() passa por esta funcao.
void orientarTela() {
#if DISPLAY_GIRO_SOFTWARE
  // Retrato: 0x80 (MY) = mesma orientacao do teste ROT 2; 0x40 (MX) = girada 180 graus
  tft.setRotation(DISPLAY_GIRO_180 ? 0 : 2);
  uint8_t madctl = (DISPLAY_GIRO_180 ? 0x40 : 0x80) | (DISPLAY_ORDEM_BGR ? 0x08 : 0x00);
#else
  tft.setRotation(1);                                         // largura/altura internas (320x240)
  uint8_t madctl = DISPLAY_MADCTL | (DISPLAY_ORDEM_BGR ? 0x08 : 0x00);
#endif
  tft.sendCommand(0x36, &madctl, 1);                          // 0x36 = MADCTL
}

// Autocorrecao do display. Um pico de corrente ou ruido do radio WiFi pode fazer o controlador
// ILI9341 voltar a configuracao de fabrica (cor de 18 bits, retrato): a imagem 320x240 passa a ser
// lida errado e a tela fica embaralhada. Reenviar estes comandos com o display saudavel nao muda
// nada (SLPOUT/DISPON sem efeito se ja acordado/ligado); com o display desconfigurado, a imagem
// volta no proximo quadro, sem a tela branca do reset completo.
// Tambem desfaz estados que um byte corrompido pode ligar por engano (modo parcial, rolagem
// vertical, cores invertidas, modo de 8 cores), que deixam a imagem deslocada ou "fora do lugar".
void reforcarConfigTela() {
  static const uint8_t COR_16BIT = 0x55;
  static const uint8_t ROLAGEM_DEF[6] = { 0x00, 0x00, 0x01, 0x40, 0x00, 0x00 };   // 0 + 320 + 0 linhas
  static const uint8_t ROLAGEM_ZERO[2] = { 0x00, 0x00 };
  tft.sendCommand(ILI9341_SLPOUT);
  vTaskDelay(pdMS_TO_TICKS(6));               // o controlador pede 5 ms depois do SLPOUT
  tft.sendCommand(ILI9341_NORON);             // sai do modo parcial
  tft.sendCommand(ILI9341_INVOFF);            // cores nao invertidas
  tft.sendCommand(0x38);                      // IDMOFF: sai do modo de 8 cores
  tft.sendCommand(ILI9341_VSCRDEF, ROLAGEM_DEF, 6);
  tft.sendCommand(ILI9341_VSCRSADD, ROLAGEM_ZERO, 2);
  tft.sendCommand(ILI9341_PIXFMT, &COR_16BIT, 1);
  orientarTela();                             // MADCTL: paisagem, ordem de cores (DISPLAY_ORDEM_BGR)
  tft.sendCommand(ILI9341_DISPON);
}

// ========================= TAREFA DE RENDERIZACAO (NUCLEO 0) ==========================
void tarefaRender(void* param) {
  uint32_t versaoEnviada = 0xFFFFFFFF;
  uint8_t  biomaAtual = 0xFF;
  uint32_t ultimoReforco = millis();

  for (;;) {
    // Reinicia o controlador da tela pelo pino RST (recupera o display caso um pico de
    // corrente/ruido do WiFi o tenha travado). So esta tarefa usa o SPI da tela.
    if (pedidoReiniciarTela && (int32_t)(millis() - reiniciarTelaApos) >= 0) {
      pedidoReiniciarTela = false;
      tft.begin(SPI_FREQ_TFT);
      orientarTela();
      versaoEnviada = 0xFFFFFFFF;              // reenvia o placar tambem
      ultimoReforco = millis();
      Serial.println("TELA;reset completo");
    } else if (millis() - ultimoReforco >= REFORCO_TELA_MS) {
      ultimoReforco = millis();
      reforcarConfigTela();
    }

    uint32_t inicio = millis();
    Estado s;
    portENTER_CRITICAL(&muxEstado);
    s = compartilhado;
    portEXIT_CRITICAL(&muxEstado);

    bool topoMudou = (s.versaoHud != versaoEnviada);
    if (s.nivel != biomaAtual) {               // troca de bioma = troca de paleta
      aplicarPaleta(s.nivel);
      biomaAtual = s.nivel;
      topoMudou = true;
    }

    renderizar(s, millis());

    // No visor do Bloco a tela inteira muda (mensagem piscando no alto): envia tudo. Ao entrar ou
    // sair do visor, a faixa de cima tambem precisa ser reenviada (senao sobra parte da tela anterior).
    static bool rostoEnviado = false;
    if (telaRosto || telaRosto != rostoEnviado) topoMudou = true;
    rostoEnviado = telaRosto;

    if (topoMudou) {
      enviarLinhas(0, Y_ANIM);
      versaoEnviada = s.versaoHud;
    }
    enviarLinhas(Y_ANIM, ALT);

    uint32_t gasto = millis() - inicio;
    vTaskDelay(gasto < FRAME_MS ? pdMS_TO_TICKS(FRAME_MS - gasto) : 1);   // sempre cede a CPU
  }
}

// =====================================================================================
//  REDE, ARMAZENAMENTO E DASHBOARD  (tarefa no nucleo 0, junto com a renderizacao)
//  O jogo e o sensor ficam no nucleo 1, entao o WiFi nao interfere no ritmo nem na medicao.
// =====================================================================================
WebServer servidor(80);
Preferences prefs;
bool   mdnsAtivo = false;
String configPendente;            // config recebida durante a sessao: grava na flash depois

const char* nomeMotivoReset(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON:  return "ligado na energia";
    case ESP_RST_EXT:      return "pino EN";
    case ESP_RST_SW:       return "reinicio por software";
    case ESP_RST_PANIC:    return "ERRO (panic)";
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT:      return "ERRO (watchdog)";
    case ESP_RST_BROWNOUT: return "QUEDA DE TENSAO (brownout)";
    default:               return "outro";
  }
}

bool resetAnormal(esp_reset_reason_t r) {
  return r == ESP_RST_BROWNOUT || r == ESP_RST_PANIC || r == ESP_RST_INT_WDT ||
         r == ESP_RST_TASK_WDT || r == ESP_RST_WDT;
}

bool relogioValido() {
  return time(nullptr) > 1700000000;
}

void jsonNum(String& j, const char* chave, double v, bool valido, int casas = 1) {
  j += ",\""; j += chave; j += "\":";
  if (valido) j += String(v, casas); else j += "null";
}

void jsonInt(String& j, const char* chave, long v) {
  j += ",\""; j += chave; j += "\":"; j += v;
}

// Calcula o resumo da sessao (mesmas formulas da funcao resumir() do dashboard)
String montarResumo(uint32_t id, time_t epoch) {
  static int16_t idxAlvo[MAX_EVENTOS];
  int P = 0, E = 0, L = 0, M = 0, C = 0, T = 0, X = 0, Xa = 0, nA = 0;
  Estatistica dt, adt, lat, dtn;

  for (int i = 0; i < nEventos; i++) {
    const Evento& e = eventos[i];
    if (e.r == 'X') {
      X++;
      if (e.dt < 0) Xa++;
      continue;
    }
    idxAlvo[nA++] = i;
    if (e.r == 'M') { M++; continue; }
    if (e.r == 'C') { C++; continue; }
    if (e.r == 'T') { T++; continue; }
    if (e.r == 'P') P++; else if (e.r == 'E') E++; else L++;
    double per = periodoDaFase(e.fase);
    dt.add(e.dt);
    adt.add(abs(e.dt));
    lat.add(e.dt + avisoEmTempos(e.fase) * per);     // aviso do Bip -> contracao
    dtn.add(e.dt / (per / 2.0));
  }

  int alvos = nA, acertos = P + E + L;
  double acerto  = alvos ? 100.0 * acertos / alvos : 0;
  double perfect = alvos ? 100.0 * P / alvos : 0;

  // Fadiga: primeiro terco x ultimo terco dos alvos
  bool temTercos = alvos >= 6;
  double accIni = 0, accFim = 0;
  Estatistica jIni, jFim;
  if (temTercos) {
    int k = alvos / 3, hIni = 0, hFim = 0;
    for (int j = 0; j < k; j++) {
      const Evento& e = eventos[idxAlvo[j]];
      if (ehAcerto(e.r)) { hIni++; jIni.add(e.dt); }
    }
    for (int j = alvos - k; j < alvos; j++) {
      const Evento& e = eventos[idxAlvo[j]];
      if (ehAcerto(e.r)) { hFim++; jFim.add(e.dt); }
    }
    accIni = 100.0 * hIni / k;
    accFim = 100.0 * hFim / k;
  }

  // Sustentacao ritmica: tempo ate o acerto dos ultimos 5 alvos cair abaixo de 60%
  double sust = sessaoDuracaoMs / 1000.0;
  int sustQueda = 0;
  for (int j = 4; j < alvos; j++) {
    int h = 0;
    for (int q = j - 4; q <= j; q++) if (ehAcerto(eventos[idxAlvo[q]].r)) h++;
    if (h < 3) { sust = eventos[idxAlvo[j]].t / 1000.0; sustQueda = 1; break; }
  }

  // Velocidade: BPM maximo jogado e BPM maximo "suportado" (>=5 alvos com >=70% de acerto)
  int pa[N_FASES] = { 0 }, ph[N_FASES] = { 0 };
  for (int j = 0; j < alvos; j++) {
    const Evento& e = eventos[idxAlvo[j]];
    uint8_t f = e.fase % N_FASES;
    pa[f]++;
    if (ehAcerto(e.r)) ph[f]++;
  }
  int bpmMax = 0, bpmSup = 0;
  for (int f = 0; f < N_FASES; f++) {
    int bpm = (int)lround(60000.0 / periodoDaFase(f));
    if (pa[f] > 0 && bpm > bpmMax) bpmMax = bpm;
    if (pa[f] >= 5 && ph[f] >= 0.7 * pa[f] && bpm > bpmSup) bpmSup = bpm;
  }

  // Maior sequencia de acertos (qualquer erro zera, como no jogo)
  int combo = 0, c = 0;
  for (int i = 0; i < nEventos; i++) {
    if (ehAcerto(eventos[i].r)) { c++; if (c > combo) combo = c; } else c = 0;
  }

  // Indice Composto de Coordenacao (0-100)
  double tJ = dtn.n >= 2 ? 1.0 - fmin(1.0, dtn.dp() / 0.5) : 0;
  double tB = dtn.n >= 1 ? 1.0 - fmin(1.0, fabs(dtn.media()) / 0.5) : 0;
  double tF = alvos ? 1.0 - fmin(1.0, (double)X / alvos) : 0;
  double icc = 100.0 * (0.40 * acerto / 100.0 + 0.25 * tJ + 0.20 * tB + 0.15 * tF);

  String j;
  j.reserve(820);
  j += "{\"id\":"; j += id;
  jsonInt(j, "ep", (long)epoch);
  jsonNum(j, "dur", sessaoDuracaoMs / 1000.0, true);
  jsonInt(j, "jogo", 2);                   // 2 = Robos Exploradores (1 = versao anterior)
  jsonInt(j, "fIni", sessaoFaseInicial + 1);
  jsonInt(j, "pps", jogo.portaisMeta);
  jsonNum(j, "jan", JANELA_BOM, true, 2);
  jsonInt(j, "sc", sessaoEnergia);
  jsonInt(j, "alvos", alvos);
  jsonInt(j, "P", P); jsonInt(j, "E", E); jsonInt(j, "L", L); jsonInt(j, "M", M);
  jsonInt(j, "C", C); jsonInt(j, "T", T);
  jsonInt(j, "X", X); jsonInt(j, "Xa", Xa); jsonInt(j, "Xd", X - Xa);
  jsonNum(j, "acerto", acerto, true);
  jsonNum(j, "perf", perfect, true);
  jsonNum(j, "dtm", dt.media(), dt.n > 0);
  jsonNum(j, "adt", adt.media(), adt.n > 0);
  jsonNum(j, "lat", lat.media(), lat.n > 0);
  jsonNum(j, "jit", dt.dp(), dt.n >= 2);
  jsonNum(j, "jitN", dtn.dp() * 100.0, dtn.n >= 2);
  jsonNum(j, "accIni", accIni, temTercos);
  jsonNum(j, "accFim", accFim, temTercos);
  jsonNum(j, "dec", accIni - accFim, temTercos);
  jsonNum(j, "jitIni", jIni.dp(), temTercos && jIni.n >= 2);
  jsonNum(j, "jitFim", jFim.dp(), temTercos && jFim.n >= 2);
  jsonNum(j, "sust", sust, true);
  jsonInt(j, "sustQ", sustQueda);
  jsonInt(j, "bpmMax", bpmMax);
  jsonInt(j, "bpmSup", bpmSup);
  jsonInt(j, "combo", combo);
  jsonNum(j, "icc", icc, true);
  jsonInt(j, "nev", nEventos);
  j += "}";
  return j;
}

void salvarSessao() {
  prefs.begin("fisio", false);
  uint32_t id = prefs.getUInt("prox", 1);
  prefs.putUInt("prox", id + 1);
  if (jogo.recorde > prefs.getUShort("rec", 0)) prefs.putUShort("rec", jogo.recorde);
  prefs.end();

  time_t epoch = sessaoInicioEpoch;
  if (epoch == 0 && relogioValido()) {  // relogio acertado durante a sessao
    epoch = time(nullptr) - (time_t)((millis() - sessaoInicioMs) / 1000);
  }

  // 1) eventos brutos da sessao (f = fase 1..4)
  char nome[24];
  snprintf(nome, sizeof(nome), "/s/%lu.csv", (unsigned long)id);
  File g = LittleFS.open(nome, FILE_WRITE);
  if (g) {
    g.println("t,r,dt,p,f");
    for (int i = 0; i < nEventos; i++) {
      const Evento& e = eventos[i];
      g.printf("%lu,%c,%d,%u,%u\n", (unsigned long)e.t, e.r, e.dt, periodoDaFase(e.fase), e.fase + 1);
    }
    g.close();
  }

  // 2) resumo (uma linha JSON por sessao)
  String resumo = montarResumo(id, epoch);
  File f = LittleFS.open("/resumos.jsonl", FILE_APPEND);
  if (f) {
    f.println(resumo);
    f.close();
  }
  ultimoIdSalvo = id;
  ultimaSalva = true;
  Serial.print("Sessao salva: ");
  Serial.println(resumo);
}

// Le "chave":numero de um JSON simples. Retorna false se a chave nao existir.
bool lerIntJson(const String& json, const char* chave, long& valor) {
  String k = String("\"") + chave + "\"";
  int i = json.indexOf(k);
  if (i < 0) return false;
  int c = json.indexOf(':', i + k.length());
  if (c < 0) return false;
  valor = json.substring(c + 1).toInt();
  return true;
}

void aplicarConfig(const String& json) {
  long v;
  if (lerIntJson(json, "portais", v) && v >= 0 && v <= 500) portaisPorSessao = (int)v;
}

void gravarConfig(const String& corpo) {
  File f = LittleFS.open("/config.json", FILE_WRITE);
  if (f) { f.print(corpo); f.close(); }
}

// ---------- Rotas HTTP ----------
void rotaPagina() {
  servidor.sendHeader("Cache-Control", "no-cache");
  servidor.sendHeader("Content-Encoding", "gzip");
  servidor.send_P(200, "text/html; charset=utf-8", (PGM_P)DASHBOARD_HTML_GZ, DASHBOARD_HTML_GZ_LEN);
}

void rotaAoVivo() {
  uint32_t desde = servidor.arg("s").toInt();

  EventoAoVivo copia[TAM_FILA_AO_VIVO];
  uint32_t seqAgora;
  portENTER_CRITICAL(&muxAoVivo);
  memcpy(copia, filaAoVivo, sizeof(copia));
  seqAgora = seqAoVivo;
  portEXIT_CRITICAL(&muxAoVivo);

  Estado s;
  portENTER_CRITICAL(&muxEstado);
  s = compartilhado;
  portEXIT_CRITICAL(&muxEstado);

  bool jogando = s.ativo;
  uint8_t f = s.nivel % N_FASES;
  String j;
  j.reserve(2000);
  j += "{\"on\":"; j += jogando ? 1 : 0;
  jsonInt(j, "c", contracaoAtiva ? 1 : 0);
#if ENTRADA_EMG
  jsonInt(j, "cal", emgCalibrado ? 0 : 1);
#else
  jsonInt(j, "cal", 0);
#endif
  jsonInt(j, "vez", jogando ? (s.vez <= 2 ? s.vez : -1) : -1);   // 0 Faisca, 1 Bloco, 2 Bip
  jsonInt(j, "niv", f + 1);
  j += ",\"fase\":\""; j += FASES[f].nome; j += "\"";
  jsonInt(j, "bpm", FASES[f].bpm);
  jsonInt(j, "sc", s.energia);
  jsonInt(j, "cb", s.combo);
  jsonInt(j, "rec", s.recorde);
  jsonInt(j, "alvos", alvosSessao);
  jsonInt(j, "ac", acertosSessao);
  jsonInt(j, "ms", jogando ? (long)(millis() - sessaoInicioMs) : (long)sessaoDuracaoMs);
  jsonInt(j, "sid", (long)sessaoInicioMs);
  jsonInt(j, "prt", alvosSessao);
  jsonInt(j, "pps", jogando ? s.portaisMeta : portaisPorSessao);
  jsonNum(j, "jan", JANELA_BOM, true, 2);
  jsonNum(j, "jp", JANELA_PERFEITO, true, 2);
  jsonInt(j, "salv", salvarPendente ? 1 : 0);
  jsonInt(j, "rel", relogioValido() ? 1 : 0);
  jsonInt(j, "ult", ultimoIdSalvo);
  jsonInt(j, "seq", seqAgora);
  j += ",\"ev\":[";
  bool primeiro = true;
  uint32_t inicio = (seqAgora > TAM_FILA_AO_VIVO) ? seqAgora - TAM_FILA_AO_VIVO + 1 : 1;
  if (desde + 1 > inicio) inicio = desde + 1;
  for (uint32_t q = inicio; q <= seqAgora; q++) {
    const EventoAoVivo& e = copia[q % TAM_FILA_AO_VIVO];
    if (e.seq != q) continue;
    if (!primeiro) j += ",";
    primeiro = false;
    j += "{\"s\":"; j += e.seq;
    j += ",\"r\":\""; j += e.r; j += "\"";
    jsonInt(j, "dt", e.dt);
    jsonInt(j, "p", e.periodo);
    jsonInt(j, "f", e.fase + 1);
    jsonInt(j, "cb", e.combo);
    jsonInt(j, "sc", e.score);
    jsonInt(j, "t", e.t);
    j += "}";
  }
  j += "]}";
  servidor.send(200, "application/json", j);
}

void rotaResumos() {
  File f = LittleFS.open("/resumos.jsonl", FILE_READ);
  if (!f) { servidor.send(200, "text/plain", ""); return; }
  servidor.streamFile(f, "text/plain");
  f.close();
}

void rotaSessao() {
  char nome[24];
  snprintf(nome, sizeof(nome), "/s/%lu.csv", (unsigned long)servidor.arg("id").toInt());
  File f = LittleFS.open(nome, FILE_READ);
  if (!f) { servidor.send(404, "text/plain", "sessao nao encontrada"); return; }
  servidor.streamFile(f, "text/csv");
  f.close();
}

void rotaConfigLer() {
  if (configPendente.length()) { servidor.send(200, "application/json", configPendente); return; }
  File f = LittleFS.open("/config.json", FILE_READ);
  if (!f) { servidor.send(200, "application/json", "{}"); return; }
  servidor.streamFile(f, "application/json");
  f.close();
}

void rotaConfigSalvar() {
  String corpo = servidor.arg("plain");
  if (corpo.length() < 2 || corpo.length() > 4000) { servidor.send(400, "text/plain", "config invalida"); return; }
  aplicarConfig(corpo);                       // vale ja (na proxima sessao, para os portais)
  if (sessaoAtiva) configPendente = corpo;    // a flash so e gravada com o jogo parado
  else             gravarConfig(corpo);
  servidor.send(200, "application/json", "{\"ok\":1}");
}

void rotaHora() {
  // O navegador envia a hora dele; so e usada se o NTP ainda nao sincronizou
  long e = servidor.arg("e").toInt();
  if (!relogioValido() && e > 1700000000) {
    struct timeval tv = { (time_t)e, 0 };
    settimeofday(&tv, nullptr);
  }
  servidor.send(200, "application/json", relogioValido() ? "{\"rel\":1}" : "{\"rel\":0}");
}

void rotaEncerrar() {
  if (sessaoAtiva) pedidoEncerrar = true;
  servidor.send(200, "application/json", "{\"ok\":1}");
}

// O painel pode estar em outra origem (ex.: localhost), por isso CORS nas respostas.
void cabecalhosCors() {
  servidor.sendHeader("Access-Control-Allow-Origin", "*");
  servidor.sendHeader("Access-Control-Allow-Private-Network", "true");
}

void rotaPostura() {
  // {"status":"incorreta"} mantem o aviso; "correta", "nenhuma" ou outro valor o apaga
  String corpo = servidor.arg("plain");
  posturaAte = (corpo.indexOf("incorreta") >= 0) ? millis() + POSTURA_TTL_MS : 0;
  cabecalhosCors();
  servidor.send(200, "application/json", "{\"ok\":1}");
}

void rotaPosturaOpcoes() {                    // pre-voo do CORS: o navegador pergunta antes do POST em JSON
  cabecalhosCors();
  servidor.sendHeader("Access-Control-Allow-Methods", "POST, OPTIONS");
  servidor.sendHeader("Access-Control-Allow-Headers", "Content-Type");
  servidor.send(204);
}

void rotaApagar() {
  long id = servidor.arg("id").toInt();
  if (id <= 0) { servidor.send(400, "text/plain", "id invalido"); return; }
  if (sessaoAtiva || salvarPendente) { servidor.send(409, "text/plain", "encerre a sessao antes de apagar"); return; }
  char nome[24];
  snprintf(nome, sizeof(nome), "/s/%ld.csv", id);
  LittleFS.remove(nome);

  String prefixo = "{\"id\":" + String(id) + ",";
  File in = LittleFS.open("/resumos.jsonl", FILE_READ);
  File out = LittleFS.open("/resumos.tmp", FILE_WRITE);
  if (in && out) {
    while (in.available()) {
      String linha = in.readStringUntil('\n');
      linha.trim();
      if (linha.length() == 0 || linha.startsWith(prefixo)) continue;
      out.println(linha);
    }
  }
  if (in) in.close();
  if (out) out.close();
  LittleFS.remove("/resumos.jsonl");
  LittleFS.rename("/resumos.tmp", "/resumos.jsonl");
  servidor.send(200, "application/json", "{\"ok\":1}");
}

void ligarRadioWiFi() {
  Serial.println("Iniciando WiFi...");
  WiFi.setHostname(NOME_HOST);
  WiFi.mode(WIFI_STA);
  WiFi.setTxPower(POTENCIA_WIFI);
  WiFi.setSleep(true);           // economia de energia: reduz a corrente media do radio
  WiFi.setAutoReconnect(true);
  WiFi.begin(ssid, password);
  WiFi.setTxPower(POTENCIA_WIFI);
}

void tarefaRede(void* parametro) {
  servidor.on("/", HTTP_GET, rotaPagina);
  servidor.on("/api/live", HTTP_GET, rotaAoVivo);
  servidor.on("/api/resumos", HTTP_GET, rotaResumos);
  servidor.on("/api/sessao", HTTP_GET, rotaSessao);
  servidor.on("/api/config", HTTP_GET, rotaConfigLer);
  servidor.on("/api/config", HTTP_POST, rotaConfigSalvar);
  servidor.on("/api/hora", HTTP_POST, rotaHora);
  servidor.on("/api/encerrar", HTTP_POST, rotaEncerrar);
  servidor.on("/api/apagar", HTTP_POST, rotaApagar);
  servidor.on("/api/postura", HTTP_POST, rotaPostura);
  servidor.on("/api/postura", HTTP_OPTIONS, rotaPosturaOpcoes);
  servidor.onNotFound([]() { servidor.send(404, "text/plain", "nao encontrado"); });
  bool servidorAtivo = false;     // o servidor so inicia depois que a rede subir

  bool conectadoAntes = false;
  unsigned long ultimaTentativa = millis();

  for (;;) {
    bool conectado = (WiFi.status() == WL_CONNECTED);
    if (conectado != conectadoAntes) {
      conectadoAntes = conectado;
      redeMudou = true;
      ipAtual = conectado ? (uint32_t)WiFi.localIP() : 0;
      if (conectado) {
        if (!servidorAtivo) { servidor.begin(); servidorAtivo = true; }
        Serial.print("Dashboard em http://");
        Serial.println(WiFi.localIP());
        configTzTime("<-03>3", "pool.ntp.org", "a.st1.ntp.br", "time.google.com");
        if (!mdnsAtivo) {
          mdnsAtivo = MDNS.begin(NOME_HOST);
          if (mdnsAtivo) MDNS.addService("http", "tcp", 80);
        }
      }
    }
    if (!conectado && millis() - ultimaTentativa > 15000) {
      ultimaTentativa = millis();
      WiFi.reconnect();
    }

    if (servidorAtivo) servidor.handleClient();

    // Gravacoes na flash: so com o jogo parado
    if (salvarPendente && (int32_t)(millis() - salvarApos) >= 0) {
      salvarSessao();
      salvarPendente = false;
    }
    if (configPendente.length() && !sessaoAtiva) {
      gravarConfig(configPendente);
      configPendente = "";
    }
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

void iniciarArmazenamentoERede() {
  setenv("TZ", "<-03>3", 1);   // horario de Brasilia (sem horario de verao)
  tzset();

  if (!LittleFS.begin(true)) {
    Serial.println("Falha ao montar LittleFS");
  } else {
    if (!LittleFS.exists("/s")) LittleFS.mkdir("/s");
    File f = LittleFS.open("/config.json", FILE_READ);
    if (f) { aplicarConfig(f.readString()); f.close(); }
  }

  Serial.printf("Memoria livre: %u bytes (maior bloco %u)\n", ESP.getFreeHeap(), ESP.getMaxAllocHeap());
  if (modoSemRede) {
    Serial.println("WiFi DESATIVADO. O jogo funciona normalmente, sem dashboard.");
    return;
  }
  ligarRadioWiFi();
  delay(800);   // o pico de corrente da calibracao do radio acontece aqui, antes de ligar a tela
  xTaskCreatePinnedToCore(tarefaRede, "rede", 12288, nullptr, 1, nullptr, 0);
}

void verificarReinicio() {
  motivoReset = esp_reset_reason();
  prefs.begin("boot", false);
  int anteriores = prefs.getInt("falhas", 0);
  reiniciosAnormais = resetAnormal(motivoReset) ? anteriores + 1 : 0;
  prefs.putInt("falhas", reiniciosAnormais);
  prefs.end();

  Serial.println();
  Serial.println("=========================================");
  Serial.print("Motivo do ultimo reinicio: ");
  Serial.println(nomeMotivoReset(motivoReset));
  Serial.printf("Reinicios anormais seguidos: %d\n", reiniciosAnormais);
  Serial.println("=========================================");

  // 2 travamentos seguidos -> liga so o jogo, sem WiFi, para nao ficar reiniciando
  modoSemRede = (ATIVAR_WIFI == 0) || (reiniciosAnormais >= 2);
}

// ==================================== SETUP ===========================================
void setup() {
  Serial.setTxBufferSize(1024);   // os registros do jogo nao bloqueiam o loop
  Serial.begin(115200);

  // Reserva o framebuffer (76,8 KB continuos) ANTES de qualquer outra alocacao (WiFi, servidor...)
  tela = new GFXcanvas8(LARG, ALT);
  bool telaOk = (tela != nullptr) && (tela->getBuffer() != nullptr);

  delay(200);
  verificarReinicio();

  for (uint8_t i = 0; i < 3; i++) {
    pinMode(PINOS_LED[i], OUTPUT);
    digitalWrite(PINOS_LED[i], LOW);
  }
#if !ENTRADA_EMG
  pinMode(PINO_BOTAO_PLAY, INPUT_PULLUP);
#endif
  pinMode(PINO_BOTAO_NIVEL, INPUT_PULLUP);
  buzzerIniciar();

  // WiFi primeiro, tela depois (evita que o pico de corrente do radio trave o display)
  iniciarArmazenamentoERede();

  tft.begin(SPI_FREQ_TFT);
  orientarTela();
  tft.fillScreen(ILI9341_BLACK);

  if (!telaOk) {
    Serial.printf("ERRO: sem memoria para o framebuffer (maior bloco livre: %u bytes)\n", ESP.getMaxAllocHeap());
    tft.setTextColor(ILI9341_RED);
    tft.setTextSize(2);
    tft.setCursor(10, 110);
    tft.print("Sem memoria p/ video");
    while (true) delay(1000);
  }
  tela->setTextWrap(false);
  Serial.printf("Framebuffer OK. Memoria livre: %u bytes (maior bloco %u)\n", ESP.getFreeHeap(), ESP.getMaxAllocHeap());

  prepararTabelas();
  aplicarPaleta(0);

  memset(&jogo, 0, sizeof(jogo));
  jogo.ativo        = false;
  jogo.nivel        = 0;
  jogo.passoMs      = passoDaFase(0);
  jogo.ciclo        = -1;
  jogo.vez          = 3;
  jogo.turnoCiclo   = -1;
  jogo.bipTurno     = -1;
  jogo.cicloApagado = -100;
  jogo.versaoHud    = 1;
  prefs.begin("fisio", true);
  jogo.recorde      = prefs.getUShort("rec", 0);   // maior combo de todas as sessoes
  prefs.end();
  publicarEstado();

#if ENTRADA_EMG
  emgIniciar();     // calibra o repouso (~4,5 s); a tela pede para relaxar
#endif

  xTaskCreatePinnedToCore(tarefaRender, "render", 8192, nullptr, 1, nullptr, 0);
  Serial.println("PRONTO;evento;detalhes");
}

// ===================================== LOOP ===========================================
// Nucleo 1: so logica, LEDs e som. Roda milhares de vezes por segundo.
void loop() {
  uint32_t agora = millis();

  if (!contadorReiniciosZerado && agora > 20000) {   // 20 s sem travar = funcionamento normal
    contadorReiniciosZerado = true;
    if (reiniciosAnormais != 0) {
      prefs.begin("boot", false);
      prefs.putInt("falhas", 0);
      prefs.end();
    }
  }

  uint32_t instante;
  bool contracao = detectarContracao(agora, instante);

#if ENTRADA_EMG
  if (Serial.available()) {       // 'c' no Monitor Serial = recalibrar o repouso
    char c = Serial.read();
    if ((c == 'c' || c == 'C') && !jogo.ativo) emgRecalibrar();
  }
#endif

  verificarBotaoNivel(agora);

  if (!jogo.ativo) {
    pedidoEncerrar = false;
    if (redeMudou) {              // o radio acabou de conectar: reset completo da tela depois que ele acalmar
      redeMudou = false;
      pedirReinicioTela(ATRASO_REINICIO_WIFI_MS);
    }
    atualizarLedsDemo(agora);
    bool podeIniciar = !salvarPendente && (int32_t)(agora - bloqueioInicioAte) >= 0;
#if ENTRADA_EMG
    podeIniciar = podeIniciar && emgCalibrado;
#endif
    if (contracao && podeIniciar) iniciarJogo(agora);   // a contracao do START nao conta como pulo
  } else {
    atualizarRitmo(agora, contracao);
    if (contracao && !encerrando && (agora - sessaoInicioMs) >= GRACA_INICIO_MS) checarContracao(agora, instante);
    if (pedidoEncerrar || (encerrando && (int32_t)(agora - fimEm) >= 0)) finalizarSessao(agora);
  }

  atualizarAudio(agora);

  if (precisaPublicar) {
    publicarEstado();
    precisaPublicar = false;
  }
}
