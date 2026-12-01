# Mioritmo

Sistema embarcado em **ESP32** que une **eletromiografia de superfície (sEMG)**, um **jogo rítmico** (MioRitmo) e um **painel clínico hospedado no próprio dispositivo**, para apoiar a reabilitação fisioterapêutica com medição objetiva da contração muscular, engajamento do paciente e acompanhamento pelo profissional. Inclui ainda um módulo opcional de **supervisão postural por visão computacional**, executado no navegador e exibido dentro do próprio painel.

Trabalho de Conclusão de Curso (formato artigo) do Bacharelado em Engenharia de Controle e Automação, Instituto Federal do Sertão Paraibano (IFSertãoPB), Campus Cajazeiras.

- **Autora:** Ryele Gomes Martins
- **Orientador:** Prof. Raphaell Maciel de Sousa
- **Artigo:** _[link ou DOI após o depósito]_
- **Vídeo de demonstração:** <https://youtu.be/vWO3QPPVbVQ>
- **Repositório:** <https://github.com/Re-LMartins/Mioritmo>

> **Aviso.** O Fisioritmo é um protótipo de pesquisa, desenvolvido como prova de conceito. Não é um dispositivo médico, não foi validado clinicamente e não deve ser usado para diagnóstico ou tratamento sem acompanhamento profissional.

### 🎬 Vídeo de demonstração

[![Assista à demonstração do Fisioritmo no YouTube](https://img.youtube.com/vi/vWO3QPPVbVQ/hqdefault.jpg)](https://youtu.be/vWO3QPPVbVQ)

_Clique na imagem para assistir no YouTube._


---

## Sumário

1. [Visão geral](#visão-geral)
2. [Estrutura do repositório](#estrutura-do-repositório)
3. [Hardware](#hardware)
4. [Como compilar e gravar](#como-compilar-e-gravar)
5. [Como usar](#como-usar)
6. [Processamento do sinal sEMG](#processamento-do-sinal-semg)
7. [Painel clínico e API](#painel-clínico-e-api)
8. [Módulo de postura (visão computacional)](#módulo-de-postura-visão-computacional)
9. [Arquitetura e desempenho](#arquitetura-e-desempenho)
10. [Parâmetros de configuração](#parâmetros-de-configuração)
11. [Solução de problemas](#solução-de-problemas)
12. [Como citar](#como-citar)
13. [Licença](#licença)

---

## Visão geral

| Módulo | O que faz | Onde executa |
|---|---|---|
| **Aquisição e detecção** | Lê o sinal sEMG a 1 kHz, aplica filtragem digital, extrai o envelope e detecta o início da contração por limiar adaptativo calibrado em repouso. | ESP32 (núcleo 1) |
| **Jogo MioRitmo** | Estímulos visuais, sonoros e luminosos em ritmo fixo. O usuário deve contrair o músculo no instante do salto-alvo, e cada resposta é classificada pelo desvio temporal. | ESP32 (núcleos 0 e 1) |
| **Painel clínico** | Página única servida pelo ESP32 em `http://fisioritmo.local`, com acompanhamento em tempo real, histórico de sessões, indicadores e relatórios em PDF e CSV. | ESP32 + navegador |
| **Supervisão postural** _(opcional)_ | Estima a pose da coluna pela câmera, classifica a postura e envia o aviso de correção ao display do jogo. Aparece na aba **Treino com IA** do painel. | Navegador do computador (modelo servido localmente) |

Os dados das sessões ficam no próprio dispositivo (memória flash, sistema de arquivos LittleFS). Não há servidor externo nem nuvem.

## Estrutura do repositório

```
├── TCC_robos_exploradores/          # firmware (abrir esta pasta na Arduino IDE)
│   ├── TCC_robos_exploradores.ino   # jogo, leitura do sensor, Wi-Fi, gravação das sessões e servidor do painel
│   ├── emg_musculo.h                # filtros do sinal sEMG e detecção da contração
│   ├── dashboard_html.h             # painel compactado (gzip), gerado a partir do dashboard.html
│   ├── dashboard.html               # código-fonte legível do painel
│   └── gerar_dashboard_h.py         # regenera o dashboard_html.h depois de editar o dashboard.html
├── fisioritmo_ia/                   # módulo de postura (fica no computador, NÃO vai para o ESP32)
│   ├── treino_ia.html               # interface da aba "Treino com IA", carregada dentro do painel
│   ├── modelo_postura/
│   │   ├── best.onnx                # YOLOv8n-pose (ONNX, cerca de 12 MB)
│   │   └── classificador_postura.json   # coeficientes da regressão logística de postura
│   ├── INICIAR_SERVIDOR_MAC.command # inicia o servidor local (macOS)
│   ├── INICIAR_SERVIDOR_WINDOWS.bat # inicia o servidor local (Windows)
│   └── LEIA-ME.txt
├── teste_display/                   # sketches de diagnóstico do display
│   ├── teste_display.ino            # verifica as ligações e lê o ID do controlador
│   ├── teste_rotacao/               # mostra as 4 rotações da biblioteca
│   └── teste_sentido/               # testa 16 orientações (MADCTL) para displays novos
└── docs/                            # figuras usadas neste README e no artigo
```

> O nome interno do jogo no código ainda é "Robôs Exploradores"; no artigo ele aparece como **MioRitmo**. Os personagens são os robôs **Faísca** (amarelo), **Bloco** (rosa) e **Bip** (azul, controlado pelo paciente).

## Hardware

- Placa com **ESP32-WROOM-32D** (usada a D1 R32; na IDE, selecione _ESP32 Dev Module_)
- Módulo sensor de sEMG **AD8232** (ou equivalente) com cabo de três vias e eletrodos adesivos descartáveis
- Display **TFT SPI 320×240** com controlador **ILI9341** (ou compatível)
- Mini alto-falante (saída PWM)
- 3 LEDs (amarelo, rosa e azul, um para cada robô)
- 1 botão de nível e 1 botão de teste opcional
- Case impressa em 3D no formato do robô Bloco
- Alimentação do ESP32: USB de 5 V (de preferência 2 A)
- Alimentação do sensor sEMG: duas baterias de 9 V, dedicadas ao sensor (isolam o circuito de aquisição da rede elétrica e reduzem o ruído)
- Para o módulo de postura: computador com webcam e Google Chrome

### Ligações

| Item | Pino do ESP32 |
|---|---|
| Display ILI9341 | CS 5 · DC 2 · RST 4 · MOSI 23 · SCK 18 · MISO 19 |
| Sensor sEMG (saída analógica) | IO34 |
| Alto-falante | 13 |
| LED do Faísca (amarelo) | 16 |
| LED do Bloco (rosa) | 17 |
| LED do Bip (azul, paciente) | 26 |
| Botão NIVEL | 27 (para o GND, sem resistor externo; usa o _pull-up_ interno) |
| Botão PLAY (só no modo de teste, `ENTRADA_EMG 0`) | 25 |

Nos botões de 4 terminais, use dois terminais em diagonal: um no GPIO e outro no GND (nunca no 3V3).

**Posicionamento dos eletrodos (testes com o antebraço):** eletrodo de sinal sobre o ventre muscular, segundo eletrodo na extremidade do músculo e eletrodo de referência sobre uma proeminência óssea (olécrano ou processo estiloide do punho), conforme as recomendações gerais do projeto SENIAM. Limpe a pele antes de fixar os eletrodos.

## Como compilar e gravar

1. Instale a **Arduino IDE** e o pacote de placas **esp32** (testado nos núcleos 2.0.17 e 3.3.5).
2. Instale as bibliotecas **Adafruit GFX** e **Adafruit ILI9341**. As demais (WiFi, WebServer, ESPmDNS, LittleFS, Preferences) já vêm com o pacote ESP32.
3. Selecione a placa **ESP32 Dev Module** e, em _Partition Scheme_, **Default 4MB with spiffs**.
4. **Configure a sua rede Wi-Fi.** No início do `TCC_robos_exploradores.ino`, troque os valores de `ssid` e `password` pelos da sua rede. Não publique credenciais reais no repositório.
5. A pasta do sketch precisa ter `TCC_robos_exploradores.ino`, `emg_musculo.h` e `dashboard_html.h`. Faça o upload e abra o Monitor Serial em **115200 baud**. Ele mostra `Dashboard em http://192.168.x.x`.
6. Em um celular ou computador conectado à mesma rede, abra `http://fisioritmo.local` (funciona no Windows 10 ou superior, macOS e iOS; no Android, use o IP). O endereço também aparece no rodapé da tela inicial do jogo.

Se quiser alterar o painel, edite `dashboard.html` e rode:

```bash
python3 gerar_dashboard_h.py
```

Depois, grave o firmware de novo (o painel fica compilado dentro dele).

**Display diferente do original?** Rode os sketches da pasta `teste_display/` e ajuste `DISPLAY_MADCTL` e `DISPLAY_ORDEM_BGR` no início do `.ino` (veja [Parâmetros de configuração](#parâmetros-de-configuração)).

## Como usar

1. Fora da sessão, o display mostra o **visor do Bloco** (fundo azul-escuro com os olhos `^ ^`) e as mensagens da tela inicial.
2. Ao ligar, a tela pede **RELAXE O MÚSCULO** por cerca de 4,5 s (1,5 s de estabilização dos filtros e 3 s de calibração do repouso). Em seguida, aparece **CONTRAIA P/ INICIAR**.
3. A cada ciclo, os robôs Faísca e Bloco saltam pelo portal, o Bip avisa a vez do usuário (LED azul aceso) e, na quarta nota, ocorre o salto-alvo: o usuário deve contrair nesse instante. Cada portal é um alvo. A cada 5 acertos seguidos há uma comemoração (**COMBO**).
4. **Botão NIVEL, toque curto:** troca a fase. Cada fase tem cenário, andamento e acordes próprios: 1 Aquecimento (84 BPM), 2 Progressão (96), 3 Contratempo (108) e 4 Final (120). Durante o jogo, a troca vale no próximo ciclo.
5. **Botão NIVEL, segurar 1,5 s durante o jogo:** encerra e salva a sessão.
6. **Botão NIVEL, segurar 2 s na tela inicial:** recalibra o repouso e reinicia o display. Digitar `c` no Monitor Serial também recalibra.
7. A sessão termina sozinha após **60 portais** (ajustável em _Ajustes > Portais por sessão_; 0 significa sem fim) ou pelo botão _Encerrar sessão agora_ do painel. A tela mostra **SALVANDO...** e a sessão é gravada com data e hora.
8. Depois do fim há 3 s de pausa, e é preciso relaxar e contrair de novo para recomeçar. As contrações dos primeiros 0,8 s depois do início são ignoradas.

### Como cada resposta é classificada

Um tempo musical vale `60000 ÷ BPM` ms. O desvio temporal Δt é o instante em que o envelope do sEMG cruza o limiar, menos o instante ideal do salto (negativo significa que o usuário antecipou).

| Na tela | No painel | Regra | Conta como |
|---|---|---|---|
| PERFEITO! | Perfeito | \|Δt\| ≤ 15% de um tempo | acerto (+2 de energia) |
| BOM! | Bom antes / Bom depois | \|Δt\| ≤ 40% de um tempo | acerto (+1 de energia) |
| CEDO! | Cedo | contraiu na vez do Bip, antes da janela | portal perdido |
| TARDE! | Tarde | contraiu depois da janela (até um tempo depois) | portal perdido |
| OPS! | Sem contração | nenhuma contração até um tempo depois do salto | portal perdido |
| CEDO! (fora da vez) | Fora do tempo | contraiu antes do aviso do Bip ou depois da vez já resolvida | não é alvo |

## Processamento do sinal sEMG

Implementado em `emg_musculo.h`, em uma tarefa do FreeRTOS a **1 kHz** no núcleo 1:

1. Filtro passa-alta Butterworth de 2ª ordem (biquad) em **20 Hz**: remove o nível DC e artefatos de movimento.
2. Filtro passa-baixa Butterworth de 2ª ordem em **150 Hz**.
3. Retificação de onda completa.
4. Envelope por filtro passa-baixa de **5 Hz**.
5. Calibração do repouso (média e desvio padrão pelo método de Welford). Limiar para **ligar** = μ + 5σ; limiar para **desligar** = μ + 3σ (histerese). A contração só termina depois de **60 ms** abaixo do limiar de desligar.

O instante da contração é o instante em que o envelope cruza o limiar de ligar, com resolução de 1 ms.

> **Ruído de 60 Hz.** Com o computador ligado na tomada e conectado ao circuito por USB, a interferência da rede elétrica aparece no sinal. Nos testes, usar o notebook na bateria e manter os pés do usuário isolados do chão reduziu bastante o ruído.

## Painel clínico e API

O painel é uma única página compactada (gzip, cerca de 25 kB; 79 kB sem compactação), gravada na flash junto ao firmware e servida pelo ESP32 na porta 80. Ele consulta o dispositivo a cada 150 ms e tem sete abas: tempo real, treino com IA, sessão, progressão, adesão, relatório e ajustes. Calcula taxa de acerto, viés, variabilidade (_jitter_), latência, decaimento, sustentação, BPM suportado, adesão e o Índice Composto de Coordenação, e exporta relatórios em PDF e CSV.

O painel mostra **apenas dados reais**: sem resposta do jogo, ele indica "Sem conexão com o jogo" e tenta de novo, sem nenhum dado simulado.

### API HTTP (para exportar dados para outro sistema)

| Rota | Função |
|---|---|
| `GET /api/live` | Estado em tempo real (robô da vez, fase, portais feitos e por sessão, calibração, eventos novos) |
| `GET /api/resumos` | Uma linha JSON por sessão |
| `GET /api/sessao?id=N` | Eventos brutos da sessão em CSV (`t,r,dt,p,f`; `f` = fase) |
| `GET` e `POST /api/config` | Lê e grava os ajustes |
| `POST /api/hora?e=EPOCH` | Acerta o relógio pelo navegador, se o NTP ainda não sincronizou |
| `POST /api/encerrar` | Encerra a sessão em andamento |
| `POST /api/apagar?id=N` | Apaga uma sessão (só com o jogo parado) |
| `POST /api/postura` | Recebe o status de postura (`correta`, `incorreta` ou `nenhuma`) |

## Módulo de postura (visão computacional)

A aba **Treino com IA** do painel estima a postura da coluna pela câmera do computador e, com o **Treino supervisionado** ligado, mostra o aviso **CORRIJA A POSTURA** no display do jogo.

- **Modelo:** YOLOv8n-pose ajustado (_fine-tuning_) para quatro pontos da coluna (cervical, torácica, lombar e sacral), com o conjunto público "Posture Keypoints Detection – Photos & Labels" (Kaggle). Exportado para ONNX (entrada 320×320) e executado no navegador com **onnxruntime-web**.
- **Classificação:** dois ângulos internos (θ1: cervical–torácica–lombar; θ2: torácica–lombar–sacral) e a inclinação do tronco em relação à vertical (φ) alimentam uma **regressão logística** (`classificador_postura.json`).
- **Privacidade:** as imagens da câmera são processadas no navegador e **não são enviadas** a nenhum servidor. O ESP32 recebe apenas o resultado.

### Por que o modelo fica no computador

O modelo tem cerca de 12 MB e não cabe na flash de 4 MB do ESP32. Por isso a interface do treino (`treino_ia.html`) e o modelo ficam na pasta `fisioritmo_ia/`, servidos por um servidor local no próprio computador (`http://127.0.0.1:8000`). O painel do ESP32 carrega essa interface dentro da aba **Treino com IA** por um `iframe`, então **o usuário só acessa `http://fisioritmo.local`** e nunca precisa abrir outro endereço.

```
Câmera → treino_ia.html (iframe, 127.0.0.1:8000) → postMessage → painel (fisioritmo.local) → POST /api/postura → ESP32 → display
```

A página embutida e o painel só aceitam mensagens um do outro (origem verificada), e o painel repassa ao jogo apenas os valores `correta`, `incorreta` e `nenhuma`. O aviso no display some sozinho 2,5 s depois do último status `incorreta`.

### Como executar

1. **Inicie o servidor de IA** no computador e deixe a janela aberta:
   - macOS: dois cliques em `fisioritmo_ia/INICIAR_SERVIDOR_MAC.command` (na primeira vez: botão direito → **Abrir**);
   - Windows: dois cliques em `fisioritmo_ia/INICIAR_SERVIDOR_WINDOWS.bat`;
   - ou, no terminal, dentro de `fisioritmo_ia/`: `python3 -m http.server 8000 --bind 127.0.0.1`
2. **Libere a câmera no Chrome (uma vez por computador).** O Chrome só libera a câmera em páginas seguras (HTTPS ou `localhost`), e `http://fisioritmo.local` não é uma delas. Abra `chrome://flags/#unsafely-treat-insecure-origin-as-secure`, ative a opção, escreva `http://fisioritmo.local` e clique em **Relaunch**.
3. Abra `http://fisioritmo.local`, vá à aba **Treino com IA** e clique em **Iniciar treino**. Se o Chrome perguntar se o site pode acessar apps e serviços neste dispositivo, clique em **Permitir**.

Com o servidor desligado, a própria aba mostra essas instruções e passa a exibir o treino automaticamente quando o servidor é iniciado. Na primeira execução é preciso ter internet, para baixar o ONNX Runtime (CDN jsDelivr).

> **Limitação.** O módulo foi verificado como prova de viabilidade de integração. A classificação da postura é preliminar e ainda requer validação com rótulos clínicos.

## Arquitetura e desempenho

- **Núcleo 1:** leitura do sinal a 1 kHz (tarefa própria, prioridade mais alta), lógica do ritmo, LEDs e som. Nunca espera pela tela nem pela rede.
- **Núcleo 0:** desenho da tela, Wi-Fi e servidor do painel. A animação é calculada pelo relógio da música, então um quadro atrasado pela rede não altera o instante do salto nem a medição.
- A tela inteira é desenhada em um _buffer_ de 8 bits por pixel com paleta indexada (320×240 = 76,8 KB), reservado no início do `setup()`, antes do Wi-Fi. A conversão para RGB565 acontece só no envio, em faixas de 8 linhas; o placar só é reenviado quando muda.
- Cada evento da sessão ocupa 8 bytes (até 1200 eventos).
- Gravar na flash trava os dois núcleos por dezenas de milissegundos, por isso a sessão só é gravada 1,5 s depois do fim. Ajustes salvos durante uma sessão valem na hora e são gravados na flash quando ela termina.

## Parâmetros de configuração

No início do `.ino`:

| Parâmetro | Função |
|---|---|
| `ssid`, `password` | Rede Wi-Fi |
| `ENTRADA_EMG` | 1 = sensor sEMG, 0 = botão PLAY (teste sem eletrodos) |
| `ATIVAR_WIFI`, `POTENCIA_WIFI` | Liga o Wi-Fi e define a potência de transmissão |
| `REINICIAR_TELA_NA_SESSAO` | Reinicia o controlador da tela no início de cada sessão |
| `SPI_FREQ_TFT` | Frequência do SPI do display |
| `DISPLAY_ORDEM_BGR` | Ordem de cores do controlador (1 = BGR, 0 = RGB) |
| `DISPLAY_MADCTL` | Orientação do display (0x80 no display atual; 0x20 no ILI9341 original) |
| `DISPLAY_GIRO_180`, `DISPLAY_ESPELHAR`, `DISPLAY_GIRO_SOFTWARE` | Correções de orientação |
| `JANELA_PERFEITO`, `JANELA_BOM` | Janelas de acerto (fração de um tempo) |
| `PORTAIS_PADRAO` | Portais por sessão |
| `GRACA_INICIO_MS`, `BLOQUEIO_REINICIO_MS` | Tempos de início e de pausa entre sessões |
| `POSTURA_TTL_MS` | Duração do aviso de postura sem novos envios |

Os parâmetros do sensor ficam em `emg_musculo.h`: `EMG_FC_PASSA_ALTA`, `EMG_FC_PASSA_BAIXA`, `EMG_FC_ENVELOPE`, `EMG_K_LIGA`, `EMG_K_DESLIGA`, `EMG_MIN_SOLTAR_MS` e `EMG_LATENCIA_MS`.

## Solução de problemas

**O jogo reinicia sozinho ou a tela pisca.** Abra o Monitor Serial (115200). Ao ligar aparece `Motivo do ultimo reinicio: ...`.

- **Queda de tensão (_brownout_):** a alimentação não aguenta o pico de corrente do Wi-Fi somado à tela. Use outro cabo, porta ou fonte (5 V e 2 A) e um capacitor de 470 a 1000 µF entre 5V (VIN) e GND do ESP32.
- **Erro (_panic_ ou _watchdog_):** copie as linhas do Monitor Serial logo antes do reinício.
- Após dois reinícios anormais seguidos, o ESP32 liga só o jogo, sem Wi-Fi, e mostra o motivo no rodapé da tela. Apertar EN ou religar tenta o Wi-Fi de novo.
- `#define ATIVAR_WIFI 0` desliga a rede por completo, para teste.

**A tela congela ou falha por ruído do Wi-Fi (LED e som continuam).**

- Teste com `#define ATIVAR_WIFI 0`. Se a tela ficar perfeita, a causa é alimentação ou ruído do Wi-Fi.
- Coloque um capacitor de 10 a 100 µF entre VCC e GND perto do display e outro de 470 a 1000 µF entre 5V e GND do ESP32.
- Use fios curtos no SPI (SCK 18, MOSI 23, CS 5, DC 2, RST 4) e afaste-os da antena do ESP32.
- Troque `SPI_FREQ_TFT` para `27000000UL`. O ritmo e a medição não mudam, apenas os quadros por segundo.
- `#define REINICIAR_TELA_NA_SESSAO 0` evita a tela branca de cerca de 0,7 s no início de cada sessão.

**Imagem girada, espelhada, repetida ou com faixa de chuvisco (display trocado).** Rode `teste_display/teste_display.ino` para conferir as ligações e o controlador e `teste_sentido/teste_sentido.ino` para achar a orientação. Copie o MADCTL do modo correto para `DISPLAY_MADCTL`. Se o amarelo aparecer azul ou o rosa aparecer roxo, inverta `DISPLAY_ORDEM_BGR`.

**Imagem espremida depois de um reset do display.** Corrigido: o jogo envia a janela completa de colunas e linhas (`janelaTela()`) a cada quadro, porque a biblioteca Adafruit_ILI9341 1.6.x não reenvia a janela quando acha que ela não mudou.

**Sinal sEMG ruidoso ou contrações falsas.** Limpe a pele, confira os eletrodos, use o notebook na bateria e isole os pés do chão; depois recalibre (segurar NIVEL 2 s na tela inicial).

**A aba Treino com IA mostra só as instruções.** O servidor local não está rodando, ou o Chrome bloqueou o acesso a ele. Inicie o servidor, clique em **Verificar agora** e aceite o pedido de acesso a apps e serviços do dispositivo, se aparecer.

**"O Chrome bloqueou a câmera".** Falta a flag do passo 2 do [módulo de postura](#como-executar), ou o endereço digitado nela não é exatamente o usado no navegador (por exemplo, o IP em vez de `fisioritmo.local`). Confira também em _Ajustes do Sistema → Privacidade e Segurança → Câmera_ (macOS) se o Chrome está autorizado.

## Como citar

```
MARTINS, Ryele Gomes. Fisioritmo: sistema embarcado de eletromiografia de superfície,
jogo rítmico e telemonitoramento para reabilitação fisioterapêutica. 2026. Trabalho de
Conclusão de Curso (Bacharelado em Engenharia de Controle e Automação) – Instituto
Federal do Sertão Paraibano, Campus Cajazeiras, Cajazeiras, 2026.
```

## Licença

Este projeto está sob a licença [MIT](LICENSE). O modelo de postura foi treinado com o conjunto público "Posture Keypoints Detection – Photos & Labels" (Kaggle), que tem licença própria.
