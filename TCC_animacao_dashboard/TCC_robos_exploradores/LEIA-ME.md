# FisioRitmo · Robôs Exploradores (ESP32 + sensor muscular + dashboard)

Esta versão substitui o jogo Do-Re-Mi pelo **Robôs Exploradores**, com a nova identidade visual e sonora, mantendo o sensor muscular, a gravação das sessões e o dashboard clínico.

## Arquivos (todos na pasta `TCC_robos_exploradores`)

- `TCC_robos_exploradores.ino`: o jogo, a leitura do sensor, o WiFi, a gravação das sessões e o servidor do dashboard.
- `emg_musculo.h`: filtros do sensor muscular (AD8232) e detecção da contração (igual ao anterior, com um contador de contrações a mais).
- `dashboard_html.h`: a página do dashboard compactada (incluída automaticamente no upload).
- `dashboard.html`: código-fonte legível da página. Aberto direto no PC, funciona em modo demonstração com dados simulados.
- `gerar_dashboard_h.py`: regenera o `dashboard_html.h` depois de editar o `dashboard.html` (`python3 gerar_dashboard_h.py`).

## Como gravar

1. Placa **ESP32 Dev Module**. Bibliotecas: Adafruit GFX e Adafruit ILI9341. WiFi, WebServer, ESPmDNS, LittleFS e Preferences já vêm com o pacote ESP32 (compilado e testado no core 2.0.17 e no 3.3.5).
2. *Partition Scheme*: **Default 4MB with spiffs**. O programa usa 72% da área de aplicativo no core 2.x e 87% no core 3.x, então não precisa do "Huge APP". As sessões gravadas pelo jogo anterior continuam na memória e aparecem no histórico.
3. Faça o upload e abra o Monitor Serial em **115200** (antes era 9600). Ele mostra `Dashboard em http://192.168.x.x`. O mesmo endereço aparece no rodapé da tela inicial do jogo, alternando com `FISIORITMO.LOCAL`.
4. No celular ou PC ligado à rede `brisa-Dennis`, abra esse endereço (ou `http://fisioritmo.local`, que funciona no Windows 10+, macOS e iPhone; no Android use o IP).

## Ligações (as mesmas do projeto anterior)

| Item | Pino |
|---|---|
| Display ILI9341 | CS 5 · DC 2 · RST 4 · MOSI 23 · SCK 18 · MISO 19 |
| Sensor muscular (OUTPUT) | IO34 |
| Alto-falante/buzzer | 13 |
| LED do Faísca (amarelo) | 25 (era o LED "Do") |
| LED do Bloco (rosa) | 17 (era o LED "Re") |
| LED do Bip (azul, paciente) | 26 (era o LED "Mi") |
| Botão NIVEL | 27 |
| Botão PLAY (só no modo de teste `ENTRADA_EMG 0`) | 16 |

## Como se joga

- Ao ligar, a tela pede **RELAXE O MÚSCULO** por ~4,5 s (calibração do repouso). Depois aparece **CONTRAIA P/ INICIAR**.
- Em cada ciclo, Faísca e Bloco saltam pelo portal, o Bip avisa (LED azul aceso) e a 4ª nota é o pulo do paciente: ele deve contrair nesse instante. Cada portal é um alvo.
- **Botão NIVEL**: toque curto troca a fase (1 Aquecimento 84 BPM · 2 Progressão 96 · 3 Contratempo 108 · 4 Final 120). Durante o jogo, a troca vale no próximo ciclo.
- **Segurar NIVEL 1,5 s durante o jogo**: encerra e salva a sessão.
- **Segurar NIVEL 2 s na tela inicial**: recalibra o repouso do sensor e reinicia o display (substitui o antigo "apertar velocidade para redesenhar"). Digitar `c` no Monitor Serial também recalibra.
- A sessão termina sozinha após **60 portais** (ajustável no dashboard em *Ajustes > Portais por sessão*; 0 = sem fim) ou pelo botão *Encerrar sessão agora*. Ela é salva com data e hora, e a tela inicial mostra o resultado e "SALVA NO PAINEL".
- Depois do fim há 3 s de pausa e é preciso relaxar e contrair de novo para recomeçar. As contrações dos primeiros 0,8 s depois do início são ignoradas (o sinal do sensor ainda oscila).

## Como cada resposta é registrada

| Na tela | No dashboard | Regra (1 tempo = 60000 ÷ BPM) | Conta como |
|---|---|---|---|
| PERFEITO! | Perfeito (P) | \|Δt\| ≤ 15% de 1 tempo | acerto |
| BOM! | Bom antes (E) / Bom depois (L) | \|Δt\| ≤ 40% de 1 tempo | acerto |
| CEDO! | Cedo (C) | contraiu na vez do Bip, antes da janela | portal perdido |
| TARDE! | Tarde (T) | contraiu depois da janela (até 1 tempo depois) | portal perdido |
| OPS! | Sem contração (M) | nenhuma contração até 1 tempo depois do pulo | portal perdido |
| CEDO! (fora da vez) | Fora do tempo (X) | contraiu antes do aviso do Bip ou depois da vez já resolvida | não é alvo |

- Δt = início da contração (envelope do EMG cruzando o limiar, amostrado a 1 kHz) − instante ideal do pulo. Negativo = antecipou.
- A energia do jogo (+2 Perfeito, +1 Bom) aparece no dashboard como "energia".
- Jitter, decaimento, sustentação, BPM suportado e Índice Composto de Coordenação usam as mesmas fórmulas de antes. As fórmulas do ESP32 e do dashboard foram conferidas uma contra a outra em 300 sessões simuladas e dão o mesmo resultado.
- A latência ao estímulo agora é medida a partir do aviso do Bip (1 tempo antes do pulo nas fases 1 e 2; 1,5 tempo nas fases 3 e 4).

## Uso do processador e da memória (ESP32-WROOM-32D)

- **Núcleo 1**: sensor muscular a 1 kHz (tarefa própria, prioridade mais alta), lógica do ritmo, LEDs e som. O loop roda milhares de vezes por segundo e nunca espera pela tela nem pela rede.
- **Núcleo 0**: desenho da tela e WiFi/dashboard. A animação é calculada pelo relógio da música, então um quadro atrasado pelo WiFi não muda o momento do pulo nem a medição.
- A tela inteira é desenhada num buffer de 8 bits por pixel (76,8 KB), reservado logo no início do `setup()`, antes do WiFi. Cada evento da sessão ocupa 8 bytes (até 1200 eventos).
- Gravar na flash trava os dois núcleos por dezenas de milissegundos. Por isso a sessão só é gravada 1,5 s depois do fim (depois do arpejo final). Ajustes salvos no dashboard durante uma sessão valem na hora, mas só são gravados na flash quando ela termina. Apagar uma sessão no histórico só é permitido com o jogo parado.

## Se a tela piscar / o jogo reiniciar sozinho

Abra o Monitor Serial (115200). Ao ligar aparece `Motivo do ultimo reinicio: ...`.
- **QUEDA DE TENSAO (brownout)**: a fonte/cabo USB não aguenta o pico de corrente do WiFi somado à tela. Use outro cabo/porta USB (de preferência direto no PC ou fonte 5 V 2 A) e coloque um capacitor de 470–1000 µF entre 5V (VIN) e GND do ESP32.
- **ERRO (panic/watchdog)**: copie as linhas do Monitor Serial logo antes do reinício.
- Após 2 reinícios anormais seguidos, o ESP32 liga só o jogo, sem WiFi, e mostra o motivo no rodapé da tela. Apertar EN ou religar tenta o WiFi de novo.
- `#define ATIVAR_WIFI 0` no início do .ino desliga a rede por completo, para testar.

## Tela embaralhada depois de um reset do display (corrigido)

Sintoma: a imagem fica espremida em 3/4 da tela, com listras na parte que sobra, logo depois de `TELA;reset completo` no Monitor Serial. Causa: a biblioteca Adafruit_ILI9341 1.6.x guarda a última janela de colunas enviada e não a reenvia se não mudou. Depois de um reset, o display volta para 240 colunas, mas a biblioteca continuava achando que eram 320. Agora o jogo envia a janela completa (colunas, linhas e escrita) em todo quadro, função `janelaTela()`, e o reset funciona normalmente.

## Se a tela congelar ou falhar por ruído do WiFi (LED e som funcionando)

O que o código já faz:
- Reset completo da tela 3 s depois que o WiFi conecta, no início e no fim de cada sessão e ao segurar NIVEL na tela inicial. O Monitor Serial mostra `TELA;reset completo`.
- A cada 0,5 s, entre um quadro e outro, reenvia formato de cor, orientação, tela ligada e desliga modo parcial, rolagem e inversão de cores. Num display saudável isso não muda nada.

Se ainda falhar:
- Teste com `#define ATIVAR_WIFI 0`. Se a tela ficar perfeita, a causa é a alimentação/ruído do WiFi.
- Coloque um capacitor de 10–100 µF entre VCC e GND perto do display e um de 470–1000 µF entre 5V (VIN) e GND do ESP32. Use cabo USB curto ou fonte 5 V 2 A.
- Encurte os fios do SPI (SCK 18, MOSI 23, CS 5, DC 2, RST 4) e afaste-os da antena do ESP32.
- Troque `SPI_FREQ_TFT` para `27000000UL` (menos quadros por segundo; o ritmo e a medição não mudam).
- `#define REINICIAR_TELA_NA_SESSAO 0` evita a tela branca de ~0,7 s no início de cada sessão.

## Ajustes no início do .ino

`ENTRADA_EMG` (1 = sensor, 0 = botão PLAY), `ATIVAR_WIFI`, `POTENCIA_WIFI`, `SPI_FREQ_TFT`, `JANELA_PERFEITO`, `JANELA_BOM`, `PORTAIS_PADRAO`, `GRACA_INICIO_MS`, `BLOQUEIO_REINICIO_MS`. Os limiares do sensor ficam em `emg_musculo.h` (`EMG_K_LIGA`, `EMG_K_DESLIGA`, `EMG_LATENCIA_MS`).

## API (para exportar dados para outro sistema)

`GET /api/live` estado em tempo real (inclui `vez` = robô cantando, `fase`, `prt`/`pps` = portais feitos/por sessão, `cal` = calibrando) · `GET /api/resumos` uma linha JSON por sessão (sessões novas têm `"jogo":2`, `C`, `T`, `pps`, `jan`) · `GET /api/sessao?id=N` eventos brutos em CSV (`t,r,dt,p,f`; f = fase) · `GET/POST /api/config` · `POST /api/encerrar` · `POST /api/apagar?id=N`
