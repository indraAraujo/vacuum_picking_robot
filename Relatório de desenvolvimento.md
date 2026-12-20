# Ordem de desenvolvimento do robô aspirador com garra

Este relatório resume as etapas do projeto na ordem em que foram feitas, de 29/10 a 03/12/2026, com base no histórico do Git. No fim, descreve como o robô navega atualmente.

## Visão geral

| # | Período | Etapa | Commits |
|---|---|---|---|
| 1 | 29/10 a 02/11 | Robô base e esqueleto dos pacotes | `01c6b46`, `e3efa36`, `f3e2a3e` |
| 2 | 04/11 | Cena da casa, servidores do robô e Nav2 | `01f42c4`, `f413330` |
| 3 | 04/11 | Teleoperação | `0319f77` |
| 4 | 04 a 07/11 | Mapeamento parcial com SLAM e lidar | `0902b4d`, `93c7ac1`, `49984fd` |
| 5 | 07/11 | Comandos de voz | `5bf9fce` |
| 6 | 07/11 | Limpeza em faixas e por cômodo | `cb8727c`, `c3cb72f`, `d2c95db`, `78737cc` |
| 7 | 07 a 14/11 | Braço, garra e Kinect | `7b27cf8`, `20314a7`, `807b210`, `7ac4cae` |
| 8 | 14/11 | Mapeamento completo com SLAM e lidar | `c92bf22`, `afbc087` |
| 9 | 24 a 30/11 | Base de carga e autodocking | `6a6b4b0`, `9ae9978`, `3f9decb` |
| 10 | 30/11 | Orquestrador | `e02e9f5` |
| 11 | 02 a 03/12 | Roteiros e ajustes finais | `079fee9`, `1504654` e alterações ainda sem commit |

## Etapas

### 1. Robô base (29/10 a 02/11)

O projeto começou com os pacotes `vacuum_cleaner` e `human_interaction` e uma cena inicial do CoppeliaSim, `roomba style.ttt`. Nela, o modelo do robô foi ajustado, e o controle das rodas, a odometria, o lidar e a primeira configuração do Nav2 foram ligados ao ROS 2. Os parâmetros do SLAM Toolbox já existiam desde o esqueleto.

### 2. Cena da casa e Nav2 (04/11)

A cena inicial deu lugar à cena principal, `scene_house.ttt`, com a casa e o robô base. Entraram também os servidores do robô (comportamento, limpeza e bateria) em uma primeira versão básica. No mesmo dia, a navegação autônoma com o Nav2 foi integrada: planejador global NavFn (Dijkstra) e controlador local DWB.

### 3. Teleoperação (04/11)

O robô passou a poder ser dirigido pelo teclado. O `cmd_vel_mux` dá prioridade ao teclado sobre os comandos autônomos.

### 4. Mapeamento parcial (04 a 07/11)

Os mapas foram feitos com o SLAM Toolbox e o lidar 2D do robô, que vê 180° à frente:

1. **Primeiro mapa (04/11):** o procedimento documentado era dirigir o robô pelo teclado e salvar o mapa.
2. **Mapa parcial definitivo (07/11):** o `house_mapper` passou a levar o robô a cada cômodo pelo Nav2 e a dar uma volta de 360° em cada um.

O resultado cobria sala de jantar, cozinha, sala, lavabo e corredor. Banheiro e quarto ficaram de fora. A partir daí, o robô podia navegar com o mapa salvo, sem refazer o SLAM a cada execução.

### 5. Comandos de voz (07/11)

O reconhecimento de fala em português é feito offline, com o Vosk. O arquivo `rooms.py` define os cômodos, e frases como "vá para a cozinha" viram destinos do Nav2. Esta etapa aconteceu no meio da anterior: a primeira versão da voz veio pouco antes do mapa parcial definitivo.

### 6. Limpeza (07/11)

A limpeza foi feita em quatro passos, todos no mesmo dia:

1. varredura em faixas paralelas (boustrophedon), iniciada também por voz;
2. bananas espalhadas pelo chão como sujeira a aspirar;
3. limpeza de um único cômodo, com paredes virtuais nas bordas;
4. cinco sensores de proximidade no lugar do lidar durante a limpeza.

### 7. Braço, garra e Kinect (07 a 14/11)

Foi criado o pacote `picking_robot`, com a cena `scene_house_arm.ttt`, gerada a partir da cena da casa:

1. o braço e a garra do KUKA youBot entraram no lugar do lidar;
2. o robô passou a recolher bananas e levá-las a um cesto, usando a posição exata lida da simulação;
3. um Kinect foi montado na frente do robô;
4. as posições das bananas passaram a poder ser inferidas pelo Kinect, por segmentação de cor (HSV) e profundidade.

### 8. Mapeamento completo (14/11)

O mapa foi refeito com o SLAM Toolbox e o lidar, na cena do robô base (`scene_house.ttt`), porque o robô com garra não tinha lidar. O `house_mapper` ganhou os dois cômodos que faltavam e mais pontos de observação nos cômodos grandes: 15 paradas em cerca de 20 minutos.

| | Mapa parcial (07/11) | Mapa completo (14/11) |
|---|---|---|
| Cômodos | 5 | 7 |
| Área livre no mapa | 36,6 m² | 60,0 m² |
| Parte conhecida da casa | 50% | 81% |

Os 19% restantes são sobretudo vãos sob móveis e a espessura das paredes. A entrada ficou de fora de propósito, por ser externa e mais baixa que o piso da casa. Em seguida, alguns destinos foram ajustados para ficar longe de obstáculos (`afbc087`).

### 9. Base de carga e autodocking (24 a 30/11)

O robô passou a ir sozinho à base quando a bateria fica abaixo de 40%, carregar e voltar ao ponto onde estava. O docking também pode ser pedido por um botão na cena.

Nesta etapa, a percepção mudou: o laser do robô com garra passou a ser montado a partir de quatro sensores de visão, que juntos cobrem 360°. O SLAM Toolbox passou a ficar sempre ativo, e os sensores de proximidade saíram da cena.

### 10. Orquestrador (30/11)

As partes, até então separadas, foram unidas em uma máquina de estados no `behaviour_server`:

- **Estados:** ocioso, limpando, navegando, ouvindo, indo para a base, carregando e saindo da base.
- **Durante a limpeza:** aspirar, pegar a banana, entregar no cesto e voltar ao ponto em que parou.
- **Fim da limpeza:** o `coverage_tracker` mede a cobertura do chão a partir do mapa completo e encerra a limpeza quando a meta é atingida.

### 11. Roteiros e ajustes finais (02 a 03/12)

Foram escritos os roteiros do vídeo e da apresentação. Ainda sem commit, há a compatibilidade com o ROS 2 Jazzy, mantendo o Humble, e a troca da palavra de ativação de "robô" para "aspirador".

## Linha do tempo resumida

Robô base → cena da casa e Nav2 → teleoperação → **mapa parcial** e voz → limpeza → braço, garra e Kinect → **mapa completo** → autodocking → orquestrador → roteiros e ajustes finais

## Navegação atual

O robô navega com o Nav2. O caminho é planejado com Dijkstra sobre o mapa salvo da casa combinado ao mapa do SLAM, e o DWB desvia de obstáculos a partir de um scan de 360° feito por quatro sensores de visão.

### Do destino aos motores

1. **Destino:** o orquestrador, o `picker` (nó que recolhe as bananas) ou o `autodocking_server` envia um objetivo `NavigateToPose` ao Nav2. Em "vá para a cozinha", as coordenadas vêm de `rooms.py`.
2. **Localização:** a odometria usa a pose exata do CoppeliaSim, e o SLAM Toolbox, em modo de mapeamento, publica a correção `map → odom`.
3. **Mapa:** o costmap global combina o mapa do SLAM (`/map`), o mapa salvo com o cesto (`/house_map`), os obstáculos vistos pelo scan e uma inflação de 0,35 m em volta dos obstáculos.
4. **Caminho global:** o NavFn calcula a rota com Dijkstra.
5. **Controle local:** o DWB segue a rota a até 0,26 m/s, com um costmap de 3 × 3 m em volta do robô, feito só com o scan.
6. **Chegada:** a tolerância é de 10 cm na posição e de cerca de 14° na orientação. Se o robô trava, o Nav2 tenta recuperações, como girar, dar ré ou esperar.
7. **Motores:** no Jazzy, a velocidade passa pelo `velocity_smoother` e pelo `collision_monitor`, que reduz a velocidade quando prevê uma colisão. Em seguida vai para o `cmd_vel_mux`, em que o teclado tem prioridade.

### Quem move o robô em cada situação

| Situação | Responsável |
|---|---|
| Ir a um cômodo por voz | Nav2 |
| Voltar ao ponto da limpeza depois de entregar a banana | Nav2 |
| Aspirar o chão | `cleaning_server`, em faixas paralelas, com sensores virtuais calculados no mapa salvo |
| Pegar a banana e entregar no cesto | Nav2 até perto; controle próprio para encostar |
| Ir à base de carga | Nav2 até 0,6 m da base; controle próprio para alinhar pelo feixe, girar e encaixar de ré |
| Teleoperação | Teclado |

### Papel do SLAM e do lidar

- **SLAM:** como a odometria é exata e o mapa salvo já entra no planejamento, o SLAM contribui mais para atualizar o mapa do que para localizar o robô. Em um robô real, com erro de odometria, ele seria essencial para a localização.
- **Lidar:** o scan atual é montado a partir da profundidade dos quatro sensores de visão. O lidar 2D foi usado para gerar o mapa salvo e nas etapas anteriores à mudança de percepção.
