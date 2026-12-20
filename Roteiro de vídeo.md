O que precisa ser mostrado:

Modelo do robô
Pacote ros2
Cobertura da área total da casa como limpeza
Coletar bananas com garra e levar até cesto
autodocking
docking por botão
teleoperação
comando de voz
mapa com comodos identificados
próximos passos
comandos de voz por LLM
conversa por LLM
mapear com slam

Como mostrar:
Título do trabalho: Aspirador de Pó Robótico Autônomo com Garra

(MOSTRAR ROBÔ EM 3D DANDO UMA VOLTA COMPLETA NELE LENTAMENTE) O robô apresenta uma base um pouco mais larga, com duas rodas comum dianteiras e uma roda castor traseira. A ele estão acoplados um bumper para detectar o gatilho de carregamento da base, uma câmera RGB-D kinect e uma garra Kuka

(MOSTRAR O EXPLORADOR DE ARQUIVOS NO PACOTE ROS) O seu controlador foi feito a partir de três pacotes ROS2 principais, o de limpeza, o de agarrar e o de interação com o humano, sendo orquestrado por um servidor principal em que determina qual estado atual o robô deve estar

(MOSTRAR ROBÔ ANDANDO EM MODO DE LIMPEZA, A MINI JANELA DO SIMULADOR MOSTRANDO O ESTADO ATUAL E UMA JANELA DE CANTO DO RVIZ2 COM A DETECÇÃO DA CÂMERA) Ao entrar em modo limpeza, o robô percorre pela casa cobrindo o máximo de área possível com base no algoritmo de varredura em faixas paralelas, o boustrophedon: ele anda reto até a primeira parede, gira até ficar paralelo a ela e segue fazendo faixas lado a lado, cada uma afastada da anterior por um diâmetro do robô, com a curva em U na virada. Caso a câmera detecte uma banana considerada um lixo, ele entra no sub-estado de agarrar a banana e levar até o cesto.

(MOSTRAR A JANELA DO RVIZ2 EM TELA CHEIA COM A IMAGEM DA CÂMERA E OS MARCADORES DAS BANANAS NO MAPA) A detecção não usa rede neural: as bananas são achadas por segmentação de cor no espaço HSV com o OpenCV, e a profundidade do Kinect projeta cada borrão amarelo para uma posição no mapa. Como a banana é um arco, o ponto de pega não é o centro da caixa que a envolve, e sim o meio do eixo médio dela, que é o que a garra procura. O robô guarda no mapa todas as bananas que já viu, então ele não esquece uma que saiu do campo de visão.

(MOSTRAR O CICLO COMPLETO DE COLETA: O ROBÔ PARA, O BRAÇO DESCE, FECHA A GARRA, VAI ATÉ O CESTO, SOLTA E VOLTA) Ao ver uma banana, o orquestrador grava a pose em que o robô estava e passa pelos sub-estados de pegar, entregar e retornar: o braço desce sobre o eixo da banana e fecha a garra, o robô leva a banana até o cesto e a solta, e o Nav2 o traz de volta exatamente para a pose gravada, onde a varredura continua de onde parou. Enquanto a garra está trabalhando nada interrompe o robô: nem bateria baixa, nem comando de voz.

(MOSTRAR A BARRA OU O NÚMERO DE COBERTURA SUBINDO ATÉ A META E O ROBÔ PARANDO) A limpeza não termina por tempo: um nó de cobertura mede quanto do chão alcançável o robô já passou por cima, descontando o que está debaixo dos móveis e rente às paredes, onde ele não chega. Quando essa fração passa da meta, o orquestrador encerra a limpeza e o robô fica ocioso onde terminou.

(MOSTRAR ROBO EM MODO LIMPEZA, A MINI JANELA DO SIMULADOR COM O NIVEL DA BATERIA E ESTADO ATUAL) Se enquanto estiver limpando o orquestrador identificar que a bateria está abaixo de 40%, o robô entra em modo de autodocking, indo até a base de carregamento definida no mapa e se alinha para que o bumper engatilhe o carregamento na base.

(MOSTRAR ROBO ENTRANDO EM MODO DE AUTODOCKING COM A SELEÇÃO DE DOCKING NA MINI JANELA DO SIMULADOR) Mas o docking para carregamento também pode ser ativado através do botão manual.

(MOSTRAR A BATERIA ENCHENDO NA BASE E DEPOIS O ROBÔ SAINDO DE RÉ E VOLTANDO AO PONTO ONDE ESTAVA LIMPANDO) Terminada a carga, o robô entra em modo de undocking: ele sai da base, volta para a pose em que foi interrompido e retoma a atividade que estava fazendo. O ciclo da base é uma interrupção por cima da tarefa, não um cancelamento dela, então uma limpeza atravessada por uma recarga continua do mesmo ponto.

(MOSTRAR O TERMINAL COM A TABELA DE TECLAS E O ROBÔ RESPONDENDO, DEPOIS O BRAÇO SE MEXENDO TECLA POR TECLA) Para testes e para a operação manual, há um modo de teleoperação pelo teclado que controla a base e o braço no mesmo terminal: i e vírgula para frente e ré, j e l para girar, k para parar, os números e as letras para cada junta do braço, espaço para abrir e fechar a garra, e z, x, c e v para as poses prontas de repouso, chão, carregar e alto. O teclado tem prioridade sobre todos os outros comandos: um multiplexador de velocidade garante que, enquanto você está dirigindo, nem o Nav2 nem a limpeza mexem no robô.

(MOSTRAR O TERMINAL COM A TRANSCRIÇÃO APARECENDO ENQUANTO SE FALA, E O ROBÔ PARANDO AO OUVIR "ROBÔ") A interação com o humano é por voz, com reconhecimento offline em português pelo Vosk, sem nenhuma chamada à internet. O robô transcreve tudo o que ouve, mas só age depois da palavra de ativação: ao ouvir "robô" ele entra em modo de escuta, para onde está e espera o comando. Se o comando não vier, ele retoma sozinho o que estava fazendo.

(MOSTRAR UMA SEQUÊNCIA DE COMANDOS FALADOS, UM APÓS O OUTRO, COM O ESTADO MUDANDO NA MINI JANELA) Os comandos cobrem a operação inteira: "vá para a cozinha" manda o robô a um cômodo pelo Nav2, "limpar tudo" começa a limpeza da casa, "limpar aqui" limpa só o cômodo onde ele está, "limpar a sala" leva o robô até a sala e varre só ela, "voltar para a base" força o docking, "pausar" e "continuar" interrompem e retomam sem perder a fila, "parar" cancela tudo, e "como está" faz o robô dizer onde está, para onde vai e quanto falta. Um deslocamento comandado por voz também é uma interrupção: ao chegar e terminar, o robô volta ao ponto de antes do comando e retoma a tarefa anterior.

(MOSTRAR O MAPA NO RVIZ2 COM OS RETÂNGULOS DOS CÔMODOS DESENHADOS E O NOME DE CADA UM) Tudo isso depende do mapa da casa, que não é só uma grade de ocupação: cada cômodo é identificado por nome, com um ponto de destino e os retângulos que delimitam a área dele. São sete cômodos: sala de jantar, cozinha, sala, lavabo, corredor, banheiro e quarto. Esses retângulos fazem dois papéis: dizem em que cômodo o robô está, para responder ao "limpar aqui", e viram parede virtual quando se limpa um cômodo só, fechando as portas para a varredura e impedindo o robô de sair dali.

(MOSTRAR O MAPA SALVO E A TABELA DE COBERTURA POR CÔMODO) O mapa foi levantado automaticamente: com o SLAM ligado, o robô visita cada cômodo pelo Nav2 e dá uma volta de 360 graus em cada um, porque o lidar só vê 180 graus à frente. Nos cômodos grandes ele para em mais de um ponto, senão a cama ou o sofá escondem tudo o que está atrás deles. O resultado conhece 81% da casa, e o que falta é justamente o que o robô também não limpa: o vão embaixo dos móveis e a espessura das paredes.

(MOSTRAR UM SLIDE COM OS PRÓXIMOS PASSOS EM LISTA) Como próximos passos, três frentes. A primeira é trocar o interpretador de comandos atual, que é baseado em palavras-chave, por um LLM, para que o robô entenda pedidos em linguagem livre, fora das frases previstas, e resolva referências como "limpa o cômodo em que eu estava agora". A segunda é a conversa por LLM, para que o robô não só obedeça, mas explique o que está fazendo e por quê, negocie prioridades e peça esclarecimento quando o pedido for ambíguo. E a terceira é fazer o mapeamento por SLAM de forma exploratória e autônoma: hoje o percurso de mapeamento segue a lista de cômodos que já conhecemos, e a ideia é o robô explorar sozinho uma casa que ele nunca viu, decidindo para onde ir pela fronteira do que ainda não mapeou.

(MOSTRAR O ROBÔ EM MODO DE LIMPEZA DE NOVO, EM PLANO ABERTO, E FECHAR) Obrigado.
