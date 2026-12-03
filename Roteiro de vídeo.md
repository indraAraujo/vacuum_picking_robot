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
(MOSTRAR ROBÔ ANDANDO EM MODO DE LIMPEZA, A MINI JANELA DO SIMULADOR MOSTRANDO O ESTADO ATUAL E UMA JANELA DE CANTO DO RVIZ2 COM A DETECÇÃO DO YOLO) Ao entrar em modo limpeza, o robô percorre pela casa cobrindo o máximo de área possível com base no algoritmo XXXXXX. Caso o Yolo conectado ao kinect detecte uma banana considerado um lixo, ele entra no sub-estado de agarrar a banana e levar até o cesto.
(MOSTRAR ROBO EM MODO LIMPEZA, A MINI JANELA DO SIMULADOR COM O NIVEL DA BATERIA E ESTADO ATUAL) Se enquanto estiver limpando o orquestrador identificar que a bateria está abaixo de 40%, o robô entra em modo de autodocking, indo até a base de carregamento definida no mapa e se alinha para que o bumper engatilhe o carregamento na base.
(MOSTRAR ROBO ENTRANDO EM MODO DE AUTODOCKING COM A SELEÇÃO DE DOCKING NA MINI JANELA DO SIMULADOR) Mas o docking para carregamento também pode ser ativado através do botão manual.
