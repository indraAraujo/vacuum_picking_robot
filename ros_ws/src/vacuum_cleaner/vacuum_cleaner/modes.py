from enum import Enum


class Mode(str, Enum):
    """Estado geral do robô, publicado em /myRobot/behaviour/mode."""
    CLEANING = "CLEANING"        # limpando (ver CleaningState)
    AUTODOCKING = "AUTODOCKING"  # indo para a base e encaixando
    CHARGING = "CHARGING"        # na base, carregando
    UNDOCKING = "UNDOCKING"      # carga completa: saindo da base e voltando à pose
    LISTENING = "LISTENING"      # ouviu a palavra de ativação: parado, esperando o comando
    NAVIGATING = "NAVIGATING"    # indo a um ponto comandado (fora da limpeza)
    CHARGED = "CHARGED"          # legado: não é mais usado pelo orquestrador
    IDLE = "IDLE"                # ocioso: parado até novas instruções


class CleaningState(str, Enum):
    """Sub-estado da limpeza, publicado em /myRobot/behaviour/cleaning_state."""
    VACUUMING = "VACUUMING"      # aspirando o chão (cleaning_server)
    PICKING = "PICKING"          # pegando a banana vista com a garra (picker)
    DELIVERING = "DELIVERING"    # levando a banana até o cesto (picker)
    RETURNING = "RETURNING"      # voltando para onde viu a banana (Nav2)
    NONE = "NONE"                # fora da limpeza


#: Código de cada modo no sinal inteiro ``<handle do /myRobot>Mode`` que o
#: myrobot_server grava na cena (sim.getInt32Signal(robotHandle..'Mode')).
MODE_CODES = {
    Mode.IDLE: 0,
    Mode.CLEANING: 1,
    Mode.AUTODOCKING: 2,
    Mode.CHARGING: 3,
    Mode.UNDOCKING: 4,
    Mode.CHARGED: 5,
    Mode.LISTENING: 6,
    Mode.NAVIGATING: 7,
}
