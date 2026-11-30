from enum import Enum

class Mode(str, Enum):
    CLEANING = "CLEANING"
    AUTODOCKING = "AUTODOCKING"  
    CHARGING = "CHARGING"
    UNDOCKING = "UNDOCKING"      
    CHARGED = "CHARGED"
    IDLE = "IDLE"  # safe default
