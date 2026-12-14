"""AgileX Piper (PiPER / PiPER X) physical hardware backend."""

from evoab.embody.backend import RobotBackend

HARDWARE = RobotBackend("piper", "hardware", "piper", __name__ + ".hardware", True)
BACKENDS = (HARDWARE,)
