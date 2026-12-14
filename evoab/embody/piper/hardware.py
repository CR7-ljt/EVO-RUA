"""Client integration spec for physical AgileX Piper hardware episodes."""

from evoab.embody.piper import HARDWARE


def get_integration_spec():
    from evoab.embody.runtime.registration import build_hardware_integration_spec

    return build_hardware_integration_spec(HARDWARE)
