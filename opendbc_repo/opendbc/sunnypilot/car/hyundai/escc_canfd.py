"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from opendbc.car import structs

from opendbc.sunnypilot.car.hyundai.values import HyundaiFlagsSP

# Presence beacon injected on E-CAN by the standalone interceptor panda. Same ID classic
# ESCC uses; it carries no data, only its arrival (8 bytes) is checked in interface.py.
ESCC_CANFD_MSG = 0x2AB


class EnhancedSmartCruiseControlCanFd:
  """
    CAN-FD equivalent of classic-CAN EnhancedSmartCruiseControl (see escc.py), for
    radar-SCC LFA steering platforms.

    On these cars the front radar (UDS 0x7d0) sends both SCC_CONTROL and ADRV_0x160
    (AEB) on E-CAN, so disabling it for openpilot longitudinal also loses stock AEB.
    A standalone interceptor panda (its own firmware, never connected to a host) is
    spliced at the radar's connector and:
      - forwards everything from the radar unmodified, including ADRV_0x160
      - blocks the radar's own SCC_CONTROL, only while openpilot's own SCC_CONTROL is
        seen on the car side (falls back to passthrough when openpilot stops)
      - injects the ESCC_CANFD_MSG beacon for auto-detection

    When enabled, openpilot does not disable the radar and does not send its own
    ADRV_0x160 (see interface.py init(), carcontroller.py and hyundai_canfd.h).

    NOT YET VALIDATED ON REAL HARDWARE: whether the radar keeps computing AEB normally
    when its SCC_CONTROL is dropped instead of being disabled via UDS.
  """

  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP):
    self.CP = CP
    self.CP_SP = CP_SP

  @property
  def enabled(self) -> bool:
    return bool(self.CP_SP.flags & HyundaiFlagsSP.ENHANCED_SCC_CANFD)


class EsccCanFdCarControllerBase:
  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP):
    self.ESCC_CANFD = EnhancedSmartCruiseControlCanFd(CP, CP_SP)
