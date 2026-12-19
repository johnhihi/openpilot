from unittest import mock

import pytest

from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR, HyundaiFlags
from opendbc.sunnypilot.car.hyundai.escc_canfd import ESCC_CANFD_MSG
from opendbc.sunnypilot.car.hyundai.values import HyundaiFlagsSP, HyundaiSafetyFlagsSP

RADAR_SCC_CAR = CAR.KIA_SORENTO_4TH_GEN


def _fingerprint(beacon_len: int | None = 8, lka_steering: bool = False):
  fingerprint = gen_empty_fingerprint()
  if beacon_len is not None:
    fingerprint[0][ESCC_CANFD_MSG] = beacon_len
  if lka_steering:
    fingerprint[2][0x50] = 16
  return fingerprint


def _get_params(candidate=RADAR_SCC_CAR, fingerprint=None, alpha_long=True):
  if fingerprint is None:
    fingerprint = _fingerprint()
  CP = CarInterface.get_params(candidate, fingerprint, [], alpha_long, False, False)
  CP_SP = CarInterface.get_params_sp(CP, candidate, fingerprint, [], alpha_long, False, False)
  return CP, CP_SP


def _escc_canfd(CP_SP) -> bool:
  return bool(CP_SP.flags & HyundaiFlagsSP.ENHANCED_SCC_CANFD)


class TestEsccCanFdDetection:
  def test_detected(self):
    CP, CP_SP = _get_params()
    assert CP.flags & HyundaiFlags.CANFD_RADAR_SCC
    assert not CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG
    assert _escc_canfd(CP_SP)
    assert CP_SP.safetyParam & HyundaiSafetyFlagsSP.ESCC_CANFD

  def test_no_beacon(self):
    _, CP_SP = _get_params(fingerprint=_fingerprint(beacon_len=None))
    assert not _escc_canfd(CP_SP)
    assert not CP_SP.safetyParam & HyundaiSafetyFlagsSP.ESCC_CANFD

  @pytest.mark.parametrize("beacon_len", [0, 7, 16, 32])
  def test_wrong_beacon_length(self, beacon_len):
    _, CP_SP = _get_params(fingerprint=_fingerprint(beacon_len=beacon_len))
    assert not _escc_canfd(CP_SP)

  def test_lka_steering(self):
    CP, CP_SP = _get_params(fingerprint=_fingerprint(lka_steering=True))
    assert CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG
    assert not _escc_canfd(CP_SP)

  def test_camera_scc(self):
    CP, CP_SP = _get_params(candidate=CAR.HYUNDAI_IONIQ_5)
    assert not CP.flags & HyundaiFlags.CANFD_RADAR_SCC
    assert not _escc_canfd(CP_SP)

  def test_non_canfd(self):
    CP, CP_SP = _get_params(candidate=CAR.HYUNDAI_SONATA)
    assert not CP.flags & HyundaiFlags.CANFD
    assert not _escc_canfd(CP_SP)


class TestEsccCanFdRadarNotDisabled:
  @pytest.mark.parametrize("beacon_len, expect_disable", [(8, False), (None, True)])
  def test_init(self, beacon_len, expect_disable):
    CP, CP_SP = _get_params(fingerprint=_fingerprint(beacon_len=beacon_len))
    assert CP.openpilotLongitudinalControl
    with mock.patch("opendbc.car.hyundai.interface.disable_ecu") as disable_ecu:
      CarInterface.init(CP, CP_SP, mock.Mock(), mock.Mock())
    radar_disables = [c for c in disable_ecu.call_args_list if c.kwargs.get("addr") == 0x7d0]
    assert bool(radar_disables) == expect_disable

  @pytest.mark.parametrize("beacon_len, expect_sent", [(8, False), (None, True)])
  def test_carcontroller(self, beacon_len, expect_sent):
    CP, CP_SP = _get_params(fingerprint=_fingerprint(beacon_len=beacon_len))
    CI = CarInterface(CP, CP_SP)
    CC = structs.CarControl().as_reader()
    CC_SP = structs.CarControlSP()
    sent = set()
    for _ in range(200):
      CI.update([])
      _, can_sends = CI.apply(CC, CC_SP, 0)
      sent |= {addr for addr, _, _ in can_sends}
    assert 0x1a0 in sent  # openpilot's own SCC_CONTROL is always sent
    assert (0x160 in sent) == expect_sent  # ADRV_0x160
    assert (0x7d0 in sent) == expect_sent  # radar tester present
