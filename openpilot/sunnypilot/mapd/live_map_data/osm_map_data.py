"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import json
import platform
import time

from openpilot.common.constants import CV
from openpilot.common.hardware.hw import Paths
from openpilot.common.params import Params
from openpilot.sunnypilot.mapd.live_map_data import card_map
from openpilot.sunnypilot.mapd.live_map_data.base_map_data import BaseMapData
from openpilot.sunnypilot.mapd.live_map_data.ramp_end import RampEnd
from openpilot.sunnypilot.navd.helpers import Coordinate


POLICY_COMBINED = 4  # speed_limit/common.py Policy.combined


class OsmMapData(BaseMapData):
  def __init__(self):
    super().__init__()
    self.mem_params = Params("/dev/shm/params") if platform.system() != "Darwin" else self.params
    self.ramp_end = RampEnd(f"{Paths.mapd_root()}/offline")
    self.policy = POLICY_COMBINED

  def update_location(self) -> None:
    self.policy = int(self.params.get("SpeedLimitPolicy", return_default=True) or 0)
    location = self.sm['gpsLocationSP']
    # the SubMaster keeps the last message after the fuser stops: only a live, valid one is a current position
    self.localizer_valid = self.sm.alive['gpsLocationSP'] and self.sm.valid['gpsLocationSP'] and location.hasFix

    if self.localizer_valid:
      self.last_bearing = location.bearingDeg
      self.last_position = Coordinate(location.latitude, location.longitude)

    if self.last_position is None:
      return

    params = {
      "latitude": self.last_position.latitude,
      "longitude": self.last_position.longitude,
    }

    if self.last_bearing is not None:
      params['bearing'] = self.last_bearing

    # mapd reads its position from the memory params as JSON, so write it for the mapd binary.
    # LastGPSPosition is registered as BYTES (ubloxd owns the persistent copy for pigeond),
    # so the JSON payload has to be encoded here.
    self.mem_params.put("LastGPSPosition", json.dumps(params).encode(), block=True)

  def _mapd_speed_limit(self) -> float:
    return float(self.mem_params.get("MapSpeedLimit") or 0.0)

  def get_current_speed_limit(self) -> float:
    """the card's limit (card_map.py, at most 1.6 s old) when it has one, else mapd's. Under the Combined policy a service
    road's value is not used: there the map outranks the car's sign, and a parking-lot or driveway link next to the road
    gave 15 mph or less where the car showed 25+ on 257 replayed points (2026-12-10); car first (policy 2) never let them out"""
    card = card_map.SHARED_LIMIT.get(time.monotonic())
    if card is not None:
      mph, service = card
      if mph > 0. and not (service and self.policy == POLICY_COMBINED):
        # a parking lot (5 mph): no limit, not mapd's (often the road beside the lot); replayed 2026-12-10 on all drives
        return mph * CV.MPH_TO_MS if mph >= card_map.LIMIT_MIN_MPH else 0.
    return self._mapd_speed_limit()

  def get_current_road_name(self) -> str:
    return str(self.mem_params.get("RoadName") or "")

  def get_next_speed_limit_and_distance(self) -> tuple[float, float]:
    # the card's limit ahead when it answered (card_map.SharedAhead; (0, 0) = none ahead, the card's answer too), else mapd's
    card = card_map.SHARED_AHEAD.get(time.monotonic())
    if card is not None:
      return card[0] * CV.MPH_TO_MS, card[1]
    next_speed_limit_section_str = self.mem_params.get("NextMapSpeedLimit")
    next_speed_limit_section = next_speed_limit_section_str if next_speed_limit_section_str else {}
    next_speed_limit = next_speed_limit_section.get('speedlimit', 0.0)
    next_speed_limit_latitude = next_speed_limit_section.get('latitude')
    next_speed_limit_longitude = next_speed_limit_section.get('longitude')
    next_speed_limit_distance = 0.0

    if next_speed_limit_latitude and next_speed_limit_longitude:
      next_speed_limit_coordinates = Coordinate(next_speed_limit_latitude, next_speed_limit_longitude)
      next_speed_limit_distance = (self.last_position or Coordinate(0, 0)).distance_to(next_speed_limit_coordinates)

    # mapd gives no limit ahead on a freeway ramp that joins its road mid-way or ends in an untagged piece: the limit of
    # the road the ramp joins (ramp_end.py). Only when mapd gives none, so every limit ahead mapd gives is unchanged
    if not next_speed_limit > 0. and self.localizer_valid and self.last_position is not None:
      next_speed_limit, next_speed_limit_distance = self.ramp_end.update(
        self.last_position.latitude, self.last_position.longitude, self.last_bearing,
        self._mapd_speed_limit(), self.get_current_road_name())  # mapd's own: ramp_end compares it with the OSM ramp's tag

    return next_speed_limit, next_speed_limit_distance
