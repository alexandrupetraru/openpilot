#!/usr/bin/env python3
import time

from openpilot.cereal import custom
from opendbc.car.structs import car
from openpilot.common.gps import get_gps_location_service
from openpilot.common.params import Params
from openpilot.common.realtime import Priority, config_realtime_process
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.lib.ldw import LaneDepartureWarning
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
import openpilot.cereal.messaging as messaging

# A frame that raises is skipped, not the end of plannerd: selfdrived sees a missed plan or two and carries on. Frames
# that keep raising for this long mean the planner's state is bad: plannerd exits and manager starts it afresh
# (RestartingPythonProcess), clearing it. On 2026-12-04 one bad value took plannerd down for the rest of two drives.
MAX_FAILING_S = 1.0
LOG_FAILURE_S = 5.0


def main():
  config_realtime_process(6, Priority.CTRL_LOW)

  cloudlog.info("plannerd is waiting for CarParams")
  params = Params()
  CP = messaging.log_from_bytes(params.get("CarParams", block=True), car.CarParams)
  cloudlog.info("plannerd got CarParams: %s", CP.brand)

  cloudlog.info("plannerd is waiting for CarParamsSP")
  CP_SP = messaging.log_from_bytes(params.get("CarParamsSP", block=True), custom.CarParamsSP)
  cloudlog.info("plannerd got CarParamsSP")

  gps_location_service = get_gps_location_service(params)
  ignore_services = ["liveMapDataSP", "carStateSP", "selfdriveStateSP", gps_location_service, "gpsLocationSP", "modelDataV2SP"]

  ldw = LaneDepartureWarning()
  longitudinal_planner = LongitudinalPlanner(CP, CP_SP)
  pm = messaging.PubMaster(['longitudinalPlan', 'driverAssistance', 'longitudinalPlanSP', 'longitudinalPlanIC'])
  sm = messaging.SubMaster(['carControl', 'carState', 'controlsState', 'radarState', 'modelV2', 'selfdriveState', 'vehicleParameters',
                            'liveMapDataSP', 'carStateSP', 'selfdriveStateSP', gps_location_service, 'gpsLocationSP',
                            'modelDataV2SP'],
                           poll='modelV2', ignore_alive=ignore_services, ignore_avg_freq=ignore_services, ignore_valid=ignore_services)

  failing_since = None
  last_failure_log = -LOG_FAILURE_S
  while True:
    sm.update()
    longitudinal_planner.update_sla_buttons(sm['selfdriveStateSP'].buttonsReleaseToggle)
    if not sm.updated['modelV2']:
      continue
    try:
      longitudinal_planner.update(sm)
      longitudinal_planner.publish(sm, pm)
      failing_since = None
    except Exception:
      now = time.monotonic()
      failing_since = now if failing_since is None else failing_since
      if now - last_failure_log >= LOG_FAILURE_S:
        last_failure_log = now
        cloudlog.exception("plannerd: planning step failed, frame skipped")
      if now - failing_since >= MAX_FAILING_S:
        cloudlog.error(f"plannerd: failing for {now - failing_since:.1f} s, exiting so manager starts it afresh")
        raise

    ldw.update(sm.frame, sm['modelV2'], sm['carState'], sm['carControl'])
    msg = messaging.new_message('driverAssistance')
    msg.valid = sm.all_checks()
    msg.driverAssistance.leftLaneDeparture = ldw.left
    msg.driverAssistance.rightLaneDeparture = ldw.right
    pm.send('driverAssistance', msg)


if __name__ == "__main__":
  main()
