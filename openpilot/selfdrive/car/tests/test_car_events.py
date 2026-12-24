from opendbc.car import structs
from opendbc.car.gm.values import CAR
from openpilot.cereal import log
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.car.car_events import CarEvents

EventName = log.OnroadEvent.EventName
NetworkLocation = structs.CarParams.NetworkLocation


class TestCarEvents(OpenpilotTestCase):
  def test_gm_stock_aeb(self):
    # cancels with a stock ASCM. Camera cars only show the alert, like other brands
    for network_location, cancels in ((NetworkLocation.gateway, True), (NetworkLocation.fwdCamera, False)):
      CE = CarEvents(structs.CarParams(brand='gm', carFingerprint=CAR.CHEVROLET_VOLT, networkLocation=network_location))
      for stock_aeb in (True, False):
        events = CE.update(structs.CarState(stockAeb=stock_aeb), structs.CarState(), structs.CarControl()).names
        assert (EventName.stockAeb in events) == stock_aeb
        assert (EventName.pcmDisable in events) == (stock_aeb and cancels)
