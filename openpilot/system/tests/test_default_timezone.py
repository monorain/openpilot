import pytest

from openpilot.system import timezone_helper as tz


class FakeParams(dict):
  def __bool__(self):
    return True  # like the real Params, also while empty

  def put(self, key, value):
    self[key] = value


@pytest.fixture
def installed(monkeypatch):
  zones = []
  monkeypatch.setattr(tz, "install_zone", zones.append)
  return zones


@pytest.mark.parametrize("source", ["", "gps"])
def test_korean_time_until_a_reliable_zone_arrives(installed, source):
  params = FakeParams(TimezoneSource=source, TimezoneName="Etc/GMT-8")
  assert tz.apply_default_timezone(params)
  assert installed == ["Asia/Seoul"]
  assert params == {"TimezoneSource": "default", "TimezoneName": "Asia/Seoul"}
  # Later boots leave it alone.
  assert not tz.apply_default_timezone(params) and len(installed) == 1


@pytest.mark.parametrize("source", ["wifi", "app"])
def test_default_never_replaces_a_known_zone(installed, source):
  params = FakeParams(TimezoneSource=source, TimezoneName="Asia/Tokyo")
  assert not tz.apply_default_timezone(params)
  assert not installed and params["TimezoneName"] == "Asia/Tokyo"


def test_gps_estimate_is_an_hour_off_in_seoul_and_cannot_replace_the_default(installed):
  params = FakeParams()
  assert tz.apply_default_timezone(params)
  estimate = tz.timezone_from_gps(126.98)
  assert estimate == "Etc/GMT-8"
  assert not tz.apply_timezone(estimate, "gps", params)
  assert params["TimezoneName"] == "Asia/Seoul"


@pytest.mark.parametrize("source", ["wifi", "app"])
def test_known_zone_replaces_the_default(installed, source):
  params = FakeParams()
  tz.apply_default_timezone(params)
  assert tz.apply_timezone("Asia/Tokyo", source, params)
  assert params == {"TimezoneSource": source, "TimezoneName": "Asia/Tokyo"}


def test_failed_install_is_retried_next_boot(monkeypatch):
  def fail(name):
    raise OSError(name)
  monkeypatch.setattr(tz, "install_zone", fail)
  params = FakeParams()
  assert not tz.apply_default_timezone(params) and params == {}
