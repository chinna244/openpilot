from openpilot.common.api import Api


def test_api_constructs_with_dongle_id():
  # navd, athenad and the uploader all build this; a crash here blocks engagement
  assert Api("0123456789abcdef").dongle_id == "0123456789abcdef"
