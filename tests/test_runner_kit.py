from pipeline.config import load_settings
from sim.runner.kit import app_config
from tests.test_config import FULL


def test_app_config_moves_http_port_to_localhost():
    cfg = app_config(load_settings(env_file=None, environ=dict(FULL, KIT_HTTP_PORT="9001")))
    assert cfg["headless"] is True
    assert "--/exts/omni.services.transport.server.http/port=9001" in cfg["extra_args"]
    assert "--/exts/omni.services.transport.server.http/host=127.0.0.1" in cfg["extra_args"]


def test_app_config_gui():
    cfg = app_config(load_settings(env_file=None, environ=FULL), headless=False)
    assert cfg["headless"] is False
