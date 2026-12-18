from pathlib import Path

import pytest

from pipeline.config import (
    DEFAULT_ENV_FILE,
    ENV_KEYS,
    REPO_ROOT,
    ConfigError,
    load_settings,
    parse_env_text,
)

FULL = {
    "ISAAC_SIM_ROOT": "D:/isaac",
    "USD_ROOT": "D:/usd",
    "DATASETS_ROOT": "D:/datasets",
    "MODELS_ROOT": "D:/models",
    "MEDIA_ROOT": "D:/media",
    "PXR_AR_DEFAULT_SEARCH_PATH": "D:/usd",
    "KIT_HTTP_PORT": "8611",
    "MQTT_HOST": "localhost",
    "MQTT_PORT": "1883",
    "OPCUA_ENDPOINT": "opc.tcp://localhost:4840",
}


def test_parse_env_text_handles_comments_quotes_export_and_windows_paths():
    text = "\n".join(
        [
            "# comment",
            "",
            r"A=D:\apps\isaac",
            "export B = two words ",
            'C="quoted # not a comment"',
            "D='single'",
            "E=value # trailing comment",
            "F=",
        ]
    )
    assert parse_env_text(text) == {
        "A": r"D:\apps\isaac",
        "B": "two words",
        "C": "quoted # not a comment",
        "D": "single",
        "E": "value",
        "F": "",
    }


@pytest.mark.parametrize("line", ["NO_EQUALS", "1BAD=x", "=x"])
def test_parse_env_text_rejects_malformed_lines(line):
    with pytest.raises(ConfigError, match="line 1"):
        parse_env_text(line)


def test_load_settings_types():
    s = load_settings(env_file=None, environ=FULL)
    assert s.usd_root == Path("D:/usd")
    assert s.mqtt_port == 1883
    assert s.opcua_endpoint == "opc.tcp://localhost:4840"


def test_environment_overrides_env_file(tmp_path):
    env_file = tmp_path / ".env"
    env_file.write_text("\n".join(f"{k}={v}" for k, v in FULL.items()), encoding="utf-8")
    s = load_settings(env_file=env_file, environ={"MQTT_PORT": "9999"})
    assert s.mqtt_port == 9999
    assert s.media_root == Path("D:/media")


def test_missing_and_bad_values_are_all_reported():
    env = dict(FULL, MQTT_PORT="abc", USD_ROOT="  ")
    del env["MODELS_ROOT"]
    with pytest.raises(ConfigError) as exc:
        load_settings(env_file=None, environ=env)
    msg = str(exc.value)
    assert "MODELS_ROOT is not set" in msg
    assert "USD_ROOT is not set" in msg
    assert "MQTT_PORT='abc' is not an integer" in msg


def test_missing_env_file_is_not_an_error_when_environ_is_complete(tmp_path):
    s = load_settings(env_file=tmp_path / "absent.env", environ=FULL)
    assert s.mqtt_host == "localhost"


def test_require_checks_directories(tmp_path):
    existing = tmp_path / "usd"
    existing.mkdir()
    s = load_settings(env_file=None, environ=dict(FULL, USD_ROOT=str(existing)))
    assert s.require("usd_root") is s
    with pytest.raises(ConfigError, match="MODELS_ROOT=.*directory not found"):
        s.require("usd_root", "models_root")


def test_require_rejects_non_path_settings():
    s = load_settings(env_file=None, environ=FULL)
    with pytest.raises(ConfigError, match="not a path setting"):
        s.require("mqtt_host")


def test_env_example_matches_settings():
    """Every setting has a key in .env.example, and .env.example has no unknown keys."""
    example = parse_env_text((REPO_ROOT / ".env.example").read_text(encoding="utf-8"))
    assert set(example) == set(ENV_KEYS.values())
    assert DEFAULT_ENV_FILE == REPO_ROOT / ".env"
