"""Project settings loaded from ``.env`` and the process environment.

Works in both Python environments (repo venv and Isaac Sim ``python.bat``), so it has no
third-party dependencies: the ``.env`` parser is a small built-in one.

Precedence: process environment > ``.env`` file. Missing or empty keys and bad values fail
at load time with one error that lists every problem. Directory existence is checked only
where a path is actually needed: ``get_settings().require("usd_root")``.
"""

from __future__ import annotations

import os
from collections.abc import Mapping
from dataclasses import dataclass, fields
from functools import cache
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_ENV_FILE = REPO_ROOT / ".env"


class ConfigError(RuntimeError):
    """Raised when settings are missing, malformed or point at missing directories."""


@dataclass(frozen=True)
class Settings:
    isaac_sim_root: Path
    usd_root: Path
    datasets_root: Path
    models_root: Path
    media_root: Path
    ar_search_path: str
    kit_http_port: int
    mqtt_host: str
    mqtt_port: int
    opcua_endpoint: str

    def require(self, *names: str) -> Settings:
        """Fail loudly unless each named path setting is an existing directory."""
        problems = []
        for name in names:
            value = getattr(self, name, None)
            if not isinstance(value, Path):
                raise ConfigError(f"{name!r} is not a path setting")
            if not value.is_dir():
                problems.append(f"{ENV_KEYS[name]}={value} (directory not found)")
        if problems:
            raise ConfigError("missing directories:\n  " + "\n  ".join(problems))
        return self


# Settings field -> environment variable.
ENV_KEYS: dict[str, str] = {
    "isaac_sim_root": "ISAAC_SIM_ROOT",
    "usd_root": "USD_ROOT",
    "datasets_root": "DATASETS_ROOT",
    "models_root": "MODELS_ROOT",
    "media_root": "MEDIA_ROOT",
    "ar_search_path": "PXR_AR_DEFAULT_SEARCH_PATH",
    "kit_http_port": "KIT_HTTP_PORT",
    "mqtt_host": "MQTT_HOST",
    "mqtt_port": "MQTT_PORT",
    "opcua_endpoint": "OPCUA_ENDPOINT",
}


def parse_env_text(text: str) -> dict[str, str]:
    """Parse ``KEY=VALUE`` lines. Supports ``#`` comments, blank lines, ``export KEY=...``
    and matching single or double quotes around the value. Backslashes stay literal, so
    Windows paths need no escaping."""
    result: dict[str, str] = {}
    for lineno, raw in enumerate(text.splitlines(), start=1):
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        if line.startswith("export "):
            line = line[len("export ") :].lstrip()
        key, sep, value = line.partition("=")
        key, value = key.strip(), value.strip()
        if not sep or not key.isidentifier():
            raise ConfigError(f".env line {lineno}: expected KEY=VALUE, got {raw!r}")
        if len(value) >= 2 and value[0] == value[-1] and value[0] in "\"'":
            value = value[1:-1]
        elif " #" in value:
            value = value.split(" #", 1)[0].rstrip()
        result[key] = value
    return result


def load_settings(
    env_file: Path | None = DEFAULT_ENV_FILE,
    environ: Mapping[str, str] | None = None,
) -> Settings:
    """Build settings from ``env_file`` (optional) overlaid with ``environ``."""
    values: dict[str, str] = {}
    if env_file is not None and env_file.is_file():
        values.update(parse_env_text(env_file.read_text(encoding="utf-8")))
    values.update(os.environ if environ is None else environ)

    problems: list[str] = []
    kwargs: dict[str, object] = {}
    for f in fields(Settings):
        key = ENV_KEYS[f.name]
        raw = values.get(key, "").strip()
        if not raw:
            problems.append(f"{key} is not set")
            continue
        if f.type == "Path":
            kwargs[f.name] = Path(raw)
        elif f.type == "int":
            try:
                kwargs[f.name] = int(raw)
            except ValueError:
                problems.append(f"{key}={raw!r} is not an integer")
        else:
            kwargs[f.name] = raw
    if problems:
        hint = f"(see .env.example; looked in {env_file})" if env_file else ""
        raise ConfigError("bad settings " + hint + ":\n  " + "\n  ".join(problems))
    return Settings(**kwargs)  # type: ignore[arg-type]


@cache
def get_settings() -> Settings:
    """Settings for this process, loaded once from the repo ``.env``."""
    return load_settings()
