"""Shared ``SimulationApp`` launch config. Pure: builds the dict, does not start Kit."""

from __future__ import annotations

from pipeline.config import Settings


def app_config(settings: Settings, *, headless: bool = True) -> dict[str, object]:
    """Launch config for ``isaacsim.SimulationApp``.

    The Kit HTTP service (pulled in by e.g. ``omni.kit.converter.cad``) is moved off its
    default port and bound to localhost only; see ``KIT_HTTP_PORT`` in ``.env.example``.
    """
    return {
        "headless": headless,
        "extra_args": [
            f"--/exts/omni.services.transport.server.http/port={settings.kit_http_port}",
            "--/exts/omni.services.transport.server.http/host=127.0.0.1",
        ],
    }
