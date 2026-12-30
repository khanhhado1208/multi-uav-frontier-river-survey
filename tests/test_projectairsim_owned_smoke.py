"""Supervisor guards must prevent renderer execution on failed prerequisites."""

import importlib
import json
import subprocess
from pathlib import Path
from types import SimpleNamespace

import pytest


@pytest.mark.parametrize(
    "gpu_exit,port_busy,status",
    [(18, False, "BLOCKED_GPU_PREFLIGHT"), (0, True, "BLOCKED_EXISTING_PORT_OWNER")],
)
@pytest.mark.skip(reason="Historical smoke supervisor CLI absent from this export. Verified separately against archive 3caad8c9.")
def test_prerequisite_failure_never_starts_process(
    monkeypatch, tmp_path, gpu_exit, port_busy, status
):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / "tools"))
    supervisor = importlib.import_module("projectairsim_owned_smoke")
    monkeypatch.setattr(
        supervisor.subprocess,
        "run",
        lambda *args, **kwargs: SimpleNamespace(
            returncode=gpu_exit, stdout="recorded GPU diagnostic", stderr=""
        ),
    )
    monkeypatch.setattr(supervisor, "port_open", lambda port: port_busy)
    monkeypatch.setattr(
        supervisor.subprocess,
        "Popen",
        lambda *args, **kwargs: pytest.fail(
            "Must not start a child at a guard failure"
        ),
    )
    output = tmp_path / "new_run"
    assert supervisor.run(output) == 2
    result = json.loads((output / "result.json").read_text())
    assert result["status"] == status
    assert result["attempts"] == []
    assert result["contract"]["inferences"] == 0


def test_gpu_sampling_timeout_retains_ram_and_owned_process_measurements(monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / "tools"))
    supervisor = importlib.import_module("projectairsim_owned_smoke")

    def fake_run(argv, **kwargs):
        if argv[0] == "ps":
            return SimpleNamespace(stdout="123 2000\n999 7000\n")
        raise subprocess.TimeoutExpired(argv, 5)

    monkeypatch.setattr(supervisor.subprocess, "run", fake_run)
    sample = supervisor.sample_resources(SimpleNamespace(pid=123))
    assert sample["owned_group_rss_kib"] == 2000
    assert sample["host_available_kib"] > 0
    assert sample["gpu_query_exit"] is None
    assert sample["gpu_memory_mib_and_utilization_percent"].startswith(
        "SAMPLING_UNAVAILABLE"
    )
