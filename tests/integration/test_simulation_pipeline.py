"""Exercise real MuJoCo on the same six poses presented in the manual."""

import json
from pathlib import Path
from threading import Event
from time import monotonic, sleep
from unittest.mock import Mock

import pytest

from viewpoint import cli
from viewpoint.acquisition.verify_results import verify
from viewpoint.planning import cli as planning
from viewpoint.service import simulation
from viewpoint.simulation import audit_clearance, make_camera_meshes, make_real_board_config, replay

DEMO = Path(__file__).resolve().parents[2] / "docs/sphinx/source/demo.json"


def wait_for_idle(worker, timeout=150):
    deadline = monotonic() + timeout
    while worker.snapshot()["busy"]:
        if not worker.thread.is_alive() or monotonic() > deadline:
            pytest.fail(str(worker.snapshot()))
        sleep(0.02)
    return worker.snapshot()


def test_browser_worker_capture_and_replay(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    worker = simulation.Simulation(DEMO, 8)
    try:
        assert worker.snapshot()["status"] == "Ready"
        assert worker.image("scene").startswith(b"\xff\xd8")
        for action in ("home", "front", "top", "pan", "zoom", "rotate"):
            worker.move_camera(action, 0.1, -0.1)
        for action, dx in [("bad", 0), ("pan", True), ("rotate", 2)]:
            with pytest.raises(ValueError):
                worker.move_camera(action, dx, 0)
        with pytest.raises(ValueError, match="Capture"):
            worker.start("replay")
        with pytest.raises(ValueError, match="Real acquisition"):
            worker.start("capture", real=True)
        with pytest.raises(ValueError, match="No simulation"):
            worker.stop()
        worker.start("capture")
        state = wait_for_idle(worker)
        assert state["status"] == "Capture complete: 6 views", state
        folder = Path(state["result"])
        verify(folder)
        views = json.loads((folder / "views.json").read_text())
        assert len(views) == 6 and state["view"] == views[-1]["id"]
        assert worker.image("camera").startswith(b"\xff\xd8")
        assert views[-1]["id"] in (folder / "report.html").read_text(encoding="utf8")
        worker.start("replay")
        assert wait_for_idle(worker)["status"] == "Replay complete"
        with pytest.raises(ValueError, match="physics"):
            replay.replay(folder, gif=tmp_path / "bad.gif", physics=True)
        assert cli.main(["replay", "--result", str(folder), "--headless", "--physics"]) == 0
        check_invalid_recordings(folder)
        started = Event()

        def interrupt(world, folder, *, poll, **kwargs):
            started.set()
            assert worker.cancel.wait(5)
            poll()

        monkeypatch.setattr(simulation, "run", interrupt)
        worker.start("capture")
        assert started.wait(5)
        with pytest.raises(ValueError, match="already"):
            worker.start("capture")
        worker.stop()
        assert wait_for_idle(worker)["status"] == "Stopped"
        runner = Mock(state={})
        worker.real = runner
        monkeypatch.setattr(simulation, "run", Mock(side_effect=RuntimeError("injected failure")))
        worker.start("capture", real=True)
        assert wait_for_idle(worker)["status"] == "Failed: injected failure"
        runner.source.command.assert_called_once_with("task_stop()")
        assert runner.state["busy"] is False
    finally:
        worker.close()
    assert not worker.thread.is_alive()
    with pytest.raises(ValueError, match="not running"):
        worker.start("capture")


def test_worker_startup_failure(monkeypatch):
    monkeypatch.setattr(simulation, "World", Mock(side_effect=RuntimeError("missing renderer")))
    with pytest.raises(RuntimeError, match="missing renderer"):
        simulation.Simulation(DEMO, 1)


def test_cli_tools(tmp_path, capsys, monkeypatch):
    monkeypatch.chdir(tmp_path)
    assert cli.main(["check"]) == 0
    assert json.loads(capsys.readouterr().out)["home_collision"] is None
    assert cli.main(["frames"]) == 0
    assert "flange" in capsys.readouterr().out.lower()
    assert cli.main(["frames", "--json"]) == 0
    assert "T_BF_m" in capsys.readouterr().out
    assert cli.main(["export-model", "--output", "scene.xml"]) == 0
    assert "<mujoco" in Path("scene.xml").read_text()
    capsys.readouterr()
    planning.main([])
    rows = [json.loads(line) for line in capsys.readouterr().out.splitlines()]
    assert rows and all(r["arrival"]["check"]["accepted"] for r in rows)
    for command in ("gui", "web", "workstation"):
        frontend = Mock(return_value=0)
        monkeypatch.setattr("viewpoint.interfaces.interface", lambda name, app=frontend: app)
        monkeypatch.setattr("viewpoint.robot.desktop.interface", lambda name, app=frontend: app)
        assert cli.main([command]) == 0
        frontend.assert_called_once()


def test_clearance_with_sampled_poses(monkeypatch, capsys):
    collect = audit_clearance.collect_poses
    monkeypatch.setattr(audit_clearance, "collect_poses", lambda w, c, r: collect(w, c, r, per_height=2))
    assert audit_clearance.main(DEMO, trials=2) == 0
    assert "margin" in capsys.readouterr().out


def test_generated_models(tmp_path, monkeypatch):
    monkeypatch.setattr(make_camera_meshes, "OUT", tmp_path)
    make_camera_meshes.main()
    meshes = list(tmp_path.glob("*.obj"))
    assert len(meshes) == 3
    for mesh in meshes:
        assert "\nf " in mesh.read_text()
    board = make_real_board_config
    for key in ("ROOT", "BOARD", "OBJECTS", "OUT"):
        monkeypatch.setattr(board, key, tmp_path if key == "ROOT" else tmp_path / (key + ".json"))
    board.BOARD.write_text(json.dumps({"board_corners_B_mm": [[0, 0, 0]] * 4}))
    board.OBJECTS.write_text('{"objects":[]}')
    with pytest.raises(SystemExit, match="three"):
        board.main()
    obj = {"centre_B_mm": [240, 0, 0], "footprint_mm": [150, 60]}
    board.OBJECTS.write_text(json.dumps({"objects": [obj] * 3}))
    assert board.main() == 0
    scene = json.loads(board.OUT.read_text())["scene"]
    assert len(scene["foods"]) == 3 and not scene["oven"]["enabled"]
    assert scene["foods"][0]["size_m"][0] == 0.12


def check_invalid_recordings(folder):
    path = folder / "views.json"
    original = path.read_text()
    try:
        for field, value, error in [
            ("path_q_rad", [], "collision"),
            ("z_jitter_m", 1, "jitter out of range"),
            ("base_height_above_tray_m", 0, "Inconsistent target"),
            ("height_above_tray_m", 0, "omits jitter"),
            ("execution", {"physics_steps": 0}, "physics steps"),
        ]:
            views = json.loads(original)
            views[0][field] = value
            path.write_text(json.dumps(views))
            with pytest.raises(ValueError, match=error):
                verify(folder)
        path.write_text("[]")
        with pytest.raises(ValueError, match="count mismatch"):
            verify(folder)
    finally:
        path.write_text(original)
