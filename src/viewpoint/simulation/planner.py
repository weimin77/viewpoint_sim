from __future__ import annotations

import json
import time
from collections import Counter
from dataclasses import dataclass
from datetime import UTC, datetime
from pathlib import Path
from typing import TYPE_CHECKING

import numpy as np
from PIL import Image

from viewpoint.acquisition.capture import inspect_capture, save_capture
from viewpoint.acquisition.comparison import compare_heights
from viewpoint.acquisition.report import make_report
from viewpoint.acquisition.run_statistics import build_summary, height_row, view_ids_ranked_by_ratio
from viewpoint.core.geometry import inv, pose_error_between
from viewpoint.planning.diversity import duplicate_reason
from viewpoint.planning.pose_generation import candidate_pose
from viewpoint.simulation.feasibility import check as feasibility_check
from viewpoint.simulation.motion import plan

if TYPE_CHECKING:
    from collections.abc import Callable, Sequence
    from typing import TextIO

    from numpy.random import Generator

    from viewpoint.core.types import FloatArray, ImageArray, Record
    from viewpoint.simulation.world import World


@dataclass
class ViewPlan:
    q_target_rad: FloatArray
    path_q_rad: list[list[float]]
    ik: Record


def plan_view(
    world: World,
    q_start: FloatArray,
    T_BC_target: FloatArray,
    height_index: int,
    ik_rng: Generator,
    path_rng: Generator,
    *,
    height_axes: Sequence[FloatArray] = (),
    all_axes: Sequence[FloatArray] = (),
    preview: Callable[[FloatArray], tuple[str | None, Record]] | None = None,
) -> tuple[ViewPlan | None, str | None, Record]:
    """Plan from measured or simulated joint angles in model order (radians).

    Returns (ViewPlan or None, rejection reason or None, diagnostic fields).
    The offline model's state may change during collision and preview queries.
    An optional simulation preview returns (reason, diagnostics) for a pose
    that passed geometry and path checks. Planning never executes a path.
    """
    cfg = world.cfg
    q_start = np.asarray(q_start, dtype=np.float64)
    if q_start.shape != world.kin.lower.shape or not np.isfinite(q_start).all():
        raise ValueError("Expected finite starting joint angles in model order")
    T_BC_target = np.asarray(T_BC_target, dtype=np.float64)
    if T_BC_target.shape != (4, 4) or not np.isfinite(T_BC_target).all():
        raise ValueError("Expected a finite 4x4 target camera pose")
    if not 0 <= height_index < len(cfg["sampling"]["heights_above_tray_m"]):
        raise ValueError("Height index is outside the configured sampling layers")

    collision = world.collision(q_start)
    if collision:
        return None, "invalid_start", {"collision_detail": collision}

    _, reason = feasibility_check(cfg, T_BC_target, height_index)
    if reason is None:
        reason = duplicate_reason(cfg, T_BC_target[:3, 2], height_axes, all_axes)
    if reason is not None:
        return None, reason, {}

    diagnostics = {}
    reason = "ik_or_singularity"
    solutions = world.kin.solve(T_BC_target @ inv(world.mount), q_start, ik_rng, cfg["robot"])
    for q_goal, ik in solutions:
        collision = world.collision(q_goal)
        if collision:
            reason = collision.split(":")[0]
            diagnostics["collision_detail"] = collision
            continue
        path = plan(world, q_start, q_goal, path_rng)
        if path is None:
            reason = "path_not_found"
            continue

        world.set_q(q_goal)
        T_BC_predicted = world.camera_pose()
        _, geo_error = feasibility_check(cfg, T_BC_predicted, height_index)
        if geo_error:
            reason = "actual_" + geo_error
            continue
        reason = duplicate_reason(cfg, T_BC_predicted[:3, 2], height_axes, all_axes)
        if reason is not None:
            continue
        if preview is not None:
            reason, preview_details = preview(T_BC_predicted)
            diagnostics.update(preview_details)
            if reason is not None:
                continue
        return ViewPlan(q_goal, path, ik), None, diagnostics
    return None, reason, diagnostics


def execute_path(world: World, path: list[list[float]]) -> Record:
    return world.execute(path)


def _preview_capture(world: World, pose: FloatArray) -> tuple[str | None, Record]:
    capture = inspect_capture(world, pose)
    failures = capture["failures"]
    if failures:
        return failures[0], {"capture_failures": failures, "quality": capture["metrics"]}
    return None, {}


def _write_candidate(log: TextIO, state: Record) -> None:
    log.write(json.dumps(state, ensure_ascii=False) + "\n")
    log.flush()


def run(
    world: World,
    output: str | Path,
    *,
    poll: Callable[[], None] | None = None,
    on_capture: Callable[[Record, ImageArray], None] | None = None,
    after_view: Callable[[Record, World], object] | None = None,
) -> Record:
    """Plan views in layers. ``after_view(record, world)`` runs as soon as one
    view is accepted, so a real robot can execute it before planning continues."""
    output = Path(output)
    if output.exists() and any(output.iterdir()):
        raise FileExistsError(f"Output directory is not empty: {output}. Choose a new --output.")
    output.mkdir(parents=True, exist_ok=True)
    cfg, s = world.cfg, world.cfg["sampling"]
    (output / "config.json").write_text(json.dumps(cfg, indent=2, ensure_ascii=False), encoding="utf-8")
    # Independent streams keep XY draws unchanged if IK or RRT consumes more randomness.
    seeds = np.random.SeedSequence(cfg["seed"]).spawn(4)
    sample_rng, ik_rng, path_rng, jitter_rng = [np.random.default_rng(k) for k in seeds]
    start_time = time.monotonic()
    current = np.array(cfg["robot"]["home_q_rad"], dtype=np.float64)
    initial_collision = world.collision(current)
    if initial_collision:
        raise ValueError("Home configuration is invalid: " + initial_collision)
    accepted: list[Record] = []
    all_axes: list[FloatArray] = []
    heights: list[Record] = []
    with (output / "candidates.jsonl").open("w", encoding="utf-8") as log:
        for height_index, h in enumerate(s["heights_above_tray_m"]):
            failures: Counter[str] = Counter()
            count, attempts = 0, 0
            axes: list[FloatArray] = []
            while count < s["target_per_height"] and attempts < s["max_attempts_per_height"]:
                if poll is not None:
                    poll()
                attempts += 1
                candidate_id = f"h{height_index:02d}_c{attempts:04d}"
                # Steps 1-2 live in pose_generation: planar sample + height +
                # jitter, then Look-at at the ROI centre. Same draw order as
                # before, so existing seeds still reproduce. candidate_pose
                # returns the BASE height; the achieved height adds the jitter.
                eye, target, base_height, jitter = candidate_pose(cfg, height_index, sample_rng, jitter_rng)
                eye = eye.tolist()
                actual_height = base_height + jitter
                state = dict(
                    id=candidate_id,
                    base_height_above_tray_m=h,
                    height_above_tray_m=actual_height,
                    z_jitter_m=jitter,
                    eye_B_m=eye,
                )
                view_plan, reason, diagnostics = plan_view(
                    world,
                    current,
                    target,
                    height_index,
                    ik_rng,
                    path_rng,
                    height_axes=axes,
                    all_axes=all_axes,
                    preview=lambda pose: _preview_capture(world, pose),
                )
                state.update(diagnostics)
                # Planning queries use the same MuJoCo model as simulation execution.
                world.set_q(current)
                if reason is not None:
                    failures[reason] += 1
                    state.update(accepted=False, reason=reason)
                else:
                    if view_plan is None:
                        raise RuntimeError("No plan or rejection reason")
                    path = view_plan.path_q_rad
                    failure_reason = "execution_failed"
                    try:
                        execution = execute_path(world, path)
                        failure_reason = "arrival_check_failed"
                        actual = world.camera_pose()
                        pe, re = pose_error_between(actual, target)
                        if (
                            pe > cfg["robot"]["ik_position_tolerance_m"]
                            or re > cfg["robot"]["ik_rotation_tolerance_deg"]
                        ):
                            failure_reason = "arrived_pose_out_of_tolerance"
                            state.update(
                                camera_position_error_m=pe,
                                camera_rotation_error_deg=re,
                                T_BC_actual=actual.tolist(),
                                execution=execution,
                            )
                            raise RuntimeError("Arrived camera pose exceeds tolerance")
                    except Exception as error:
                        state.update(
                            accepted=False,
                            reason=failure_reason,
                            error=str(error),
                            q_start_rad=path[0],
                            q_end_rad=world.q.tolist(),
                            q_target_rad=view_plan.q_target_rad.tolist(),
                            path_q_rad=path,
                            T_BC_target=target.tolist(),
                        )
                        _write_candidate(log, state)
                        raise
                    world.draw_view(actual)
                    geometry, arrived_geometry_error = feasibility_check(cfg, actual, height_index)
                    capture = inspect_capture(world, actual)
                    if arrived_geometry_error or capture["failures"]:
                        reason = "arrived_" + (arrived_geometry_error or capture["failures"][0])
                        failures[reason] += 1
                        state.update(
                            accepted=False,
                            reason=reason,
                            moved=True,
                            q_start_rad=path[0],
                            q_end_rad=world.q.tolist(),
                            path_q_rad=path,
                        )
                        current = world.q.copy()
                        _write_candidate(log, state)
                        continue
                    record = dict(
                        id=candidate_id,
                        height_index=height_index,
                        base_height_above_tray_m=h,
                        height_above_tray_m=actual_height,
                        z_jitter_m=jitter,
                        capture_mode="mujoco_" + cfg["motion"]["execution_mode"] + "_ideal_rgbd",
                        engine="mujoco",
                        robot_model=cfg["robot"]["model"],
                        execution=execution,
                        seed=cfg["seed"],
                        T_BC_target=target.tolist(),
                        T_BC_actual=actual.tolist(),
                        T_BF_target=(target @ inv(world.mount)).tolist(),
                        T_BF_actual=world.flange_pose().tolist(),
                        T_FC=world.mount.tolist(),
                        q_actual_rad=world.q.tolist(),
                        q_target_rad=view_plan.q_target_rad.tolist(),
                        path_q_rad=path,
                        camera_position_error_m=pe,
                        camera_rotation_error_deg=re,
                        ik=view_plan.ik,
                        stages=[
                            "SAMPLE",
                            "GEOMETRY",
                            "IK",
                            "COLLISION",
                            "PATH",
                            "ARRIVE",
                            "CAPTURE",
                            "QUALITY",
                            "SAVE",
                        ],
                    )
                    folder = output / candidate_id
                    if geometry is None:
                        raise RuntimeError("Missing accepted pose geometry")
                    record = save_capture(folder, capture, record, geometry, cfg)
                    Image.fromarray(world.overview()).save(folder / "overview.png")
                    accepted.append(record)
                    count += 1
                    current = world.q.copy()
                    axes.append(actual[:3, 2].copy())
                    all_axes.append(actual[:3, 2].copy())
                    state.update(
                        accepted=True, reason="accepted", folder=candidate_id, tray_ratio=geometry["tray_ratio_raw"]
                    )
                    print(
                        f"Height {h:.3f} m: accepted {count}/{s['target_per_height']} after {attempts} attempts",
                        flush=True,
                    )
                _write_candidate(log, state)
                if state["accepted"] and on_capture is not None:
                    on_capture(record, capture["rgb"])
                if state["accepted"] and after_view is not None:
                    after_view(record, world)
            heights.append(height_row(h, count, s["target_per_height"], attempts, failures))
            print(f"Height {h:.3f} m finished: {count}/{s['target_per_height']}; rejected {dict(failures)}", flush=True)
    summary = build_summary(
        cfg, heights, accepted, all_axes, time.monotonic() - start_time, datetime.now(UTC).isoformat()
    )
    summary["view_ids_ranked_by_tray_ratio"] = view_ids_ranked_by_ratio(cfg, accepted)
    compare_heights(cfg, accepted, output)
    (output / "summary.json").write_text(json.dumps(summary, indent=2, ensure_ascii=False), encoding="utf-8")
    (output / "views.json").write_text(json.dumps(accepted, indent=2, ensure_ascii=False), encoding="utf-8")
    make_report(output, cfg, accepted, summary)
    return summary
