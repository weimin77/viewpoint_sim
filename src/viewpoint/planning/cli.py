"""Exercise the integration contract with simulated pose feedback."""

from __future__ import annotations

import argparse
import json
import sys
from collections import Counter
from dataclasses import asdict
from pathlib import Path
from typing import TYPE_CHECKING

from viewpoint.planning import ViewpointPlanner, load_config

if TYPE_CHECKING:
    from collections.abc import Sequence

    from .planner import Arrival


def main(argv: Sequence[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, help="Override the packaged config for this demo")
    args = parser.parse_args(argv)
    config = load_config(args.config)
    planner = ViewpointPlanner(config)
    accepted: list[Arrival] = []
    target_count = config["sampling"]["target_per_height"]

    for layer in range(planner.height_count):
        count = 0
        rejections: Counter[str | None] = Counter()
        for candidate in planner.iter_candidates(layer):
            if not candidate.precheck.accepted:
                rejections[candidate.precheck.reason] += 1
                continue

            # Loopback example. In production the controller supplies the measured pose.
            arrival = planner.evaluate_arrival(candidate, T_BF_actual=candidate.T_BF_target, accepted_views=accepted)
            if not arrival.check.accepted:
                rejections[arrival.check.reason] += 1
                continue

            accepted.append(arrival)
            count += 1
            print(json.dumps({"candidate": asdict(candidate), "arrival": asdict(arrival)}, allow_nan=False))
            if count == target_count:
                break
        print(f"layer {layer}: {count}/{target_count}, rejections={dict(rejections)}", file=sys.stderr)


if __name__ == "__main__":
    main()
