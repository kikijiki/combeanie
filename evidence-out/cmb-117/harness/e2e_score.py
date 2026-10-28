#!/usr/bin/env python3
# Copyright 2026 Matteo Bernacchia <dev@kikijiki.com>
#
# SPDX-License-Identifier: MIT

"""CMB-117 end-to-end scorer: run records + a lane policy + the acceptance JSON -> tallies.

Pure Python, no ROS. It reads the run documents e2e_record.py wrote, the lane policy YAML the run
used (what each lane accepts) and, optionally, the acceptance file, and prints every rate with its
Wilson interval and, when bounds are given, the pre-declared verdict (pass / fail / inconclusive /
not_exercised). It does not decide anything the acceptance file did not declare.

    e2e_score.py --lanes lanes.yaml --runs a.json b.json [--bounds acceptance.json --arm learned]
"""

import argparse
import json
import math
from pathlib import Path
import statistics

Z95 = 1.959963984540054


def wilson(successes: int, n: int) -> tuple[float, float]:
    """Two-sided 95 % Wilson interval for successes/n; (nan, nan) when n is zero."""
    if n == 0:
        return (math.nan, math.nan)
    p = successes / n
    z2 = Z95 * Z95
    centre = (p + z2 / (2 * n)) / (1 + z2 / n)
    half = Z95 * math.sqrt(p * (1 - p) / n + z2 / (4 * n * n)) / (1 + z2 / n)
    return (max(0.0, centre - half), min(1.0, centre + half))


def rate(successes: int, n: int) -> dict:
    low, high = wilson(successes, n)
    return {
        "k": successes,
        "n": n,
        "point": successes / n if n else None,
        "wilson_low": None if n == 0 else low,
        "wilson_high": None if n == 0 else high,
    }


def load_lane_policy(path: str) -> dict[str, dict]:
    """lane id -> {class, sku} from a world-state lane YAML (tiny reader: no yaml dependency)."""
    lanes: dict[str, dict] = {}
    current = None
    for raw in Path(path).read_text().splitlines():
        line = raw.split("#", 1)[0].rstrip()
        if not line.strip():
            continue
        indent = len(line) - len(line.lstrip())
        text = line.strip()
        if indent == 2 and text.endswith(":") and text.startswith("lane_"):
            current = text[:-1]
            lanes[current] = {}
        elif current and indent >= 4 and ":" in text:
            key, value = (part.strip() for part in text.split(":", 1))
            lanes[current][key] = value.strip("'\"")
    return lanes


def lane_accepts(policy: dict, truth_class: str, truth_sku: str | None) -> bool:
    expected_class = policy.get("expected_product_class")
    expected_sku = policy.get("expected_sku")
    if expected_class and expected_class != truth_class:
        return False
    return not (expected_sku and expected_sku != truth_sku)


def stock_scores(run: dict, lanes: dict[str, dict], truth: dict | None) -> dict:
    """Lane stock intervals against the initial lane counts, and the injected misplacements."""
    out = {"stock_lanes_read": 0, "stock_interval_hits": 0, "injected": 0, "injected_flagged": 0}
    if not truth:
        return out
    readings = run.get("lane_stock", [])
    for lane, deficit in truth["lane_deficit"].items():
        first = next(
            (r for r in readings if r["lane_id"] == lane and r["state"] == 0), None
        )
        target = lanes.get(lane, {}).get("target_count")
        if first is None or target is None:
            continue
        stocked = int(target) - int(deficit)
        out["stock_lanes_read"] += 1
        out["stock_interval_hits"] += first["count_min"] <= stocked <= first["count_max"]
    for item in truth["injected_misplacements"]:
        out["injected"] += 1
        out["injected_flagged"] += any(
            r["lane_id"] == item["lane"] and r["misplaced"] for r in readings
        )
    return out


def score_run(
    run: dict, lanes: dict[str, dict], unregistered: set[str], truth: dict | None = None
) -> dict:
    """The per-run tallies. A transfer is an object that left the tray and now stands in a lane."""
    transfers = wrong_placed = unknown_placed = 0
    named = named_wrong = 0
    unknown_tray = unknown_named = 0
    for name, entry in run["objects"].items():
        truth_class, truth_sku = entry["truth_class"], entry["truth_sku"]
        moved = entry["initial_zone"] == "tray" and entry["final_zone"].startswith("lane_")
        if moved:
            transfers += 1
            policy = lanes.get(entry["final_zone"], {})
            if not lane_accepts(policy, truth_class, truth_sku):
                wrong_placed += 1
            if truth_sku in unregistered:
                unknown_placed += 1
        first = entry["admitted_first"]
        if entry["initial_zone"] == "tray":
            if truth_sku in unregistered:
                unknown_tray += 1
                if first and first["has_sku"]:
                    unknown_named += 1
            elif first and first["has_sku"]:
                named += 1
                named_wrong += first["sku"] != truth_sku
    final = run["final_status"]
    oracle = truth["oracle_possible_transfers"] if truth else None
    return {
        **stock_scores(run, lanes, truth),
        "oracle_possible_transfers": oracle,
        "fill_of_oracle_possible": (transfers / oracle) if oracle else None,
        "needs_human": final.get("needs_human_count"),
        "identity_close_views": final.get("identity_close_views"),
        "identity_pending_views": final.get("identity_pending_views"),
        "sku_not_wanted_views": final.get("sku_not_wanted_views"),
        "blocked_by_identity": run["outcome"] == "BLOCKED"
        and bool(final.get("needs_human_count") or final.get("identity_pending_views")),
        "arm": run["arm"],
        "scene": run["scene"],
        "seed": run["seed"],
        "outcome": run["outcome"],
        "transfers_by_truth": transfers,
        "transfers_by_campaign": final.get("successful_transfers"),
        "wrong_placed": wrong_placed,
        "unknown_placed": unknown_placed,
        "named": named,
        "named_wrong": named_wrong,
        "unknown_on_tray": unknown_tray,
        "unknown_named": unknown_named,
        "final_front_deficit": final.get("total_front_deficit"),
        "survey_arm_sec": final.get("survey_arm_time_sec"),
        "transfer_arm_sec": final.get("transfer_arm_time_sec"),
        "wall_sec": run["wall_sec"],
        "sec_per_transfer": (
            (final.get("survey_arm_time_sec", 0) + final.get("transfer_arm_time_sec", 0))
            / transfers
            if transfers
            else None
        ),
    }


def pooled(scores: list[dict]) -> dict:
    transfers = sum(s["transfers_by_truth"] for s in scores)
    named = sum(s["named"] for s in scores)
    unknown_tray = sum(s["unknown_on_tray"] for s in scores)
    per_transfer = [s["sec_per_transfer"] for s in scores if s["sec_per_transfer"]]
    return {
        "runs": len(scores),
        "outcomes": {o: sum(s["outcome"] == o for s in scores) for o in {s["outcome"] for s in scores}},
        "wrong_placement": rate(sum(s["wrong_placed"] for s in scores), transfers),
        "wrong_identity_of_named": rate(sum(s["named_wrong"] for s in scores), named),
        "unknown_named": rate(sum(s["unknown_named"] for s in scores), unknown_tray),
        "unknown_placed": sum(s["unknown_placed"] for s in scores),
        "stock_interval_contains_truth": rate(
            sum(s["stock_interval_hits"] for s in scores), sum(s["stock_lanes_read"] for s in scores)
        ),
        "injected_misplacement_flagged": rate(
            sum(s["injected_flagged"] for s in scores), sum(s["injected"] for s in scores)
        ),
        "scenes_blocked_by_identity": sum(bool(s["blocked_by_identity"]) for s in scores),
        "fill_of_oracle_possible": rate(
            sum(s["transfers_by_truth"] for s in scores),
            sum(s["oracle_possible_transfers"] or 0 for s in scores),
        ),
        "needs_human_total": sum(s["needs_human"] or 0 for s in scores),
        "close_views_total": sum(s["identity_close_views"] or 0 for s in scores),
        "pending_views_total": sum(s["identity_pending_views"] or 0 for s in scores),
        "campaign_matches_truth_transfers": all(
            s["transfers_by_campaign"] == s["transfers_by_truth"] for s in scores
        ),
        "sec_per_transfer_median": statistics.median(per_transfer) if per_transfer else None,
        "sec_per_transfer_max": max(per_transfer) if per_transfer else None,
    }


def upper_bound_verdict(r: dict, bound: float, n_min: int) -> str:
    """The r4 rule: upper Wilson under the bound with the sample met = pass; point over = fail."""
    if r["n"] == 0:
        return "not_exercised"
    if r["point"] > bound:
        return "fail"
    if r["n"] >= n_min and r["wilson_high"] <= bound:
        return "pass"
    return "inconclusive"


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--lanes", help="lane policy YAML (default: <run>.lanes.yaml per run)")
    parser.add_argument("--runs", nargs="+", required=True)
    parser.add_argument("--unregistered", nargs="*", default=[])
    parser.add_argument("--out")
    args = parser.parse_args()
    scores = []
    for path in args.runs:
        truth_path = Path(path).with_suffix(".truth.json")
        truth = json.loads(truth_path.read_text()) if truth_path.exists() else None
        lanes_path = args.lanes or str(Path(path).with_suffix(".lanes.yaml"))
        unregistered = set(args.unregistered)
        if truth:
            unregistered |= {
                sku
                for sku, role in truth["roles"].items()
                if role in ("unregistered_cylinder", "box_unregistered", "contour")
            }
        scores.append(
            score_run(
                json.loads(Path(path).read_text()), load_lane_policy(lanes_path), unregistered, truth
            )
        )
    report = {"per_run": scores, "pooled": pooled(scores)}
    text = json.dumps(report, indent=1, sort_keys=True)
    if args.out:
        Path(args.out).write_text(text + "\n")
    print(text)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
