---
id: contracts
title: Public contracts
sidebar_position: 1
---

# Public contracts

Quick index of the operator-visible ROS surface. Full architecture lives under
[Architecture](/docs/architecture).

## Actions

| Action | Role |
| --- | --- |
| `/restock_product` (`RestockProduct`) | Public task API |
| `/survey_tray` (`SurveyTray`) | Coordinated overview/confirmation; reports acquisition, refutations, feed blockers and motion evidence |
| `/survey_viewpoint` (`SurveyViewpoint`) | Aim wrist optical frame via motion port |
| `/survey_lane` (`SurveyLane`) | Aim + acquire lane observation |
| `/turn_replace_product` (`TurnReplaceProduct`) | Pick one tray product, set it down turned by at most 45 degrees (60 when `staged`), release; typed outcomes say whether it moved, was put back, was displaced or is still held. The inspection station starts it by default; direct use is optional |
| `/inspect_on_station` (`InspectOnStation`) | Default (`inspect_station:=true`): place an unresolved tray front on the fixed pad, take fresh confirm looks, turn it 45° steps, return `MATCH`, `EXHAUSTED`, `DISCARDED` or `ABORTED` |

`SurveyTray` also takes the identity and turn inputs (`wanted_skus`, `max_relooks`,
`max_turns_per_product`, `turn_budget_s`, `anchor_lane_id`) and reports `REFUTATION_IDENTITY_UNRESOLVED`
and `REFUTATION_SKU_NOT_WANTED`, `close_views`, `turn_cycles` and `unresolved_blocked_candidates`.
With the default `inspect_station:=true`, the campaign diverts an `IDENTITY_UNRESOLVED` front to
`/inspect_on_station` before adding the run-long human mark; see
[Inspection station](/docs/architecture/inspection-station).

## Identity services

| Service | Role |
| --- | --- |
| `/identify_object` (`IdentifyObject`) | Identity ladder over several looks of one object: `STATUS_IDENTIFIED`, `STATUS_NOT_YET` (with guidance and `suggested_turn_deg`), `STATUS_NEEDS_HUMAN`, `STATUS_UNKNOWN` |
| `/identify_product` (`IdentifyProduct`) | One-shot naming from crops with explicit abstention |
| `/query_inventory` (`QueryInventory`) | Per-SKU totals |

## World-state services

`/world_state/get_snapshot`, `reserve_task`, `validate_reservation`,
`validate_execution_authority`, `checkpoint_task`, `commit_attachment`,
`commit_detachment`, `release_reservation`, `invalidate_lane_evidence`,
`set_lane_policy`.

`set_lane_policy` is the runtime lane-intent API (expected class, optional SKU, target count,
caller-captured lane revision). It persists atomically and is refused outright on a stale
revision; see [World state](/docs/architecture/world-state).

Snapshot events include `LANE_LEDGER_UNRELIABLE`, appended when measured lane geometry and the
contents ledger diverge beyond half a product pitch: identity trust is withdrawn, geometry is
retained, and the condition is operator-visible without stopping the run.

## Status topics

| Topic | Role |
| --- | --- |
| `/restock_action_coordinator/status` | Admission gate (`admission_ready`) |
| `/planning_scene_projection/status` | Projector applied / degraded + revision |
| `/perception/tray_product_replaced` (`TrayProductReplaced`) | Published when the tray survey turns a product (with `survey_turn_replace`) or the station requests a pad look: where the product stood and where it was set down, so the identity duty keeps naming it |
| `/perception/station_confirm_target` (`TrayProductReplaced`) | The station's one-look request: handle, pad point, claim radius, sweep budget and `is_final`; the duty answers on `/perception/object_observations` marked `station_look` |
| `/autonomous_restock_campaign/status` | Sequence, cycle, phase, mode, deficits, successful transfers, detail and the unresolved-motion marker (when enabled) |

### Restock result: motion evidence

`RestockProduct.Result` carries `motion_definitely_not_started` and
`execution_reached_terminal_stop`, named and used like the survey results' fields. Both default to
`false` (unknown); see
[Task execution](/docs/architecture/task-execution#unresolved-motion-campaign) for when the
coordinator sets them and which statuses never carry them.

### Restock result: skip and cancellation

`STATUS_SKIPPED_RECOVERABLE` means nothing irreversible happened, the reservation was released and
the arm is at a verified safe state; the campaign skips the product and continues. A closed-hand veto
of the transfer grasp ends this way, naming the product. A grasp refusal before anything moved
releases its reservation as a cancellation, so the world state keeps no fault and task selection is
not blocked; see [Task execution](/docs/architecture/task-execution#refusals-before-motion).

### Survey results: busy and backend-loss outcomes

A survey goal that the survey layer refuses as busy (a survey in flight may still be moving the arm),
and a motion backend lost after the trajectory was handed to it, are not reported as
`OUTCOME_UNAVAILABLE` or a retryable non-start. `SurveyViewpoint` reports `OUTCOME_EXECUTION_FAILED`;
`SurveyLane` reports its usual unreached or unavailable outcome with
`motion_definitely_not_started` and `execution_reached_terminal_stop` both false. A client must not
retry on these cases: `OUTCOME_UNAVAILABLE` means the backend was unavailable before anything was
submitted.

### Campaign status: unresolved motion

`/autonomous_restock_campaign/status` carries an explicit marker for motion the campaign cannot
prove stopped (see [Task execution](/docs/architecture/task-execution#unresolved-motion-campaign)):

| Field | Meaning |
| --- | --- |
| `motion_unresolved` | `true` while any goal attempt is unresolved or a restart awaits acknowledgment. The campaign sends no goal and reports neither `PHASE_COMPLETE` nor `PHASE_FRONT_FULL` while it is set; `detail` begins with `motion_unresolved:` |
| `unresolved_attempts` | One entry per retained attempt: endpoint, send generation, condition (`admission_unresolved`, `result_unresolved`, `settlement_pending_cancel`) and the exact goal UUID once known |
| `restart_recovery_pending` | `true` from process start until the operator sets the `restart_acknowledged` parameter; `phase` is `PHASE_RECOVERING` |

Only exact-identity settlement clears the marker. The marker covers the campaign process; it does
not fence clients of the public endpoints, and it does not survive a restart.

## Perception topics

`/perception/object_observations`, `/perception/lane_observations`,
`/perception/obstacle_observations`, plus `/perception/ground_truth/*` peers when producers
are swapped. See [Perception and models](/docs/architecture/perception-and-models).

Optional perception outputs, none of which anything consumes: `/perception/lane_stock`
(`LaneStock`), `/perception/inventory` (`Inventory`) and the `/query_inventory` service
(`QueryInventory`). The identity services `/identify_product` (`IdentifyProduct`) and
`/identify_object` (`IdentifyObject`) only report: SKU write-once semantics stay in world state. See
[Perception](/docs/perception).

`admission_ready` is distinct from having fresh product/lane evidence. Campaign status reports
progress; a blocked phase, CLI timeout or cancel acknowledgement is not terminal motion proof.
See the [operator diagnosis guide](/docs/run/tests-and-benchmarks#diagnose-a-stopped-or-blocked-run)
and [survey prerequisites](/docs/run/scenarios#readiness-gates).
