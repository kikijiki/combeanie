---
id: faq
title: FAQ
sidebar_position: 2
---

# FAQ

## Is neural perception the default?

No. On the default path object evidence comes from the **classical** wrist camera pipeline
(`ColourDepthBackend`: colour + depth), not from a learned model, and not from simulator ground
truth — ground truth publishes on `/perception/ground_truth/*` for the error evaluators, and the
overhead camera contributes obstacles only (its object pipeline is off). The identity channel uses
a SigLIP 2 embedding as a shortlist, but it is not part of the default launch and never names a
product by itself; see [Registry and identity](/docs/perception/registry-and-identity).

## Can the system tell two look-alike products apart?

Through the identity channel, by label text: the word that differs (a flavour) must be read, with a
clear margin over the runner-up. An embedding alone cannot separate a product from an unregistered
look-alike, so it is a shortlist only. When the word cannot be read the ladder answers "needs
human", not a guess; on the station a text name is accepted only when the flavour word was read.
See [Registry and identity](/docs/perception/registry-and-identity) and the measured
[Results](/docs/perception/results#identity-ladder).

## What if a product's label faces away from the camera?

The identity ladder's "not yet" reply says which side to show. The survey first looks again from
another azimuth. If the front still cannot be named, the default campaign diverts it to the
[inspection station](/docs/architecture/inspection-station): the robot places it on the fixed pad,
takes fresh 36° looks, and turns it 45° at a time (at most eight steps, 360°). A named product is
transferred to its lane; an exhausted one is dropped in the discard box, so the column can
proceed. An unmatched product is never placed in a lane. With `inspect_station:=false` the front is
left to a human and never picked. The tray survey can also turn a product in place with
`survey_turn_replace:=true` (off by default; at most 45°, or 60° when staged on a free tray spot).
See [Task execution](/docs/architecture/task-execution#inspection-station).

## Does a product need a barcode to be identified?

No. The product registry keys every product by an internal product id; the GTIN is optional. A product
without one is named by label text, and the `barcode_enabled` switch removes the barcode channel from
every decision.

## Can the robot restock boxes?

No. Boxes are observed, counted in lanes and placed in the planning scene, but the executor refuses to
grasp or place one. See [Known boundaries](/docs/perception/#known-boundaries).

## Does the reasoner improve success rate?

Not necessarily. It is off by default, advisory only, and measured mainly for safe
degradation / latency, not as a reliability booster.

## Why did my goal go to another robot?

Interactive `launch-*` recipes do not lease a ROS domain. `just demo` and benchmarks do.
If another baseline is running on the same domain, goals can land on the wrong composition.

## Where is the internal engineering documentation?

Kept privately, outside this repository. This Docusaurus site (`website/`, `just docs` /
`just docs-serve`) is the public-facing manual.
