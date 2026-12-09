# Architecture decision records

Lasting decisions, one file each: `NNNN-short-title.md`, numbered in order, never renumbered. A
decision that is reversed gets a new ADR that supersedes the old one; the old one stays, with its
status changed.

| ADR | Title | Status |
|---|---|---|
| [0001](0001-control-backend.md) | Control backend: in-process `isaacsim.ros2.control` | accepted (2026-12-08, Phase 4 gate) |
| [0002](0002-lidar-fov-crop.md) | 270 deg lidars: simulate a full turn, crop in ROS | accepted (2026-12-08, Phase 6) |

## Template

```markdown
# NNNN. Title

- Status: proposed | accepted | superseded by NNNN
- Date: YYYY-MM-DD
- Phase: N (if a plan phase produced it)

## Context

What forces the decision: constraints, measurements, what was tried. Link evidence (test output,
logs, issues).

## Options

1. **Option A**: what it is; pros; cons.
2. **Option B**: ...

## Decision

The option chosen, in one or two sentences, and why it beats the others.

## Consequences

What changes in code, docs and tests; what becomes easier or harder; what would make us revisit
this.
```
