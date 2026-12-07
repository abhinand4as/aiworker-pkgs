## What this changes

<!-- One or two sentences. Link the plan phase if this is one (e.g. "Phase 4"). -->

## Simulator suites

CI runs only the tests that need no simulator. Anything touching the robot USD, Isaac app,
controllers, sensors, navigation or MoveIt has to be checked locally on Isaac Sim 6.2.0:

```bash
source scripts/lib/env.sh
./scripts/dev.sh test-sim [pkg]
```

<!-- Paste the summary (passed/failed per suite), or say why none applies. -->

- [ ] Simulator suites run locally on Isaac Sim 6.2.0, or this change cannot affect them.
- [ ] Upstream untouched: nothing under `workspace/src/ai_worker` or `workspace/src/deps` changed.
- [ ] Ownership invariants hold (architecture 3.1): no new `/clock`, `/joint_states`,
      `/robot_description`, TF or `/cmd_vel` writer; Isaac scripts set no joint targets.
- [ ] Package `README.md` updated for any changed launch argument, topic or behaviour.
