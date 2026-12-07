# Moving to a new ai_worker commit

We consume ROBOTIS's `ai_worker` unmodified (architecture section 6). Two things pin it:

| What | Where | Pinned by |
|---|---|---|
| `ai_worker` itself | `workspace/src/ai_worker` (submodule, branch `jazzy`) | the gitlink commit |
| Its dependencies | `workspace/deps.repos` -> `workspace/src/deps/` (gitignored) | a SHA per repository |

`deps.repos` is generated from upstream's `ai_worker_ci.repos`, with each branch resolved to the
SHA it pointed at when we synced. Do not edit it by hand.

## Procedure

On a branch such as `build/ai-worker-<short-sha>`, from a shell where nothing needs to be sourced:

```bash
./scripts/sync-upstream.sh            # tip of jazzy; or pass a branch, tag or SHA
```

The script:

1. fetches the submodule and checks out the ref (detached);
2. rewrites `workspace/deps.repos` from `ai_worker_ci.repos`, resolving each `version` with
   `git ls-remote`;
3. prints `old -> new` SHA and version, the new `CHANGELOG.rst` lines of `ffw_description`,
   `ffw_bringup`, `ffw_swerve_drive_controller`, `ffw_moveit_config` and `ffw_navigation`, and
   which dependency pins moved;
4. runs `setup.sh --skip-apt` (vcs import, rosdep install), `dev.sh build` and `dev.sh test`.

`--no-build` stops after step 3, for a quick look at what changed.

The script refuses to run if the submodule has local changes, and it never commits.

## Then

1. Read the changelog excerpts. Joint renames, controller YAML changes, swerve geometry and xacro
   arguments are what break us.
2. If a contract test failed (from Phase 2 on), fix our side (`description.py`, `robot_spec.py`,
   `config/controllers_isaac.yaml`) or stop and report. Never weaken a contract to pass.
3. Run the simulator suites: `./scripts/dev.sh test-sim`. The robot USD regenerates on the next
   launch, because its cache key hashes the import URDF.
4. Add a `CHANGELOG.md` entry with the new SHA and version.
5. Commit:

   ```bash
   git add workspace/src/ai_worker workspace/deps.repos CHANGELOG.md
   git commit -m "build(ai_worker): move to <short-sha> (<version>)"
   ```

## Rolling back

```bash
git checkout <previous-commit> -- workspace/src/ai_worker workspace/deps.repos
git submodule update --init
./scripts/setup.sh --skip-apt && ./scripts/dev.sh build
```

## Notes

- Switching to upstream `main` for a preview: set `branch = main` in `.gitmodules` and run
  `./scripts/sync-upstream.sh`. Do not merge that to our `main`.
- `ai_worker_ci.repos` uses vcstool's flat layout. If upstream changes it, the script stops with
  `unexpected line in ai_worker_ci.repos` rather than writing a wrong pin.
