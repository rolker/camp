# Plan: Port camp to ROS 2 Rolling and Qt 6

## Issue

https://github.com/rolker/camp/issues/248  (tracking issue, delivered in parts A to E, each a pull request to `rolling` saying `Part of #248`)

## Context

Parts A (#255), B (#257) and C (#258, `127503f`) are merged into `rolling`; this revision plans **part D only**, per the newest checkpoint (`7fcf5d3`: the owner chose "camp part D: Rolling CI"). Part C's plan is in git history (this file at `7e194c8`). Now `.github/workflows/ci.yml` triggers only on `jazzy` and has one job (`build-and-test`, `ros:jazzy-ros-core`), so no Rolling merge has had CI.

| Part | Content | State |
|---|---|---|
| A, B, C | source fixes, `ament_target_dependencies` and API moves, Qt 6 on Rolling / Qt 5 on Jazzy | merged |
| D | CI: `rolling` trigger and a Rolling job | this plan |
| E | Operator test on Rolling | a person |

## Approach (part D)

One commit, `.github/workflows/ci.yml` only (own commit: the Jazzy machine cherry-picks it; the same file serves both branches).

1. **Triggers**: `push` and `pull_request` branches `[rolling, jazzy]`.
2. **Jobs**: rename `build-and-test` to `jazzy` (`name: build-and-test (jazzy)`), steps unchanged. Add job `rolling` (`name: build-and-test (rolling)`, `if: (github.base_ref || github.ref_name) != 'jazzy'`, container `ros:rolling-ros-core`), copied from the Jazzy job as `marine_colormap` and `unh_marine_simulation` do. Header comment explains the shared file, the skip, and the source dependencies below.
3. **Rolling source dependencies** (cloned `--depth 1` into `../ws/src`, branch follows the distro, not a pinned commit, as in the models; `git` is added to the dev-tools install line):
   - `rolker/unh_marine_autonomy`, `rolker/marine_colormap`, `rolker/unh_marine_navigation`, `rolker/marine_ais`: branch `rolling` (all four exist; checked).
   - `ANYbotics/grid_map` branch `rolling` (no Rolling release; the manifest names the same branch).
   - `ros-navigation/navigation2` branch `main`: **an addition to the task's list**. camp declares `nav2_msgs`, and `navigation2` is not in Rolling's rosdistro (the manifest says so); `nav2_msgs` also needs `nav2_common`, from the same repository. Only those two packages enter the build (see 4).
   - Not fetched: `geodesy` (nothing in camp includes it; `marine_ais` is built only to `marine_ais_msgs`, so `ais_layer`, which does use it, stays out); `sound_play` (still commented out in `package.xml:56`, so no key, no clone).
4. **Dependency install, build, test**: as `marine_colormap`: `rosdep install --ignore-src -y --from-paths $(colcon list --base-paths src --paths-only --packages-up-to camp)` with no `-r`, so an unresolvable key fails the job. The step echoes the closure paths. The closure (checked locally) is 17 packages: camp, `grid_map_{cmake_helpers,core,cv,msgs,ros}`, `marine_ais_msgs`, `marine_colormap(_widgets)`, `nav2_{common,msgs}`, `marine_{autonomy,interfaces,tiled_raster_store}`, `marine_nav_{interfaces,tasks,utilities}`.
   - **navigation2 exception (owner's decision)**: the clone is of `navigation2` `main`, but only `nav2_msgs` and `nav2_common` enter the build, because the closure keeps the rest out. The header comment says so, and that a new Nav2 dependency in camp or its siblings would show as an extra `nav2_*` path in the echoed list, to be questioned then; the clone is not a breach of the no-Nav2-source rule.
   - **Build in two steps** so third-party tests are not built: `colcon build --packages-up-to camp --packages-skip camp --cmake-args -DBUILD_TESTING=OFF` (grid_map, nav2, siblings; camp is skipped so it is built once), then `colcon build --packages-select camp --cmake-args -DBUILD_TESTING=ON` (camp only; the Jazzy job keeps its single `ON` build).
   - **Test** `colcon test --packages-select camp` sources only `/opt/ros/rolling`, **not** `install/setup.bash`, as the Rolling jobs of `marine_colormap` and `unh_marine_autonomy` do, so a missing workspace `test_depend` fails the job instead of being hidden by the overlay (the Jazzy job keeps sourcing it). Offscreen is set inside the gtests. `colcon test-result` runs under `if: always()`.
5. **Jazzy job runs on the PR to `rolling` too** (it has no `if:`, as in both models, and is not skipped there; only `rolling` is skipped, on `jazzy`). On a PR to `rolling` it builds rolling's camp on Jazzy against the `jazzy` branches of the four siblings. A red Jazzy run there means one of two things: a real Jazzy break in rolling's code (fix it), or rolling's camp needing sibling API that `jazzy` lacks (report it to the Jazzy machine; do not hide or skip it). Its steps are otherwise unchanged (the `-r` install, `jazzy` clones).
6. **CI fixes stay one commit**: fixes found by the PR's first runs go in as fix-up commits (`git commit --fixup`) and are folded into the CI commit on the branch (`GIT_SEQUENCE_EDITOR=: git rebase -i --autosquash`, then push with `--force-with-lease` while the PR is unmerged). The PR is merged as usual with a merge commit, **never a squash merge**, so the CI commit stays separate from the `.agent/` record commits and `rolling` gets one CI commit for the Jazzy machine to cherry-pick.

## Verification (planned)

- **CI on the pull request itself** is the real check: the Rolling job exercises every step (clones, rosdep, builds, tests). The Jazzy job also runs there (step 5) and is read as step 5 says. Expect possible first-run fixes: a rosdep key with no Rolling rule, or a `grid_map`/`nav2_msgs` build break on Rolling's compilers. Third-party tests are not built (step 4), so they cannot break the job.
- **Local dry run**: Docker is not usable here (socket permission), so the container steps cannot run. Done instead: the six clones into a scratch workspace with camp symlinked, `colcon list --packages-up-to camp` (the 17-package closure, exactly `nav2_msgs` and `nav2_common` from navigation2), and `ROS_DISTRO=rolling rosdep check --ignore-src --from-paths <closure>` ("All system dependencies have been satisfied"; weak evidence, since this host is not a clean container). Install, build and test are not covered locally.
- YAML parse of the file (jobs `jazzy`, `rolling`), `git diff --check`, pre-commit if the repository runs it.
- Jazzy: after the cherry-pick, the PR to `jazzy` must show the Jazzy job running and `rolling` skipped (list item for the Jazzy machine).

## Files to Change

| File | Change |
|------|--------|
| `.github/workflows/ci.yml` | triggers, rename Jazzy job, add Rolling job (own commit) |
| `.agent/work-plans/issue-248/` | records, separate commits |

## Prior Art

`rolker/marine_colormap` and `rolker/unh_marine_simulation` CI on `rolling` (two jobs, same file, `if:` skip, rosdep over the `colcon list` closure, no `-r`); `rolker/marine_ais` CI for source-building a missing dependency; camp's own Jazzy job (clones, test flags) kept. Not copied: `unh_marine_simulation`'s sparse clone and Python-test count step (camp has no Python tests), `marine_ais`'s `geographic_info` pin (geodesy not used).

## Serves

Goal: the Rolling port, rolker/unh_marine_autonomy#415 (camp has no goals document). Design section: none.

## Design Picture

No change to the design picture.

## Principles Self-Check

| Principle | Consideration |
|---|---|
| Only what's needed | One file; only dependencies the closure needs; geodesy and sound_play left out with reasons. |
| A change is tested before it is claimed | CI on the PR is the test; local dry run limited and said so. |
| Code and records separate | The CI commit holds no `.agent/` file. |

## ADR Compliance

| ADR | Triggered | How addressed |
|---|---|---|
| workspace ADR-0004/0005 (enforcement hierarchy, CI gate) | Yes | Build and test gate on Rolling. |
| workspace ADR-0013 | Yes | One `## Plan Authored` entry per revision. |

## Consequences

| If we change... | Also update... | Included? |
|---|---|---|
| `ci.yml` on `rolling` | same file on `jazzy` (cherry-pick, Jazzy machine) | Handed off |
| Rolling sources of `grid_map`, `navigation2` | manifest pins (`grid_map` already; `navigation2` already) | Checked, no change |
| Port merges without CI | `port-handoff.md` list of `--no-wait` merges (part C is on it); this PR is the first with CI | Note in PR body; the PR also runs the Jazzy job (step 5) |

## Open Questions

- Unpinned branch clones (as the models); say if a commit pin is wanted.

## Estimated Scope

Single small pull request to `rolling` (one CI commit plus records), cherry-picked to `jazzy` by the Jazzy machine's agent.
