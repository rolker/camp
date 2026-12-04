---
issue: 248
---

# Issue #248 — Port camp to ROS 2 Rolling and Qt 6 (jazzy delivery, part D)

## Issue Review
**Status**: complete
**When**: 2026-12-04 11:13 -05:00
**By**: Claude Code Agent (Claude Sonnet 5.5)

**Issue**: #248 (jazzy delivery of part D only; no comment posted, the pickerel session drives #248 on rolling)
**Scope verdict**: well-scoped

Backport of rolling PR #262 (da14e590) as three cherry-picks -x: a6690d3 (CI), ef0d287 (skip hidden topic/service names), a325fb4 (test waits for hidden AIS topic). Owner go-ahead 2026-12-04.

Checks:
- Clean apply: all three apply onto origin/jazzy (6cc6ea4) with `cherry-pick --no-commit`; tree reset clean afterwards.
- CI commit is right on jazzy: ci.yml is one file for both branches; the jazzy job is renamed, the new rolling job is skipped when base_ref/ref_name is jazzy. Same pattern as rolker/unh_marine_simulation on jazzy (header comment: "Job rolling is skipped for pull requests to and pushes on jazzy"). Wanted.
- Rolling-only API: none. The hidden-name filter is a plain string check (a part starting with `_`); Rolling's `<topic>/_buf_cpu` endpoints just never appear on Jazzy. CMake change adds a gtest and links rclcpp::rclcpp.

### Actions
- [ ] None blocking.

## Plan Authored
**Status**: complete
**When**: 2026-12-04 11:13 -05:00
**By**: Claude Code Agent (Claude Sonnet 5.5)

**Issue**: #248 (part D, jazzy)
**Plan**: short, inline (no plan.md, no PR per --no-pr)

1. Cherry-pick -x a6690d3, ef0d287, a325fb4 onto feature/issue-248 in order. DONE (6aa42a1, 27a549c, 897df4b).
2. `MAKEFLAGS=-j4 ./build.sh --parallel-workers 2 --packages-select camp`. DONE: finished, 5 min, only existing unused-parameter warnings.
3. `./test.sh --parallel-workers 2 --packages-select camp`. DONE: ctest 68/68 passed; colcon summary 575 tests, 0 errors, 0 failures, 1 skipped.
4. Next: owner publishes the branch as a PR to jazzy (not pushed here).

## Plan Review
**Status**: complete
**When**: 2026-12-04 11:14 -05:00
**By**: Claude Code Agent (Claude Sonnet 5.5)

**Issue**: #248 (part D, jazzy)
**Verdict**: approve

- The picks 6aa42a1, 27a549c, 897df4b are content-identical to rolling a6690d3, ef0d287, a325fb4 (empty diff of `git show` for each pair), in the right order, with -x trailers.
- The CI commit suits jazzy (single ci.yml; rolling job skipped on jazzy refs, matching the unh_marine_simulation pattern). Nothing else needed; build and 68/68 ctest results are recorded in the plan.

### Actions
- [ ] None blocking.

## Checkpoint
**Status**: complete
**When**: 2026-12-04 11:14 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (plan review: approve; picks content-identical to rolling)
**After**: plan
**Decision**: proceed

The plan author already made the three picks (6aa42a1, 27a549c, 897df4b) and ran build + test; kept, since they are verbatim and reviewed. The implement phase records them and re-runs the camp tests.

## Implementation
**Status**: complete
**When**: 2026-12-04 11:15 -05:00
**By**: Claude Code Agent (claude-haiku-5-5)
**Branch**: feature/issue-248

- [x] Part D picks (made at plan time, kept): 6aa42a1 (CI), 27a549c (hidden names in discovery), 897df4b (AIS test wait), from rolling a6690d3, ef0d287, a325fb4.
- [x] Tests: ctest 68/68 passed; colcon 575 tests, 0 errors, 0 failures, 1 skipped (camp, --parallel-workers 2).

## Local Review (Pre-Push)
**Status**: complete
**When**: 2026-12-04 11:15 -05:00
**By**: Claude Code Agent (claude-sonnet-5-5)
**Verdict**: approved
**Round**: 1

- CI file: jazzy job unchanged in effect (same steps, only renamed "build-and-test (jazzy)", comments moved to header); rolling job has `if: (github.base_ref || github.ref_name) != 'jazzy'`, so it is skipped on jazzy refs.
- Hidden-name filter: `isHiddenName` drops only topics/services with a path part starting with `_`. The workspace grep finds only `*/_action/status|send_goal` names (action internals, listed in bizzyboat.yaml udp_bridge config); camp has no use of them and they are not user-facing topics. Nothing real is hidden.
- Picks: 6aa42a1, 27a549c, 897df4b are the verbatim picks of a6690d3, ef0d287, a325fb4 (plan review found them content-identical); not re-diffed.
- Tests: recorded ctest 68/68, colcon 575/0/0/1 (not re-run, per instructions).

## Checkpoint
**Status**: complete
**When**: 2026-12-04 11:18 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: owner ("Drop the CI edits": the gh token has no workflow scope, so GitHub refused workflow-file pushes)
**After**: publish
**Decision**: publish

The CI pick (6aa42a1, from rolling a6690d3) is dropped; jazzy's ci.yml stays as it is. The two remaining picks are now 4baa14a and ba17c99.

## Integrated Review
**Status**: complete
**When**: 2026-12-04 11:36 -05:00
**By**: Claude Code Agent (claude-haiku-5-5)
**Reviews-read**: none

**PR**: #263 at `7f82727`
**Sources**: 2 (Local Review (Pre-Push) @ `7f82727` approved, CI rollup); no PR reviews or conversation comments
**Cross-source confirmations**: 0
**CI**: all-pass

### Findings
(none open)

### False positives
(none)

## Checkpoint
**Status**: complete
**When**: 2026-12-04 11:41 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: owner ("Merge (Recommended)")
**After**: merge
**Decision**: merge
