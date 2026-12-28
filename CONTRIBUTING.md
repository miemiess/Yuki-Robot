# Contributing

Thank you for helping improve Yuki. Keep changes focused, preserve the repository's
offline-first behavior, and make sure every change can be reviewed and reproduced.

## Repository boundaries

The following top-level directories are the current repository layout. Add a new
top-level directory only when the project owner approves the change and updates
`scripts/repo_guard.py` in the same contribution.

| Directory | Responsibility |
| --- | --- |
| `.github/` | CI and GitHub Pages workflows |
| `benchmarks/` | Reproducible algorithm benchmarks |
| `configs/` | Map, robot, and scenario inputs |
| `docs/` | Architecture, reports, and project documentation |
| `firmware/` | Firmware and embedded-platform evaluations |
| `hardware/` | CAD, PCB, and manufacturing artifacts |
| `licenses/` | Retained third-party license notices |
| `planner/` | Python planning algorithms and interfaces |
| `scripts/` | Repository governance checks |
| `simulation/` | Offline browser simulation and local assets |
| `tests/` | Standard-library unit tests |

Keep ownership boundaries clear: do not move or edit files outside the task's
approved scope. In particular, planner, test, simulation, documentation, hardware,
and README changes should be made only when the task explicitly includes them.
Do not add a root `LICENSE` without the repository owner's decision.

## Branches and change allowlists

- Start from the latest `origin/main` and use a short, task-specific branch name.
- Keep each change on its own Git worktree; do not work in or alter another active
  worktree.
- Follow the task's explicit file allowlist. Avoid generated benchmark results,
  local machine configuration, and unrelated cleanup.
- Before committing, inspect `git status` and `git diff --check`; commit only the
  approved files and leave the worktree clean.

## Local self-checks

Run these from the repository root with Python 3.11 or 3.12:

```sh
python scripts/repo_guard.py
python -m unittest discover -s tests -v
python -m planner.cli --robot class_b --start S1 --goal G4 --algo astar --json
```

The CI workflow also checks the CLI help, exercises `astar`, `dijkstra`,
`dstar_lite`, `corridor_alt`, and `auto`, and runs the benchmark smoke test.

## Offline assets and open-source compliance

Keep `simulation/*.html` and their runtime assets self-contained. Do not load
scripts, stylesheets, fonts, or other runtime resources from HTTP(S) CDNs; vendor
and review any required asset locally. Markdown documentation may link to external
references, but relative links must resolve inside this repository.

Before introducing third-party code, libraries, fonts, images, or other assets,
confirm the exact upstream license is OSI-approved and has no commercial-use
restriction. Preserve the upstream copyright and license notice in `licenses/`,
record the source, and avoid copying material whose license or provenance is
unclear. Do not infer the repository-wide license from a third-party notice; the
root license remains an owner decision.

## Five-minute first contribution

1. Confirm Python 3.11 or 3.12 is available, then inspect the repository layout
   and the task's file allowlist.
2. Create or select a dedicated branch and worktree based on the latest
   `origin/main`; do not reuse another contributor's active workspace.
3. Make one focused change and review `git diff` to confirm no unrelated files
   were touched.
4. Run the three local self-checks above. For documentation-only work, still run
   the repository guard so relative links and privacy checks are covered.
5. Review the final status and diff, commit only approved files, and share the
   commit hash with the reviewer.
