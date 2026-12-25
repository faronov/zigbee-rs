**English** | [Русский](ci.ru.md)

# CI: Which Jobs a Pull Request Runs

A push to a pull request used to run every CI job: about 170 jobs and
190 runner-minutes, the same for a typo in a README as for a change to
`zigbee-mac`. The account's runners are shared with the other repositories,
so most of that time was queueing. Now a pull request runs the jobs whose
inputs it changes; a push to `master` still runs every job.

## The rules

- **Pull requests** run the jobs their changed files reach
  (`tools/ci-changes.py`). The files are `git diff HEAD^1 HEAD` of the pull
  request's merge commit: what it changes on its base as it is now. A job
  that is not needed is *skipped*, and a skipped job counts as passed.
- **Every other run** (a push to `master`, `workflow_dispatch`) runs every
  job: all firmware builds, size, layout and stack gates, host tests and the
  site deploy. Nothing that used to run on `master` is gated.
- **Fail open.** A changed file that no job reads and no `NO_BUILD` pattern
  names runs every job. So does a change to the selection itself
  (`tools/ci-changes.py`) and to the root `Cargo.toml` (the workspace root of
  every crate without a `[workspace]` of its own).
- **Superseded runs are cancelled.** A new push to a pull request cancels
  its runs in progress (CI, TLSR8258, NCP release dry run); every other run
  has a group of its own and is never cancelled.
- **`master` failures open an issue.** The `main-report` job of `ci.yml` and
  `build-tc32.yml` opens *main is failing: &lt;workflow&gt;* (or comments on
  the open one) with the failed jobs, and closes it on the next green run
  (`tools/ci-main-report.sh`). A failure a pull request skipped shows here.

There is no branch protection on `master`, so no required check has to stay
reported.

## What a job reads

Nothing is listed by hand. `tools/ci-changes.py` reads `ci.yml` and
`build-tc32.yml` and derives each job's inputs:

1. **The crates it builds.** `working-directory:`, `cd`, `--manifest-path`,
   rust-cache `workspaces:`, `-p <package>`, `--workspace` (the root
   workspace's members) and any path inside a crate the job names (its
   `target/` output).
2. **Their path crates.** The crate's workspace `Cargo.lock` decides: every
   path package (no `source`) the lock reaches from the crate, through
   registry crates too, so `[patch]` crates (`vendor/esp-hal`) count and an
   optional dependency that no feature enables does not (an ESP image does
   not build `efr32s2-hal`, although `zigbee-mac` names it).
3. **What their sources read outside the crate.** `../` paths and
   repository paths in `.rs`, `Cargo.toml`, `.cargo/config.toml`, linker
   scripts and build scripts, and `include_str!`/`include_bytes!` targets
   (a crate including its `README.md` reads it). Comments are not reads.
   This is how a test that reads a file selects the jobs that run it:
   `zigbee-zrhp`'s tests read the golden vectors under
   `docs/book/src/advanced/host-protocol-vectors/`, the ESP Thread Border
   Router board's tests read `tools/ncp-release/boards.json`. A crate
   directory read as data, not as a dependency, counts whole (but its
   `*.md`): `bootloaders/layout`'s tests read `products/pb03f-kit/link/memory.x`.
4. **Every other path the job names** (scripts, partition tables, layout
   files) and the paths those scripts name in turn (Python: string
   constants that are not docstrings, `ROOT / "a" / "b"`, imports; shell:
   lines that are not comments).

A file a crate owns selects the jobs building that crate, except its
`*.md`, licences and images unless a source includes them.

### Special cases

| change | runs |
|---|---|
| `docs/**`, `*.md` (not included by a crate) | `repo-checks` only |
| `docs/book/**`, `docs/flasher/**`, `tools/flasher_site.py`, `tools/book_ru.py`, `tools/prepare-pages.py`, `site.yml`, `.github/actions/build-site` | the site build (`deploy-site`, a preview artifact) |
| `tools/test_*.py`, `tools/test_*.mjs`, the release tooling in `tools/ncp-release/` | `repo-checks` (plus the jobs that run the tool) |
| `.github/workflows/ci.yml` or `build-tc32.yml` | the jobs whose text changed; a change outside `jobs:` (triggers, `env`, concurrency) runs every job |
| `.github/standalone-host.toml` | the entries it adds or edits |
| `Cargo.toml` (root), `tools/ci-changes.py`, a path nothing claims | every job |

### Always-run jobs

- **`changes`** (CI, TLSR8258): runs the selection, about 10 s.
- **`repo-checks`** (CI): the documentation check, every Python and
  JavaScript tool test, `esp_release.py versions`, the ZRHP vector check and
  `tools/test_ci_changes.py`. No Rust toolchain; none of it depends on a
  path rule.
- **`main-report`**: only on `master` pushes.

## The host matrix

The `standalone-host` job (host tests and clippy of the crates outside the
root workspace, one entry per crate and feature set) takes its matrix from
`.github/standalone-host.toml`. On a pull request the `changes` job outputs
only the entries whose crate the pull request reaches; an empty matrix skips
the job. On `master`, every entry.

## Other workflows

- **`build-tc32.yml`** (TLSR8258): selected the same way (`tools/ci-changes.py
  tc32`); its `paths:` filters are gone, so an unknown path runs it and a
  push to `master` always runs it.
- **`ncp-release.yml`**: the pull request dry run keeps its `paths:` filter,
  because the NCP images themselves are built by `ci.yml` on every pull
  request that changes them. The filter names the release tooling and what
  it reads, every NCP version source (`Cargo.toml` and `Cargo.lock` of
  `esp_release.NCP_VERSION_SOURCES`), the stack gate, the layout scripts,
  partition tables and `tools/efr32-gbl`; `tools/test_ci_changes.py` checks
  it against the workflow and the scripts.
- **`site.yml`** is called by `ci.yml`'s `deploy-site`: on a pull request it
  builds a preview when its inputs change; skipped check jobs do not hold it
  back. On `master` it deploys after `check`, `test`, `clippy`, `fmt` and
  `doc` pass.
- **`site-refresh.yml`** and **`ncp-release-artifacts.yml`** have no pull
  request trigger.
- There is no fuzzing workflow in this repository.

## Drift guards

`tools/test_ci_changes.py` (in `repo-checks`) fails when:

- a job of `ci.yml` or `build-tc32.yml` is not gated by its own id (or
  `standalone-host` by its matrix), `main-report` does not need every job,
  or a selected workflow has a `paths:` filter;
- a gated job derives no input;
- a path a job names does not select it, or a file a crate reads does not
  select every job building that crate;
- a crate is built by no job (add a job, or list it in `NOT_IN_CI` with the
  reason);
- a tracked file is not classified: neither some job's input nor `NO_BUILD`
  (such a file would run every job);
- a `tools/test_*.py`, `tools/test_*.mjs` or partition test is run by no job;
- `ncp-release.yml`'s `paths:` miss a version source or a file its tooling
  reads.

## Locally

```sh
python3 tools/ci-changes.py explain --files zigbee-zcl/src/lib.rs docs/flasher/dmax.js
python3 tools/ci-changes.py ci --files products/efr32mg24/src/layout.rs   # the `changes` job's output
python3 -m unittest discover -s tools -p 'test_ci_changes.py' -v
```

## Measured effect

Job times: the medians of four full CI runs (2026-12-17/18; 169 jobs,
188 min) and the TLSR8258 build (6 min). The rules applied to the changed
files of the last 40 merged pull requests (#80–#124), including the
per-job reading of `ci.yml` edits. Runner-minutes per pull request push;
billed minutes round every job up to a minute.

| pull request push | before | after |
|---|---:|---:|
| docs, release notes (#122, #114, #102, #96) | 188–194 | 1.5–3.6 |
| web flasher (#124, #123, #121, #109, #103, #93, #80) | 188 | 3.6–15 |
| one example or board (#112, #99, #98) | 188 | 13–22 |
| NCP version bump (#117, #110, #101, #84) | 188 | 43 |
| an NCP feature (#113, #107, #106, #100) | 188–194 | 57–157 |
| a stack crate, root `Cargo.toml`, ESP-wide work (#119, #105, #92, #88) | 188–194 | 170–195 |
| **average over the 40** | **189 (275 billed)** | **67 (94 billed), −64%** |

Not counted: cancelled superseded runs, the NCP release dry run (unchanged
when it runs), and on `master` the TLSR8258 build now runs on every push
(about 6 min per merge).
