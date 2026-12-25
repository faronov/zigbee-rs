"""tools/ci-changes.py: which jobs a pull request runs
(docs/book/src/reference/ci.md), and the guards that keep the derived rules
complete as crates, jobs and tools are added."""

import contextlib
import functools
import importlib.util
import io
import json
import re
import sys
import tomllib
import unittest
from pathlib import Path

TOOLS = Path(__file__).resolve().parent
ROOT = TOOLS.parent
spec = importlib.util.spec_from_file_location("ci_changes", TOOLS / "ci-changes.py")
cc = importlib.util.module_from_spec(spec)
sys.modules["ci_changes"] = cc
spec.loader.exec_module(cc)

HOST = cc.HOST_JOB


def unchanged(path):
    text = (ROOT / path).read_text()
    return text, text


def selected(files, key="ci", texts=unchanged):
    run, entries = cc.select(files, key, texts)
    return set(run), {e["name"] for e in entries}


@functools.cache
def every(key="ci"):
    return set(cc.workflow_claims(key)) | ({HOST} if key == "ci" else set())


def gate(text):
    m = re.search(r"contains\(fromJSON\(needs\.changes\.outputs\.run\), '([a-z0-9_-]+)'\)", text)
    return m.group(1) if m else None


class Selection(unittest.TestCase):
    def test_docs_only_runs_no_build(self):
        self.assertEqual(selected(["README.md", "README.ru.md", "docs/releases/ncp-v0.1.11.md",
                                   "docs/TRANSLATING.ru.md", "zigbee-mac/README.md", "BUILD.md"]), (set(), set()))
        self.assertEqual(selected(["docs/book/src/introduction.md"], "tc32"), (set(), set()))

    def test_the_book_and_the_flasher_build_the_site_only(self):
        for f in ("docs/book/src/introduction.md", "docs/flasher/dmax.js", "docs/flasher/strings.ru.js",
                  "tools/flasher_site.py", "tools/book_ru.py", "tools/prepare-pages.py",
                  ".github/actions/build-site/action.yml"):
            self.assertEqual(selected([f]), ({"deploy-site"}, set()), f)

    def test_a_stack_crate_runs_the_stack_and_every_image_that_links_it(self):
        run, host = selected(["zigbee-zcl/src/lib.rs"])
        self.assertTrue({"check", "test", "clippy", "fmt", "doc", "build-esp32c6", "build-nrf52840",
                         "build-efr32mg24", "build-cc26x2-ncp", "build-bl702"} <= run, run)
        self.assertGreater(len(host), 50)
        self.assertEqual(selected(["zigbee-zcl/src/lib.rs"], "tc32")[0], {"build", "quality"})

    def test_one_product_runs_its_images_and_host_entries_only(self):
        run, host = selected(["products/efr32mg24/src/layout.rs"])
        self.assertEqual(run, {"build-efr32mg24", "fmt", HOST})
        self.assertTrue(host and all(n.startswith("EFR32MG24 product") for n in host), host)
        run, host = selected(["examples/esp32c6-sensor/src/main.rs"])
        self.assertEqual(run, {"build-esp32c6", "fmt"})
        self.assertEqual(host, set())

    def test_a_telink_change_runs_tc32_only(self):
        self.assertEqual(selected(["examples/telink-tlsr8258-sensor/src/main.rs"]), (set(), set()))
        self.assertEqual(selected(["examples/telink-tlsr8258-sensor/src/main.rs"], "tc32")[0], {"build", "quality"})
        self.assertEqual(selected(["tools/tlsr8258-firmware.sh"], "tc32")[0], {"build"})

    def test_an_unknown_path_runs_everything(self):
        self.assertEqual(selected(["some/new/dir/file.rs"])[0], every())
        self.assertEqual(selected(["some/new/dir/file.rs"], "tc32")[0], every("tc32"))
        self.assertEqual(len(selected(["newcrate/src/lib.rs"])[1]), len(cc.host_matrix()))

    def test_the_selection_and_the_root_manifest_run_everything(self):
        for f in ("Cargo.toml", "tools/ci-changes.py"):
            self.assertEqual(selected([f])[0], every(), f)
            self.assertEqual(selected([f], "tc32")[0], every("tc32"), f)

    def test_python_and_javascript_tools_run_in_the_checks_job_only(self):
        self.assertEqual(selected(["tools/test_flasher_site.py", "tools/test_flasher_dmax.mjs",
                                   "tools/test_ci_changes.py", "tools/ci-main-report.sh"]), (set(), set()))
        # tools/book_ru.py (the site's Russian book) imports the i18n checker.
        self.assertEqual(selected(["tools/docs_i18n_check.py"]), ({"deploy-site"}, set()))
        # A tool the image jobs run builds them.
        self.assertIn("build-esp32c6", selected(["tools/check-esp-image-layout.py"])[0])

    def test_a_crate_test_reading_a_file_outside_it_selects_its_jobs(self):
        # zigbee-zrhp's tests read the golden vectors next to the book page;
        # boards/esp-thread-br-h2's tests read tools/ncp-release/boards.json.
        run, _ = selected(["docs/book/src/advanced/host-protocol-vectors/messages.json"])
        self.assertTrue({"test", "deploy-site"} <= run, run)
        run, host = selected(["tools/ncp-release/boards.json"])
        self.assertIn("ESP Thread Border Router H2 board", host)
        self.assertTrue(all("ESP" in n or "ZBBridge" in n for n in host), host)
        self.assertNotIn("build-nrf52840", run)

    def test_a_crate_directory_read_as_data_selects_the_readers_jobs(self):
        # bootloaders/layout's tests check products/pb03f-kit/link/memory.x
        # against the PB-03F layout ("../../products/pb03f-kit", then
        # "link/memory.x"): not a dependency, but the `test` job reads it.
        self.assertIn("products/pb03f-kit", cc.crate_reads("bootloaders/layout"))
        self.assertIn("test", selected(["products/pb03f-kit/link/memory.x"])[0])
        # Its README is still no build's input.
        self.assertEqual(selected(["products/pb03f-kit/README.md"]), (set(), set()))
        # A path dependency the manifest names is not a data read.
        self.assertNotIn("zigbee-mac", cc.crate_reads("examples/esp32c6-sensor"))

    def test_an_include_str_target_is_read_even_if_it_is_markdown(self):
        reads = cc.crate_reads("vendor/embassy-stm32-wpan")
        self.assertIn("vendor/embassy-stm32-wpan/README.md", reads)
        self.assertIn("build-stm32wb", selected(["vendor/embassy-stm32-wpan/README.md"])[0])

    def test_the_lock_decides_which_optional_path_crates_an_image_builds(self):
        # zigbee-mac names every HAL as an optional path dependency; an ESP image
        # builds none of the EFR32 ones.
        self.assertNotIn("efr32s2-hal", cc.closure("examples/esp32c6-sensor"))
        self.assertIn("vendor/esp-hal", cc.closure("examples/esp32c6-sensor"))
        self.assertIn("efr32s2-hal", cc.closure("examples/efr32mg24-ncp"))
        self.assertNotIn("build-esp32c6", selected(["efr32s2-hal/src/lib.rs"])[0])


class WorkflowEdits(unittest.TestCase):
    OLD = "name: X\non:\n  push:\njobs:\n  a:\n    name: A\n    steps: []\n  b:\n    name: B\n    steps: []\n"

    def test_changed_jobs(self):
        self.assertEqual(cc.changed_jobs(self.OLD, self.OLD.replace("name: B", "name: B2")), {"b"})
        self.assertEqual(cc.changed_jobs(self.OLD, self.OLD + "  c:\n    name: C\n"), {"c"})
        self.assertIsNone(cc.changed_jobs(self.OLD, self.OLD.replace("push:", "pull_request:")))

    def test_a_ci_yml_edit_runs_the_jobs_it_edits(self):
        new = (ROOT / ".github/workflows/ci.yml").read_text()
        old = new.replace("cargo doc --workspace", "cargo doc  --workspace")

        def texts(path):
            return (old, new) if path.endswith("ci.yml") else unchanged(path)
        self.assertEqual(selected([".github/workflows/ci.yml"], texts=texts), ({"doc"}, set()))
        self.assertEqual(selected([".github/workflows/ci.yml"], "tc32", texts), (set(), set()))
        header = new.replace("CARGO_TERM_COLOR: always", "CARGO_TERM_COLOR: never")
        self.assertEqual(selected([".github/workflows/ci.yml"], texts=lambda p: (header, new))[0], every())
        self.assertEqual(selected([".github/workflows/ci.yml"], texts=lambda p: (None, new))[0], every())

    def test_a_host_matrix_edit_runs_the_entries_it_edits(self):
        new = (ROOT / ".github/standalone-host.toml").read_text()
        old = new.replace('features = "efr32mg21"\n', 'features = "efr32mg21,x"\n', 1)
        self.assertNotEqual(old, new)
        self.assertEqual(selected([".github/standalone-host.toml"], texts=lambda p: (old, new)),
                         ({HOST}, {"EFR32 Series 2 HAL (MG21)"}))


class Events(unittest.TestCase):
    def test_other_events_run_everything(self):
        for key in cc.SELECTED:
            out = io.StringIO()
            with contextlib.redirect_stdout(out), contextlib.redirect_stderr(io.StringIO()):
                cc.main([key, "--event", "push"])
            lines = dict(l.split("=", 1) for l in out.getvalue().splitlines())
            self.assertEqual(set(json.loads(lines["run"])), every(key))
            if key == "ci":
                self.assertEqual(json.loads(lines["standalone_host"]), cc.host_matrix())


class Workflows(unittest.TestCase):
    """Every job is gated by its own id, or always runs; nothing is skipped
    because a rule forgot it."""

    def test_every_job_is_gated_by_its_own_id(self):
        for key, wf in cc.SELECTED.items():
            for job, text in cc.jobs(wf).items():
                with self.subTest(workflow=wf, job=job):
                    if job in cc.ALWAYS:
                        self.assertIsNone(gate(text))
                        continue
                    self.assertRegex(text, r"\n    needs: (?:changes|\[changes,)")
                    if job == HOST:
                        self.assertIn("if: needs.changes.outputs.standalone_host != '[]'", text)
                        self.assertIn("include: ${{ fromJSON(needs.changes.outputs.standalone_host) }}", text)
                    else:
                        self.assertEqual(gate(text), job)

    def test_the_always_run_jobs(self):
        ci = cc.jobs("ci.yml")
        self.assertNotIn("needs:", ci["repo-checks"])
        self.assertNotIn("\n    if:", ci["repo-checks"])
        for key, wf in cc.SELECTED.items():
            changes = cc.jobs(wf)["changes"]
            self.assertIn(f"tools/ci-changes.py {key} --event", changes)
            self.assertIn("fetch-depth: 2", changes)

    def test_the_main_report_needs_every_job(self):
        for wf in cc.SELECTED.values():
            jobs = cc.jobs(wf)
            needs = re.search(r"\n    needs: \[([^\]]*)\]", jobs["main-report"]).group(1)
            self.assertEqual({n.strip() for n in needs.split(",")}, set(jobs) - {"main-report"}, wf)
            self.assertIn("tools/ci-main-report.sh", jobs["main-report"])

    def test_pull_requests_cancel_their_superseded_runs(self):
        for wf in (*cc.SELECTED.values(), "ncp-release.yml"):
            text = (cc.WORKFLOWS / wf).read_text()
            self.assertIn("format('pr-{0}', github.event.pull_request.number)", text, wf)
            self.assertIn("cancel-in-progress: ${{ github.event_name == 'pull_request' }}", text, wf)

    def test_no_path_filter_skips_a_selected_workflow(self):
        # A `paths:` filter would skip the fail-open selection for paths it omits.
        for wf in cc.SELECTED.values():
            on = (cc.WORKFLOWS / wf).read_text().split("\non:\n", 1)[1].split("\npermissions:", 1)[0]
            self.assertNotIn("paths", on, wf)

    def test_every_job_derives_its_inputs(self):
        for key in cc.SELECTED:
            for job, c in cc.workflow_claims(key).items():
                self.assertTrue(c.crates or c.paths, f"{key}: {job} names no crate or path")

    def test_every_path_a_job_names_selects_it(self):
        checked = 0
        for key, wf in cc.SELECTED.items():
            for job, text in cc.jobs(wf).items():
                if job in cc.ALWAYS or job == HOST:
                    continue
                code = "\n".join(l for l in text.splitlines() if not re.match(r"\s*(?:key:|#)", l))
                for tok in sorted(set(cc._TOKEN.findall(cc._unvar(code)))):
                    p = cc._prefix(tok, "")
                    if p is None or p not in cc.tracked():
                        continue
                    checked += 1
                    with self.subTest(job=job, path=p):
                        found, cls = cc.classify(p, key)
                        self.assertTrue(job in found or cls == "all", f"{job} names {p}")
        self.assertGreater(checked, 50)


class Drift(unittest.TestCase):
    """New crates, files and tests are classified, never silently skipped."""

    def test_every_crate_is_built_by_some_job(self):
        built = set()
        for key in cc.SELECTED:
            for c in cc.workflow_claims(key).values():
                built |= c.crates
        for c in cc.host_claims().values():
            built |= c.crates
        missing = sorted(set(cc.crates()) - built - set(cc.NOT_IN_CI))
        self.assertEqual(missing, [], "add a job (or NOT_IN_CI in tools/ci-changes.py)")
        self.assertEqual(sorted(set(cc.NOT_IN_CI) & built), [], "NOT_IN_CI names a crate a job builds")

    def test_every_tracked_file_is_classified(self):
        # A file nothing claims runs every job (fail open); keep the rules
        # complete instead: a job's input, or NO_BUILD.
        open_ = {p for files in (cc.FAIL_OPEN, *cc.DEFINES.values()) for p in files}
        unclassified = sorted(f for f in cc.tracked() if cc.classify(f, "ci")[1] == "all" and f not in open_)
        self.assertEqual(unclassified, [], "no job reads these, so they run every job: name them in a job "
                         "(or a crate's sources), or add them to NO_BUILD in tools/ci-changes.py")

    def test_every_no_build_pattern_matches_a_file(self):
        for p in cc.NO_BUILD:
            self.assertTrue(any(cc.match(f, (p,)) for f in cc.tracked()), p)

    def test_every_crate_read_selects_the_jobs_building_the_crate(self):
        checked = 0
        for key in cc.SELECTED:
            claims = {**cc.workflow_claims(key), **({f"{HOST}:{n}": c for n, c in cc.host_claims().items()}
                                                   if key == "ci" else {})}
            for job, c in claims.items():
                for crate in c.crates:
                    for p in cc.crate_reads(crate):
                        f = p if p in cc.tracked() else next((t for t in sorted(cc.tracked()) if t.startswith(p + "/")), None)
                        if f is None:
                            continue
                        checked += 1
                        self.assertIsNotNone(cc.claimed(c, f), f"{job} builds {crate}, which reads {p}")
        self.assertGreater(checked, 100)

    def test_rust_names_files_outside_crates_in_one_literal(self):
        # The scan follows "../../docs/x.json" and "tools/ncp-release/boards.json",
        # not root.join("tools").join("x"): a file outside every crate (a crate's
        # own files are its jobs' inputs anyway) must be named in one literal.
        data = {f.split("/")[0] for f in cc.tracked()
                if "/" in f and cc.owner(f) is None and not cc.match(f, cc.CRATE_NON_BUILD)}
        self.assertIn("docs", data)
        for d in cc.crates():
            for f in cc.crate_files(d):
                if f.endswith(".rs"):
                    for tok in re.findall(r'"((?:\.\./)*[A-Za-z0-9_.-]+)/?"', cc.code(f)):
                        self.assertNotIn(tok.rsplit("/", 1)[-1], data, f"{f}: {tok!r} joined at run time")

    def test_every_python_and_javascript_test_runs(self):
        # The always-run job runs them on every pull request; a test a gated
        # job runs is that job's input.
        texts = {(key, job): t for key, wf in cc.SELECTED.items() for job, t in cc.jobs(wf).items()}
        checks = texts[("ci", "repo-checks")]
        tests = [f for f in cc.tracked() if re.search(r"(^|/)test_[\w-]+\.(py|mjs)$", f)
                 and not f.startswith("vendor/") and "/tests/" not in f]
        self.assertGreater(len(tests), 15)
        for f in tests:
            name = f.rsplit("/", 1)[1]
            runners = [k for k, t in texts.items() if name in t]
            with self.subTest(test=f):
                self.assertTrue(runners, f"no job runs {f}")
                if name not in checks:
                    for key, job in runners:
                        self.assertIn(job, cc.classify(f, key)[0], f"{job} runs {f}")

    def test_the_host_matrix(self):
        entries = cc.host_matrix()
        self.assertEqual(len({e["name"] for e in entries}), len(entries))
        for e in entries:
            self.assertTrue((ROOT / e["manifest"]).is_file(), e["manifest"])
            self.assertTrue((ROOT / e["workspace"] / "Cargo.lock").is_file(), e["workspace"])
            self.assertLessEqual(set(e), {"name", "manifest", "workspace", "features", "clippy"})


class NcpRelease(unittest.TestCase):
    """ncp-release.yml's dry run keeps its `paths:` filter (the images are
    built by ci.yml); the filter names every NCP version source and every
    file the release tooling reads or the workflow runs."""

    def paths(self):
        on = (cc.WORKFLOWS / "ncp-release.yml").read_text().split("\non:\n", 1)[1].split("\npermissions:", 1)[0]
        return re.findall(r"\n\s+- (\S+)", on.split("pull_request:", 1)[1])

    def covered(self, f):
        return any(cc.match(f, (p,)) for p in self.paths())

    def test_the_version_sources(self):
        sys.path.insert(0, str(TOOLS / "ncp-release"))
        try:
            import esp_release
        finally:
            sys.path.pop(0)
        for directory, _, locks in esp_release.NCP_VERSION_SOURCES:
            for f in (f"{directory}/Cargo.toml", *locks):
                self.assertTrue(self.covered(f), f)

    def test_what_the_release_runs_and_reads(self):
        text = (cc.WORKFLOWS / "ncp-release.yml").read_text()
        named = set()
        for job, t in cc.jobs("ncp-release.yml").items():
            i = cc.job_inputs(t)
            named |= {p for p in i.paths if p in cc.tracked()}
        scripts = cc.Inputs()
        cc._scan_scripts({f for f in cc.tracked() if f.startswith("tools/ncp-release/")}, scripts)
        named |= {p for p in scripts.paths if p in cc.tracked()}
        # tools/mac-footprint.py's lab table (the images it can measure by
        # hand), imported by the stack gate: not what the release builds.
        lab = cc.Inputs()
        cc._scan_scripts({"tools/mac-footprint.py"}, lab)
        self.assertIn("tools/esp32-ncp-stack-gate.py", named)
        for f in sorted(named):
            o = cc.owner(f)
            # Sources of a crate ci.yml builds (stack gate tables) are not release inputs.
            if o and not f.endswith(("Cargo.toml", "Cargo.lock", ".py")) and f != "zigbee-zrhp/src/lib.rs":
                continue
            if f in lab.paths:
                continue
            with self.subTest(path=f):
                self.assertTrue(self.covered(f), f"ncp-release.yml reads {f}")
        self.assertIn("examples/esp32s31-ncp/Cargo.toml", text)


if __name__ == "__main__":
    unittest.main()
