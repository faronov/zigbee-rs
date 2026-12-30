#!/usr/bin/env python3
"""Which CI jobs a pull request needs (docs/book/src/reference/ci.md): its
changed files against the inputs of each job, derived from the workflows and
the Cargo manifests.

    tools/ci-changes.py ci   [--event E] [--files F...]   # run=[...], standalone_host=[...]
    tools/ci-changes.py tc32 [--event E] [--files F...]   # run=[...]
    tools/ci-changes.py explain [--files F...]            # which job each file selects, and why

Prints `key=value` lines (for $GITHUB_OUTPUT) and, on stderr, the file that
selected each job. Only a pull request is selected from: any other event
(a push to master, workflow_dispatch) runs every job. Without --files the
changed files are `git diff HEAD^1 HEAD` of the pull request's merge commit
(the checkout of a pull_request run, fetch-depth 2): what the pull request
changes on its base as it is now.

A job's inputs are derived, not listed:
  * the crates it builds: `working-directory:`, `cd`, `--manifest-path`,
    rust-cache `workspaces:`, `-p <package>`, `--workspace` (the root
    workspace's members), any path inside a crate it names (its `target/`);
  * the path crates each of them builds: the path packages its workspace's
    Cargo.lock reaches from it (path dependencies and [patch] crates, also
    through registry crates; not an optional dependency no feature enables);
  * the files a crate's sources, build script and .cargo/config.toml name
    outside the crate (`../` paths, repository-relative paths) and the files
    it includes (`include_str!`, `include_bytes!`), comments left out;
  * every other repository path the job names (scripts, link scripts,
    partition tables), and the paths those scripts name in turn.

The rules fail open: a changed file no job claims and no NO_BUILD pattern
names runs every job. tools/test_ci_changes.py checks that every tracked
file is classified, every crate is built by some job, and every job is
gated by its own id.
"""

from __future__ import annotations

import argparse
import ast
import fnmatch
import functools
import json
import os
import re
import subprocess
import sys
import tomllib
from dataclasses import dataclass, field
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
WORKFLOWS = ROOT / ".github" / "workflows"
HOST_MATRIX = ROOT / ".github" / "standalone-host.toml"

# Workflows whose jobs this selects; `changes` computes the selection, the
# jobs below always run (cheap, or they report on the others).
SELECTED = {"ci": "ci.yml", "tc32": "build-tc32.yml"}
ALWAYS = {"changes", "repo-checks", "main-report"}
# The job whose matrix is filtered per crate (.github/standalone-host.toml).
HOST_JOB = "standalone-host"
# Workflows and actions a job runs through `uses:`; their text is the job's.
CALLED = re.compile(r"uses: \./(\.github/(?:workflows/[\w.-]+\.ya?ml|actions/[\w.-]+))")

# A change to these runs every job: they define the selection, or every
# cargo command reads them (the root manifest is the workspace root of
# every crate without a [workspace] of its own).
FAIL_OPEN = ("Cargo.toml", "tools/ci-changes.py")
# Each selected workflow's own definition. A change runs the jobs whose text
# it changes (and the standalone-host entries it changes); a change outside
# the jobs (triggers, env, concurrency) runs every job. Without the base
# revision (`git show HEAD^1:<file>`), every job.
DEFINES = {
    "ci": (".github/workflows/ci.yml", ".github/standalone-host.toml"),
    "tc32": (".github/workflows/build-tc32.yml",),
}

# Crates no CI job builds, formats or tests (tools/test_ci_changes.py: every
# other crate is some job's input).
NOT_IN_CI = (
    # EFR32MG1 bring-up lab, built by hand (tools/efr32mg1-lab/README.md).
    "tools/efr32mg1-lab",
)

# No job reads these, unless a job claims one (a crate including its README,
# a test reading a book page): checked after the job inputs.
NO_BUILD = (
    "*.md", "docs/**", "LICENSE*", ".gitignore", "*/.gitignore",
    ".github/agents/**",
    # Their own workflows: ncp-release.yml (pull request `paths:`, its own
    # dry run), ncp-release-artifacts.yml and site-refresh.yml (no pull
    # request trigger). The ESP bootloader is rebuilt by its own, and the test
    # of tools/package-esp-ota.py (`repo-checks`) reads the binary.
    ".github/workflows/esp-bootloader.yml", "esp-ota/bootloader/**",
    ".github/workflows/ncp-release.yml", ".github/workflows/ncp-release-artifacts.yml",
    ".github/workflows/site-refresh.yml",
    # Python and JavaScript tools and tests that only the always-run
    # `repo-checks` job runs (it runs every tools/test_* file), and host-side
    # lab and release tools no build job runs.
    "tools/test_*.py", "tools/test_*.mjs", "tools/docs_i18n_check.py", "tools/ci-main-report.sh",
    "tools/ncp-release/**", "tools/bl702_ota.py", "tools/bl702_soak_monitor.py",
    "tools/cc26xx-rom-bsl.py", "tools/create-esp32-ota.py", "tools/gp_vectors.py",
    "tools/package-esp-ota.py",
    "tools/mac-footprint.py", "tools/mac-footprint-baseline.json", "tools/zrs_boot_ota.py",
    "tools/esp32h2-sleep-ram-check.py", "tools/zha-quirks/**", "tools/bl702-lab/**",
    "tools/bl702-image-tool/**", "tools/*-stack-gate.args", "tools/bl702-stack-gate.py",
    "products/esp32-zigbee-devkit/partitions/test_*.py",
    # Read by no build: the tc32 target specs predate the pinned TC32
    # toolchain's built-in target (examples/telink-tlsr8258-radio/README.md);
    # the loader key's PEM is for `imgtool verify` by hand.
    "targets/**", "bootloaders/keys/*.pub.pem",
    # Crates no job builds (NOT_IN_CI).
    *(f"{c}/**" for c in NOT_IN_CI),
    # Signing keys: read by ncp-release.yml (its own `paths:`) and by builds
    # only through files the crates name (bootloaders/keys is claimed).
    "keys/**",
)

# Files of a crate that no build reads (unless its sources include them).
CRATE_NON_BUILD = ("*.md", "LICENSE*", ".gitignore", "*.pdf", "*.png", "*.jpg", "*.svg")
# Sources scanned for the paths a crate reads.
SCANNED = (".rs", ".toml", ".x", ".ld", ".sh", ".py", ".json", ".cfg", ".mjs", ".js", ".args", ".layout")
DEP_TABLES = ("dependencies", "dev-dependencies", "build-dependencies")


# --- the repository -------------------------------------------------------------

@functools.cache
def tracked() -> frozenset[str]:
    out = subprocess.run(["git", "ls-files", "-z"], cwd=ROOT, check=True, capture_output=True).stdout
    return frozenset(p for p in out.decode().split("\0") if p and (ROOT / p).exists())


@functools.cache
def tracked_dirs() -> frozenset[str]:
    dirs = set()
    for f in tracked():
        parts = f.split("/")[:-1]
        for i in range(1, len(parts) + 1):
            dirs.add("/".join(parts[:i]))
    return frozenset(dirs)


def exists(p: str) -> bool:
    return p in tracked() or p in tracked_dirs()


def norm(p: str) -> str | None:
    """A repository-relative path (None: outside the repository)."""
    p = os.path.normpath(p).replace(os.sep, "/")
    if p == "." or p.startswith("../") or p == ".." or p.startswith("/"):
        return None
    return p


def match(path: str, patterns) -> str | None:
    for p in patterns:
        if fnmatch.fnmatchcase(path, p) or (p.endswith("/**") and path.startswith(p[:-2])):
            return p
        if "/" not in p and any(ch in p for ch in "*?[") and fnmatch.fnmatchcase(path.rsplit("/", 1)[-1], p):
            return p
    return None


def under(path: str, prefix: str) -> bool:
    return path == prefix or path.startswith(prefix + "/")


# --- crates ------------------------------------------------------------------

@dataclass
class Crate:
    dir: str
    name: str
    manifest: dict
    deps: set[str] = field(default_factory=set)  # path dependencies' directories (optional ones too)


@functools.cache
def crates() -> dict[str, Crate]:
    out = {}
    for f in sorted(tracked()):
        if f.rsplit("/", 1)[-1] != "Cargo.toml":
            continue
        d = f[: -len("/Cargo.toml")] if "/" in f else ""
        manifest = tomllib.loads((ROOT / f).read_text())
        if "package" not in manifest:
            continue
        out[d] = Crate(d, manifest["package"]["name"], manifest)
    for c in out.values():
        c.deps = _path_deps(c, out)
    return out


@functools.cache
def root_members() -> frozenset[str]:
    ws = tomllib.loads((ROOT / "Cargo.toml").read_text())["workspace"]
    return frozenset(ws["members"])


def workspace_root(d: str) -> str:
    """The directory of the manifest that is `d`'s workspace root: the root's
    for its members, else the nearest one with a [workspace] table, else its own."""
    if d in root_members():
        return ""
    parts = d.split("/")
    for i in range(len(parts), 0, -1):
        cand = "/".join(parts[:i])
        f = ROOT / cand / "Cargo.toml"
        if f.is_file() and "workspace" in tomllib.loads(f.read_text()):
            return cand
    return d


def _path_deps(c: Crate, all_crates: dict[str, Crate]) -> set[str]:
    m = c.manifest
    tables = [m.get(k, {}) for k in DEP_TABLES]
    for t in m.get("target", {}).values():
        tables += [t.get(k, {}) for k in DEP_TABLES]
    ws_dir = workspace_root(c.dir)
    ws = tomllib.loads((ROOT / ws_dir / "Cargo.toml").read_text())
    ws_deps = ws.get("workspace", {}).get("dependencies", {})
    out = set()

    def add(base: str, spec) -> None:
        if isinstance(spec, dict) and "path" in spec:
            p = norm(f"{base}/{spec['path']}" if base else spec["path"])
            if p is not None and p in all_crates and p != c.dir:
                out.add(p)

    for table in tables:
        for name, spec in table.items():
            if isinstance(spec, dict) and spec.get("workspace"):
                add(ws_dir, ws_deps.get(spec.get("package", name), {}))
            else:
                add(c.dir, spec)
    return out


@functools.cache
def owner(path: str) -> str | None:
    """The innermost crate whose directory holds `path`."""
    parts = path.split("/")[:-1]
    for i in range(len(parts), 0, -1):
        d = "/".join(parts[:i])
        if d in crates():
            return d
    return None


@functools.cache
def _files_by_crate() -> dict[str, tuple[str, ...]]:
    out: dict[str, list[str]] = {}
    for f in sorted(tracked()):
        o = owner(f)
        if o is not None:
            out.setdefault(o, []).append(f)
    return {d: tuple(fs) for d, fs in out.items()}


def crate_files(d: str) -> tuple[str, ...]:
    return _files_by_crate().get(d, ())


def _unvar(text: str) -> str:
    """`$ROOT/tools/x`, `${DIR}/x`, `${{ github.workspace }}/x` -> ` tools/x`, ` x`."""
    return re.sub(r"\$(?:\{\{[^}]*\}\}|\{[A-Za-z_]\w*\}|[A-Za-z_]\w*)/", " ", text)


def code(path: str) -> str:
    """A source file without its comments (and, for Python, only its string
    constants that are not docstrings, `ROOT / "a" / "b"` joined as `a/b`):
    a path named in a comment is not read."""
    text = (ROOT / path).read_text(errors="ignore")
    if path.endswith(".py"):
        return "\n".join(_py_strings(text))
    if path.endswith((".rs", ".js", ".mjs")):
        text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
        return "\n".join(l for l in text.splitlines() if not l.lstrip().startswith("//"))
    if path.endswith((".x", ".ld")):
        return re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    return "\n".join(l for l in text.splitlines() if not l.lstrip().startswith("#"))


def _py_strings(text: str) -> list[str]:
    try:
        tree = ast.parse(text)
    except SyntaxError:
        return [text]
    docs = set()
    for node in ast.walk(tree):
        if isinstance(node, (ast.Module, ast.ClassDef, ast.FunctionDef, ast.AsyncFunctionDef)):
            body = node.body
            if body and isinstance(body[0], ast.Expr) and isinstance(body[0].value, ast.Constant):
                docs.add(id(body[0].value))
    out = []
    for node in ast.walk(tree):
        if isinstance(node, ast.BinOp) and isinstance(node.op, ast.Div):
            parts, n = [], node
            while isinstance(n, ast.BinOp) and isinstance(n.op, ast.Div):
                parts.append(n.right)
                n = n.left
            parts.append(n)
            strs = [x.value for x in reversed(parts) if isinstance(x, ast.Constant) and isinstance(x.value, str)]
            if len(strs) > 1:
                out.append(" " + "/".join(strs) + " ")
        elif isinstance(node, ast.Constant) and isinstance(node.value, str) and id(node) not in docs:
            out.append(" " + node.value + " ")
        elif isinstance(node, (ast.Import, ast.ImportFrom)):
            names = [a.name for a in node.names] if isinstance(node, ast.Import) else [node.module or ""]
            out += [f" {n.replace('.', '/')}.py " for n in names if n]
    return out


_INCLUDE = re.compile(r'include_(?:str|bytes)!\(\s*"([^"]+)"')
_DOTDOT = re.compile(r'(?:^|[\s"\'(=,:])(/?(?:\.\./)+[A-Za-z0-9_./-]*)')
_QUOTED = re.compile(r'["\']((?:\./)?[A-Za-z0-9_.-]+(?:/[A-Za-z0-9_.-]+)+)["\']')


def _resolve_read(token: str, bases: list[str], skip_dirs_of: str | None = None) -> str | None:
    """A path a source names, relative to one of `bases`; None unless it is a
    tracked file or a tracked directory below the top level (not an ancestor
    of the crate, which is a prefix joined with more segments at run time)."""
    token = token.strip().rstrip("/").lstrip("/") if token.startswith("/..") else token.strip().rstrip("/")
    for base in bases:
        p = norm(f"{base}/{token}" if base else token)
        if p is None or not exists(p):
            continue
        if p in tracked():
            return p
        if "/" in p and not (skip_dirs_of and under(skip_dirs_of, p)):
            return p
    return None


@functools.cache
def crate_reads(d: str) -> frozenset[str]:
    """Files and directories crate `d`'s sources name outside it, and the
    non-build files (README.md) they include."""
    out = set()
    for f in crate_files(d):
        if not f.endswith(SCANNED) or f.endswith("Cargo.lock"):
            continue
        text = code(f)
        fdir = f.rsplit("/", 1)[0] if "/" in f else ""
        for inc in _INCLUDE.findall(text):
            p = _resolve_read(inc, [fdir, d])
            if p:
                out.add(p)
        for tok in _DOTDOT.findall(text):
            p = _resolve_read(tok, [d, fdir], skip_dirs_of=d)
            if p and not under(p, d):
                out.add(p)
        for tok in _QUOTED.findall(text):
            p = _resolve_read(tok, [""])
            if p and not under(p, d) and "/" in p:
                out.add(p)
    # A crate's directory the manifest names (a path dependency, a [patch],
    # optional or not) is a dependency: in the closure when the lock has it.
    # Any other crate directory is read as data (bootloaders/layout's tests
    # read products/pb03f-kit/link/memory.x through "../../products/pb03f-kit"):
    # the reader's jobs claim it.
    deps = closure(d) | _manifest_closure(d)
    return frozenset(p for p in out if p not in crates() or p not in deps)


@functools.cache
def lock_graph(ws_dir: str) -> tuple[dict[str, set[str]], frozenset[str]] | None:
    """A workspace's Cargo.lock: each package name -> the names it depends on,
    and the names of its path packages (no `source`). None: no lock."""
    lock = ROOT / ws_dir / "Cargo.lock"
    if not lock.is_file():
        return None
    graph: dict[str, set[str]] = {}
    paths = set()
    for p in tomllib.loads(lock.read_text()).get("package", []):
        graph.setdefault(p["name"], set()).update(d.split(" ", 1)[0] for d in p.get("dependencies", []))
        if "source" not in p:
            paths.add(p["name"])
    return graph, frozenset(paths)


@functools.cache
def _manifest_closure(d: str) -> frozenset[str]:
    """`d`, its path dependencies (optional ones too) and every [patch] crate
    of its workspace, recursively."""
    ws_dir = workspace_root(d)
    ws = tomllib.loads((ROOT / ws_dir / "Cargo.toml").read_text())
    patched = set()
    for registry in ws.get("patch", {}).values():
        for spec in registry.values():
            if isinstance(spec, dict) and "path" in spec:
                p = norm(f"{ws_dir}/{spec['path']}" if ws_dir else spec["path"])
                if p in crates():
                    patched.add(p)
    out, todo = {d, *patched}, [d, *patched]
    while todo:
        for dep in crates()[todo.pop()].deps:
            if dep not in out:
                out.add(dep)
                todo.append(dep)
    return frozenset(out)


@functools.cache
def closure(d: str) -> frozenset[str]:
    """Crate `d` and the path crates it builds: the path packages its
    workspace's Cargo.lock reaches from it (path dependencies, [patch]
    crates, through registry crates too; an optional dependency no feature
    enables is not in the lock). Without a lock: every path dependency and
    [patch] crate."""
    candidates = _manifest_closure(d)
    lock = lock_graph(workspace_root(d))
    if lock is None or crates()[d].name not in lock[0]:
        return candidates
    graph, paths = lock
    seen, todo = {crates()[d].name}, [crates()[d].name]
    while todo:
        for n in graph.get(todo.pop(), ()):
            if n not in seen:
                seen.add(n)
                todo.append(n)
    return frozenset({d} | {c for c in candidates if crates()[c].name in seen and crates()[c].name in paths})


# --- workflows -----------------------------------------------------------------

def jobs(workflow: str) -> dict[str, str]:
    """A workflow's jobs: id -> its text."""
    return jobs_of((WORKFLOWS / workflow).read_text())


def jobs_of(text: str) -> dict[str, str]:
    text = text.split("\njobs:\n", 1)[1]
    indent = re.search(r"(?m)^( +)[a-z0-9_-]+:$", text).group(1)
    parts = re.split(rf"\n(?=(?:{indent}#[^\n]*\n)*{indent}[a-z0-9_-]+:\n)", "\n" + text)
    out = {}
    for p in parts:
        m = re.search(rf"(?m)^{indent}([a-z0-9_-]+):$", p)
        if m:
            out[m.group(1)] = p
    return out


def changed_jobs(old: str, new: str) -> set[str] | None:
    """The jobs whose text differs between two revisions of a workflow (new
    jobs too); None when anything outside the jobs differs."""
    if old.split("\njobs:\n", 1)[0] != new.split("\njobs:\n", 1)[0]:
        return None
    before, after = jobs_of(old), jobs_of(new)
    return {j for j, t in after.items() if before.get(j, "").strip() != t.strip()}


def changed_entries(old: str, new: str) -> set[str]:
    """The standalone-host entries (names) a change of its TOML adds or edits."""
    before = {e["name"]: e for e in tomllib.loads(old).get("include", [])}
    return {e["name"] for e in tomllib.loads(new)["include"] if before.get(e["name"]) != e}


def revisions(path: str) -> tuple[str | None, str]:
    """`path` at HEAD^1 (the pull request's base; None: not there) and now."""
    r = subprocess.run(["git", "show", f"HEAD^1:{path}"], cwd=ROOT, capture_output=True, text=True)
    return (r.stdout if r.returncode == 0 else None), (ROOT / path).read_text()


def _matrix_values(text: str) -> dict[str, list[str]]:
    vals: dict[str, list[str]] = {}
    m = re.search(r"\n(\s+)matrix:\n(.*?)\n\1(?:steps|runs-on|name|env|timeout-minutes|outputs):", text, re.S)
    if not m:
        return vals
    for k, v in re.findall(r"^[\s-]*([A-Za-z_][\w-]*):[ \t]*(.+)$", m.group(2), re.M):
        v = v.split(" #", 1)[0].strip()
        items = [x.strip().strip("\"'") for x in v[1:-1].split(",")] if v.startswith("[") else [v.strip("\"'")]
        vals.setdefault(k, []).extend(i for i in items if i)
    return vals


def _expand(text: str) -> str:
    """The job's text with each `${{ matrix.K }}` path written once per value."""
    vals = _matrix_values(text)

    def expand_line(line: str) -> str:
        keys = re.findall(r"\$\{\{\s*matrix\.([\w-]+)\s*\}\}", line)
        if not keys:
            return line
        lines = [line]
        for k in dict.fromkeys(keys):
            lines = [re.sub(rf"\$\{{\{{\s*matrix\.{k}\s*\}}\}}", v, l) for l in lines for v in vals.get(k, [""])]
        return "\n".join(lines)

    return "\n".join(expand_line(l) for l in text.splitlines())


_TOKEN = re.compile(r"(?<![\w$:/.-])((?:\./|(?:\.\./)+)?[A-Za-z0-9_.*-]+(?:/[A-Za-z0-9_.*-]*)+)")
_SCRIPT = (".sh", ".py", ".mjs", ".js", ".args")


def _prefix(token: str, base: str) -> str | None:
    """The longest tracked prefix of a path a job names, from `base` (a glob
    is kept as a pattern when its literal directory exists)."""
    p = norm(f"{base}/{token}" if base else token)
    if p is None:
        return None
    parts = p.split("/")
    if any(ch in p for ch in "*?["):
        lit = []
        for part in parts:
            if any(ch in part for ch in "*?["):
                break
            lit.append(part)
        d = "/".join(lit)
        return p if lit and exists(d) and (d in crates() or "/" in d or len(parts) > len(lit) + 1) else None
    for i in range(len(parts), 0, -1):
        cand = "/".join(parts[:i])
        if exists(cand):
            if cand in tracked() or cand in crates() or "/" in cand:
                return cand
            return None
    return None


@dataclass
class Inputs:
    crates: set[str] = field(default_factory=set)  # crates built (closure taken)
    paths: set[str] = field(default_factory=set)  # files and directories read
    root_workspace: bool = False  # resolves the root workspace (Cargo.lock, members' manifests)


def _is_script(p: str) -> bool:
    if p not in tracked():
        return False
    if p.endswith(_SCRIPT):
        return True
    return "." not in p.rsplit("/", 1)[-1] and (ROOT / p).read_bytes()[:2] == b"#!"


def _scan_scripts(paths: set[str], inputs: Inputs, depth: int = 0) -> None:
    """Paths the scripts a job runs name in turn (root- or script-relative,
    outside comments and docstrings): files, and directories below the top
    level that are not crates (a script naming a crate reads its build
    output; the job's own text names the crates it builds)."""
    if depth > 4:
        return
    for s in sorted(paths):
        if not _is_script(s):
            continue
        text = _unvar(code(s))
        sdir = s.rsplit("/", 1)[0] if "/" in s else ""
        tokens = set(_TOKEN.findall(text)) | set(re.findall(r"(?<![\w/.-])([\w-]+\.(?:py|sh|args|json|csv|x))\b", text))
        new = set()
        for tok in tokens:
            for base in ("", sdir):
                p = _prefix(tok, base)
                if p is None or p == s or p in crates() or p in inputs.paths:
                    continue
                inputs.paths.add(p)
                new.add(p)
        _scan_scripts(new, inputs, depth + 1)


@functools.cache
def packages() -> dict[str, list[str]]:
    out: dict[str, list[str]] = {}
    for d, c in crates().items():
        out.setdefault(c.name, []).append(d)
    return out


def job_inputs(text: str) -> Inputs:
    """What a job's text names: the crates it builds and the paths it reads."""
    inputs = Inputs()
    called = CALLED.findall(text)
    for path in called:
        if "/actions/" in path:
            path += "/action.yml"
        inputs.paths.add(path)
        more = (ROOT / path).read_text()
        called += CALLED.findall(more)
        text += "\n" + more
    text = _expand(text)
    lines = [l for l in text.splitlines() if not re.match(r"\s*(?:key:|#)", l)]
    text = _unvar("\n".join(lines))
    bases = {""}
    for d in re.findall(r"working-directory:\s*([^\s#]+)", text):
        bases.add(d)
    for block in re.findall(r"workspaces:\s*(\|?)\s*\n?((?:\s+[^\s:]+\n)+|[^\n]+)", text):
        bases.update(w.strip() for w in block[1].split() if w.strip())
    for d in re.findall(r"\bcd ([A-Za-z0-9_./-]+)", text):
        bases.add(d)
    for b in list(bases):
        if b.startswith(".."):
            bases.discard(b)
            bases.update(x for x in (norm(f"{o}/{b}") for o in list(bases) if o) if x and exists(x))
    for b in bases:
        if b in crates():
            inputs.crates.add(b)
    for tok in _TOKEN.findall(text):
        if tok.startswith("$") or "://" in tok:
            continue
        for base in sorted(bases):
            if tok.startswith("../") and not base:
                continue
            p = _prefix(tok, base)
            if p is None:
                continue
            if p in crates():
                inputs.crates.add(p)
            elif p.endswith("/Cargo.toml") and p[: -len("/Cargo.toml")] in crates():
                inputs.crates.add(p[: -len("/Cargo.toml")])
            else:
                inputs.paths.add(p)
    for name in re.findall(r"(?:\s-p|--package)\s+([A-Za-z0-9_-]+)", text):
        for d in packages().get(name, []):
            inputs.crates.add(d)
    if re.search(r"cargo[^\n]*\s--workspace\b|cargo[^\n]*\bfmt --all\b", text):
        inputs.crates.update(root_members())
    if inputs.crates & root_members():
        inputs.root_workspace = True
    _scan_scripts(set(inputs.paths), inputs)
    return inputs


@dataclass
class Claims:
    crates: frozenset[str]  # every crate in the closure
    paths: frozenset[str]  # files and directories, read whole; globs

    def __post_init__(self):
        self.literal = frozenset(p for p in self.paths if not any(ch in p for ch in "*?["))
        self.globs = tuple(sorted(self.paths - self.literal))


def claims(inputs: Inputs) -> Claims:
    built = set()
    for c in inputs.crates:
        built |= closure(c)
    paths = set(inputs.paths)
    for c in built:
        paths |= crate_reads(c)
    if inputs.root_workspace or built & root_members():
        paths.add("Cargo.lock")
        paths |= {f"{m}/Cargo.toml" for m in root_members()}
    return Claims(frozenset(built), frozenset(paths))


def claimed(c: Claims, path: str) -> str | None:
    """Why a job with claims `c` reads `path` (None: it does not)."""
    parts = path.split("/")
    for i in range(len(parts), 0, -1):
        prefix = "/".join(parts[:i])
        if prefix in c.literal:
            # A crate directory read as data: not its README or licence.
            if prefix in crates() and match(path[len(prefix) + 1:], CRATE_NON_BUILD):
                continue
            return prefix
    for p in c.globs:
        if match(path, (p,)):
            return p
    o = owner(path)
    if o is not None and o in c.crates and not match(path[len(o) + 1:], CRATE_NON_BUILD):
        return f"crate {o}"
    return None


@functools.cache
def workflow_claims(key: str) -> dict[str, Claims]:
    """Each gated job of a workflow -> its claims."""
    out = {}
    for job, text in jobs(SELECTED[key]).items():
        if job in ALWAYS:
            continue
        if job == HOST_JOB:
            continue
        out[job] = claims(job_inputs(text))
    return out


def host_matrix() -> list[dict]:
    return tomllib.loads(HOST_MATRIX.read_text())["include"]


@functools.cache
def host_claims() -> dict[str, Claims]:
    """Each standalone-host entry (by name) -> its claims."""
    out = {}
    text = jobs("ci.yml")[HOST_JOB]
    base = job_inputs(text)
    for e in host_matrix():
        crate = e["manifest"][: -len("/Cargo.toml")]
        out[e["name"]] = claims(Inputs({crate}, set(base.paths), crate in root_members()))
    return out


# --- selection -----------------------------------------------------------------

def _claims_of(key: str, path: str) -> dict[str, str]:
    found = {j: why for j, c in workflow_claims(key).items() if (why := claimed(c, path))}
    if key == "ci":
        found |= {f"{HOST_JOB}:{n}": why for n, c in host_claims().items() if (why := claimed(c, path))}
    return found


def classify(path: str, key: str) -> tuple[dict[str, str], str]:
    """The jobs of workflow `key` that `path` selects (job -> why) and its
    class: `jobs` (a job of some selected workflow reads it; maybe none of
    this one), `none` (NO_BUILD), or `all` (FAIL_OPEN, or nothing claims it)."""
    if match(path, FAIL_OPEN) or path in DEFINES[key]:
        return {}, "all"
    if any(path in files for files in DEFINES.values()):
        return {}, "none"
    found = _claims_of(key, path)
    if found or any(_claims_of(k, path) for k in SELECTED if k != key):
        return found, "jobs"
    if match(path, NO_BUILD):
        return {}, "none"
    return {}, "all"


def _defined(path: str, every: list[str], texts=revisions) -> list[str]:
    """The jobs a change to a workflow's own definition `path` runs."""
    old, new = texts(path)
    if old is None:
        return every
    if path == HOST_MATRIX.relative_to(ROOT).as_posix():
        try:
            return [f"{HOST_JOB}:{n}" for n in changed_entries(old, new)]
        except (tomllib.TOMLDecodeError, KeyError):
            return every
    changed = changed_jobs(old, new)
    if changed is None:
        return every
    out = [j for j in every if j in changed or (j.startswith(f"{HOST_JOB}:") and HOST_JOB in changed)]
    # A job new or edited that this selection does not know (it fails open).
    return every if changed - set(every) - ALWAYS - {HOST_JOB} else out


def select(files: list[str], key: str, texts=revisions) -> tuple[dict[str, str], list[dict]]:
    """The jobs to run (job -> the file that selected it) and the
    standalone-host entries (for ci.yml)."""
    every = list(workflow_claims(key)) + ([f"{HOST_JOB}:{e['name']}" for e in host_matrix()] if key == "ci" else [])
    picked: dict[str, str] = {}
    for f in files:
        found, cls = classify(f, key)
        if cls == "all" and f in DEFINES[key]:
            found = dict.fromkeys(_defined(f, every, texts), "")
        elif cls == "all":
            found = dict.fromkeys(every, "")
        for j in found:
            picked.setdefault(j, f)
    entries = [e for e in host_matrix() if f"{HOST_JOB}:{e['name']}" in picked] if key == "ci" else []
    jobs_run = {j: why for j, why in picked.items() if not j.startswith(f"{HOST_JOB}:")}
    if entries:
        jobs_run[HOST_JOB] = picked[f"{HOST_JOB}:{entries[0]['name']}"]
    return jobs_run, entries


# --- command line --------------------------------------------------------------

def changed_files() -> list[str]:
    out = subprocess.run(["git", "diff", "--name-only", "--no-renames", "HEAD^1", "HEAD"],
                         cwd=ROOT, check=True, capture_output=True, text=True).stdout
    return [line for line in out.splitlines() if line]


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("workflow", choices=(*SELECTED, "explain"))
    parser.add_argument("--event", default="pull_request")
    parser.add_argument("--files", nargs="*", help="changed files (default: git diff HEAD^1 HEAD)")
    args = parser.parse_args(argv)
    files = args.files if args.files is not None else (changed_files() if args.event == "pull_request" else [])

    if args.workflow == "explain":
        for f in files:
            for key in SELECTED:
                found, cls = classify(f, key)
                what = {"all": "every job", "none": "no job"}.get(cls) or ", ".join(f"{j} ({w})" for j, w in sorted(found.items()))
                print(f"{f} [{key}]: {what}")
        return 0

    key = args.workflow
    if args.event != "pull_request":
        run = {j: args.event for j in workflow_claims(key)}
        if key == "ci":
            run[HOST_JOB] = args.event
        entries = host_matrix() if key == "ci" else []
    else:
        print(f"{len(files)} changed files", file=sys.stderr)
        run, entries = select(files, key)
    print("run=" + json.dumps(sorted(run), separators=(",", ":")))
    if key == "ci":
        print("standalone_host=" + json.dumps(entries, separators=(",", ":")))
    for j in workflow_claims(key) | ({HOST_JOB: None} if key == "ci" else {}):
        extra = f", {len(entries)} of {len(host_matrix())} crates" if j == HOST_JOB and j in run else ""
        print(f"  {j}: {'run (' + run[j] + extra + ')' if j in run else 'skip'}", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
