#!/usr/bin/env python3
"""Signs a release's `release-manifest.json` and its image statements (Ed25519, OpenSSL 3).

The release key (docs/release-signing.md) signs two things:

- `release-manifest.json.sig`: a JSON object over the manifest's exact
  bytes, which name every file's SHA-256 (the updater's online install,
  Home Assistant and the web flasher verify it):

      {"alg": "ed25519", "key_id": "<16 hex digits>", "signature": "<base64>"}

  `key_id` is the first 8 bytes of the SHA-256 of the raw 32-byte public
  key (as zdef's catalog key ids).
- with `--images`, `image-signatures.json`: one signed statement per file
  the manifest lists (`hub_update::statement`), for the hub's updaters
  that take uploads and cannot hold the whole manifest (`firmware/begin`,
  `ncp/update/begin`):

      zigbee-rs-release-image 1
      repository faronov/zigbee-rs-hub
      tag hub-v0.6.0
      board thread-br-s3-hub-4mb
      role app
      name tbr-hub-0.6.0-4mb-app.bin
      size 2976368
      sha256 <64 hex digits>

  Files of `boards[].files.<role>` (`fw_update.file`: role `fw_update`),
  `<list>[].file` (role `file`: `gecko_images`), `<list>[].files.<role>`
  (`ti_images`, `nrf_images`) and `extra_files[]` (board `-`, role
  `extra`); when the manifest names a full manifest (`extra_files` role
  `full release manifest`: the hub's releases from 0.7.1 on,
  tools/release-images.py), also every file that one lists, after its
  size and SHA-256 are checked against the entry.

With `--sums` the new files' lines go into SHA256SUMS. `--verify` checks
the signature with the trusted public keys (`--pubkey`, repeatable: the
current and the next key) and, when `image-signatures.json` is there (or
`--require-images`), every statement: signed by a trusted key, naming
exactly the manifest's files. The release workflows (hub-release.yml here,
ncp-release.yml in faronov/zigbee-rs, which carries a copy of this file)
sign in their protected `release-signing` environment and verify again
before publishing.

This file is a copy of faronov/zigbee-rs-hub `tools/sign-manifest.py`
(keep them identical; `tools/test_sign_manifest.py` here and there share
the statement test vector). Here: `ncp-release.yml` and the web flasher's
site build (`tools/flasher_site.py`) use it.

    tools/ncp-release/sign_manifest.py --key key.pem --manifest dist/release-manifest.json --images [--sums dist/SHA256SUMS]
    tools/ncp-release/sign_manifest.py --verify --pubkey keys/release-manifest-ed25519.pub.pem [--pubkey keys/release-manifest-ed25519-2.pub.pem] --manifest dist/release-manifest.json [--require-images]
    tools/ncp-release/sign_manifest.py --pubkey-hex --pubkey keys/release-manifest-ed25519.pub.pem   # the raw public key (hex; Home Assistant's anchor)
    tools/ncp-release/sign_manifest.py --key-id --pubkey keys/release-manifest-ed25519.pub.pem
"""

from __future__ import annotations

import argparse
import base64
import functools
import hashlib
import json
import os
import re
import subprocess
import sys
import tempfile
from pathlib import Path

OPENSSL = os.environ.get("OPENSSL", "openssl")
SIG_SUFFIX = ".sig"
IMAGES = "image-signatures.json"
MAGIC = "zigbee-rs-release-image 1"
NO_BOARD = "-"
VALUE = re.compile(r"^[A-Za-z0-9._+/-]{1,200}$")


class SignError(Exception):
    pass


def _run(args: list[str], data: bytes | None = None) -> bytes:
    p = subprocess.run([OPENSSL, *args], input=data, capture_output=True)
    if p.returncode != 0:
        raise SignError(f"openssl {' '.join(args[:2])}: {p.stderr.decode(errors='replace').strip()}")
    return p.stdout


def raw_public_key(key: Path, public: bool = False) -> bytes:
    """The raw 32-byte Ed25519 public key of a PEM private (or public) key."""
    der = _run(["pkey", *(["-pubin"] if public else []), "-in", str(key), "-pubout", "-outform", "DER"])
    # SubjectPublicKeyInfo of Ed25519: a 12-byte prefix, then the key.
    if len(der) != 44 or not der.startswith(bytes.fromhex("302a300506032b6570032100")):
        raise SignError(f"{key}: not an Ed25519 key")
    return der[12:]


def key_id(raw: bytes) -> str:
    return hashlib.sha256(raw).digest()[:8].hex()


@functools.lru_cache(maxsize=None)
def _public_key_id(pub: Path) -> str:
    return key_id(raw_public_key(pub, public=True))


def sign_bytes(key: Path, data: bytes, kid: str | None = None) -> dict:
    with tempfile.TemporaryDirectory() as d:
        msg = Path(d, "msg")
        msg.write_bytes(data)
        sig = _run(["pkeyutl", "-sign", "-inkey", str(key), "-rawin", "-in", str(msg)])
    if len(sig) != 64:
        raise SignError(f"openssl gave a {len(sig)}-byte signature")
    return {"alg": "ed25519", "key_id": kid or key_id(raw_public_key(key)), "signature": base64.b64encode(sig).decode()}


def sign(key: Path, manifest: Path) -> dict:
    return sign_bytes(key, manifest.read_bytes())


def verify_bytes(pubkeys: list[Path], data: bytes, s: dict, what: str) -> str:
    """The key id of a valid signature `s` of `data` by one of `pubkeys`; raises otherwise."""
    if not isinstance(s, dict) or s.get("alg") != "ed25519":
        raise SignError(f"{what}: algorithm {s.get('alg') if isinstance(s, dict) else s!r}")
    by_id = {_public_key_id(p): p for p in pubkeys}
    pub = by_id.get(s.get("key_id"))
    if pub is None:
        raise SignError(f"{what}: key {s.get('key_id')}, not a trusted one ({', '.join(by_id) or 'none'})")
    try:
        raw = base64.b64decode(s["signature"], validate=True)
    except (KeyError, ValueError) as e:
        raise SignError(f"{what}: no base64 signature") from e
    with tempfile.TemporaryDirectory() as d:
        sig, msg = Path(d, "sig"), Path(d, "msg")
        sig.write_bytes(raw)
        msg.write_bytes(data)
        try:
            _run(["pkeyutl", "-verify", "-pubin", "-inkey", str(pub), "-rawin", "-in", str(msg), "-sigfile", str(sig)])
        except SignError as e:
            raise SignError(f"{what}: the signature does not verify") from e
    return s["key_id"]


def verify(pubkey: Path | list[Path], manifest: Path, sigfile: Path) -> str:
    """The key id of a valid manifest signature; raises otherwise."""
    keys = pubkey if isinstance(pubkey, list) else [pubkey]
    return verify_bytes(keys, manifest.read_bytes(), json.loads(sigfile.read_text()), str(sigfile))


def statement_text(repository: str, tag: str, board: str, role: str, name: str, size: int, sha256: str) -> str:
    fields = {"repository": repository, "tag": tag, "board": board, "role": role, "name": name}
    for k, v in fields.items():
        if not isinstance(v, str) or not VALUE.match(v):
            raise SignError(f"statement: bad {k} {v!r}")
    if not isinstance(size, int) or size < 0 or size > 0xFFFFFFFF or not re.fullmatch(r"[0-9a-f]{64}", str(sha256)):
        raise SignError(f"statement: {name}: bad size or sha256")
    return (f"{MAGIC}\nrepository {repository}\ntag {tag}\nboard {board}\nrole {role}\n"
            f"name {name}\nsize {size}\nsha256 {sha256}\n")


def manifest_files(manifest: dict) -> list[tuple[str, str, dict]]:
    """(board, role, file entry) of every file the manifest lists."""
    out = []

    def is_file(x) -> bool:
        return isinstance(x, dict) and {"name", "size", "sha256"} <= x.keys()

    for key, items in manifest.items():
        if not isinstance(items, list):
            continue
        for item in items:
            if key == "extra_files":
                if is_file(item):
                    out.append((NO_BOARD, "extra", item))
                continue
            if not isinstance(item, dict) or not isinstance(item.get("id"), str):
                continue
            for role, f in (item.get("files") or {}).items():
                if is_file(f):
                    out.append((item["id"], role, f))
            if is_file(item.get("file")):
                out.append((item["id"], "file", item["file"]))
            fw = item.get("fw_update")
            if isinstance(fw, dict) and is_file(fw.get("file")):
                out.append((item["id"], "fw_update", fw["file"]))
    return out


def statements(manifest: dict) -> list[dict]:
    """The unsigned statements of a manifest's files: {board, role, name, statement}."""
    repo, tag = manifest.get("repository"), manifest.get("tag")
    seen, out = set(), []
    for board, role, f in manifest_files(manifest):
        text = statement_text(repo, tag, board, role, f["name"], f["size"], f["sha256"])
        if text not in seen:
            seen.add(text)
            out.append({"board": board, "role": role, "name": f["name"], "statement": text})
    return out


# The full manifest a signed one names (tools/release-images.py FULL_MANIFEST): its files get statements too.
FULL_ROLE = "full release manifest"


def full_manifest(manifest: Path, m: dict) -> dict | None:
    """The full manifest `m` (read from `manifest`) names in `extra_files`, checked against its size and SHA-256
    there; `None` when it names none (a release from before the split)."""
    entry = next((f for f in m.get("extra_files") or [] if isinstance(f, dict) and f.get("role") == FULL_ROLE), None)
    if entry is None:
        return None
    path = manifest.with_name(str(entry.get("name")))
    if not path.is_file():
        raise SignError(f"{manifest}: names {entry.get('name')}, which is not there")
    data = path.read_bytes()
    if len(data) != entry.get("size") or hashlib.sha256(data).hexdigest() != entry.get("sha256"):
        raise SignError(f"{path}: not the file {manifest.name} names (size or SHA-256)")
    full = json.loads(data)
    if full.get("tag") != m.get("tag") or full.get("repository") != m.get("repository"):
        raise SignError(f"{path}: another release than {manifest.name}'s")
    return full


def release_statements(manifest: Path) -> tuple[dict, list[dict]]:
    """The signed manifest and the statements of every file it and its full manifest list."""
    m = json.loads(manifest.read_text())
    out = statements(m)
    full = full_manifest(manifest, m)
    if full is not None:
        seen = {s["statement"] for s in out}
        out += [s for s in statements(full) if s["statement"] not in seen]
    return m, out


def sign_images(key: Path, manifest: Path) -> dict:
    m, todo = release_statements(manifest)
    kid = key_id(raw_public_key(key))
    images = [{**s, "signature": sign_bytes(key, s["statement"].encode(), kid)} for s in todo]
    return {"format": 1, "repository": m.get("repository"), "tag": m.get("tag"), "images": images}


def verify_images(pubkeys: list[Path], manifest: Path, images: Path) -> tuple[int, set[str]]:
    """Every statement signed by a trusted key, exactly the manifest's files: (count, key ids)."""
    m, todo = release_statements(manifest)
    doc = json.loads(images.read_text())
    if doc.get("format") != 1 or doc.get("tag") != m.get("tag") or doc.get("repository") != m.get("repository"):
        raise SignError(f"{images}: not the statements of {m.get('repository')} {m.get('tag')}")
    want = {s["statement"] for s in todo}
    got, ids = set(), set()
    for i, entry in enumerate(doc.get("images") or []):
        text = entry.get("statement")
        if text not in want:
            raise SignError(f"{images}: statement {i} ({entry.get('name')}) names no file of the manifest")
        ids.add(verify_bytes(pubkeys, text.encode(), entry.get("signature"), f"{images}: {entry.get('name')}"))
        got.add(text)
    if got != want:
        missing = sorted(t.split("\n")[5][5:] for t in want - got)
        raise SignError(f"{images}: no statement of {', '.join(missing)}")
    return len(got), ids


def add_sums(sums: Path, *files: Path) -> None:
    names = {f.name for f in files}
    lines = [l for l in sums.read_text().splitlines() if l.split("  ", 1)[-1] not in names]
    lines += [f"{hashlib.sha256(f.read_bytes()).hexdigest()}  {f.name}" for f in files]
    sums.write_text("".join(f"{l}\n" for l in sorted(lines, key=lambda l: l.split("  ", 1)[-1])))


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("--manifest", type=Path)
    p.add_argument("--key", type=Path, help="PEM Ed25519 private key")
    p.add_argument("--images", action="store_true", help=f"also sign every file's statement ({IMAGES})")
    p.add_argument("--sums", type=Path, help="SHA256SUMS to add the new files' lines to")
    p.add_argument("--verify", action="store_true")
    p.add_argument("--require-images", action="store_true", help=f"--verify: {IMAGES} must be there")
    p.add_argument("--pubkey", type=Path, action="append", default=[],
                   help="PEM Ed25519 public key (--verify, --key-id; repeatable: the current and the next key)")
    p.add_argument("--pubkey-hex", action="store_true", help="print the raw public key of each --pubkey (or --key) as hex")
    p.add_argument("--key-id", action="store_true", help="print the key id of each --pubkey (or --key)")
    a = p.parse_args()
    try:
        if a.pubkey_hex:
            for k in a.pubkey or [a.key]:
                print(raw_public_key(k, public=bool(a.pubkey)).hex())
            return 0
        if a.key_id:
            for k in a.pubkey or [a.key]:
                print(f"{key_id(raw_public_key(k, public=bool(a.pubkey)))}  {k}")
            return 0
        if a.manifest is None:
            p.error("--manifest is required")
        sigfile = a.manifest.with_name(a.manifest.name + SIG_SUFFIX)
        images = a.manifest.with_name(IMAGES)
        if a.verify:
            if not a.pubkey:
                p.error("--verify needs --pubkey")
            print(f"{sigfile}: verified, key {verify(a.pubkey, a.manifest, sigfile)}")
            if images.exists() or a.require_images:
                n, ids = verify_images(a.pubkey, a.manifest, images)
                print(f"{images}: {n} statements verified, key {', '.join(sorted(ids))}")
            return 0
        if a.key is None:
            p.error("--key is required to sign")
        sigfile.write_text(json.dumps(sign(a.key, a.manifest)) + "\n")
        written = [sigfile]
        if a.images:
            images.write_text(json.dumps(sign_images(a.key, a.manifest), indent=1) + "\n")
            written.append(images)
        if a.sums:
            add_sums(a.sums, *written)
        print(", ".join(f.name for f in written) + f": key {key_id(raw_public_key(a.key))}")
        return 0
    except SignError as e:
        print(f"error: {e}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
