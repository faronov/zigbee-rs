"""tools/ncp-release/sign_manifest.py (a copy of faronov/zigbee-rs-hub tools/sign-manifest.py) with throwaway keys made here (OpenSSL), never a release key:
the manifest's signature, the image statements, rotation to the next key, a wrong or
absent signature, statements that do not match the manifest."""

import hashlib
import importlib.util
import json
import os
import pathlib
import shutil
import subprocess
import tempfile
import unittest

spec = importlib.util.spec_from_file_location("sign_manifest", pathlib.Path(__file__).parent / "ncp-release/sign_manifest.py")
sm = importlib.util.module_from_spec(spec)
spec.loader.exec_module(sm)
SCRIPT = pathlib.Path(__file__).parent / "ncp-release/sign_manifest.py"

# faronov/zigbee-rs-hub crates/hub-update/src/statement/tests.rs GOLDEN: the hub reads exactly this text.
GOLDEN = ("zigbee-rs-release-image 1\nrepository faronov/zigbee-rs\ntag ncp-v0.1.8\nboard thread-br-h2-ncp\nrole app\n"
          "name zrhp-ncp-h2-br-0.1.8-app.bin\nsize 760160\n"
          "sha256 3838383838383838383838383838383838383838383838383838383838383838\n")


def openssl_has_ed25519() -> bool:
    if shutil.which(sm.OPENSSL) is None:
        return False
    p = subprocess.run([sm.OPENSSL, "genpkey", "-algorithm", "ed25519"], capture_output=True)
    return p.returncode == 0 and b"PRIVATE KEY" in p.stdout


# CI sets ZRH_REQUIRE_ED25519=1: there the round trips run, and fail instead of being skipped when the
# runner's OpenSSL cannot do Ed25519 (macOS's LibreSSL skips them locally; OPENSSL=<an OpenSSL 3> runs them).
REQUIRED = os.environ.get("ZRH_REQUIRE_ED25519") == "1"


class OpenSslTest(unittest.TestCase):
    @unittest.skipUnless(REQUIRED, "ZRH_REQUIRE_ED25519 is not set")
    def test_the_signing_round_trips_are_not_skipped(self):
        self.assertTrue(openssl_has_ed25519(), f"{sm.OPENSSL} cannot make an Ed25519 key (OpenSSL 3 needed)")


def f(name: str, size: int = 10) -> dict:
    return {"name": name, "size": size, "sha256": hashlib.sha256(name.encode()).hexdigest()}


MANIFEST = {
    "schema": 1, "repository": "faronov/zigbee-rs", "tag": "ncp-v9.9.9",
    "boards": [{"id": "thread-br-h2-ncp", "files": {"app": f("h2-app.bin"), "merged": f("h2-merged.bin")},
                "fw_update": {"signed": True, "file": f("h2-app.bin")}}],
    "gecko_images": [{"id": "sonoff-dongle-m-mg24-ncp", "kind": "application", "file": f("mg24.gbl")}],
    "ti_images": [{"id": "cc2652p7-rf-bm-2652p4i-ncp", "files": {"bin": f("ti.bin"), "hex": f("ti.hex")}}],
    "extra_files": [{"role": "a free text role", **f("extra.tar.zst")}],
}


class StatementTextTest(unittest.TestCase):
    def test_the_hubs_text(self):
        text = sm.statement_text("faronov/zigbee-rs", "ncp-v0.1.8", "thread-br-h2-ncp", "app",
                                 "zrhp-ncp-h2-br-0.1.8-app.bin", 760160, "38" * 32)
        self.assertEqual(text, GOLDEN)
        with self.assertRaises(sm.SignError):
            sm.statement_text("faronov/zigbee-rs", "ncp-v0.1.8", "thread br", "app", "x.bin", 1, "38" * 32)

    def test_every_file_of_the_manifest_has_one_statement(self):
        got = {(s["board"], s["role"], s["name"]) for s in sm.statements(MANIFEST)}
        self.assertEqual(got, {
            ("thread-br-h2-ncp", "app", "h2-app.bin"), ("thread-br-h2-ncp", "merged", "h2-merged.bin"),
            ("thread-br-h2-ncp", "fw_update", "h2-app.bin"), ("sonoff-dongle-m-mg24-ncp", "file", "mg24.gbl"),
            ("cc2652p7-rf-bm-2652p4i-ncp", "bin", "ti.bin"), ("cc2652p7-rf-bm-2652p4i-ncp", "hex", "ti.hex"),
            ("-", "extra", "extra.tar.zst")})

    def test_the_files_of_the_full_manifest_it_names_get_statements_too(self):
        d = pathlib.Path(tempfile.mkdtemp())
        self.addCleanup(shutil.rmtree, d)
        full = {**MANIFEST, "extra_files": [{"role": "Linux x86_64 static binary", **f("linux-x86_64")}]}
        (d / "release-manifest-full.json").write_text(json.dumps(full))
        data = (d / "release-manifest-full.json").read_bytes()
        entry = {"role": sm.FULL_ROLE, "name": "release-manifest-full.json", "size": len(data),
                 "sha256": hashlib.sha256(data).hexdigest()}
        lean = {"schema": 1, "repository": MANIFEST["repository"], "tag": MANIFEST["tag"], "extra_files": [entry],
                "boards": [{"id": "thread-br-h2-ncp", "files": {"app": f("h2-app.bin")}}]}
        manifest = d / "release-manifest.json"
        manifest.write_text(json.dumps(lean))
        _, todo = sm.release_statements(manifest)
        got = {(s["board"], s["role"], s["name"]) for s in todo}
        self.assertIn(("-", "extra", "release-manifest-full.json"), got)
        self.assertIn(("-", "extra", "linux-x86_64"), got)
        self.assertIn(("cc2652p7-rf-bm-2652p4i-ncp", "hex", "ti.hex"), got)
        # The app file once, though both manifests name it.
        self.assertEqual(len(todo), len({s["statement"] for s in todo}))
        # The full manifest's six board files and its Linux binary, and the full manifest itself.
        self.assertEqual(len(todo), 6 + 1 + 1)
        # A full manifest that is not the one named (changed, absent, another release) is refused.
        (d / "release-manifest-full.json").write_text(json.dumps(full) + " ")
        with self.assertRaisesRegex(sm.SignError, "size or SHA-256"):
            sm.release_statements(manifest)
        (d / "release-manifest-full.json").unlink()
        with self.assertRaisesRegex(sm.SignError, "not there"):
            sm.release_statements(manifest)
        other = json.dumps({**full, "tag": "ncp-v0.0.1"}).encode()
        (d / "release-manifest-full.json").write_bytes(other)
        manifest.write_text(json.dumps({**lean, "extra_files": [
            {**entry, "size": len(other), "sha256": hashlib.sha256(other).hexdigest()}]}))
        with self.assertRaisesRegex(sm.SignError, "another release"):
            sm.release_statements(manifest)


@unittest.skipUnless(REQUIRED or openssl_has_ed25519(), "OpenSSL with Ed25519 (3.x) needed")
class SignManifestTest(unittest.TestCase):
    def setUp(self):
        self.dir = pathlib.Path(tempfile.mkdtemp())
        self.key, self.pub = self.keypair("current")
        self.manifest = self.dir / "release-manifest.json"
        self.manifest.write_text(json.dumps(MANIFEST, indent=2) + "\n")
        self.sums = self.dir / "SHA256SUMS"
        self.sums.write_text("00  a.bin\n11  z.bin\n")

    def tearDown(self):
        shutil.rmtree(self.dir)

    def keypair(self, name: str) -> tuple[pathlib.Path, pathlib.Path]:
        key, pub = self.dir / f"{name}.pem", self.dir / f"{name}.pub.pem"
        subprocess.run([sm.OPENSSL, "genpkey", "-algorithm", "ed25519", "-out", str(key)], check=True)
        subprocess.run([sm.OPENSSL, "pkey", "-in", str(key), "-pubout", "-out", str(pub)], check=True)
        return key, pub

    def cli(self, *args: str) -> subprocess.CompletedProcess:
        return subprocess.run(["python3", str(SCRIPT), *args], capture_output=True, text=True)

    def test_signs_verifies_and_lists_the_signature(self):
        s = sm.sign(self.key, self.manifest)
        raw = sm.raw_public_key(self.key)
        self.assertEqual(len(raw), 32)
        self.assertEqual(s["key_id"], hashlib.sha256(raw).digest()[:8].hex())
        self.assertEqual(s["alg"], "ed25519")
        sig = self.dir / "release-manifest.json.sig"
        sig.write_text(json.dumps(s))
        self.assertEqual(sm.verify(self.pub, self.manifest, sig), s["key_id"])
        # Any change of the manifest breaks it.
        self.manifest.write_text(self.manifest.read_text().replace("9.9.9", "9.9.8"))
        with self.assertRaises(sm.SignError):
            sm.verify(self.pub, self.manifest, sig)

    def test_cli_signs_the_images_and_appends_the_sums_lines_in_order(self):
        for _ in range(2):
            r = self.cli("--key", str(self.key), "--manifest", str(self.manifest), "--images", "--sums", str(self.sums))
            self.assertEqual(r.returncode, 0, r.stderr)
        lines = self.sums.read_text().splitlines()
        self.assertEqual([l.split("  ")[1] for l in lines], ["a.bin", "image-signatures.json", "release-manifest.json.sig", "z.bin"])
        for name in ("image-signatures.json", "release-manifest.json.sig"):
            line = next(l for l in lines if l.endswith(name))
            self.assertEqual(line.split("  ")[0], hashlib.sha256((self.dir / name).read_bytes()).hexdigest())
        r = self.cli("--verify", "--pubkey", str(self.pub), "--manifest", str(self.manifest), "--require-images")
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertIn("7 statements verified", r.stdout)

    def test_rotation_the_next_key_verifies_with_both_anchors(self):
        nxt, nxt_pub = self.keypair("next")
        self.assertEqual(self.cli("--key", str(nxt), "--manifest", str(self.manifest), "--images").returncode, 0)
        both = ["--pubkey", str(self.pub), "--pubkey", str(nxt_pub)]
        r = self.cli("--verify", *both, "--manifest", str(self.manifest), "--require-images")
        self.assertEqual(r.returncode, 0, r.stderr)
        # Consumers with the current key only do not trust it.
        r = self.cli("--verify", "--pubkey", str(self.pub), "--manifest", str(self.manifest))
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("not a trusted one", r.stderr)

    def test_a_wrong_absent_or_mismatched_signature_fails(self):
        _, stranger_pub = self.keypair("stranger")
        self.assertEqual(self.cli("--key", str(self.key), "--manifest", str(self.manifest), "--images").returncode, 0)
        images = self.dir / "image-signatures.json"
        # A key nobody trusts.
        with self.assertRaises(sm.SignError):
            sm.verify_images([stranger_pub], self.manifest, images)
        # Two statements' signatures swapped: each one now signs the other statement.
        doc = json.loads(images.read_text())
        doc["images"][0]["signature"], doc["images"][1]["signature"] = doc["images"][1]["signature"], doc["images"][0]["signature"]
        images.write_text(json.dumps(doc))
        with self.assertRaisesRegex(sm.SignError, "does not verify"):
            sm.verify_images([self.pub], self.manifest, images)
        # A statement missing.
        doc = json.loads(images.read_text())
        doc["images"] = sm.sign_images(self.key, self.manifest)["images"][1:]
        images.write_text(json.dumps(doc))
        with self.assertRaisesRegex(sm.SignError, "no statement of"):
            sm.verify_images([self.pub], self.manifest, images)
        # The manifest changed after signing: its signature and the changed file's statement fail.
        images.write_text(json.dumps(sm.sign_images(self.key, self.manifest)))
        changed = json.loads(self.manifest.read_text())
        changed["ti_images"][0]["files"]["bin"]["size"] = 11
        self.manifest.write_text(json.dumps(changed, indent=2) + "\n")
        with self.assertRaisesRegex(sm.SignError, "names no file"):
            sm.verify_images([self.pub], self.manifest, images)
        r = self.cli("--verify", "--pubkey", str(self.pub), "--manifest", str(self.manifest))
        self.assertNotEqual(r.returncode, 0)
        # No signature at all.
        (self.dir / "release-manifest.json.sig").unlink()
        images.unlink()
        self.assertNotEqual(self.cli("--verify", "--pubkey", str(self.pub), "--manifest", str(self.manifest)).returncode, 0)

    def test_key_ids_are_printed_for_the_checklist(self):
        r = self.cli("--key-id", "--pubkey", str(self.pub))
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(r.stdout.split()[0], sm.key_id(sm.raw_public_key(self.key)))

    def test_a_key_of_another_type_is_refused(self):
        rsa = self.dir / "rsa.pem"
        subprocess.run([sm.OPENSSL, "genpkey", "-algorithm", "rsa", "-pkeyopt", "rsa_keygen_bits:1024", "-out", str(rsa)], check=True, capture_output=True)
        with self.assertRaises(sm.SignError):
            sm.raw_public_key(rsa)


if __name__ == "__main__":
    unittest.main()
