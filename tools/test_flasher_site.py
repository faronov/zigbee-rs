import contextlib
import hashlib
import io
import subprocess
import importlib.util
import json
import os
from pathlib import Path
import tempfile
import unittest
from unittest import mock


ROOT = Path(__file__).resolve().parent.parent
SPEC = importlib.util.spec_from_file_location("flasher_site", ROOT / "tools/flasher_site.py")
SITE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(SITE)

PARTS = {
    "bootloader": (0x0, b"\xe9boot"),
    "partition_table": (0x8000, b"\xaa\x50table"),
    "otadata": (0x9000, b"\xff" * 16),
    "app": (0x10000, b"\xe9application"),
}


def board_manifest(tag, version, files):
    return {
        "schema": 1, "product": "zrhp-ncp", "name": "zigbee-rs ZRHP NCP", "tag": tag,
        "version": version, "commit": "c" * 40, "build_id": "c" * 16,
        "boards": [{
            "id": "esp32h2-devkit-ncp", "title": "ESP32-H2 DevKit", "chip_family": "ESP32-H2",
            "flash_size": "4MB", "layout": "esp32h2-ncp-4mb", "app_version": version,
            "files": {role: {"name": f"{tag}-{role}.bin", "offset": off, "size": len(data),
                             "sha256": hashlib.sha256(data).hexdigest()}
                      for role, (off, data) in files.items()},
            "flash": list(files),
            "fw_update": None,
        }],
    }


class FakeGitHub:
    """Release listing and asset downloads of one repository."""

    def __init__(self, releases):
        self.releases = releases  # tag -> (manifest dict, {asset name: bytes}, prerelease, published)

    def get(self, url, *, api=False, attempts=4):
        if url.startswith(SITE.API):
            return json.dumps([
                {"tag_name": tag, "draft": False, "prerelease": pre, "published_at": published,
                 "html_url": f"https://github.com/o/r/releases/tag/{tag}",
                 "assets": [{"name": name, "browser_download_url": f"https://dl/{tag}/{name}"}
                            for name in assets]}
                for tag, (_, assets, pre, published) in self.releases.items()
            ]).encode()
        tag, name = url.removeprefix("https://dl/").split("/", 1)
        return self.releases[tag][1][name]


def release(tag, version, *, published, prerelease=False, corrupt=None, manifest=True):
    files = dict(PARTS)
    m = board_manifest(tag, version, files)
    assets = {f"{tag}-{role}.bin": data for role, (_, data) in files.items()}
    if corrupt:
        assets[f"{tag}-{corrupt}.bin"] = b"tampered"
    if manifest:
        assets["release-manifest.json"] = json.dumps(m).encode()
    return tag, (m, assets, prerelease, published)


def hub_release_with_dongle(tag, version, *, published, stock_table=False):
    """A hub release whose second board must not be installed through ESP Web Tools; with the stock partition
    table's SHA-256 (as every hub release has it) the page's own Dongle Max flow installs it."""
    tag, (m, assets, pre, published) = release(tag, version, published=published)
    m["product"], m["name"] = "zigbee-rs-hub", "zigbee-rs hub"
    dongle = {"app": (0x660000, b"\xe9dongle-app"), "otadata_ota1": (0x5D000, b"\x02\0\0\0" + b"\xff" * 4092)}
    files = {role: {"name": f"zrh-donglem-{version}-{role}.bin", "offset": off, "size": len(data),
                    "sha256": hashlib.sha256(data).hexdigest()} for role, (off, data) in dongle.items()}
    m["boards"].append({
        "id": "sonoff-dongle-max", "title": "SONOFF Dongle Max (experimental)", "product": "zigbee-rs-hub",
        "firmware": "zrh-donglem", "chip_family": "ESP32", "flash_size": "16MB", "layout": "sonoff-dongle-m-stock",
        "app_version": f"zrh-donglem-{version}", "experimental": True,
        "hardware_status": "bring-up tested; full hub HIL pending", "web_install": False,
        "install_steps": ["SONOFF's web console: Upload & Flash Firmware with the app file."],
        "files": files, "flash": ["app", "otadata_ota1"], "fw_update": None,
    })
    if stock_table:
        m["boards"][-1]["stock_partition_table"] = {"offset": 0x8000, "size": 0xC00, "sha256": "6" * 64}
    assets.update({files[role]["name"]: data for role, (_, data) in dongle.items()})
    assets["release-manifest.json"] = json.dumps(m).encode()
    return tag, (m, assets, pre, published)


def with_gecko(m, assets):
    """The release's Gecko bootloader images, as ncp-release.yml lists them (the Dongle Max's MG24 NCP, the NV clear)."""
    images = [("sonoff-dongle-m-mg24-ncp", "application", b"GBL-ncp", m["version"]), ("efr32mg24-nv-clear", "maintenance", b"GBL-nv", None)]
    m["gecko_images"] = []
    for gid, kind, data, app_version in images:
        name = f"{gid}.gbl"
        m["gecko_images"].append({"id": gid, "title": gid, "chip_family": "EFR32MG24", "kind": kind, "install": "Gecko bootloader",
                                  "file": {"name": name, "size": len(data), "sha256": hashlib.sha256(data).hexdigest()},
                                  **({"app_version": app_version} if app_version else {})})
        assets[name] = data
    assets["release-manifest.json"] = json.dumps(m).encode()


def ncp_release_with_host_install(tag, version, *, published):
    """An NCP release with the boards zigbee-rs-hub writes itself: the first one (the Thread BR board's H2, also
    web-installed) and the ZBBridge-PR2's H2, which has no USB port (`web_install: false`)."""
    tag, (m, assets, pre, published) = release(tag, version, published=published)
    m["boards"][0]["host_install"] = "zigbee-rs-hub"
    pr2 = {role: (off, data + b"-pr2") for role, (off, data) in PARTS.items()}
    files = {role: {"name": f"zrhp-ncp-h2-pr2-{version}-{role}.bin", "offset": off, "size": len(data),
                    "sha256": hashlib.sha256(data).hexdigest()} for role, (off, data) in pr2.items()}
    m["boards"].append({
        "id": "sonoff-zbbridge-pr2-h2-ncp", "title": "SONOFF ZBBridge-PR2, H2", "chip_family": "ESP32-H2",
        "flash_size": "2MB", "layout": "esp32h2-ncp-2mb", "features": "esp32h2,transport-uart,flash-2mb",
        "app_version": version, "web_install": False, "host_install": "zigbee-rs-hub",
        "install_steps": ["zigbee-rs-hub on the S3 writes it."], "files": files, "flash": list(files),
        "fw_update": None,
    })
    assets.update({files[role]["name"]: data for role, (_, data) in pr2.items()})
    assets["release-manifest.json"] = json.dumps(m).encode()
    return tag, (m, assets, pre, published)


def with_fw_update(rel):
    """`rel` with an in-band update file (`fw_update`) for each of its boards."""
    tag, (m, assets, pre, published) = rel
    for board in m["boards"]:
        data = b"\x3d\xb8\xf3\x96" + board["id"].encode()
        name = f"zrhp-ncp-{board['id']}-fw-signed.bin"
        board["fw_update"] = {"signed": True, "version_word": "0x00010009",
                              "file": {"name": name, "size": len(data), "sha256": hashlib.sha256(data).hexdigest()}}
        assets[name] = data
    assets["release-manifest.json"] = json.dumps(m).encode()
    return tag, (m, assets, pre, published)


def hub_release_with_lite(tag, version, *, published, web_install=False, improv=None):
    """A hub release with the HMG-01 Plus lite image: the full image at 0x0 after an erase (`usb_erase`); 0.5.0's
    manifest says `web_install: false` (from before erase-only installs)."""
    tag, (m, assets, pre, published) = release(tag, version, published=published)
    m["product"], m["name"] = "zigbee-rs-hub", "zigbee-rs hub"
    lite = {"full": (0x0, b"\xe9lite-full" + b"\xff" * 64), "app": (0xF0000, b"\xe9lite-app")}
    files = {role: {"name": f"zrh-lite-znp-{version}-{role}.bin", "offset": off, "size": len(data),
                    "sha256": hashlib.sha256(data).hexdigest()} for role, (off, data) in lite.items()}
    board = {
        "id": "hmg01-plus-znp", "title": "HamGeek HMG-01 Plus", "product": "zigbee-rs-hub", "firmware": "zrh-lite-znp",
        "chip": "esp32", "chip_family": "ESP32", "flash_size": "4MB", "layout": "lite-4mb",
        "app_version": f"zrh-lite-znp-{version}", "experimental": True, "web_install": web_install, "usb_erase": True,
        "install_steps": ["Back up the whole flash first."], "files": files, "flash": ["full"], "fw_update": None,
    }
    if improv is not None:
        board["improv"] = improv
    m["boards"].append(board)
    assets.update({files[role]["name"]: data for role, (_, data) in lite.items()})
    assets["release-manifest.json"] = json.dumps(m).encode()
    return tag, (m, assets, pre, published)


def hub_release_with_passport(tag, version, *, published, tamper=False, board="sonoff-dongle-max"):
    """A hub release with its compatibility passport (zigbee-rs-hub tools/passport.py) in SHA256SUMS."""
    tag, (m, assets, pre, published) = hub_release_with_dongle(tag, version, published=published)
    passport = {
        "schema": 1, "product": "zigbee-rs-hub", "tag": tag, "version": version, "commit": m["commit"],
        "release_signature": "unsigned", "levels": {"built": "b", "simulated": "s", "field-reported": "f",
                                                     "hil-qualified": "h"},
        "release_gates": {"gates": [{"name": "Fuzz (nightly)", "state": "did not run"}]},
        "images": [{
            "board": board, "updater": {"kind": "app", "trust": "no signature is checked", "release_key": False},
            "backends": [{"backend": "ezsp", "name": "EZSP", "radio": "stock NCP",
                          "evidence": {"level": "field-reported", "as_of": "0.4.0", "detail": "one unit"},
                          "known_issue": {"affects": ["0.6.0"], "basis": "field-reported", "summary": "boot loop",
                                          "fixed_in": None, "fix": "hub PR", "recovery": "USB",
                                          "this_release": True}}],
            "recovery": [{"path": "USB", "available": True, "how": "esptool"}],
        }],
    }
    raw = json.dumps(passport).encode()
    assets["compat-passport.json"] = raw
    digest = hashlib.sha256(b"tampered" if tamper else raw).hexdigest()
    assets["SHA256SUMS"] = f"{'0' * 64}  other.bin\n{digest}  compat-passport.json\n".encode()
    return tag, (m, assets, pre, published)


class FlasherSiteTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)

    def fetch(self, releases, keep=5):
        fake = FakeGitHub(dict(releases))
        out = self.root / f"out-{len(list(self.root.iterdir()))}"
        # The site's mechanics on unsigned releases of any version: no committed keys (SignatureTests has them).
        keys = self.root / "no-keys"
        keys.mkdir(exist_ok=True)
        args = mock.Mock(repo=["o/r:ncp-v"], keep=keep, out=str(out), keys=str(keys))
        with mock.patch.object(SITE, "http_get", fake.get):
            SITE.cmd_fetch(args)
        return out, json.loads((out / "releases.json").read_text())

    def test_update_keeps_and_erase_erases(self):
        out, index = self.fetch([release("ncp-v0.1.0", "0.1.0", published="2026-11-21T10:00:00Z")])
        board = index["products"][0]["releases"][0]["boards"][0]
        update = json.loads((out / board["manifests"]["update"]).read_text())
        erase = json.loads((out / board["manifests"]["erase"]).read_text())
        # Update: ESP Web Tools asks before erasing (unticked); erase: a name no
        # running firmware reports, and no prompt, so it always erases.
        self.assertTrue(update["new_install_prompt_erase"])
        self.assertFalse(erase["new_install_prompt_erase"])
        self.assertNotEqual(update["name"], erase["name"])
        self.assertEqual(update["new_install_improv_wait_time"], 0)
        parts = update["builds"][0]["parts"]
        self.assertEqual([p["offset"] for p in parts], [0x0, 0x8000, 0x9000, 0x10000])
        self.assertEqual(update["builds"], erase["builds"])
        for part in parts:
            self.assertTrue((out / "releases/ncp-v0.1.0" / part["path"]).is_file())
        SITE.cmd_check(mock.Mock(dir=str(out)))

    def test_board_without_web_install_gets_no_esp_web_tools_manifest(self):
        out, index = self.fetch([hub_release_with_dongle("ncp-v0.3.0", "0.3.0", published="2026-11-25T10:00:00Z")])
        installable, dongle = index["products"][0]["releases"][0]["boards"]
        self.assertTrue(installable["web_install"])
        self.assertEqual(set(installable["manifests"]), {"update", "erase"})
        # Neither an erase nor an update manifest: ESP Web Tools' "Erase device" would wipe the stock firmware.
        self.assertIs(dongle["web_install"], False)
        self.assertEqual(dongle["manifests"], {})
        self.assertEqual(list((out / "releases/ncp-v0.3.0").glob("sonoff-dongle-max.*")), [])
        self.assertFalse((out / "releases/ncp-v0.3.0/zrh-donglem-0.3.0-app.bin").exists())
        self.assertEqual([(f["role"], f["offset"], f["download"]) for f in dongle["files"]], [
            ("app", 0x660000, "https://dl/ncp-v0.3.0/zrh-donglem-0.3.0-app.bin"),
            ("otadata_ota1", 0x5D000, "https://dl/ncp-v0.3.0/zrh-donglem-0.3.0-otadata_ota1.bin"),
        ])
        self.assertEqual(dongle["install_steps"], ["SONOFF's web console: Upload & Flash Firmware with the app file."])
        self.assertNotIn("size_group", dongle)
        # Without the stock table's SHA-256 to compare the chip's with, the page has no flow for it.
        self.assertIsNone(dongle["guided"])
        self.assertTrue(all("site" not in f for f in dongle["files"]))
        SITE.cmd_check(mock.Mock(dir=str(out)))
        # A stray manifest for it fails the check.
        (out / "releases/ncp-v0.3.0/sonoff-dongle-max.erase.json").write_text("{}")
        with self.assertRaisesRegex(SITE.SiteError, "without web install"):
            SITE.cmd_check(mock.Mock(dir=str(out)))

    def test_dongle_max_parts_go_onto_the_site_for_its_own_flow(self):
        out, index = self.fetch([hub_release_with_dongle("ncp-v0.6.0", "0.6.0", published="2026-12-05T10:00:00Z",
                                                         stock_table=True)])
        installable, dongle = index["products"][0]["releases"][0]["boards"]
        self.assertIsNone(installable["guided"])
        # Still no ESP Web Tools install; the page's Dongle Max flow writes the two parts from the site.
        self.assertEqual((dongle["web_install"], dongle["guided"], dongle["manifests"]), (False, "dongle-max", {}))
        self.assertEqual(list((out / "releases/ncp-v0.6.0").glob("sonoff-dongle-max.*")), [])
        self.assertEqual([(f["role"], f["site"]) for f in dongle["files"]], [
            ("app", "releases/ncp-v0.6.0/zrh-donglem-0.6.0-app.bin"),
            ("otadata_ota1", "releases/ncp-v0.6.0/zrh-donglem-0.6.0-otadata_ota1.bin"),
        ])
        for f in dongle["files"]:
            self.assertEqual(hashlib.sha256((out / f["site"]).read_bytes()).hexdigest(), f["sha256"])
        self.assertEqual(dongle["stock_partition_table"]["sha256"], "6" * 64)
        SITE.cmd_check(mock.Mock(dir=str(out)))
        app = out / "releases/ncp-v0.6.0/zrh-donglem-0.6.0-app.bin"
        app.write_bytes(b"\xe9tampered")
        with self.assertRaisesRegex(SITE.SiteError, "SHA-256 mismatch"):
            SITE.cmd_check(mock.Mock(dir=str(out)))
        # A board without the flow carries no site copies, and the flow's board both parts.
        index["products"][0]["releases"][0]["boards"][1]["guided"] = None
        (out / "releases.json").write_text(json.dumps(index))
        with self.assertRaisesRegex(SITE.SiteError, "site copies"):
            SITE.cmd_check(mock.Mock(dir=str(out)))
        # A release with the bootloader at 0x1000 (the full install of another layout writes it): copied too.
        tag, (m, assets, pre, published) = hub_release_with_dongle("ncp-v0.6.1", "0.6.1", published="2026-12-06T10:00:00Z",
                                                                    stock_table=True)
        boot = b"\xe9boot"
        m["boards"][1]["files"]["bootloader"] = {"name": "zrh-donglem-0.6.1-bootloader.bin", "offset": 0x1000,
                                                 "size": len(boot), "sha256": hashlib.sha256(boot).hexdigest()}
        assets["zrh-donglem-0.6.1-bootloader.bin"] = boot
        assets["release-manifest.json"] = json.dumps(m).encode()
        out2, index2 = self.fetch([(tag, (m, assets, pre, published))])
        roles = [(f["role"], f.get("site")) for f in index2["products"][0]["releases"][0]["boards"][1]["files"]]
        self.assertIn(("bootloader", "releases/ncp-v0.6.1/zrh-donglem-0.6.1-bootloader.bin"), roles)
        SITE.cmd_check(mock.Mock(dir=str(out2)))
        # Elsewhere than 0x1000 it is not the flow's: listed, not copied.
        m["boards"][1]["files"]["bootloader"]["offset"] = 0x0
        assets["release-manifest.json"] = json.dumps(m).encode()
        out3, index3 = self.fetch([(tag, (m, assets, pre, published))])
        self.assertNotIn("site", next(f for f in index3["products"][0]["releases"][0]["boards"][1]["files"] if f["role"] == "bootloader"))
        SITE.cmd_check(mock.Mock(dir=str(out3)))
        # Only SONOFF's stock layout on a 16 MB ESP32, with the parts at their places and the table's SHA-256.
        tag, (m, *_rest) = hub_release_with_dongle("ncp-v0.6.0", "0.6.0", published="2026-12-05T10:00:00Z",
                                                    stock_table=True)
        board = m["boards"][1]
        self.assertTrue(SITE.dongle_max_flow(board))
        for change in ({"layout": "other"}, {"flash_size": "8MB"}, {"web_install": True}, {"stock_partition_table": None},
                       {"files": {**board["files"], "app": {**board["files"]["app"], "offset": 0x60000}}}):
            with self.subTest(change=change):
                self.assertFalse(SITE.dongle_max_flow({**board, **change}))

    def test_gecko_images_go_onto_the_site_for_the_hub(self):
        # The hub's web UI installs the Dongle Max's MG24 images through its Gecko bootloader; release assets have no
        # CORS headers, so the site carries them, listed per release (never installed by the page itself).
        tag, (m, assets, pre, published) = release("ncp-v0.1.11", "0.1.11", published="2026-12-10T10:00:00Z")
        with_gecko(m, assets)
        out, index = self.fetch([(tag, (m, assets, pre, published)),
                                 release("ncp-v0.1.10", "0.1.10", published="2026-12-09T10:00:00Z")])
        newer, older = index["products"][0]["releases"]
        self.assertEqual(older["gecko_images"], [])
        ncp, nv = newer["gecko_images"]
        self.assertEqual((ncp["id"], ncp["kind"], ncp["app_version"], ncp["chip_family"]),
                         ("sonoff-dongle-m-mg24-ncp", "application", "0.1.11", "EFR32MG24"))
        self.assertEqual((nv["id"], nv["kind"], nv["app_version"]), ("efr32mg24-nv-clear", "maintenance", None))
        self.assertEqual(ncp["site"], "releases/ncp-v0.1.11/sonoff-dongle-m-mg24-ncp.gbl")
        self.assertEqual(ncp["download"], "https://dl/ncp-v0.1.11/sonoff-dongle-m-mg24-ncp.gbl")
        self.assertEqual(ncp["file"], m["gecko_images"][0]["file"])
        self.assertNotIn("statement", ncp)  # unsigned here; SignatureTests has the signed ones
        self.assertEqual((out / ncp["site"]).read_bytes(), b"GBL-ncp")
        SITE.cmd_check(mock.Mock(dir=str(out)))
        (out / nv["site"]).write_bytes(b"tampered")
        with self.assertRaisesRegex(SITE.SiteError, "SHA-256 mismatch"):
            SITE.cmd_check(mock.Mock(dir=str(out)))
        # The release's GBL must match its manifest, and an entry must name a file.
        assets["sonoff-dongle-m-mg24-ncp.gbl"] = b"other"
        with self.assertRaisesRegex(SITE.SiteError, "does not match release-manifest.json"):
            self.fetch([(tag, (m, assets, pre, published))])
        bad = json.loads(json.dumps(m))
        bad["gecko_images"][0]["id"] = "../x"
        with self.assertRaisesRegex(SITE.SiteError, "bad gecko image id"):
            SITE.validate_manifest(bad, tag)

    def test_the_parts_a_host_installs_go_onto_the_site(self):
        # zigbee-rs-hub's web UI downloads the H2 NCP's app, bootloader and partition table from the site (release
        # assets have no CORS headers): REL + "releases/" + tag + "/" + the part's name, also for the PR2's H2 that
        # the page does not install.
        out, index = self.fetch([ncp_release_with_host_install("ncp-v0.1.9", "0.1.9", published="2026-12-06T10:00:00Z")])
        br, pr2 = index["products"][0]["releases"][0]["boards"]
        self.assertEqual((pr2["web_install"], pr2["guided"], pr2["manifests"]), (False, None, {}))
        self.assertEqual(list((out / "releases/ncp-v0.1.9").glob("sonoff-zbbridge-pr2-h2-ncp.*")), [])
        self.assertEqual(pr2["install_steps"], ["zigbee-rs-hub on the S3 writes it."])
        hosted = ("app", "bootloader", "partition_table")
        for board, name in ((br, "ncp-v0.1.9-{}.bin"), (pr2, "zrhp-ncp-h2-pr2-0.1.9-{}.bin")):
            with self.subTest(board=board["id"]):
                self.assertEqual(board["host_install"], "zigbee-rs-hub")
                self.assertEqual({f["role"]: f["site"] for f in board["files"] if "site" in f},
                                 {role: f"releases/ncp-v0.1.9/{name.format(role)}" for role in hosted})
                for f in board["files"]:
                    if f["role"] in hosted:
                        self.assertEqual(hashlib.sha256((out / f["site"]).read_bytes()).hexdigest(), f["sha256"])
        # The PR2's parts the hub writes, not its otadata or merged image: the page installs none of them.
        self.assertTrue((out / "releases/ncp-v0.1.9/zrhp-ncp-h2-pr2-0.1.9-bootloader.bin").exists())
        self.assertFalse((out / "releases/ncp-v0.1.9/zrhp-ncp-h2-pr2-0.1.9-otadata.bin").exists())
        self.assertEqual(set(br["manifests"]), {"update", "erase"})
        SITE.cmd_check(mock.Mock(dir=str(out)))
        app = out / "releases/ncp-v0.1.9/zrhp-ncp-h2-pr2-0.1.9-app.bin"
        app.write_bytes(b"\xe9tampered")
        with self.assertRaisesRegex(SITE.SiteError, "SHA-256 mismatch"):
            SITE.cmd_check(mock.Mock(dir=str(out)))
        # A host-installed board without its copy fails the check (the hub would get a 404).
        for board in (1, 0):
            with self.subTest(board=board):
                broken = json.loads(json.dumps(index))
                for f in broken["products"][0]["releases"][0]["boards"][board]["files"]:
                    f.pop("site", None)
                (out / "releases.json").write_text(json.dumps(broken))
                with self.assertRaisesRegex(SITE.SiteError, r"site copies \[\], expected \['app', 'bootloader', 'partition_table'\]"):
                    SITE.cmd_check(mock.Mock(dir=str(out)))
        # A host this tool does not know, or one without its part, is refused.
        tag, (m, *_rest) = ncp_release_with_host_install("ncp-v0.1.9", "0.1.9", published="2026-12-06T10:00:00Z")
        for change in ({"host_install": "other-hub"}, {"files": {"merged": m["boards"][1]["files"]["app"]}}):
            with self.subTest(change=change):
                bad = json.loads(json.dumps(m))
                bad["boards"][1].update(change)
                bad["boards"][1]["flash"] = list(bad["boards"][1]["files"])
                with self.assertRaisesRegex(SITE.SiteError, "host_install"):
                    SITE.validate_manifest(bad, tag)
        # The page marks no file of it as written: only its Dongle Max flow writes site copies itself.
        page = (ROOT / "docs/flasher/index.html").read_text()
        self.assertIn("board.files.filter((f) => f.site && board.guided)", page)

    def test_the_fw_update_file_a_host_installs_goes_onto_the_site(self):
        # A hub without TLS installs the NCP's in-band update file through the browser: from the site.
        rel = with_fw_update(ncp_release_with_host_install("ncp-v0.1.9", "0.1.9", published="2026-12-06T10:00:00Z"))
        out, index = self.fetch([rel])
        for board in index["products"][0]["releases"][0]["boards"]:
            with self.subTest(board=board["id"]):
                fw = board["fw_update"]
                self.assertEqual(fw["site"], f"releases/ncp-v0.1.9/{fw['file']['name']}")
                self.assertEqual(hashlib.sha256((out / fw["site"]).read_bytes()).hexdigest(), fw["file"]["sha256"])
        SITE.cmd_check(mock.Mock(dir=str(out)))
        fw = index["products"][0]["releases"][0]["boards"][1]["fw_update"]
        (out / fw["site"]).write_bytes(b"tampered")
        with self.assertRaisesRegex(SITE.SiteError, "SHA-256 mismatch"):
            SITE.cmd_check(mock.Mock(dir=str(out)))
        # A board no host installs keeps its fw_update off the site.
        out, index = self.fetch([with_fw_update(release("ncp-v0.1.8", "0.1.8", published="2026-12-01T10:00:00Z"))])
        self.assertNotIn("site", index["products"][0]["releases"][0]["boards"][0]["fw_update"])
        SITE.cmd_check(mock.Mock(dir=str(out)))

    def test_the_matter_edition_is_its_own_labelled_entry(self):
        # zigbee-rs-hub's zrh-pr2-matter: another firmware than zrh-pr2, so never in its group; the page says
        # what its test certificates mean for the controllers.
        boards = [{"id": "sonoff-zbbridge-pr2", "product": "zigbee-rs-hub", "firmware": "zrh-pr2",
                   "chip_family": "ESP32-S3", "flash_size": "16MB"},
                  {"id": "sonoff-zbbridge-pr2-matter", "product": "zigbee-rs-hub", "firmware": "zrh-pr2-matter",
                   "edition": "matter", "chip_family": "ESP32-S3", "flash_size": "16MB"}]
        SITE.mark_size_groups(boards, "zigbee-rs hub")
        self.assertFalse(any("size_group" in b for b in boards))
        page = (ROOT / "docs/flasher/index.html").read_text()
        self.assertIn("board.edition === 'matter' ? `<dt>${th('info.edition')}</dt><dd>${th('info.matter_html')}</dd>`", page)
        # The words: docs/flasher/strings.en.js (tools/test_flasher_i18n.mjs checks the Russian table has them).
        strings = (ROOT / "docs/flasher/strings.en.js").read_text()
        for text in ("test certificates", "test-net DCL", "Google Home Developer", "Its own update channel"):
            self.assertIn(text, strings)

    def test_the_dongle_max_flow_never_erases(self):
        page = (ROOT / "docs/flasher/index.html").read_text()
        # Its own flow (./dmax.js decides), never ESP Web Tools; esptool-js writes without an erase-all, the image
        # headers as they are, and only after the module's region check; the backup comes first.
        self.assertIn("import('./dmax.js')", page)
        self.assertIn("eraseAll: false, compress: true", page)
        self.assertIn("flashMode: 'keep', flashFreq: 'keep', flashSize: 'keep'", page)
        self.assertIn("dm.checkWrite(w);", page)
        # A saved backup, or the expert mode the user ticked (no backup; the checks of chip, image and regions stay).
        self.assertIn("const ready = !!(s?.loader && (s.saved || D.expert) && p && p.action !== 'refuse' && !D.done);", page)
        for forbidden in ("eraseFlash", "eraseAll: true", "eraseRegion", "erase_flash"):
            self.assertNotIn(forbidden, page)
        # The only erase is ESP_ERASE_REGION of a data region a full install lists, after the module's region check.
        self.assertEqual(page.count("'erase region'"), 1)
        self.assertEqual(page.count("await dmaxErase("), 1)
        self.assertLess(page.index("dm.checkWrite(w);"), page.index("await dmaxErase("))
        # Never a restart into the application after an incomplete write or onto a slot that is not valid
        # (dmax.js resetHazard); nothing but Install and Disconnect until the write completes.
        self.assertIn("left = dmaxHazard(s) ? 'loader' : 'app';", page)
        self.assertEqual(page.count("await dmaxResetToApp("), 2)
        self.assertIn("$('board').disabled = D.busy || locked;", page)
        self.assertIn("$('dmax-start').disabled = D.busy || !!D.boot || locked;", page)

    def test_board_without_web_install_needs_its_assets_and_a_boolean(self):
        tag, (m, assets, pre, published) = hub_release_with_dongle("ncp-v0.3.0", "0.3.0", published="2026-11-25T10:00:00Z")
        del assets["zrh-donglem-0.3.0-otadata_ota1.bin"]
        with self.assertRaisesRegex(SITE.SiteError, "asset zrh-donglem-0.3.0-otadata_ota1.bin missing"):
            self.fetch([(tag, (m, assets, pre, published))])
        bad = json.loads(json.dumps(m))
        bad["boards"][1]["web_install"] = "no"
        with self.assertRaisesRegex(SITE.SiteError, "web_install must be true or false"):
            SITE.validate_manifest(bad, tag)
        bad = json.loads(json.dumps(m))
        bad["boards"][1]["usb_erase"] = "yes"
        with self.assertRaisesRegex(SITE.SiteError, "usb_erase must be true or false"):
            SITE.validate_manifest(bad, tag)

    def test_usb_erase_board_installs_with_an_erase_only(self):
        # 0.5.0's manifest (web_install false) and a later one (true) install the same way: the erase manifest alone.
        for web, improv in ((False, None), (True, {"firmware": "zrh-lite-znp", "wait_time": 20})):
            with self.subTest(web_install=web):
                out, index = self.fetch([hub_release_with_lite("ncp-v0.5.0", "0.5.0", published="2026-12-01T10:00:00Z",
                                                               web_install=web, improv=improv)])
                lite = index["products"][0]["releases"][0]["boards"][1]
                self.assertIs(lite["web_install"], True)
                self.assertIs(lite["erase_only"], True)
                self.assertEqual(set(lite["manifests"]), {"erase"})
                erase = json.loads((out / lite["manifests"]["erase"]).read_text())
                # A name no running firmware reports and no prompt: ESP Web Tools always erases first.
                self.assertFalse(erase["new_install_prompt_erase"])
                self.assertTrue(erase["name"].endswith("(erase)"))
                self.assertEqual(erase["builds"], [{"chipFamily": "ESP32", "parts": [{"path": "zrh-lite-znp-0.5.0-full.bin", "offset": 0}]}])
                self.assertEqual(erase["new_install_improv_wait_time"], 20 if improv else 0)
                self.assertTrue((out / "releases/ncp-v0.5.0/zrh-lite-znp-0.5.0-full.bin").is_file())
                self.assertFalse((out / "releases/ncp-v0.5.0/hmg01-plus-znp.update.json").exists())
                self.assertIs(index["products"][0]["releases"][0]["boards"][0]["erase_only"], False)
                SITE.cmd_check(mock.Mock(dir=str(out)))
                # An update manifest for it (one without the erase) fails the check.
                index["products"][0]["releases"][0]["boards"][1]["manifests"]["update"] = lite["manifests"]["erase"]
                (out / "releases.json").write_text(json.dumps(index))
                with self.assertRaisesRegex(SITE.SiteError, "erase-only board with an update manifest"):
                    SITE.cmd_check(mock.Mock(dir=str(out)))
        # Only the full image at 0x0 makes a board erase-only; the Dongle Max stays without web install.
        self.assertFalse(SITE.erase_only({"usb_erase": True, "flash": ["app"], "files": {"app": {"offset": 0xF0000}}}))
        self.assertFalse(SITE.web_install({"web_install": False, "flash": ["app"], "files": {}}))
        tag, (m, *_rest) = hub_release_with_lite("ncp-v0.5.0", "0.5.0", published="2026-12-01T10:00:00Z", improv={"wait_time": "20"})
        with self.assertRaisesRegex(SITE.SiteError, "improv must be"):
            SITE.validate_manifest(m, tag)

    def test_pages_install_erase_only_boards_and_see_usb_serial_bridges(self):
        page = (ROOT / "docs/flasher/index.html").read_text()
        # The erase is forced for an erase-only board and its backup advice shown instead of keep/erase.
        self.assertIn("const eraseOnly = board.erase_only === true;", page)
        self.assertIn("const forced = !!layoutChange || eraseOnly;", page)
        self.assertIn("th('erase_only.intro_html')", page)
        self.assertIn("Back up first: the install erases the whole chip.", (ROOT / "docs/flasher/strings.en.js").read_text())
        console = (ROOT / "docs/flasher/console.html").read_text()
        # The port picker offers Espressif's ports and the common USB-serial bridges (CH340/CH9102, CP210x, FTDI).
        self.assertIn("const UART_BRIDGES = [0x1a86, 0x10c4, 0x0403];", console)
        self.assertIn("const PORT_FILTERS = [ESPRESSIF, ...UART_BRIDGES]", console)
        self.assertIn("{filters: PORT_FILTERS}", console)
        self.assertNotIn("{filters: [{usbVendorId: ESPRESSIF}]}", console)
        # The backup the erase-only install asks for: twice, then compared.
        for want in ("read-flash 0 ALL backup-a.bin", "read-flash 0 ALL backup-b.bin", "cmp backup-a.bin backup-b.bin",
                     "fc /b backup-a.bin backup-b.bin"):
            self.assertIn(want, page)

    def test_an_untested_board_is_listed_and_installed_only_after_a_confirmation(self):
        """zigbee-rs-hub RFC 0001 decision Q2: a manifest entry with `hardware_tested: false` reaches the page,
        which asks before installing it; the field must be a boolean. The page's gate (docs/flasher/gate.js: also an
        `experimental` entry of a release without the field, e.g. hub-v0.6.0's hmg01-plus) and both install paths
        are tested in tools/test_flasher_gate.mjs."""
        tag, (m, assets, pre, published) = hub_release_with_lite("ncp-v0.6.0", "0.6.0", published="2026-12-10T10:00:00Z",
                                                                 web_install=True)
        m["boards"][1]["hardware_tested"] = False
        assets["release-manifest.json"] = json.dumps(m).encode()
        out, index = self.fetch([(tag, (m, assets, pre, published))])
        boards = index["products"][0]["releases"][0]["boards"]
        self.assertIs(boards[1]["hardware_tested"], False)
        self.assertNotIn("hardware_tested", boards[0])
        # What gate.js reads of a release without the field: `experimental` reaches the page too.
        self.assertIs(boards[1]["experimental"], True)
        SITE.cmd_check(mock.Mock(dir=str(out)))
        bad = json.loads(json.dumps(m))
        bad["boards"][1]["hardware_tested"] = "no"
        with self.assertRaisesRegex(SITE.SiteError, "hardware_tested must be true or false"):
            SITE.validate_manifest(bad, tag)
        page = (ROOT / "docs/flasher/index.html").read_text()
        self.assertIn('id="untested-box"', page)
        self.assertIn('id="dmax-untested-box"', page)
        self.assertIn("import {needsConfirmation, confirmationKey, confirmed, signatureBlock, installBlock} from './gate.js';", page)
        self.assertIn("needsConfirmation(board) ? th('info.untested_html')", page)
        self.assertIn("untested on hardware</span>", (ROOT / "docs/flasher/strings.en.js").read_text())

    def test_console_sets_up_a_gateway(self):
        console = (ROOT / "docs/flasher/console.html").read_text()
        # A gateway's console (no `mode` command): no hub-mode switch, `restart` to reboot.
        self.assertIn("gateway = !m && /unknown command \"mode\"/.test(reply);", console)
        self.assertIn("if (!gateway && mode !== 'Hub') {", console)
        self.assertIn("command(gateway ? 'restart' : 's3 reset'", console)
        line = next(l.strip() for l in console.splitlines() if l.strip().startswith("const wifiAddress"))
        js = line + """
const eq=(a,b)=>{a=JSON.stringify(a);b=JSON.stringify(b);if(a!==b)throw new Error(a+" != "+b)};
eq(wifiAddress("wifi: up, ws://192.0.2.10/api\\r\\n", false), ["192.0.2.10", false]);
eq(wifiAddress("ethernet: down (no link)\\r\\nwifi: up 192.0.2.11\\r\\n", true), ["192.0.2.11", false]);
eq(wifiAddress("ethernet: up 192.0.2.12\\r\\nwifi: off (Ethernet up)\\r\\n", true), ["192.0.2.12", true]);
eq(wifiAddress("ethernet: up 192.0.2.12\\r\\n", false), null);
eq(wifiAddress("ethernet: down (no link)\\r\\nwifi: connecting to \\"home\\"\\r\\n", true), null);
"""
        try:
            run = subprocess.run(["node", "-e", js], capture_output=True, text=True)
        except FileNotFoundError:
            self.skipTest("node is not installed")
        self.assertEqual(run.returncode, 0, run.stderr)

    def test_keeps_the_newest_releases_and_skips_releases_without_manifest(self):
        out, index = self.fetch([
            release("ncp-v0.1.0", "0.1.0", published="2026-11-01T00:00:00Z"),
            release("ncp-v0.2.0-rc.1", "0.2.0-rc.1", published="2026-11-03T00:00:00Z", prerelease=True),
            release("ncp-v0.1.1", "0.1.1", published="2026-11-02T00:00:00Z"),
            release("ncp-v0.0.9", "0.0.9", published="2026-10-01T00:00:00Z", manifest=False),
        ], keep=3)
        tags = [r["tag"] for r in index["products"][0]["releases"]]
        self.assertEqual(tags, ["ncp-v0.2.0-rc.1", "ncp-v0.1.1", "ncp-v0.1.0"])
        self.assertTrue(index["products"][0]["releases"][0]["prerelease"])
        self.assertFalse((out / "releases/ncp-v0.0.9").exists())

    def test_the_passport_reaches_each_board_checked_against_sha256sums(self):
        _, index = self.fetch([hub_release_with_passport("ncp-v0.6.0", "0.6.0", published="2026-12-05T10:00:00Z")])
        rel = index["products"][0]["releases"][0]
        self.assertEqual(rel["passport"]["release_signature"], "unsigned")
        self.assertEqual(rel["passport"]["download"], "https://dl/ncp-v0.6.0/compat-passport.json")
        boards = {b["id"]: b for b in rel["boards"]}
        ezsp = boards["sonoff-dongle-max"]["passport"]["backends"][0]
        self.assertEqual(ezsp["evidence"]["level"], "field-reported")
        self.assertTrue(ezsp["known_issue"]["this_release"])
        # A board the passport does not describe has none; a release without one says so.
        self.assertIsNone(boards["esp32h2-devkit-ncp"]["passport"])
        _, index = self.fetch([hub_release_with_dongle("ncp-v0.5.0", "0.5.0", published="2026-12-03T10:00:00Z")])
        self.assertIsNone(index["products"][0]["releases"][0]["passport"])

    def test_a_tampered_or_foreign_passport_leaves_its_release_off_the_site(self):
        good = release("ncp-v0.1.0", "0.1.0", published="2026-11-21T10:00:00Z")
        for bad in (hub_release_with_passport("ncp-v0.6.0", "0.6.0", published="2026-12-05T10:00:00Z", tamper=True),
                    hub_release_with_passport("ncp-v0.6.0", "0.6.0", published="2026-12-05T10:00:00Z",
                                              board="thread-br-s3-hub-16mb")):
            _, index = self.fetch([good, bad])
            self.assertEqual([r["tag"] for p in index["products"] for r in p["releases"]], ["ncp-v0.1.0"])

    def test_a_passport_the_manifest_lists_is_checked_against_the_manifest(self):
        # A signed hub release lists it in extra_files (its signature covers it); SHA256SUMS is not consulted.
        def listed(sha256=None):
            tag, (m, assets, pre, published) = hub_release_with_passport("ncp-v0.7.0", "0.7.0",
                                                                         published="2026-12-08T10:00:00Z")
            raw = assets["compat-passport.json"]
            m = {**m, "extra_files": [{"name": "compat-passport.json", "size": len(raw),
                                       "sha256": sha256 or hashlib.sha256(raw).hexdigest()}]}
            assets = {**assets, "release-manifest.json": json.dumps(m).encode(), "SHA256SUMS": b""}
            return tag, (m, assets, pre, published)
        _, index = self.fetch([listed()])
        self.assertEqual(index["products"][0]["releases"][0]["passport"]["release_signature"], "unsigned")
        good = release("ncp-v0.1.0", "0.1.0", published="2026-11-21T10:00:00Z")
        _, index = self.fetch([good, listed("0" * 64)])
        self.assertEqual([r["tag"] for p in index["products"] for r in p["releases"]], ["ncp-v0.1.0"])

    def test_a_passport_of_a_newer_format_leaves_the_release_listed_without_it(self):
        tag, (m, assets, pre, published) = hub_release_with_passport("ncp-v0.6.0", "0.6.0",
                                                                     published="2026-12-05T10:00:00Z")
        raw = json.dumps({**json.loads(assets["compat-passport.json"]), "schema": 2}).encode()
        assets["compat-passport.json"] = raw
        assets["SHA256SUMS"] = f"{hashlib.sha256(raw).hexdigest()}  compat-passport.json\n".encode()
        _, index = self.fetch([(tag, (m, assets, pre, published))])
        rel = index["products"][0]["releases"][0]
        self.assertIsNone(rel["passport"])
        self.assertIn("schema 2", rel["passport_error"])
        self.assertTrue(all(b["passport"] is None for b in rel["boards"]))

    def test_the_page_shows_the_passport_before_the_install(self):
        page = (ROOT / "docs/flasher/index.html").read_text()
        self.assertLess(page.index('id="passport-card"'), page.index('id="install-box"'))
        self.assertIn("$('passport').innerHTML = hub ? passportHtml(release, board) : '';", page)
        # A known failure of the release is shown first, in red.
        self.assertIn("return `${issues}<dl>", page)
        self.assertIn("k.this_release ? 'danger' : 'warn'", page)
        self.assertIn("release.passport_error ? 'pp.unreadable' : release.passport ? 'pp.no_entry' : 'pp.none'", page)
        strings = (ROOT / "docs/flasher/strings.en.js").read_text()
        for why in ("This release has no compatibility passport", "This image has no entry in the release",
                    "could not be read by this flasher"):
            self.assertIn(why, strings)

    def test_tampered_asset_is_refused(self):
        with self.assertRaisesRegex(SITE.SiteError, "does not match"):
            self.fetch([release("ncp-v0.1.0", "0.1.0", published="2026-11-21T10:00:00Z", corrupt="app")])

    def test_manifest_validation(self):
        good = board_manifest("ncp-v0.1.0", "0.1.0", dict(PARTS))
        SITE.validate_manifest(good, "ncp-v0.1.0")
        cases = {
            "is for": ("tag", "ncp-v9.9.9"),
            "bad file entry": ("name", "../../index.html"),
            "overlaps": ("overlap", None),
            "4 KiB aligned": ("offset", 0x8001),
            "chip family": ("chip", "ESP8266-X"),
        }
        for message, (what, value) in cases.items():
            with self.subTest(message=message):
                m = json.loads(json.dumps(good))
                board = m["boards"][0]
                if what == "tag":
                    m["tag"] = value
                elif what == "name":
                    board["files"]["app"]["name"] = value
                elif what == "overlap":
                    board["files"]["app"]["offset"] = 0x9000
                elif what == "offset":
                    board["files"]["partition_table"]["offset"] = value
                elif what == "chip":
                    board["chip_family"] = value
                with self.assertRaisesRegex(SITE.SiteError, message):
                    SITE.validate_manifest(m, "ncp-v0.1.0")

    def test_flash_size_variants_form_a_group(self):
        def board(bid, title, size, transport=None):
            return {"id": bid, "title": title, "product": "zigbee-rs-hub", "firmware": "tbr-hub",
                    "chip_family": "ESP32-S3", "flash_size": size, "transport": transport}
        boards = [
            board("thread-br-s3-hub-8mb", "Thread BR board, S3 (8 MB): hub", "8MB"),
            board("thread-br-s3-hub-4mb-dev", "Thread BR board, S3 (4 MB early sample): hub", "4MB"),
            board("other-s3", "Other S3", "4MB", transport="uart"),
        ]
        SITE.mark_size_groups(boards, "zigbee-rs hub")
        self.assertEqual(boards[0]["size_group"], "thread-br-s3-hub")
        self.assertEqual(boards[1]["size_group"], "thread-br-s3-hub")
        self.assertEqual(boards[0]["size_group_title"], "Thread BR board, S3 (4 MB / 8 MB, detected): zigbee-rs hub")
        self.assertNotIn("size_group", boards[2])
        self.assertEqual([b["flash_bytes"] for b in boards], [8 << 20, 4 << 20, 4 << 20])
        # Same size twice is not a size choice (e.g. two transports).
        same = [board("a-usj", "A", "4MB"), board("a-br", "B", "4MB")]
        SITE.mark_size_groups(same, "ncp")
        self.assertNotIn("size_group", same[0])

    def test_ncp_builds_of_two_flash_sizes_name_their_group(self):
        # The Thread BR board's H2 with 4 MB or 2 MB: their feature strings differ (`flash-2mb`), so only the
        # manifest's `size_group` puts them in one entry.
        def board(bid, title, size, features):
            return {"id": bid, "title": title, "product": "zrhp-ncp", "firmware": "esp32-ncp",
                    "chip_family": "ESP32-H2", "flash_size": size, "transport": "uart", "features": features,
                    "size_group": "thread-br-h2-ncp"}
        boards = [
            board("thread-br-h2-ncp", "Thread BR board, H2: ZRHP NCP", "4MB", "esp32h2,thread-br-h2"),
            board("thread-br-h2-ncp-2mb", "Thread BR board, H2 with 2 MB flash: ZRHP NCP", "2MB",
                  "esp32h2,thread-br-h2,flash-2mb"),
        ]
        SITE.mark_size_groups(boards, "zigbee-rs ZRHP NCP")
        self.assertEqual({b["size_group"] for b in boards}, {"thread-br-h2-ncp"})
        self.assertEqual(boards[0]["size_group_title"],
                         "Thread BR board, H2 (2 MB / 4 MB, detected): zigbee-rs ZRHP NCP")
        # Without the group they stay apart.
        for b in boards:
            del b["size_group"], b["size_group_title"]
        SITE.mark_size_groups(boards, "zigbee-rs ZRHP NCP")
        self.assertFalse(any("size_group" in b for b in boards))

    def test_flash_and_psram_variants_form_one_group(self):
        def board(bid, size, psram, match):
            return {"id": bid, "title": f"Thread BR board, S3 ({size}): hub", "product": "zigbee-rs-hub",
                    "firmware": "tbr-hub", "chip_family": "ESP32-S3", "flash_size": size,
                    "psram": psram, "match": {"embedded_psram_mb": match}}
        boards = [board("thread-br-s3-hub-8mb", "8MB", "quad", [0, 2, 4]),
                  board("thread-br-s3-hub-8mb-opi", "8MB", "octal", [8, 16]),
                  board("thread-br-s3-hub-4mb-dev", "4MB", "quad", [0, 2, 4]),
                  board("thread-br-s3-hub-4mb-dev-opi", "4MB", "octal", [8, 16])]
        # Feature lists (MQTT only in the 8 MB images) do not split the group.
        for b in boards:
            b["features"] = ["mqtt"] if b["flash_size"] == "8MB" else []
        SITE.mark_size_groups(boards, "zigbee-rs hub")
        self.assertEqual({b["size_group"] for b in boards}, {"thread-br-s3-hub"})
        self.assertEqual(boards[0]["size_group_title"],
                         "Thread BR board, S3 (4 MB / 8 MB, octal/quad PSRAM, detected): zigbee-rs hub")
        # The same flash size and PSRAM twice is no choice.
        twins = [board("a", "8MB", "quad", [0, 2]), board("b", "8MB", "quad", [0, 2])]
        SITE.mark_size_groups(twins, "hub")
        self.assertNotIn("size_group", twins[0])

    def test_developer_edition_is_its_own_group(self):
        # The hub's 8 MB developer edition names its group itself: it must not join (and so break) the
        # standard flash/PSRAM group, whose 8 MB variants it duplicates.
        def board(bid, size, psram, match, **extra):
            return {"id": bid, "title": f"Thread BR board, S3 ({size}): hub", "product": "zigbee-rs-hub",
                    "firmware": "tbr-hub", "chip_family": "ESP32-S3", "flash_size": size, "psram": psram,
                    "match": {"embedded_psram_mb": match}, **extra}
        dev = {"edition": "devtools", "size_group": "thread-br-s3-hub-devtools",
               "size_group_title": "Thread BR board, S3 (8 MB, detected): hub, Developer edition (devtools)"}
        boards = [board("thread-br-s3-hub-8mb", "8MB", "quad", [0, 2, 4]),
                  board("thread-br-s3-hub-8mb-opi", "8MB", "octal", [8, 16]),
                  board("thread-br-s3-hub-4mb-dev", "4MB", "quad", [0, 2, 4]),
                  board("thread-br-s3-hub-4mb-dev-opi", "4MB", "octal", [8, 16]),
                  board("thread-br-s3-hub-8mb-devtools", "8MB", "quad", [0, 2, 4], **dev),
                  board("thread-br-s3-hub-8mb-devtools-opi", "8MB", "octal", [8, 16], **dev)]
        SITE.mark_size_groups(boards, "zigbee-rs hub")
        self.assertEqual([b["size_group"] for b in boards], ["thread-br-s3-hub"] * 4 + ["thread-br-s3-hub-devtools"] * 2)
        self.assertEqual(boards[4]["size_group_title"], dev["size_group_title"])
        self.assertNotIn("Developer", boards[0]["size_group_title"])

    def test_fingerprint_ignores_order_and_tracks_content(self):
        a = [("o/r", "ncp-v0.1.0", "1" * 64), ("o/h", "hub-v0.1.0", "2" * 64)]
        self.assertEqual(SITE.fingerprint(a), SITE.fingerprint(list(reversed(a))))
        self.assertNotEqual(SITE.fingerprint(a), SITE.fingerprint([a[0], ("o/h", "hub-v0.1.0", "3" * 64)]))


if __name__ == "__main__":
    unittest.main()


SIGN_SPEC = importlib.util.spec_from_file_location("sign_manifest", ROOT / "tools/ncp-release/sign_manifest.py")
SM = importlib.util.module_from_spec(SIGN_SPEC)
SIGN_SPEC.loader.exec_module(SM)


def openssl_has_ed25519():
    p = subprocess.run([SM.OPENSSL, "genpkey", "-algorithm", "ed25519"], capture_output=True)
    return p.returncode == 0 and b"PRIVATE KEY" in p.stdout


@unittest.skipUnless(os.environ.get("ZRH_REQUIRE_ED25519") == "1" or openssl_has_ed25519(),
                     "OpenSSL with Ed25519 (3.x) needed")
class FakeActions:
    """CI runs on master, newest first: id -> (commit, conclusion or None, {job: conclusion}, {artifact: expired})."""

    def __init__(self, runs):
        self.runs = runs

    def get(self, url, *, api=False, attempts=4):
        path = url.removeprefix(f"{SITE.API}/repos/{SITE.SENSOR_REPO}/actions/")
        if path.startswith("workflows/ci.yml/runs?branch=master&event=push"):
            return json.dumps({"workflow_runs": [
                {"id": int(i), "head_sha": sha, "conclusion": end, "status": "completed" if end else "in_progress"}
                for i, (sha, end, _, _) in self.runs.items()]}).encode()
        _, run_id, what = path.split("?")[0].split("/")
        if run_id not in self.runs:
            raise SITE.SiteError(f"GET {url}: HTTP 404")
        _, _, jobs, artifacts = self.runs[run_id]
        items = ([{"name": n, "conclusion": c, "status": "completed" if c else "queued"} for n, c in jobs.items()]
                 if what == "jobs" else [{"name": n, "expired": e} for n, e in artifacts.items()])
        page = int(url.rsplit("page=", 1)[1])
        return json.dumps({what: items[(page - 1) * 100:page * 100]}).encode()


class SensorFirmwareTests(unittest.TestCase):
    """Which CI run the sensor firmware of a refreshed site comes from."""

    JOBS = {job: "success" for job, _ in SITE.SENSOR_ARTIFACTS.values()}
    FILES = {name: False for _, name in SITE.SENSOR_ARTIFACTS.values()}
    GOOD = ("b" * 40, "success", JOBS, FILES)

    def pick(self, live, runs):
        log = io.StringIO()
        with mock.patch.object(SITE, "http_get", FakeActions(runs).get), contextlib.redirect_stdout(log):
            return (*SITE.pick_firmware(live), log.getvalue())

    def test_live_run_is_kept_while_it_has_the_firmware(self):
        newer = ("c" * 40, "success", self.JOBS, self.FILES)
        self.assertEqual(self.pick("7", {"8": newer, "7": self.GOOD})[:2], ("7", ""))

    def test_live_run_started_again_gives_way_to_an_older_one(self):
        # hub-v0.7.9: the live site's run was cancelled and started again just before the refresh.
        again = ("c" * 40, None, dict.fromkeys(self.JOBS), {"nrf52840-radio-lab": False})
        cancelled = ("d" * 40, "cancelled", dict.fromkeys(self.JOBS, "cancelled"), {})
        run, commit, log = self.pick("9", {"9": again, "8": cancelled, "7": self.GOOD})
        self.assertEqual((run, commit), ("7", "b" * 40))
        self.assertIn("not run 9 (the live site's): has no esp32c6-sensor-firmware", log)
        self.assertIn("not run 8 (cancelled", log)

    def test_unfinished_run_with_the_firmware_is_taken(self):
        many = {f"job {n}": None for n in range(150)}
        running = ("c" * 40, None, {**many, **self.JOBS}, self.FILES)
        self.assertEqual(self.pick("9", {"8": running, "7": self.GOOD})[:2], ("8", "c" * 40))

    def test_failed_expired_and_half_done_runs_are_passed_over(self):
        failed = ("c" * 40, None, {**self.JOBS, "Test": "failure"}, self.FILES)
        expired = ("d" * 40, "success", self.JOBS, {**self.FILES, "bl702-sensor-firmware": True})
        uploaded_then_failed = ("e" * 40, "cancelled", {**self.JOBS, "Build ESP32-H2 sensor": "cancelled"}, self.FILES)
        run, _, log = self.pick("0", {"9": failed, "8": expired, "7": uploaded_then_failed, "6": self.GOOD})
        self.assertEqual(run, "6")
        for reason in ("failed: Test", "has no bl702-sensor-firmware", "Build ESP32-H2 sensor: cancelled"):
            self.assertIn(reason, log)

    def test_no_run_has_it(self):
        run, commit, log = self.pick("9", {"8": ("c" * 40, "cancelled", {}, {})})
        self.assertEqual((run, commit), ("0", ""))
        self.assertIn("the site goes out without it", log)

    def resolve(self, runs, status):
        out = Path(self.enterContext(tempfile.TemporaryDirectory())) / "out"
        args = mock.Mock(site="https://site", repo=["o/r:x"], keep=5, force=True, revision="")
        with mock.patch.object(SITE, "http_get", FakeActions(runs).get), \
                mock.patch.object(SITE, "live_status", return_value=status), \
                mock.patch.object(SITE, "live_fingerprint", return_value="old"), \
                mock.patch.object(SITE, "collect", return_value=[]), \
                mock.patch.dict(os.environ, {"GITHUB_OUTPUT": str(out)}), \
                contextlib.redirect_stdout(io.StringIO()):
            SITE.cmd_resolve(args)
        return dict(line.split("=", 1) for line in out.read_text().splitlines())

    def test_outputs_keep_the_sites_revision_and_name_the_firmwares(self):
        status = {"revision": "a" * 40, "firmware_available": True, "workflow_run": "https://x/actions/runs/9",
                  "firmware_jobs": dict.fromkeys(SITE.SENSOR_JOBS, "success")}
        got = self.resolve({"7": self.GOOD}, status)
        self.assertEqual((got["revision"], got["sensor_run_id"], got["firmware_revision"]), ("a" * 40, "7", "b" * 40))
        self.assertEqual(got["esp32h2_result"], "success")
        # The next refresh: the live site names the firmware's own commit, and keeps it.
        status.update(workflow_run="https://x/actions/runs/7", firmware_revision="b" * 40)
        got = self.resolve({"8": ("c" * 40, "success", self.JOBS, self.FILES), "7": self.GOOD}, status)
        self.assertEqual((got["sensor_run_id"], got["firmware_revision"]), ("7", "b" * 40))
        got = self.resolve({}, status)
        self.assertEqual((got["sensor_run_id"], got["firmware_revision"], got["bl702_result"]), ("0", "a" * 40, "skipped"))

    def test_job_and_artifact_names_are_those_of_ci(self):
        ci = (ROOT / ".github/workflows/ci.yml").read_text()
        for job, name in SITE.SENSOR_ARTIFACTS.values():
            self.assertIn(f"\n    name: {job}\n", ci)
            self.assertIn(f"\n          name: {name}\n", ci)


class SignatureTests(unittest.TestCase):
    """The site build checks signatures against the committed keys; throwaway keys made here only."""

    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)
        self.repo = self.root / "repo"
        (self.repo / "keys").mkdir(parents=True)
        self.current = self.keypair("current", SITE.KEY_FILES[0])
        self.next = self.keypair("next", SITE.KEY_FILES[1])

    def keypair(self, name, pub_name):
        key = self.root / f"{name}.pem"
        subprocess.run([SM.OPENSSL, "genpkey", "-algorithm", "ed25519", "-out", str(key)], check=True)
        pub = self.root / f"{name}.pub.pem"
        subprocess.run([SM.OPENSSL, "pkey", "-in", str(key), "-pubout", "-out", str(pub)], check=True)
        self.pubs = getattr(self, "pubs", {})
        self.pubs[pub_name] = pub
        return key

    def commit(self, *names):
        for name in SITE.KEY_FILES:
            (self.repo / name).unlink(missing_ok=True)
        for name in names:
            (self.repo / name).write_bytes(self.pubs[name].read_bytes())

    def signed(self, key, tag="ncp-v0.6.0", tamper=None, gecko=False):
        tag, (m, assets, pre, published) = release(tag, tag[5:], published="2026-12-04T10:00:00Z")
        m["repository"] = "o/r"
        if gecko:
            with_gecko(m, assets)
        raw = json.dumps(m).encode()
        assets["release-manifest.json"] = raw
        d = self.root / f"sign-{len(list(self.root.iterdir()))}"
        d.mkdir()
        (d / "release-manifest.json").write_bytes(raw)
        assets[SITE.SIG_ASSET] = json.dumps(SM.sign(key, d / "release-manifest.json")).encode()
        images = SM.sign_images(key, d / "release-manifest.json")
        if tamper == "statement":
            images["images"][0]["signature"] = images["images"][1]["signature"]
        assets[SITE.IMAGES_ASSET] = json.dumps(images).encode()
        if tamper == "manifest":
            m = {**m, "commit": "d" * 40}
            assets["release-manifest.json"] = json.dumps(m).encode()
        return tag, (m, assets, pre, published)

    def fetch(self, releases):
        fake = FakeGitHub(dict(releases))
        out = self.root / f"out-{len(list(self.root.iterdir()))}"
        args = mock.Mock(repo=["o/r:ncp-v"], keep=5, out=str(out), keys=str(self.repo))
        with mock.patch.object(SITE, "http_get", fake.get):
            SITE.cmd_fetch(args)
        return out, json.loads((out / "releases.json").read_text())

    def test_a_signed_release_is_verified_and_its_statements_listed(self):
        self.commit(*SITE.KEY_FILES)
        out, index = self.fetch([self.signed(self.current)])
        rel = index["products"][0]["releases"][0]
        self.assertEqual(rel["signature"]["state"], "verified")
        self.assertEqual(rel["signature"]["key_id"], SM.key_id(SM.raw_public_key(self.current)))
        self.assertEqual(rel["channel"], "stable")
        app = next(f for f in rel["boards"][0]["files"] if f["role"] == "app")
        self.assertIn("role app\n", app["statement"])
        self.assertEqual(app["statement_signature"]["alg"], "ed25519")
        self.assertEqual([k["id"] for k in index["trust"]["release_keys"]],
                         [SM.key_id(SM.raw_public_key(k)) for k in (self.current, self.next)])
        # Mirrored for the page's own check.
        self.assertTrue((out / "releases/ncp-v0.6.0/release-manifest.json.sig").is_file())
        SITE.cmd_check(mock.Mock(dir=str(out)))

    def test_gecko_images_carry_their_signed_statements(self):
        self.commit(*SITE.KEY_FILES)
        out, index = self.fetch([self.signed(self.current, gecko=True)])
        ncp, nv = index["products"][0]["releases"][0]["gecko_images"]
        self.assertIn("board sonoff-dongle-m-mg24-ncp\nrole file\nname sonoff-dongle-m-mg24-ncp.gbl\n", ncp["statement"])
        self.assertEqual(ncp["statement_signature"]["alg"], "ed25519")
        self.assertIn("board efr32mg24-nv-clear\nrole file\n", nv["statement"])
        SITE.cmd_check(mock.Mock(dir=str(out)))

    def test_rotation_the_next_key_verifies_while_both_are_committed(self):
        self.commit(*SITE.KEY_FILES)
        _, index = self.fetch([self.signed(self.next)])
        self.assertEqual(index["products"][0]["releases"][0]["signature"]["state"], "verified")
        # With the current key alone, a release signed with the next one fails the build.
        self.commit(SITE.KEY_FILES[0])
        with self.assertRaisesRegex(SITE.SiteError, "not a trusted one"):
            self.fetch([self.signed(self.next)])

    def test_a_wrong_signature_or_statement_fails_the_build(self):
        self.commit(*SITE.KEY_FILES)
        with self.assertRaisesRegex(SITE.SiteError, "does not verify"):
            self.fetch([self.signed(self.current, tamper="manifest")])
        with self.assertRaisesRegex(SITE.SiteError, "does not verify"):
            self.fetch([self.signed(self.current, tamper="statement")])
        stranger = self.keypair("stranger", "stranger.pub.pem")
        with self.assertRaises(SITE.SiteError):
            self.fetch([self.signed(stranger)])

    def test_an_unsigned_release_from_after_signing_fails_the_build(self):
        self.commit(*SITE.KEY_FILES)
        # From before signing: listed, unsigned.
        _, index = self.fetch([release("ncp-v0.1.8", "0.1.8", published="2026-12-04T10:00:00Z")])
        self.assertEqual(index["products"][0]["releases"][0]["signature"]["state"], "unsigned")
        # Above the cutoff (a release, a pre-release): refused, the live site stays.
        for tag in ("ncp-v0.1.9", "ncp-v0.2.0-rc.1"):
            with self.assertRaisesRegex(SITE.SiteError, "newer than ncp-v0.1.8"):
                self.fetch([release(tag, tag[5:], published="2026-12-08T10:00:00Z")])
        # Newer than the newest signed release of a repository without a cutoff.
        with mock.patch.dict(SITE.UNSIGNED_UNTIL, clear=True):
            with self.assertRaisesRegex(SITE.SiteError, "newer than the newest signed release"):
                self.fetch([self.signed(self.current, tag="ncp-v0.6.0"),
                            release("ncp-v0.6.1", "0.6.1", published="2026-12-08T10:00:00Z")])
            _, index = self.fetch([self.signed(self.current, tag="ncp-v0.6.0"),
                                   release("ncp-v0.5.9", "0.5.9", published="2026-12-01T10:00:00Z")])
            self.assertEqual([r["signature"]["state"] for r in index["products"][0]["releases"]],
                             ["verified", "unsigned"])
        # The manifest's own word counts for nothing: a version that is not the tag's fails the build, and a
        # manifest "channel": "dev" on a production tag (no -dev suffix, not a GitHub pre-release) does not make
        # it a development build; nor does a -dev tag that GitHub does not mark as a pre-release.
        tag, (m, assets, pre, published) = release("ncp-v9.9.9", "0.1.0", published="2026-12-08T10:00:00Z")
        with self.assertRaisesRegex(SITE.SiteError, "says version '0.1.0', its tag 9.9.9"):
            self.fetch([(tag, (m, assets, pre, published))])
        tag, (m, assets, pre, published) = release("ncp-v9.9.9", "9.9.9", published="2026-12-08T10:00:00Z")
        m["channel"] = "dev"
        assets["release-manifest.json"] = json.dumps(m).encode()
        with self.assertRaisesRegex(SITE.SiteError, "newer than ncp-v0.1.8"):
            self.fetch([(tag, (m, assets, pre, published))])
        with self.assertRaisesRegex(SITE.SiteError, "newer than ncp-v0.1.8"):
            self.fetch([release("ncp-v0.2.0-dev.1", "0.2.0-dev.1", published="2026-12-08T10:00:00Z")])
        # A development build is listed as one; without committed keys nothing is refused.
        _, index = self.fetch([release("ncp-v0.2.0-dev.1", "0.2.0-dev.1", published="2026-12-08T10:00:00Z",
                                       prerelease=True)])
        self.assertEqual(index["products"][0]["releases"][0]["channel"], "dev")
        self.commit()
        _, index = self.fetch([release("ncp-v0.1.9", "0.1.9", published="2026-12-08T10:00:00Z")])
        self.assertEqual(index["products"][0]["releases"][0]["signature"]["state"], "unsigned")

    def test_an_unsigned_release_is_listed_as_unsigned(self):
        self.commit(*SITE.KEY_FILES)
        _, index = self.fetch([release("ncp-v0.5.0-dev.1", "0.5.0-dev.1", published="2026-12-04T10:00:00Z", prerelease=True)])
        rel = index["products"][0]["releases"][0]
        self.assertEqual((rel["signature"]["state"], rel["channel"]), ("unsigned", "dev"))
        self.assertNotIn("statement", rel["boards"][0]["files"][0])
        # Without committed keys nothing can be checked: a signed release is `unchecked`.
        self.commit()
        _, index = self.fetch([self.signed(self.current)])
        self.assertEqual(index["products"][0]["releases"][0]["signature"]["state"], "unchecked")
        self.assertEqual(index["trust"]["release_keys"], [])

    def split(self, key, tag="ncp-v0.7.1", tamper=None):
        """A release with two manifests (zigbee-rs-hub from 0.7.1 on): the signed one keeps each board's id and
        app file and names the full one by its size and SHA-256; the full one has everything."""
        tag, (full, assets, pre, published) = release(tag, tag[5:], published="2026-12-15T10:00:00Z")
        full["repository"] = "o/r"
        full["boards"][0]["install_steps"] = ["Hold BOOT, then plug it in."]
        full["extra_files"] = []
        full_raw = json.dumps(full).encode()
        assets["release-manifest-full.json"] = full_raw
        signed = {k: full[k] for k in ("schema", "product", "name", "repository", "tag", "version", "commit")}
        signed["extra_files"] = [{"role": SITE.FULL_ROLE, "name": "release-manifest-full.json",
                                  "size": len(full_raw), "sha256": hashlib.sha256(full_raw).hexdigest()}]
        signed["boards"] = [{"id": b["id"], "app_version": b["app_version"], "files": {"app": b["files"]["app"]}}
                            for b in full["boards"]]
        raw = json.dumps(signed).encode()
        assets["release-manifest.json"] = raw
        d = self.root / f"sign-{len(list(self.root.iterdir()))}"
        d.mkdir()
        (d / "release-manifest.json").write_bytes(raw)
        (d / "release-manifest-full.json").write_bytes(full_raw)
        assets[SITE.SIG_ASSET] = json.dumps(SM.sign(key, d / "release-manifest.json")).encode()
        assets[SITE.IMAGES_ASSET] = json.dumps(SM.sign_images(key, d / "release-manifest.json")).encode()
        if tamper == "full":
            assets["release-manifest-full.json"] = full_raw.replace(b"Hold BOOT", b"Hold RST!")
        return tag, (full, assets, pre, published)

    def test_a_release_with_two_manifests_is_read_from_the_full_one_the_signed_one_names(self):
        self.commit(*SITE.KEY_FILES)
        out, index = self.fetch([self.split(self.current)])
        rel = index["products"][0]["releases"][0]
        self.assertEqual(rel["signature"]["state"], "verified")
        board = rel["boards"][0]
        # The boards come from the full manifest: every part, the flash roles, the steps; each with its statement.
        self.assertEqual(board["install_steps"], ["Hold BOOT, then plug it in."])
        self.assertEqual(sorted(f["role"] for f in board["files"]), sorted(PARTS))
        self.assertTrue(all("role " + f["role"] + "\n" in f["statement"] for f in board["files"]))
        self.assertEqual(rel["full_manifest_download"], "https://dl/ncp-v0.7.1/release-manifest-full.json")
        # Both mirrored for the page's own check (the signed one, then the full one against its entry).
        site = out / "releases/ncp-v0.7.1"
        self.assertEqual(hashlib.sha256((site / "release-manifest-full.json").read_bytes()).hexdigest(),
                         json.loads((site / "release-manifest.json").read_text())["extra_files"][0]["sha256"])
        SITE.cmd_check(mock.Mock(dir=str(out)))
        # A full manifest that is not the one the signature covers fails the build.
        with self.assertRaisesRegex(SITE.SiteError, "does not match release-manifest.json"):
            self.fetch([self.split(self.current, tamper="full")])
        # Without committed keys it is read the same way, `unchecked`.
        self.commit()
        _, index = self.fetch([self.split(self.current)])
        rel = index["products"][0]["releases"][0]
        self.assertEqual((rel["signature"]["state"], rel["boards"][0]["install_steps"]),
                         ("unchecked", ["Hold BOOT, then plug it in."]))
