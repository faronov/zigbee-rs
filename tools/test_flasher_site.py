import hashlib
import subprocess
import importlib.util
import json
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


def hub_release_with_dongle(tag, version, *, published):
    """A hub release whose second board must not be installed through ESP Web Tools."""
    tag, (m, assets, pre, published) = release(tag, version, published=published)
    m["product"], m["name"] = "zigbee-rs-hub", "zigbee-rs hub"
    dongle = {"app": (0x660000, b"\xe9dongle-app"), "otadata_ota1": (0x5D000, b"\x02\0\0\0" + b"\xff" * 28)}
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
    assets.update({files[role]["name"]: data for role, (_, data) in dongle.items()})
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


class FlasherSiteTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)

    def fetch(self, releases, keep=5):
        fake = FakeGitHub(dict(releases))
        out = self.root / f"out-{len(list(self.root.iterdir()))}"
        args = mock.Mock(repo=["o/r:ncp-v"], keep=keep, out=str(out))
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
        SITE.cmd_check(mock.Mock(dir=str(out)))
        # A stray manifest for it fails the check.
        (out / "releases/ncp-v0.3.0/sonoff-dongle-max.erase.json").write_text("{}")
        with self.assertRaisesRegex(SITE.SiteError, "without web install"):
            SITE.cmd_check(mock.Mock(dir=str(out)))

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
        self.assertIn("Back up first: the install erases the whole chip.", page)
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


@unittest.skipUnless(openssl_has_ed25519(), "OpenSSL with Ed25519 (3.x) needed")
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

    def signed(self, key, tag="ncp-v0.6.0", tamper=None):
        tag, (m, assets, pre, published) = release(tag, tag[5:], published="2026-12-04T10:00:00Z")
        m["repository"] = "o/r"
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
