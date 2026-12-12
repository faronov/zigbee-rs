**English** | [Русский](README.ru.md)

# Release keys

`release-manifest-ed25519.pub.pem` (slot 0, the current key) and
`release-manifest-ed25519-2.pub.pem` (slot 1, the next key, offline until a
rotation) are the public halves of the Ed25519 release key that signs
`release-manifest.json` and `image-signatures.json` of the NCP releases
(`ncp-v*`, `.github/workflows/ncp-release.yml`) and of the hub releases
(faronov/zigbee-rs-hub `hub-v*`). They are the same files as
faronov/zigbee-rs-hub's `keys/`; the design, rotation, revocation and the
maintainer's checklist are in its
[docs/release-signing.md](https://github.com/faronov/zigbee-rs-hub/blob/main/docs/release-signing.md).

| Slot | File | Key id | Raw public key (hex) |
|---|---|---|---|
| 0, current (signs) | `release-manifest-ed25519.pub.pem` | `9f5af66f6b888699` | `cc7005fc5da1e02f873335f7fd11d68ad93e722a6d080442622d817a5e063de0` |
| 1, next (offline, for a rotation) | `release-manifest-ed25519-2.pub.pem` | `67bc87d9f9844409` | `9b28e5b2be4c0a5837cf309d9c895a5c6912a9d0cc3e106edc37b9d69d7ab4dd` |

The private keys are never committed; the current key exists online only as
the environment secret `RELEASE_MANIFEST_SIGNING_KEY` of the protected
environment `release-signing` (required reviewer, `ncp-v*` tags only),
next to `NCP_FW_SIGNING_KEY`.

Used here by:

- `ncp-release.yml`: a production tag fails without
  `release-manifest-ed25519.pub.pem`; `sign` and `publish` verify the
  signatures with both files (`tools/ncp-release/sign_manifest.py
  --verify`);
- the web flasher's site build (`tools/flasher_site.py fetch`): every
  release's signature and statements are verified against them before the
  release is mirrored, and their raw keys go into `releases.json` (`trust`)
  for the page's own check in the browser.

The NCP firmware's own `FW_*` key is a different one (ECDSA P-256,
`bootloaders/keys/`).
