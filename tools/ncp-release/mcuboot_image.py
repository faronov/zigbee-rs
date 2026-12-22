"""MCUboot images for the bootloader of devbis/nrf-ncp (GTW360): build and check.

    mcuboot_image.py verify FILE.bin        # describes a signed image, or fails
    mcuboot_image.py public-key             # the key the bootloader checks with, PEM

The bootloader (release 2.9.2-20251110: MCUboot v2.1.0-dev of NCS 2.9.2,
swap-using-move) accepts an image signed with MCUboot's own development key
`root-ec-p256.pem`. **That private key is public** (it is in the MCUboot
repository, and below): the signature shows that an image arrived intact, not
who made it. It is not a signature of the zigbee-rs project; the project's
release signing (sign_manifest.py) is separate and covers the file as a whole.

Image: a 32-byte header (magic 0x96f3b83d) padded to 0x200, the application,
an unprotected TLV area (0x6907) with the SHA-256 of header and application
(0x10), the SHA-256 of the public key's SubjectPublicKeyInfo (0x01) and the
ECDSA-P256 signature of the first (0x22), as imgtool writes them. The
signature is deterministic (RFC 6979), so a release stays reproducible.
Only the standard library is used; CI cross-checks with imgtool.
"""

from __future__ import annotations

import base64
import hashlib
import hmac
import struct
import sys
from pathlib import Path

IMAGE_MAGIC = 0x96F3B83D
TLV_INFO_MAGIC = 0x6907
TLV_KEYHASH, TLV_SHA256, TLV_ECDSA_SIG = 0x01, 0x10, 0x22
HEADER_SIZE = 0x200
HEADER = struct.Struct("<IIHHIIBBHII")

# The bootloader's compiled-in flash map (read from its image).
PRIMARY_START, SLOT_SIZE, SECTOR = 0xC000, 0x75000, 0x1000
# The slot without its trailer sector (what the bootloader boots) and without
# the sector swap-using-move shifts an image by.
MAX_SIGNED_IMAGE = SLOT_SIZE - 2 * SECTOR
RAM = (0x2000_0000, 0x2004_0000)

# MCUboot's public development key, root-ec-p256.pem.
DEV_KEY = 0xD798D52F8301243BD3542B7E55ED4C74611900B0F9505A824FE1E8EC063BCFF1

# ── P-256 (FIPS 186-4), affine and slow: one signature per image ─────

P = 2**256 - 2**224 + 2**192 + 2**96 - 1
N = 0xFFFFFFFF00000000FFFFFFFFFFFFFFFFBCE6FAADA7179E84F3B9CAC2FC632551
A = P - 3
B = 0x5AC635D8AA3A93E7B3EBBD55769886BC651D06B0CC53B0F63BCE3C3E27D2604B
G = (0x6B17D1F2E12C4247F8BCE6E563A440F277037D812DEB33A0F4A13945D898C296,
     0x4FE342E2FE1A7F9B8EE7EB4A7C0F9E162BCE33576B315ECECBB6406837BF51F5)


class McubootError(Exception):
    pass


def _add(p, q):
    if p is None:
        return q
    if q is None:
        return p
    if p[0] == q[0]:
        if (p[1] + q[1]) % P == 0:
            return None
        slope = (3 * p[0] * p[0] + A) * pow(2 * p[1], -1, P)
    else:
        slope = (q[1] - p[1]) * pow(q[0] - p[0], -1, P)
    x = (slope * slope - p[0] - q[0]) % P
    return x, (slope * (p[0] - x) - p[1]) % P


def _mul(k, point):
    result = None
    while k:
        if k & 1:
            result = _add(result, point)
        point = _add(point, point)
        k >>= 1
    return result


def _nonces(key: int, digest: bytes):
    """RFC 6979 3.2 with SHA-256."""
    material = key.to_bytes(32, "big") + (int.from_bytes(digest, "big") % N).to_bytes(32, "big")
    k, v = bytes(32), b"\x01" * 32
    for step in (b"\x00", b"\x01"):
        k = hmac.digest(k, v + step + material, "sha256")
        v = hmac.digest(k, v, "sha256")
    while True:
        v = hmac.digest(k, v, "sha256")
        candidate = int.from_bytes(v, "big")
        if 0 < candidate < N:
            yield candidate
        k = hmac.digest(k, v + b"\x00", "sha256")
        v = hmac.digest(k, v, "sha256")


def sign(key: int, digest: bytes) -> tuple[int, int]:
    e = int.from_bytes(digest, "big")
    for nonce in _nonces(key, digest):
        r = _mul(nonce, G)[0] % N
        s = pow(nonce, -1, N) * (e + r * key) % N
        if r and s:
            return r, s
    raise AssertionError("unreachable")


def verify_signature(public: tuple[int, int], digest: bytes, r: int, s: int) -> bool:
    if not (0 < r < N and 0 < s < N):
        return False
    w = pow(s, -1, N)
    e = int.from_bytes(digest, "big")
    point = _add(_mul(e * w % N, G), _mul(r * w % N, public))
    return point is not None and point[0] % N == r


def _der_int(value: int) -> bytes:
    body = value.to_bytes(value.bit_length() // 8 + 1, "big")
    return bytes([2, len(body)]) + body


def _der_signature(r: int, s: int) -> bytes:
    body = _der_int(r) + _der_int(s)
    return bytes([0x30, len(body)]) + body


def _parse_der_signature(der: bytes) -> tuple[int, int]:
    if len(der) < 8 or der[0] != 0x30 or der[1] != len(der) - 2:
        raise McubootError("signature is not a DER sequence")
    values, at = [], 2
    for _ in range(2):
        if at + 2 > len(der) or der[at] != 2 or at + 2 + der[at + 1] > len(der):
            raise McubootError("signature is not two DER integers")
        values.append(int.from_bytes(der[at + 2:at + 2 + der[at + 1]], "big"))
        at += 2 + der[at + 1]
    if at != len(der):
        raise McubootError("trailing bytes in the signature")
    return values[0], values[1]


def public_key(key: int = DEV_KEY) -> tuple[int, int]:
    return _mul(key, G)


def public_key_info(public: tuple[int, int]) -> bytes:
    """The SubjectPublicKeyInfo (DER)."""
    prefix = bytes.fromhex("3059301306072a8648ce3d020106082a8648ce3d030107034200")
    return prefix + b"\x04" + public[0].to_bytes(32, "big") + public[1].to_bytes(32, "big")


def key_hash(public: tuple[int, int]) -> bytes:
    """What the bootloader compares the key hash TLV with."""
    return hashlib.sha256(public_key_info(public)).digest()


# ── Images ───────────────────────────────────────────────────────────

def _tlv(kind: int, value: bytes) -> bytes:
    return struct.pack("<BBH", kind, 0, len(value)) + value


def build(app: bytes, version: tuple[int, int, int], key: int = DEV_KEY) -> bytes:
    """`app` (linked at PRIMARY_START + HEADER_SIZE) as a signed image."""
    header = HEADER.pack(IMAGE_MAGIC, 0, HEADER_SIZE, 0, len(app), 0, *version, 0, 0)
    payload = header.ljust(HEADER_SIZE, b"\0") + app
    digest = hashlib.sha256(payload).digest()
    tlvs = (_tlv(TLV_SHA256, digest) + _tlv(TLV_KEYHASH, key_hash(public_key(key)))
            + _tlv(TLV_ECDSA_SIG, _der_signature(*sign(key, digest))))
    return payload + struct.pack("<HH", TLV_INFO_MAGIC, 4 + len(tlvs)) + tlvs


def verify(image: bytes, public: tuple[int, int] | None = None) -> dict:
    """Check `image` as the bootloader does, and what it does not check: the
    vector table and the room for a later swap. Returns its description."""
    public = public or public_key()
    if len(image) < HEADER.size:
        raise McubootError("shorter than an image header")
    magic, load, header_size, protected, size, flags, major, minor, revision, build_number, _ = \
        HEADER.unpack_from(image)
    if magic != IMAGE_MAGIC:
        raise McubootError(f"bad magic 0x{magic:08x}")
    if (load, header_size, protected, flags) != (0, HEADER_SIZE, 0, 0):
        raise McubootError(f"header fields the bootloader's own images do not use: load 0x{load:x}, header "
                           f"0x{header_size:x}, protected TLVs {protected}, flags 0x{flags:x}")
    end = header_size + size
    if len(image) < end + 4:
        raise McubootError("truncated: no TLV area")
    info, total = struct.unpack_from("<HH", image, end)
    if info != TLV_INFO_MAGIC or end + total != len(image):
        raise McubootError("bad TLV area, or bytes after it")
    if len(image) > MAX_SIGNED_IMAGE:
        raise McubootError(f"{len(image)} bytes exceed the slot's {MAX_SIGNED_IMAGE}")
    tlvs, at = {}, end + 4
    while at < len(image):
        if at + 4 > len(image):
            raise McubootError("truncated TLV")
        kind, _, length = struct.unpack_from("<BBH", image, at)
        if at + 4 + length > len(image) or kind in tlvs:
            raise McubootError("truncated or repeated TLV")
        tlvs[kind] = image[at + 4:at + 4 + length]
        at += 4 + length
    if sorted(tlvs) != [TLV_KEYHASH, TLV_SHA256, TLV_ECDSA_SIG]:
        raise McubootError(f"TLVs {sorted(tlvs)}")
    digest = hashlib.sha256(image[:end]).digest()
    if tlvs[TLV_SHA256] != digest:
        raise McubootError("SHA-256 mismatch")
    if tlvs[TLV_KEYHASH] != key_hash(public):
        raise McubootError("signed with a key the bootloader does not hold")
    if not verify_signature(public, digest, *_parse_der_signature(tlvs[TLV_ECDSA_SIG])):
        raise McubootError("signature mismatch")
    start, limit = PRIMARY_START + header_size, PRIMARY_START + end
    vectors = struct.unpack_from("<64I", image, header_size)
    if not RAM[0] < vectors[0] <= RAM[1] or vectors[0] % 8:
        raise McubootError(f"initial stack pointer 0x{vectors[0]:08x} is not in RAM")
    if start % 256:
        raise McubootError("vector table not aligned for VTOR")
    for index, vector in enumerate(vectors[1:], 1):
        if vector and not (vector & 1 and start <= vector < limit):
            raise McubootError(f"vector {index} (0x{vector:08x}) is outside the image 0x{start:x}..0x{limit:x}: "
                               "not linked for this slot")
    if not vectors[1]:
        raise McubootError("no reset vector")
    return {
        "version": f"{major}.{minor}.{revision}+{build_number}", "image_size": size,
        "signed_size": len(image), "slot_free": MAX_SIGNED_IMAGE - len(image),
        "sha256": digest.hex(), "reset": f"0x{vectors[1] & ~1:08x}",
    }


def main() -> None:
    if sys.argv[1:] == ["public-key"]:
        text = base64.b64encode(public_key_info(public_key())).decode()
        lines = "\n".join(text[i:i + 64] for i in range(0, len(text), 64))
        print(f"-----BEGIN PUBLIC KEY-----\n{lines}\n-----END PUBLIC KEY-----")
        return
    if len(sys.argv) != 3 or sys.argv[1] != "verify":
        sys.exit(__doc__)
    try:
        for key, value in verify(Path(sys.argv[2]).read_bytes()).items():
            print(f"{key}: {value}")
    except (McubootError, OSError) as error:
        sys.exit(f"mcuboot_image: {error}")


if __name__ == "__main__":
    main()
