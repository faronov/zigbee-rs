**English** | [Русский](README.ru.md)

# Default loader keys

Public halves of the project's own ECDSA P-256 image-signing key (the same
key as `products/bl702-xt-zb1/keys/`). Product layout files
(`products/*/boot/*.layout`) name `own-ec-p256.xy.hex` as their default
`key-file`; a build overrides it with `<PREFIX>_OTA_KEY_XY` (and adds keys
with `<PREFIX>_OTA_KEY2_XY`/`_KEY3_XY`).

- `own-ec-p256.xy.hex`: raw `X || Y`, 128 hex digits, what the loaders embed.
- `own-ec-p256.pub.pem`: the same public key for `imgtool verify`.

The private key is never committed. Release CI reads it from the
`NCP_FW_SIGNING_KEY` secret.

The key was rotated on 2026-12-05: the private half of the first key was
lost before it signed any release. Loaders and images built before that
trust only the first key and need one serial or USB flash to accept
images signed with this one.
