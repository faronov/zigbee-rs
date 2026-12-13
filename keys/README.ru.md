[English](README.md) | **Русский**
<!-- source: README.md sha256:38c9bdb29f46 -->

# Ключи релизов

`release-manifest-ed25519.pub.pem` (слот 0, текущий ключ) и
`release-manifest-ed25519-2.pub.pem` (слот 1, следующий ключ, хранится офлайн
до ротации) — открытые половины релизного ключа Ed25519. Им подписываются
`release-manifest.json` и `image-signatures.json` релизов NCP (`ncp-v*`,
`.github/workflows/ncp-release.yml`) и релизов хаба (faronov/zigbee-rs-hub
`hub-v*`). Это те же файлы, что в `keys/` репозитория faronov/zigbee-rs-hub;
устройство схемы, ротация, отзыв и чек-лист сопровождающего описаны в его
[docs/release-signing.md](https://github.com/faronov/zigbee-rs-hub/blob/main/docs/release-signing.md).

| Слот | Файл | Key id | Сырой открытый ключ (hex) |
|---|---|---|---|
| 0, текущий (подписывает) | `release-manifest-ed25519.pub.pem` | `9f5af66f6b888699` | `cc7005fc5da1e02f873335f7fd11d68ad93e722a6d080442622d817a5e063de0` |
| 1, следующий (офлайн, для ротации) | `release-manifest-ed25519-2.pub.pem` | `67bc87d9f9844409` | `9b28e5b2be4c0a5837cf309d9c895a5c6912a9d0cc3e106edc37b9d69d7ab4dd` |

Закрытые ключи никогда не коммитятся. Текущий ключ существует онлайн только
как секрет окружения `RELEASE_MANIFEST_SIGNING_KEY` защищённого окружения
`release-signing` (обязательный ревьюер, только теги `ncp-v*`), рядом с
`NCP_FW_SIGNING_KEY`.

Где они используются в этом репозитории:

- `ncp-release.yml`: продакшн-тег без `release-manifest-ed25519.pub.pem`
  завершается ошибкой; шаги `sign` и `publish` проверяют подписи обоими
  файлами (`tools/ncp-release/sign_manifest.py
  --verify`);
- сборка сайта веб-прошивальщика (`tools/flasher_site.py fetch`): подпись и
  заявления каждого релиза проверяются этими ключами до зеркалирования релиза,
  а их сырые ключи попадают в `releases.json` (`trust`) для собственной
  проверки страницы в браузере.

Собственный ключ `FW_*` прошивки NCP — другой (ECDSA P-256,
`bootloaders/keys/`).
