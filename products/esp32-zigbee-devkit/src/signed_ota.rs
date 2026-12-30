//! The keys this product trusts for updates (feature `signed-ota`): from
//! `boot/app-verify.conf`, checked by [`esp_ota::signed_writer`].

mod keys {
    include!(concat!(env!("OUT_DIR"), "/app_verify.rs"));
}
pub use keys::TRUSTED_KEYS;

#[cfg(test)]
mod tests {
    use super::TRUSTED_KEYS;
    use mcuboot_image::TrustedKey;

    #[test]
    fn build_trusts_the_configured_key() {
        let own: [u8; 64] = {
            let text = include_str!("../../../bootloaders/keys/own-ec-p256.xy.hex");
            let digits: String = text
                .lines()
                .filter(|line| !line.trim_start().starts_with('#'))
                .flat_map(|line| line.chars())
                .filter(|c| c.is_ascii_hexdigit())
                .collect();
            let mut xy = [0u8; 64];
            for (index, byte) in xy.iter_mut().enumerate() {
                *byte = u8::from_str_radix(&digits[index * 2..index * 2 + 2], 16).unwrap();
            }
            xy
        };
        assert_eq!(TRUSTED_KEYS.len(), 1);
        assert_eq!(TRUSTED_KEYS[0].key_hash(), TrustedKey::new(own).key_hash());
    }
}
