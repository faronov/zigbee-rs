//! Health of the ESP32-C6/H2/C5 hardware RNG before its words become keys.
//!
//! The RNG gives one 32-bit word per read of its data register. A read of the
//! wrong register returns one value every time: on an ESP32-H2 v1.2 the PAC's
//! offset (0x08, there `LPPERI_RNG_CFG_REG`) reads 0, and on an older H2 the
//! v1.2 offset (0x0C, there `LPPERI_CPU_REG`) reads its reset value
//! 0x8000_0000 (`vendor/esp-hal/LOCAL-PATCHES.md`). Network keys, link keys
//! and PAN IDs drawn from such a source would repeat on every device and at
//! every boot.
//!
//! [`Entropy`] checks the words before `EspRadioPhy`'s
//! [`crate::PlatformServices::fill_random`] hands them out:
//!
//! - at start-up, [`STARTUP_WORDS`] words that must all differ (for uniformly
//!   random 32-bit words two equal ones among 16 occur with probability
//!   below 3e-8);
//! - then every word against the one drawn before it: SP 800-90B 4.4.1's
//!   repetition count test with the cutoff 1 + ceil(20 / 32) = 2 for a 32-bit
//!   sample, so a word equal to the previous one fails (a false alarm has
//!   probability 2^-32 per uniformly random word).
//!
//! A failure is final until reset: every later fill fails too and its output
//! is zeroed. `fill_random` then returns `MacError::SecurityError`, so
//! formation, a network key switch and the Trust Center's link keys are
//! refused (each caller fails on it) instead of using the words.

/// Words the start-up test draws.
pub(crate) const STARTUP_WORDS: usize = 16;

/// Why the RNG's words are refused.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Failure {
    /// Two equal words among the start-up test's.
    Startup(u32),
    /// A word equal to the one drawn before it.
    Repeated(u32),
}

impl Failure {
    /// The test that failed, for the log.
    pub(crate) const fn test(self) -> &'static str {
        match self {
            Self::Startup(_) => "start-up test",
            Self::Repeated(_) => "repetition count test",
        }
    }

    /// The repeated word.
    pub(crate) const fn word(self) -> u32 {
        match self {
            Self::Startup(word) | Self::Repeated(word) => word,
        }
    }
}

/// The checked RNG word stream (see the module documentation).
pub(crate) struct Entropy {
    last: u32,
    failed: Option<Failure>,
}

impl Entropy {
    /// Runs the start-up test on [`STARTUP_WORDS`] words from `next`.
    pub(crate) fn start(mut next: impl FnMut() -> u32) -> Self {
        let mut words = [0u32; STARTUP_WORDS];
        for word in &mut words {
            *word = next();
        }
        let failed = (0..STARTUP_WORDS)
            .find(|&i| words[i + 1..].contains(&words[i]))
            .map(|i| Failure::Startup(words[i]));
        Self {
            last: words[STARTUP_WORDS - 1],
            failed,
        }
    }

    /// The failure that ended the stream, if any.
    pub(crate) const fn failed(&self) -> Option<Failure> {
        self.failed
    }

    /// Fills `output` with words from `next` (little-endian, the last one
    /// cut), each checked against the one before it. On a failure, now or
    /// earlier, `output` is zeroed.
    pub(crate) fn fill(
        &mut self,
        output: &mut [u8],
        mut next: impl FnMut() -> u32,
    ) -> Result<(), Failure> {
        if let Some(failure) = self.failed {
            output.fill(0);
            return Err(failure);
        }
        for chunk in output.chunks_mut(4) {
            let word = next();
            if word == self.last {
                let failure = Failure::Repeated(word);
                self.failed = Some(failure);
                output.fill(0);
                return Err(failure);
            }
            self.last = word;
            chunk.copy_from_slice(&word.to_le_bytes()[..chunk.len()]);
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// xorshift32: distinct words for this test's lengths.
    fn healthy(seed: u32) -> impl FnMut() -> u32 {
        let mut x = seed;
        move || {
            x ^= x << 13;
            x ^= x >> 17;
            x ^= x << 5;
            x
        }
    }

    #[test]
    fn a_stuck_register_fails_the_start_up_test() {
        // The H2 v1.2 read at the PAC's offset, and an older H2 read at the
        // v1.2 offset (`LPPERI_CPU_REG`'s reset value).
        for stuck in [0, 0x8000_0000] {
            let mut entropy = Entropy::start(|| stuck);
            assert_eq!(entropy.failed(), Some(Failure::Startup(stuck)));
            let mut key = [0xAA; 16];
            assert_eq!(
                entropy.fill(&mut key, healthy(1)),
                Err(Failure::Startup(stuck))
            );
            assert_eq!(key, [0; 16]);
        }
        // Not only a constant: two alternating values fail as well.
        let mut flip = false;
        let entropy = Entropy::start(|| {
            flip = !flip;
            if flip { 0x1234_5678 } else { 0x9ABC_DEF0 }
        });
        assert_eq!(entropy.failed(), Some(Failure::Startup(0x1234_5678)));
    }

    #[test]
    fn healthy_words_fill_in_order() {
        let mut source = healthy(0x2545_F491);
        let mut entropy = Entropy::start(&mut source);
        assert_eq!(entropy.failed(), None);
        let mut expected = healthy(0x2545_F491);
        for _ in 0..STARTUP_WORDS {
            expected();
        }
        let mut out = [0u8; 18];
        assert_eq!(entropy.fill(&mut out, &mut source), Ok(()));
        let mut want = [0u8; 20];
        for chunk in want.chunks_mut(4) {
            chunk.copy_from_slice(&expected().to_le_bytes());
        }
        assert_eq!(out, want[..18]);
        assert_eq!(entropy.fill(&mut [], &mut source), Ok(()));
    }

    #[test]
    fn a_repeated_word_ends_the_stream_until_reset() {
        let mut source = healthy(7);
        let mut entropy = Entropy::start(&mut source);
        let mut key = [0u8; 16];
        assert_eq!(entropy.fill(&mut key, &mut source), Ok(()));
        // The register sticks in the middle of a key.
        let mut words = [source(), 0x8000_0000, 0x8000_0000].into_iter();
        let mut key = [0xAA; 16];
        assert_eq!(
            entropy.fill(&mut key, || words.next().unwrap()),
            Err(Failure::Repeated(0x8000_0000))
        );
        assert_eq!(key, [0; 16]);
        // Healthy words again do not clear it.
        let mut key = [0xAA; 16];
        assert_eq!(
            entropy.fill(&mut key, &mut source),
            Err(Failure::Repeated(0x8000_0000))
        );
        assert_eq!(key, [0; 16]);
        assert_eq!(entropy.failed().map(Failure::word), Some(0x8000_0000));
        assert_eq!(
            entropy.failed().map(Failure::test),
            Some("repetition count test")
        );
    }

    #[test]
    fn the_first_word_is_checked_against_the_start_up_test_s_last() {
        let mut source = healthy(99);
        let mut entropy = Entropy::start(&mut source);
        let last = entropy.last;
        assert_eq!(
            entropy.fill(&mut [0u8; 4], || last),
            Err(Failure::Repeated(last))
        );
    }
}
