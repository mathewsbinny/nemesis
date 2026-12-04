//! Deterministic, zero-dependency PRNG streams (SplitMix64 + Xoshiro256++).

use nemesis_proto::WorldSeed;

/// Domain discriminator for deriving independent deterministic RNG streams.
#[derive(Copy, Clone, Eq, PartialEq, Hash, Debug)]
#[repr(u64)]
pub enum RngDomain {
    World = 0x9E37_79B9_7F4A_7C15,
    Agent = 0xBF58_476D_1CE4_E5B9,
    Command = 0x94D0_49BB_1331_11EB,
    Navigation = 0xD6E8_FEB8_6659_FD93,
}

/// Deterministic Xoshiro256++ PRNG seeded via SplitMix64.
#[derive(Clone, Eq, PartialEq, Debug)]
pub struct DeterministicRng {
    state: [u64; 4],
}

impl DeterministicRng {
    /// Derives an independent stream from `(seed, domain, entity_or_agent_raw_id)`.
    pub fn from_stream(seed: WorldSeed, domain: RngDomain, id: u64) -> Self {
        let mut sm =
            seed.0 ^ (domain as u64).rotate_left(17) ^ id.wrapping_mul(0x9E37_79B9_7F4A_7C15);
        let mut s = [0u64; 4];
        for slot in &mut s {
            *slot = splitmix64(&mut sm);
        }
        Self { state: s }
    }

    /// Generates the next deterministic `u64`.
    #[inline]
    pub fn next_u64(&mut self) -> u64 {
        let result = self.state[0]
            .wrapping_add(self.state[3])
            .rotate_left(23)
            .wrapping_add(self.state[0]);

        let t = self.state[1] << 17;

        self.state[2] ^= self.state[0];
        self.state[3] ^= self.state[1];
        self.state[1] ^= self.state[2];
        self.state[0] ^= self.state[3];

        self.state[2] ^= t;
        self.state[3] = self.state[3].rotate_left(45);

        result
    }

    /// Generates a uniform `f32` in `[0.0, 1.0)`.
    #[inline]
    pub fn next_f32(&mut self) -> f32 {
        let bits = (self.next_u64() >> 40) as u32;
        (bits as f32) * (1.0 / ((1u32 << 24) as f32))
    }

    /// Generates a uniform `f32` in `[min, max)`.
    #[inline]
    pub fn range_f32(&mut self, min: f32, max: f32) -> f32 {
        min + self.next_f32() * (max - min)
    }

    /// Exposes internal state for deterministic world hashing.
    #[inline]
    pub const fn state_words(&self) -> [u64; 4] {
        self.state
    }
}

#[inline]
fn splitmix64(x: &mut u64) -> u64 {
    *x = x.wrapping_add(0x9E37_79B9_7F4A_7C15);
    let mut z = *x;
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^ (z >> 31)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn streams_are_deterministic_and_independent() {
        let mut a1 = DeterministicRng::from_stream(WorldSeed(99), RngDomain::Agent, 1);
        let mut a2 = DeterministicRng::from_stream(WorldSeed(99), RngDomain::Agent, 1);
        let mut b = DeterministicRng::from_stream(WorldSeed(99), RngDomain::Agent, 2);

        for _ in 0..32 {
            let v1 = a1.next_u64();
            let v2 = a2.next_u64();
            let vb = b.next_u64();
            assert_eq!(v1, v2);
            assert_ne!(v1, vb);
        }
    }
}
