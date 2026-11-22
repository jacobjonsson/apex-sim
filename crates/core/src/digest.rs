use std::fmt;

const OFFSET: u64 = 0xcbf2_9ce4_8422_2325;
const PRIME: u64 = 0x0000_0100_0000_01b3;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Fnv64(u64);

impl Default for Fnv64 {
    fn default() -> Self {
        Self(OFFSET)
    }
}

impl Fnv64 {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn bytes(&mut self, bytes: &[u8]) {
        for &b in bytes {
            self.0 = (self.0 ^ u64::from(b)).wrapping_mul(PRIME);
        }
    }

    pub fn finish(&self) -> u64 {
        self.0
    }
}

impl fmt::Write for Fnv64 {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        self.bytes(s.as_bytes());
        Ok(())
    }
}

pub fn debug_digest<T: fmt::Debug + ?Sized>(value: &T) -> u64 {
    let mut h = Fnv64::new();
    let _ = fmt::Write::write_fmt(&mut h, format_args!("{value:?}"));
    h.finish()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn known_vectors() {
        assert_eq!(Fnv64::new().finish(), 0xcbf2_9ce4_8422_2325);
        let mut h = Fnv64::new();
        h.bytes(b"a");
        assert_eq!(h.finish(), 0xaf63_dc4c_8601_ec8c);
        let mut h = Fnv64::new();
        h.bytes(b"foobar");
        assert_eq!(h.finish(), 0x8594_4171_f739_67e8);
    }

    #[test]
    fn debug_digest_sees_every_bit_of_a_float() {
        let x = 0.1_f64 + 0.2;
        let next = f64::from_bits(x.to_bits() + 1);
        assert_ne!(debug_digest(&x), debug_digest(&next));
        assert_ne!(debug_digest(&0.0_f64), debug_digest(&-0.0_f64));
        assert_eq!(debug_digest(&[x, 1.0]), debug_digest(&[0.1 + 0.2, 1.0]));
        let mut h = Fnv64::new();
        h.bytes(format!("{:?}", (x, "s", Some(3))).as_bytes());
        assert_eq!(debug_digest(&(x, "s", Some(3))), h.finish());
    }
}
