//! Minimal WAV writer: 16-bit PCM, interleaved.

use std::io::{self, Write};

/// Write interleaved `samples` (-1..1) as a 16-bit PCM WAV.
pub fn write(mut w: impl Write, samples: &[f32], channels: u16, sample_rate: u32) -> io::Result<()> {
    let data_len = (samples.len() * 2) as u32;
    let block_align = channels * 2;
    w.write_all(b"RIFF")?;
    w.write_all(&(36 + data_len).to_le_bytes())?;
    w.write_all(b"WAVEfmt ")?;
    w.write_all(&16u32.to_le_bytes())?;
    w.write_all(&1u16.to_le_bytes())?; // PCM
    w.write_all(&channels.to_le_bytes())?;
    w.write_all(&sample_rate.to_le_bytes())?;
    w.write_all(&(sample_rate * u32::from(block_align)).to_le_bytes())?;
    w.write_all(&block_align.to_le_bytes())?;
    w.write_all(&16u16.to_le_bytes())?;
    w.write_all(b"data")?;
    w.write_all(&data_len.to_le_bytes())?;
    let mut buf = Vec::with_capacity(samples.len() * 2);
    for &s in samples {
        let v = (s.clamp(-1.0, 1.0) * 32767.0).round() as i16;
        buf.extend_from_slice(&v.to_le_bytes());
    }
    w.write_all(&buf)
}

#[cfg(test)]
mod tests {
    #[test]
    fn header_and_length() {
        let mut out = Vec::new();
        super::write(&mut out, &[0.0, 1.0, -1.0, 0.5], 2, 48_000).unwrap();
        assert_eq!(&out[0..4], b"RIFF");
        assert_eq!(out.len(), 44 + 8);
        assert_eq!(u32::from_le_bytes(out[40..44].try_into().unwrap()), 8);
        assert_eq!(i16::from_le_bytes([out[46], out[47]]), 32767);
    }
}
