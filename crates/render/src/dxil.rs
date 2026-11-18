//! The shaders' DXIL, compiled when the crate was built (APE-404).
//!
//! build.rs compiles every entry point of `shaders.hlsl` with the pinned
//! DXC (`dxc.toml`) to shader model 6.0, once per MSAA sample count, and
//! writes the signed blobs into one file that is embedded here; this
//! module finds an entry point's bytecode for the scene's sample count.
//! Nothing is compiled or converted when the program starts: the pipelines
//! take the bytecode as it is, and D3D12 has no DXBC to convert (no
//! `dxilconv.dll`).

/// The blob file's alignment: DXIL containers are read as 32-bit words.
#[repr(C, align(4))]
struct Aligned<const N: usize>([u8; N]);

/// Where one blob lies in the embedded file [bytes].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Span {
    at: u32,
    len: u32,
}

include!(concat!(env!("OUT_DIR"), "/dxil.rs"));

/// The bytecode of entry point `name` compiled for `samples` MSAA samples
/// (one of [`SAMPLE_COUNTS`]); None for an entry point or count that was
/// not compiled.
pub(crate) fn shader(name: &str, samples: u32) -> Option<&'static [u8]> {
    let s = SAMPLE_COUNTS.iter().position(|&n| n == samples)?;
    let (_, spans) = ENTRY_POINTS.iter().find(|(n, _)| *n == name)?;
    let Span { at, len } = spans[s];
    BLOBS.0.get(at as usize..(at + len) as usize)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The four-character codes of a shader container's parts: "DXBC",
    /// a 16-byte digest, a version (4 bytes), the container's size, the
    /// part count, then each part's offset; each part starts with its code
    /// and size.
    fn parts(code: &[u8]) -> Vec<[u8; 4]> {
        let u32_at = |at: usize| u32::from_le_bytes(code[at..at + 4].try_into().unwrap()) as usize;
        assert_eq!(&code[..4], b"DXBC", "a shader container");
        assert_eq!(u32_at(24), code.len(), "the container's own size");
        (0..u32_at(28)).map(|i| code[u32_at(32 + 4 * i)..][..4].try_into().unwrap()).collect()
    }

    #[test]
    fn every_entry_point_is_signed_dxil_at_every_sample_count() {
        for (name, _) in ENTRY_POINTS {
            for samples in SAMPLE_COUNTS {
                let code = shader(name, samples).expect("compiled");
                assert!(code[4..20].iter().any(|&b| b != 0), "{name} at {samples}: signed (the runtime refuses unsigned DXIL)");
                // DXIL, and no DXBC bytecode (SHEX, SHDR): nothing for
                // D3D12 to convert (`dxilconv.dll`, APE-403).
                let parts = parts(code);
                assert!(parts.contains(b"DXIL"), "{name} at {samples}: {parts:?}");
                assert!(!parts.contains(b"SHEX") && !parts.contains(b"SHDR"), "{name} at {samples}: {parts:?}");
            }
        }
        assert_eq!(shader("vs_main", 3), None);
        assert_eq!(shader("ps_none", 1), None);
    }

    #[test]
    fn the_multisampled_entry_points_differ_by_sample_count_and_the_rest_are_kept_once() {
        // The composite resolves the samples: one variant per count.
        let composite: Vec<&[u8]> = SAMPLE_COUNTS.iter().map(|&n| shader("ps_composite", n).unwrap()).collect();
        for (i, a) in composite.iter().enumerate() {
            for b in &composite[i + 1..] {
                assert_ne!(a, b);
            }
        }
        // The sky does not read MSAA_SAMPLES: one blob for all.
        let sky = shader("ps_sky", 1).unwrap().as_ptr();
        assert!(SAMPLE_COUNTS.iter().all(|&n| shader("ps_sky", n).unwrap().as_ptr() == sky) || cfg!(debug_assertions));
    }
}
