//! Compiled shaders kept on disk between runs (APE-137).
//!
//! Compiling every entry point of `shaders.hlsl` took about 2.2 s of
//! `Renderer::new` (the compiler parses and optimises the whole file for
//! each, a thread apiece). The bytecode depends only on the source, the
//! compiler, its flags and the defines, so a set compiled once is written
//! to a file named by a digest of all of those ([`key`]) and read back the
//! next time. Any change to the HLSL, the compiler DLL (its path, size and
//! date: a Windows update replaces it), the flags (debug or release), the
//! `MSAA_SAMPLES` define or the entry points gives another name, so a stale
//! set is never read. A file that is missing, short, of another format or
//! whose own digest does not match is ignored and the shaders are compiled
//! (and written again). The renderer uses the cache only when
//! `RenderOptions::shader_cache` names a directory (the tests leave it
//! unset); `drive` keeps it in `out/shader-cache`, which git ignores.

use apex_core::digest::Fnv64;
use std::ffi::CStr;
use std::path::{Path, PathBuf};

/// Starts every cache file; bump the digit when the layout changes.
const MAGIC: &[u8; 8] = b"APXSHDR1";
/// Files kept in the directory: older sets beyond this are deleted when a
/// new one is written (each sample count has its own set).
const KEEP: usize = 12;
const EXTENSION: &str = "shaders";

/// What a set of compiled shaders depends on, digested: the source, the
/// compiler (`compiler`: what identifies the DLL), the flags, the
/// sample count and every entry point with its target.
pub(crate) fn key(source: &str, compiler: &str, flags: u32, samples: u32, entries: &[(&CStr, &CStr)]) -> u64 {
    let mut h = Fnv64::new();
    let mut field = |bytes: &[u8]| {
        // Length-prefixed, so fields cannot run into each other.
        h.bytes(&(bytes.len() as u64).to_le_bytes());
        h.bytes(bytes);
    };
    field(MAGIC);
    field(source.as_bytes());
    field(compiler.as_bytes());
    field(&flags.to_le_bytes());
    field(&samples.to_le_bytes());
    for (entry, target) in entries {
        field(entry.to_bytes());
        field(target.to_bytes());
    }
    h.finish()
}

fn path(dir: &Path, key: u64) -> PathBuf {
    dir.join(format!("{key:016x}.{EXTENSION}"))
}

/// The bytecode of `names`, in order, from the set cached under `key`; None
/// if there is none or it cannot be trusted.
pub(crate) fn load(dir: &Path, key: u64, names: &[&str]) -> Option<Vec<Vec<u8>>> {
    let bytes = std::fs::read(path(dir, key)).ok()?;
    parse(&bytes, key, names)
}

fn parse(bytes: &[u8], key: u64, names: &[&str]) -> Option<Vec<Vec<u8>>> {
    let (body, trailer) = bytes.split_at_checked(bytes.len().checked_sub(8)?)?;
    let mut digest = Fnv64::new();
    digest.bytes(body);
    if u64::from_le_bytes(trailer.try_into().ok()?) != digest.finish() {
        return None;
    }
    let mut at = body;
    let mut take = |n: usize| -> Option<&[u8]> {
        let (head, rest) = at.split_at_checked(n)?;
        at = rest;
        Some(head)
    };
    let u32_at = |b: &[u8]| u32::from_le_bytes(b.try_into().expect("4 bytes")) as usize;
    if take(8)? != MAGIC || u64::from_le_bytes(take(8)?.try_into().ok()?) != key || u32_at(take(4)?) != names.len() {
        return None;
    }
    let mut out = Vec::with_capacity(names.len());
    for name in names {
        let n = u32_at(take(4)?);
        if take(n)? != name.as_bytes() {
            return None;
        }
        let n = u32_at(take(4)?);
        let code = take(n)?;
        if code.is_empty() {
            return None;
        }
        out.push(code.to_vec());
    }
    at.is_empty().then_some(out)
}

fn serialise(key: u64, shaders: &[(&str, &[u8])]) -> Vec<u8> {
    let mut out = Vec::new();
    out.extend_from_slice(MAGIC);
    out.extend_from_slice(&key.to_le_bytes());
    out.extend_from_slice(&(shaders.len() as u32).to_le_bytes());
    for (name, code) in shaders {
        out.extend_from_slice(&(name.len() as u32).to_le_bytes());
        out.extend_from_slice(name.as_bytes());
        out.extend_from_slice(&(code.len() as u32).to_le_bytes());
        out.extend_from_slice(code);
    }
    let mut digest = Fnv64::new();
    digest.bytes(&out);
    out.extend_from_slice(&digest.finish().to_le_bytes());
    out
}

/// Write `shaders` (name, bytecode) as the set for `key`: to a file of its
/// own first and then renamed over, so a reader never sees half of one.
/// Keeps the directory to the newest [`KEEP`] sets.
pub(crate) fn store(dir: &Path, key: u64, shaders: &[(&str, &[u8])]) -> std::io::Result<()> {
    std::fs::create_dir_all(dir)?;
    let target = path(dir, key);
    let tmp = dir.join(format!("{key:016x}.{}.tmp", std::process::id()));
    std::fs::write(&tmp, serialise(key, shaders))?;
    if let Err(e) = std::fs::rename(&tmp, &target) {
        let _ = std::fs::remove_file(&tmp);
        return Err(e);
    }
    prune(dir);
    Ok(())
}

/// Delete all but the newest [`KEEP`] sets.
fn prune(dir: &Path) {
    let Ok(entries) = std::fs::read_dir(dir) else { return };
    let mut sets: Vec<(std::time::SystemTime, PathBuf)> = entries
        .flatten()
        .map(|e| e.path())
        .filter(|p| p.extension().is_some_and(|e| e == EXTENSION))
        .filter_map(|p| Some((std::fs::metadata(&p).ok()?.modified().ok()?, p)))
        .collect();
    if sets.len() <= KEEP {
        return;
    }
    sets.sort_by_key(|s| std::cmp::Reverse(s.0));
    for (_, p) in &sets[KEEP..] {
        let _ = std::fs::remove_file(p);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const ENTRIES: [(&CStr, &CStr); 2] = [(c"vs_main", c"vs_5_1"), (c"ps_lit", c"ps_5_1")];

    #[test]
    fn the_key_changes_with_everything_the_bytecode_depends_on() {
        let base = key("float4 x;", "d3dcompiler_47.dll 4194304 1700000000", 1, 4, &ENTRIES);
        assert_eq!(base, key("float4 x;", "d3dcompiler_47.dll 4194304 1700000000", 1, 4, &ENTRIES));
        let others = [
            key("float4 y;", "d3dcompiler_47.dll 4194304 1700000000", 1, 4, &ENTRIES),
            key("float4 x;", "d3dcompiler_47.dll 4194305 1700000000", 1, 4, &ENTRIES),
            key("float4 x;", "d3dcompiler_47.dll 4194304 1700000000", 2, 4, &ENTRIES),
            key("float4 x;", "d3dcompiler_47.dll 4194304 1700000000", 1, 1, &ENTRIES),
            key("float4 x;", "d3dcompiler_47.dll 4194304 1700000000", 1, 4, &ENTRIES[..1]),
            key("float4 x;", "d3dcompiler_47.dll 4194304 1700000000", 1, 4, &[(c"vs_main", c"vs_5_0"), (c"ps_lit", c"ps_5_1")]),
        ];
        for k in others {
            assert_ne!(k, base);
        }
    }

    #[test]
    fn a_set_reads_back_and_a_damaged_one_does_not() {
        let names = ["vs_main", "ps_lit"];
        let bytes = serialise(7, &[("vs_main", &[1, 2, 3]), ("ps_lit", &[4, 5])]);
        assert_eq!(parse(&bytes, 7, &names), Some(vec![vec![1, 2, 3], vec![4, 5]]));
        // Another key, other entry points, a flipped bit, cut short.
        assert_eq!(parse(&bytes, 8, &names), None);
        assert_eq!(parse(&bytes, 7, &["vs_main", "ps_ground"]), None);
        assert_eq!(parse(&bytes, 7, &names[..1]), None);
        for i in 0..bytes.len() {
            let mut bad = bytes.clone();
            bad[i] ^= 0x10;
            assert_eq!(parse(&bad, 7, &names), None, "byte {i} flipped");
        }
        for n in 0..bytes.len() {
            assert_eq!(parse(&bytes[..n], 7, &names), None, "cut to {n} bytes");
        }
    }

    #[test]
    fn a_stored_set_loads_and_an_unreadable_directory_is_a_miss() {
        let dir = std::env::temp_dir().join(format!("apex-shader-cache-test-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        assert_eq!(load(&dir, 3, &["a"]), None, "nothing there yet");
        store(&dir, 3, &[("a", &[9, 9])]).unwrap();
        assert_eq!(load(&dir, 3, &["a"]), Some(vec![vec![9, 9]]));
        std::fs::write(path(&dir, 3), b"garbage").unwrap();
        assert_eq!(load(&dir, 3, &["a"]), None);
        let _ = std::fs::remove_dir_all(&dir);
    }
}
