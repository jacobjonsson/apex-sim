//! A small GeoTIFF reader: one band of 32-bit floats, uncompressed or LZW
//! (no predictor), in tiles or strips, either byte order, georeferenced by a
//! model transformation or a tie point and pixel scale. That is what the
//! Environment Agency's WCS returns for its LIDAR composites (uncompressed)
//! and what its National LIDAR Programme tiles hold (LZW, e.g. intensity).

/// A north-up raster in a projected CRS.
#[derive(Debug, Clone)]
pub struct Raster {
    pub cols: usize,
    pub rows: usize,
    /// Map position of the top-left corner of pixel (0, 0).
    pub origin: (f64, f64),
    /// Pixel size [map units]; rows run south (y decreases).
    pub pixel: (f64, f64),
    /// Row-major from the top-left.
    pub data: Vec<f32>,
    pub nodata: Option<f32>,
    /// EPSG code of the projected CRS, when the file says.
    pub epsg: Option<u32>,
}

const TAG_WIDTH: u16 = 256;
const TAG_HEIGHT: u16 = 257;
const TAG_BITS: u16 = 258;
const TAG_COMPRESSION: u16 = 259;
const TAG_STRIP_OFFSETS: u16 = 273;
const TAG_SAMPLES: u16 = 277;
const TAG_ROWS_PER_STRIP: u16 = 278;
const TAG_STRIP_BYTES: u16 = 279;
const TAG_TILE_WIDTH: u16 = 322;
const TAG_TILE_HEIGHT: u16 = 323;
const TAG_TILE_OFFSETS: u16 = 324;
const TAG_TILE_BYTES: u16 = 325;
const TAG_PREDICTOR: u16 = 317;
const TAG_SAMPLE_FORMAT: u16 = 339;
const TAG_PIXEL_SCALE: u16 = 33550;
const TAG_TIEPOINT: u16 = 33922;
const TAG_TRANSFORMATION: u16 = 34264;
const TAG_GEOKEYS: u16 = 34735;
const TAG_GEO_ASCII: u16 = 34737;
const TAG_NODATA: u16 = 42113;
const GEOKEY_RASTER_TYPE: f64 = 1025.0;
const GEOKEY_PROJECTED_CRS: f64 = 3072.0;

enum Value {
    Numbers(Vec<f64>),
    Text(String),
}

struct Reader<'a> {
    b: &'a [u8],
    big: bool,
}

impl Reader<'_> {
    fn bytes<const N: usize>(&self, at: usize) -> Result<[u8; N], String> {
        self.b.get(at..at + N).and_then(|s| s.try_into().ok()).ok_or_else(|| format!("TIFF: read past the end at {at}"))
    }
    fn u16(&self, at: usize) -> Result<u16, String> {
        let b = self.bytes::<2>(at)?;
        Ok(if self.big { u16::from_be_bytes(b) } else { u16::from_le_bytes(b) })
    }
    fn u32(&self, at: usize) -> Result<u32, String> {
        let b = self.bytes::<4>(at)?;
        Ok(if self.big { u32::from_be_bytes(b) } else { u32::from_le_bytes(b) })
    }
    fn f32(&self, at: usize) -> Result<f32, String> {
        Ok(f32::from_bits(self.u32(at)?))
    }
    fn f64(&self, at: usize) -> Result<f64, String> {
        let b = self.bytes::<8>(at)?;
        Ok(if self.big { f64::from_be_bytes(b) } else { f64::from_le_bytes(b) })
    }

    /// One IFD entry's values.
    fn entry(&self, at: usize) -> Result<(u16, Value), String> {
        let tag = self.u16(at)?;
        let kind = self.u16(at + 2)?;
        let count = self.u32(at + 4)? as usize;
        let size = match kind {
            1 | 2 | 6 | 7 => 1,
            3 | 8 => 2,
            4 | 9 | 11 => 4,
            5 | 10 | 12 => 8,
            _ => return Ok((tag, Value::Numbers(Vec::new()))), // types we never need
        };
        let data = if size * count <= 4 { at + 8 } else { self.u32(at + 8)? as usize };
        if kind == 2 {
            let raw = self.b.get(data..data + count).ok_or("TIFF: text past the end")?;
            return Ok((tag, Value::Text(String::from_utf8_lossy(raw).trim_end_matches('\0').to_string())));
        }
        let mut v = Vec::with_capacity(count);
        for k in 0..count {
            let p = data + k * size;
            v.push(match kind {
                1 | 7 => f64::from(self.b.get(p).copied().ok_or("TIFF: past the end")?),
                6 => f64::from(self.b.get(p).copied().ok_or("TIFF: past the end")? as i8),
                3 => f64::from(self.u16(p)?),
                8 => f64::from(self.u16(p)? as i16),
                4 => f64::from(self.u32(p)?),
                9 => f64::from(self.u32(p)? as i32),
                11 => f64::from(self.f32(p)?),
                12 => self.f64(p)?,
                5 | 10 => {
                    let (n, d) = (self.u32(p)?, self.u32(p + 4)?);
                    if kind == 5 { f64::from(n) / f64::from(d) } else { f64::from(n as i32) / f64::from(d as i32) }
                }
                _ => unreachable!(),
            });
        }
        Ok((tag, Value::Numbers(v)))
    }
}

impl Raster {
    pub fn read(bytes: &[u8]) -> Result<Self, String> {
        let big = match bytes.get(0..2) {
            Some(b"II") => false,
            Some(b"MM") => true,
            _ => return Err("not a TIFF file".into()),
        };
        let r = Reader { b: bytes, big };
        if r.u16(2)? != 42 {
            return Err("TIFF: only classic (not BigTIFF) files are supported".into());
        }
        let ifd = r.u32(4)? as usize;
        let count = r.u16(ifd)? as usize;
        let mut numbers: Vec<(u16, Vec<f64>)> = Vec::new();
        let (mut nodata_text, mut geo_ascii) = (None, String::new());
        for k in 0..count {
            match r.entry(ifd + 2 + 12 * k)? {
                (TAG_NODATA, Value::Text(t)) => nodata_text = Some(t),
                (TAG_GEO_ASCII, Value::Text(t)) => geo_ascii = t,
                (tag, Value::Numbers(v)) => numbers.push((tag, v)),
                (_, Value::Text(_)) => {}
            }
        }
        let get = |tag: u16| numbers.iter().find(|(t, _)| *t == tag).map(|(_, v)| v.as_slice());
        let one = |tag: u16, default: Option<f64>| get(tag).and_then(|v| v.first().copied()).or(default).ok_or(format!("TIFF: tag {tag} missing"));
        let cols = one(TAG_WIDTH, None)? as usize;
        let rows = one(TAG_HEIGHT, None)? as usize;
        let (bits, compression, samples, format) =
            (one(TAG_BITS, Some(1.0))?, one(TAG_COMPRESSION, Some(1.0))?, one(TAG_SAMPLES, Some(1.0))?, one(TAG_SAMPLE_FORMAT, Some(1.0))?);
        let predictor = one(TAG_PREDICTOR, Some(1.0))?;
        if (bits, samples, format) != (32.0, 1.0, 3.0) || !(compression == 1.0 || compression == 5.0) || predictor != 1.0 {
            return Err(format!(
                "TIFF: need one band of 32-bit floats, uncompressed or LZW without a predictor; got {bits} bits, compression {compression}, predictor {predictor}, {samples} samples, format {format}"
            ));
        }
        let lzw = compression == 5.0;

        // Blocks: tiles, or strips as full-width tiles.
        let (bw, bh, offsets, lengths) = match (get(TAG_TILE_OFFSETS), get(TAG_TILE_BYTES)) {
            (Some(o), Some(l)) => (one(TAG_TILE_WIDTH, None)? as usize, one(TAG_TILE_HEIGHT, None)? as usize, o, l),
            _ => (
                cols,
                one(TAG_ROWS_PER_STRIP, Some(rows as f64))? as usize,
                get(TAG_STRIP_OFFSETS).ok_or("TIFF: no tiles or strips")?,
                get(TAG_STRIP_BYTES).ok_or("TIFF: no strip byte counts")?,
            ),
        };
        let across = cols.div_ceil(bw);
        if bw == 0 || bh == 0 || offsets.len() != across * rows.div_ceil(bh) || lengths.len() != offsets.len() {
            return Err("TIFF: block layout does not match the image size".into());
        }
        let mut data = vec![0.0f32; cols * rows];
        for (k, (&off, &len)) in offsets.iter().zip(lengths).enumerate() {
            let (r0, c0) = ((k / across) * bh, (k % across) * bw);
            let (off, len) = (off as usize, len as usize);
            let stored = bytes.get(off..off + len).ok_or_else(|| format!("TIFF: block {k} past the end"))?;
            let decoded;
            let block = if lzw {
                decoded = lzw_decode(stored).map_err(|e| format!("TIFF: block {k}: {e}"))?;
                &decoded[..]
            } else {
                stored
            };
            // A strip may stop at the last image row; a tile is always whole.
            let block_rows = if bw == cols { bh.min(rows - r0) } else { bh };
            if block.len() < 4 * bw * block_rows {
                return Err(format!("TIFF: block {k} is {} bytes, too short", block.len()));
            }
            let br = Reader { b: block, big };
            for row in 0..block_rows.min(rows - r0) {
                for c in 0..bw.min(cols - c0) {
                    data[(r0 + row) * cols + c0 + c] = br.f32(4 * (row * bw + c))?;
                }
            }
        }

        // Georeferencing.
        let (origin, pixel) = if let Some(m) = get(TAG_TRANSFORMATION) {
            if m.len() < 8 || m[1] != 0.0 || m[4] != 0.0 {
                return Err("TIFF: rotated or sheared rasters are not supported".into());
            }
            ((m[3], m[7]), (m[0], -m[5]))
        } else if let (Some(t), Some(s)) = (get(TAG_TIEPOINT), get(TAG_PIXEL_SCALE)) {
            if t.len() < 6 || s.len() < 2 {
                return Err("TIFF: short tie point or pixel scale".into());
            }
            ((t[3] - t[0] * s[0], t[4] + t[1] * s[1]), (s[0], s[1]))
        } else {
            return Err("TIFF: no georeferencing (not a GeoTIFF)".into());
        };
        let geokey = |key: f64| get(TAG_GEOKEYS).and_then(|g| g.as_chunks::<4>().0.iter().skip(1).find(|k| k[0] == key).map(|k| k[3]));
        if geokey(GEOKEY_RASTER_TYPE) == Some(2.0) {
            return Err("TIFF: PixelIsPoint rasters are not supported".into());
        }
        // A user-defined CRS (32767) named as the British National Grid (the
        // National LIDAR Programme tiles) is EPSG:27700.
        let epsg = geokey(GEOKEY_PROJECTED_CRS).map(|v| v as u32).map(|e| if e == 32767 && geo_ascii.contains("British_National_Grid") { 27700 } else { e });
        let nodata = nodata_text.and_then(|t| t.trim().parse::<f64>().ok()).map(|v| v as f32);
        Ok(Self { cols, rows, origin, pixel, data, nodata, epsg })
    }

    /// The value at pixel (col, row), None outside or where there is no data.
    pub fn at(&self, col: isize, row: isize) -> Option<f64> {
        if col < 0 || row < 0 || col as usize >= self.cols || row as usize >= self.rows {
            return None;
        }
        let v = self.data[row as usize * self.cols + col as usize];
        (v.is_finite() && Some(v) != self.nodata && v > -1e30).then_some(f64::from(v))
    }

    /// Bilinear value at map position (x, y) between pixel centres; None
    /// outside the raster or next to a gap.
    pub fn sample(&self, x: f64, y: f64) -> Option<f64> {
        let fx = (x - self.origin.0) / self.pixel.0 - 0.5;
        let fy = (self.origin.1 - y) / self.pixel.1 - 0.5;
        let (c, r) = (fx.floor(), fy.floor());
        let (u, v) = (fx - c, fy - r);
        let (c, r) = (c as isize, r as isize);
        // On a pixel centre the next pixel has no weight (and may not exist).
        let (c1, r1) = (if u > 0.0 { c + 1 } else { c }, if v > 0.0 { r + 1 } else { r });
        let (a, b) = (self.at(c, r)?, self.at(c1, r)?);
        let (d, e) = (self.at(c, r1)?, self.at(c1, r1)?);
        Some((a * (1.0 - u) + b * u) * (1.0 - v) + (d * (1.0 - u) + e * u) * v)
    }

    /// The raster as a GeoTIFF that `read` reads back: little-endian, one
    /// uncompressed strip of 32-bit floats, a tie point and pixel scale,
    /// PixelIsArea, the EPSG code (if any) and the no-data value (if any).
    /// For terrain assembled from point samples (the Wallonia profiles).
    pub fn write(&self) -> Vec<u8> {
        // Out-of-line values first, then the pixels, then the IFD.
        let mut out: Vec<u8> = b"II".to_vec();
        out.extend(42u16.to_le_bytes());
        out.extend(0u32.to_le_bytes()); // IFD offset, patched below
        let scale_at = out.len() as u32;
        for v in [self.pixel.0, self.pixel.1, 0.0] {
            out.extend(v.to_le_bytes());
        }
        let tie_at = out.len() as u32;
        for v in [0.0, 0.0, 0.0, self.origin.0, self.origin.1, 0.0] {
            out.extend(v.to_le_bytes());
        }
        // GeoKeys: version 1.1.0; projected model, PixelIsArea, the CRS.
        let mut keys: Vec<u16> = vec![1, 1, 0, 0, 1024, 0, 1, 1, 1025, 0, 1, 1];
        if let Some(e) = self.epsg {
            keys.extend([3072, 0, 1, e as u16]);
        }
        keys[3] = (keys.len() / 4 - 1) as u16;
        let keys_at = out.len() as u32;
        for k in &keys {
            out.extend(k.to_le_bytes());
        }
        let nodata = self.nodata.map(|v| format!("{v}\0"));
        let nodata_at = out.len() as u32;
        if let Some(t) = &nodata {
            out.extend(t.as_bytes());
        }
        if out.len() % 2 == 1 {
            out.push(0); // word-align the pixels
        }
        let data_at = out.len() as u32;
        for v in &self.data {
            out.extend(v.to_le_bytes());
        }
        let ifd_at = out.len() as u32;
        out[4..8].copy_from_slice(&ifd_at.to_le_bytes());
        let short = |v: u16| {
            let mut b = [0u8; 4];
            b[..2].copy_from_slice(&v.to_le_bytes());
            b
        };
        let long = |v: u32| v.to_le_bytes();
        let (cols, rows) = (self.cols as u32, self.rows as u32);
        let mut entries: Vec<(u16, u16, u32, [u8; 4])> = vec![
            (TAG_WIDTH, 4, 1, long(cols)),
            (TAG_HEIGHT, 4, 1, long(rows)),
            (TAG_BITS, 3, 1, short(32)),
            (TAG_COMPRESSION, 3, 1, short(1)),
            (262, 3, 1, short(1)), // photometric: black is zero
            (TAG_STRIP_OFFSETS, 4, 1, long(data_at)),
            (TAG_SAMPLES, 3, 1, short(1)),
            (TAG_ROWS_PER_STRIP, 4, 1, long(rows)),
            (TAG_STRIP_BYTES, 4, 1, long(4 * cols * rows)),
            (TAG_SAMPLE_FORMAT, 3, 1, short(3)),
            (TAG_PIXEL_SCALE, 12, 3, long(scale_at)),
            (TAG_TIEPOINT, 12, 6, long(tie_at)),
            (TAG_GEOKEYS, 3, keys.len() as u32, long(keys_at)),
        ];
        if let Some(t) = &nodata {
            let n = t.len() as u32;
            let mut v = [0u8; 4];
            if n <= 4 {
                v[..t.len()].copy_from_slice(t.as_bytes());
            } else {
                v = long(nodata_at);
            }
            entries.push((TAG_NODATA, 2, n, v));
        }
        out.extend((entries.len() as u16).to_le_bytes());
        for (tag, kind, count, value) in &entries {
            out.extend(tag.to_le_bytes());
            out.extend(kind.to_le_bytes());
            out.extend(count.to_le_bytes());
            out.extend(value);
        }
        out.extend(0u32.to_le_bytes());
        out
    }
}


/// TIFF LZW: codes MSB first, 9 to 12 bits wide, Clear 256, End 257, the
/// width growing one code early (as libtiff writes it). Every string is a
/// range of the output: a new entry is the previous string plus the next
/// byte, and the two lie side by side in the output.
fn lzw_decode(input: &[u8]) -> Result<Vec<u8>, String> {
    const CLEAR: usize = 256;
    const END: usize = 257;
    const FIRST: usize = 258;
    let mut out: Vec<u8> = Vec::with_capacity(input.len() * 3);
    let mut table: Vec<(usize, usize)> = Vec::with_capacity(4096 - FIRST);
    let (mut bit, mut width) = (0usize, 9usize);
    let mut prev: Option<(usize, usize)> = None;
    while bit + width <= input.len() * 8 {
        let mut code = 0usize;
        for k in bit..bit + width {
            code = (code << 1) | usize::from((input[k / 8] >> (7 - k % 8)) & 1);
        }
        bit += width;
        if code == END {
            break;
        }
        if code == CLEAR {
            table.clear();
            width = 9;
            prev = None;
            continue;
        }
        let start = out.len();
        let len = if code < 256 {
            out.push(code as u8);
            1
        } else if let Some(&(s, l)) = table.get(code - FIRST) {
            out.extend_from_within(s..s + l);
            l
        } else if code - FIRST == table.len() {
            // The code about to be defined: the previous string and its first byte.
            let (s, l) = prev.ok_or("LZW: undefined code after a clear")?;
            out.extend_from_within(s..s + l);
            out.push(out[s]);
            l + 1
        } else {
            return Err(format!("LZW: code {code} beyond the table ({} entries)", FIRST + table.len()));
        };
        if let Some((s, l)) = prev
            && FIRST + table.len() < 4096
        {
            table.push((s, l + 1));
        }
        prev = Some((start, len));
        if FIRST + table.len() + 1 >= 1 << width && width < 12 {
            width += 1;
        }
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::{Raster, lzw_decode};

    /// A little-endian, stripped, tie-point GeoTIFF and a big-endian tiled
    /// one with a model transformation, both 3 x 2.
    fn tiff(big: bool, tiled: bool) -> Vec<u8> {
        let values = [1.0f32, 2.0, 3.0, 4.0, 5.0, 6.0];
        let w16 = |v: u16| if big { v.to_be_bytes() } else { v.to_le_bytes() };
        let w32 = |v: u32| if big { v.to_be_bytes() } else { v.to_le_bytes() };
        let wf64 = |v: f64| if big { v.to_be_bytes() } else { v.to_le_bytes() };
        let mut out: Vec<u8> = Vec::new();
        out.extend(if big { b"MM" } else { b"II" });
        out.extend(w16(42));
        out.extend(w32(0)); // IFD offset, patched below
        // Pixel data: strip = 3 x 2; tiles = two 2 x 2 tiles (padded).
        let data_at = out.len() as u32;
        let px: Vec<f32> = if tiled { vec![1.0, 2.0, 4.0, 5.0, 3.0, 0.0, 6.0, 0.0] } else { values.to_vec() };
        for v in &px {
            out.extend(w32(v.to_bits()));
        }
        let extra_at = out.len() as u32;
        let geo: Vec<f64> = if tiled {
            vec![2.0, 0.0, 0.0, 1000.0, 0.0, -2.0, 0.0, 500.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]
        } else {
            vec![0.0, 0.0, 0.0, 1000.0, 500.0, 0.0, 2.0, 2.0, 0.0]
        };
        for v in &geo {
            out.extend(wf64(*v));
        }
        let keys_at = out.len() as u32;
        for k in [1u16, 1, 0, 2, 1025, 0, 1, 1, 3072, 0, 1, 27700] {
            out.extend(w16(k));
        }
        let ifd_at = out.len() as u32;
        out[4..8].copy_from_slice(&w32(ifd_at));
        let mut entries: Vec<(u16, u16, u32, [u8; 4])> = Vec::new();
        let short = |v: u16| {
            let mut b = [0u8; 4];
            b[..2].copy_from_slice(&w16(v));
            b
        };
        entries.push((256, 3, 1, short(3)));
        entries.push((257, 3, 1, short(2)));
        entries.push((258, 3, 1, short(32)));
        entries.push((259, 3, 1, short(1)));
        if tiled {
            entries.push((322, 3, 1, short(2)));
            entries.push((323, 3, 1, short(2)));
            // Two offsets and two counts: stored out of line.
        } else {
            entries.push((273, 4, 1, w32(data_at)));
        }
        entries.push((277, 3, 1, short(1)));
        if !tiled {
            entries.push((278, 3, 1, short(2)));
            entries.push((279, 4, 1, w32(24)));
        }
        entries.push((339, 3, 1, short(3)));
        if tiled {
            entries.push((34264, 12, 16, w32(extra_at)));
        } else {
            entries.push((33550, 12, 3, w32(extra_at + 6 * 8)));
            entries.push((33922, 12, 6, w32(extra_at)));
        }
        entries.push((34735, 3, 12, w32(keys_at)));
        let tile_lists_at = ifd_at + 2 + 12 * (entries.len() as u32 + if tiled { 2 } else { 0 }) + 4;
        if tiled {
            entries.push((324, 4, 2, w32(tile_lists_at)));
            entries.push((325, 4, 2, w32(tile_lists_at + 8)));
            entries.sort_by_key(|e| e.0);
        }
        out.extend(w16(entries.len() as u16));
        for (tag, kind, count, value) in &entries {
            out.extend(w16(*tag));
            out.extend(w16(*kind));
            out.extend(w32(*count));
            out.extend(value);
        }
        out.extend(w32(0));
        if tiled {
            for v in [data_at, data_at + 16, 16, 16] {
                out.extend(w32(v));
            }
        }
        out
    }

    #[test]
    fn reads_both_layouts_and_byte_orders() {
        for (big, tiled) in [(false, false), (true, true), (true, false), (false, true)] {
            let r = Raster::read(&tiff(big, tiled)).unwrap_or_else(|e| panic!("big {big} tiled {tiled}: {e}"));
            assert_eq!((r.cols, r.rows), (3, 2));
            assert_eq!(r.data, vec![1.0, 2.0, 3.0, 4.0, 5.0, 6.0], "big {big} tiled {tiled}");
            assert_eq!(r.origin, (1000.0, 500.0));
            assert_eq!(r.pixel, (2.0, 2.0));
            assert_eq!(r.epsg, Some(27700));
            // Pixel centres: (1001, 499) is pixel (0, 0); halfway to the next
            // column and row is the mean of four.
            assert_eq!(r.sample(1001.0, 499.0), Some(1.0));
            assert_eq!(r.sample(1002.0, 498.0), Some(3.0));
            assert_eq!(r.sample(1003.0, 497.0), Some(5.0));
            assert_eq!(r.sample(999.0, 499.0), None);
        }
    }

    /// TIFF LZW the way libtiff writes it: a Clear first, the width growing
    /// as the next code reaches 2^width, a Clear when the table fills.
    fn lzw_encode(data: &[u8]) -> Vec<u8> {
        let mut bits: Vec<bool> = Vec::new();
        let mut put = |code: usize, width: usize| bits.extend((0..width).rev().map(|k| (code >> k) & 1 == 1));
        let mut dict: std::collections::HashMap<(usize, u8), usize> = std::collections::HashMap::new();
        let (mut next, mut width) = (258usize, 9usize);
        put(256, width);
        let mut w: Option<usize> = None;
        for &c in data {
            match w {
                None => w = Some(usize::from(c)),
                Some(p) => {
                    if let Some(&code) = dict.get(&(p, c)) {
                        w = Some(code);
                    } else {
                        put(p, width);
                        dict.insert((p, c), next);
                        next += 1;
                        if next >= 1 << width && width < 12 {
                            width += 1;
                        }
                        if next >= 4094 {
                            put(256, width);
                            dict.clear();
                            next = 258;
                            width = 9;
                        }
                        w = Some(usize::from(c));
                    }
                }
            }
        }
        if let Some(p) = w {
            put(p, width);
            next += 1;
            if next >= 1 << width && width < 12 {
                width += 1;
            }
        }
        put(257, width);
        bits.chunks(8).map(|b| b.iter().enumerate().fold(0u8, |acc, (k, &v)| acc | (u8::from(v) << (7 - k)))).collect()
    }

    #[test]
    fn lzw_round_trips() {
        // Repetitive and varied data, long enough to grow the codes to 12
        // bits and fill the table (a Clear mid-stream).
        let mut data: Vec<u8> = Vec::new();
        let mut x = 12345u32;
        for k in 0..60_000u32 {
            x = x.wrapping_mul(1_103_515_245).wrapping_add(12_345);
            data.push(if k % 7 < 4 { (k % 13) as u8 } else { (x >> 24) as u8 });
        }
        for case in [&b""[..], b"a", b"abababababab", b"TOBEORNOTTOBEORTOBEORNOT", &data[..]] {
            assert_eq!(lzw_decode(&lzw_encode(case)).unwrap(), case, "{} bytes", case.len());
        }
    }

    #[test]
    fn reads_an_lzw_strip() {
        // The stripped fixture with its pixel bytes LZW-compressed.
        let mut t = tiff(false, false);
        let ifd = u32::from_le_bytes(t[4..8].try_into().unwrap()) as usize;
        let at = |k: usize| ifd + 2 + 12 * k;
        let packed = lzw_encode(&t[8..32]);
        // Append the compressed strip; point the strip offset and size at it.
        let off = t.len() as u32;
        t.extend(&packed);
        let entries = u16::from_le_bytes(t[ifd..ifd + 2].try_into().unwrap()) as usize;
        for k in 0..entries {
            let e = at(k);
            match u16::from_le_bytes(t[e..e + 2].try_into().unwrap()) {
                259 => t[e + 8] = 5,
                273 => t[e + 8..e + 12].copy_from_slice(&off.to_le_bytes()),
                279 => t[e + 8..e + 12].copy_from_slice(&(packed.len() as u32).to_le_bytes()),
                _ => {}
            }
        }
        let r = Raster::read(&t).unwrap();
        assert_eq!(r.data, vec![1.0, 2.0, 3.0, 4.0, 5.0, 6.0]);
    }

    #[test]
    fn rejects_other_files() {
        assert!(Raster::read(b"GIF89a").is_err());
        let mut t = tiff(false, false);
        // Compression tag (4th entry) value -> 8 (Deflate): not supported.
        let ifd = u32::from_le_bytes(t[4..8].try_into().unwrap()) as usize;
        t[ifd + 2 + 12 * 3 + 8] = 8;
        assert!(Raster::read(&t).unwrap_err().contains("uncompressed or LZW"));
    }

    /// `write` round-trips through `read`: size, values, place, CRS and
    /// no-data, with and without the optional parts.
    #[test]
    fn writes_what_it_reads() {
        let r = Raster {
            cols: 3,
            rows: 2,
            origin: (712_000.0, 5_590_000.0),
            pixel: (2.0, 2.0),
            data: vec![371.25, 371.5, -9999.0, 380.0, 381.0, 382.0],
            nodata: Some(-9999.0),
            epsg: Some(32631),
        };
        let back = Raster::read(&r.write()).unwrap();
        assert_eq!((back.cols, back.rows, back.origin, back.pixel, back.epsg, back.nodata), (3, 2, r.origin, r.pixel, Some(32631), Some(-9999.0)));
        assert_eq!(back.data, r.data);
        assert_eq!(back.at(2, 0), None);
        assert_eq!(back.sample(712_001.0, 5_589_999.0), Some(371.25));
        let bare = Raster { nodata: None, epsg: None, ..r };
        let back = Raster::read(&bare.write()).unwrap();
        assert_eq!((back.epsg, back.nodata, back.data.len()), (None, None, 6));
    }
}
