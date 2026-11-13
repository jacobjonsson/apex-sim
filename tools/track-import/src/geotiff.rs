//! A small GeoTIFF reader: one band of uncompressed 32-bit floats, in tiles
//! or strips, either byte order, georeferenced by a model transformation or
//! a tie point and pixel scale. That is what the Environment Agency's WCS
//! returns for its LIDAR composites.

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
const TAG_SAMPLE_FORMAT: u16 = 339;
const TAG_PIXEL_SCALE: u16 = 33550;
const TAG_TIEPOINT: u16 = 33922;
const TAG_TRANSFORMATION: u16 = 34264;
const TAG_GEOKEYS: u16 = 34735;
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
        let mut nodata_text = None;
        for k in 0..count {
            match r.entry(ifd + 2 + 12 * k)? {
                (TAG_NODATA, Value::Text(t)) => nodata_text = Some(t),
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
        if (bits, compression, samples, format) != (32.0, 1.0, 1.0, 3.0) {
            return Err(format!(
                "TIFF: need one band of uncompressed 32-bit floats, got {bits} bits, compression {compression}, {samples} samples, format {format}"
            ));
        }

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
            // A strip may stop at the last image row; a tile is always whole.
            let block_rows = if bw == cols { bh.min(rows - r0) } else { bh };
            if len < 4 * bw * block_rows {
                return Err(format!("TIFF: block {k} is {len} bytes, too short"));
            }
            for row in 0..block_rows.min(rows - r0) {
                for c in 0..bw.min(cols - c0) {
                    data[(r0 + row) * cols + c0 + c] = r.f32(off + 4 * (row * bw + c))?;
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
        let geokey = |key: f64| get(TAG_GEOKEYS).and_then(|g| g.chunks_exact(4).skip(1).find(|k| k[0] == key).map(|k| k[3]));
        if geokey(GEOKEY_RASTER_TYPE) == Some(2.0) {
            return Err("TIFF: PixelIsPoint rasters are not supported".into());
        }
        let epsg = geokey(GEOKEY_PROJECTED_CRS).map(|v| v as u32);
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
}

#[cfg(test)]
mod tests {
    use super::Raster;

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

    #[test]
    fn rejects_other_files() {
        assert!(Raster::read(b"GIF89a").is_err());
        let mut t = tiff(false, false);
        // Compression tag (4th entry) value -> 5 (LZW).
        let ifd = u32::from_le_bytes(t[4..8].try_into().unwrap()) as usize;
        t[ifd + 2 + 12 * 3 + 8] = 5;
        assert!(Raster::read(&t).unwrap_err().contains("uncompressed"));
    }
}
