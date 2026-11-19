//! A small GeoTIFF reader: one band of 32-bit floats, uncompressed, LZW or
//! deflate, without a predictor, with the horizontal one or the
//! floating-point one, in tiles or strips, either byte order, georeferenced
//! by a model transformation or a tie point and pixel scale. That is what
//! the Environment Agency's WCS returns for its LIDAR composites
//! (uncompressed), what its National LIDAR Programme tiles hold (LZW, e.g.
//! intensity), what PDOK's AHN coverage service returns (deflate with the
//! floating-point predictor, APE-312), Rhineland-Palatinate's 1 km tiles
//! (LZW with the horizontal predictor) and Copernicus' cloud-optimised
//! GLO-30 tiles (deflate, floating-point predictor, 1024 px tiles, read a
//! block at a time through `Header` and `Blocks`, APE-416).
//! Also an RGB photo of 8-bit samples (`Photo`), uncompressed: the aerial
//! photo `fetch` assembles from PDOK's JPEG tiles (APE-316).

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
const TAG_PLANAR: u16 = 284;
const TAG_SAMPLE_FORMAT: u16 = 339;
const TAG_PIXEL_SCALE: u16 = 33550;
const TAG_TIEPOINT: u16 = 33922;
const TAG_TRANSFORMATION: u16 = 34264;
const TAG_GEOKEYS: u16 = 34735;
const TAG_GEO_ASCII: u16 = 34737;
const TAG_NODATA: u16 = 42113;
const GEOKEY_RASTER_TYPE: f64 = 1025.0;
const GEOKEY_PROJECTED_CRS: f64 = 3072.0;
const GEOKEY_GEOGRAPHIC_CRS: f64 = 2048.0;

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

/// A map position or a pixel size: (x, y).
type Xy = (f64, f64);

/// A TIFF's first IFD: its numeric tags, and the two text ones we use.
struct Ifd {
    big: bool,
    numbers: Vec<(u16, Vec<f64>)>,
    nodata_text: Option<String>,
    geo_ascii: String,
}

impl Ifd {
    fn parse(bytes: &[u8]) -> Result<Self, String> {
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
        Ok(Self { big, numbers, nodata_text, geo_ascii })
    }

    fn get(&self, tag: u16) -> Option<&[f64]> {
        self.numbers.iter().find(|(t, _)| *t == tag).map(|(_, v)| v.as_slice())
    }

    /// The GDAL no-data value, if the file names one.
    fn nodata(&self) -> Option<f32> {
        self.nodata_text.as_ref().and_then(|t| t.trim().parse::<f64>().ok()).map(|v| v as f32)
    }

    fn one(&self, tag: u16, default: Option<f64>) -> Result<f64, String> {
        self.get(tag).and_then(|v| v.first().copied()).or(default).ok_or(format!("TIFF: tag {tag} missing"))
    }

    /// Map position of the top-left corner and the pixel size.
    fn georef(&self) -> Result<(Xy, Xy), String> {
        if let Some(m) = self.get(TAG_TRANSFORMATION) {
            if m.len() < 8 || m[1] != 0.0 || m[4] != 0.0 {
                return Err("TIFF: rotated or sheared rasters are not supported".into());
            }
            Ok(((m[3], m[7]), (m[0], -m[5])))
        } else if let (Some(t), Some(s)) = (self.get(TAG_TIEPOINT), self.get(TAG_PIXEL_SCALE)) {
            if t.len() < 6 || s.len() < 2 {
                return Err("TIFF: short tie point or pixel scale".into());
            }
            Ok(((t[3] - t[0] * s[0], t[4] + t[1] * s[1]), (s[0], s[1])))
        } else {
            Err("TIFF: no georeferencing (not a GeoTIFF)".into())
        }
    }

    /// The projected CRS's EPSG code, if the file names one. Fails on
    /// PixelIsPoint rasters.
    fn epsg(&self) -> Result<Option<u32>, String> {
        let geokey = |key: f64| self.get(TAG_GEOKEYS).and_then(|g| g.as_chunks::<4>().0.iter().skip(1).find(|k| k[0] == key).map(|k| k[3]));
        if geokey(GEOKEY_RASTER_TYPE) == Some(2.0) {
            return Err("TIFF: PixelIsPoint rasters are not supported".into());
        }
        // A user-defined CRS (32767) named as the British National Grid (the
        // National LIDAR Programme tiles) is EPSG:27700; one whose citation
        // names its code (IGN's WMS-R, reprojecting: "EPSG:32631|") is that.
        Ok(geokey(GEOKEY_PROJECTED_CRS).map(|v| v as u32).map(|e| match e {
            32767 if self.geo_ascii.contains("British_National_Grid") => 27700,
            32767 => cited_epsg(&self.geo_ascii).unwrap_or(e),
            e => e,
        }))
    }
}

/// The EPSG code a GeoTIFF's citation text names (`EPSG:32631`), if any.
fn cited_epsg(text: &str) -> Option<u32> {
    let rest = &text[text.find("EPSG:")? + 5..];
    let digits: String = rest.chars().take_while(char::is_ascii_digit).collect();
    digits.parse().ok().filter(|&e| e > 0 && e != 32767)
}

/// How a float raster's pixels are stored: its size, its blocks (tiles,
/// or strips as full-width tiles) and how each is coded. Read from the
/// first IFD alone, so a reader that fetches the header and then only the
/// blocks it needs (HTTP Range: Copernicus' cloud-optimised tiles,
/// `copernicus`) decodes them as `Raster::read` does.
#[derive(Debug, Clone)]
pub struct Blocks {
    pub cols: usize,
    pub rows: usize,
    /// Block width and height [px].
    pub bw: usize,
    pub bh: usize,
    /// Each block's byte offset and stored length, row by row of blocks.
    pub offsets: Vec<u64>,
    pub lengths: Vec<u64>,
    big: bool,
    compression: u32,
    predictor: u32,
}

impl Blocks {
    fn of(ifd: &Ifd) -> Result<Self, String> {
        let one = |tag: u16, default: Option<f64>| ifd.one(tag, default);
        let cols = one(TAG_WIDTH, None)? as usize;
        let rows = one(TAG_HEIGHT, None)? as usize;
        let (bits, compression, samples, format) =
            (one(TAG_BITS, Some(1.0))?, one(TAG_COMPRESSION, Some(1.0))?, one(TAG_SAMPLES, Some(1.0))?, one(TAG_SAMPLE_FORMAT, Some(1.0))?);
        let predictor = one(TAG_PREDICTOR, Some(1.0))?;
        // Compression: 1 none, 5 LZW, 8 (and the old 32946) zlib deflate.
        // Predictor: 1 none, 2 horizontal differencing (of the 32-bit
        // words, as integers: Rhineland-Palatinate's LAStools tiles), 3
        // floating point (TIFF Technical Note 3).
        if (bits, samples, format) != (32.0, 1.0, 3.0) || ![1.0, 5.0, 8.0, 32946.0].contains(&compression) || ![1.0, 2.0, 3.0].contains(&predictor) {
            return Err(format!(
                "TIFF: need one band of 32-bit floats, uncompressed, LZW or deflate, with no predictor, the horizontal or the floating-point one; got {bits} bits, compression {compression}, predictor {predictor}, {samples} samples, format {format}"
            ));
        }
        let (bw, bh, offsets, lengths) = match (ifd.get(TAG_TILE_OFFSETS), ifd.get(TAG_TILE_BYTES)) {
            (Some(o), Some(l)) => (one(TAG_TILE_WIDTH, None)? as usize, one(TAG_TILE_HEIGHT, None)? as usize, o, l),
            _ => (
                cols,
                one(TAG_ROWS_PER_STRIP, Some(rows as f64))?.min(rows as f64) as usize,
                ifd.get(TAG_STRIP_OFFSETS).ok_or("TIFF: no tiles or strips")?,
                ifd.get(TAG_STRIP_BYTES).ok_or("TIFF: no strip byte counts")?,
            ),
        };
        if bw == 0 || bh == 0 || offsets.len() != cols.div_ceil(bw) * rows.div_ceil(bh) || lengths.len() != offsets.len() {
            return Err("TIFF: block layout does not match the image size".into());
        }
        Ok(Self {
            cols,
            rows,
            bw,
            bh,
            offsets: offsets.iter().map(|&v| v as u64).collect(),
            lengths: lengths.iter().map(|&v| v as u64).collect(),
            big: ifd.big,
            compression: compression as u32,
            predictor: predictor as u32,
        })
    }

    /// Blocks across.
    pub fn across(&self) -> usize {
        self.cols.div_ceil(self.bw)
    }

    /// Block `k`'s first row and column.
    pub fn corner(&self, k: usize) -> (usize, usize) {
        ((k / self.across()) * self.bh, (k % self.across()) * self.bw)
    }

    /// Decodes block `k` from its stored bytes into `data` (the whole
    /// raster's, row-major, `cols` wide).
    pub fn decode(&self, k: usize, stored: &[u8], data: &mut [f32]) -> Result<(), String> {
        let (bw, cols, rows) = (self.bw, self.cols, self.rows);
        let (r0, c0) = self.corner(k);
        // A strip may stop at the last image row; a tile is always whole.
        let block_rows = if bw == cols { self.bh.min(rows - r0) } else { self.bh };
        let size = 4 * bw * block_rows;
        let decoded;
        let block = match self.compression {
            5 => {
                decoded = lzw_decode(stored).map_err(|e| format!("TIFF: block {k}: {e}"))?;
                &decoded[..]
            }
            8 | 32946 => {
                decoded = crate::inflate::zlib(stored, size).map_err(|e| format!("TIFF: block {k}: {e}"))?;
                &decoded[..]
            }
            _ => stored,
        };
        if block.len() < size {
            return Err(format!("TIFF: block {k} is {} bytes, too short", block.len()));
        }
        let mut row_bytes = vec![0u8; 4 * bw];
        for row in 0..block_rows.min(rows - r0) {
            let stored_row = &block[4 * bw * row..4 * bw * (row + 1)];
            let out = &mut data[(r0 + row) * cols + c0..];
            let n = bw.min(cols - c0);
            match self.predictor {
                3 => {
                    // Undo the byte differencing along the row, then gather
                    // each float's four bytes from the four byte planes
                    // (most significant first, whatever the file's order).
                    row_bytes.copy_from_slice(stored_row);
                    for i in 1..row_bytes.len() {
                        row_bytes[i] = row_bytes[i].wrapping_add(row_bytes[i - 1]);
                    }
                    for c in 0..n {
                        let b = [row_bytes[c], row_bytes[bw + c], row_bytes[2 * bw + c], row_bytes[3 * bw + c]];
                        out[c] = f32::from_be_bytes(b);
                    }
                }
                2 => {
                    // Each 32-bit word (in the file's byte order) is the
                    // difference from the one before it in the row, as an
                    // unsigned integer: add them up, then read the bits as
                    // a float.
                    let br = Reader { b: stored_row, big: self.big };
                    let mut word = 0u32;
                    for (c, v) in out.iter_mut().enumerate().take(n) {
                        word = word.wrapping_add(br.u32(4 * c)?);
                        *v = f32::from_bits(word);
                    }
                }
                _ => {
                    let br = Reader { b: stored_row, big: self.big };
                    for (c, v) in out.iter_mut().enumerate().take(n) {
                        *v = br.f32(4 * c)?;
                    }
                }
            }
        }
        Ok(())
    }
}

/// A float raster's header, read from the start of its file: the block
/// layout, the georeferencing as the file states it (tie point or
/// transformation; `point`: PixelIsPoint, the tie point names a pixel's
/// centre rather than its corner), the geographic or projected CRS's EPSG
/// code and the no-data value. For readers that fetch blocks apart.
#[derive(Debug, Clone)]
pub struct Header {
    pub blocks: Blocks,
    /// Map position of pixel (0, 0)'s corner (its centre when `point`).
    pub origin: (f64, f64),
    pub pixel: (f64, f64),
    pub point: bool,
    /// The projected CRS (GeoKey 3072) or else the geographic one (2048).
    pub epsg: Option<u32>,
    pub nodata: Option<f32>,
}

impl Header {
    pub fn read(bytes: &[u8]) -> Result<Self, String> {
        let ifd = Ifd::parse(bytes)?;
        let blocks = Blocks::of(&ifd)?;
        let (origin, pixel) = ifd.georef()?;
        let geokey = |key: f64| ifd.get(TAG_GEOKEYS).and_then(|g| g.as_chunks::<4>().0.iter().skip(1).find(|k| k[0] == key).map(|k| k[3]));
        let point = geokey(GEOKEY_RASTER_TYPE) == Some(2.0);
        let epsg = geokey(GEOKEY_PROJECTED_CRS).or(geokey(GEOKEY_GEOGRAPHIC_CRS)).map(|v| v as u32);
        Ok(Self { blocks, origin, pixel, point, epsg, nodata: ifd.nodata() })
    }
}

impl Raster {
    pub fn read(bytes: &[u8]) -> Result<Self, String> {
        let ifd = Ifd::parse(bytes)?;
        let blocks = Blocks::of(&ifd)?;
        let (cols, rows) = (blocks.cols, blocks.rows);
        let mut data = vec![0.0f32; cols * rows];
        for (k, (&off, &len)) in blocks.offsets.iter().zip(&blocks.lengths).enumerate() {
            let (off, len) = (off as usize, len as usize);
            let stored = bytes.get(off..off + len).ok_or_else(|| format!("TIFF: block {k} past the end"))?;
            blocks.decode(k, stored, &mut data)?;
        }
        let (origin, pixel) = ifd.georef()?;
        let epsg = ifd.epsg()?;
        Ok(Self { cols, rows, origin, pixel, data, nodata: ifd.nodata(), epsg })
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

    /// A raster of `cols` x `rows` cells of `pixel` metres, its top-left
    /// corner at `origin`, all no data (`nodata`).
    pub fn blank(cols: usize, rows: usize, origin: (f64, f64), pixel: f64, nodata: f32, epsg: Option<u32>) -> Self {
        Self { cols, rows, origin, pixel: (pixel, pixel), data: vec![nodata; cols * rows], nodata: Some(nodata), epsg }
    }

    /// Copies `tile` in, cell for cell: it must share this raster's cell
    /// size and lie on its cells, inside it. Its no-data cells become ours.
    pub fn paste(&mut self, tile: &Raster) -> Result<(), String> {
        let near = |a: f64, b: f64| (a - b).abs() < 1e-6 * self.pixel.0.max(1.0);
        if !near(tile.pixel.0, self.pixel.0) || !near(tile.pixel.1, self.pixel.1) {
            return Err(format!("tile cells are {:?}, not {:?}", tile.pixel, self.pixel));
        }
        let c0 = (tile.origin.0 - self.origin.0) / self.pixel.0;
        let r0 = (self.origin.1 - tile.origin.1) / self.pixel.1;
        if !near(c0, c0.round()) || !near(r0, r0.round()) || c0 < -0.5 || r0 < -0.5 {
            return Err(format!("tile at {:?} is not on the cells of the raster at {:?}", tile.origin, self.origin));
        }
        let (c0, r0) = (c0.round() as usize, r0.round() as usize);
        if c0 + tile.cols > self.cols || r0 + tile.rows > self.rows {
            return Err(format!("tile at {:?} ({} x {}) runs past the raster ({} x {})", tile.origin, tile.cols, tile.rows, self.cols, self.rows));
        }
        let ours = self.nodata.unwrap_or(f32::NAN);
        for r in 0..tile.rows {
            for c in 0..tile.cols {
                let v = tile.at(c as isize, r as isize).map_or(ours, |v| v as f32);
                self.data[(r0 + r) * self.cols + c0 + c] = v;
            }
        }
        Ok(())
    }

    /// Fills the cells without data from the data round them (pull-push: a
    /// pyramid of averages of the known cells, each gap then read from the
    /// first level that covers it, bilinearly). Smooth across a building's
    /// footprint or a pond, and linear time. Returns how many cells it
    /// filled; a raster with no data at all is left as it is.
    pub fn fill_holes(&mut self) -> usize {
        let w: Vec<f32> = (0..self.data.len()).map(|i| f32::from(u8::from(self.at((i % self.cols) as isize, (i / self.cols) as isize).is_some()))).collect();
        let missing = w.iter().filter(|&&w| w == 0.0).count();
        if missing == 0 || missing == w.len() {
            return 0;
        }
        let v: Vec<f32> = self.data.iter().zip(&w).map(|(&v, &w)| if w > 0.0 { v } else { 0.0 }).collect();
        let filled = pull_push(&v, &w, self.cols, self.rows);
        for (i, &w) in w.iter().enumerate() {
            if w == 0.0 {
                self.data[i] = filled[i];
            }
        }
        missing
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


/// A north-up RGB image in a projected CRS: the aerial photo (APE-316),
/// written by `fetch` and read by the build. Stored as a GeoTIFF of three
/// 8-bit samples a pixel, uncompressed, in strips.
#[derive(Debug, Clone)]
pub struct Photo {
    pub cols: usize,
    pub rows: usize,
    /// Map position of the top-left corner of pixel (0, 0).
    pub origin: (f64, f64),
    /// Pixel size [map units]; rows run south.
    pub pixel: f64,
    /// Row-major from the top-left, 3 bytes a pixel.
    pub rgb: Vec<u8>,
    pub epsg: Option<u32>,
}

impl Photo {
    /// `cols` x `rows` black pixels of `pixel` metres, the top-left corner
    /// at `origin`.
    pub fn blank(cols: usize, rows: usize, origin: (f64, f64), pixel: f64, epsg: Option<u32>) -> Self {
        Self { cols, rows, origin, pixel, rgb: vec![0; 3 * cols * rows], epsg }
    }

    pub fn read(bytes: &[u8]) -> Result<Self, String> {
        let ifd = Ifd::parse(bytes)?;
        let cols = ifd.one(TAG_WIDTH, None)? as usize;
        let rows = ifd.one(TAG_HEIGHT, None)? as usize;
        let bits = ifd.get(TAG_BITS).unwrap_or(&[]);
        let (samples, compression, planar) = (ifd.one(TAG_SAMPLES, Some(1.0))?, ifd.one(TAG_COMPRESSION, Some(1.0))?, ifd.one(TAG_PLANAR, Some(1.0))?);
        if samples != 3.0 || bits != [8.0; 3] || compression != 1.0 || planar != 1.0 {
            return Err(format!(
                "TIFF: need an uncompressed RGB photo of 8-bit samples; got {samples} samples of {bits:?} bits, compression {compression}, planar {planar}"
            ));
        }
        let strip_rows = ifd.one(TAG_ROWS_PER_STRIP, Some(rows as f64))? as usize;
        let (offsets, lengths) = (ifd.get(TAG_STRIP_OFFSETS).ok_or("TIFF: no strips")?, ifd.get(TAG_STRIP_BYTES).ok_or("TIFF: no strip byte counts")?);
        if strip_rows == 0 || offsets.len() != rows.div_ceil(strip_rows) || lengths.len() != offsets.len() {
            return Err("TIFF: strip layout does not match the image size".into());
        }
        let mut rgb = Vec::with_capacity(3 * cols * rows);
        for (k, &off) in offsets.iter().enumerate() {
            let size = 3 * cols * strip_rows.min(rows - k * strip_rows);
            rgb.extend_from_slice(bytes.get(off as usize..off as usize + size).ok_or_else(|| format!("TIFF: strip {k} past the end"))?);
        }
        let (origin, pixel) = ifd.georef()?;
        if (pixel.0 - pixel.1).abs() > 1e-9 * pixel.0 {
            return Err(format!("TIFF: photo pixels must be square, got {pixel:?}"));
        }
        Ok(Self { cols, rows, origin, pixel: pixel.0, rgb, epsg: ifd.epsg()? })
    }

    /// The photo as a GeoTIFF that `read` reads back: little-endian, RGB,
    /// strips of 64 rows, a tie point and pixel scale, PixelIsArea, the
    /// EPSG code (if any).
    pub fn write(&self) -> Vec<u8> {
        const STRIP: usize = 64;
        let strips = self.rows.div_ceil(STRIP);
        let mut out: Vec<u8> = b"II".to_vec();
        out.extend(42u16.to_le_bytes());
        out.extend(0u32.to_le_bytes()); // IFD offset, patched below
        let scale_at = out.len() as u32;
        for v in [self.pixel, self.pixel, 0.0] {
            out.extend(v.to_le_bytes());
        }
        let tie_at = out.len() as u32;
        for v in [0.0, 0.0, 0.0, self.origin.0, self.origin.1, 0.0] {
            out.extend(v.to_le_bytes());
        }
        let mut keys: Vec<u16> = vec![1, 1, 0, 0, 1024, 0, 1, 1, 1025, 0, 1, 1];
        if let Some(e) = self.epsg {
            keys.extend([3072, 0, 1, e as u16]);
        }
        keys[3] = (keys.len() / 4 - 1) as u16;
        let keys_at = out.len() as u32;
        for k in &keys {
            out.extend(k.to_le_bytes());
        }
        let bits_at = out.len() as u32;
        for _ in 0..3 {
            out.extend(8u16.to_le_bytes());
        }
        let row = 3 * self.cols;
        let (offsets_at, counts_at) = (out.len() as u32, (out.len() + 4 * strips) as u32);
        let data_at = counts_at as usize + 4 * strips;
        for k in 0..strips {
            out.extend(((data_at + k * STRIP * row) as u32).to_le_bytes());
        }
        for k in 0..strips {
            out.extend(((STRIP.min(self.rows - k * STRIP) * row) as u32).to_le_bytes());
        }
        out.extend(&self.rgb);
        let ifd_at = out.len() as u32;
        out[4..8].copy_from_slice(&ifd_at.to_le_bytes());
        let short = |v: u16| {
            let mut b = [0u8; 4];
            b[..2].copy_from_slice(&v.to_le_bytes());
            b
        };
        let long = |v: u32| v.to_le_bytes();
        // One strip's offset and count fit in the entry itself.
        let (offsets, counts) = if strips == 1 { (long(data_at as u32), long((row * self.rows) as u32)) } else { (long(offsets_at), long(counts_at)) };
        let entries: Vec<(u16, u16, u32, [u8; 4])> = vec![
            (TAG_WIDTH, 4, 1, long(self.cols as u32)),
            (TAG_HEIGHT, 4, 1, long(self.rows as u32)),
            (TAG_BITS, 3, 3, long(bits_at)),
            (TAG_COMPRESSION, 3, 1, short(1)),
            (262, 3, 1, short(2)), // photometric: RGB
            (TAG_STRIP_OFFSETS, 4, strips as u32, offsets),
            (TAG_SAMPLES, 3, 1, short(3)),
            (TAG_ROWS_PER_STRIP, 4, 1, long(STRIP as u32)),
            (TAG_STRIP_BYTES, 4, strips as u32, counts),
            (TAG_PLANAR, 3, 1, short(1)),
            (TAG_PIXEL_SCALE, 12, 3, long(scale_at)),
            (TAG_TIEPOINT, 12, 6, long(tie_at)),
            (TAG_GEOKEYS, 3, keys.len() as u32, long(keys_at)),
        ];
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

    /// The RGB of the pixel holding map position (x, y), None outside.
    pub fn at(&self, x: f64, y: f64) -> Option<[u8; 3]> {
        let (c, r) = (((x - self.origin.0) / self.pixel).floor(), ((self.origin.1 - y) / self.pixel).floor());
        if c < 0.0 || r < 0.0 || c >= self.cols as f64 || r >= self.rows as f64 {
            return None;
        }
        let k = 3 * (r as usize * self.cols + c as usize);
        Some([self.rgb[k], self.rgb[k + 1], self.rgb[k + 2]])
    }

    /// One band made from each pixel's RGB, on the same pixels.
    pub fn band(&self, f: impl Fn([u8; 3]) -> f32) -> Raster {
        let data = self.rgb.as_chunks::<3>().0.iter().map(|&p| f(p)).collect();
        Raster { cols: self.cols, rows: self.rows, origin: self.origin, pixel: (self.pixel, self.pixel), data, nodata: None, epsg: self.epsg }
    }
}

/// TIFF LZW: codes MSB first, 9 to 12 bits wide, Clear 256, End 257, the
/// width growing one code early (as libtiff writes it). Every string is a
/// range of the output: a new entry is the previous string plus the next
/// byte, and the two lie side by side in the output.
/// One level of `fill_holes`: values `v` with weights `w` (0: unknown) on
/// a `cols` x `rows` grid to a value everywhere.
fn pull_push(v: &[f32], w: &[f32], cols: usize, rows: usize) -> Vec<f32> {
    if w.iter().all(|&w| w > 0.0) || cols * rows <= 1 {
        return v.to_vec();
    }
    // Pull: each coarse cell the weighted mean of its (up to) 2 x 2.
    let (cc, cr) = (cols.div_ceil(2), rows.div_ceil(2));
    let (mut cv, mut cw) = (vec![0.0f32; cc * cr], vec![0.0f32; cc * cr]);
    for r in 0..rows {
        for c in 0..cols {
            let (i, j) = (r * cols + c, (r / 2) * cc + c / 2);
            cv[j] += v[i] * w[i];
            cw[j] += w[i];
        }
    }
    for (v, &w) in cv.iter_mut().zip(&cw) {
        if w > 0.0 {
            *v /= w;
        }
    }
    let coarse = pull_push(&cv, &cw, cc, cr);
    // Push: each unknown cell read bilinearly from the coarse level.
    let at = |c: isize, r: isize| coarse[(r.clamp(0, cr as isize - 1) as usize) * cc + c.clamp(0, cc as isize - 1) as usize];
    let mut out = v.to_vec();
    for r in 0..rows {
        for c in 0..cols {
            if w[r * cols + c] > 0.0 {
                continue;
            }
            let (x, y) = ((c as f32 + 0.5) / 2.0 - 0.5, (r as f32 + 0.5) / 2.0 - 0.5);
            let (x0, y0) = (x.floor(), y.floor());
            let (u, t) = (x - x0, y - y0);
            let (x0, y0) = (x0 as isize, y0 as isize);
            out[r * cols + c] = (at(x0, y0) * (1.0 - u) + at(x0 + 1, y0) * u) * (1.0 - t) + (at(x0, y0 + 1) * (1.0 - u) + at(x0 + 1, y0 + 1) * u) * t;
        }
    }
    out
}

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
    use super::{Photo, Raster, cited_epsg, lzw_decode};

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

    /// Holes are filled from round about: a plane stays a plane well
    /// inside, a lone hole takes its neighbours' level, and pasting places
    /// tiles cell for cell.
    #[test]
    fn fills_holes_and_pastes_tiles() {
        let (cols, rows) = (40, 30);
        let plane = |c: usize, r: usize| 10.0 + 0.1 * c as f32 - 0.05 * r as f32;
        let mut r = Raster::blank(cols, rows, (1000.0, 2000.0), 0.5, f32::MAX, Some(28992));
        for row in 0..rows {
            for c in 0..cols {
                r.data[row * cols + c] = plane(c, row);
            }
        }
        // A building's footprint, and a lone cell.
        for row in 10..18 {
            for c in 12..22 {
                r.data[row * cols + c] = f32::MAX;
            }
        }
        r.data[3 * cols + 35] = f32::MAX;
        assert_eq!(r.fill_holes(), 8 * 10 + 1);
        assert!(r.data.iter().all(|&v| v != f32::MAX));
        assert!((r.data[3 * cols + 35] - plane(35, 3)).abs() < 0.1, "{}", r.data[3 * cols + 35]);
        for row in 10..18 {
            for c in 12..22 {
                assert!((r.data[row * cols + c] - plane(c, row)).abs() < 0.6, "({c}, {row}): {} vs {}", r.data[row * cols + c], plane(c, row));
            }
        }
        assert_eq!(r.fill_holes(), 0);
        let mut none = Raster::blank(4, 4, (0.0, 4.0), 1.0, f32::MAX, None);
        assert_eq!(none.fill_holes(), 0);

        // Paste a 2 x 2 tile one cell in from the corner.
        let mut tile = Raster::blank(2, 2, (1000.5, 1999.5), 0.5, -9999.0, Some(28992));
        tile.data = vec![1.0, 2.0, -9999.0, 4.0];
        r.paste(&tile).unwrap();
        assert_eq!(&r.data[cols + 1..cols + 3], &[1.0, 2.0]);
        assert_eq!(&r.data[2 * cols + 1..2 * cols + 3], &[f32::MAX, 4.0]);
        let off_grid = Raster::blank(2, 2, (1000.25, 1999.5), 0.5, 0.0, None);
        assert!(r.paste(&off_grid).is_err());
        let past = Raster::blank(2, 2, (1019.5, 1999.5), 0.5, 0.0, None);
        assert!(r.paste(&past).is_err());
    }

    /// A real 8 x 6 tile of PDOK's AHN DTM (0.5 m, RD New), as its WCS
    /// serves it: deflate with the floating-point predictor, a GDAL no-data
    /// of f32::MAX. The values are what Python's zlib and the TIFF note's
    /// predictor give.
    #[test]
    fn reads_an_ahn_deflate_tile_with_the_float_predictor() {
        let r = Raster::read(include_bytes!("../testdata/ahn_dtm_8x6.tif")).unwrap();
        assert_eq!((r.cols, r.rows, r.origin, r.pixel, r.epsg), (8, 6, (101_000.0, 489_003.0), (0.5, 0.5), Some(28992)));
        assert_eq!(r.nodata, Some(f32::MAX));
        let first = [8.8769, 8.7848, 8.6959, 8.6156, 8.5569, 8.4786, 8.4268, 8.3863];
        let last = [8.6489, 8.5292, 8.4464, 8.3493, 8.2611, 8.1748, 8.0899, 8.0404];
        for c in 0..8 {
            assert!((r.data[c] as f64 - first[c]).abs() < 1e-4, "row 0 col {c}: {}", r.data[c]);
            assert!((r.data[40 + c] as f64 - last[c]).abs() < 1e-4, "row 5 col {c}: {}", r.data[40 + c]);
        }
        assert!((r.data[3 * 8 + 2] as f64 - 8.5749).abs() < 1e-4);
    }

    /// A real 4 x 3 answer of IGN's WMS-R (LiDAR HD MNT, 0.5 m, asked on
    /// EPSG:32631 at Magny-Cours' pit straight): uncompressed floats, a
    /// user-defined projected CRS (32767) whose citation says
    /// "EPSG:32631|", GDAL no-data " -9999".
    #[test]
    fn reads_an_ign_answer_whose_crs_is_in_its_citation() {
        let r = Raster::read(include_bytes!("../testdata/ign_mnt_4x3.tif")).unwrap();
        assert_eq!((r.cols, r.rows, r.origin, r.pixel, r.epsg, r.nodata), (4, 3, (512_400.0, 5_190_100.0), (0.5, 0.5), Some(32631), Some(-9999.0)));
        let want = [217.2518, 217.2513, 217.2534, 217.2681, 217.2636, 217.2617, 217.2657, 217.2846, 217.2759, 217.2765, 217.2836, 217.2967];
        for (k, w) in want.iter().enumerate() {
            assert!((f64::from(r.data[k]) - w).abs() < 1e-4, "cell {k}: {}", r.data[k]);
        }
        assert_eq!(cited_epsg("EPSG:32631|"), Some(32631));
        assert_eq!(cited_epsg("WGS 84 / UTM zone 31N|EPSG:32631"), Some(32631));
        assert_eq!((cited_epsg("British_National_Grid|"), cited_epsg("EPSG:|"), cited_epsg("EPSG:32767")), (None, None, None));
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

    /// The horizontal predictor (2) on floats, as Rhineland-Palatinate's
    /// LAStools tiles have it: each 32-bit word, in the file's byte order,
    /// is the integer difference from the one before it in the row.
    #[test]
    fn reads_the_horizontal_predictor_on_floats() {
        for big in [false, true] {
            let r16 = |t: &[u8], at: usize| if big { u16::from_be_bytes([t[at], t[at + 1]]) } else { u16::from_le_bytes([t[at], t[at + 1]]) };
            let r32 = |t: &[u8], at: usize| {
                let b: [u8; 4] = t[at..at + 4].try_into().unwrap();
                if big { u32::from_be_bytes(b) } else { u32::from_le_bytes(b) }
            };
            let w16 = |v: u16| if big { v.to_be_bytes() } else { v.to_le_bytes() };
            let w32 = |v: u32| if big { v.to_be_bytes() } else { v.to_le_bytes() };
            let mut t = tiff(big, false);
            // The 3 x 2 strip's floats, differenced along each row and
            // LZW-compressed, appended.
            let values = [431.25f32, 431.5, -0.75, 1e-3, 612.0, 611.875];
            let mut diffs = Vec::new();
            for row in values.chunks(3) {
                let mut prev = 0u32;
                for v in row {
                    diffs.extend(w32(v.to_bits().wrapping_sub(prev)));
                    prev = v.to_bits();
                }
            }
            let packed = lzw_encode(&diffs);
            let off = t.len() as u32;
            t.extend(&packed);
            // A new IFD: the old entries (LZW, the new strip) and the
            // predictor, in tag order.
            let ifd = r32(&t, 4) as usize;
            let mut tags: Vec<(u16, u16, u32, [u8; 4])> = (0..r16(&t, ifd) as usize)
                .map(|k| {
                    let e = ifd + 2 + 12 * k;
                    let mut value: [u8; 4] = t[e + 8..e + 12].try_into().unwrap();
                    match r16(&t, e) {
                        259 => value[..2].copy_from_slice(&w16(5)),
                        273 => value = w32(off),
                        279 => value = w32(packed.len() as u32),
                        _ => {}
                    }
                    (r16(&t, e), r16(&t, e + 2), r32(&t, e + 4), value)
                })
                .collect();
            let mut predictor = [0u8; 4];
            predictor[..2].copy_from_slice(&w16(2));
            tags.push((317, 3, 1, predictor));
            tags.sort_by_key(|e| e.0);
            let new_ifd = t.len() as u32;
            t.extend(w16(tags.len() as u16));
            for (tag, kind, count, value) in &tags {
                t.extend(w16(*tag));
                t.extend(w16(*kind));
                t.extend(w32(*count));
                t.extend(value);
            }
            t.extend(w32(0));
            t[4..8].copy_from_slice(&w32(new_ifd));
            let r = Raster::read(&t).unwrap();
            assert_eq!(r.data, values.to_vec(), "big-endian {big}");
        }
    }

    /// A real Rhineland-Palatinate DGM1 tile cut to its first strip (2 rows
    /// of 1000, LZW with the horizontal predictor; the tile at E 353, N 5577
    /// km, the Nurburgring's start/finish straight, 2025): ETRS89 / UTM 32N,
    /// the Eifel's heights.
    #[test]
    fn reads_an_rlp_dgm1_strip() {
        let r = Raster::read(include_bytes!("../testdata/rlp_dgm1_1000x2.tif")).unwrap();
        assert_eq!((r.cols, r.rows, r.origin, r.pixel, r.epsg, r.nodata), (1000, 2, (353_000.0, 5_578_000.0), (1.0, 1.0), Some(25832), Some(-9999.0)));
        assert!(r.data.iter().all(|v| (400.0..700.0).contains(v)), "{:?}", &r.data[..8]);
        // A ground model: neighbours differ by centimetres to decimetres.
        let step = r.data.windows(2).take(999).map(|w| (w[1] - w[0]).abs()).fold(0.0f32, f32::max);
        assert!(step < 2.0, "{step}");
        assert_eq!((&r.data[..4], &r.data[1000..1002]), (&[574.21, 574.13, 574.24, 574.26][..], &[574.24, 574.22][..]));
    }

    #[test]
    fn rejects_other_files() {
        assert!(Raster::read(b"GIF89a").is_err());
        let mut t = tiff(false, false);
        // Compression tag (4th entry) value -> 7 (JPEG): not supported.
        let ifd = u32::from_le_bytes(t[4..8].try_into().unwrap()) as usize;
        t[ifd + 2 + 12 * 3 + 8] = 7;
        assert!(Raster::read(&t).unwrap_err().contains("uncompressed, LZW or deflate"));
        // Deflate that is not deflate fails cleanly.
        t[ifd + 2 + 12 * 3 + 8] = 8;
        assert!(Raster::read(&t).unwrap_err().contains("zlib"));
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

    /// An RGB photo round-trips through its GeoTIFF, in one strip and in
    /// several (the last one short); its pixels are found by map position
    /// and turned into a band; the float reader refuses it.
    #[test]
    fn photo_writes_what_it_reads() {
        for rows in [5, 130] {
            let mut p = Photo::blank(3, rows, (97_170.0, 489_730.0), 0.2, Some(28992));
            for (k, v) in p.rgb.iter_mut().enumerate() {
                *v = (k * 7 % 251) as u8;
            }
            let bytes = p.write();
            let back = Photo::read(&bytes).unwrap();
            assert_eq!((back.cols, back.rows, back.origin, back.pixel, back.epsg), (3, rows, p.origin, 0.2, Some(28992)));
            assert_eq!(back.rgb, p.rgb);
            assert!(Raster::read(&bytes).unwrap_err().contains("32-bit floats"));
        }
        let mut p = Photo::blank(2, 2, (100.0, 200.0), 0.5, None);
        p.rgb = vec![1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12];
        assert_eq!(p.at(100.6, 199.9), Some([4, 5, 6]));
        assert_eq!(p.at(100.1, 199.4), Some([7, 8, 9]));
        assert_eq!((p.at(99.9, 199.9), p.at(100.1, 200.1), p.at(101.0, 199.9)), (None, None, None));
        let band = p.band(|[r, g, b]| f32::from(r) + f32::from(g) + f32::from(b));
        assert_eq!((band.data, band.pixel, band.origin), (vec![6.0, 15.0, 24.0, 33.0], (0.5, 0.5), (100.0, 200.0)));
        // A float raster is not a photo.
        let r = Raster { cols: 1, rows: 1, origin: (0.0, 1.0), pixel: (1.0, 1.0), data: vec![1.0], nodata: None, epsg: None };
        assert!(Photo::read(&r.write()).unwrap_err().contains("RGB"));
    }
}
