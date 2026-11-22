# The GeoTIFF reader handles the CRS keys, predictor and LZW codes the way the sources actually write them

- Status: accepted
- Code: `tools/track-import/src/geotiff.rs` (`Ifd::epsg`, `cited_epsg`, `Blocks::decode`, `lzw_decode`)
- Issues: APE-312, APE-416

## Context

The reader is the importer's own and reads only what the terrain sources
send. Some of it differs from what the TIFF and GeoTIFF specifications
lead one to expect.

## Decision

- **CRS:** a user-defined projected CRS (GeoKey 3072 = 32767) named as
  the British National Grid (the National LIDAR Programme tiles) is
  EPSG:27700; one whose citation names its code (IGN's WMS-R, answering
  on UTM: `EPSG:32631|`) is that code.
- **Horizontal predictor (2) on floats:** Rhineland-Palatinate's tiles
  (written by LAStools) difference each 32-bit word, in the file's byte
  order, as an unsigned integer from the one before it in the row. They
  are summed as integers, then the bits read as a float. (The
  floating-point predictor, 3, is TIFF Technical Note 3's byte planes.)
- **LZW:** codes MSB first, 9 to 12 bits, Clear 256, End 257, the width
  growing one code early, as libtiff writes it.

## Consequences

Each quirk has a test with a real answer of the source it comes from
(IGN's WMS-R, a Rhineland-Palatinate DGM1 strip, PDOK's AHN). A new
source's first small tile is read with `Raster::read` before it is
trusted.
