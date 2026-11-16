# Limitations and next steps

Fidelity:
- No track made here is laser-scanned. Real circuits are OpenStreetMap
  layouts on airborne LiDAR terrain (1-5 m grids): heights within
  centimetres of the DTM, positions within the mapping's metres, no road
  microtexture, kerb profiles by rule.
- Real-circuit reconstruction is automatic only where track-import has a
  terrain source (England, Wallonia, Lombardy). Elsewhere discovery lists
  the sources (USGS 3DEP, AHN, IGN, ...) but a terrain source must be
  added to track-import first.
- Real circuits without a surface model get procedural trees, labelled
  procedural; OSM buildings and barriers are used only where track-import
  fetched them.
- Friction, drainage and roughness are estimates (apex-sim's material
  table), never measurements.

Geometry and assets:
- One closed layout per package; alternate layouts are separate packages
  (the schema has `layouts` for later).
- Image references are compared, not used to repair geometry.
- Import needs the road as its own meshes with two edge loops; a road
  merged with run-off or the pit lane needs `--mapping`.
- Visual assets are procedural and plain (flat boxes, low-poly trees,
  stand-in textures): far from the look of commercial sims. CC0
  photo-scanned textures (`data/textures`), modelled buildings and
  trackside detail are the next steps.
- apex-sim's track file has no crown or asymmetric width.
