"""What public data exists where: the source catalogue discovery ranks.

Each entry records provider, dataset type, coverage, resolution, CRS,
date, licence and attribution, whether it may be redistributed inside a
derived track, how it is accessed and how far this tool automates it:

    track_import   tools/track-import downloads and uses it (a recipe's
                   `terrain = "..."`) - fully automatic after consent
    tgen           this skill queries it itself
    manual         known and usable, but needs a person (an account, an
                   API key, a queued order, or terms that must be read)
    reference      for checking only (not built into tracks)

Licences are recorded as published; "publicly accessible" is never taken
to mean "free to redistribute" (`redistribute` says what is known). Any
entry whose terms are unclear is marked so and needs a human check before
its data ships in a track. Dates are the datasets' own (acquisition or
edition), as published.
"""

OSM = {
    "id": "osm_overpass", "provider": "OpenStreetMap contributors (via the Overpass API)", "type": "vector: raceway centrelines, grass edges, barriers, buildings, land use",
    "coverage": "global", "countries": "*", "resolution_m": "mapping accuracy, typically 1-5 m", "crs": "EPSG:4326",
    "date": "live (edits continue)", "license": "ODbL 1.0", "attribution": "(c) OpenStreetMap contributors",
    "redistribute": "yes, share-alike: a track derived from it is ODbL", "url": "https://overpass-api.de/api/interpreter",
    "access": "track_import", "use": ["layout", "width", "pit_lane", "barriers", "buildings"],
    "limits": "volunteer data: layout positions are not surveyed; raceway ways may be missing or split; widths only where grass edges are mapped",
}
NOMINATIM = {
    "id": "nominatim", "provider": "OpenStreetMap Nominatim", "type": "geocoder", "coverage": "global", "countries": "*",
    "license": "ODbL 1.0 (results)", "attribution": "(c) OpenStreetMap contributors", "redistribute": "yes (ODbL)",
    "url": "https://nominatim.openstreetmap.org/search", "access": "tgen", "use": ["location"],
    "limits": "1 request per second, identifying User-Agent required (usage policy)",
}
WIKIDATA = {
    "id": "wikidata", "provider": "Wikidata", "type": "facts: coordinates, official length, country", "coverage": "global", "countries": "*",
    "license": "CC0 1.0", "attribution": "none required", "redistribute": "yes", "url": "https://www.wikidata.org/w/api.php",
    "access": "tgen", "use": ["location", "reference_length"], "limits": "lengths may be for another layout or year",
}
COMMONS = {
    "id": "wikimedia_commons", "provider": "Wikimedia Commons", "type": "images: circuit maps, photographs", "coverage": "global", "countries": "*",
    "license": "per file (CC BY, CC BY-SA, public domain...)", "attribution": "per file", "redistribute": "per file: read each file's licence",
    "url": "https://commons.wikimedia.org/w/api.php", "access": "tgen", "use": ["reference_images"],
    "limits": "track maps are schematic: for layout shape checks, never for measurements",
}
COPERNICUS = {
    "id": "copernicus_glo30", "provider": "ESA / Copernicus (DEM GLO-30, AWS Open Data copy)", "type": "raster DSM (surface incl. trees and buildings)",
    "coverage": "global land", "countries": "*", "resolution_m": 30, "crs": "EPSG:4326 (EGM2008 heights)", "date": "2011-2015 (TanDEM-X)",
    "license": "Copernicus DEM licence: free use and redistribution with attribution",
    "attribution": "(c) DLR e.V. 2010-2014 and (c) Airbus Defence and Space GmbH 2014-2018 provided under COPERNICUS by the European Union and ESA",
    "redistribute": "yes, with attribution", "url": "https://copernicus-dem-30m.s3.amazonaws.com/", "access": "manual",
    "use": ["far_terrain"], "limits": "30 m surface model: shows trees and buildings, far too coarse for a road surface; the fallback for far land only",
}
SOURCES = [
    {"id": "ea_lidar_composite", "provider": "Environment Agency (England)", "type": "LiDAR DTM and first-return DSM 1 m; National LIDAR Programme intensity",
     "coverage": "England", "countries": ["GB"], "bbox": [49.9, -6.5, 55.9, 1.9], "resolution_m": 1.0, "crs": "EPSG:27700 (British National Grid, ODN heights)",
     "date": "composite 2022; NLP surveys 2016-2022", "license": "Open Government Licence v3.0",
     "attribution": "(c) Environment Agency copyright and/or database right. All rights reserved.", "redistribute": "yes (OGL)",
     "url": "https://environment.data.gov.uk/spatialdata/lidar-composite-digital-terrain-model-dtm-1m/wcs", "access": "track_import",
     "track_import_terrain": "environment_agency", "use": ["elevation", "terrain", "edges_intensity", "scenery_dsm", "far_land"],
     "limits": "1 m grid smooths features shorter than ~2-3 m; not a road survey (no mm detail, no kerb profiles)"},
    {"id": "wallonia_mnt", "provider": "Service public de Wallonie (SPW)", "type": "LiDAR DTM (MNT 2013-2014) 1 m via profile service",
     "coverage": "Wallonia (Belgium)", "countries": ["BE"], "bbox": [49.45, 2.8, 50.85, 6.45], "resolution_m": 1.0, "crs": "EPSG:32631 as served (Belgian heights)",
     "date": "2013-2014", "license": "CC BY 4.0", "attribution": "Service public de Wallonie (SPW)", "redistribute": "yes (attribution)",
     "url": "https://geodata.wallonie.be/id/6029e738-f828-438b-b10a-85e67f77af92", "access": "track_import", "track_import_terrain": "wallonia_mnt",
     "use": ["elevation", "terrain"], "limits": "sampled every 2 m; predates later circuit works; no surface model"},
    {"id": "lombardia_dtm5", "provider": "Regione Lombardia", "type": "DTM 5 m", "coverage": "Lombardy (Italy)", "countries": ["IT"],
     "bbox": [44.6, 8.4, 46.7, 11.5], "resolution_m": 5.0, "crs": "EPSG:32632", "date": "2015 edition", "license": "CC BY 4.0",
     "attribution": "Regione Lombardia", "redistribute": "yes (attribution)",
     "url": "https://www.cartografia.servizirl.it/arcgis2/rest/services/BaseMap/DTM5_RL_img/ImageServer", "access": "track_import",
     "track_import_terrain": "lombardia_dtm5", "use": ["elevation", "terrain"], "limits": "5 m: no road edges, crests smoothed"},
    {"id": "it_mase_lidar", "provider": "Ministero dell'Ambiente (Italy), Piano Straordinario di Telerilevamento", "type": "LiDAR DTM/DSM 1 m",
     "coverage": "parts of Italy", "countries": ["IT"], "resolution_m": 1.0, "crs": "EPSG:32632/32633", "date": "2008-2015", "license": "CC BY 4.0 (stated)",
     "attribution": "MASE - Geoportale Nazionale", "redistribute": "yes (attribution)", "url": "https://gn.mase.gov.it/portale/", "access": "manual",
     "use": ["elevation", "scenery_dsm"], "limits": "download by queued job, not a plain request"},
    {"id": "usgs_3dep", "provider": "U.S. Geological Survey 3D Elevation Program", "type": "DEM 1 m (lidar-derived) and 1/3 arc-second; lidar point clouds (EPT)",
     "coverage": "United States", "countries": ["US", "PR"], "resolution_m": 1.0, "crs": "UTM / NAD83 (varies by project); 3DEPElevation service EPSG:3857",
     "date": "project-dependent (2010s-2020s)", "license": "public domain (U.S. Government work)", "attribution": "U.S. Geological Survey (courtesy)",
     "redistribute": "yes", "url": "https://elevation.nationalmap.gov/arcgis/rest/services/3DEPElevation/ImageServer", "access": "manual",
     "use": ["elevation", "terrain", "scenery_dsm (from point clouds)"],
     "limits": "1 m DEM not everywhere; ImageServer exportImage is automatable (track-import has no USGS source yet: filed as follow-up)"},
    {"id": "nl_ahn", "provider": "Actueel Hoogtebestand Nederland (AHN4/AHN5) via PDOK", "type": "LiDAR DTM/DSM 0.5 m, point clouds",
     "coverage": "Netherlands", "countries": ["NL"], "resolution_m": 0.5, "crs": "EPSG:28992 (RD New, NAP heights)", "date": "AHN4 2020-2022",
     "license": "CC0 1.0", "attribution": "AHN (courtesy)", "redistribute": "yes", "url": "https://service.pdok.nl/rws/ahn/wcs/v1_0", "access": "manual",
     "use": ["elevation", "terrain", "edges", "scenery_dsm"], "limits": "WCS automatable; no track-import source yet"},
    {"id": "fr_ign_rge_alti", "provider": "IGN France (RGE ALTI / LiDAR HD)", "type": "DTM 1 m; LiDAR HD point clouds",
     "coverage": "France", "countries": ["FR"], "resolution_m": 1.0, "crs": "EPSG:2154 (Lambert-93, NGF-IGN69)", "date": "2009-2024 (LiDAR HD ongoing)",
     "license": "Etalab Licence Ouverte 2.0", "attribution": "IGN", "redistribute": "yes (attribution)", "url": "https://geoservices.ign.fr/", "access": "manual",
     "use": ["elevation", "terrain", "scenery_dsm"], "limits": "WMS/WCS (Geoplateforme) automatable; no track-import source yet"},
    {"id": "de_nrw_dgm1", "provider": "Geobasis NRW", "type": "DGM1 1 m, 3D point clouds", "coverage": "North Rhine-Westphalia (Germany)",
     "countries": ["DE"], "bbox": [50.3, 5.85, 52.55, 9.5], "resolution_m": 1.0, "crs": "EPSG:25832", "date": "rolling updates",
     "license": "Datenlizenz Deutschland Zero 2.0", "attribution": "none required (Geobasis NRW, courtesy)", "redistribute": "yes",
     "url": "https://www.opengeodata.nrw.de/produkte/geobasis/hm/", "access": "manual", "use": ["elevation", "terrain"],
     "limits": "tile downloads (XYZ ASCII / GeoTIFF); other German states have their own portals and terms (Bavaria CC BY 4.0, others vary)"},
    {"id": "de_by_dgm1", "provider": "Bayerische Vermessungsverwaltung", "type": "DGM1 1 m", "coverage": "Bavaria (Germany)", "countries": ["DE"],
     "bbox": [47.25, 8.95, 50.6, 13.9], "resolution_m": 1.0, "crs": "EPSG:25832", "date": "rolling", "license": "CC BY 4.0",
     "attribution": "Bayerische Vermessungsverwaltung - www.geodaten.bayern.de", "redistribute": "yes (attribution)",
     "url": "https://geodaten.bayern.de/opengeodata/", "access": "manual", "use": ["elevation", "terrain"], "limits": "tile downloads"},
    {"id": "es_cnig_mdt", "provider": "CNIG / IGN Spain (PNOA LiDAR)", "type": "MDT 2 m / 5 m, LiDAR point clouds", "coverage": "Spain", "countries": ["ES"],
     "resolution_m": 2.0, "crs": "EPSG:25829-31", "date": "PNOA cover 2 (2015-2021)", "license": "CC BY 4.0", "attribution": "(c) Instituto Geografico Nacional",
     "redistribute": "yes (attribution)", "url": "https://centrodedescargas.cnig.es/", "access": "manual", "use": ["elevation", "terrain"],
     "limits": "download centre per sheet"},
    {"id": "ch_swissalti3d", "provider": "swisstopo", "type": "swissALTI3D DTM 0.5 m / 2 m; swissSURFACE3D", "coverage": "Switzerland",
     "countries": ["CH"], "resolution_m": 0.5, "crs": "EPSG:2056", "date": "2019-2024", "license": "free use (Open Government Data, attribution)",
     "attribution": "(c) swisstopo", "redistribute": "yes (attribution)", "url": "https://www.swisstopo.admin.ch/en/height-model-swissalti3d",
     "access": "manual", "use": ["elevation", "terrain", "scenery_dsm"], "limits": "STAC API automatable"},
    {"id": "at_ogd_als", "provider": "Austrian states (data.gv.at ALS DTM)", "type": "DTM 1 m / 10 m", "coverage": "Austria", "countries": ["AT"],
     "resolution_m": 1.0, "crs": "EPSG:31287 / state grids", "date": "varies", "license": "CC BY 4.0 (most states)",
     "attribution": "per state (e.g. Land Steiermark)", "redistribute": "yes (attribution), check the state's terms", "url": "https://www.data.gv.at/",
     "access": "manual", "use": ["elevation", "terrain"], "limits": "per-state portals"},
    {"id": "dk_dhm", "provider": "Klimadatastyrelsen (Danmarks Hoejdemodel)", "type": "DHM terrain 0.4 m", "coverage": "Denmark", "countries": ["DK"],
     "resolution_m": 0.4, "crs": "EPSG:25832", "date": "2014-2018+", "license": "free data (Dataforsyningen terms, attribution)",
     "attribution": "Klimadatastyrelsen", "redistribute": "yes (attribution); needs a free account", "url": "https://dataforsyningen.dk/", "access": "manual",
     "use": ["elevation", "terrain"], "limits": "account and token required"},
    {"id": "fi_nls", "provider": "National Land Survey of Finland", "type": "elevation model 2 m, laser scanning", "coverage": "Finland", "countries": ["FI"],
     "resolution_m": 2.0, "crs": "EPSG:3067", "date": "2008-2020+", "license": "CC BY 4.0", "attribution": "National Land Survey of Finland",
     "redistribute": "yes (attribution)", "url": "https://www.maanmittauslaitos.fi/en/e-services/open-data-file-download-service", "access": "manual",
     "use": ["elevation", "terrain"], "limits": "API key (free)"},
    {"id": "no_kartverket", "provider": "Kartverket (hoydedata.no)", "type": "DTM 1 m (national laser scanning)", "coverage": "Norway", "countries": ["NO"],
     "resolution_m": 1.0, "crs": "EPSG:25833", "date": "2016-2022", "license": "CC BY 4.0", "attribution": "(c) Kartverket", "redistribute": "yes (attribution)",
     "url": "https://hoydedata.no/", "access": "manual", "use": ["elevation", "terrain"], "limits": "WCS/export service"},
    {"id": "jp_gsi_dem5", "provider": "Geospatial Information Authority of Japan", "type": "DEM 5 m (laser) / 10 m", "coverage": "Japan", "countries": ["JP"],
     "resolution_m": 5.0, "crs": "JGD2011", "date": "varies", "license": "GSI terms (compatible with CC BY 4.0)", "attribution": "Geospatial Information Authority of Japan",
     "redistribute": "yes (attribution)", "url": "https://maps.gsi.go.jp/development/ichiran.html", "access": "manual", "use": ["elevation", "terrain"],
     "limits": "elevation tiles automatable"},
    {"id": "au_elvis", "provider": "Geoscience Australia / ICSM ELVIS", "type": "LiDAR DEM 1 m / 5 m", "coverage": "Australia (populated areas)", "countries": ["AU"],
     "resolution_m": 1.0, "crs": "GDA2020 MGA zones", "date": "varies", "license": "CC BY 4.0", "attribution": "(c) Commonwealth of Australia / state", "redistribute": "yes (attribution)",
     "url": "https://elevation.fsdf.org.au/", "access": "manual", "use": ["elevation", "terrain"], "limits": "order queue"},
    {"id": "opentopography", "provider": "OpenTopography", "type": "global DEMs (SRTM, ALOS, Copernicus) and many lidar collections",
     "coverage": "global (collections vary)", "countries": "*", "resolution_m": 30, "crs": "varies", "date": "varies",
     "license": "per dataset", "attribution": "per dataset", "redistribute": "per dataset", "url": "https://portal.opentopography.org/apidocs/", "access": "manual",
     "use": ["elevation", "far_terrain"], "limits": "free API key required"},
    {"id": "sentinel2", "provider": "ESA Copernicus Sentinel-2", "type": "imagery 10 m", "coverage": "global land", "countries": "*", "resolution_m": 10,
     "crs": "UTM", "date": "2015-present", "license": "Copernicus Sentinel data terms: free, full and open (attribution)",
     "attribution": "Contains modified Copernicus Sentinel data [year]", "redistribute": "yes (attribution)", "url": "https://dataspace.copernicus.eu/",
     "access": "manual", "use": ["land_cover_reference"], "limits": "10 m: land cover colours, not track detail"},
    {"id": "usgs_naip", "provider": "USDA NAIP (via USGS)", "type": "aerial imagery 0.6-1 m", "coverage": "United States", "countries": ["US"],
     "resolution_m": 0.6, "crs": "UTM NAD83", "date": "2-3 year cycle", "license": "public domain", "attribution": "USDA FSA", "redistribute": "yes",
     "url": "https://naip-usdaonline.hub.arcgis.com/", "access": "manual", "use": ["reference_images", "edges"], "limits": ""},
    {"id": "nl_pdok_luchtfoto", "provider": "PDOK Luchtfoto (Beeldmateriaal Nederland)", "type": "aerial imagery 0.08-0.25 m", "coverage": "Netherlands",
     "countries": ["NL"], "resolution_m": 0.25, "crs": "EPSG:28992", "date": "yearly", "license": "CC BY 4.0", "attribution": "Beeldmateriaal Nederland",
     "redistribute": "yes (attribution)", "url": "https://service.pdok.nl/hwh/luchtfotorgb/wms/v1_0", "access": "manual", "use": ["reference_images", "edges"],
     "limits": ""},
    {"id": "fr_ign_ortho", "provider": "IGN France BD ORTHO", "type": "aerial imagery 0.2 m", "coverage": "France", "countries": ["FR"], "resolution_m": 0.2,
     "crs": "EPSG:2154", "date": "3-year cycle", "license": "Etalab Licence Ouverte 2.0", "attribution": "IGN", "redistribute": "yes (attribution)",
     "url": "https://geoservices.ign.fr/bdortho", "access": "manual", "use": ["reference_images", "edges"], "limits": ""},
    {"id": "esri_world_imagery", "provider": "Esri World Imagery", "type": "aerial imagery", "coverage": "global", "countries": "*", "resolution_m": 0.3,
     "license": "Esri terms of use: viewing only", "attribution": "Esri, Maxar, Earthstar Geographics", "redistribute": "NO: publicly viewable, not licensed for derived datasets",
     "url": "https://www.arcgis.com/home/item.html?id=10df2279f9684e4a9f6a7f08febac2a9", "access": "reference",
     "use": [], "limits": "do not trace or ship: an example of accessible but not redistributable"},
    {"id": "sim_assets", "provider": "commercial racing simulators (iRacing, ACC, LMU, rFactor 2, ...)", "type": "laser-scanned track models",
     "coverage": "their circuits", "countries": "*", "license": "proprietary EULAs", "redistribute": "NO: never extract, convert or ship",
     "access": "reference", "use": [], "limits": "excluded by policy"},
    {"id": "polyhaven_ambientcg", "provider": "Poly Haven, ambientCG", "type": "PBR textures and models", "coverage": "n/a", "countries": "*",
     "license": "CC0 1.0", "attribution": "none required", "redistribute": "yes", "url": "https://polyhaven.com/", "access": "manual",
     "use": ["materials"], "limits": "data/textures/manifest.toml and `drive textures fetch` (ask first) already handle CC0 texture sets for the sim"},
    {"id": "sketchfab_cc", "provider": "Sketchfab (CC-licensed downloads)", "type": "3D track models", "coverage": "varies", "countries": "*",
     "license": "per model (CC BY, CC BY-SA, CC BY-NC...)", "attribution": "per model", "redistribute": "per model; NC licences forbid only commercial use; many 'track' uploads are rips from commercial games and must not be used",
     "url": "https://sketchfab.com/", "access": "manual", "use": ["import"], "limits": "needs an account; check provenance of every model"},
]
GLOBAL = [OSM, NOMINATIM, WIKIDATA, COMMONS, COPERNICUS]


def for_location(lat, lon, country):
    """Entries covering a point: country match or bbox, best resolution
    first, then the global ones."""
    out = []
    for s in SOURCES:
        cs = s.get("countries")
        inside = cs == "*" or (country and country.upper() in cs)
        if s.get("bbox"):
            b = s["bbox"]
            inside = inside and (b[0] <= lat <= b[2] and b[1] <= lon <= b[3]) if country else (b[0] <= lat <= b[2] and b[1] <= lon <= b[3])
        if inside:
            out.append(s)
    order = {"track_import": 0, "tgen": 1, "manual": 2, "reference": 3}
    out.sort(key=lambda s: (order.get(s["access"], 9), 0 if "elevation" in s.get("use", []) else 1, s.get("resolution_m") or 999))
    return out + GLOBAL
