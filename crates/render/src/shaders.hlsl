// apex-sim shaders. Compiled to DXIL (shader model 6.0) when apex-render is
// built, by the pinned DXC (build.rs, dxc.toml), once for each MSAA sample count,
// with MSAA_SAMPLES defined to it.
//
// Positions arrive camera-relative (the CPU subtracts the camera position in
// double precision), so world-space distances here are distances from the eye.
//
// Frame: the scene is lit in HDR (radiance, see sky.rs for the units) into
// a multisampled RGBA16F target whose alpha holds the share of each sample's
// colour that is sky light (what ambient occlusion may take away), or on a
// lamp minus the share that is lamp light (tone mapped with its hue held),
// and on wet ground how smooth it is as well (`scene_alpha`). Then
// screen-space AO from the depth buffer, screen-space reflections on the
// wet ground, and a composite pass that applies them, tone maps every
// sample and averages them into the back buffer. The HUD is drawn after
// that, untouched by exposure or tone mapping.
//
// The sky (sky.rs, atmosphere.rs): the clear sky is a table of radiance over
// the hemisphere, by azimuth from the sun and elevation; clouds are a noise
// map on a layer 1.5 km up, shaded per pixel by the same model as the CPU's
// (`Clouds`), which also casts their shadows; between the eye and every
// surface the haze dims it (the atmosphere's transmittance, worked out
// here) and adds its own light (a table by direction and distance).
//
// Track surfaces get procedural detail (texture.rs): texture arrays mapped
// from above in world coordinates (camera.xy is the camera's position
// modulo 1000 m, and every tile divides 200 m, so the patterns stay put as
// it wraps), the rubber of the track map (looked up by the vertex's track
// coordinates) and, for the terrain, the ground map. Skid marks are decals
// blended over the surface after the opaque geometry.
//
// Effects (effects.rs, particles.rs): water on the ground (darker, glossier,
// puddles with rain rings in them), then, after every view's opaque scene
// and sky, see-through things over it with the depth read-only: fence
// fabric, spoke blur discs, particles (lit per particle, softened where
// they meet the scene's depth) and rain streaks. Mirror glass shows the
// mirrors' images, drawn before the views from the camera's reflection.
// Drops on the visor are drawn over the composite.

#ifndef MSAA_SAMPLES
#define MSAA_SAMPLES 1
#endif

cbuffer Draw : register(b0)
{
    row_major float4x4 view_proj; // camera-relative world -> clip
    row_major float4x4 world;     // object -> camera-relative world; full-screen passes: clip -> camera-relative world
    float4 base;                  // material: albedo (linear RGB), w: roughness; full-screen passes: viewport x, y, width, height [px]
    float4 emissive;              // material: emitted radiance (linear RGB), w: metallic
    float4 normal_scale;          // xyz: 1 / scale^2 (normals: inverse transpose), w: clearcoat
    float4 camera;                // xy: camera world xy mod 1000 m, z: camera height, w: 1 = paved ground
    float4 surface;               // x: the material's detail (`Detail` in lib.rs)
};

// Per frame, shared by every draw and view: the sun, its shadow map
// cascades (`shadow.rs`) and the sky's light (`sky.rs`).
cbuffer Frame : register(b1)
{
    row_major float4x4 shadow_proj[3]; // camera-relative world -> shadow clip (reverse-Z)
    float4 shadow_params[3];           // x: texel [m], y: depth per metre, z: 1 / map size, w: casters' reach up the sun [m] (the car's cascade)
    float4 flags;                      // x: 1 = shadows on, y: 1 = AO on, z: environment's last mip, w: exposure
    float4 sun_dir;                    // xyz: unit vector towards the sun
    float4 sun_light;                  // rgb: the sun's irradiance at normal incidence
    float4 sun_disc;                   // rgb: radiance of the disc, w: cos of its angular radius
    float4 sh[9];                      // sky irradiance / pi, order-2 spherical harmonics (rgb)
    float4 tiles[2];                   // 1 / tile size [1/m]: asphalt, concrete, grass, soil; gravel
    float4 detail_params;              // x: 1 / macro noise tile [1/m], y: 1 = ground map, z: 1 = track map, w: the ground layers' gradient scale
    float4 layer_mean[5];              // per layer: mean linear albedo (rgb), roughness (a)
    float4 track_params;               // x: 1 / lap length, y: 1 / map width, z: map half width [m]
    float4 ground_params;              // xy: camera xy minus the ground map's origin [m], zw: 1 / its extent [1/m]
    // The atmosphere (`Atmosphere::optical_depth`) and its tables.
    float4 ap_rayleigh;                // rgb: air's extinction at the eye [1/m], w: 1 / its scale height [1/m]
    float4 ap_mie;                     // rgb: the haze's extinction at the eye [1/m], w: 1 / its scale height [1/m]
    float4 sun_flat;                   // xy: the sun's horizontal direction (unit), z: 1 = clouds, w: the aerial table's range [m]
    float4 lut_sizes;                  // xy: the sky table's size, z: the aerial table's (each side) [texels], w: the cloud map's
    // The clouds (`Clouds`).
    float4 cloud_params;               // x: altitude [m], y: 1 / the map's period [1/m], z: threshold, w: softness
    float4 cloud_shape;                // x: optical depth of a full cloud, y: steepest slant, z: detail scale, w: detail amount
    float4 cloud_where;                // xy: camera world xy from the map's corner, modulo its period [m], z: camera world z [m], w: distance where they start to fade [m]
    float4 cloud_sun;                  // rgb: the sun's irradiance at the layer, w: distance where they are gone [m]
    float4 cloud_ambient;              // rgb: the clear sky's irradiance / pi at the layer, w: how far towards the sun a cloud looks for shade [m]
    // The weather and the camera's motion (effects.rs).
    float4 weather;                    // x: wetness, y: rain, z: time [s] (mod 1000), w: 1 = looking through a visor
    float4 motion;                     // xyz: the camera's velocity [m/s], w: its speed [m/s]
    float4 rain_box;                   // xyz: the rain's offset in its box [m], w: the box's side [m]
    float4 visor;                      // x: drops on the visor this frame (`visor_cells`)
    float4 grade;                      // x: contrast, y: saturation (`Grade`)
};

Texture2DArray<float> shadow_map : register(t0);
TextureCube<float4> env_map : register(t1); // the sky, mip k prefiltered for roughness k / last mip
#if MSAA_SAMPLES > 1
Texture2DMS<float4> hdr_tex : register(t2);
Texture2DMS<float> depth_tex : register(t3);
#define LOAD_HDR(p, s) hdr_tex.Load(p, s)
#define LOAD_DEPTH(p) depth_tex.Load(p, 0)
#else
Texture2D<float4> hdr_tex : register(t2);
Texture2D<float> depth_tex : register(t3);
#define LOAD_HDR(p, s) hdr_tex.Load(int3(p, 0))
#define LOAD_DEPTH(p) depth_tex.Load(int3(p, 0))
#endif
Texture2D<float2> ao_tex : register(t4); // x: ambient occlusion, y: view depth [m]
Texture2DArray<float4> albedo_tex : register(t5); // per layer: sRGB albedo, roughness (BC3)
Texture2DArray<float4> detail_tex : register(t6); // per layer: normal xy, paint, cavity; layer 4: macro noise
Texture2D<float> track_tex : register(t7);        // rubber: x along the lap, y across
Texture2D<float4> ground_tex : register(t8);      // lower half: normal xy, exposure, sky visibility; upper half: cover (sand, marram, scrub, paved)
Texture2D<float4> sky_view_tex : register(t9);    // clear sky radiance: x azimuth from the sun, y sqrt(elevation / 90 deg)
Texture3D<float4> aerial_tex : register(t10);     // haze light: azimuth from the sun, elevation, sqrt(distance / range)
Texture2D<float> cloud_tex : register(t11);       // the cloud map's noise, repeating
Texture2D<float4> mirror_tex : register(t12);     // the mirrors' images, one above the other
Texture2D<float> ao_depth_tex : register(t13);    // depth at half resolution (each 2x2 block's top left), for the AO and the reflections
Texture2D<float4> ssr_tex : register(t14);        // screen-space reflections, half resolution's columns and half its rows: what they change (rgb), view depth (a; < 0: none)
Texture2D<float4> ssr_raw_tex : register(t15);    // the same as marched, before the streaks and the last frame's (`ps_ssr_streak`)
Texture2D<float4> ssr_b_tex : register(t16);      // as `ssr_tex`: the frames take turns writing the one and reading the other (`ssr_frame`)
Texture2DArray<float4> mesh_color_tex : register(t17);  // textured meshes (`MeshTextures`): sRGB base colour, alpha
Texture2DArray<float4> mesh_orm_tex : register(t18);    // occlusion, roughness, metalness
Texture2DArray<float2> mesh_normal_tex : register(t19); // tangent-space normal x, y (+y up the image)
StructuredBuffer<float4> visor_cells : register(t20); // the visor's drops this frame (`effects::visor_drops`): centre [cells], radius [cells], age
SamplerComparisonState shadow_sampler : register(s0);
SamplerState linear_clamp : register(s1);
SamplerState aniso_wrap : register(s2);
SamplerState ground_wrap : register(s3); // anisotropic, at most 8x: grass, soil, macro noise

static const float PI = 3.14159265;
// Car paint's lacquer: a smooth dielectric layer over the base.
static const float CLEARCOAT_ROUGHNESS = 0.08;
// Radius of the ground [m] (atmosphere.rs).
static const float EARTH_RADIUS = 6360000.0;
// Largest shaded value: GGX at roughness 0.03 lit by the sun peaks past
// half-float range, which would store infinity and tone map to NaN.
static const float MAX_RADIANCE = 60000.0;

// Detail kinds (`Detail` in lib.rs).
static const uint DETAIL_NONE = 0;
static const uint DETAIL_ASPHALT = 1;
static const uint DETAIL_LINE = 2;
static const uint DETAIL_KERB = 3;
static const uint DETAIL_GRASS = 4;
static const uint DETAIL_TERRAIN = 5;
static const uint DETAIL_FOLIAGE = 6;
static const uint DETAIL_FENCE = 7;
static const uint DETAIL_SPOKES = 8;
static const uint DETAIL_MIRROR = 9;
static const uint DETAIL_CARBON = 10;
static const uint DETAIL_GLASS = 11;
static const uint DETAIL_BRUSHED = 12;
static const uint DETAIL_TURNED = 13;
static const uint DETAIL_LEAVES = 14;
static const uint DETAIL_TEXTURED = 15;
static const uint DETAIL_GRAVEL = 16;
// A set of detail kinds: a bit per kind.
#define KIND(k) (1u << (k))
// The kinds each lit entry point (`ps_lit_*`, one per draw group: `Lit`
// in d3d12.rs) shades. Split for FXC, which took 1.75 s to compile one
// entry point for all of them (APE-146, APE-156); kept with DXC because
// each holds only its own group's paths, specialised, and runs faster
// than one for every kind (scene pass 4 % less, APE-407). The grass's
// also takes the kinds with no lit shading of their own, which the one
// entry point shaded as grass.
static const uint LIT_PLAIN = KIND(DETAIL_NONE);
static const uint LIT_CAR = KIND(DETAIL_NONE) | KIND(DETAIL_MIRROR) | KIND(DETAIL_CARBON) | KIND(DETAIL_BRUSHED) | KIND(DETAIL_TURNED) | KIND(DETAIL_TEXTURED);
static const uint LIT_SCENERY = KIND(DETAIL_NONE) | KIND(DETAIL_FOLIAGE);
static const uint LIT_TRACK = KIND(DETAIL_ASPHALT) | KIND(DETAIL_LINE) | KIND(DETAIL_KERB) | KIND(DETAIL_GRAVEL);
static const uint LIT_TERRAIN = KIND(DETAIL_TERRAIN);
static const uint LIT_GRASS = KIND(DETAIL_GRASS) | KIND(DETAIL_FENCE) | KIND(DETAIL_SPOKES) | KIND(DETAIL_GLASS) | KIND(DETAIL_LEAVES);
// Mirrors (effects.rs): images drawn at most, and the glass's reflectance.
static const float MAX_MIRRORS = 3.0;
static const float MIRROR_REFLECTANCE = 0.85;
// Texture array layers (`Layer` in texture.rs).
static const uint LAYER_ASPHALT = 0;
static const uint LAYER_CONCRETE = 1;
static const uint LAYER_GRASS = 2;
static const uint LAYER_SOIL = 3;
static const uint LAYER_GRAVEL = 4;
static const uint LAYER_MACRO = 5;

// 1 / layer `layer`'s tile [1/m].
float tile_inv(uint layer)
{
    return tiles[layer / 4][layer % 4];
}

struct VSIn
{
    float3 pos : POSITION;
    float3 nrm : NORMAL;
};

struct PSIn
{
    float4 pos : SV_Position;
    float3 wpos : TEXCOORD0;
    float3 nrm : TEXCOORD1;
    float3 col : TEXCOORD2;
    float2 uv : TEXCOORD3;
};

// Boxes and the ground quad: no vertex colour.
PSIn vs_main(VSIn i)
{
    PSIn o;
    float4 w = mul(world, float4(i.pos, 1.0));
    o.wpos = w.xyz;
    o.pos = mul(view_proj, w);
    o.nrm = mul((float3x3)world, i.nrm * normal_scale.xyz);
    o.col = float3(1.0, 1.0, 1.0);
    o.uv = float2(0.0, 0.0);
    return o;
}

// Static and dynamic meshes carry a colour per vertex (white unless set),
// which multiplies the material's, and texture coordinates (track
// surfaces: their track coordinates).
struct VSColoredIn
{
    float3 pos : POSITION;
    float3 nrm : NORMAL;
    float3 col : COLOR;
    float2 uv : TEXCOORD;
};

PSIn vs_colored(VSColoredIn i)
{
    PSIn o;
    float4 w = mul(world, float4(i.pos, 1.0));
    o.wpos = w.xyz;
    o.pos = mul(view_proj, w);
    o.nrm = mul((float3x3)world, i.nrm * normal_scale.xyz);
    o.col = i.col;
    o.uv = i.uv;
    return o;
}

// Shadow pass: depth only, from the sun. One shader for boxes and meshes
// (both layouts start with the position).
float4 vs_shadow(float3 pos : POSITION) : SV_Position
{
    return mul(view_proj, mul(world, float4(pos, 1.0)));
}

// Sun visibility of one cascade, 0 (shadowed) .. 1 (lit): the 3x3 bilinear
// PCF taps one texel apart (a 4x4 texel footprint), in 4 taps. Per axis the
// nine weigh the four texels from the one left of the point by 1 - f, 1, 1
// and f (f the point's fraction between texel centres): a bilinear tap
// between the first two at 1 / (2 - f) past the first, weighted 2 - f, and
// one between the last two at f / (1 + f), weighted 1 + f, are the same
// filter (APE-135: 0.035 ms less in the scene pass on triple screens; the
// lookup is ~0.14 ms of it). The receiver is pushed out along its
// normal by 1.5 texels and towards the sun by a texel's depth, which (with the
// pass drawing back faces, see `create_shadow_pso`) keeps acne off smooth
// surfaces near the terminator without lifting contact shadows.
// Only casters at least `beyond` [m] nearer the sun than the point count
// (APE-141: the car's receivers looking in the track's cascade).
float cascade_visibility(uint k, float3 wpos, float3 n, float beyond, out bool inside)
{
    float texel = shadow_params[k].x;
    float3 p = wpos + n * (1.5 * texel);
    float4 c = mul(shadow_proj[k], float4(p, 1.0));
    float2 uv = float2(0.5 + 0.5 * c.x, 0.5 - 0.5 * c.y);
    // A margin of the filter's width, so no tap reads past the edge.
    float edge = 3.0 * shadow_params[k].z;
    inside = all(uv > edge) && all(uv < 1.0 - edge) && c.z > 0.0 && c.z < 1.0;
    if (!inside)
        return 1.0;
    float ref = c.z + shadow_params[k].y * (texel + beyond);
    // Texel units, texel centres at whole numbers.
    float inv_size = shadow_params[k].z;
    float2 t = uv / inv_size - 0.5;
    float2 b = floor(t);
    float2 f = t - b;
    float2 wa = 2.0 - f;
    float2 wb = 1.0 + f;
    float2 pa = (b - 0.5 + 1.0 / wa) * inv_size;
    float2 pb = (b + 1.5 + f / wb) * inv_size;
    float s = wa.x * wa.y * shadow_map.SampleCmpLevelZero(shadow_sampler, float3(pa.x, pa.y, k), ref)
            + wb.x * wa.y * shadow_map.SampleCmpLevelZero(shadow_sampler, float3(pb.x, pa.y, k), ref)
            + wa.x * wb.y * shadow_map.SampleCmpLevelZero(shadow_sampler, float3(pa.x, pb.y, k), ref)
            + wb.x * wb.y * shadow_map.SampleCmpLevelZero(shadow_sampler, float3(pb.x, pb.y, k), ref);
    return s / 9.0;
}

// How far into the last 20 % of cascade k a point is, across the sun or
// along it: 0 inside it, 1 at the edge.
float cascade_fade(uint k, float3 wpos)
{
    float4 c = mul(shadow_proj[k], float4(wpos, 1.0));
    return saturate((max(max(abs(c.x), abs(c.y)), abs(2.0 * c.z - 1.0)) - 0.8) / 0.2);
}

// Sun visibility at a camera-relative point with (unit) normal n: the
// finest cascade that holds it, blended into the next over its last 20 %;
// the outer one fades out to lit.
float sun_visibility(float3 wpos, float3 n)
{
    if (flags.x < 0.5)
        return 1.0;
    bool inside;
    float v = cascade_visibility(0, wpos, n, 0.0, inside);
    if (inside)
    {
        // The car's cascade holds what is near it up the sun; anything
        // further (a tree on the line to a low sun) is in the track's
        // alone (APE-141), filtered the same.
        bool track;
        float far_v = cascade_visibility(1, wpos, n, shadow_params[0].w, track);
        return min(v, track ? far_v : 1.0);
    }
    v = cascade_visibility(1, wpos, n, 0.0, inside);
    if (inside)
    {
        float fade = cascade_fade(1, wpos);
        [branch] if (fade > 0.0)
        {
            bool outer;
            float far_v = cascade_visibility(2, wpos, n, 0.0, outer);
            v = lerp(v, outer ? far_v : 1.0, fade);
        }
        return v;
    }
    v = cascade_visibility(2, wpos, n, 0.0, inside);
    if (!inside)
        return 1.0;
    return lerp(v, 1.0, cascade_fade(2, wpos));
}

float luminance(float3 c)
{
    return dot(c, float3(0.2126, 0.7152, 0.0722));
}

// Two independent uniform numbers in 0 .. 1 for p (PCG hashes).
uint pcg(uint v)
{
    uint state = v * 747796405u + 2891336453u;
    uint word = ((state >> ((state >> 28u) + 4u)) ^ state) * 277803737u;
    return (word >> 22u) ^ word;
}

float2 hash2(uint2 p)
{
    uint a = pcg(p.x + pcg(p.y));
    uint b = pcg(a ^ 0x9e3779b9u);
    return float2(a >> 8, b >> 8) * (1.0 / 16777216.0);
}

// ---------------------------------------------------------------------------
// Light from the sky and the sun.

// Sky irradiance / pi on a surface with unit normal n: what a white
// Lambertian surface reflects of the sky.
float3 sky_diffuse(float3 n)
{
    float3 c = sh[0].rgb * 0.282095
             + sh[1].rgb * (0.488603 * n.y)
             + sh[2].rgb * (0.488603 * n.z)
             + sh[3].rgb * (0.488603 * n.x)
             + sh[4].rgb * (1.092548 * n.x * n.y)
             + sh[5].rgb * (1.092548 * n.y * n.z)
             + sh[6].rgb * (0.315392 * (3.0 * n.z * n.z - 1.0))
             + sh[7].rgb * (1.092548 * n.x * n.z)
             + sh[8].rgb * (0.546274 * (n.x * n.x - n.y * n.y));
    return max(c, 0.0);
}

// The sky seen along `dir` through a GGX lobe of `roughness`.
float3 sky_specular(float3 dir, float roughness)
{
    return env_map.SampleLevel(linear_clamp, dir, roughness * flags.z).rgb;
}

// ---------------------------------------------------------------------------
// The atmosphere and the clouds (atmosphere.rs, sky.rs: the same formulas).

// Optical depth of a straight path `distance` [m] long that rises `rise` [m]
// from the eye, through air and haze thinning exponentially with height.
float3 optical_depth(float distance, float rise)
{
    float2 x = rise * float2(ap_rayleigh.w, ap_mie.w);
    float2 f = select(abs(x) < 1e-4, 1.0 - 0.5 * x, (1.0 - exp(-x)) / x);
    return distance * (ap_rayleigh.rgb * f.x + ap_mie.rgb * f.y);
}

// Angle between the horizontal parts of `d` and the sun, over pi.
float sun_azimuth(float3 d)
{
    float l = length(d.xy);
    return l > 1e-6 ? acos(clamp(dot(d.xy / l, sun_flat.xy), -1.0, 1.0)) / PI : 0.0;
}

// The clear sky's radiance along unit `d` (below the horizon: at it).
float3 clear_sky(float3 d)
{
    float2 uv = float2(sun_azimuth(d), sqrt(asin(saturate(d.z)) / (0.5 * PI)));
    uv = (uv * (lut_sizes.xy - 1.0) + 0.5) / lut_sizes.xy;
    return sky_view_tex.SampleLevel(linear_clamp, uv, 0).rgb;
}

// Light the haze scatters towards the eye from a point `distance` along
// unit `d`.
float3 inscatter(float3 d, float distance)
{
    float s = clamp(d.z, -1.0, 1.0);
    float3 uvw = float3(sun_azimuth(d), 0.5 + 0.5 * sign(s) * sqrt(abs(s)), sqrt(saturate(distance / sun_flat.w)));
    uvw = (uvw * (lut_sizes.z - 1.0) + 0.5) / lut_sizes.z;
    return aerial_tex.SampleLevel(linear_clamp, uvw, 0).rgb;
}

// A surface's radiance `c` as the eye sees it from camera-relative `wpos`:
// dimmed by the air between and with the haze's light added.
float3 aerial(float3 c, float3 wpos, out float3 transmittance)
{
    float distance = length(wpos);
    transmittance = exp(-optical_depth(distance, wpos.z));
    return c * transmittance + inscatter(wpos / max(distance, 1e-6), distance);
}

// Cloud density at `p` [m from the map's corner] on the layer, 0 .. 1, the
// map filtered over the footprint p moves by per pixel (dx, dy).
float cloud_density(float2 p, float2 dx, float2 dy)
{
    if (sun_flat.z < 0.5)
        return 0.0;
    float k = cloud_params.y;
    float base = cloud_tex.SampleGrad(aniso_wrap, p * k, dx * k, dy * k);
    float kd = k * cloud_shape.z;
    float detail = cloud_tex.SampleGrad(aniso_wrap, p * kd + float2(0.37, 0.71), dx * kd, dy * kd);
    return smoothstep(cloud_params.z, cloud_params.z + cloud_params.w, base + cloud_shape.w * (detail - 0.5));
}

// Share of the sun's direct light reaching camera-relative `wpos` through
// the clouds.
float cloud_shadow(float3 wpos)
{
    if (sun_flat.z < 0.5 || sun_dir.z <= 0.0)
        return 1.0;
    float k = (cloud_params.x - (wpos.z + cloud_where.z)) / max(sun_dir.z, 0.05);
    float2 p = wpos.xy + cloud_where.xy + sun_dir.xy * k;
    float slant = min(1.0 / max(sun_dir.z, 1e-3), cloud_shape.y);
    return exp(-cloud_density(p, 0.0, 0.0) * cloud_shape.x * slant);
}

// Distance from the eye along zenith cosine `mu` to the cloud layer [m].
float layer_distance(float mu)
{
    float c = cloud_params.x * (2.0 * EARTH_RADIUS + cloud_params.x);
    float rm = EARTH_RADIUS * max(mu, 0.0);
    return c / (rm + sqrt(rm * rm + c));
}

// Radiance of a cloud of optical depth `tau` seen along `dir` from below,
// `shading` the density of cloud on its sun side (`Clouds::light`).
float3 cloud_light(float tau, float shading, float3 dir)
{
    float cos_sun = dot(dir, sun_dir.xyz);
    float base = 0.1 + 0.5 * exp(-0.15 * tau);
    float side = 0.25 + 0.65 * (0.5 - 0.5 * cos_sun);
    float low = (1.0 - dir.z) * (1.0 - dir.z);
    float shade = 0.45 + 0.55 * exp(-1.5 * shading);
    const float g = 0.7;
    float forward = (1.0 - g * g) / pow(max(1.0 + g * g - 2.0 * g * cos_sun, 1e-6), 1.5);
    float silver = 0.08 * forward * exp(-0.3 * tau);
    float k = (base + (side - base) * low) * shade + silver;
    return cloud_sun.rgb / PI * k + cloud_ambient.rgb * 0.7;
}

// The sky along unit `dir` (upwards) with the cloud in front of `clear`
// (`Clouds::shade`); `p` is where the ray meets the layer and (dx, dy) its
// change per pixel. `through`: the share of what is behind that gets
// through (the sun's disc).
float3 shade_clouds(float3 clear, float3 dir, float t, float2 p, float2 dx, float2 dy, out float through)
{
    through = 1.0;
    if (sun_flat.z < 0.5 || dir.z <= 0.0)
        return clear;
    float tau = cloud_density(p, dx, dy) * cloud_shape.x;
    float alpha = (1.0 - exp(-tau * min(1.0 / dir.z, cloud_shape.y))) * (1.0 - smoothstep(cloud_where.w, cloud_sun.w, t));
    float shading = cloud_density(p + sun_flat.xy * cloud_ambient.w, dx, dy);
    float3 tr = exp(-optical_depth(t, cloud_params.x));
    through = 1.0 - alpha;
    return clear * (1.0 - alpha * tr) + alpha * tr * cloud_light(tau, shading, dir);
}

// Directional albedo of a GGX surface lit by uniform light (scale and bias
// on F0), Karis' fit of the split-sum lookup table.
float2 env_brdf(float roughness, float ndv)
{
    const float4 c0 = float4(-1.0, -0.0275, -0.572, 0.022);
    const float4 c1 = float4(1.0, 0.0425, 1.04, -0.04);
    float4 r = roughness * c0 + c1;
    float a004 = min(r.x * r.x, exp2(-9.28 * ndv)) * r.x + r.y;
    return float2(-1.04, 1.04) * a004 + r.zw;
}

float ggx_d(float ndh, float a)
{
    float a2 = a * a;
    float d = ndh * ndh * (a2 - 1.0) + 1.0;
    return a2 / (PI * d * d);
}

// Height-correlated Smith visibility (G / (4 N.L N.V)).
float smith_v(float ndv, float ndl, float a)
{
    float a2 = a * a;
    float gv = ndl * sqrt(ndv * ndv * (1.0 - a2) + a2);
    float gl = ndv * sqrt(ndl * ndl * (1.0 - a2) + a2);
    return 0.5 / max(gv + gl, 1e-5);
}

float3 fresnel(float3 f0, float c)
{
    float k = pow(1.0 - saturate(c), 5.0);
    return f0 + (1.0 - f0) * k;
}

// Metallic-roughness PBR, lit by the sun (GGX, height-correlated Smith,
// Schlick Fresnel; Lambert diffuse taking what the specular does not
// reflect) and by the sky (irradiance harmonics for diffuse, the
// prefiltered environment for specular), with an optional clearcoat. Then
// the haze. `ng` is the geometry's normal (shadows, horizon), `ns` the
// shading normal (detail normals; the same without), `occlusion` how much
// of the sky light reaches the point (cavities, hollows). Returns the
// radiance and, in w, the share of it that is sky light (for ambient
// occlusion), or for a lamp (`emitted`), minus the share that is its own
// light.
float4 shade_detailed(float3 albedo, float roughness, float metallic, float clearcoat, float3 emitted, float3 wpos, float3 ng, float3 ns, float occlusion)
{
    float distance = length(wpos);
    float3 v = -wpos / max(distance, 1e-6);
    float3 l = sun_dir.xyz;
    // The shadow scales only the sun's light; a detail normal cannot light
    // a face the geometry turns from the sun.
    float facing = dot(ng, l) > 0.0 ? 1.0 : 0.0;
    float sun = (facing > 0.0 ? sun_visibility(wpos, ng) : 1.0) * cloud_shadow(wpos);
    // A smooth normal turned away from the eye (along a silhouette) is
    // bent back to face it for the specular, or the reflection flips.
    float3 n = normalize(ns + v * (saturate(-dot(ns, v)) + 1e-3));
    float ndv = max(dot(n, v), 1e-4);
    roughness = clamp(roughness, 0.03, 1.0);
    float a = roughness * roughness;
    float3 f0 = lerp(float3(0.04, 0.04, 0.04), albedo, metallic);
    float3 diffuse = albedo * (1.0 - metallic);

    // Sun.
    float3 h = normalize(l + v);
    float ndl = saturate(dot(n, l));
    float ndh = saturate(dot(n, h));
    float vdh = saturate(dot(v, h));
    float3 f = fresnel(f0, vdh);
    float3 brdf = (diffuse / PI * (1.0 - f) * saturate(dot(ns, l)) + ggx_d(ndh, a) * smith_v(ndv, ndl, a) * f * ndl) * facing;
    float3 direct = brdf * sun_light.rgb * sun;

    // Sky. Reflections that point into the surface (bent normals, detail
    // the geometry does not have) fade out instead of showing the sky from
    // below.
    float3 r = reflect(-v, n);
    float horizon = saturate(1.0 + 1.2 * dot(r, ng));
    horizon *= horizon;
    float2 ab = env_brdf(roughness, ndv);
    float3 spec = f0 * ab.x + ab.y;
    float3 ambient = (diffuse * sky_diffuse(ns) * (1.0 - spec) + sky_specular(r, roughness) * spec * horizon) * occlusion;

    if (clearcoat > 0.0)
    {
        float ac = CLEARCOAT_ROUGHNESS * CLEARCOAT_ROUGHNESS;
        float fc = clearcoat * fresnel(float3(0.04, 0.04, 0.04), vdh).x;
        float coat = ggx_d(ndh, ac) * smith_v(ndv, ndl, ac) * fc * ndl * facing;
        direct = direct * (1.0 - fc) + coat * sun_light.rgb * sun;
        float fca = clearcoat * fresnel(float3(0.04, 0.04, 0.04), ndv).x;
        ambient = ambient * (1.0 - fca) + sky_specular(r, CLEARCOAT_ROUGHNESS) * fca * horizon;
    }

    float3 t;
    float3 c = min(aerial(direct + ambient + emitted, wpos, t), MAX_RADIANCE);
    float total = max(luminance(c), 1e-6);
    // A lamp marks itself with minus the share of lamp light in place of
    // the sky's (its dark glossy body has next to none for the AO to
    // take): the composite tone maps that light with its hue held (`tone`).
    float lamp = saturate(luminance(emitted * t) / total);
    if (lamp > 0.0)
        return float4(c, -lamp);
    return float4(c, saturate(luminance(ambient * t) / total));
}

float4 shade(float3 albedo, float roughness, float metallic, float clearcoat, float3 emitted, float3 wpos, float3 nrm)
{
    float3 ng = normalize(nrm);
    return shade_detailed(albedo, roughness, metallic, clearcoat, emitted, wpos, ng, ng, 1.0);
}

// ---------------------------------------------------------------------------
// Procedural surface detail (texture.rs).

// One layer's texel: linear albedo, roughness, the detail normal's x and y
// (world x/y, z up), paint coverage, cavity.
struct Texel
{
    float3 albedo;
    float roughness;
    float2 nxy;
    float paint;
    float cavity;
};

// The densest the grass and soil are sampled at [texels/m]
// (`GROUND_TEXELS_PER_M` in texture.rs).
static const float GROUND_TEXELS_PER_M = 256.0;

// How much of a texture (in uv units) the ground sampler filters a pixel
// down to: its footprint's minor axis, or a `GROUND_ANISOTROPY`th of the
// major where that is longer (the anisotropic filter's limit).
float ground_texels(float2 dx, float2 dy)
{
    float major = max(max(length(dx), length(dy)), 1e-12);
    float minor = abs(dx.x * dy.y - dx.y * dy.x) / major;
    return max(minor, major / 8.0);
}

// Explicit gradients, so a layer can be fetched inside a branch (only
// where it is needed).
Texel fetch_layer(uint layer, float2 uv, float2 dx, float2 dy)
{
    // The track's surfaces at the full anisotropy, the ground's capped
    // (`GROUND_ANISOTROPY`): `layer` is a constant at every call, so this
    // folds away.
    float4 a, d;
    if (layer == LAYER_GRASS || layer == LAYER_SOIL)
    {
        // A scanned ground set may be finer than the ground needs: its
        // gradients are widened to the density the grass is sampled at
        // (`SurfaceTextures::ground_gradient_scale`; 1 when procedural).
        float g = detail_params.w;
        // The grass by less near the car, where that left the lawn
        // blurred (APE-149): at its own resolution where a pixel covers
        // under a texel of that density, widening with the footprint to
        // the full scale where it covers `g` of them.
        if (layer == LAYER_GRASS)
            g = clamp(ground_texels(dx, dy) * (GROUND_TEXELS_PER_M / tile_inv(LAYER_GRASS)), 1.0, g);
        dx *= g;
        dy *= g;
        a = albedo_tex.SampleGrad(ground_wrap, float3(uv, layer), dx, dy);
        d = detail_tex.SampleGrad(ground_wrap, float3(uv, layer), dx, dy);
    }
    else
    {
        a = albedo_tex.SampleGrad(aniso_wrap, float3(uv, layer), dx, dy);
        d = detail_tex.SampleGrad(aniso_wrap, float3(uv, layer), dx, dy);
    }
    Texel t;
    t.albedo = a.rgb;
    t.roughness = a.a;
    t.nxy = d.xy * 2.0 - 1.0;
    t.paint = d.z;
    t.cavity = d.w;
    return t;
}

Texel mix_texel(Texel a, Texel b, float w)
{
    Texel t;
    t.albedo = lerp(a.albedo, b.albedo, w);
    t.roughness = lerp(a.roughness, b.roughness, w);
    t.nxy = lerp(a.nxy, b.nxy, w);
    t.paint = lerp(a.paint, b.paint, w);
    t.cavity = lerp(a.cavity, b.cavity, w);
    return t;
}

// World xy [m] of a camera-relative point (modulo 1000 m).
float2 world_xy(float3 wpos)
{
    return wpos.xy + camera.xy;
}

// Rotation by the 3-4-5 triangle's angle (cos 0.8, sin 0.6): a shift of
// 1000 m in x or y moves the rotated coordinates by whole multiples of
// 200 m, so rotated patterns survive the wrap too.
float2 rotate345(float2 p)
{
    return float2(0.8 * p.x - 0.6 * p.y, 0.6 * p.x + 0.8 * p.y);
}

float2 unrotate345(float2 p)
{
    return float2(0.8 * p.x + 0.6 * p.y, -0.6 * p.x + 0.8 * p.y);
}

// The four macro noises at world point p, 0..1.
float4 macro_noise(float2 p)
{
    return detail_tex.Sample(ground_wrap, float3(p * detail_params.x, LAYER_MACRO));
}

// World point and its screen-space gradients.
struct Footprint
{
    float2 p;
    float2 dx;
    float2 dy;
};

// A layer at world point f.p without visible repetition: the tile as it
// is, or turned (3-4-5) and shifted, chosen between by a large-scale noise
// (`select`, 0..1) with a soft seam where both are fetched. `tile_scale`
// < 1 stretches the tile. The seam spans 0.46 .. 0.54 of the noise (on
// half the ground it did): at 0.42 .. 0.58 twice the ground paid both
// fetches, 0.012 ms of the track's and terrain's 0.30 on triple screens;
// on noisy asphalt and grass the narrower blend shows no seam (APE-135).
Texel layer_at(uint layer, Footprint f, float select, float tile_scale)
{
    float inv = tile_inv(layer) * tile_scale;
    float w = smoothstep(0.46, 0.54, select);
    Texel t = (Texel)0;
    [branch] if (w < 0.999)
        t = fetch_layer(layer, f.p * inv, f.dx * inv, f.dy * inv);
    [branch] if (w > 0.001)
    {
        Texel b = fetch_layer(layer, rotate345(f.p) * inv + float2(0.37, 0.71), rotate345(f.dx) * inv, rotate345(f.dy) * inv);
        b.nxy = unrotate345(b.nxy);
        if (w < 0.999)
            t = mix_texel(t, b, w);
        else
            t = b;
    }
    return t;
}

// The detail normal (x, y in world x/y, z up) on a surface with normal ng:
// tilted into the surface's frame, scaled by `strength`.
float3 detail_normal(float3 ng, float2 nxy, float strength)
{
    nxy *= strength;
    float3 t = normalize(float3(1.0, 0.0, 0.0) - ng * ng.x);
    float3 b = cross(ng, t);
    float z = sqrt(saturate(1.0 - dot(nxy, nxy)));
    return normalize(t * nxy.x + b * nxy.y + ng * z);
}

// Rubber laid at track coordinates (offset, distance), 0..1.
float rubber_at(float2 track)
{
    if (detail_params.z < 0.5)
        return 0.0;
    float2 uv = float2(track.y * track_params.x, (track.x + track_params.z) * track_params.y);
    return track_tex.Sample(aniso_wrap, uv);
}

// Asphalt about colour `tone` with roughness about `roughness`: the
// aggregate, patches of older and newer surface, and the rubber.
Texel asphalt(Footprint f, float2 track, float3 tone, float roughness, float4 m)
{
    Texel t = layer_at(LAYER_ASPHALT, f, m.x, 1.0);
    float4 mean = layer_mean[LAYER_ASPHALT];
    t.albedo = tone * t.albedo / mean.rgb * lerp(0.85, 1.15, m.y);
    t.roughness = roughness * t.roughness / mean.a;
    // The racing line: rubber darkens the surface and fills its texture a
    // little, so it is smoother.
    float r = rubber_at(track);
    t.albedo *= lerp(1.0, 0.62, r);
    t.roughness *= lerp(1.0, 0.82, r);
    t.nxy *= lerp(1.0, 0.6, r);
    return t;
}

// ---------------------------------------------------------------------------
// Water on the ground (effects.rs `Weather`).

// How wet the ground is at a point, 0 .. 1 (x), and how much water stands
// there (y): `low` says how low the spot lies, 0 (crest) .. 1 (hollow),
// `rubber` how rubbered in it is. Surfaces darken early (damp at half
// wetness looks most of the way wet); water stands in the low spots, from
// about half wetness, in a quarter of the surface when fully wet. Drying
// (wet, no rain), the rubbered line dries first.
float2 water_at(float low, float rubber)
{
    float w = weather.x;
    if (w <= 0.0)
        return float2(0.0, 0.0);
    float dry_line = rubber * saturate(2.0 * (1.0 - w)) * (1.0 - weather.y);
    float wet = saturate(1.6 * w) * (1.0 - 0.75 * dry_line);
    float t = 0.95 - 0.35 * w;
    float puddle = smoothstep(t, t + 0.08, low) * (1.0 - dry_line);
    return float2(wet, puddle);
}

// Rings spreading in standing water from rain drops landing on it, as a
// tilt of the water's normal (x, y): two layers of cells (12 and 17 cm),
// each with a drop landing at a random point about once a second; a ring
// (one wave) grows to under half a cell as it fades. `footprint` is the
// pixel's size on the ground [m]: the rings fade out before they are too
// fine to draw (they shimmered as dashed loops further away).
// Loops, not unrolled: unrolled into each of the four wet surfaces of
// `shade_surface`, the eight cells made FXC's compile 0.2 s longer
// (APE-146), and with DXC they make `ps_lit_track` 8 kB larger (21.6 ->
// 29.8 kB) for the same GPU time, in rain too (APE-407).
float2 ripples(float2 p, float footprint)
{
    float fade = 1.0 - smoothstep(0.004, 0.015, footprint);
    if (fade <= 0.0)
        return float2(0.0, 0.0);
    float2 n = float2(0.0, 0.0);
    [loop] for (int layer = 0; layer < 2; ++layer)
    {
        float scale = layer == 0 ? 8.3 : 5.9;
        float2 q = p * scale + (layer == 0 ? float2(0.0, 0.0) : float2(17.3, 5.1));
        float2 base_cell = floor(q - 0.5);
        [loop] for (int k = 0; k < 4; ++k)
        {
            float2 cell = base_cell + float2(k & 1, k >> 1);
            uint2 ci = uint2(int2(cell) + 65536);
            float2 h = hash2(ci + uint2(layer * 7919, 0));
            float t = weather.z * (0.8 + 0.4 * h.y) + h.x * 7.0;
            float age = frac(t);
            float2 hc = hash2(ci + uint2((uint)floor(t) * 31u, layer * 104729));
            float2 d = q - (cell + 0.3 + 0.4 * hc);
            float r = length(d);
            float ring = (r - 0.45 * age) / 0.1;
            float wave = abs(ring) < 1.0 ? sin(ring * PI) : 0.0;
            n += d / max(r, 1e-3) * wave * (1.0 - age) * (1.0 - age);
        }
    }
    return n * 0.25 * weather.y * fade;
}

// Water on a ground surface's texel: `porous` how much water darkens it
// (soaked into its pores: asphalt, soil), its `wet_roughness` once wet, and
// standing water (`water.y`) flattening and smoothing it into a mirror,
// rippled by the rain. `ng` is the geometry's normal; `ns` the shading
// normal, flattened under water; `occlusion` the sky light the texture's
// cavities hide, less once water fills them. `p` world xy [m].
void wet_surface(inout Texel t, inout float3 ns, inout float occlusion, float3 ng, float2 water, float porous, float wet_roughness, float2 p)
{
    float wet = water.x;
    float puddle = water.y;
    // Light that enters a soaked surface is less likely to scatter back
    // out (Lekner and Dorf 1988): darker, by up to `porous`. The film of
    // water smooths it: glossier, its grain shallower.
    t.albedo *= lerp(1.0, 1.0 - porous, wet);
    t.roughness = lerp(t.roughness, min(t.roughness, wet_roughness), wet);
    ns = normalize(lerp(ns, ng, 0.6 * wet));
    occlusion = lerp(occlusion, 1.0, 0.6 * wet);
    [branch] if (puddle > 0.0)
    {
        t.albedo *= lerp(1.0, 0.55, puddle);
        t.roughness = lerp(t.roughness, 0.03, puddle);
        float3 flat_n = ng;
        [branch] if (weather.y > 0.0)
        {
            float2 r = ripples(p, max(length(ddx(p)), length(ddy(p))));
            flat_n = normalize(ng + float3(r, 0.0));
        }
        ns = normalize(lerp(ns, flat_n, puddle));
    }
}

// Screen-space reflections (APE-110): the prefiltered sky alone made a
// puddle under trees or a stand shine with sky and showed no car in the
// road. Wet ground tells the reflection pass how smooth it is through the
// scene's alpha: the sky-light share (0 .. 1) plus twice a level 1 ..
// SSR_LEVELS of smoothness (0: none, too rough to show more than the sky),
// so 2 and over; below 0 stays a lamp's mark, 0 .. 1 the plain share.
// Half floats keep the share to 1/64 below 32. Nothing else blends alpha
// (the see-through passes keep it), so it survives to the composite.
static const float SSR_ROUGHNESS = 0.4; // rougher than this: the sky alone
static const float SSR_LEVELS = 15.0;

float scene_alpha(float share, float roughness)
{
    if (share < 0.0)
        return share; // a lamp
    float level = round(saturate(1.0 - roughness / SSR_ROUGHNESS) * SSR_LEVELS);
    return min(share, 0.995) + 2.0 * level;
}

// The level of smoothness (x) and the rest of a scene alpha (y): the
// sky-light share, or a lamp's mark (< 0, `shade_detailed`), as `tone`
// takes it.
float2 decode_alpha(float a)
{
    // `select`: no branch (HLSL 2021's `?:` branches), per sample in the
    // composite.
    float level = select(a >= 2.0, floor(a * 0.5), 0.0);
    return float2(level, a - 2.0 * level);
}

// Whether a draw's `kind` is one of `set`, in an entry point that may
// still be drawing the kinds in `left` (both constants): false where none
// of `set` is left, true where nothing else is, so the compiler keeps only the
// paths of the entry point's own kinds (`LIT_*`) and drops their tests
// where they cannot fail.
bool of_kinds(uint left, uint kind, uint set)
{
    return (left & set) != 0 && ((left & ~set) == 0 || (KIND(kind) & set) != 0);
}

// Mowing stripes (APE-193): bands a mower's width across, every other one
// laid the other way, so a band looks lighter seen along its lay and
// darker against it, and the pattern turns over as the view does. Along
// the track on its verges (their track coordinates: the offset across),
// in straight runs across the infield elsewhere (world xy `p`). Strongest
// seen low, as from a car; faded out where a band is under a couple of
// pixels, so it never shimmers. A factor on the grass's albedo.
static const float MOW_WIDTH = 1.6;
// The ground's cover's tones [linear albedo] (APE-359), set from the 2024
// aerial photo's class colours at Zandvoort (track-import's cover.txt),
// scaled as its lawn is to the sim's: dry dune sand (as the far land's,
// APE-355), marram grass grey-green and straw, low scrub dark olive, the
// paddock's mixed asphalt and concrete.
static const float3 DUNE_SAND = float3(0.26, 0.235, 0.175);
static const float3 DUNE_MARRAM = float3(0.095, 0.095, 0.05);
static const float3 DUNE_SCRUB = float3(0.03, 0.04, 0.016);
static const float3 GROUND_PAVED = float3(0.09, 0.09, 0.088);
static const float MOW_STRENGTH = 0.2;
static const float2 MOW_LAWN = float2(0.927, 0.375);

float mowing(float2 track, float2 p, float3 wpos, float patch)
{
    // The track's direction on the ground: across the gradient of the
    // offset, solved from the screen derivatives of the position and the
    // offset (taken before any branch on the pixel).
    float2 dpx = ddx(wpos.xy);
    float2 dpy = ddy(wpos.xy);
    float ox = ddx(track.x);
    float oy = ddy(track.x);
    float det = dpx.x * dpy.y - dpx.y * dpy.x;
    float2 grad = float2(ox * dpy.y - oy * dpx.y, oy * dpx.x - ox * dpy.x) / (abs(det) > 1e-12 ? det : 1e-12);
    float2 along = float2(-grad.y, grad.x);
    along /= max(length(along), 1e-6);
    bool verge = abs(track.x) > 1e-3;
    float2 dir = verge ? along : MOW_LAWN;
    float coord = verge ? track.x : dot(p, float2(-MOW_LAWN.y, MOW_LAWN.x));
    float x = coord / MOW_WIDTH;
    float fw = max(fwidth(x), 1e-4);
    // +-1 band by band (a triangle wave's sign), its edges a pixel soft.
    float tri = abs(frac(0.5 * x) * 2.0 - 1.0) * 2.0 - 1.0;
    float band = clamp(tri / (2.0 * fw), -1.0, 1.0);
    float fade = saturate(1.5 - 2.0 * fw);
    float3 v = -wpos / max(length(wpos), 1e-6);
    float2 look = -v.xy / max(length(v.xy), 1e-4);
    float low = saturate(1.0 - v.z);
    // Away from the verges, mown in places only (`patch`: the macro
    // noise, so whole stretches are left rough), and more softly.
    float mown = verge ? 1.0 : 0.6 * smoothstep(0.4, 0.6, patch);
    return 1.0 + MOW_STRENGTH * mown * fade * low * band * dot(look, dir);
}

// Shade a surface with procedural detail `kind`, one of `kinds` (a
// constant: the entry point's). `col` is the vertex colour times the
// material's, `track` the vertex's track coordinates.
float4 shade_surface(uint kinds, uint kind, float3 col, float roughness, float2 track, float3 wpos, float3 nrm)
{
    float3 ng = normalize(nrm);
    Footprint f;
    f.p = world_xy(wpos);
    f.dx = ddx(f.p);
    f.dy = ddy(f.p);
    float4 m = macro_noise(f.p);
    float distance = length(wpos);
    Texel t;
    float3 ns = ng;
    float occlusion = 1.0;
    if (of_kinds(kinds, kind, KIND(DETAIL_ASPHALT)))
    {
        t = asphalt(f, track, col, roughness, m);
        ns = detail_normal(ng, t.nxy, 1.0);
        occlusion = lerp(1.0, t.cavity, 0.6);
        [branch] if (weather.x > 0.0)
            wet_surface(t, ns, occlusion, ng, water_at(m.w + 0.25 * (1.0 - t.cavity), rubber_at(track)), 0.55, 0.22, f.p);
    }
    else if (of_kinds(kinds & ~KIND(DETAIL_ASPHALT), kind, KIND(DETAIL_LINE)))
    {
        // Paint over the asphalt (the asphalt strip's tone under it), worn
        // through on the stone tops and thinner in places.
        Texel a = asphalt(f, track, float3(0.045, 0.045, 0.05), 0.8, m);
        float paint = saturate(a.paint * lerp(0.75, 1.1, m.z));
        float r = rubber_at(track);
        t = a;
        t.albedo = lerp(a.albedo, col * lerp(1.0, 0.55, r) * (0.92 + 0.08 * a.cavity), paint);
        t.roughness = lerp(a.roughness, roughness, paint);
        ns = detail_normal(ng, a.nxy, 1.0 - 0.7 * paint);
        occlusion = lerp(lerp(1.0, a.cavity, 0.6), 1.0, paint);
        // Paint takes no water in: it barely darkens, but its film is
        // smooth (and slippery).
        [branch] if (weather.x > 0.0)
            wet_surface(t, ns, occlusion, ng, water_at(m.w + 0.25 * (1.0 - a.cavity), rubber_at(track)), lerp(0.55, 0.15, paint), lerp(0.22, 0.08, paint), f.p);
    }
    else if (of_kinds(kinds & ~(KIND(DETAIL_ASPHALT) | KIND(DETAIL_LINE)), kind, KIND(DETAIL_KERB)))
    {
        // Paint over concrete, chipped and scuffed; rubber where the line
        // runs over it, and a little dirt.
        t = layer_at(LAYER_CONCRETE, f, m.x, 1.0);
        float paint = saturate(t.paint * lerp(0.85, 1.05, m.z));
        float3 paint_col = col * (0.9 + 0.1 * t.cavity);
        t.albedo = lerp(t.albedo, paint_col, paint) * lerp(0.8, 1.0, m.w);
        t.albedo *= lerp(1.0, 0.6, rubber_at(track));
        t.roughness = lerp(t.roughness, roughness, paint);
        ns = detail_normal(ng, t.nxy, 1.0 - 0.6 * paint);
        occlusion = lerp(1.0, t.cavity, 0.5);
        // Raised and cambered: kerbs drain, so little stands on them.
        [branch] if (weather.x > 0.0)
        {
            float2 water = water_at(m.w, rubber_at(track));
            wet_surface(t, ns, occlusion, ng, float2(water.x, 0.3 * water.y), lerp(0.4, 0.15, paint), lerp(0.25, 0.08, paint), f.p);
        }
    }
    else if (of_kinds(kinds & ~(KIND(DETAIL_ASPHALT) | KIND(DETAIL_LINE) | KIND(DETAIL_KERB)), kind, KIND(DETAIL_GRAVEL)))
    {
        // A gravel trap's stones about the vertex colour, raked unevenly
        // and thrown about by the cars: lighter and darker over metres.
        t = layer_at(LAYER_GRAVEL, f, m.x, 1.0);
        float4 mean = layer_mean[LAYER_GRAVEL];
        t.albedo = col * t.albedo / mean.rgb * lerp(0.85, 1.12, m.y) * lerp(0.92, 1.05, m.z);
        t.roughness = roughness * t.roughness / mean.a;
        ns = detail_normal(ng, t.nxy, 1.0);
        occlusion = lerp(1.0, t.cavity, 0.7);
        // Wet stones darken and shine; the bed drains, so nothing stands.
        [branch] if (weather.x > 0.0)
        {
            float2 water = water_at(m.w, 0.0);
            wet_surface(t, ns, occlusion, ng, float2(water.x, 0.0), 0.45, 0.3, f.p);
        }
    }
    else
    {
        // The ground's cover (APE-359), on the measured terrain and the
        // verges that lead into it: the share of bare sand, marram grass,
        // low scrub and paving (mown lawn the rest), from the ground map's
        // upper half.
        bool mapped = of_kinds(kinds, kind, KIND(DETAIL_TERRAIN)) && detail_params.y > 0.5;
        float2 guv = (wpos.xy + ground_params.xy) * ground_params.zw;
        float4 cover = float4(0.0, 0.0, 0.0, 0.0);
        [branch] if (mapped)
            cover = ground_tex.Sample(linear_clamp, float2(guv.x, 0.5 + 0.5 * guv.y));
        float lawn = saturate(1.0 - cover.r - cover.g - cover.b - cover.a);
        float plants = lawn + cover.g + cover.b;
        // Grass (and the terrain's): the near tile, and further away a
        // five times larger one blended in, so the distance shows clumps
        // and patches rather than an even, repeating carpet; the macro
        // noise tints it over tens of metres.
        Texel g = layer_at(LAYER_GRASS, f, m.x, 1.0);
        float far_weight = 0.6 * smoothstep(12.0, 60.0, distance);
        [branch] if (far_weight > 0.0)
        {
            Footprint turned = f;
            turned.p = rotate345(f.p);
            turned.dx = rotate345(f.dx);
            turned.dy = rotate345(f.dy);
            // Its colour and roughness only: the near tile's normals and
            // cavities stand for its own, which from 12 m out the pixel
            // filters down to little, and the detail fetch they took (one
            // or two more per pixel) was 0.024 ms of the terrain's 0.205
            // on triple screens (APE-135). The compiler drops the fetch.
            Texel wide = layer_at(LAYER_GRASS, turned, m.y, 0.2);
            g.albedo = lerp(g.albedo, wide.albedo, far_weight);
            g.roughness = lerp(g.roughness, wide.roughness, far_weight);
        }
        float4 mean = layer_mean[LAYER_GRASS];
        // Over tens of metres from drier and yellower to lusher, never
        // bluer (APE-193: the blue end read as emerald).
        float3 tint = lerp(float3(1.15, 1.02, 0.72), float3(0.88, 1.03, 0.98), m.z) * lerp(0.82, 1.12, m.w);
        // The plants' tone: the lawn's (the vertex colour), marram grass's
        // and scrub's, by their shares.
        float3 tone = plants > 1e-3 ? (col * lawn + DUNE_MARRAM * cover.g + DUNE_SCRUB * cover.b) / plants : col;
        g.albedo = tone * g.albedo / mean.rgb * tint;
        // Only the lawn is mown.
        if (of_kinds(kinds, kind, KIND(DETAIL_TERRAIN)))
            g.albedo *= lerp(1.0, mowing(track, f.p, wpos, m.y), plants > 1e-3 ? lawn / plants : 1.0);
        g.roughness = roughness * g.roughness / mean.a;
        t = g;
        float3 base_n = ng;
        float sky = 1.0;
        float low = m.w;
        if (of_kinds(kinds, kind, KIND(DETAIL_TERRAIN)) && detail_params.y > 0.5)
        {
            // The ground map: the measured ground's normal (finer than the
            // mesh, so no facets), how exposed it is, how much sky it sees.
            float4 gm = ground_tex.Sample(linear_clamp, float2(guv.x, 0.5 * guv.y));
            float2 gxy = gm.xy * 2.0 - 1.0;
            base_n = normalize(float3(gxy, sqrt(saturate(1.0 - dot(gxy, gxy)))));
            sky = gm.w;
            // Crests and banks dry out yellower; hollows stay lush.
            float exposure = gm.z * 2.0 - 1.0;
            low = lerp(m.w, 0.5 - 0.5 * exposure, 0.6);
            float3 dry = exposure > 0.0 ? float3(1.25, 1.08, 0.7) : float3(0.85, 1.0, 0.95);
            t.albedo *= lerp(float3(1.0, 1.0, 1.0), dry, abs(exposure));
            // Bare soil on steep banks (from ~25 deg), broken up by the
            // macro noise.
            float slope = 1.0 - base_n.z;
            float soil = smoothstep(0.08, 0.2, slope + 0.08 * (m.y - 0.5) + 0.05 * max(exposure, 0.0));
            // Where the dunes are, bare ground is their sand.
            float dune = saturate(2.0 * (1.0 - lawn));
            [branch] if (soil > 0.0)
            {
                Texel s = layer_at(LAYER_SOIL, f, m.z, 1.0);
                s.albedo = lerp(s.albedo, DUNE_SAND * s.albedo / layer_mean[LAYER_SOIL].rgb, dune) * lerp(0.8, 1.1, m.w);
                t = mix_texel(t, s, soil);
            }
            // Bare sand and paving by their shares: the soil's grain
            // in the sand's colour, the concrete's in the paving's.
            float bare = cover.r + cover.a;
            [branch] if (bare > 0.004)
            {
                Texel sd = layer_at(LAYER_SOIL, f, m.z, 1.0);
                sd.albedo = DUNE_SAND * sd.albedo / layer_mean[LAYER_SOIL].rgb * lerp(0.9, 1.08, m.w);
                [branch] if (cover.a > 0.004)
                {
                    Texel pv = layer_at(LAYER_CONCRETE, f, m.x, 1.0);
                    pv.albedo = GROUND_PAVED * pv.albedo / layer_mean[LAYER_CONCRETE].rgb * lerp(0.85, 1.1, m.y);
                    sd = mix_texel(sd, pv, cover.a / bare);
                }
                t = mix_texel(t, sd, saturate(bare));
            }
        }
        ns = detail_normal(base_n, t.nxy, 0.8);
        occlusion = lerp(1.0, t.cavity, 0.5) * sky;
        // Wet grass: darker, with a sheen; water stands in the hollows,
        // half as much as on asphalt (the soil soaks it up).
        [branch] if (weather.x > 0.0)
        {
            float2 water = water_at(low, 0.0);
            wet_surface(t, ns, occlusion, base_n, float2(water.x, 0.5 * water.y), 0.3, 0.5, f.p);
        }
    }
    float4 c = shade_detailed(t.albedo, t.roughness, 0.0, 0.0, float3(0.0, 0.0, 0.0), wpos, ng, ns, occlusion);
    if (weather.x > 0.0)
        c.a = scene_alpha(c.a, t.roughness);
    return c;
}

// ---------------------------------------------------------------------------
// Scenery: leaves and fence fabric.

// Hash of an integer lattice point that repeats every 2000 cells, so a
// pattern at 2 cells per metre stays put as the camera's 1000 m modulo
// wraps (see `camera`).
float lattice_hash(float3 c)
{
    c = c - 2000.0 * floor(c / 2000.0);
    float3 p = frac(c * 0.3183099 + 0.1) * 17.0;
    return frac(p.x * p.y * p.z * (p.x + p.y + p.z));
}

// Smooth 3D value noise, 0..1, at `cells` lattice cells per metre (an
// integer dividing 2: the pattern repeats over 1000 m).
float noise3(float3 p)
{
    float3 i = floor(p);
    float3 f = p - i;
    f = f * f * (3.0 - 2.0 * f);
    float a = lerp(lattice_hash(i), lattice_hash(i + float3(1, 0, 0)), f.x);
    float b = lerp(lattice_hash(i + float3(0, 1, 0)), lattice_hash(i + float3(1, 1, 0)), f.x);
    float c = lerp(lattice_hash(i + float3(0, 0, 1)), lattice_hash(i + float3(1, 0, 1)), f.x);
    float d = lerp(lattice_hash(i + float3(0, 1, 1)), lattice_hash(i + float3(1, 1, 1)), f.x);
    return lerp(lerp(a, b, f.y), lerp(c, d, f.y), f.z);
}

// `noise3` at half a cell per metre: clumps a couple of metres across. Its
// lattice repeats every 500 cells, so it too stays put as the camera's
// 1000 m modulo wraps.
float noise3_coarse(float3 p)
{
    float3 q = p * 0.5;
    float3 i = floor(q);
    float3 f = q - i;
    f = f * f * (3.0 - 2.0 * f);
    float3 j = i + 1.0;
    i -= 500.0 * floor(i / 500.0);
    j -= 500.0 * floor(j / 500.0);
    float a = lerp(lattice_hash(i), lattice_hash(float3(j.x, i.y, i.z)), f.x);
    float b = lerp(lattice_hash(float3(i.x, j.y, i.z)), lattice_hash(float3(j.x, j.y, i.z)), f.x);
    float c = lerp(lattice_hash(float3(i.x, i.y, j.z)), lattice_hash(float3(j.x, i.y, j.z)), f.x);
    float d = lerp(lattice_hash(float3(i.x, j.y, j.z)), lattice_hash(j), f.x);
    return lerp(lerp(a, b, f.y), lerp(c, d, f.y), f.z);
}

// The sun shining through leaves of `albedo` on a crown's far side (outward
// normal ng), strongest looking towards the sun, as the eye sees it.
float3 sun_through_leaves(float3 albedo, float3 wpos, float3 ng)
{
    float3 l = sun_dir.xyz;
    float back = -dot(ng, l);
    // The sunward half (none comes through) skips the cloud and the haze.
    [branch] if (back <= 0.0)
        return float3(0.0, 0.0, 0.0);
    float3 v = -wpos / max(length(wpos), 1e-6);
    float through = back * (0.35 + 0.65 * pow(saturate(dot(-v, l)), 3.0)) * cloud_shadow(wpos);
    float3 t = exp(-optical_depth(length(wpos), wpos.z));
    return albedo * sun_light.rgb * (0.12 / PI) * through * t;
}

float4 shade_crown(float3 col, float roughness, float3 wpos, float3 ng, float3 p, float2 uv, out float3 cut);

// Leaves: the colour varied in clumps (half a metre) and leaf by leaf, the
// normal roughened by the same noise, and the sun shining through the
// crown's far side (strongest looking towards the sun). The normal leans
// towards the eye: the leaves at a crown's rim face every way, not the
// grazing way its surface does (which mirrored the bright sky, white). A
// tree's crown (a leaf length in `surface.w`) is leaves in its cards'
// pattern instead (`shade_crown`).
float4 shade_foliage(float3 col, float roughness, float3 wpos, float3 nrm, float2 uv)
{
    float3 ng = normalize(nrm);
    float3 p = wpos + float3(camera.xy, camera.z);
    [branch] if (surface.w > 0.0)
    {
        float3 cut;
        return shade_crown(col, roughness, wpos, ng, p, uv, cut);
    }
    float3 v = -wpos / max(length(wpos), 1e-6);
    float fade = saturate(1.0 - length(wpos) / 400.0);
    // Past 400 m the noise has faded out: the far trees, woods and
    // hedgerows skip it (APE-101).
    float clump = 0.5;
    float n = 0.5;
    float3 ns = ng;
    [branch] if (fade > 0.0)
    {
        // The clumps, the leaves and the bump's three axes: five calls
        // again (APE-407), not the loop that FXC compiled faster (APE-146);
        // built with DXC, the two take the same GPU time.
        clump = noise3(p * 2.0);
        float leaf = noise3(p * 8.0 + 31.0);
        n = lerp(0.5, clump * 0.65 + leaf * 0.35, fade);
        float3 bump = float3(noise3(p * 4.0 + 7.0), noise3(p * 4.0 + 19.0), noise3(p * 4.0 + 43.0)) - 0.5;
        ns = ng + bump * 0.9 * fade;
    }
    ns = normalize(ns + v * 0.6);
    float3 albedo = col * lerp(0.6, 1.35, n);
    float4 c = shade_detailed(albedo, roughness, 0.0, 0.0, float3(0.0, 0.0, 0.0), wpos, ng, ns, lerp(0.75, 1.0, clump));
    c.rgb += sun_through_leaves(albedo, wpos, ng);
    return c;
}

// Coverage of one family of parallel wires, `a` in cells (wires at the
// integers), `w` the wire's width over the cells' spacing: sharp up close,
// the average (w) once a pixel spans a cell.
float wire_coverage(float a, float w)
{
    float fw = max(fwidth(a), 1e-4);
    float dist = 0.5 - abs(frac(a) - 0.5);
    float sharp = saturate((0.5 * w - dist) / fw + 0.5);
    return lerp(sharp, w, smoothstep(0.3, 1.0, fw));
}

// Chain-link fabric: 60 mm diamonds of 4 mm galvanised wire in uv (along,
// up [m]), blended over the scene by the wire's coverage, which a grazing
// view thickens (the wires stand in front of each other).
float4 ps_fence(PSIn i) : SV_Target
{
    const float pitch = 0.06;
    const float wire = 0.004;
    float2 uv = i.uv / pitch;
    float w = wire * 1.41421 / pitch;
    float c1 = wire_coverage(uv.x + uv.y, w);
    float c2 = wire_coverage(uv.x - uv.y, w);
    float alpha = 1.0 - (1.0 - c1) * (1.0 - c2);
    float3 v = -i.wpos / max(length(i.wpos), 1e-6);
    float3 n = normalize(i.nrm);
    if (dot(n, v) < 0.0)
        n = -n;
    float ndv = saturate(dot(n, v));
    alpha = 1.0 - pow(1.0 - saturate(alpha), 1.0 / max(ndv, 0.12));
    float4 c = shade(base.rgb * i.col, base.w, emissive.w, 0.0, float3(0.0, 0.0, 0.0), i.wpos, n);
    return float4(c.rgb, saturate(alpha));
}

// ---------------------------------------------------------------------------
// Leaf cards (`Detail::Leaves`, see lib.rs): a card's four vertices share
// its centre, their uv its corners in its own plane [m]. The vertex shader
// stands the card up facing the eye (the sun, for the shadow map); the pixel
// shader cuts it to leaves in clumps and covers as many of the pixel's
// samples as the leaves cover of the pixel, so the sky shows between them
// and, with MSAA, their edges are smooth.

struct PSLeafIn
{
    float4 pos : SV_Position;
    float3 wpos : TEXCOORD0;
    float3 nrm : TEXCOORD1;
    float3 col : TEXCOORD2;
    float2 uv : TEXCOORD3;   // on the card [m], 0 at its centre
    float2 card : TEXCOORD4; // x: the card's half size [m], y: its seed, 0..1
    // Twigs' light, once per card (`vs_leaves`); 0 for leaves and the
    // shadow map. The haze's transmittance, the sun's share reaching the
    // card (its shadow, the clouds, 0 facing away); the haze's light; the
    // sky's reflection.
    nointerpolation float4 light : TEXCOORD5;
    nointerpolation float3 haze : TEXCOORD6;
    nointerpolation float3 sky : TEXCOORD7;
};

// A card's vertex: its camera-relative `centre`, the corner `uv` laid in the
// plane facing unit `toward`, kept upright (uv's y up the plane).
PSLeafIn leaf_vertex(VSColoredIn i, float3 centre, float3 toward)
{
    float3 side = cross(float3(0.0, 0.0, 1.0), toward);
    float l = length(side);
    side = l > 1e-3 ? side / l : float3(1.0, 0.0, 0.0);
    float3 up = cross(toward, side);
    PSLeafIn o;
    o.wpos = centre + side * i.uv.x + up * i.uv.y;
    o.pos = mul(view_proj, float4(o.wpos, 1.0));
    o.nrm = mul((float3x3)world, i.nrm);
    o.col = i.col;
    o.uv = i.uv;
    // The corners are (+-s, +-s) turned, so |uv| = s sqrt 2; the seed from
    // the centre, which the four share.
    uint3 p = asuint(i.pos);
    o.card = float2(length(i.uv) * 0.70710678, (pcg(p.x ^ pcg(p.y ^ pcg(p.z))) >> 8) * (1.0 / 16777216.0));
    o.light = 0.0;
    o.haze = 0.0;
    o.sky = 0.0;
    return o;
}

// Bare twigs are lit once per card, at its centre (APE-142): the sun's
// shadow and the clouds', the haze and the sky's reflection were most of
// what their pixels cost, and across a card of thin dark twigs they hardly
// change (`shade_twigs`). Leaves stay lit pixel by pixel.
PSLeafIn vs_leaves(VSColoredIn i)
{
    float3 c = mul(world, float4(i.pos, 1.0)).xyz;
    float d = max(length(c), 1e-3);
    PSLeafIn o = leaf_vertex(i, c, -c / d);
    [branch] if (surface.z > 1.5)
    {
        float3 ng = normalize(o.nrm);
        float3 v = -c / d;
        float sun = dot(ng, sun_dir.xyz) > 0.0 ? sun_visibility(c, ng) * cloud_shadow(c) : 0.0;
        o.light = float4(exp(-optical_depth(d, c.z)), sun);
        o.haze = inscatter(-v, d);
        // The twigs' normals lean towards the eye (`ps_leaves`).
        float3 n = normalize(ng + v * 0.6);
        o.sky = sky_specular(reflect(-v, n), clamp(base.w, 0.03, 1.0));
    }
    return o;
}

// In the sun's shadow map a card faces the sun and lies 1.5 times its half
// size further from it than its centre: the card as the eye sees it (turned
// another way, through the same centre) is then never shadowed by itself,
// only by the leaves and the crown nearer the sun.
//
// Which cards a cascade draws (APE-141; a patch's cards are one draw,
// culled on the CPU only as a whole), by how far up the sun of its near
// plane a card is (`beyond` [m]; the receivers are all deeper): none below
// its far plane (deeper than any receiver), none beyond its casters' reach
// (`camera.w` [m], `shadow.rs`), none whose shadow meets the ground before
// it reaches the receivers (the lowest is `camera.y`, camera-relative
// height). Beyond `camera.x` [m] the sun's width blurs the leaves' shadows
// together: a card draws its mean cover (`nrm.x` 1), and of those further
// still only a share (`nrm.y`, by the card's seed), each the darker, the
// same shade in all from fewer texels. A card not drawn has its four
// corners at one point off the map.
PSLeafIn vs_leaves_shadow(VSColoredIn i)
{
    float3 c = mul(world, float4(i.pos, 1.0)).xyz;
    float s = length(i.uv) * 0.70710678;
    PSLeafIn o = leaf_vertex(i, c - sun_dir.xyz * (1.5 * s), sun_dir.xyz);
    float beyond = (o.pos.z - 1.0) / length(view_proj[2].xyz);
    float fall = (c.z + s - camera.y) / max(sun_dir.z, 0.03);
    bool blurred = beyond > camera.x;
    // The share kept, never under the mean cover (twigs 0.35, leaves 0.8:
    // `leaf_mean_cover`), so the rest can still make up the shade.
    float keep = blurred ? max(camera.x / beyond, surface.z > 1.5 ? 0.35 : 0.8) : 1.0;
    o.nrm = float3(blurred ? 1.0 : 0.0, keep, 0.0);
    if (o.pos.z < 0.0 || beyond > camera.w || beyond > fall || o.card.y >= keep)
        o.pos = float4(2.0, 2.0, 0.5, 1.0);
    return o;
}

// Smooth 2D value noise, 0..1, and its gradient.
float noise2(float2 p, out float2 grad)
{
    float2 i = floor(p);
    float2 f = p - i;
    float2 u = f * f * (3.0 - 2.0 * f);
    uint2 c = uint2(int2(i) + 32768);
    float a = hash2(c).x;
    float b = hash2(c + uint2(1, 0)).x;
    float d = hash2(c + uint2(0, 1)).x;
    float e = hash2(c + uint2(1, 1)).x;
    float k = a - b - d + e;
    grad = 6.0 * f * (1.0 - f) * float2(b - a + k * u.y, d - a + k * u.x);
    return a + (b - a) * u.x + (d - a) * u.y + k * u.x * u.y;
}

// How much of a card the leaves fill at `q` (card coordinates over its half
// size, -1.4 .. 1.4), before clamping to 0..1, and its gradient: dense in
// the middle, thinning to nothing past its edge, broken into clumps by
// noise (the card's outline is never seen).
float leaf_fill(float2 q, float seed, float density, out float2 grad)
{
    float2 gn;
    float n = noise2(q * 1.8 + seed * 61.0, gn);
    grad = -1.7 * density * q + 1.62 * gn;
    return density * (1.4 - 0.85 * dot(q, q)) + 0.9 * (n - 0.5);
}

// The nearest leaf to `p` (in cells of a grid a leaf's length apart, one
// leaf per cell, jittered and turned): its signed distance from the leaf's
// edge [cells] (< 0 on it), and in `leaf` its hash (its shade and tilt). A
// leaf is there as the card's clump is dense at its centre (`fill` at p
// with gradient `grad` [1/cell], carried on to the centre: one look-up of
// the noise rather than one per leaf), or always (`all`).
float nearest_leaf(float2 p, bool needles, bool all, float fill, float2 grad, inout float2 leaf)
{
    float2 radii_base = needles ? float2(0.66, 0.2) : float2(0.62, 0.36);
    float2 first = floor(p - 0.5);
    float d = 1e3;
    [unroll] for (int k = 0; k < 4; ++k)
    {
        float2 cell = first + float2(k & 1, k >> 1);
        uint2 ci = uint2(int2(cell) + 65536);
        float2 h = hash2(ci);
        float2 g = hash2(ci ^ 0x5bd1e995u);
        float2 centre = cell + 0.25 + 0.5 * h;
        if (!all && g.x > fill + dot(grad, centre - p))
            continue;
        // Needles hang either way of level; leaves face every way.
        float a = needles ? (g.y - 0.5) * 1.4 + (h.x > 0.5 ? 0.0 : PI) : g.y * 2.0 * PI;
        float2 r = p - centre;
        float ca = cos(a);
        float sa = sin(a);
        r = float2(ca * r.x + sa * r.y, -sa * r.x + ca * r.y);
        float2 radii = radii_base * (0.8 + 0.4 * h.x);
        // A pointed ellipse: narrower towards its tips.
        radii.y *= 1.0 - 0.5 * saturate(abs(r.x) / radii.x);
        float e = (length(r / radii) - 1.0) * radii.y;
        if (e < d)
        {
            d = e;
            leaf = g;
        }
    }
    return d;
}

// The nearest twig to `p` (in cells of a grid a twig's length apart), as
// `nearest_leaf`: each cell's twig runs from a point jittered in it to the
// point of one of the three cells above, so they join into a network
// branching up the card, thinning towards its tip (a bare broadleaf in
// winter, APE-129). A cell's twig is one hash (APE-142: the search runs on
// most of a winter crown's pixels, and one hash2 per number was most of its
// cost): its bytes the start's jitter across and up, whether it is there
// (against the fill), and which cell above it runs to and its shade.
uint twig_hash(float2 cell)
{
    uint2 ci = uint2(int2(cell) + 65536);
    return pcg(ci.x + ci.y * 0x9e3779b1u);
}

float2 twig_start(float2 cell, uint h)
{
    return cell + 0.2 + (0.6 / 256.0) * float2(h & 0xffu, (h >> 8) & 0xffu);
}

float nearest_twig(float2 p, float fill, float2 grad, inout float2 leaf)
{
    float2 c0 = floor(p);
    float d = 1e3;
    // A twig crossing this cell starts in it, beside it or in the row below.
    [unroll] for (int k = 0; k < 6; ++k)
    {
        float2 cell = c0 + float2(k % 3 - 1, k / 3 - 1);
        uint h = twig_hash(cell);
        float2 a = twig_start(cell, h);
        float2 g = float2((h >> 16) & 0xffu, h >> 24) * (1.0 / 256.0);
        if (g.x > fill + dot(grad, a - p))
            continue;
        float2 up = cell + float2(floor(g.y * 3.0) - 1.0, 1.0);
        float2 ab = twig_start(up, twig_hash(up)) - a;
        float t = saturate(dot(p - a, ab) / dot(ab, ab));
        float e = length(p - a - ab * t) - lerp(0.05, 0.02, t);
        if (e < d)
        {
            d = e;
            leaf = g;
        }
    }
    return d;
}

// The leaves on a card at `uv` [m] (half size `s` [m], `seed` 0..1): how
// much of the pixel they cover, 0..1, and in `leaf` the hash of the leaf
// there (its shade and tilt). One leaf per cell of a grid a leaf's length
// apart, jittered and turned, there or not as the clump is dense at its
// centre. Up close each leaf is cut with an anti-aliased edge; once a leaf
// is under a pixel or so, the clump's mean cover takes over (leaves too
// fine to draw would only sparkle). Where the clump has thinned to nothing
// within reach of any leaf (the card's corners) the search is skipped.
// `surface.z`: 0 broad leaves, 1 needles, 2 bare twigs.
float leaf_cover(float2 uv, float s, float seed, out float2 leaf)
{
    float density = surface.y;
    bool needles = surface.z > 0.5 && surface.z < 1.5;
    bool twigs = surface.z > 1.5;
    float size = max(surface.w, 0.02);
    float2 p = uv / size + seed * 131.0;
    float fw = max(length(fwidth(p)), 1e-4);
    float far_weight = smoothstep(0.5, 1.6, fw);
    float2 grad;
    float fill = leaf_fill(uv / s, seed, density, grad);
    // Per cell rather than per half size.
    grad *= size / s;
    leaf = hash2(uint2(int2(floor(p)) + 65536));
    // The mean: a present leaf covers about half its cell, and leaves
    // overlap in depth more than this card shows; twigs less.
    float mean = saturate(saturate(fill) * (twigs ? 0.35 : 0.8));
    float sharp = 0.0;
    [branch] if (far_weight < 1.0 && fill + (twigs ? 2.4 : 1.8) * length(grad) > 0.0)
    {
        float d;
        [branch] if (twigs)
            d = nearest_twig(p, fill, grad, leaf);
        else
            d = nearest_leaf(p, needles, false, fill, grad, leaf);
        sharp = saturate(0.5 - d / fw);
    }
    return lerp(sharp, mean, far_weight);
}

// A tree's crown, its solid masses inside the leaf cards (`Detail::Foliage`
// with `surface` = [rim cut 0 or 1, -, a leaf's length [m]]): leaves in the
// cards' pattern, mapped on along the world axis the surface faces most
// (where that changes, the seam wanders with the clumps rather than cutting
// leaves in a line), each its own shade and tilt; between them the crown
// further in, darker and in more shade. Seen through the gaps in the cards
// it reads as more leaves, not a smooth mass (APE-129). Past ~100 m a leaf
// is under a pixel: the mean, as the far lumps were. By vertex `uv`: x 1
// the trunk and branches, plain; y 1 a conifer's, needles 0.8 of the
// length. `cut`: how much of the pixel is leaf (1 for bark), and the
// clumps' noise (`ps_crown` cuts the rest at the rim).
float4 shade_crown(float3 col, float roughness, float3 wpos, float3 ng, float3 p, float2 uv, out float3 cut)
{
    bool bark = uv.x > 0.5;
    bool needles = uv.y > 0.5;
    float size = max(surface.w * (needles ? 0.8 : 1.0), 0.02);
    float clump = noise3(p * 2.0);
    // The facet's own normal: the vertex normals are bent towards the
    // crown's centre, and mapped by them the leaves smeared down the
    // lumps' steep sides.
    float3 a = abs(cross(ddx(wpos), ddy(wpos)));
    float ragged = (clump - 0.5) * 0.5 * max(a.x, max(a.y, a.z));
    bool top = a.z + ragged > max(a.x, a.y);
    bool side_x = a.x + ragged > a.y;
    // Each axis's grid shifted, so where two meet their leaves do not line
    // up.
    float2 q = (top ? p.xy : (side_x ? p.yz + 17.0 * size : p.xz + 41.0 * size)) / size;
    float fw = max(length(fwidth(q)), 1e-4);
    float cover = 1.0;
    cut = float3(cover, clump, 1.0);
    [branch] if (bark)
        return shade(col, roughness, 0.0, 0.0, float3(0.0, 0.0, 0.0), wpos, ng);
    float far_weight = smoothstep(0.5, 1.6, fw);
    float2 leaf = float2(0.5, 0.5);
    [branch] if (far_weight < 1.0)
    {
        float d = nearest_leaf(q, needles, true, 1.0, 0.0, leaf);
        cover = lerp(saturate(0.5 - d / fw), 1.0, far_weight);
        cut = float3(cover, clump, lerp(leaf.x, 1.0, far_weight));
        leaf = lerp(leaf, float2(0.5, 0.5), far_weight);
    }
    float3 v = -wpos / max(length(wpos), 1e-6);
    float3 tilt = float3(leaf.x, leaf.y, frac(leaf.x * 7.31 + leaf.y * 3.17)) - 0.5;
    float3 ns = normalize(ng + tilt * (0.9 * cover) + v * 0.6);
    float3 albedo = col * lerp(0.75, 1.2, frac(leaf.x * 3.7 + leaf.y * 1.3)) * lerp(0.85, 1.15, clump);
    // The gaps: leaves further in, in the shade of those in front.
    float gap = 1.0 - cover;
    albedo *= 1.0 - 0.55 * gap;
    float4 c = shade_detailed(albedo, roughness, 0.0, 0.0, float3(0.0, 0.0, 0.0), wpos, ng, ns, (1.0 - 0.6 * gap) * lerp(0.75, 1.0, clump));
    c.rgb += sun_through_leaves(albedo, wpos, ng);
    return c;
}

// The pixel's samples a surface covering `cover` (0..1) of it fills: that
// share of them, rounded with a dither and turned, both from the hash `h`
// (bits 8.. the dither, the low byte the turn). Alpha to coverage by hand:
// the target's alpha holds the sky light's share. The hash is of where the
// pixel lands on the surface (`haze_mask`, `card_mask`). The dither was
// once the pixel's own, the same for every surface (as `ps_leaves_shadow`'s
// still is): it showed as a fine regular stipple round crowns and cards, and
// surfaces behind each other filled the same samples.
uint hashed_mask(float cover, uint h)
{
    float dither = (h >> 8) * (1.0 / 16777216.0);
    uint n = (uint)min(floor(cover * MSAA_SAMPLES + dither), (float)MSAA_SAMPLES);
    uint all_samples = (1u << MSAA_SAMPLES) - 1u;
    uint mask = (1u << n) - 1u;
    uint turn = (h & 0xffu) % MSAA_SAMPLES;
    return ((mask << turn) | (mask >> (MSAA_SAMPLES - turn))) & all_samples;
}

// The samples of the pixel a leaf card's `cover` fills (APE-157), as
// `haze_mask`, but hashed in the card's own plane (`uv` [m]) and by its
// `seed`: a card turns to face the eye as the eye moves, so cells of the
// world would swim across its leaves, while cells of the card stay on them.
// The cells are under half a pixel wide (and from 1/4096 m, a pixel's width
// right up against a card). With the pixel's own dither,
// the cards showed the haze's old fine regular stipple round their twigs and
// leaves, and cards behind each other filled the same samples, so layered
// twigs added no density. Only where the cover is fractional does the hash
// matter: a leaf's edge is as sharp as `leaf_cover` cuts it.
uint card_mask(float cover, float2 uv, float seed)
{
    float level = floor(log2(max(0.5 * length(fwidth(uv)), 1.0 / 4096.0)));
    int2 c = (int2)floor(uv / exp2(level));
    uint2 u = (uint2)c;
    // The seed is a whole number over 2^24 (`leaf_vertex`), the same at the
    // card's four corners.
    uint card = (uint)(seed * 16777216.0 + 0.5);
    return hashed_mask(cover, pcg(u.x + pcg(u.y + pcg(card + pcg((uint)(int)level + 64u)))));
}

// `shade_detailed` for bare twigs (a rough dielectric), with what it looks
// up per pixel (the sun's shadow, the clouds, the haze, the sky's
// reflection) taken from the card's centre (`vs_leaves`).
float4 shade_twigs(PSLeafIn i, float3 albedo, float roughness, float3 ng, float3 ns)
{
    float3 v = -i.wpos / max(length(i.wpos), 1e-6);
    float3 l = sun_dir.xyz;
    float3 n = normalize(ns + v * (saturate(-dot(ns, v)) + 1e-3));
    float ndv = max(dot(n, v), 1e-4);
    roughness = clamp(roughness, 0.03, 1.0);
    float a = roughness * roughness;
    float3 f0 = float3(0.04, 0.04, 0.04);
    float3 h = normalize(l + v);
    float ndl = saturate(dot(n, l));
    float3 f = fresnel(f0, saturate(dot(v, h)));
    float3 brdf = albedo / PI * (1.0 - f) * saturate(dot(ns, l)) + ggx_d(saturate(dot(n, h)), a) * smith_v(ndv, ndl, a) * f * ndl;
    float3 direct = brdf * sun_light.rgb * i.light.w;
    float3 r = reflect(-v, n);
    float horizon = saturate(1.0 + 1.2 * dot(r, ng));
    horizon *= horizon;
    float2 ab = env_brdf(roughness, ndv);
    float3 spec = f0 * ab.x + ab.y;
    float3 ambient = albedo * sky_diffuse(ns) * (1.0 - spec) + i.sky * spec * horizon;
    float3 c = min((direct + ambient) * i.light.xyz + i.haze, MAX_RADIANCE);
    return float4(c, saturate(luminance(ambient * i.light.xyz) / max(luminance(c), 1e-6)));
}

// Leaves: each its own shade, its normal tilted its own way (some catch the
// sun, some do not), lit like the crown they belong to (the vertex normal),
// with the sun through them on its far side.
float4 ps_leaves(PSLeafIn i, out uint coverage : SV_Coverage) : SV_Target
{
    float2 leaf;
    float cover = leaf_cover(i.uv, i.card.x, i.card.y, leaf);
    coverage = card_mask(cover, i.uv, i.card.y);
    if (coverage == 0)
        discard;
    float3 ng = normalize(i.nrm);
    float3 tilt = float3(leaf.x, leaf.y, frac(leaf.x * 7.31 + leaf.y * 3.17)) - 0.5;
    // A card faces the eye: its leaves are seen more face on than the
    // crown's surface there (at a crown's rim they mirrored the bright sky
    // at a grazing angle, white).
    float3 v = -i.wpos / max(length(i.wpos), 1e-6);
    float3 ns = normalize(ng + tilt * 0.9 + v * 0.6);
    float3 albedo = base.rgb * i.col * lerp(0.75, 1.2, frac(leaf.x * 3.7 + leaf.y * 1.3));
    // Twigs are wood: no sun comes through them.
    [branch] if (surface.z > 1.5)
        return shade_twigs(i, albedo, base.w, ng, ns);
    float4 c = shade_detailed(albedo, base.w, 0.0, 0.0, float3(0.0, 0.0, 0.0), i.wpos, ng, ns, 1.0);
    c.rgb += sun_through_leaves(albedo, i.wpos, ng);
    return c;
}

// A card's mean cover, as `leaf_cover` takes it once a leaf is under a
// pixel.
float leaf_mean_cover(float2 uv, float s, float seed)
{
    float2 grad;
    float fill = leaf_fill(uv / s, seed, surface.y, grad);
    return saturate(saturate(fill) * (surface.z > 1.5 ? 0.35 : 0.8));
}

// The shadow map: the leaves kept by a dither on their cover (the 3x3
// filter of the lookup turns that into partial shade); a card far up the
// sun, its mean cover over the share of the cards drawn
// (`vs_leaves_shadow`). The dither is the texel's own (interleaved gradient
// noise), but shifted by the card's seed (APE-157): unshifted, cards
// behind each other up the sun kept the same texels, so layered cards cast
// no denser a shadow than the densest of them. It stays the texel's, not
// hashed as `card_mask` is: the map is only ever seen through the 3x3 filter,
// and any 3x3 block of this dither holds an even spread of thresholds, so
// the filtered shade is smooth, where a hash's would be grainy. A kept
// card's seed is under the share kept (`nrm.y`), so the shift is the seed
// over that share, 0..1.
void ps_leaves_shadow(PSLeafIn i)
{
    float2 leaf;
    float cover = i.nrm.x > 0.5 ? leaf_mean_cover(i.uv, i.card.x, i.card.y) / i.nrm.y : leaf_cover(i.uv, i.card.x, i.card.y, leaf);
    float dither = frac(52.9829189 * frac(dot(i.pos.xy, float2(0.06711056, 0.00583715))) + i.card.y / i.nrm.y);
    clip(cover - dither - 1e-3);
}

// A crown far off seen as a haze (APE-147): a bare broadleaf's twigs, a
// pine's needles or (APE-151) a broadleaf's leaves, round a lump the size of
// the crown (`surface.y` 2; it once
// drew as a solid, dark, six-sided lump on a stick). How much of the pixel
// the twigs or needles cover: as much as a cloud of them would, looked
// through along the eye's chord through the crown, which is longest through
// the middle and nothing at the rim (the lump's normals are the hull's, so
// the chord is about its diameter times n.v; the twigs thin out towards the
// rim faster than that, as n.v to the power 1.5, and fade out over its
// outer reaches, where the coarse lump's facets are), and thicker or thinner
// in clumps a few metres across (`coarse`, the noise at the lump's
// vertices) and of half a metre, so the rim is ragged and the lump's outline
// never shows. Twigs let the sky through even at the
// middle, as the near cards do; needles hardly. Where even the densest
// clump would hardly show (towards the rim) the noise is skipped.
// `footprint`: the pixel's width [m], to fade out clumps under a pixel;
// `clumps`: how dense they are there, 0..1.
// `kind`: the vertex uv.y, 0 twigs, 1 needles, 2 leaves (a broadleaf in
// leaf, APE-151: solid through the middle, the clumps only thinning it;
// towards the rim, over a wider band than the twigs' and needles', the
// clumps break it up, so the lump's eight-sided outline does not show).
// Looked down on (APE-152), the eye sees a crown's top: the twigs spread
// out and up there, a shell of them seen across rather than end on, and
// the crown's rim is its widest, flattest reaches. So the cloud is denser
// the steeper the eye looks down (1 + `HAZE_DOWN` times as dense from 24
// degrees down) and thins out less towards the rim. Looked at level or
// from below, as from the track, it keeps its density: against the sky
// the rim must stay thin. From above, a wood of them reads as a mat of
// twigs, not trunks with wisps round them. Needles and leaves are dense
// enough as they are: thickened, their rims showed the lump's facets.
// The optical depth straight through the middle of a bare crown, of a
// pine's and of a broadleaf's in leaf.
static const float HAZE_TWIGS = 1.0;
static const float HAZE_NEEDLES = 5.0;
static const float HAZE_LEAVES = 8.0;
static const float HAZE_DOWN = 3.0;

float haze_cover(float3 ng, float3 v, float3 p, float footprint, float kind, float coarse, out float clumps)
{
    float chord = saturate(dot(ng, v));
    float down = kind > 0.5 ? 0.0 : saturate(2.5 * v.z);
    bool leaves = kind > 1.5;
    float thin = pow(max(chord, 1e-4), lerp(1.5, 1.0, down)) * smoothstep(0.0, leaves ? 0.5 : lerp(0.3, 0.15, down), chord);
    // The optical depth through the densest clump.
    float most = (leaves ? HAZE_LEAVES : (kind > 0.5 ? HAZE_NEEDLES : HAZE_TWIGS)) * thin * 2.0 * (1.0 + HAZE_DOWN * down);
    clumps = 0.5;
    float depth = 0.0;
    [branch] if (most > 0.03)
    {
        float fine = 0.5;
        [branch] if (footprint < 0.3)
            fine = lerp(noise3(p * 2.0 + 13.0), 0.5, smoothstep(0.12, 0.3, footprint));
        // Value noise keeps near its middle: stretched, so clumps and holes
        // show.
        clumps = saturate(0.5 + 2.0 * (0.6 * coarse + 0.4 * fine - 0.5));
        depth = most * (leaves ? lerp(clumps, 0.3 + 0.7 * clumps, smoothstep(0.35, 0.7, chord)) : clumps);
    }
    return 1.0 - exp(-depth);
}

// The samples of the pixel a haze's `cover` fills (APE-152): that share of
// them, rounded with a dither and turned (`hashed_mask`), the dither
// hashed from where the pixel lands on the crown, in cells of the
// world under a pixel wide (a power of two metres, so a crown's cells only
// change where its distance doubles). The pixel's own dither, as before, is
// the same for every crown: it showed as a fine regular
// stipple round each one, and where crowns stood behind each other they
// filled the same samples, so a wood was no denser than its densest crown.
// Hashed in the world, the twigs read as grain, and crowns behind each
// other fill the gaps the ones in front leave. `footprint`: the pixel's
// width [m]. The cells repeat every 1000 m, as the camera's modulo does.
// They are from 1/4096 m, half a pixel's width a metre from a crown up close
// (`ps_crown`); a haze, from 160 m out, never has pixels under 1/128 m.
uint haze_mask(float cover, float3 p, float footprint)
{
    float level = floor(log2(max(0.5 * footprint, 1.0 / 4096.0)));
    float cell = exp2(level);
    float wrap = 1000.0 / cell;
    float3 c = floor(p / cell);
    c.xy -= wrap * floor(c.xy / wrap);
    uint3 u = (uint3)(int3)c;
    return hashed_mask(cover, pcg(u.x + pcg(u.y + pcg(u.z + pcg((uint)(int)level + 64u)))));
}

struct PSHazeIn
{
    float4 pos : SV_Position;
    float3 wpos : TEXCOORD0;
    float3 nrm : TEXCOORD1;
    float2 uv : TEXCOORD2;
    // Lit at the vertices (`vs_haze`): the light the twigs (or needles)
    // send the eye through the haze, and in `lit.a` its sky light's
    // luminance; the haze's own light.
    float4 lit : TEXCOORD3;
    float3 haze : TEXCOORD4;
    // The coarse clumps' noise (`haze_cover`).
    float coarse : TEXCOORD5;
};

// A hazy crown is lit at its vertices, not its pixels, as the twig cards are
// at their centres (APE-142): lit per pixel as the crowns up close are, its
// pixels (a whole crown's, layered through a wood) cost ten times the twig
// cards they replace. Twigs and needles face every way: the normal leans
// towards the eye, as the cards' do. Diffuse only: rough, dark wood or
// needles hardly mirror the sky. A conifer's needles by the vertex uv.y
// (1), a broadleaf's leaves (2), which let the sun through as a crown's do
// up close. Its boughs and trunk are drawn as the trunks are
// (`ps_lit_scenery`).
PSHazeIn vs_haze(VSColoredIn i)
{
    PSHazeIn o;
    float4 w = mul(world, float4(i.pos, 1.0));
    o.wpos = w.xyz;
    o.pos = mul(view_proj, w);
    float3 ng = normalize(mul((float3x3)world, i.nrm * normal_scale.xyz));
    o.nrm = ng;
    o.uv = i.uv;
    float d = max(length(w.xyz), 1e-3);
    float3 v = -w.xyz / d;
    float3 n = normalize(ng + v * 0.6);
    float3 albedo = base.rgb * i.col;
    float sun = dot(ng, sun_dir.xyz) > 0.0 ? sun_visibility(w.xyz, ng) * cloud_shadow(w.xyz) : 0.0;
    float3 t = exp(-optical_depth(d, w.z));
    float3 direct = albedo / PI * saturate(dot(n, sun_dir.xyz)) * sun_light.rgb * sun;
    float3 ambient = albedo * sky_diffuse(n);
    o.lit = float4((direct + ambient) * t, luminance(ambient * t));
    [branch] if (i.uv.y > 1.5)
        o.lit.rgb += sun_through_leaves(albedo, w.xyz, ng);
    o.haze = inscatter(-v, d);
    o.coarse = noise3_coarse(w.xyz + float3(camera.xy, camera.z));
    return o;
}

float4 ps_haze(PSHazeIn i, out uint coverage : SV_Coverage) : SV_Target
{
    float3 p = i.wpos + float3(camera.xy, camera.z);
    float footprint = length(fwidth(p));
    float3 v = -i.wpos / max(length(i.wpos), 1e-6);
    float clumps;
    float cover = haze_cover(normalize(i.nrm), v, p, footprint, i.uv.y, i.coarse, clumps);
    coverage = haze_mask(cover, p, footprint);
    if (coverage == 0)
        discard;
    // Denser clumps, more twigs in each other's shade.
    float shade = lerp(1.15, 0.85, clumps);
    float3 c = min(i.lit.rgb * shade + i.haze, MAX_RADIANCE);
    return float4(c, saturate(i.lit.a * shade / max(luminance(c), 1e-6)));
}

// A crown's solid masses up close (`shade_crown`, rim cut set), drawn in
// their own pipeline: towards their rim, where the eye looks past a mass's
// edge (a band wandering with the clumps), the gaps between the leaves are
// cut away as the cards' are, and the leaves thinned towards the edge, so
// the outline against the sky is leaves rather than a smooth curve
// (APE-129). Which samples the rim's leaves fill is hashed in the world
// (`haze_mask`, APE-159): the masses stand still in it, as the hazes do.
// With the pixel's own dither, as before, the rim showed the old fine
// regular checker round the cut leaves, and filled the same samples as the
// cards in front of it. Where a leaf is whole, or cut away, the hash does
// not matter: its edge stays as sharp as `shade_crown` cuts it.
float4 ps_crown(PSIn i, out uint coverage : SV_Coverage) : SV_Target
{
    float3 ng = normalize(i.nrm);
    float3 cut;
    float3 p = i.wpos + float3(camera.xy, camera.z);
    float4 c = shade_crown(base.rgb * i.col, base.w, i.wpos, ng, p, i.uv, cut);
    float3 v = -i.wpos / max(length(i.wpos), 1e-6);
    float edge = 1.0 - abs(dot(ng, v)) + 0.3 * (cut.y - 0.5);
    float rim = smoothstep(0.3, 0.4, edge);
    float thin = 0.7 * smoothstep(0.4, 0.7, edge);
    float cover = max(cut.x * step(thin, cut.z), 1.0 - rim);
    // The pixel's width from the camera-relative position: the world one's
    // rounding (to 1/16 mm a thousand metres out) is felt up close.
    float footprint = length(fwidth(i.wpos));
    // Most of a mass is whole: no hash.
    coverage = (1u << MSAA_SAMPLES) - 1u;
    [branch] if (cover < 1.0)
        coverage = haze_mask(cover, p, footprint);
    if (coverage == 0)
        discard;
    return c;
}

// Mirror glass: the mirror's image (drawn from the camera's reflection, so
// already lit and hazed), mirrored left to right, as much as the silvering
// reflects. Image k is rows k / MAX_MIRRORS .. (k + 1) / MAX_MIRRORS. Lamps
// in it stay lamps (their mark, see `shade_detailed`); no sky share (the
// AO round the glass is not the image's).
float4 shade_mirror(float2 uv)
{
    uint w, h;
    mirror_tex.GetDimensions(w, h);
    float k = floor(surface.y + 0.5);
    float slot = h / MAX_MIRRORS;
    float v = clamp(1.0 - uv.y, 0.5 / slot, 1.0 - 0.5 / slot);
    float2 st = float2(1.0 - uv.x, (k + v) / MAX_MIRRORS);
    float4 m = mirror_tex.SampleLevel(linear_clamp, st, 0);
    return float4(min(m.rgb * MIRROR_REFLECTANCE, MAX_RADIANCE), min(m.a, 0.0));
}

// Carbon fibre: a 2x2 twill of tows CARBON_TOW wide in the vertex uv [m],
// each going over two and under two, a step further along each row. A tow
// is rounded across its fibres, so its sheen turns across it (the shading
// normal tilts that way, in the uv's frame on the surface) and the warp
// and weft catch the light differently; where a tow dips under its
// neighbours it is shaded a little. All of it under the clearcoat, and
// faded to the weave's average once a tow is under a couple of pixels.
static const float CARBON_TOW = 0.003;

float4 shade_carbon(float3 col, float roughness, float clearcoat, float2 uv, float3 wpos, float3 nrm)
{
    float3 ng = normalize(nrm);
    float2 t = uv / CARBON_TOW;
    float2 cell = floor(t);
    float2 f = t - cell;
    float k = cell.x + cell.y;
    k -= 4.0 * floor(k / 4.0);
    bool warp = k < 2.0;
    float2 fw = fwidth(t);
    float weave = 1.0 - smoothstep(0.25, 0.6, max(fw.x, fw.y));
    float across = (warp ? f.y : f.x) * 2.0 - 1.0;
    float along = warp ? f.x : f.y;
    // The uv's directions on the surface (cotangent frame).
    float3 dp1 = ddx(wpos);
    float3 dp2 = ddy(wpos);
    float2 duv1 = ddx(uv);
    float2 duv2 = ddy(uv);
    float3 dp2perp = cross(dp2, ng);
    float3 dp1perp = cross(ng, dp1);
    float3 tu = dp2perp * duv1.x + dp1perp * duv2.x;
    float3 tv = dp2perp * duv1.y + dp1perp * duv2.y;
    float s = rsqrt(max(max(dot(tu, tu), dot(tv, tv)), 1e-30));
    float3 side = (warp ? tv : tu) * s;
    float3 ns = normalize(ng + side * (0.5 * across * weave));
    float dip = smoothstep(0.0, 0.2, along) * smoothstep(0.0, 0.2, 1.0 - along);
    float3 albedo = col * lerp(1.0, (warp ? 1.2 : 0.8) * lerp(0.65, 1.0, dip), weave);
    float occlusion = lerp(1.0, lerp(0.7, 1.0, dip), weave);
    return shade_detailed(albedo, roughness, 0.0, clearcoat, float3(0.0, 0.0, 0.0), wpos, ng, ns, occlusion);
}

// Brushed and turned metal (APE-118). The grain runs along one of the
// mesh's own axes (brushed) or in circles round it through the mesh's
// origin (turned), both read from the draw's `world` matrix, so no
// tangents in the vertices. The axis is z, or x or y for `axis` 1 or 2
// (`GrainAxis` in lib.rs: steps round the cycle z -> x -> y, so the other
// two stay a right-handed pair across it). The grain's lines (BRUSH_GRAIN apart, and coarser streaks)
// vary the roughness and colour a little, faded out under a pixel; the
// highlight is anisotropic GGX, narrow along the grain and wide across it,
// and the sky's reflection is bent the same way (a normal turned towards
// the eye about the grain, as on a fine cylinder).
static const float BRUSH_GRAIN = 0.0003;

float brush_hash(float2 c)
{
    float2 p = frac(c * float2(0.1031, 0.1030) + 0.37);
    p += dot(p, p.yx + 33.33);
    return frac((p.x + p.y) * p.x);
}

// Value noise over the grain's cross coordinates, in -0.5..0.5, faded to 0
// where its cells are under a pixel.
float brush_noise(float2 q)
{
    float2 i = floor(q);
    float2 f = q - i;
    f = f * f * (3.0 - 2.0 * f);
    float a = lerp(brush_hash(i), brush_hash(i + float2(1, 0)), f.x);
    float b = lerp(brush_hash(i + float2(0, 1)), brush_hash(i + float2(1, 1)), f.x);
    float2 fw = fwidth(q);
    return (lerp(a, b, f.y) - 0.5) * (1.0 - smoothstep(0.3, 0.9, max(fw.x, fw.y)));
}

// The GGX distribution with roughness `at` along the tangent and `ab`
// along the bitangent (h in the tangent frame: tdh, bdh, ndh).
float ggx_aniso_d(float tdh, float bdh, float ndh, float at, float ab)
{
    float3 v = float3(ab * tdh, at * bdh, at * ab * ndh);
    float w = at * ab / dot(v, v);
    return at * ab * w * w / PI;
}

// Height-correlated Smith visibility for the same.
float smith_aniso_v(float at, float ab, float3 tbn_v, float3 tbn_l)
{
    float gv = tbn_l.z * length(float3(at * tbn_v.x, ab * tbn_v.y, tbn_v.z));
    float gl = tbn_v.z * length(float3(at * tbn_l.x, ab * tbn_l.y, tbn_l.z));
    return 0.5 / max(gv + gl, 1e-5);
}

float4 shade_brushed(bool turned, float3 col, float roughness, float metallic, float anisotropy, float axis, float3 emitted, float3 wpos, float3 nrm)
{
    float3 ng = normalize(nrm);
    // The mesh's axes and origin, camera-relative (`world` scales each
    // axis; the directions are its columns), turned round so az is the
    // grain's axis.
    float3 ax = normalize(float3(world._m00, world._m10, world._m20));
    float3 ay = normalize(float3(world._m01, world._m11, world._m21));
    float3 az = normalize(float3(world._m02, world._m12, world._m22));
    if (axis > 0.5)
    {
        // About x: (y, z, x); about y: (z, x, y).
        float3 x = ax, y = ay, z = az;
        bool about_y = axis > 1.5;
        ax = about_y ? z : y;
        ay = about_y ? x : z;
        az = about_y ? y : x;
    }
    float3 p = wpos - float3(world._m03, world._m13, world._m23);
    // The grain's direction and the coordinates across it [m].
    float3 radial = p - az * dot(p, az);
    float r = length(radial);
    float3 grain = turned ? cross(az, radial) / max(r, 1e-6) : az;
    float2 across = turned ? float2(r, dot(p, az)) : float2(dot(p, ax), dot(p, ay));
    float g = 0.65 * brush_noise(across / BRUSH_GRAIN) + 0.35 * brush_noise(across / (12.0 * BRUSH_GRAIN));
    float3 albedo = col * (1.0 + 0.25 * g);
    roughness = clamp(roughness * (1.0 + 0.6 * g), 0.03, 1.0);

    float distance = length(wpos);
    float3 v = -wpos / max(distance, 1e-6);
    float3 l = sun_dir.xyz;
    float facing = dot(ng, l) > 0.0 ? 1.0 : 0.0;
    float sun = (facing > 0.0 ? sun_visibility(wpos, ng) : 1.0) * cloud_shadow(wpos);
    float3 n = normalize(ng + v * (saturate(-dot(ng, v)) + 1e-3));
    // The grain in the surface; isotropic where it runs into the surface
    // (a tube's end) or round a point (a turned face's centre).
    float3 t = grain - n * dot(n, grain);
    float lt = length(t);
    float k = anisotropy * saturate(4.0 * lt) * (turned ? saturate(r / 0.002) : 1.0);
    t = lt > 1e-4 ? t / lt : normalize(cross(n, abs(n.z) < 0.9 ? float3(0.0, 0.0, 1.0) : float3(1.0, 0.0, 0.0)));
    float3 b = cross(n, t);
    float a = roughness * roughness;
    float at = max(a * (1.0 - k), 1e-3);
    float ab = max(a * (1.0 + k), 1e-3);
    float3 f0 = lerp(float3(0.04, 0.04, 0.04), albedo, metallic);
    float3 diffuse = albedo * (1.0 - metallic);

    // Sun.
    float3 h = normalize(l + v);
    float3 tv = float3(dot(t, v), dot(b, v), max(dot(n, v), 1e-4));
    float3 tl = float3(dot(t, l), dot(b, l), saturate(dot(n, l)));
    float3 f = fresnel(f0, saturate(dot(v, h)));
    float spec = ggx_aniso_d(dot(t, h), dot(b, h), saturate(dot(n, h)), at, ab) * smith_aniso_v(at, ab, tv, tl);
    float3 direct = (diffuse / PI * (1.0 - f) + spec * f) * tl.z * facing * sun_light.rgb * sun;

    // Sky, reflected about a normal bent towards the eye round the grain.
    float3 bent = normalize(lerp(n, normalize(v - t * dot(v, t) + n * 1e-3), k * saturate(3.0 * roughness)));
    float3 refl = reflect(-v, bent);
    float horizon = saturate(1.0 + 1.2 * dot(refl, ng));
    float2 env = env_brdf(roughness, tv.z);
    float3 sp = f0 * env.x + env.y;
    float3 ambient = diffuse * sky_diffuse(ng) * (1.0 - sp) + sky_specular(refl, roughness) * sp * horizon * horizon;

    // A hot part's glow (`emitted`: a brake disc, APE-222) marks itself as
    // a lamp does (`shade_detailed`).
    float3 tr;
    float3 c = min(aerial(direct + ambient + emitted, wpos, tr), MAX_RADIANCE);
    float total = max(luminance(c), 1e-6);
    float lamp = saturate(luminance(emitted * tr) / total);
    if (lamp > 0.0)
        return float4(c, -lamp);
    return float4(c, saturate(luminance(ambient * tr) / total));
}

// Textured meshes (APE-183, `MeshTextures` in mesh_textures.rs): glTF's
// metallic-roughness images by the vertex uv, the layer of each slot in
// `surface.yzw` (-1: none). The base colour multiplies the material's and
// the vertex colour, the orm image's roughness (g) and metalness (b) the
// material's, its occlusion (r) the sky's light; the normal image is in
// the tangent frame the uv draw on the surface (x along +u, y up the
// image, i.e. along -v, as glTF and Blender have it), so the vertices
// carry no tangents. The clearcoat stays the material's.
float4 shade_textured(float3 col, float roughness, float metallic, float clearcoat, float3 emitted, float2 uv, float3 wpos, float3 nrm)
{
    float3 ng = normalize(nrm);
    float3 albedo = col;
    float occlusion = 1.0;
    float3 ns = ng;
    if (surface.y >= 0.0)
        albedo *= mesh_color_tex.Sample(aniso_wrap, float3(uv, surface.y)).rgb;
    if (surface.z >= 0.0)
    {
        float3 orm = mesh_orm_tex.Sample(aniso_wrap, float3(uv, surface.z)).rgb;
        occlusion = orm.r;
        roughness *= orm.g;
        metallic *= orm.b;
    }
    if (surface.w >= 0.0)
    {
        float2 t = mesh_normal_tex.Sample(aniso_wrap, float3(uv, surface.w)) * 2.0 - 1.0;
        // The uv's directions on the surface (cotangent frame, as for the
        // carbon's weave).
        float3 dp1 = ddx(wpos);
        float3 dp2 = ddy(wpos);
        float2 duv1 = ddx(uv);
        float2 duv2 = ddy(uv);
        float3 dp2perp = cross(dp2, ng);
        float3 dp1perp = cross(ng, dp1);
        float3 tu = dp2perp * duv1.x + dp1perp * duv2.x;
        float3 tv = dp2perp * duv1.y + dp1perp * duv2.y;
        // These are the uv's gradients times dot(ng, dp1 x dp2), which is
        // negative for a face towards the eye (Direct3D's screen y runs
        // down): undo that sign, or every tilt comes out reversed.
        float s = rsqrt(max(max(dot(tu, tu), dot(tv, tv)), 1e-30)) * (dot(ng, cross(dp1, dp2)) < 0.0 ? -1.0 : 1.0);
        float z = sqrt(saturate(1.0 - dot(t, t)));
        ns = normalize(tu * (s * t.x) - tv * (s * t.y) + ng * z);
    }
    return shade_detailed(albedo, roughness, metallic, clearcoat, emitted, wpos, ng, ns, occlusion);
}

// A lit mesh or box of one of `kinds` (a constant: `LIT_*`), by its
// material's detail kind.
float4 shade_lit(PSIn i, uint kinds)
{
    uint kind = (uint)(surface.x + 0.5);
    uint left = kinds;
    if (of_kinds(left, kind, KIND(DETAIL_MIRROR)))
        return shade_mirror(i.uv);
    left &= ~KIND(DETAIL_MIRROR);
    if (of_kinds(left, kind, KIND(DETAIL_CARBON)))
        return shade_carbon(base.rgb * i.col, base.w, normal_scale.w, i.uv, i.wpos, i.nrm);
    left &= ~KIND(DETAIL_CARBON);
    if (of_kinds(left, kind, KIND(DETAIL_BRUSHED) | KIND(DETAIL_TURNED)))
        return shade_brushed(kind == DETAIL_TURNED, base.rgb * i.col, base.w, emissive.w, surface.y, surface.z, emissive.rgb, i.wpos, i.nrm);
    left &= ~(KIND(DETAIL_BRUSHED) | KIND(DETAIL_TURNED));
    if (of_kinds(left, kind, KIND(DETAIL_TEXTURED)))
        return shade_textured(base.rgb * i.col, base.w, emissive.w, normal_scale.w, emissive.rgb, i.uv, i.wpos, i.nrm);
    left &= ~KIND(DETAIL_TEXTURED);
    if (of_kinds(left, kind, KIND(DETAIL_FOLIAGE)))
        return shade_foliage(base.rgb * i.col, base.w, i.wpos, i.nrm, i.uv);
    left &= ~KIND(DETAIL_FOLIAGE);
    if (of_kinds(left, kind, ~KIND(DETAIL_NONE)))
        return shade_surface(left & ~KIND(DETAIL_NONE), kind, base.rgb * i.col, base.w, i.uv, i.wpos, i.nrm);
    return shade(base.rgb * i.col, base.w, emissive.w, normal_scale.w, emissive.rgb, i.wpos, i.nrm);
}

// The lit entry points, one per draw group (`LIT_*`).
float4 ps_lit_plain(PSIn i) : SV_Target { return shade_lit(i, LIT_PLAIN); }
float4 ps_lit_car(PSIn i) : SV_Target { return shade_lit(i, LIT_CAR); }
float4 ps_lit_scenery(PSIn i) : SV_Target { return shade_lit(i, LIT_SCENERY); }
float4 ps_lit_track(PSIn i) : SV_Target { return shade_lit(i, LIT_TRACK); }
float4 ps_lit_terrain(PSIn i) : SV_Target { return shade_lit(i, LIT_TERRAIN); }
float4 ps_lit_grass(PSIn i) : SV_Target { return shade_lit(i, LIT_GRASS); }

// Anti-aliased grid lines: 1 where p is within width/2 of a multiple of spacing.
// Lines fade out as they crowd together (several per pixel near the horizon),
// which would otherwise alias into a bright shimmering band.
float grid_lines(float2 p, float spacing, float width)
{
    float2 d = abs(frac(p / spacing + 0.5) - 0.5) * spacing;
    float2 aa = max(fwidth(p), 1e-4);
    float2 l = 1.0 - saturate((d - 0.5 * width) / aa);
    float2 fade = 1.0 - saturate(aa * 6.0 / spacing);
    return max(l.x * fade.x, l.y * fade.y);
}

// The ground beyond the track: mown grass, or on the proving ground
// asphalt paving with a survey grid for judging speed.
float4 ps_ground(PSIn i) : SV_Target
{
    float3 up = float3(0.0, 0.0, 1.0);
    if (camera.w < 0.5)
        return shade_surface(KIND(DETAIL_GRASS), DETAIL_GRASS, float3(0.066, 0.09, 0.026), 0.95, float2(0.0, 0.0), i.wpos, up);
    Footprint f;
    f.p = world_xy(i.wpos);
    f.dx = ddx(f.p);
    f.dy = ddy(f.p);
    float distance = length(i.wpos);
    float fine = grid_lines(f.p, 1.0, 0.03) * saturate(1.0 - distance / 80.0);
    float coarse = grid_lines(f.p, 10.0, 0.12);
    float3 tone = float3(0.08, 0.08, 0.085);
    tone = lerp(tone, tone * 1.6, fine);
    tone = lerp(tone, float3(0.62, 0.62, 0.62), coarse);
    float4 m = macro_noise(f.p);
    Texel t = asphalt(f, float2(0.0, 0.0), tone, 0.8, m);
    float3 ns = detail_normal(up, t.nxy, 1.0 - coarse);
    float occlusion = lerp(1.0, t.cavity, 0.6);
    [branch] if (weather.x > 0.0)
        wet_surface(t, ns, occlusion, up, water_at(m.w + 0.25 * (1.0 - t.cavity), 0.0), 0.55, 0.22, f.p);
    float4 c = shade_detailed(t.albedo, t.roughness, 0.0, 0.0, float3(0.0, 0.0, 0.0), i.wpos, up, ns, occlusion);
    if (weather.x > 0.0)
        c.a = scene_alpha(c.a, t.roughness);
    return c;
}

// Skid marks: rubber blended over the surface, in streaks along the mark
// (the tread), fading at its edges and with its opacity, and lit like the
// surface it lies on (the quad's own normal, from its derivatives).
struct VSDecalIn
{
    float3 pos : POSITION;
    float2 uv : TEXCOORD; // x: across, 0 (left) .. 1; y: distance along [m]
    float opacity : OPACITY;
};

struct PSDecalIn
{
    float4 pos : SV_Position;
    float3 wpos : TEXCOORD0;
    float2 uv : TEXCOORD1;
    float opacity : TEXCOORD2;
};

PSDecalIn vs_decal(VSDecalIn i)
{
    PSDecalIn o;
    float4 w = mul(world, float4(i.pos, 1.0));
    o.wpos = w.xyz;
    o.pos = mul(view_proj, w);
    o.uv = i.uv;
    o.opacity = i.opacity;
    return o;
}

float hash1(float x)
{
    return frac(sin(x * 127.1 + 311.7) * 43758.5453);
}

// Smooth 1D value noise, 0..1.
float noise1(float x)
{
    float i = floor(x);
    float f = x - i;
    f = f * f * (3.0 - 2.0 * f);
    return lerp(hash1(i), hash1(i + 1.0), f);
}

// Rubber from a skid mark (the alpha blends it over the surface; the
// surface's sky-light share in alpha is left as it is).
float4 ps_decal(PSDecalIn i) : SV_Target
{
    float3 n = normalize(cross(ddx(i.wpos), ddy(i.wpos)));
    if (n.z < 0.0)
        n = -n;
    float across = i.uv.x;
    float streaks = 0.75 + 0.25 * noise1(across * 13.0) * (0.7 + 0.3 * noise1(across * 41.0 + 7.0));
    float edges = smoothstep(0.0, 0.1, across) * smoothstep(1.0, 0.9, across);
    float along = 0.85 + 0.15 * noise1(i.uv.y * 0.9 + across * 3.0);
    float alpha = saturate(i.opacity * streaks * edges * along);
    float4 c = shade(float3(0.012, 0.012, 0.013), 0.55, 0.0, 0.0, float3(0.0, 0.0, 0.0), i.wpos, n);
    return float4(c.rgb, alpha);
}

// ---------------------------------------------------------------------------
// Full-screen passes: one triangle covering the viewport, drawn once per view
// with `world` = the inverse of the view's `view_proj`.

struct PSFull
{
    float4 pos : SV_Position;
    float2 ndc : TEXCOORD0;
};

// At depth 0 (reverse-Z: infinitely far), so the sky pass's depth test keeps
// it behind everything drawn.
PSFull vs_fullscreen(uint id : SV_VertexID)
{
    PSFull o;
    float2 t = float2((id << 1) & 2, id & 2);
    o.ndc = t * float2(2.0, -2.0) + float2(-1.0, 1.0);
    o.pos = float4(o.ndc, 0.0, 1.0);
    return o;
}

// Camera-relative world position of the point at normalised device
// coordinates `ndc` and (reverse-Z) depth `depth`.
float3 unproject(float2 ndc, float depth)
{
    float4 p = mul(world, float4(ndc, depth, 1.0));
    return p.xyz / p.w;
}

// The sky behind everything: the clear sky, the clouds in front of it and
// the sun's disc (anti-aliased at its rim, hidden by cloud). Below the
// horizon, where the ground quad ends, the sky at the horizon.
float4 ps_sky(PSFull i) : SV_Target
{
    float3 d = normalize(unproject(i.ndc, 1.0));
    float3 c = clear_sky(d);
    // Where the ray meets the cloud layer, and how far that moves per
    // pixel (worked out everywhere, for the gradients).
    float t = layer_distance(max(d.z, 0.002));
    float2 p = cloud_where.xy + d.xy * t;
    float through;
    c = shade_clouds(c, d, t, p, ddx(p), ddy(p), through);
    float cos_gamma = dot(d, sun_dir.xyz);
    float edge = max(fwidth(cos_gamma), 1e-7);
    c += sun_disc.rgb * smoothstep(sun_disc.w - edge, sun_disc.w + edge, cos_gamma) * through;
    return float4(min(c, MAX_RADIANCE), 0.0);
}

// Screen-space ambient occlusion: how much of the sky a point's
// surroundings hide, from the depth buffer (sample 0 of each 2x2 block's
// top-left pixel, copied to half resolution by `ps_ao_depth` first: small
// and single-sampled, so the scattered taps stay in cache), at half
// resolution (one texel per 2x2 pixels; the composite upsamples). A
// disk of samples, 0.8 m in radius in the world (fewer pixels further away,
// capped near the eye), each occluding by the cosine between the normal
// and the direction to the surface it lands on, fading with distance. A
// 4x4 rotation pattern spreads 12 samples over 192 directions; the
// composite's 4x4 blur averages it away. Writes the occlusion and the
// view depth (for that blur). What it costs is where the taps land, not
// the arithmetic: neighbouring texels turn their disks differently, so the
// far taps scatter over a wide window of the depth and miss the cache
// (5760x1080: 0.165 ms with the disk capped at 160 pixels, 0.07 ms at 40),
// hence the mips below (APE-117).
static const int AO_SAMPLES = 12;
static const float AO_RADIUS = 0.8;
static const float AO_MAX_PIXELS = 160.0;
static const float AO_STRENGTH = 3.5;
// The AO depth's mips (d3d12.rs `AO_DEPTH_MIPS`), and how far out [half-
// resolution texels, log2] a tap stays on the finest: beyond, each
// doubling of the distance takes the next mip (as SAO: McGuire et al.,
// "Scalable Ambient Obscurance", 2012), so the far taps, scattered in
// every direction by the rotation pattern, stay in cache.
static const float AO_DEPTH_MIPS = 4.0;
static const float AO_LOG_NEAR_TEXELS = 4.0;
static const float BAYER[16] = { 0, 8, 2, 10, 12, 4, 14, 6, 3, 11, 1, 9, 15, 7, 13, 5 };
// The near plane (lib.rs `NEAR`): with reverse-Z and an infinite far plane,
// every view's depth buffer holds NEAR / view depth.
static const float NEAR = 0.05;

float3 position_at(float2 px, float depth)
{
    float2 ndc = float2((px.x - base.x) / base.z * 2.0 - 1.0, 1.0 - (px.y - base.y) / base.w * 2.0);
    return unproject(ndc, depth);
}

// The half-resolution depth at full-resolution pixel `px` (clamped to the
// view), and where that texel's pixel is.
float half_depth(float2 px, out float3 at)
{
    px = clamp(px, base.xy + 0.5, base.xy + base.zw - 0.5);
    int2 t = int2(px) / 2;
    float d = ao_depth_tex.Load(int3(t, 0));
    at = position_at(float2(t) * 2.0 + 0.5, d);
    return d;
}

float3 neighbour(float2 px)
{
    float3 at;
    half_depth(px, at);
    return at;
}

// The depth the AO reads: each 2x2 block's top-left pixel's, sample 0.
float ps_ao_depth(float4 half_pos : SV_Position) : SV_Target
{
    return LOAD_DEPTH(int2(floor(half_pos.xy) * 2.0));
}

// Its mips, for the AO's far taps: each block's top-left pixel's depth as
// well (`surface.x` full-resolution pixels to the texel), straight from the
// depth buffer. A point, not an average: an average of a car's edge and the
// track behind it is a surface that is not there.
float ps_ao_depth_mip(float4 pos : SV_Position) : SV_Target
{
    return LOAD_DEPTH(int2(floor(pos.xy)) * int(surface.x));
}

// Where the AO's taps land, cheaply: on the near plane (depth 1 holds
// view depth NEAR) a point is an affine function of its pixel, and any
// point is that one scaled by its view depth over NEAR, i.e. by 1 / depth.
// `r0` is pixel `px0`'s point on the near plane, `rx` and `ry` the step
// one pixel right and down; a tap costs two multiply-adds and a divide
// instead of a 4x4 unprojection (APE-117).
struct NearPlane
{
    float2 px0;
    float3 r0, rx, ry;
};

NearPlane near_plane(float2 px)
{
    NearPlane p;
    p.px0 = px;
    p.r0 = position_at(px, 1.0);
    p.rx = position_at(px + float2(1.0, 0.0), 1.0) - p.r0;
    p.ry = position_at(px + float2(0.0, 1.0), 1.0) - p.r0;
    return p;
}

// The AO depth's texel under full-resolution pixel `px` in mip `mip`
// (each texel the top-left pixel of a block 2 << mip pixels wide), kept to
// texels whose pixel is in the view (on the triple screens a texel can
// straddle two): its depth, and where it is (`at`).
float tap_depth(NearPlane p, float2 px, uint mip, out float3 at)
{
    uint shift = mip + 1;
    int2 lo = (int2(base.xy) + (int(1) << shift) - 1) >> shift;
    int2 hi = (int2(base.xy + base.zw) >> shift) - 1;
    int2 t = clamp(int2(px) >> shift, lo, hi);
    float d = ao_depth_tex.Load(int3(t, mip));
    float2 o = float2(t << shift) + 0.5 - p.px0;
    at = (p.r0 + o.x * p.rx + o.y * p.ry) / max(d, 1e-12);
    return d;
}

float2 ps_ao(float4 half_pos : SV_Position) : SV_Target
{
    // The top-left pixel of this texel's 2x2 block, in full resolution
    // (`base` is the view's full-resolution viewport).
    float2 px = floor(half_pos.xy) * 2.0 + 0.5;
    float d = ao_depth_tex.Load(int3(int2(half_pos.xy), 0));
    if (d <= 0.0)
        return float2(1.0, 1e6); // sky
    NearPlane np = near_plane(px);
    float3 c = np.r0 / d;
    float depth = NEAR / d;
    // Normal from the neighbouring texels on the flatter side of each axis,
    // so it does not bend across an edge. On the view's edge the texel past
    // it is not there (its tap clamps onto this texel): the other side,
    // decided on the texels, not on a length that comes out zero or the
    // rounding of `tap_depth` against `c` (that made a normal of nothing,
    // and each view's border shaded as the compiler happened to round,
    // APE-405).
    float3 l, r, u, b;
    tap_depth(np, px - float2(2.0, 0.0), 0, l);
    tap_depth(np, px + float2(2.0, 0.0), 0, r);
    tap_depth(np, px - float2(0.0, 2.0), 0, u);
    tap_depth(np, px + float2(0.0, 2.0), 0, b);
    int2 t = int2(half_pos.xy);
    int2 lo = (int2(base.xy) + 1) >> 1;
    int2 hi = (int2(base.xy + base.zw) >> 1) - 1;
    // `and`, `or`: both sides, no branch (HLSL 2021's `&&` and `||`
    // branch, and cost the AO pass 3 %).
    bool use_r = and(t.x < hi.x, or(t.x <= lo.x, dot(r - c, r - c) < dot(c - l, c - l)));
    bool use_b = and(t.y < hi.y, or(t.y <= lo.y, dot(b - c, b - c) < dot(c - u, c - u)));
    float3 dx = use_r ? r - c : c - l;
    float3 dy = use_b ? b - c : c - u;
    float3 n = normalize(cross(dx, dy));
    if (dot(n, c) > 0.0)
        n = -n;
    float pixels_per_metre = 0.5 * base.w * length(view_proj[1].xyz) / depth;
    float radius = min(AO_RADIUS * pixels_per_metre, AO_MAX_PIXELS);
    if (radius < 1.5)
        return float2(1.0, depth);
    float world_radius = radius / pixels_per_metre;
    float inv_r2 = 1.0 / (world_radius * world_radius);
    // 4x4 ordered (Bayer) pattern of starting angles, over the AO texels:
    // the spiral of taps (golden angle apart, constants once unrolled)
    // turned by it.
    uint2 q = uint2(half_pos.xy) & 3;
    float angle = (BAYER[q.y * 4 + q.x] + 0.5) / 16.0 * 2.0 * PI;
    float2 turn = float2(cos(angle), sin(angle)) * radius;
    // log2 of the radius in half-resolution texels.
    float log_radius = log2(0.5 * radius);
    float occlusion = 0.0;
    [unroll] for (int k = 0; k < AO_SAMPLES; ++k)
    {
        float t = (k + 0.5) / AO_SAMPLES;
        float2 g = float2(cos(k * 2.39996), sin(k * 2.39996)) * t; // golden angle
        float2 s = px + float2(turn.x * g.x - turn.y * g.y, turn.y * g.x + turn.x * g.y);
        // The further out, the coarser the mip: a tap AO_NEAR_TEXELS or
        // more out reads a mip whose texels are as far apart, relatively,
        // as the half resolution's are at that distance (log2(t) is a
        // constant once unrolled).
        uint mip = (uint)clamp(log_radius + log2(t) - AO_LOG_NEAR_TEXELS + 1.0, 0.0, AO_DEPTH_MIPS - 1.0);
        float3 at;
        float sd = tap_depth(np, s, mip, at);
        if (sd <= 0.0)
            continue;
        float3 w = at - c;
        float ww = dot(w, w);
        float cosine = dot(w, n) * rsqrt(ww + 1e-6);
        occlusion += saturate(cosine - 0.15) * saturate(1.0 - ww * inv_r2);
    }
    return float2(saturate(1.0 - AO_STRENGTH * occlusion / AO_SAMPLES), depth);
}

// Screen-space reflections on wet ground (APE-110), from the AO's depth
// copy, at its columns and every other one of its rows (APE-122: d3d12.rs
// `ssr_size`; the streaks below are taller than that): for a texel whose
// scene alpha says it is wet and smooth enough (`scene_alpha`), the
// reflected ray is marched through the depth in screen space, where the
// reverse-Z depth (NEAR / view depth) runs linearly along it, first in
// SSR_STEPS steps
// that grow with the square of the distance (fine near the surface, where
// a tyre meets its reflection), then halved SSR_REFINE times about the
// first step that went behind the scene. The ray stays in its own view's
// rectangle (`base`): on the triple screens each column is its own
// frustum. Where it hits, what the scene shows there replaces the sky the
// surface was shaded with: the pass writes that change (hit minus sky,
// times the specular reflectance, the haze's transmittance and how sure the
// hit is), which the composite adds; where it misses, the sky stays. A
// rough surface tilts each texel's ray at random by about its lobe's
// width (mostly up and down), and the streaks (`ps_ssr_streak`) and the
// composite's blur average that into a blurred, streaked reflection.
// Writes the change and the view depth (negative where there is none).
static const int SSR_STEPS = 16;
static const int SSR_REFINE = 4;
// How far a ray goes [m]: beyond, its steps grow too coarse to find a thin
// tree reliably (150 m left puddles checkered with hits and misses).
static const float SSR_MAX_DISTANCE = 80.0;
static const float SSR_START = 3.0;          // pixels
static const int SSR_BATCH = 4;              // steps fetched together
// The spread of the rain rings' tilt (`ripples`) where they are finer than
// a pixel: uniform over +-half this per axis has their RMS slope, 0.025 per
// axis in full rain.
static const float RIPPLE_SPREAD = 0.088;

// The reflection passes' constants (`surface`, APE-140): x the frame's
// number (mod 64: the rays' jitter changes from frame to frame), y which
// of each texel's two half-resolution rows is marched this frame, z 1 =
// the last frame's reflections can be blended in (`view_proj` then holds
// the last frame's, moved by the camera's move), w 1 = this frame's go to
// `ssr_b_tex` and the last frame's are in `ssr_tex` (0: the other way
// round). The composite reads `surface.z` for w.
uint ssr_frame() { return (uint)surface.x; }

// The half-resolution texel a reflection texel marches this frame.
int2 marched_texel(int2 texel)
{
    return texel * int2(1, 2) + int2(0, (int)surface.y);
}

// The depth (NEAR / view depth) the march sees at full-resolution pixel
// `s` in mip `mip` of the AO depth, kept to texels whose pixel is in the
// view (as `tap_depth`).
float march_depth(float2 s, uint mip)
{
    uint shift = mip + 1;
    int2 lo = (int2(base.xy) + (int(1) << shift) - 1) >> shift;
    int2 hi = (int2(base.xy + base.zw) >> shift) - 1;
    return ao_depth_tex.Load(int3(clamp(int2(s) >> shift, lo, hi), mip));
}

// Whether a ray at view depth `z_ray` has gone behind the scene of depth
// `scene` by no more than `thickness` [m].
bool behind(float scene, float z_ray, float thickness)
{
    float z_scene = NEAR / max(scene, 1e-12);
    return z_scene < z_ray * 0.998 && z_ray - z_scene < thickness;
}

// Full-resolution pixel of a clip-space point in the view `base`.
float2 clip_to_px(float4 h)
{
    float2 ndc = h.xy / h.w;
    return base.xy + float2(0.5 + 0.5 * ndc.x, 0.5 - 0.5 * ndc.y) * base.zw;
}

float4 ps_ssr(float4 half_pos : SV_Position) : SV_Target
{
    const float4 none = float4(0.0, 0.0, 0.0, -1.0);
    // A marched texel: a half-resolution column, every other row of it
    // (`ssr_size` in d3d12.rs), the one row this frame and the other the
    // next (`ps_ssr_streak` blends the frames).
    int2 texel = int2(half_pos.xy);
    int2 half_texel = marched_texel(texel);
    float2 px = float2(half_texel) * 2.0 + 0.5;
    float d = ao_depth_tex.Load(int3(half_texel, 0));
    if (d <= 0.0)
        return none; // sky
    float level = decode_alpha(LOAD_HDR(int2(px), 0).a).x;
    if (level < 0.5)
        return none;
    float roughness = (1.0 - level / SSR_LEVELS) * SSR_ROUGHNESS;
    float3 c = position_at(px, d);
    float depth = NEAR / d;
    float distance = length(c);
    float3 v = -c / distance;
    // The surface's normal from the neighbouring texels (as the AO's).
    float3 l = neighbour(px - float2(2.0, 0.0)), rt = neighbour(px + float2(2.0, 0.0));
    float3 u = neighbour(px - float2(0.0, 2.0)), b = neighbour(px + float2(0.0, 2.0));
    float3 dx = dot(rt - c, rt - c) < dot(c - l, c - l) ? rt - c : c - l;
    float3 dy = dot(b - c, b - c) < dot(c - u, c - u) ? b - c : c - u;
    float3 n = normalize(cross(dx, dy));
    if (dot(n, v) < 0.0)
        n = -n;
    float ndv = max(dot(n, v), 1e-4);
    // Rain rings in a puddle (APE-140) tilt its normal as the shading does
    // (`wet_surface`): the rings it draws (`ripples`, fading out as they
    // grow finer than a pixel) tilt the sky it was shaded with and the
    // ray; those it cannot draw tilt the ray alone, at random by their
    // slopes' spread, which the blur and the frames average into a rippled
    // smear. A puddle is the smoothest wet ground (`wet_surface`: 0.03,
    // level 14); a wet line is level 12, plain wet asphalt about 7.
    uint frame = ssr_frame();
    float3 n_sky = n, n_ray = n;
    float puddle = saturate((level - 11.5) / 2.5);
    [branch] if (weather.y > 0.0 && puddle > 0.0)
    {
        // The pixel's footprint on the ground [m], as `ddy` of the
        // shading's world xy.
        float footprint = length(position_at(px + float2(0.0, 1.0), d) - c) / max(ndv, 0.05);
        float2 seen = ripples(world_xy(c), footprint);
        float unseen = smoothstep(0.004, 0.015, footprint);
        float2 g = hash2(uint2(texel) + uint2(7919u, 4096u * frame + 1031u)) - 0.5;
        n_sky = normalize(n + float3(seen * puddle, 0.0));
        n_ray = normalize(n + float3((seen + g * (RIPPLE_SPREAD * weather.y * unseen)) * puddle, 0.0));
    }
    float3 r = reflect(-v, n_sky);
    float3 r_ray = reflect(-v, n_ray);
    // How much of the sky the surface reflects along r, as shaded: GGX's
    // directional albedo for water's F0, dimmed by the haze to the eye.
    float2 ab = env_brdf(roughness, ndv);
    float3 weight = (0.04 * ab.x + ab.y) * exp(-optical_depth(distance, c.z));
    // Blur: the ray tilted at random by about the lobe's width, three
    // times as far up and down (`t2`, in the plane of incidence) as
    // sideways (`t1`): seen at a glancing angle a rough surface's lobe is
    // drawn out towards the eye, which is what streaks a wet road's
    // reflections (`ps_ssr_streak` averages the tilts into the streaks,
    // and the frames' different tilts together).
    float2 h = hash2(uint2(texel) + uint2(0u, 4096u * frame));
    float3 t1 = normalize(cross(r_ray, n) + 1e-6);
    float3 t2 = cross(r_ray, t1);
    float lobe = 1.5 * roughness * roughness;
    float3 ray = normalize(r_ray + (t1 * ((h.x - 0.5) * 0.7) + t2 * ((h.y - 0.5) * 2.0)) * (2.0 * lobe));
    if (dot(ray, n) < 0.02)
        ray = dot(r_ray, n) < 0.02 ? reflect(-v, n) : r_ray;

    // The ray in clip space, its far end kept in front of the near plane;
    // then in pixels and 1 / view depth, cut where it leaves the view.
    float4 h0 = mul(view_proj, float4(c, 1.0));
    float4 dh = mul(view_proj, float4(ray, 0.0));
    // No further than a rough surface's blur lets anything show (below).
    float len = min(SSR_MAX_DISTANCE, 6.0 / max(roughness * roughness, 1e-4));
    if (dh.w < 0.0)
        len = min(len, (h0.w - 2.0 * NEAR) / -dh.w);
    float4 h1 = h0 + dh * len;
    float2 s0 = clip_to_px(h0), s1 = clip_to_px(h1);
    float k0 = 1.0 / h0.w, k1 = 1.0 / h1.w;
    float2 lo = base.xy + 1.0, hi = base.xy + base.zw - 1.0;
    float2 span = s1 - s0;
    float2 leave = select(span > 0.0, (hi - s0) / max(span, 1e-6), select(span < 0.0, (lo - s0) / min(span, -1e-6), 1.0));
    float t_max = min(1.0, min(leave.x, leave.y));
    // The march starts SSR_START pixels out: the depth is one sample per
    // 2x2 block, and within the first one a ray leaving a surface at a
    // grazing angle is already deeper than that sample, though still above
    // the surface (it came out as the whole road reflecting itself).
    float t_min = SSR_START / max(length(span), 1e-6);
    if (t_max <= t_min * 1.5)
        return float4(0.0, 0.0, 0.0, depth);

    // March, SSR_BATCH steps at a time: their depths are fetched together,
    // then tested in order (one step at a time, each waited on its fetch).
    // A step reads the coarsest mip of the depth whose texels are still at
    // most a quarter of the step (`ao_depth_tex`'s mips, APE-117), so the
    // long far steps stay in cache; a hit found on a mip is checked on the
    // finest before it counts (a mip's texel is one pixel of its block).
    // `prev` is the last step still in front of the scene. The steps'
    // jitter: a 4x4 pattern, shifted along each frame (by the golden
    // ratio: the frames blended fill in between).
    uint2 q = texel & 3;
    float jitter = frac((BAYER[q.y * 4 + q.x] + 0.5) / 16.0 + 0.618034 * frame);
    float prev = t_min, z_prev = 1.0 / lerp(k0, k1, t_min);
    float t_hit = -1.0;
    uint mips, ignore_w, ignore_h;
    ao_depth_tex.GetDimensions(0, ignore_w, ignore_h, mips);
    // log2 of the first step's length [full-resolution pixels], over the
    // squares of the step index (`f * f` below).
    float log_step = log2(max(length(span) * (t_max - t_min), 1.0) / (SSR_STEPS * SSR_STEPS));
    [loop] for (int g = 0; g < SSR_STEPS; g += SSR_BATCH)
    {
        float t[SSR_BATCH], scene[SSR_BATCH];
        uint mip[SSR_BATCH];
        [unroll] for (int k = 0; k < SSR_BATCH; ++k)
        {
            float i = g + k;
            float f = (i + jitter) / SSR_STEPS;
            t[k] = t_min + (t_max - t_min) * f * f;
            // Step i is about (2 i + 1) first steps long; mip m's texels
            // are 2 << m pixels.
            mip[k] = (uint)clamp(log_step + log2(2.0 * i + 1.0) - 3.0, 0.0, mips - 1.0);
            scene[k] = march_depth(lerp(s0, s1, t[k]), mip[k]);
        }
        [unroll] for (int k2 = 0; k2 < SSR_BATCH; ++k2)
        {
            if (t_hit < 0.0)
            {
                float z_ray = 1.0 / lerp(k0, k1, t[k2]);
                // The scene in front of the ray, by no more than an
                // object's thickness (or the step the ray just took): it
                // went behind it.
                float thickness = max(0.5 + 0.04 * z_ray, 1.5 * abs(z_ray - z_prev));
                bool hit = behind(scene[k2], z_ray, thickness);
                if (hit && mip[k2] > 0)
                    hit = behind(march_depth(lerp(s0, s1, t[k2]), 0), z_ray, thickness);
                if (hit)
                    t_hit = t[k2];
                else if (NEAR / max(scene[k2], 1e-12) >= z_ray * 0.998)
                    prev = t[k2];
                z_prev = z_ray;
            }
        }
        if (t_hit >= 0.0)
            break;
    }
    if (t_hit < 0.0)
        return float4(0.0, 0.0, 0.0, depth);
    [unroll] for (int j = 0; j < SSR_REFINE; ++j)
    {
        float t = 0.5 * (prev + t_hit);
        float scene = ao_depth_tex.Load(int3(int2(lerp(s0, s1, t)) / 2, 0));
        if (NEAR / max(scene, 1e-12) < 0.998 / lerp(k0, k1, t))
            t_hit = t;
        else
            prev = t;
    }
    float2 s = lerp(s0, s1, t_hit);
    float3 hit = LOAD_HDR(int2(s) / 2 * 2, 0).rgb;
    // Where the ray really meets a surface, the halving brings it onto
    // it; where it only passed behind one (a tree, a car seen from above),
    // it is left well behind its front: a guess, half the rays of a patch
    // finding it by their steps (came out as checkered blocks of dark).
    float z_hit = 1.0 / lerp(k0, k1, t_hit);
    float gap = z_hit - NEAR / max(ao_depth_tex.Load(int3(int2(s) / 2, 0)), 1e-12);
    float near_enough = 0.3 + 0.02 * z_hit;
    // Less sure towards the view's edges (what is beyond is unknown) and
    // the ray's far end, and on rougher surfaces. A rough surface blurs
    // what it reflects by about its lobe's width times the distance: far
    // things in wet asphalt are a smear, not a picture, which the streaks
    // draw from the few rays that find them (alone, those came out as
    // speckles); past a blur of several metres they fade.
    float along = len * t_hit * k1 / lerp(k0, k1, t_hit); // [m]
    float2 edge = min(s - lo, hi - s) / (0.08 * base.zw);
    float sure = saturate(min(edge.x, edge.y)) * (1.0 - smoothstep(0.5 * SSR_MAX_DISTANCE, SSR_MAX_DISTANCE, along))
               * (1.0 - smoothstep(3.0, 6.0, roughness * roughness * along))
               * (1.0 - smoothstep(near_enough, 2.0 * near_enough, gap))
               * saturate((SSR_ROUGHNESS - roughness) / (SSR_ROUGHNESS - 0.1));
    float3 sky = sky_specular(r, roughness);
    return float4((min(hit, MAX_RADIANCE) - sky) * (weight * sure), depth);
}

// The reflections' streaks (APE-122): a rough wet road draws what it
// reflects out into long vertical streaks, its lobe stretched towards the
// eye. The march tilts each ray mostly up and down (`ps_ssr`); this
// averages the marched texels above and below each one, as far as the
// surface is rough (SSR_STREAK of the march's rows each way at
// SSR_ROUGHNESS, at 1080 rows; none for a puddle), in at most
// SSR_STREAK_TAPS taps each way. That turns the scattered hits into
// streaks, and the far, sparse ones (a tree or barrier caught by a few
// rays) into a smear rather than speckles. Only texels of the same
// surface count: on a plane the reverse-Z depth runs linearly down the
// column, so each tap's depth is checked against this texel's continued at
// its rate (from the flatter side). A column stays in its view, whatever
// the triple screens. Same size and layout as the march (`ssr_size`).
//
// Then the last frame's reflections are blended in (APE-140): the march
// takes the one row of each texel and then the other, and new tilts and
// steps each frame, so the frames together fill in what one leaves
// patchy (a texel's 2x4 pixels showed as a column texture up close, a
// rough road's few hits as noise). The surface the texel shows is found
// where it was in the last frame (`view_proj`: the last frame's, moved by
// the camera's move, camera-relative as everything here), or the texel
// itself (below), and the last frame's texels round there count as far as
// they are of the same surface
// (their depth against this one's plane, as the streaks check theirs);
// what they give is kept to the range of this frame's texels round this
// one (as marched: a car that drove off, a reflection that moved across
// the water are not dragged along), then SSR_HISTORY of it is kept.
// Writes the depth at the texel's top-left pixel (as `ssr_size` lays the
// texels out for the composite), whichever row was marched.
static const float SSR_STREAK = 12.0;
static const int SSR_STREAK_TAPS = 5;
static const float SSR_HISTORY = 0.8;

// Whether a texel of depth `w` [m] lies on the plane of depth `expected`.
float same_surface(float w, float expected)
{
    return saturate(1.0 - abs(w - expected) / (0.05 * expected + 0.02));
}

// The last frame's reflections in `tex` at full-resolution pixel `s` of
// this view (a point of reverse-Z depth `rz`, changing by `grad` per
// pixel then as now), bilinear over the texels of the same surface; its
// weight (0: none of them).
float4 ssr_history(Texture2D<float4> tex, float2 s, float rz, float2 grad, int2 lo, int2 hi)
{
    // A texel's value is its column's, between its two marched rows.
    float2 uv = (s - float2(0.5, 1.5)) / float2(2.0, 4.0);
    int2 t0 = int2(floor(uv));
    float2 f = uv - t0;
    float3 sum = 0.0;
    float weight = 0.0;
    [unroll] for (int k = 0; k < 4; ++k)
    {
        int2 o = int2(k & 1, k >> 1);
        int2 t = t0 + o;
        if (any(t < lo) || any(t > hi))
            continue;
        float4 h = tex.Load(int3(t, 0));
        if (h.w < 0.0)
            continue;
        // Its depth is its top-left pixel's (as written below).
        float expected = NEAR / max(rz + dot(grad, float2(t * int2(2, 4)) + 0.5 - s), 1e-12);
        float b = (o.x ? f.x : 1.0 - f.x) * (o.y ? f.y : 1.0 - f.y);
        float k_w = b * same_surface(h.w, expected);
        sum += h.rgb * k_w;
        weight += k_w;
    }
    return float4(sum / max(weight, 1e-6), weight);
}

// `ssr_history` from the last frame's target (`ssr_frame`).
float4 last_ssr(float2 s, float rz, float2 grad, int2 lo, int2 hi)
{
    float4 h;
    [branch] if (surface.w > 0.5)
        h = ssr_history(ssr_tex, s, rz, grad, lo, hi);
    else
        h = ssr_history(ssr_b_tex, s, rz, grad, lo, hi);
    return h;
}

float4 ps_ssr_streak(float4 pos : SV_Position) : SV_Target
{
    int2 texel = int2(pos.xy);
    float4 c = ssr_raw_tex.Load(int3(texel, 0));
    if (c.w < 0.0)
        return c;
    int2 half_texel = marched_texel(texel);
    float level = decode_alpha(LOAD_HDR(half_texel * 2, 0).a).x;
    float roughness = (1.0 - level / SSR_LEVELS) * SSR_ROUGHNESS;
    float reach = SSR_STREAK * (roughness / SSR_ROUGHNESS) * base.w / 1080.0;
    int taps = min((int)round(reach), SSR_STREAK_TAPS);
    // The view's texels, and the depth's rate down its rows (per row here,
    // two of the half resolution's) and across its columns (per column,
    // one of the half resolution's).
    int2 lo = int2(((int)base.x + 1) >> 1, ((int)base.y + 3) >> 2);
    int2 hi = int2(((int)(base.x + base.z) >> 1) - 1, ((int)(base.y + base.w) >> 2) - 1);
    int half_hi = ((int)(base.y + base.w) >> 1) - 1;
    float d = ao_depth_tex.Load(int3(half_texel, 0));
    float du = ao_depth_tex.Load(int3(half_texel.x, max(half_texel.y - 2, 0), 0));
    float db = ao_depth_tex.Load(int3(half_texel.x, min(half_texel.y + 2, half_hi), 0));
    float rate = abs(db - d) < abs(d - du) ? db - d : d - du;
    float3 now = c.rgb;
    [branch] if (taps >= 1)
    {
        float stride = reach / taps;
        float3 sum = c.rgb;
        float weight = 1.0;
        [loop] for (int j = 1; j <= taps; ++j)
        {
            float w = 1.0 - j / (taps + 1.0);
            int o = (int)round(j * stride);
            [unroll] for (int side = -1; side <= 1; side += 2)
            {
                int y = clamp(texel.y + side * o, lo.y, hi.y);
                float4 s = ssr_raw_tex.Load(int3(texel.x, y, 0));
                float k = w * same_surface(s.w, NEAR / max(d + rate * (y - texel.y), 1e-12));
                sum += s.rgb * k;
                weight += k;
            }
        }
        now = sum / weight;
    }
    float d_top = ao_depth_tex.Load(int3(texel.x, 2 * texel.y, 0));
    float depth = d_top > 0.0 ? NEAR / d_top : c.w;
    [branch] if (surface.z > 0.5)
    {
        float dl = ao_depth_tex.Load(int3(max(half_texel.x - 1, lo.x), half_texel.y, 0));
        float dr = ao_depth_tex.Load(int3(min(half_texel.x + 1, hi.x), half_texel.y, 0));
        float rate_x = abs(dr - d) < abs(d - dl) ? dr - d : d - dl;
        // This frame's range round the texel: itself, streaked and as
        // marched, and its four neighbours as marched, of its surface.
        float3 low = min(now, c.rgb), high = max(now, c.rgb);
        [loop] for (int k = 0; k < 4; ++k)
        {
            int2 o = k < 2 ? int2(k * 2 - 1, 0) : int2(0, k * 2 - 5);
            int2 t = clamp(texel + o, lo, hi);
            float4 s = ssr_raw_tex.Load(int3(t, 0));
            if (s.w >= 0.0 && same_surface(s.w, NEAR / max(d + rate_x * (t.x - texel.x) + rate * (t.y - texel.y), 1e-12)) > 0.5)
            {
                low = min(low, s.rgb);
                high = max(high, s.rgb);
            }
        }
        // The last frame's reflections from two places: where the surface
        // was (the marched pixel unprojected now, projected then), and
        // where this texel was. What a reflection shows moves between the
        // two: a still thing's image lies beyond the surface, so it moves
        // less than the surface does, and a car's alongside moves with the
        // eye (from the surface alone, a car's image under it smeared out
        // with the road it left behind). Whichever is nearer this frame's
        // counts.
        float2 px = float2(half_texel) * 2.0 + 0.5;
        float2 grad = float2(rate_x * 0.5, rate * 0.25);
        float4 then = mul(view_proj, float4(position_at(px, d), 1.0));
        float4 moved = last_ssr(clip_to_px(then), NEAR / max(then.w, NEAR), grad, lo, hi);
        if (then.w <= NEAR)
            moved.w = 0.0;
        float4 still = last_ssr(px, d, grad, lo, hi);
        float off_moved = moved.w > 0.25 ? length(clamp(moved.rgb, low, high) - now) : 1e9;
        float off_still = still.w > 0.25 ? length(clamp(still.rgb, low, high) - now) : 1e9;
        float4 h = off_moved <= off_still ? moved : still;
        float keep = SSR_HISTORY * saturate(2.0 * h.w - 0.5);
        now = lerp(now, clamp(h.rgb, low, high), keep);
    }
    return float4(now, depth);
}

// ---------------------------------------------------------------------------
// See-through effects, drawn after every view's opaque scene and sky with the
// depth buffer read-only (and readable: `depth_tex`).

// Share of a turning wheel's spoke ring covered at `angle` (0 on a spoke)
// and `radius`, averaged over the angle swept in a frame: `effects.rs`
// `spoke_coverage`, the same formula.
float spoke_coverage(float angle, float radius, float count, float half_width, float swept)
{
    float pitch = 2.0 * PI / max(count, 1.0);
    float a = min(asin(saturate(half_width / max(radius, 1e-6))), 0.5 * pitch);
    float w = max(abs(swept), 1e-5);
    float lo = angle - 0.5 * w + a;
    float hi = angle + 0.5 * w + a;
    float c_lo = floor(lo / pitch) * 2.0 * a + min(lo - pitch * floor(lo / pitch), 2.0 * a);
    float c_hi = floor(hi / pitch) * 2.0 * a + min(hi - pitch * floor(hi / pitch), 2.0 * a);
    return saturate((c_hi - c_lo) / w);
}

// The blur of a turning wheel's spokes: a disc in their plane (uv: its own
// coordinates [m]) shaded like the rim, as opaque as the spokes cover each
// point over the frame. The sweep is at least the angle a pixel spans, so
// slow spokes stay anti-aliased.
// Clear glass: what it reflects of the sky and the sun, as much as Fresnel
// says (4 % square on, all of it grazing), over what is behind it. Blended
// as colour * alpha + behind * (1 - alpha), so alpha is the reflectance
// and the sun's glint goes in over it.
float4 shade_glass(float roughness, float3 wpos, float3 nrm)
{
    float3 v = -wpos / max(length(wpos), 1e-6);
    float3 n = normalize(nrm);
    if (dot(n, v) < 0.0)
        n = -n;
    float ndv = max(dot(n, v), 1e-4);
    float f = fresnel(float3(0.04, 0.04, 0.04), ndv).x;
    float3 sky = sky_specular(reflect(-v, n), roughness);
    float3 l = sun_dir.xyz;
    float3 h = normalize(l + v);
    float ndl = saturate(dot(n, l));
    float a = max(roughness, 0.03);
    a *= a;
    float glint = ggx_d(saturate(dot(n, h)), a) * smith_v(ndv, ndl, a) * fresnel(float3(0.04, 0.04, 0.04), saturate(dot(v, h))).x * ndl;
    float3 sun = glint * sun_light.rgb * sun_visibility(wpos, n) * cloud_shadow(wpos);
    return float4(min(sky + sun / f, MAX_RADIANCE), f);
}

float4 ps_spokes(PSIn i) : SV_Target
{
    if ((uint)(surface.x + 0.5) == DETAIL_GLASS)
        return shade_glass(base.w, i.wpos, i.nrm);
    float radius = length(i.uv);
    float angle = atan2(i.uv.x, i.uv.y);
    float footprint = radius > 1e-4 ? length(fwidth(i.uv)) / radius : 0.0;
    float swept = max(abs(surface.y), footprint);
    float cover = spoke_coverage(angle, radius, surface.z, surface.w, swept);
    float4 c = shade(base.rgb * i.col, base.w, emissive.w, normal_scale.w, emissive.rgb, i.wpos, i.nrm);
    return float4(c.rgb, cover);
}

// Particles (particles.rs): one camera-facing quad each, lit once at its
// centre in the vertex shader (sun through the shadow map and the clouds,
// scattered forward by the cloud of droplets, dust or smoke; the sky's
// light), seen through the haze; the pixel shader gives it a soft, puffy
// shape and fades it where it meets the scene behind and near the eye.
static const uint PARTICLE_SPRAY = 0;
static const uint PARTICLE_MIST = 1;
static const uint PARTICLE_DUST = 2;
static const uint PARTICLE_GRASS = 3;
static const uint PARTICLE_SMOKE = 4;
// A burning grain of titanium off a plank's skid (APE-236): its own light
// (a black body's glow, from the CPU), drawn as the streak it makes over
// an exposure, widened to a pixel and fainter by as much, as rain is.
static const uint PARTICLE_SPARK = 5;
// A stone out of a gravel trap: a small hard bit, like a grass clipping.
static const uint PARTICLE_STONE = 6;

// Whether a kind is solid bits (hard-edged, lit like a small leaf) rather
// than a cloud.
bool particle_solid(uint kind)
{
    return kind == PARTICLE_GRASS || kind == PARTICLE_STONE;
}
static const float SPARK_SHUTTER = 1.0 / 60.0;

// A puff fades out as its radius grows from FADE_SIZE to CULL_SIZE of the
// view's half-height, at full spray opacity (SIZE_OPACITY); a fainter one
// sooner, by the square root of how much fainter (`vs_particle`).
static const float PARTICLE_FADE_SIZE = 0.4;
static const float PARTICLE_CULL_SIZE = 0.7;
static const float PARTICLE_SIZE_OPACITY = 0.22;
// The most a puff's noise makes of its density (`ps_particle`), and the
// least alpha worth drawing: below it a pixel is left alone.
static const float PARTICLE_PEAK = 1.35;
static const float PARTICLE_MIN_ALPHA = 1.0 / 256.0;

// How far out from its centre (share of its radius) a puff of `opacity`
// is dense enough to draw: where exp(-2.5 d^2) (1 - d) PARTICLE_PEAK
// opacity falls to PARTICLE_MIN_ALPHA (bisected; the density falls all
// the way out).
float particle_extent(float opacity)
{
    float target = PARTICLE_MIN_ALPHA / max(opacity * PARTICLE_PEAK, 1e-6);
    float lo = 0.0, hi = 1.0;
    [unroll] for (int n = 0; n < 7; ++n)
    {
        float d = 0.5 * (lo + hi);
        if (exp(-2.5 * d * d) * (1.0 - d) > target)
            lo = d;
        else
            hi = d;
    }
    return hi;
}

struct VSParticleIn
{
    float4 pos_radius : POSITION; // camera-relative centre [m], radius [m]
    float4 params : PARAMS;       // opacity, kind, seed, unused
    float4 velocity : VELOCITY;   // world [m/s] (sparks), unused
    float4 glow : GLOW;           // emitted light (sparks), unused
    uint corner : SV_VertexID;
};

struct PSParticleIn
{
    float4 pos : SV_Position;
    float2 uv : TEXCOORD0;      // -1 .. 1 across the quad, turned by the seed
    float4 color : TEXCOORD1;   // radiance, opacity
    float depth : TEXCOORD2;    // view depth [m] (the clip w)
    nointerpolation float3 info : TEXCOORD3; // kind, seed, radius
};

// Henyey-Greenstein phase function.
float phase_hg(float cos_theta, float g)
{
    float g2 = g * g;
    return (1.0 - g2) / (4.0 * PI * pow(max(1.0 + g2 - 2.0 * g * cos_theta, 1e-4), 1.5));
}

PSParticleIn vs_particle(VSParticleIn i)
{
    PSParticleIn o;
    float3 c = i.pos_radius.xyz;
    float radius = i.pos_radius.w;
    uint kind = (uint)(i.params.y + 0.5);
    float seed = i.params.z;
    if (kind == PARTICLE_SPARK)
    {
        // From where it was a shutter time ago (as the camera, moving,
        // saw it) to where it is: x across -1 .. 1, y tail 0 .. head 1.
        const float2 sc[6] = { float2(-1, 0), float2(1, 0), float2(1, 1), float2(-1, 0), float2(1, 1), float2(-1, 1) };
        float2 k = sc[i.corner % 6];
        float3 v_rel = i.velocity.xyz - motion.xyz;
        float3 tail = c - v_rel * SPARK_SHUTTER;
        float3 mid = 0.5 * (c + tail);
        float dist = max(length(mid), 1e-3);
        float3 across = cross(c - tail, mid / dist);
        across = dot(across, across) > 1e-12 ? normalize(across) : cross(float3(0.0, 0.0, 1.0), mid / dist);
        across = dot(across, across) > 1e-12 ? normalize(across) : float3(1.0, 0.0, 0.0);
        float pixel = 2.0 * dist / (base.w * length(view_proj[1].xyz));
        float width = max(2.0 * radius, pixel);
        // A streak shorter than it is wide: a dot, as long as it is wide.
        float3 along = c - tail;
        float len = length(along);
        if (len < width)
            tail = c - (len > 1e-6 ? along / len : -across.yzx) * width;
        float3 p = lerp(tail, c, k.y) + across * (k.x * 0.5 * width);
        o.pos = mul(view_proj, float4(p, 1.0));
        o.uv = k;
        o.depth = o.pos.w;
        o.info = float3(kind, seed, radius);
        float3 t;
        float3 col = aerial(i.glow.rgb, c, t);
        // Its light averaged over the exposure and the streak drawn: the
        // grain (2r across) covers 2r of the width, and each point along
        // the streak for 2r of its length.
        float cover = (2.0 * radius / width) * (2.0 * radius / max(len, width));
        o.color = float4(min(col, MAX_RADIANCE), saturate(i.params.x * cover));
        return o;
    }
    // Two triangles: corners (-1, -1), (1, -1), (1, 1), (-1, -1), (1, 1), (-1, 1).
    const float2 corners[6] = { float2(-1, -1), float2(1, -1), float2(1, 1), float2(-1, -1), float2(1, 1), float2(-1, 1) };
    float2 k = corners[i.corner % 6];
    float3 f = c / max(length(c), 1e-4);
    float3 side = cross(f, float3(0.0, 0.0, 1.0));
    side = dot(side, side) > 1e-6 ? normalize(side) : float3(1.0, 0.0, 0.0);
    float3 up = cross(side, f);
    // Grass bits are small, longer than wide; the clouds round.
    float2 shape = kind == PARTICLE_GRASS ? float2(1.0, 0.45) : (kind == PARTICLE_STONE ? float2(1.0, 0.75) : float2(1.0, 1.0));
    // A puff passing the eye covers much of the view while it fades
    // (`ps_particle`), and an old one has grown big and faint: their many
    // pixels cost most of the pass and spiked it as the spray swept past
    // the camera (APE-121). Each fades out instead as its radius grows
    // from PARTICLE_FADE_SIZE to PARTICLE_CULL_SIZE of the view's
    // half-height, sooner the fainter it is (by the square root: a puff's
    // cost is its area, what it adds its opacity). One that would not
    // show (that, too faint, or all of it nearer the eye than the pixels'
    // fade lets through) is not drawn at all: every corner of its quad at
    // one point outside the view. The rest are drawn only out to where
    // they are dense enough to see.
    float centre_depth = mul(view_proj, float4(c, 1.0)).w;
    float size = radius * length(view_proj[1].xyz) / max(centre_depth, 1e-3);
    size /= sqrt(max(i.params.x, 1e-6) / PARTICLE_SIZE_OPACITY);
    float opacity = i.params.x * (1.0 - smoothstep(PARTICLE_FADE_SIZE, PARTICLE_CULL_SIZE, size));
    if (opacity * PARTICLE_PEAK < PARTICLE_MIN_ALPHA || centre_depth + radius < 0.25)
    {
        o = (PSParticleIn)0;
        o.pos = float4(2.0, 2.0, 0.5, 1.0);
        return o;
    }
    float extent = particle_solid(kind) ? 1.0 : particle_extent(opacity);
    float turn = seed * 2.0 * PI;
    float2 ks = k * shape * extent;
    float2 kr = float2(ks.x * cos(turn) - ks.y * sin(turn), ks.x * sin(turn) + ks.y * cos(turn));
    float3 w = c + (side * kr.x + up * kr.y) * radius;
    o.pos = mul(view_proj, float4(w, 1.0));
    o.uv = k * extent;
    o.depth = o.pos.w;
    o.info = float3(kind, seed, radius);

    // Light at the centre: the sun (shadowed by the map and the clouds)
    // scattered towards the eye, and the sky's light from all round.
    float3 v = -f;
    float sun = sun_visibility(c, sun_dir.xyz) * cloud_shadow(c);
    float cos_t = dot(-v, sun_dir.xyz);
    float3 albedo;
    float3 scatter;
    if (particle_solid(kind))
    {
        // Solid bits: lit like a small leaf, a random side to the sun.
        // Clippings green (some clods of earth), stones buff to grey.
        if (kind == PARTICLE_STONE)
            albedo = lerp(float3(0.30, 0.26, 0.19), float3(0.48, 0.45, 0.40), frac(seed * 13.7));
        else
            albedo = seed > 0.7 ? float3(0.16, 0.12, 0.06) : float3(0.07, 0.15, 0.035) * (0.7 + 0.6 * frac(seed * 13.7));
        float facing = 0.25 + 0.5 * frac(seed * 7.3);
        scatter = sun_light.rgb * sun * facing / PI + sky_diffuse(float3(0.0, 0.0, 1.0));
    }
    else
    {
        float g = kind == PARTICLE_SMOKE ? 0.35 : (kind == PARTICLE_DUST ? 0.45 : 0.65);
        albedo = kind == PARTICLE_DUST ? float3(0.42, 0.34, 0.25) : (kind == PARTICLE_SMOKE ? float3(0.78, 0.78, 0.8) : float3(0.95, 0.96, 0.98));
        // A cloud scatters most of the light it takes: single scattering
        // by the phase function, plus a share multiply scattered (even).
        float p = phase_hg(cos_t, g) * 4.0 * PI;
        scatter = sun_light.rgb * sun * (0.6 * p + 0.4) / (4.0 * PI) * 2.0 + sky_diffuse(float3(0.0, 0.0, 1.0)) * 0.9 + sky_diffuse(float3(0.0, 0.0, -1.0)) * 0.3;
    }
    float3 t;
    float3 col = aerial(albedo * scatter, c, t);
    o.color = float4(min(col, MAX_RADIANCE), opacity);
    return o;
}

float4 ps_particle(PSParticleIn i) : SV_Target
{
    uint kind = (uint)(i.info.x + 0.5);
    float seed = i.info.y;
    float radius = i.info.z;
    float d = length(i.uv);
    float alpha;
    if (kind == PARTICLE_SPARK)
    {
        // A thin streak: brightest down its middle, no softening (it is
        // smaller than the scene's depth steps).
        return float4(i.color.rgb, saturate(i.color.a * (1.0 - abs(i.uv.x)) * 2.0));
    }
    if (particle_solid(kind))
    {
        // A clipping or a stone: hard-edged across the quad.
        float edge = max(fwidth(d), 1e-3);
        alpha = saturate((0.85 - d) / edge);
    }
    else
    {
        // A soft puff, lumpy by a noise that turns with the seed. Where
        // even the densest noise would leave it too faint to see (its rim,
        // the quad's corners, a puff thinning out), nothing is drawn: the
        // noise is most of a particle's cost.
        float density = exp(-2.5 * d * d) * saturate(1.0 - d);
        if (density * PARTICLE_PEAK * i.color.a < PARTICLE_MIN_ALPHA)
            discard;
        float3 q = float3(i.uv * 1.7, seed * 37.0);
        float n = noise3(q * 1.3) * 0.6 + noise3(q * 3.1 + 11.0) * 0.4;
        alpha = density * lerp(0.45, PARTICLE_PEAK, n);
        // Soft where it meets the scene: a cloud does not end in a hard
        // line on the road.
        float scene = LOAD_DEPTH(int2(i.pos.xy));
        float scene_depth = scene > 0.0 ? NEAR / scene : 1e6;
        alpha *= saturate((scene_depth - i.depth) / (0.6 * radius + 0.05));
    }
    // Fade out what passes the eye.
    alpha *= saturate((i.depth - 0.25) / 0.75);
    return float4(i.color.rgb, saturate(alpha * i.color.a));
}

// Rain (effects.rs): streaks of the drops in a box round the camera, each
// drawn from where it was a shutter time ago to where it is, through the
// air rushing past (the camera's velocity): falling straight at a
// standstill, flying at the eye at speed. A drop is thinner than a pixel:
// it is widened to one, its opacity scaled down by as much. Lit by the
// sky (water refracts what is round it), a glint of sun.
static const float RAIN_FALL = 6.5;
static const float RAIN_SHUTTER = 1.0 / 60.0;
static const float RAIN_DROP_WIDTH = 0.002;

struct PSRainIn
{
    float4 pos : SV_Position;
    float2 uv : TEXCOORD0;     // x: across, -1 .. 1; y: tail 0 .. head 1
    float alpha : TEXCOORD1;
    float3 color : TEXCOORD2;
};

float3 hash3(uint i)
{
    uint a = pcg(i);
    uint b = pcg(a ^ 0x68bc21ebu);
    uint c = pcg(b ^ 0x02e5be93u);
    return float3(a >> 8, b >> 8, c >> 8) * (1.0 / 16777216.0);
}

PSRainIn vs_rain(uint corner : SV_VertexID, uint drop : SV_InstanceID)
{
    PSRainIn o;
    const float2 corners[6] = { float2(-1, 0), float2(1, 0), float2(1, 1), float2(-1, 0), float2(1, 1), float2(-1, 1) };
    float2 k = corners[corner % 6];
    float box = rain_box.w;
    float3 h = hash3(drop);
    float3 head = (frac(h + rain_box.xyz / box + 0.5) - 0.5) * box;
    float3 v_rel = float3(0.0, 0.0, -RAIN_FALL) - motion.xyz;
    float3 tail = head - v_rel * RAIN_SHUTTER;
    float3 mid = 0.5 * (head + tail);
    float dist = max(length(mid), 1e-3);
    float3 along = head - tail;
    float3 across = cross(along, mid / dist);
    across = dot(across, across) > 1e-10 ? normalize(across) : float3(1.0, 0.0, 0.0);
    // One pixel at this distance [m]: the view's vertical scale.
    float pixel = 2.0 * dist / (base.w * length(view_proj[1].xyz));
    float width = max(RAIN_DROP_WIDTH, pixel);
    float3 p = lerp(tail, head, k.y) + across * (k.x * 0.5 * width);
    o.pos = mul(view_proj, float4(p, 1.0));
    o.uv = k;
    // Faint (a drop is a lens, not a wall), fading at the box's edges and
    // close to the eye.
    float edge = 1.0 - smoothstep(0.35 * box, 0.5 * box, max(abs(head.x), max(abs(head.y), abs(head.z))));
    float near_fade = saturate((dist - 0.3) / 0.7);
    o.alpha = 0.3 * RAIN_DROP_WIDTH / width * edge * near_fade;
    float glint = pow(saturate(dot(normalize(mid), sun_dir.xyz)), 8.0) * cloud_shadow(mid);
    o.color = sky_diffuse(float3(0.0, 0.0, 1.0)) * 1.3 + sun_light.rgb * glint * 0.02;
    return o;
}

float4 ps_rain(PSRainIn i) : SV_Target
{
    float profile = 1.0 - abs(i.uv.x);
    return float4(i.color, saturate(i.alpha * profile * 2.0));
}

// Auto exposure (exposure.rs): one cell of a 64 x 64 grid over the window
// (`base.zw`: its size): the mean log2 luminance of 4 x 4 samples in it
// (sample 0 of each pixel, before exposure) and how much it counts, most
// in the middle of the view a little below centre, where the road is.
float2 ps_luminance(float4 pos : SV_Position) : SV_Target
{
    float2 cell = floor(pos.xy);
    float2 size = base.zw / 64.0;
    float sum = 0.0;
    [unroll] for (int y = 0; y < 4; ++y)
        [unroll] for (int x = 0; x < 4; ++x)
        {
            int2 p = int2((cell + (float2(x, y) + 0.5) / 4.0) * size);
            sum += log2(max(luminance(LOAD_HDR(p, 0).rgb), 1e-5));
        }
    float2 d = ((cell + 0.5) / 64.0 - float2(0.5, 0.6)) / float2(0.35, 0.3);
    return float2(sum / 16.0, exp(-0.5 * dot(d, d)));
}

// ACES filmic tone curve (Stephen Hill's fit of the RRT and sRGB ODT).
float3 tonemap(float3 c)
{
    const float3x3 to_aces = { 0.59719, 0.35458, 0.04823, 0.07600, 0.90834, 0.01566, 0.02840, 0.13383, 0.83777 };
    const float3x3 from_aces = { 1.60475, -0.53108, -0.07367, -0.10208, 1.10813, -0.00605, -0.00327, -0.07276, 1.07602 };
    c = mul(to_aces, c);
    float3 a = c * (c + 0.0245786) - 0.000090537;
    float3 b = c * (0.983729 * c + 0.4329510) + 0.238081;
    return saturate(mul(from_aces, a / b));
}

// One HDR sample `h` exposed and tone mapped, its sky light (alpha >= 0:
// the share, see `shade_detailed`) scaled by the ambient occlusion `ao`.
// ACES turns bright saturated colours paler and shifts their hue: an
// emissive pure green came out sRGB (156, 230, 102), the dash's shift
// lights no longer read as LEDs (APE-99). Lamp light (alpha < 0: minus its
// share) keeps its own colour instead, scaled so its brightest channel is
// what ACES makes of it, as bright as before but not paler, however bright.
// A sample that is at least half lamp light is held whole (the lens's own
// reflection of the sky stays in it, faint): blended by the share, the
// pale ACES lamp leaked into it (sRGB 21 of red in a pure green rather
// than 13), more so through the haze. The rest of the scene goes through
// ACES as it did.
float3 tone(float4 h, float ao)
{
    float3 c = h.rgb * (1.0 - max(h.a, 0.0) * (1.0 - ao)) * flags.w;
    float3 t = tonemap(c);
    float peak = max(c.r, max(c.g, c.b));
    float3 held = c * (max(t.r, max(t.g, t.b)) / max(peak, 1e-6));
    return lerp(t, held, saturate(-2.0 * h.a));
}

float3 linear_to_srgb(float3 c)
{
    return select(c <= 0.0031308, c * 12.92, 1.055 * pow(c, 1.0 / 2.4) - 0.055);
}

// The grade (APE-193, `Grade` in lib.rs), on the tone-mapped image as
// displayed (sRGB-encoded): an S-curve on the luma about its middle
// (`grade.x` of the way to a smoothstep: deeper shadows, brighter lights,
// black and white where they were), moving every channel alike so the
// hues hold; then the colour about the new luma by `grade.y`.
float3 grade_image(float3 s)
{
    float y = dot(s, float3(0.2126, 0.7152, 0.0722));
    float curved = lerp(y, y * y * (3.0 - 2.0 * y), grade.x);
    float3 c = s + (curved - y);
    return saturate(curved + (c - curved) * grade.y);
}

// Drops of rain on the helmet's visor (effects.rs): a few centimetres from
// the eye they are far out of focus, so each is a blurred lens over the
// scene, showing it upside down and smaller, darker at its rim. Screen
// cells of 1/18 of the window's height each hold a drop now and then: more
// in heavier rain; standing still they sit for seconds, at speed the air
// blows them up and out across the visor, stretched, and they come and go
// quickly. The CPU works out which cells hold one, where, how big and how
// old (`effects::visor_drops`); each is drawn as a quad round it over the
// composited image, blended into the back buffer's sRGB view (in linear
// light). Only the drops' own pixels pay for them (APE-121: looked for by
// every pixel of the composite they cost 0.26 ms a frame on triple
// screens).
static const float VISOR_CELLS = 18.0;

struct PSVisorIn
{
    float4 pos : SV_Position;
    float2 e : TEXCOORD0;                    // in the drop's ellipse: the unit circle
    nointerpolation float3 info : TEXCOORD1; // radius [px], the lens taps' turn, life (0 .. 1)
};

PSVisorIn vs_visor_drop(uint corner : SV_VertexID, uint id : SV_InstanceID)
{
    PSVisorIn o;
    const float2 corners[6] = { float2(-1, -1), float2(1, -1), float2(1, 1), float2(-1, -1), float2(1, 1), float2(-1, 1) };
    float2 k = corners[corner % 6];
    float4 drop = visor_cells[min(id, (uint)visor.x - 1)];
    float h = base.w;
    float r = drop.z;
    float age = drop.w;
    float blow = saturate(motion.w / 30.0);
    // At speed the drops run up and out from the middle, stretched along
    // their run.
    float2 run = normalize((drop.xy * h / VISOR_CELLS - 0.5 * base.zw) / h + float2(0.0, -0.6));
    float2 across = float2(-run.y, run.x);
    float2 centre = drop.xy - run * (blow * age * 0.3);
    float2 q = centre + run * (k.x * r * (1.0 + 1.5 * blow)) + across * (k.y * r);
    float2 px = q * h / VISOR_CELLS;
    o.pos = float4(px.x / base.z * 2.0 - 1.0, 1.0 - px.y / h * 2.0, 0.0, 1.0);
    o.e = k;
    // Life: in fast, out slowly (evaporating or blown away). The taps'
    // turn is the drop's place in its cell (0.3 .. 0.7).
    float life = saturate(age / 0.08) * saturate((1.0 - age) / 0.4);
    o.info = float3(r * h / VISOR_CELLS, (frac(drop.x) - 0.3) / 0.4, life);
    return o;
}

// The lens: what is behind, upside down and smaller, blurred (out of
// focus) by four taps round that point; a little darker towards its rim, a
// soft glint of the sky above in its top, and a soft edge (out of focus
// too).
float4 ps_visor_drop(PSVisorIn i) : SV_Target
{
    float2 e = i.e;
    float dd = dot(e, e);
    if (dd >= 1.0)
        discard;
    float r_px = i.info.x;
    float2 seen = i.pos.xy - e * (0.8 * r_px);
    float3 lens = 0.0;
    [unroll] for (int k = 0; k < 4; ++k)
    {
        float a = (k + 0.5) * 0.5 * PI + i.info.y;
        float2 tap = clamp(seen + float2(cos(a), sin(a)) * (0.5 * r_px), float2(0.5, 0.5), base.zw - 0.5);
        lens += tone(LOAD_HDR(int2(tap), 0), 1.0);
    }
    float rd = sqrt(dd);
    lens *= 0.25 * lerp(1.0, 0.8, smoothstep(0.6, 1.0, rd));
    lens += 0.06 * (1.0 - smoothstep(0.0, 0.45, length(e - float2(-0.3, -0.4))));
    float edge = 1.0 - smoothstep(0.65, 1.0, rd);
    return float4(lens, i.info.z * edge * 0.85);
}

// The reflections' change at pixel p, from `tex` (this frame's: `ssr_tex`
// or `ssr_b_tex`): the texels round it (`ssr_size`: a texel is 2 pixels
// wide and 4 tall, its value its column's between its two marched rows),
// tent weighted by how near each one's centre is to the pixel (each
// pixel of a texel weighted alike drew the texels as 2x4 blocks, APE-140:
// so the weights fall to nothing as a texel leaves the 3x3 round the
// pixel, linear across, a little wider down), only those of reflecting
// ground at about the depth the pixel's surface has there (on a plane the
// reverse-Z depth is linear in the pixel, so the pixel's continued at
// `rate`, its change per pixel; or the pixel's own, where that is lost on
// an edge), and only those of its own view (`surface.y` views side by
// side, split as lib.rs `views` does: each is its own frustum).
float3 reflection_at(Texture2D<float4> tex, int2 p, float d, float2 rate)
{
    if (d <= 0.0)
        return 0.0;
    float depth = NEAR / d;
    uint views = max((uint)surface.y, 1u);
    uint width = (uint)base.z;
    uint view = min((uint)p.x * views / width, views - 1);
    int x0 = (int)(width * view / views), x1 = (int)(width * (view + 1) / views);
    uint w, h;
    tex.GetDimensions(w, h);
    int2 lo = int2((x0 + 1) >> 1, 0), hi = int2((x1 >> 1) - 1, h - 1);
    int2 a = int2(p.x >> 1, p.y >> 2);
    float3 sum = 0.0;
    float weight = 1e-4;
    [unroll] for (int y = -1; y <= 1; ++y)
        [unroll] for (int x = -1; x <= 1; ++x)
        {
            int2 t = clamp(a + int2(x, y), lo, hi);
            float4 s = tex.Load(int3(t, 0));
            int2 at = t * int2(2, 4);
            float2 f = float2(p - at - int2(0, 1)) / float2(2.0, 4.0);
            float tent = max(1.0 - abs(f.x), 0.0) * max(1.25 - abs(f.y), 0.0);
            float expected = NEAR / max(d + dot(rate, float2(at - p)), 1e-12);
            float near_plane = saturate(1.0 - abs(s.w - expected) / (0.05 * expected + 0.02));
            float near_pixel = saturate(1.0 - abs(s.w - depth) / (0.05 * depth + 0.02));
            float k = tent * max(near_plane, near_pixel);
            sum += s.rgb * k;
            weight += k;
        }
    return sum / weight;
}

// Composite: ambient occlusion (upsampled with a 4x4 blur of the
// half-resolution texels round the pixel, weighted by how near each one's
// depth is to the pixel's, so it does not bleed across edges) takes its
// share of each sample's sky light; the reflections are added to the wet
// samples; each
// sample is exposed and tone mapped (`tone`), then they are averaged (resolving
// after the tone curve keeps the edges of bright sky and dark car smooth).
// The shader encodes sRGB itself, with a little dither against banding in
// the sky.
float4 ps_composite(float4 pos : SV_Position) : SV_Target
{
    int2 p = int2(pos.xy);
    // The depth, and its change per pixel (in this 2x2 quad, outside any
    // branch), for the reflections.
    float d0 = LOAD_DEPTH(p);
    float2 rate = float2(ddx_fine(d0), ddy_fine(d0));
    float ao = 1.0;
    if (flags.y > 0.5)
    {
        float d = d0;
        float depth = d > 0.0 ? NEAR / d : 1e6;
        uint ao_w, ao_h;
        ao_tex.GetDimensions(ao_w, ao_h);
        int2 hi = int2(ao_w, ao_h) - 1;
        int2 a = p / 2;
        float sum = 0.0, weight = 0.0;
        [unroll] for (int y = -2; y <= 1; ++y)
            [unroll] for (int x = -2; x <= 1; ++x)
            {
                float2 s = ao_tex.Load(int3(clamp(a + int2(x, y), int2(0, 0), hi), 0));
                float w = saturate(1.0 - abs(s.y - depth) / (0.05 * depth + 0.02)) + 1e-3;
                sum += s.x * w;
                weight += w;
            }
        ao = sum / weight;
    }
    // Reflections (`surface.x`: drawn this frame), on the wet samples.
    // Sample 0 loaded once, for the test and the loop below: in the `&&`,
    // which short-circuits since HLSL 2021, it was loaded twice and the
    // post pass took 9 % longer at 4 samples (APE-407).
    float4 h0 = LOAD_HDR(p, 0);
    float3 reflection = 0.0;
    // `surface.z`: this frame's are in `ssr_b_tex`.
    [branch] if (surface.x > 0.5 && h0.a >= 2.0)
    {
        [branch] if (surface.z > 0.5)
            reflection = reflection_at(ssr_b_tex, p, d0, rate);
        else
            reflection = reflection_at(ssr_tex, p, d0, rate);
    }
    float3 c = 0.0;
    [unroll] for (int s = 0; s < MSAA_SAMPLES; ++s)
    {
        float4 h = s == 0 ? h0 : LOAD_HDR(p, s);
        float2 wet = decode_alpha(h.a);
        if (wet.x > 0.0)
            h.rgb = max(h.rgb + reflection, 0.0);
        c += tone(float4(h.rgb, wet.y), ao);
    }
    c /= MSAA_SAMPLES;
    c = grade_image(linear_to_srgb(c));
    // Dither: triangular noise of +-1 step (two uniform numbers summed).
    // Uniform noise of +-half a step left values on a whole step clean and
    // the rest noisy, and a slow gradient (the glow round the sun) showed
    // those alternating bands as rings (APE-108); triangular noise is the
    // same strength whatever the value.
    float2 r = hash2(uint2(pos.xy));
    return float4(c + (r.x + r.y - 1.0) / 255.0, 1.0);
}

// 2D overlay (HUD, front end): clip-space quads with a linear RGBA colour,
// alpha blended over the tone-mapped image. A shaped quad (overlay.rs,
// `ShapeKind`) carries its own frame in pixels and its shape's parameters;
// the signed distance to the shape's edge gives each pixel's coverage, half
// a pixel either side of it (antialiased without a texture). Kept in step
// with `OverlayQuad::distance`.
struct VSOverlayIn
{
    float2 pos : POSITION;
    float4 col : COLOR;
    float2 local : LOCAL;
    float4 shape : SHAPE;
    uint kind : KIND;
};

struct PSOverlayIn
{
    float4 pos : SV_Position;
    float4 col : TEXCOORD0;
    float2 local : TEXCOORD1;
    nointerpolation float4 shape : TEXCOORD2;
    nointerpolation uint kind : TEXCOORD3;
};

PSOverlayIn vs_overlay(VSOverlayIn i)
{
    PSOverlayIn o;
    o.pos = float4(i.pos, 0.0, 1.0);
    o.col = i.col;
    o.local = i.local;
    o.shape = i.shape;
    o.kind = i.kind;
    return o;
}

static const float OVERLAY_TAU = 6.28318530718;

// Signed distance [px] from the shape's edge, negative inside.
float overlay_distance(uint kind, float2 p, float4 s)
{
    if (kind == 1)
    {
        // Rounded box: half size, corner radius, half the outline's width.
        float2 q = abs(p) - s.xy + s.z;
        float d = length(max(q, 0.0)) + min(max(q.x, q.y), 0.0) - s.z;
        return select(s.w > 0.0, abs(d + s.w) - s.w, d);
    }
    if (kind == 2)
    {
        // Capsule along +x: length, half width.
        return length(float2(p.x - clamp(p.x, 0.0, s.x), p.y)) - s.y;
    }
    if (kind == 3)
    {
        // Arc: radius, half width, start angle, sweep.
        float t = atan2(p.y, p.x) - s.z;
        t -= OVERLAY_TAU * floor(t / OVERLAY_TAU);
        if (t <= s.w)
            return abs(length(p) - s.x) - s.y;
        float2 e0 = s.x * float2(cos(s.z), sin(s.z));
        float2 e1 = s.x * float2(cos(s.z + s.w), sin(s.z + s.w));
        return min(length(p - e0), length(p - e1)) - s.y;
    }
    return -1e6;
}

float4 ps_overlay(PSOverlayIn i) : SV_Target
{
    float coverage = saturate(0.5 - overlay_distance(i.kind, i.local, i.shape));
    clip(coverage - 1.0 / 512.0);
    return float4(i.col.rgb, i.col.a * coverage);
}
