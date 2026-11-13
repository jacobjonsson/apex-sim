// apex-sim shaders. Compiled at startup with D3DCompile (shader model 5.1),
// with MSAA_SAMPLES defined to the scene's sample count.
//
// Positions arrive camera-relative (the CPU subtracts the camera position in
// double precision), so world-space distances here are distances from the eye.
//
// Frame: the scene is lit in HDR (radiance, see sky.rs for the units) into
// a multisampled RGBA16F target whose alpha holds the share of each sample's
// colour that is sky light (what ambient occlusion may take away). Then
// screen-space AO from the depth buffer, and a composite pass that applies
// it, tone maps every sample and averages them into the back buffer. The
// HUD is drawn after that, untouched by exposure or tone mapping.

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
    float4 camera;                // xy: camera world xy mod 100 m, z: camera height, w: 1 = paved ground
};

// Per frame, shared by every draw and view: the sun, its shadow map
// cascades (`shadow.rs`) and the sky's light (`sky.rs`).
cbuffer Frame : register(b1)
{
    row_major float4x4 shadow_proj[2]; // camera-relative world -> shadow clip (reverse-Z)
    float4 shadow_params[2];           // x: texel [m], y: depth per metre, z: 1 / map size
    float4 flags;                      // x: 1 = shadows on, y: 1 = AO on, z: environment's last mip, w: exposure
    float4 sun_dir;                    // xyz: unit vector towards the sun
    float4 sun_light;                  // rgb: the sun's irradiance at normal incidence
    float4 sun_disc;                   // rgb: radiance of the disc, w: cos of its angular radius
    float4 sh[9];                      // sky irradiance / pi, order-2 spherical harmonics (rgb)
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
SamplerComparisonState shadow_sampler : register(s0);
SamplerState linear_clamp : register(s1);

static const float PI = 3.14159265;
// Car paint's lacquer: a smooth dielectric layer over the base.
static const float CLEARCOAT_ROUGHNESS = 0.08;
// Haze: light from 1.5 km away is down to 1/e (aerial perspective proper is
// APE-54).
static const float FOG_DISTANCE = 1500.0;
// Largest shaded value: GGX at roughness 0.03 lit by the sun peaks past
// half-float range, which would store infinity and tone map to NaN.
static const float MAX_RADIANCE = 60000.0;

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
    return o;
}

// Static and dynamic meshes carry a colour per vertex (white unless set),
// which multiplies the material's.
struct VSColoredIn
{
    float3 pos : POSITION;
    float3 nrm : NORMAL;
    float3 col : COLOR;
};

PSIn vs_colored(VSColoredIn i)
{
    PSIn o;
    float4 w = mul(world, float4(i.pos, 1.0));
    o.wpos = w.xyz;
    o.pos = mul(view_proj, w);
    o.nrm = mul((float3x3)world, i.nrm * normal_scale.xyz);
    o.col = i.col;
    return o;
}

// Shadow pass: depth only, from the sun. One shader for boxes and meshes
// (both layouts start with the position).
float4 vs_shadow(float3 pos : POSITION) : SV_Position
{
    return mul(view_proj, mul(world, float4(pos, 1.0)));
}

// Sun visibility of one cascade, 0 (shadowed) .. 1 (lit), 3x3 bilinear PCF
// taps (a 4x4 texel footprint). The receiver is pushed out along its
// normal by 1.5 texels and towards the sun by a texel's depth, which (with the
// pass drawing back faces, see `create_shadow_pso`) keeps acne off smooth
// surfaces near the terminator without lifting contact shadows.
float cascade_visibility(uint k, float3 wpos, float3 n, out bool inside)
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
    float ref = c.z + shadow_params[k].y * texel;
    float s = 0.0;
    [unroll] for (int y = -1; y <= 1; ++y)
        [unroll] for (int x = -1; x <= 1; ++x)
            s += shadow_map.SampleCmpLevelZero(shadow_sampler, float3(uv, k), ref, int2(x, y));
    return s / 9.0;
}

// Sun visibility at a camera-relative point with (unit) normal n: the
// finest cascade that holds it; faded out over the last 20 % of the outer
// one, lit beyond.
float sun_visibility(float3 wpos, float3 n)
{
    if (flags.x < 0.5)
        return 1.0;
    bool inside;
    float v = cascade_visibility(0, wpos, n, inside);
    if (inside)
        return v;
    v = cascade_visibility(1, wpos, n, inside);
    if (!inside)
        return 1.0;
    float4 c = mul(shadow_proj[1], float4(wpos, 1.0));
    float fade = saturate((max(abs(c.x), abs(c.y)) - 0.8) / 0.2);
    return lerp(v, 1.0, fade);
}

float luminance(float3 c)
{
    return dot(c, float3(0.2126, 0.7152, 0.0722));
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

// The haze colour along a view ray: the sky at the horizon below it.
float3 haze(float3 view_dir)
{
    float2 h = view_dir.xy;
    float3 d = normalize(float3(h / max(length(h), 1e-4), 0.02));
    return sky_specular(d, 0.4);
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
// the haze. Returns the radiance and, in w, the share of it that is sky
// light (for ambient occlusion).
float4 shade(float3 albedo, float roughness, float metallic, float clearcoat, float3 emitted, float3 wpos, float3 nrm)
{
    float3 ng = normalize(nrm);
    float distance = length(wpos);
    float3 v = -wpos / max(distance, 1e-6);
    float3 l = sun_dir.xyz;
    // The shadow scales only the sun's light.
    float sun = dot(ng, l) > 0.0 ? sun_visibility(wpos, ng) : 1.0;
    // A smooth normal turned away from the eye (along a silhouette) is
    // bent back to face it for the specular, or the reflection flips.
    float3 n = normalize(ng + v * (saturate(-dot(ng, v)) + 1e-3));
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
    float3 brdf = diffuse / PI * (1.0 - f) * saturate(dot(ng, l)) + ggx_d(ndh, a) * smith_v(ndv, ndl, a) * f * ndl;
    float3 direct = brdf * sun_light.rgb * sun;

    // Sky. Reflections that point into the surface (bent normals, detail
    // the geometry does not have) fade out instead of showing the sky from
    // below.
    float3 r = reflect(-v, n);
    float horizon = saturate(1.0 + 1.2 * dot(r, ng));
    horizon *= horizon;
    float2 ab = env_brdf(roughness, ndv);
    float3 spec = f0 * ab.x + ab.y;
    float3 ambient = diffuse * sky_diffuse(ng) * (1.0 - spec) + sky_specular(r, roughness) * spec * horizon;

    if (clearcoat > 0.0)
    {
        float ac = CLEARCOAT_ROUGHNESS * CLEARCOAT_ROUGHNESS;
        float fc = clearcoat * fresnel(float3(0.04, 0.04, 0.04), vdh).x;
        float coat = ggx_d(ndh, ac) * smith_v(ndv, ndl, ac) * fc * ndl;
        direct = direct * (1.0 - fc) + coat * sun_light.rgb * sun;
        float fca = clearcoat * fresnel(float3(0.04, 0.04, 0.04), ndv).x;
        ambient = ambient * (1.0 - fca) + sky_specular(r, CLEARCOAT_ROUGHNESS) * fca * horizon;
    }

    float t = exp(-distance / FOG_DISTANCE);
    float3 c = min((direct + ambient + emitted) * t + haze(-v) * (1.0 - t), MAX_RADIANCE);
    float share = saturate(luminance(ambient * t) / max(luminance(c), 1e-6));
    return float4(c, share);
}

float4 ps_lit(PSIn i) : SV_Target
{
    return shade(base.rgb * i.col, base.w, emissive.w, normal_scale.w, emissive.rgb, i.wpos, i.nrm);
}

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

// The ground beyond the track: mown grass (or concrete paving on the
// proving ground), with a faint survey grid for judging speed.
float4 ps_ground(PSIn i) : SV_Target
{
    float2 p = i.wpos.xy + camera.xy;
    float distance = length(i.wpos);
    float fine = grid_lines(p, 1.0, 0.03) * saturate(1.0 - distance / 80.0);
    float coarse = grid_lines(p, 10.0, 0.12);
    float paved = camera.w;
    float3 albedo = lerp(float3(0.04, 0.097, 0.023), float3(0.08, 0.08, 0.085), paved);
    albedo = lerp(albedo, albedo * 1.6, fine);
    albedo = lerp(albedo, lerp(albedo * 2.5, float3(0.62, 0.62, 0.62), paved), coarse);
    return shade(albedo, lerp(0.95, 0.8, paved), 0.0, 0.0, float3(0.0, 0.0, 0.0), i.wpos, float3(0.0, 0.0, 1.0));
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

// The sky behind everything: the environment's mirror mip and the sun's
// disc (anti-aliased at its rim). Below the horizon, where the ground
// quad ends, the horizon's haze.
float4 ps_sky(PSFull i) : SV_Target
{
    float3 d = normalize(unproject(i.ndc, 1.0));
    float3 c = sky_specular(normalize(float3(d.xy, max(d.z, 0.0))), 0.0);
    float cos_gamma = dot(d, sun_dir.xyz);
    float edge = max(fwidth(cos_gamma), 1e-7);
    c += sun_disc.rgb * smoothstep(sun_disc.w - edge, sun_disc.w + edge, cos_gamma);
    return float4(min(c, MAX_RADIANCE), 0.0);
}

// Screen-space ambient occlusion: how much of the sky a point's
// surroundings hide, from the depth buffer (sample 0 of each pixel), at
// half resolution (one texel per 2x2 pixels; the composite upsamples). A
// disk of samples, 0.8 m in radius in the world (fewer pixels further away,
// capped near the eye), each occluding by the cosine between the normal
// and the direction to the surface it lands on, fading with distance. A
// 4x4 rotation pattern spreads 12 samples over 192 directions; the
// composite's 4x4 blur averages it away. Writes the occlusion and the
// view depth (for that blur).
static const int AO_SAMPLES = 12;
static const float AO_RADIUS = 0.8;
static const float AO_MAX_PIXELS = 160.0;
static const float AO_STRENGTH = 3.5;
static const float BAYER[16] = { 0, 8, 2, 10, 12, 4, 14, 6, 3, 11, 1, 9, 15, 7, 13, 5 };
// The near plane (lib.rs `NEAR`): with reverse-Z and an infinite far plane,
// every view's depth buffer holds NEAR / view depth.
static const float NEAR = 0.05;

float3 position_at(float2 px, float depth)
{
    float2 ndc = float2((px.x - base.x) / base.z * 2.0 - 1.0, 1.0 - (px.y - base.y) / base.w * 2.0);
    return unproject(ndc, depth);
}

float3 neighbour(float2 px)
{
    float2 lo = base.xy + 0.5;
    float2 hi = base.xy + base.zw - 0.5;
    px = clamp(px, lo, hi);
    return position_at(px, LOAD_DEPTH(int2(px)));
}

float2 ps_ao(float4 half_pos : SV_Position) : SV_Target
{
    // The top-left pixel of this texel's 2x2 block, in full resolution
    // (`base` is the view's full-resolution viewport).
    float2 px = floor(half_pos.xy) * 2.0 + 0.5;
    int2 p = int2(px);
    float d = LOAD_DEPTH(p);
    if (d <= 0.0)
        return float2(1.0, 1e6); // sky
    float3 c = position_at(px, d);
    float depth = NEAR / d;
    // Normal from the neighbours on the flatter side of each axis, so it
    // does not bend across an edge.
    float3 l = neighbour(px - float2(1.0, 0.0)), r = neighbour(px + float2(1.0, 0.0));
    float3 u = neighbour(px - float2(0.0, 1.0)), b = neighbour(px + float2(0.0, 1.0));
    float3 dx = dot(r - c, r - c) < dot(c - l, c - l) ? r - c : c - l;
    float3 dy = dot(b - c, b - c) < dot(c - u, c - u) ? b - c : c - u;
    float3 n = normalize(cross(dx, dy));
    if (dot(n, c) > 0.0)
        n = -n;
    float pixels_per_metre = 0.5 * base.w * length(view_proj[1].xyz) / depth;
    float radius = min(AO_RADIUS * pixels_per_metre, AO_MAX_PIXELS);
    if (radius < 1.5)
        return float2(1.0, depth);
    float world_radius = radius / pixels_per_metre;
    float r2 = world_radius * world_radius;
    // 4x4 ordered (Bayer) pattern of starting angles, over the AO texels.
    uint2 q = uint2(half_pos.xy) & 3;
    float angle = (BAYER[q.y * 4 + q.x] + 0.5) / 16.0 * 2.0 * PI;
    float occlusion = 0.0;
    [unroll] for (int k = 0; k < AO_SAMPLES; ++k)
    {
        float t = (k + 0.5) / AO_SAMPLES;
        float a = angle + k * 2.39996; // golden angle
        float2 s = px + float2(cos(a), sin(a)) * (radius * t);
        s = clamp(s, base.xy + 0.5, base.xy + base.zw - 0.5);
        float sd = LOAD_DEPTH(int2(s));
        if (sd <= 0.0)
            continue;
        float3 w = position_at(floor(s) + 0.5, sd) - c;
        float ww = dot(w, w);
        float cosine = dot(w, n) * rsqrt(ww + 1e-6);
        occlusion += saturate(cosine - 0.15) * saturate(1.0 - ww / r2);
    }
    return float2(saturate(1.0 - AO_STRENGTH * occlusion / AO_SAMPLES), depth);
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

float3 linear_to_srgb(float3 c)
{
    return c <= 0.0031308 ? c * 12.92 : 1.055 * pow(c, 1.0 / 2.4) - 0.055;
}

// Composite: ambient occlusion (upsampled with a 4x4 blur of the
// half-resolution texels round the pixel, weighted by how near each one's
// depth is to the pixel's, so it does not bleed across edges) takes its
// share of each sample's sky light; each
// sample is exposed and tone mapped, then they are averaged (resolving
// after the tone curve keeps the edges of bright sky and dark car smooth).
// The shader encodes sRGB itself, with a little dither against banding in
// the sky.
float4 ps_composite(float4 pos : SV_Position) : SV_Target
{
    int2 p = int2(pos.xy);
    float ao = 1.0;
    if (flags.y > 0.5)
    {
        float d = LOAD_DEPTH(p);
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
    float3 c = 0.0;
    [unroll] for (int s = 0; s < MSAA_SAMPLES; ++s)
    {
        float4 h = LOAD_HDR(p, s);
        c += tonemap(h.rgb * (1.0 - h.a * (1.0 - ao)) * flags.w);
    }
    c = linear_to_srgb(c / MSAA_SAMPLES);
    // Interleaved gradient noise, +-half a step.
    float noise = frac(52.9829189 * frac(dot(pos.xy, float2(0.06711056, 0.00583715))));
    return float4(c + (noise - 0.5) / 255.0, 1.0);
}

// 2D overlay (HUD): clip-space rectangles with a linear RGBA colour, alpha
// blended over the tone-mapped image.
struct VSOverlayIn
{
    float2 pos : POSITION;
    float4 col : COLOR;
};

struct PSOverlayIn
{
    float4 pos : SV_Position;
    float4 col : TEXCOORD0;
};

PSOverlayIn vs_overlay(VSOverlayIn i)
{
    PSOverlayIn o;
    o.pos = float4(i.pos, 0.0, 1.0);
    o.col = i.col;
    return o;
}

float4 ps_overlay(PSOverlayIn i) : SV_Target
{
    return i.col;
}
