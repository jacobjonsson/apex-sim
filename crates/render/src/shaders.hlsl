// apex-sim shaders. Compiled at startup with D3DCompile (shader model 5.1).
//
// Positions arrive camera-relative (the CPU subtracts the camera position in
// double precision), so world-space distances here are distances from the eye.

cbuffer Draw : register(b0)
{
    row_major float4x4 view_proj; // camera-relative world -> clip
    row_major float4x4 world;     // object -> camera-relative world
    float4 base;                  // material: linear RGB, w: roughness
    float4 emissive;              // material: linear RGB, w: specular (F0)
    float4 normal_scale;          // xyz: 1 / scale^2 (normals: inverse transpose)
    float4 camera;                // xy: camera world xy mod 100 m, z: camera height, w: 1 = paved ground
};

// Per frame, shared by every draw and view: the sun's shadow map cascades
// (`shadow.rs`).
cbuffer Frame : register(b1)
{
    row_major float4x4 shadow_proj[2]; // camera-relative world -> shadow clip (reverse-Z)
    float4 shadow_params[2];           // x: texel [m], y: depth per metre, z: 1 / map size
    float4 shadow_on;                  // x: 1 = shadows on
};

Texture2DArray<float> shadow_map : register(t0);
SamplerComparisonState shadow_sampler : register(s0);

static const float3 SKY = float3(0.35, 0.55, 0.85);
static const float3 SUN = float3(0.33, 0.44, 0.83); // from above-front-left (shadow::SUN)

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
    if (shadow_on.x < 0.5)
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

float3 fog(float3 c, float distance)
{
    return lerp(SKY, c, exp(-distance / 1500.0));
}

// Grass-ish ground colour seen in reflections below the horizon.
static const float3 GROUND_REFLECTION = float3(0.05, 0.07, 0.04);
static const float PI = 3.14159265;

// Only faces the sun reaches need the shadow map looked up.
bool ndl_visible(float3 n)
{
    return dot(n, SUN) > 0.0;
}

// The material model shared by boxes and meshes. Diffuse is the original
// look (30 % ambient + 70 % sun, Lambert), so a material with specular 0
// shades exactly as before. With specular > 0 a glossy layer goes on top:
// normalised Blinn-Phong sun highlight and a sky/ground reflection blurred
// towards the average sky by roughness, both weighted by Schlick Fresnel,
// with the diffuse taking what the layer does not reflect.
float4 ps_lit(PSIn i) : SV_Target
{
    float3 n = normalize(i.nrm);
    float3 v = -normalize(i.wpos);
    // The shadow scales only the sun's share: diffuse and highlight.
    float sun = ndl_visible(n) ? sun_visibility(i.wpos, n) : 1.0;
    float ndl = saturate(dot(n, SUN)) * sun;
    // For the glossy layer, a smooth normal turned away from the eye (along
    // a silhouette) is bent back to face it, or the reflection flips.
    n = normalize(n + v * (saturate(-dot(n, v)) + 1e-3));
    float3 albedo = base.rgb * i.col;
    float roughness = clamp(base.w, 0.03, 1.0);
    float f0 = emissive.w;
    float ndv = saturate(dot(n, v));
    // Fresnel; the last factor fades the whole layer out as F0 -> 0.
    float fresnel = (f0 + (1.0 - f0) * pow(1.0 - ndv, 5.0)) * saturate(f0 * 25.0);
    float a = roughness * roughness;
    // At least 1: pow(0, 0) is NaN on the GPU (exp2(0 * -inf)), which
    // blackened every face turned from the sun even with the layer off.
    float power = clamp(2.0 / (a * a) - 2.0, 1.0, 4096.0);
    float3 h = normalize(SUN + v);
    float highlight = pow(max(dot(n, h), 1e-6), power) * (power + 8.0) / (8.0 * PI) * saturate(dot(n, SUN)) * sun;
    float3 r = reflect(-v, n);
    float3 env = lerp(GROUND_REFLECTION, SKY, smoothstep(-0.15, 0.25, r.z));
    env = lerp(env, 0.5 * (SKY + GROUND_REFLECTION), roughness);
    // Metals tint their reflection with the base colour.
    float3 tint = lerp(float3(1.0, 1.0, 1.0), albedo / max(max(albedo.r, albedo.g), max(albedo.b, 1e-3)), saturate(f0 * 2.0 - 0.4));
    float3 c = albedo * (0.3 + 0.7 * ndl) * (1.0 - fresnel)
             + fresnel * tint * (env + highlight)
             + emissive.rgb;
    return float4(fog(c, length(i.wpos)), 1.0);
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

float4 ps_ground(PSIn i) : SV_Target
{
    float2 p = i.wpos.xy + camera.xy;
    float distance = length(i.wpos);
    float fine = grid_lines(p, 1.0, 0.03) * saturate(1.0 - distance / 80.0);
    float coarse = grid_lines(p, 10.0, 0.12);
    // Terrain: mown grass, with a faint survey grid for judging speed.
    float3 c = lerp(float3(0.035, 0.085, 0.02), float3(0.07, 0.07, 0.075), camera.w);
    c = lerp(c, c * 1.6, fine);
    c = lerp(c, lerp(c * 2.5, float3(0.55, 0.55, 0.55), camera.w), coarse);
    // Unlit, but the colours are what the lit level ground would be (30 %
    // ambient + 70 % sun at N.L = 0.83): in shadow only the ambient is left.
    float3 up = float3(0.0, 0.0, 1.0);
    float ambient = 0.3 / (0.3 + 0.7 * SUN.z);
    c *= lerp(ambient, 1.0, sun_visibility(i.wpos, up));
    return float4(fog(c, distance), 1.0);
}

// 2D overlay (HUD): clip-space rectangles with a linear RGBA colour, alpha
// blended over the resolved 3D image.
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
