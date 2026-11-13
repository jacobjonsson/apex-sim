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

static const float3 SKY = float3(0.35, 0.55, 0.85);
static const float3 SUN = float3(0.33, 0.44, 0.83); // normalised, from above-front-left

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

float3 fog(float3 c, float distance)
{
    return lerp(SKY, c, exp(-distance / 1500.0));
}

// Grass-ish ground colour seen in reflections below the horizon.
static const float3 GROUND_REFLECTION = float3(0.05, 0.07, 0.04);
static const float PI = 3.14159265;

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
    float ndl = saturate(dot(n, SUN));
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
    float highlight = pow(max(dot(n, h), 1e-6), power) * (power + 8.0) / (8.0 * PI) * saturate(dot(n, SUN));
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
