#ifndef MSAA_SAMPLES
#define MSAA_SAMPLES 1
#endif

cbuffer Draw : register(b0)
{
    row_major float4x4 view_proj;
    row_major float4x4 world;
    float4 base;
    float4 emissive;
    float4 normal_scale;
    float4 camera;
    float4 surface;
    float4 cover;
};

cbuffer Frame : register(b1)
{
    row_major float4x4 shadow_proj[3];
    float4 shadow_params[3];
    float4 flags;
    float4 sun_dir;
    float4 sun_light;
    float4 sun_disc;
    float4 sh[9];
    float4 tiles[2];
    float4 detail_params;
    float4 layer_mean[5];
    float4 track_params;
    float4 ground_params;
    float4 cover_tones[3];
    float4 ap_rayleigh;
    float4 ap_mie;
    float4 sun_flat;
    float4 lut_sizes;
    float4 cloud_params;
    float4 cloud_shape;
    float4 cloud_where;
    float4 cloud_sun;
    float4 cloud_ambient;
    float4 weather;
    float4 motion;
    float4 rain_box;
    float4 visor;
    float4 grade;
};

Texture2DArray<float> shadow_map : register(t0);
TextureCube<float4> env_map : register(t1);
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
Texture2D<float2> ao_tex : register(t4);
Texture2DArray<float4> albedo_tex : register(t5);
Texture2DArray<float4> detail_tex : register(t6);
Texture2D<float> track_tex : register(t7);
Texture2D<float4> ground_tex : register(t8);
Texture2D<float4> sky_view_tex : register(t9);
Texture3D<float4> aerial_tex : register(t10);
Texture2D<float> cloud_tex : register(t11);
Texture2D<float4> mirror_tex : register(t12);
Texture2D<float> ao_depth_tex : register(t13);
Texture2D<float4> ssr_tex : register(t14);
Texture2D<float4> ssr_raw_tex : register(t15);
Texture2D<float4> ssr_b_tex : register(t16);
Texture2DArray<float4> mesh_color_tex : register(t17);
Texture2DArray<float4> mesh_orm_tex : register(t18);
Texture2DArray<float2> mesh_normal_tex : register(t19);
StructuredBuffer<float4> visor_cells : register(t20);
SamplerComparisonState shadow_sampler : register(s0);
SamplerState linear_clamp : register(s1);
SamplerState aniso_wrap : register(s2);
SamplerState ground_wrap : register(s3);

static const float PI = 3.14159265;
static const float CLEARCOAT_ROUGHNESS = 0.08;
static const float EARTH_RADIUS = 6360000.0;
static const float MAX_RADIANCE = 60000.0;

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
#define KIND(k) (1u << (k))
static const uint LIT_PLAIN = KIND(DETAIL_NONE);
static const uint LIT_CAR = KIND(DETAIL_NONE) | KIND(DETAIL_MIRROR) | KIND(DETAIL_CARBON) | KIND(DETAIL_BRUSHED) | KIND(DETAIL_TURNED) | KIND(DETAIL_TEXTURED);
static const uint LIT_SCENERY = KIND(DETAIL_NONE) | KIND(DETAIL_FOLIAGE);
static const uint LIT_TRACK = KIND(DETAIL_ASPHALT) | KIND(DETAIL_LINE) | KIND(DETAIL_KERB) | KIND(DETAIL_GRAVEL);
static const uint LIT_TERRAIN = KIND(DETAIL_TERRAIN);
static const uint LIT_GRASS = KIND(DETAIL_GRASS) | KIND(DETAIL_FENCE) | KIND(DETAIL_SPOKES) | KIND(DETAIL_GLASS) | KIND(DETAIL_LEAVES);
static const float MAX_MIRRORS = 3.0;
static const float MIRROR_REFLECTANCE = 0.85;
static const uint LAYER_ASPHALT = 0;
static const uint LAYER_CONCRETE = 1;
static const uint LAYER_GRASS = 2;
static const uint LAYER_SOIL = 3;
static const uint LAYER_GRAVEL = 4;
static const uint LAYER_MACRO = 5;

static const uint VIEW_BEAUTY = 0;
static const uint VIEW_DEPTH = 1;
static const uint VIEW_NORMALS = 2;
static const uint VIEW_ALBEDO = 3;
static const uint VIEW_MATERIAL = 4;
static const uint VIEW_SHADOW = 5;
static const uint VIEW_OCCLUSION = 6;
static const uint VIEW_OBJECT = 7;
static const float VIEW_DEPTH_FAR = 20000.0;

uint diagnostic_view()
{
    return (uint)(grade.z + 0.5);
}

bool diagnosing()
{
    return diagnostic_view() != VIEW_BEAUTY;
}

uint object_hash(uint v)
{
    uint s = v * 747796405u + 2891336453u;
    uint w = ((s >> ((s >> 28u) + 4u)) ^ s) * 277803737u;
    return (w >> 22u) ^ w;
}

float3 object_colour()
{
    uint h = object_hash(asuint(base.x));
    h = object_hash(h ^ asuint(base.y));
    h = object_hash(h ^ asuint(base.z));
    h = object_hash(h ^ asuint(emissive.w));
    h = object_hash(h ^ asuint(world._m03));
    h = object_hash(h ^ asuint(world._m13));
    h = object_hash(h ^ asuint(world._m23));
    return float3(h & 255u, (h >> 8) & 255u, (h >> 16) & 255u) / 255.0;
}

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

float4 vs_shadow(float3 pos : POSITION) : SV_Position
{
    return mul(view_proj, mul(world, float4(pos, 1.0)));
}

struct PSCutShadowIn
{
    float4 pos : SV_Position;
    float2 uv : TEXCOORD0;
};

PSCutShadowIn vs_shadow_cut_out(VSColoredIn i)
{
    PSCutShadowIn o;
    o.pos = mul(view_proj, mul(world, float4(i.pos, 1.0)));
    o.uv = i.uv;
    return o;
}

float cascade_visibility(uint k, float3 wpos, float3 n, float beyond, out bool inside)
{
    float texel = shadow_params[k].x;
    float3 p = wpos + n * (1.5 * texel);
    float4 c = mul(shadow_proj[k], float4(p, 1.0));
    float2 uv = float2(0.5 + 0.5 * c.x, 0.5 - 0.5 * c.y);
    float edge = 3.0 * shadow_params[k].z;
    inside = all(uv > edge) && all(uv < 1.0 - edge) && c.z > 0.0 && c.z < 1.0;
    if (!inside)
        return 1.0;
    float ref = c.z + shadow_params[k].y * (texel + beyond);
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

float cascade_fade(uint k, float3 wpos)
{
    float4 c = mul(shadow_proj[k], float4(wpos, 1.0));
    return saturate((max(max(abs(c.x), abs(c.y)), abs(2.0 * c.z - 1.0)) - 0.8) / 0.2);
}

float sun_visibility(float3 wpos, float3 n)
{
    if (flags.x < 0.5)
        return 1.0;
    bool inside;
    float v = cascade_visibility(0, wpos, n, 0.0, inside);
    if (inside)
    {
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

float3 sky_specular(float3 dir, float roughness)
{
    return env_map.SampleLevel(linear_clamp, dir, roughness * flags.z).rgb;
}

float3 optical_depth(float distance, float rise)
{
    float2 x = rise * float2(ap_rayleigh.w, ap_mie.w);
    float2 f = select(abs(x) < 1e-4, 1.0 - 0.5 * x, (1.0 - exp(-x)) / x);
    return distance * (ap_rayleigh.rgb * f.x + ap_mie.rgb * f.y);
}

float sun_azimuth(float3 d)
{
    float l = length(d.xy);
    return l > 1e-6 ? acos(clamp(dot(d.xy / l, sun_flat.xy), -1.0, 1.0)) / PI : 0.0;
}

float3 clear_sky(float3 d)
{
    float2 uv = float2(sun_azimuth(d), sqrt(asin(saturate(d.z)) / (0.5 * PI)));
    uv = (uv * (lut_sizes.xy - 1.0) + 0.5) / lut_sizes.xy;
    return sky_view_tex.SampleLevel(linear_clamp, uv, 0).rgb;
}

float3 inscatter(float3 d, float distance)
{
    float s = clamp(d.z, -1.0, 1.0);
    float3 uvw = float3(sun_azimuth(d), 0.5 + 0.5 * sign(s) * sqrt(abs(s)), sqrt(saturate(distance / sun_flat.w)));
    uvw = (uvw * (lut_sizes.z - 1.0) + 0.5) / lut_sizes.z;
    return aerial_tex.SampleLevel(linear_clamp, uvw, 0).rgb;
}

float3 aerial(float3 c, float3 wpos, out float3 transmittance)
{
    float distance = length(wpos);
    transmittance = exp(-optical_depth(distance, wpos.z));
    return c * transmittance + inscatter(wpos / max(distance, 1e-6), distance);
}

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

float cloud_shadow(float3 wpos)
{
    if (sun_flat.z < 0.5 || sun_dir.z <= 0.0)
        return 1.0;
    float k = (cloud_params.x - (wpos.z + cloud_where.z)) / max(sun_dir.z, 0.05);
    float2 p = wpos.xy + cloud_where.xy + sun_dir.xy * k;
    float slant = min(1.0 / max(sun_dir.z, 1e-3), cloud_shape.y);
    return exp(-cloud_density(p, 0.0, 0.0) * cloud_shape.x * slant);
}

float layer_distance(float mu)
{
    float c = cloud_params.x * (2.0 * EARTH_RADIUS + cloud_params.x);
    float rm = EARTH_RADIUS * max(mu, 0.0);
    return c / (rm + sqrt(rm * rm + c));
}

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

float4 diagnostic_texel(float3 albedo, float roughness, float metallic, float clearcoat, float3 wpos, float3 ng, float3 ns, float occlusion)
{
    uint view = diagnostic_view();
    float3 c = 0.0;
    if (view == VIEW_NORMALS)
        c = normalize(ns) * 0.5 + 0.5;
    else if (view == VIEW_ALBEDO)
        c = albedo;
    else if (view == VIEW_MATERIAL)
        c = float3(saturate(roughness), saturate(metallic), saturate(clearcoat));
    else if (view == VIEW_SHADOW)
        c = dot(ng, sun_dir.xyz) > 0.0 ? sun_visibility(wpos, ng) * cloud_shadow(wpos) : 0.0;
    else if (view == VIEW_OCCLUSION)
        c = occlusion;
    else if (view == VIEW_OBJECT)
        c = object_colour();
    return float4(c, 0.0);
}

float4 shade_detailed(float3 albedo, float roughness, float metallic, float clearcoat, float3 emitted, float3 wpos, float3 ng, float3 ns, float occlusion)
{
    [branch] if (diagnosing())
        return diagnostic_texel(albedo, roughness, metallic, clearcoat, wpos, ng, ns, occlusion);
    float distance = length(wpos);
    float3 v = -wpos / max(distance, 1e-6);
    float3 l = sun_dir.xyz;
    float facing = dot(ng, l) > 0.0 ? 1.0 : 0.0;
    float sun = (facing > 0.0 ? sun_visibility(wpos, ng) : 1.0) * cloud_shadow(wpos);
    float3 n = normalize(ns + v * (saturate(-dot(ns, v)) + 1e-3));
    float ndv = max(dot(n, v), 1e-4);
    roughness = clamp(roughness, 0.03, 1.0);
    float a = roughness * roughness;
    float3 f0 = lerp(float3(0.04, 0.04, 0.04), albedo, metallic);
    float3 diffuse = albedo * (1.0 - metallic);

    float3 h = normalize(l + v);
    float ndl = saturate(dot(n, l));
    float ndh = saturate(dot(n, h));
    float vdh = saturate(dot(v, h));
    float3 f = fresnel(f0, vdh);
    float3 brdf = (diffuse / PI * (1.0 - f) * saturate(dot(ns, l)) + ggx_d(ndh, a) * smith_v(ndv, ndl, a) * f * ndl) * facing;
    float3 direct = brdf * sun_light.rgb * sun;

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

struct Texel
{
    float3 albedo;
    float roughness;
    float2 nxy;
    float paint;
    float cavity;
};

static const float GROUND_TEXELS_PER_M = 256.0;

float ground_texels(float2 dx, float2 dy)
{
    float major = max(max(length(dx), length(dy)), 1e-12);
    float minor = abs(dx.x * dy.y - dx.y * dy.x) / major;
    return max(minor, major / 8.0);
}

Texel fetch_layer(uint layer, float2 uv, float2 dx, float2 dy)
{
    float4 a, d;
    if (layer == LAYER_GRASS || layer == LAYER_SOIL)
    {
        float g = detail_params.w;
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

float2 world_xy(float3 wpos)
{
    return wpos.xy + camera.xy;
}

float2 rotate345(float2 p)
{
    return float2(0.8 * p.x - 0.6 * p.y, 0.6 * p.x + 0.8 * p.y);
}

float2 unrotate345(float2 p)
{
    return float2(0.8 * p.x + 0.6 * p.y, -0.6 * p.x + 0.8 * p.y);
}

float4 macro_noise(float2 p)
{
    return detail_tex.Sample(ground_wrap, float3(p * detail_params.x, LAYER_MACRO));
}

struct Footprint
{
    float2 p;
    float2 dx;
    float2 dy;
};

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

float3 detail_normal(float3 ng, float2 nxy, float strength)
{
    nxy *= strength;
    float3 t = normalize(float3(1.0, 0.0, 0.0) - ng * ng.x);
    float3 b = cross(ng, t);
    float z = sqrt(saturate(1.0 - dot(nxy, nxy)));
    return normalize(t * nxy.x + b * nxy.y + ng * z);
}

float rubber_at(float2 track)
{
    if (detail_params.z < 0.5)
        return 0.0;
    float2 uv = float2(track.y * track_params.x, (track.x + track_params.z) * track_params.y);
    return track_tex.Sample(aniso_wrap, uv);
}

Texel asphalt(Footprint f, float2 track, float3 tone, float roughness, float4 m)
{
    Texel t = layer_at(LAYER_ASPHALT, f, m.x, 1.0);
    float4 mean = layer_mean[LAYER_ASPHALT];
    t.albedo = tone * t.albedo / mean.rgb * lerp(0.85, 1.15, m.y);
    t.roughness = roughness * t.roughness / mean.a;
    float r = rubber_at(track);
    t.albedo *= lerp(1.0, 0.62, r);
    t.roughness *= lerp(1.0, 0.82, r);
    t.nxy *= lerp(1.0, 0.6, r);
    return t;
}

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

void wet_surface(inout Texel t, inout float3 ns, inout float occlusion, float3 ng, float2 water, float porous, float wet_roughness, float2 p)
{
    float wet = water.x;
    float puddle = water.y;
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

static const float SSR_ROUGHNESS = 0.4;
static const float SSR_LEVELS = 15.0;

float scene_alpha(float share, float roughness)
{
    if (share < 0.0)
        return share;
    float level = round(saturate(1.0 - roughness / SSR_ROUGHNESS) * SSR_LEVELS);
    return min(share, 0.995) + 2.0 * level;
}

float2 decode_alpha(float a)
{
    float level = select(a >= 2.0, floor(a * 0.5), 0.0);
    return float2(level, a - 2.0 * level);
}

bool of_kinds(uint left, uint kind, uint set)
{
    return (left & set) != 0 && ((left & ~set) == 0 || (KIND(kind) & set) != 0);
}

static const float MOW_WIDTH = 1.6;
static const float3 GROUND_PAVED = float3(0.09, 0.09, 0.088);
static const float MOW_STRENGTH = 0.2;
static const float2 MOW_LAWN = float2(0.927, 0.375);

float mowing(float2 track, float2 p, float3 wpos, float patch)
{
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
    float tri = abs(frac(0.5 * x) * 2.0 - 1.0) * 2.0 - 1.0;
    float band = clamp(tri / (2.0 * fw), -1.0, 1.0);
    float fade = saturate(1.5 - 2.0 * fw);
    float3 v = -wpos / max(length(wpos), 1e-6);
    float2 look = -v.xy / max(length(v.xy), 1e-4);
    float low = saturate(1.0 - v.z);
    float mown = verge ? 1.0 : 0.6 * smoothstep(0.4, 0.6, patch);
    return 1.0 + MOW_STRENGTH * mown * fade * low * band * dot(look, dir);
}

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
        Texel a = asphalt(f, track, float3(0.045, 0.045, 0.05), 0.8, m);
        float paint = saturate(a.paint * lerp(0.75, 1.1, m.z));
        float r = rubber_at(track);
        t = a;
        t.albedo = lerp(a.albedo, col * lerp(1.0, 0.55, r) * (0.92 + 0.08 * a.cavity), paint);
        t.roughness = lerp(a.roughness, roughness, paint);
        ns = detail_normal(ng, a.nxy, 1.0 - 0.7 * paint);
        occlusion = lerp(lerp(1.0, a.cavity, 0.6), 1.0, paint);
        [branch] if (weather.x > 0.0)
            wet_surface(t, ns, occlusion, ng, water_at(m.w + 0.25 * (1.0 - a.cavity), rubber_at(track)), lerp(0.55, 0.15, paint), lerp(0.22, 0.08, paint), f.p);
    }
    else if (of_kinds(kinds & ~(KIND(DETAIL_ASPHALT) | KIND(DETAIL_LINE)), kind, KIND(DETAIL_KERB)))
    {
        t = layer_at(LAYER_CONCRETE, f, m.x, 1.0);
        float paint = saturate(t.paint * lerp(0.85, 1.05, m.z));
        float3 paint_col = col * (0.9 + 0.1 * t.cavity);
        t.albedo = lerp(t.albedo, paint_col, paint) * lerp(0.8, 1.0, m.w);
        t.albedo *= lerp(1.0, 0.6, rubber_at(track));
        t.roughness = lerp(t.roughness, roughness, paint);
        ns = detail_normal(ng, t.nxy, 1.0 - 0.6 * paint);
        occlusion = lerp(1.0, t.cavity, 0.5);
        [branch] if (weather.x > 0.0)
        {
            float2 water = water_at(m.w, rubber_at(track));
            wet_surface(t, ns, occlusion, ng, float2(water.x, 0.3 * water.y), lerp(0.4, 0.15, paint), lerp(0.25, 0.08, paint), f.p);
        }
    }
    else if (of_kinds(kinds & ~(KIND(DETAIL_ASPHALT) | KIND(DETAIL_LINE) | KIND(DETAIL_KERB)), kind, KIND(DETAIL_GRAVEL)))
    {
        t = layer_at(LAYER_GRAVEL, f, m.x, 1.0);
        float4 mean = layer_mean[LAYER_GRAVEL];
        t.albedo = col * t.albedo / mean.rgb * lerp(0.85, 1.12, m.y) * lerp(0.92, 1.05, m.z);
        t.roughness = roughness * t.roughness / mean.a;
        ns = detail_normal(ng, t.nxy, 1.0);
        occlusion = lerp(1.0, t.cavity, 0.7);
        [branch] if (weather.x > 0.0)
        {
            float2 water = water_at(m.w, 0.0);
            wet_surface(t, ns, occlusion, ng, float2(water.x, 0.0), 0.45, 0.3, f.p);
        }
    }
    else
    {
        bool mapped = of_kinds(kinds, kind, KIND(DETAIL_TERRAIN)) && detail_params.y > 0.5;
        float2 guv = (wpos.xy + ground_params.xy) * ground_params.zw;
        float4 cover = float4(0.0, 0.0, 0.0, 0.0);
        [branch] if (mapped)
            cover = ground_tex.Sample(linear_clamp, float2(guv.x, 0.5 + 0.5 * guv.y));
        float lawn = saturate(1.0 - cover.r - cover.g - cover.b - cover.a);
        float plants = lawn + cover.g + cover.b;
        Texel g = layer_at(LAYER_GRASS, f, m.x, 1.0);
        float far_weight = 0.6 * smoothstep(12.0, 60.0, distance);
        [branch] if (far_weight > 0.0)
        {
            Footprint turned = f;
            turned.p = rotate345(f.p);
            turned.dx = rotate345(f.dx);
            turned.dy = rotate345(f.dy);
            Texel wide = layer_at(LAYER_GRASS, turned, m.y, 0.2);
            g.albedo = lerp(g.albedo, wide.albedo, far_weight);
            g.roughness = lerp(g.roughness, wide.roughness, far_weight);
        }
        float4 mean = layer_mean[LAYER_GRASS];
        float3 tint = lerp(float3(1.15, 1.02, 0.72), float3(0.88, 1.03, 0.98), m.z) * lerp(0.82, 1.12, m.w);
        float3 tone = plants > 1e-3 ? (col * lawn + cover_tones[1].rgb * cover.g + cover_tones[2].rgb * cover.b) / plants : col;
        g.albedo = tone * g.albedo / mean.rgb * tint;
        if (of_kinds(kinds, kind, KIND(DETAIL_TERRAIN)))
            g.albedo *= lerp(1.0, mowing(track, f.p, wpos, m.y), plants > 1e-3 ? lawn / plants : 1.0);
        g.roughness = roughness * g.roughness / mean.a;
        t = g;
        float3 base_n = ng;
        float sky = 1.0;
        float low = m.w;
        if (of_kinds(kinds, kind, KIND(DETAIL_TERRAIN)) && detail_params.y > 0.5)
        {
            float4 gm = ground_tex.Sample(linear_clamp, float2(guv.x, 0.5 * guv.y));
            float2 gxy = gm.xy * 2.0 - 1.0;
            base_n = normalize(float3(gxy, sqrt(saturate(1.0 - dot(gxy, gxy)))));
            sky = gm.w;
            float exposure = gm.z * 2.0 - 1.0;
            low = lerp(m.w, 0.5 - 0.5 * exposure, 0.6);
            float3 dry = exposure > 0.0 ? float3(1.25, 1.08, 0.7) : float3(0.85, 1.0, 0.95);
            t.albedo *= lerp(float3(1.0, 1.0, 1.0), dry, abs(exposure));
            float slope = 1.0 - base_n.z;
            float soil = smoothstep(0.08, 0.2, slope + 0.08 * (m.y - 0.5) + 0.05 * max(exposure, 0.0));
            float dune = saturate(2.0 * (1.0 - lawn));
            [branch] if (soil > 0.0)
            {
                Texel s = layer_at(LAYER_SOIL, f, m.z, 1.0);
                s.albedo = lerp(s.albedo, cover_tones[0].rgb * s.albedo / layer_mean[LAYER_SOIL].rgb, dune) * lerp(0.8, 1.1, m.w);
                t = mix_texel(t, s, soil);
            }
            float bare = cover.r + cover.a;
            [branch] if (bare > 0.004)
            {
                Texel sd = layer_at(LAYER_SOIL, f, m.z, 1.0);
                sd.albedo = cover_tones[0].rgb * sd.albedo / layer_mean[LAYER_SOIL].rgb * lerp(0.9, 1.08, m.w);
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

float lattice_hash(float3 c)
{
    c = c - 2000.0 * floor(c / 2000.0);
    float3 p = frac(c * 0.3183099 + 0.1) * 17.0;
    return frac(p.x * p.y * p.z * (p.x + p.y + p.z));
}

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

float3 sun_through_leaves(float3 albedo, float3 wpos, float3 ng)
{
    float3 l = sun_dir.xyz;
    float back = -dot(ng, l);
    [branch] if (back <= 0.0)
        return float3(0.0, 0.0, 0.0);
    float3 v = -wpos / max(length(wpos), 1e-6);
    float through = back * (0.35 + 0.65 * pow(saturate(dot(-v, l)), 3.0)) * cloud_shadow(wpos);
    float3 t = exp(-optical_depth(length(wpos), wpos.z));
    return albedo * sun_light.rgb * (0.12 / PI) * through * t;
}

float4 shade_crown(float3 col, float roughness, float3 wpos, float3 ng, float3 p, float2 uv, out float3 cut);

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
    float clump = 0.5;
    float n = 0.5;
    float3 ns = ng;
    [branch] if (fade > 0.0)
    {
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

float wire_coverage(float a, float w)
{
    float fw = max(fwidth(a), 1e-4);
    float dist = 0.5 - abs(frac(a) - 0.5);
    float sharp = saturate((0.5 * w - dist) / fw + 0.5);
    return lerp(sharp, w, smoothstep(0.3, 1.0, fw));
}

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

struct PSLeafIn
{
    float4 pos : SV_Position;
    float3 wpos : TEXCOORD0;
    float3 nrm : TEXCOORD1;
    float3 col : TEXCOORD2;
    float2 uv : TEXCOORD3;
    float2 card : TEXCOORD4;
    nointerpolation float4 light : TEXCOORD5;
    nointerpolation float3 haze : TEXCOORD6;
    nointerpolation float3 sky : TEXCOORD7;
};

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
    uint3 p = asuint(i.pos);
    o.card = float2(length(i.uv) * 0.70710678, (pcg(p.x ^ pcg(p.y ^ pcg(p.z))) >> 8) * (1.0 / 16777216.0));
    o.light = 0.0;
    o.haze = 0.0;
    o.sky = 0.0;
    return o;
}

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
        float3 n = normalize(ng + v * 0.6);
        o.sky = sky_specular(reflect(-v, n), clamp(base.w, 0.03, 1.0));
    }
    return o;
}

PSLeafIn vs_leaves_shadow(VSColoredIn i)
{
    float3 c = mul(world, float4(i.pos, 1.0)).xyz;
    float s = length(i.uv) * 0.70710678;
    PSLeafIn o = leaf_vertex(i, c - sun_dir.xyz * (1.5 * s), sun_dir.xyz);
    float beyond = (o.pos.z - 1.0) / length(view_proj[2].xyz);
    float fall = (c.z + s - camera.y) / max(sun_dir.z, 0.03);
    bool blurred = beyond > camera.x;
    float keep = blurred ? max(camera.x / beyond, surface.z > 1.5 ? 0.35 : 0.8) : 1.0;
    o.nrm = float3(blurred ? 1.0 : 0.0, keep, 0.0);
    if (o.pos.z < 0.0 || beyond > camera.w || beyond > fall || o.card.y >= keep)
        o.pos = float4(2.0, 2.0, 0.5, 1.0);
    return o;
}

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

float leaf_fill(float2 q, float seed, float density, out float2 grad)
{
    float2 gn;
    float n = noise2(q * 1.8 + seed * 61.0, gn);
    grad = -1.7 * density * q + 1.62 * gn;
    return density * (1.4 - 0.85 * dot(q, q)) + 0.9 * (n - 0.5);
}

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
        float a = needles ? (g.y - 0.5) * 1.4 + (h.x > 0.5 ? 0.0 : PI) : g.y * 2.0 * PI;
        float2 r = p - centre;
        float ca = cos(a);
        float sa = sin(a);
        r = float2(ca * r.x + sa * r.y, -sa * r.x + ca * r.y);
        float2 radii = radii_base * (0.8 + 0.4 * h.x);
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
    grad *= size / s;
    leaf = hash2(uint2(int2(floor(p)) + 65536));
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

float4 shade_crown(float3 col, float roughness, float3 wpos, float3 ng, float3 p, float2 uv, out float3 cut)
{
    bool bark = uv.x > 0.5;
    bool needles = uv.y > 0.5;
    float size = max(surface.w * (needles ? 0.8 : 1.0), 0.02);
    float clump = noise3(p * 2.0);
    precise float3 a = abs(cross(ddx(wpos), ddy(wpos)));
    precise float ragged = (clump - 0.5) * 0.5 * max(a.x, max(a.y, a.z));
    bool top = a.z + ragged > max(a.x, a.y);
    bool side_x = a.x + ragged > a.y;
    precise float2 q = (top ? p.xy : (side_x ? p.yz + 17.0 * size : p.xz + 41.0 * size)) / size;
    precise float fw = max(length(fwidth(q)), 1e-4);
    precise float cover = 1.0;
    cut = float3(cover, clump, 1.0);
    [branch] if (bark)
        return shade(col, roughness, 0.0, 0.0, float3(0.0, 0.0, 0.0), wpos, ng);
    float far_weight = smoothstep(0.5, 1.6, fw);
    float2 leaf = float2(0.5, 0.5);
    [branch] if (far_weight < 1.0)
    {
        precise float d = nearest_leaf(q, needles, true, 1.0, 0.0, leaf);
        cover = lerp(saturate(0.5 - d / fw), 1.0, far_weight);
        cut = float3(cover, clump, lerp(leaf.x, 1.0, far_weight));
        leaf = lerp(leaf, float2(0.5, 0.5), far_weight);
    }
    float3 v = -wpos / max(length(wpos), 1e-6);
    float3 tilt = float3(leaf.x, leaf.y, frac(leaf.x * 7.31 + leaf.y * 3.17)) - 0.5;
    float3 ns = normalize(ng + tilt * (0.9 * cover) + v * 0.6);
    float3 albedo = col * lerp(0.75, 1.2, frac(leaf.x * 3.7 + leaf.y * 1.3)) * lerp(0.85, 1.15, clump);
    float gap = 1.0 - cover;
    albedo *= 1.0 - 0.55 * gap;
    float4 c = shade_detailed(albedo, roughness, 0.0, 0.0, float3(0.0, 0.0, 0.0), wpos, ng, ns, (1.0 - 0.6 * gap) * lerp(0.75, 1.0, clump));
    c.rgb += sun_through_leaves(albedo, wpos, ng);
    return c;
}

uint hashed_mask(float cover, uint h)
{
    float dither = (h >> 8) * (1.0 / 16777216.0);
    uint n = (uint)min(floor(cover * MSAA_SAMPLES + dither), (float)MSAA_SAMPLES);
    uint all_samples = (1u << MSAA_SAMPLES) - 1u;
    uint mask = (1u << n) - 1u;
    uint turn = (h & 0xffu) % MSAA_SAMPLES;
    return ((mask << turn) | (mask >> (MSAA_SAMPLES - turn))) & all_samples;
}

uint card_mask(float cover, float2 uv, float seed)
{
    float level = floor(log2(max(0.5 * length(fwidth(uv)), 1.0 / 4096.0)));
    int2 c = (int2)floor(uv / exp2(level));
    uint2 u = (uint2)c;
    uint card = (uint)(seed * 16777216.0 + 0.5);
    return hashed_mask(cover, pcg(u.x + pcg(u.y + pcg(card + pcg((uint)(int)level + 64u)))));
}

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

float4 ps_leaves(PSLeafIn i, out uint coverage : SV_Coverage) : SV_Target
{
    float2 leaf;
    float cover = leaf_cover(i.uv, i.card.x, i.card.y, leaf);
    coverage = card_mask(cover, i.uv, i.card.y);
    if (coverage == 0)
        discard;
    float3 ng = normalize(i.nrm);
    float3 tilt = float3(leaf.x, leaf.y, frac(leaf.x * 7.31 + leaf.y * 3.17)) - 0.5;
    float3 v = -i.wpos / max(length(i.wpos), 1e-6);
    float3 ns = normalize(ng + tilt * 0.9 + v * 0.6);
    float3 albedo = base.rgb * i.col * lerp(0.75, 1.2, frac(leaf.x * 3.7 + leaf.y * 1.3));
    [branch] if (surface.z > 1.5)
        return shade_twigs(i, albedo, base.w, ng, ns);
    float4 c = shade_detailed(albedo, base.w, 0.0, 0.0, float3(0.0, 0.0, 0.0), i.wpos, ng, ns, 1.0);
    c.rgb += sun_through_leaves(albedo, i.wpos, ng);
    return c;
}

float leaf_mean_cover(float2 uv, float s, float seed)
{
    float2 grad;
    float fill = leaf_fill(uv / s, seed, surface.y, grad);
    return saturate(saturate(fill) * (surface.z > 1.5 ? 0.35 : 0.8));
}

void ps_leaves_shadow(PSLeafIn i)
{
    float2 leaf;
    float cover = i.nrm.x > 0.5 ? leaf_mean_cover(i.uv, i.card.x, i.card.y) / i.nrm.y : leaf_cover(i.uv, i.card.x, i.card.y, leaf);
    float dither = frac(52.9829189 * frac(dot(i.pos.xy, float2(0.06711056, 0.00583715))) + i.card.y / i.nrm.y);
    clip(cover - dither - 1e-3);
}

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
    float most = (leaves ? HAZE_LEAVES : (kind > 0.5 ? HAZE_NEEDLES : HAZE_TWIGS)) * thin * 2.0 * (1.0 + HAZE_DOWN * down);
    clumps = 0.5;
    float depth = 0.0;
    [branch] if (most > 0.03)
    {
        float fine = 0.5;
        [branch] if (footprint < 0.3)
            fine = lerp(noise3(p * 2.0 + 13.0), 0.5, smoothstep(0.12, 0.3, footprint));
        clumps = saturate(0.5 + 2.0 * (0.6 * coarse + 0.4 * fine - 0.5));
        depth = most * (leaves ? lerp(clumps, 0.3 + 0.7 * clumps, smoothstep(0.35, 0.7, chord)) : clumps);
    }
    return 1.0 - exp(-depth);
}

uint haze_mask(float cover, float3 p, float footprint)
{
    precise float level = floor(log2(max(0.5 * footprint, 1.0 / 4096.0)));
    precise float cell = exp2(level);
    precise float wrap = 1000.0 / cell;
    precise float3 c = floor(p / cell);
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
    float4 lit : TEXCOORD3;
    float3 haze : TEXCOORD4;
    float coarse : TEXCOORD5;
};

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
    if (diagnosing())
        discard;
    precise float3 p = i.wpos + float3(camera.xy, camera.z);
    precise float footprint = length(fwidth(p));
    float3 v = -i.wpos / max(length(i.wpos), 1e-6);
    float clumps;
    precise float cover = haze_cover(normalize(i.nrm), v, p, footprint, i.uv.y, i.coarse, clumps);
    coverage = haze_mask(cover, p, footprint);
    if (coverage == 0)
        discard;
    float shade = lerp(1.15, 0.85, clumps);
    float3 c = min(i.lit.rgb * shade + i.haze, MAX_RADIANCE);
    return float4(c, saturate(i.lit.a * shade / max(luminance(c), 1e-6)));
}

float4 ps_crown(PSIn i, out uint coverage : SV_Coverage) : SV_Target
{
    float3 ng = normalize(i.nrm);
    precise float3 cut;
    precise float3 p = i.wpos + float3(camera.xy, camera.z);
    float4 c = shade_crown(base.rgb * i.col, base.w, i.wpos, ng, p, i.uv, cut);
    float3 v = -i.wpos / max(length(i.wpos), 1e-6);
    precise float edge = 1.0 - abs(dot(ng, v)) + 0.3 * (cut.y - 0.5);
    precise float rim = smoothstep(0.3, 0.4, edge);
    precise float thin = 0.7 * smoothstep(0.4, 0.7, edge);
    precise float cover = max(cut.x * step(thin, cut.z), 1.0 - rim);
    precise float footprint = length(fwidth(i.wpos));
    coverage = (1u << MSAA_SAMPLES) - 1u;
    [branch] if (cover < 1.0)
        coverage = haze_mask(cover, p, footprint);
    if (coverage == 0)
        discard;
    return c;
}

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

static const float BRUSH_GRAIN = 0.0003;

float brush_hash(float2 c)
{
    float2 p = frac(c * float2(0.1031, 0.1030) + 0.37);
    p += dot(p, p.yx + 33.33);
    return frac((p.x + p.y) * p.x);
}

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

float ggx_aniso_d(float tdh, float bdh, float ndh, float at, float ab)
{
    float3 v = float3(ab * tdh, at * bdh, at * ab * ndh);
    float w = at * ab / dot(v, v);
    return at * ab * w * w / PI;
}

float smith_aniso_v(float at, float ab, float3 tbn_v, float3 tbn_l)
{
    float gv = tbn_l.z * length(float3(at * tbn_v.x, ab * tbn_v.y, tbn_v.z));
    float gl = tbn_v.z * length(float3(at * tbn_l.x, ab * tbn_l.y, tbn_l.z));
    return 0.5 / max(gv + gl, 1e-5);
}

float4 shade_brushed(bool turned, float3 col, float roughness, float metallic, float anisotropy, float axis, float3 emitted, float3 wpos, float3 nrm)
{
    float3 ng = normalize(nrm);
    float3 ax = normalize(float3(world._m00, world._m10, world._m20));
    float3 ay = normalize(float3(world._m01, world._m11, world._m21));
    float3 az = normalize(float3(world._m02, world._m12, world._m22));
    if (axis > 0.5)
    {
        float3 x = ax, y = ay, z = az;
        bool about_y = axis > 1.5;
        ax = about_y ? z : y;
        ay = about_y ? x : z;
        az = about_y ? y : x;
    }
    float3 p = wpos - float3(world._m03, world._m13, world._m23);
    float3 radial = p - az * dot(p, az);
    float r = length(radial);
    float3 grain = turned ? cross(az, radial) / max(r, 1e-6) : az;
    float2 across = turned ? float2(r, dot(p, az)) : float2(dot(p, ax), dot(p, ay));
    float g = 0.65 * brush_noise(across / BRUSH_GRAIN) + 0.35 * brush_noise(across / (12.0 * BRUSH_GRAIN));
    float3 albedo = col * (1.0 + 0.25 * g);
    roughness = clamp(roughness * (1.0 + 0.6 * g), 0.03, 1.0);
    [branch] if (diagnosing())
        return diagnostic_texel(albedo, roughness, metallic, 0.0, wpos, ng, ng, 1.0);

    float distance = length(wpos);
    float3 v = -wpos / max(distance, 1e-6);
    float3 l = sun_dir.xyz;
    float facing = dot(ng, l) > 0.0 ? 1.0 : 0.0;
    float sun = (facing > 0.0 ? sun_visibility(wpos, ng) : 1.0) * cloud_shadow(wpos);
    float3 n = normalize(ng + v * (saturate(-dot(ng, v)) + 1e-3));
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

    float3 h = normalize(l + v);
    float3 tv = float3(dot(t, v), dot(b, v), max(dot(n, v), 1e-4));
    float3 tl = float3(dot(t, l), dot(b, l), saturate(dot(n, l)));
    float3 f = fresnel(f0, saturate(dot(v, h)));
    float spec = ggx_aniso_d(dot(t, h), dot(b, h), saturate(dot(n, h)), at, ab) * smith_aniso_v(at, ab, tv, tl);
    float3 direct = (diffuse / PI * (1.0 - f) + spec * f) * tl.z * facing * sun_light.rgb * sun;

    float3 bent = normalize(lerp(n, normalize(v - t * dot(v, t) + n * 1e-3), k * saturate(3.0 * roughness)));
    float3 refl = reflect(-v, bent);
    float horizon = saturate(1.0 + 1.2 * dot(refl, ng));
    float2 env = env_brdf(roughness, tv.z);
    float3 sp = f0 * env.x + env.y;
    float3 ambient = diffuse * sky_diffuse(ng) * (1.0 - sp) + sky_specular(refl, roughness) * sp * horizon * horizon;

    float3 tr;
    float3 c = min(aerial(direct + ambient + emitted, wpos, tr), MAX_RADIANCE);
    float total = max(luminance(c), 1e-6);
    float lamp = saturate(luminance(emitted * tr) / total);
    if (lamp > 0.0)
        return float4(c, -lamp);
    return float4(c, saturate(luminance(ambient * tr) / total));
}

static const float3 WEAR_RUBBER = float3(0.012, 0.011, 0.010);
static const float3 WEAR_GRIME = float3(0.085, 0.07, 0.05);
static const float3 WEAR_SPRAY = float3(0.05, 0.045, 0.038);
static const float3 WEAR_PRIMER = float3(0.52, 0.52, 0.49);

bool two_sided()
{
    return (asuint(cover.z) & 1u) != 0u;
}

void apply_wear(float2 uv, inout float3 albedo, inout float roughness, inout float metallic, inout float clearcoat)
{
    uint bits = asuint(cover.z);
    uint layer = (bits >> 1) & 127u;
    if (layer == 0u)
        return;
    float4 lands = mesh_orm_tex.Sample(aniso_wrap, float3(uv, layer - 1u));
    float4 amount = float4((bits >> 8) & 63u, (bits >> 14) & 63u, (bits >> 20) & 63u, (bits >> 26) & 63u) / 63.0;
    float rubber = saturate((amount.x - (1.0 - lands.r)) * 6.0);
    float grime = lands.g * amount.y * 0.7;
    float chips = saturate((amount.z - (1.0 - lands.b)) * 10.0);
    float spray = lands.a * amount.w * 0.6;
    albedo = lerp(albedo, WEAR_GRIME, grime);
    albedo = lerp(albedo, WEAR_SPRAY, spray);
    albedo = lerp(albedo, WEAR_PRIMER, chips);
    albedo = lerp(albedo, WEAR_RUBBER, rubber);
    roughness = lerp(lerp(roughness, 0.75, max(grime, spray)), 0.9, max(rubber, 0.5 * chips));
    float bare = max(rubber, max(chips, grime));
    metallic *= 1.0 - bare;
    clearcoat *= 1.0 - max(rubber, chips);
}

float4 shade_textured(float3 col, float roughness, float metallic, float clearcoat, float3 emitted, float2 uv, float3 wpos, float3 nrm)
{
    float3 ng = normalize(nrm);
    float3 albedo = col;
    float occlusion = 1.0;
    float3 ns = ng;
    if (surface.y >= 0.0)
        albedo *= mesh_color_tex.Sample(aniso_wrap, float3(uv, surface.y)).rgb;
    if (cover.y >= 0.0)
        emitted *= mesh_color_tex.Sample(aniso_wrap, float3(uv, cover.y)).rgb;
    if (surface.z >= 0.0)
    {
        float3 orm = mesh_orm_tex.Sample(aniso_wrap, float3(uv, surface.z)).rgb;
        occlusion = orm.r;
        roughness *= orm.g;
        metallic *= orm.b;
    }
    apply_wear(uv, albedo, roughness, metallic, clearcoat);
    if (surface.w >= 0.0)
    {
        float2 t = mesh_normal_tex.Sample(aniso_wrap, float3(uv, surface.w)) * 2.0 - 1.0;
        float3 dp1 = ddx(wpos);
        float3 dp2 = ddy(wpos);
        float2 duv1 = ddx(uv);
        float2 duv2 = ddy(uv);
        float3 dp2perp = cross(dp2, ng);
        float3 dp1perp = cross(ng, dp1);
        float3 tu = dp2perp * duv1.x + dp1perp * duv2.x;
        float3 tv = dp2perp * duv1.y + dp1perp * duv2.y;
        float s = rsqrt(max(max(dot(tu, tu), dot(tv, tv)), 1e-30)) * (dot(ng, cross(dp1, dp2)) < 0.0 ? -1.0 : 1.0);
        float z = sqrt(saturate(1.0 - dot(t, t)));
        ns = normalize(tu * (s * t.x) - tv * (s * t.y) + ng * z);
    }
    return shade_detailed(albedo, roughness, metallic, clearcoat, emitted, wpos, ng, ns, occlusion);
}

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

float cover_alpha(float2 uv)
{
    bool textured = (uint)(surface.x + 0.5) == DETAIL_TEXTURED && surface.y >= 0.0;
    float a = textured ? mesh_color_tex.Sample(aniso_wrap, float3(uv, surface.y)).a : 1.0;
    return a * cover.w;
}

bool cut_away(float2 uv)
{
    return cover.x >= 0.0 && cover_alpha(uv) < cover.x;
}

uint cut_mask(float2 uv, float4 pos)
{
    if (cover.x < 0.0)
        return (1u << MSAA_SAMPLES) - 1u;
    float a = cover_alpha(uv);
    float edge = saturate((a - cover.x) / max(fwidth(a), 1e-4) + 0.5);
    return hashed_mask(edge, pcg((uint)pos.x + pcg((uint)pos.y)));
}

PSIn facing_viewer(PSIn i, bool front)
{
    if (!front)
        i.nrm = -i.nrm;
    return i;
}

float4 ps_lit_cut_out(PSIn i, bool front : SV_IsFrontFace, out uint coverage : SV_Coverage) : SV_Target
{
    if (!front && !two_sided())
        discard;
    coverage = cut_mask(i.uv, i.pos);
    if (coverage == 0)
        discard;
    return shade_lit(facing_viewer(i, front), LIT_CAR);
}

float4 ps_lit_plain(PSIn i) : SV_Target { return shade_lit(i, LIT_PLAIN); }
float4 ps_lit_car(PSIn i) : SV_Target { return shade_lit(i, LIT_CAR); }
float4 ps_lit_scenery(PSIn i) : SV_Target { return shade_lit(i, LIT_SCENERY); }
float4 ps_lit_track(PSIn i) : SV_Target { return shade_lit(i, LIT_TRACK); }
float4 ps_lit_terrain(PSIn i) : SV_Target { return shade_lit(i, LIT_TERRAIN); }
float4 ps_lit_grass(PSIn i) : SV_Target { return shade_lit(i, LIT_GRASS); }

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

struct VSDecalIn
{
    float3 pos : POSITION;
    float2 uv : TEXCOORD;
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

float noise1(float x)
{
    float i = floor(x);
    float f = x - i;
    f = f * f * (3.0 - 2.0 * f);
    return lerp(hash1(i), hash1(i + 1.0), f);
}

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

struct PSFull
{
    float4 pos : SV_Position;
    float2 ndc : TEXCOORD0;
};

PSFull vs_fullscreen(uint id : SV_VertexID)
{
    PSFull o;
    float2 t = float2((id << 1) & 2, id & 2);
    o.ndc = t * float2(2.0, -2.0) + float2(-1.0, 1.0);
    o.pos = float4(o.ndc, 0.0, 1.0);
    return o;
}

float3 unproject(float2 ndc, float depth)
{
    float4 p = mul(world, float4(ndc, depth, 1.0));
    return p.xyz / p.w;
}

float4 ps_sky(PSFull i) : SV_Target
{
    [branch] if (diagnosing())
        return float4(0.0, 0.0, 0.0, 0.0);
    float3 d = normalize(unproject(i.ndc, 1.0));
    float3 c = clear_sky(d);
    float t = layer_distance(max(d.z, 0.002));
    float2 p = cloud_where.xy + d.xy * t;
    float through;
    c = shade_clouds(c, d, t, p, ddx(p), ddy(p), through);
    float cos_gamma = dot(d, sun_dir.xyz);
    float edge = max(fwidth(cos_gamma), 1e-7);
    c += sun_disc.rgb * smoothstep(sun_disc.w - edge, sun_disc.w + edge, cos_gamma) * through;
    return float4(min(c, MAX_RADIANCE), 0.0);
}

static const int AO_SAMPLES = 12;
static const float AO_RADIUS = 0.8;
static const float AO_MAX_PIXELS = 160.0;
static const float AO_STRENGTH = 3.5;
static const float AO_DEPTH_MIPS = 4.0;
static const float AO_LOG_NEAR_TEXELS = 4.0;
static const float BAYER[16] = { 0, 8, 2, 10, 12, 4, 14, 6, 3, 11, 1, 9, 15, 7, 13, 5 };
static const float NEAR = 0.05;

float3 position_at(float2 px, float depth)
{
    float2 ndc = float2((px.x - base.x) / base.z * 2.0 - 1.0, 1.0 - (px.y - base.y) / base.w * 2.0);
    return unproject(ndc, depth);
}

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

float ps_ao_depth(float4 half_pos : SV_Position) : SV_Target
{
    return LOAD_DEPTH(int2(floor(half_pos.xy) * 2.0));
}

float ps_ao_depth_mip(float4 pos : SV_Position) : SV_Target
{
    return LOAD_DEPTH(int2(floor(pos.xy)) * int(surface.x));
}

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
    float2 px = floor(half_pos.xy) * 2.0 + 0.5;
    float d = ao_depth_tex.Load(int3(int2(half_pos.xy), 0));
    if (d <= 0.0)
        return float2(1.0, 1e6);
    NearPlane np = near_plane(px);
    float3 c = np.r0 / d;
    float depth = NEAR / d;
    float3 l, r, u, b;
    tap_depth(np, px - float2(2.0, 0.0), 0, l);
    tap_depth(np, px + float2(2.0, 0.0), 0, r);
    tap_depth(np, px - float2(0.0, 2.0), 0, u);
    tap_depth(np, px + float2(0.0, 2.0), 0, b);
    int2 t = int2(half_pos.xy);
    int2 lo = (int2(base.xy) + 1) >> 1;
    int2 hi = (int2(base.xy + base.zw) >> 1) - 1;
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
    uint2 q = uint2(half_pos.xy) & 3;
    float angle = (BAYER[q.y * 4 + q.x] + 0.5) / 16.0 * 2.0 * PI;
    float2 turn = float2(cos(angle), sin(angle)) * radius;
    float log_radius = log2(0.5 * radius);
    float occlusion = 0.0;
    [unroll] for (int k = 0; k < AO_SAMPLES; ++k)
    {
        float t = (k + 0.5) / AO_SAMPLES;
        float2 g = float2(cos(k * 2.39996), sin(k * 2.39996)) * t;
        float2 s = px + float2(turn.x * g.x - turn.y * g.y, turn.y * g.x + turn.x * g.y);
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

static const int SSR_STEPS = 16;
static const int SSR_REFINE = 4;
static const float SSR_MAX_DISTANCE = 80.0;
static const float SSR_START = 3.0;
static const int SSR_BATCH = 4;
static const float RIPPLE_SPREAD = 0.088;

uint ssr_frame() { return (uint)surface.x; }

int2 marched_texel(int2 texel)
{
    return texel * int2(1, 2) + int2(0, (int)surface.y);
}

float march_depth(float2 s, uint mip)
{
    uint shift = mip + 1;
    int2 lo = (int2(base.xy) + (int(1) << shift) - 1) >> shift;
    int2 hi = (int2(base.xy + base.zw) >> shift) - 1;
    return ao_depth_tex.Load(int3(clamp(int2(s) >> shift, lo, hi), mip));
}

bool behind(float scene, float z_ray, float thickness)
{
    float z_scene = NEAR / max(scene, 1e-12);
    return z_scene < z_ray * 0.998 && z_ray - z_scene < thickness;
}

float2 clip_to_px(float4 h)
{
    float2 ndc = h.xy / h.w;
    return base.xy + float2(0.5 + 0.5 * ndc.x, 0.5 - 0.5 * ndc.y) * base.zw;
}

float4 ps_ssr(float4 half_pos : SV_Position) : SV_Target
{
    const float4 none = float4(0.0, 0.0, 0.0, -1.0);
    int2 texel = int2(half_pos.xy);
    int2 half_texel = marched_texel(texel);
    float2 px = float2(half_texel) * 2.0 + 0.5;
    float d = ao_depth_tex.Load(int3(half_texel, 0));
    if (d <= 0.0)
        return none;
    float level = decode_alpha(LOAD_HDR(int2(px), 0).a).x;
    if (level < 0.5)
        return none;
    float roughness = (1.0 - level / SSR_LEVELS) * SSR_ROUGHNESS;
    float3 c = position_at(px, d);
    float depth = NEAR / d;
    float distance = length(c);
    float3 v = -c / distance;
    float3 l = neighbour(px - float2(2.0, 0.0)), rt = neighbour(px + float2(2.0, 0.0));
    float3 u = neighbour(px - float2(0.0, 2.0)), b = neighbour(px + float2(0.0, 2.0));
    float3 dx = dot(rt - c, rt - c) < dot(c - l, c - l) ? rt - c : c - l;
    float3 dy = dot(b - c, b - c) < dot(c - u, c - u) ? b - c : c - u;
    float3 n = normalize(cross(dx, dy));
    if (dot(n, v) < 0.0)
        n = -n;
    float ndv = max(dot(n, v), 1e-4);
    uint frame = ssr_frame();
    float3 n_sky = n, n_ray = n;
    float puddle = saturate((level - 11.5) / 2.5);
    [branch] if (weather.y > 0.0 && puddle > 0.0)
    {
        float footprint = length(position_at(px + float2(0.0, 1.0), d) - c) / max(ndv, 0.05);
        float2 seen = ripples(world_xy(c), footprint);
        float unseen = smoothstep(0.004, 0.015, footprint);
        float2 g = hash2(uint2(texel) + uint2(7919u, 4096u * frame + 1031u)) - 0.5;
        n_sky = normalize(n + float3(seen * puddle, 0.0));
        n_ray = normalize(n + float3((seen + g * (RIPPLE_SPREAD * weather.y * unseen)) * puddle, 0.0));
    }
    float3 r = reflect(-v, n_sky);
    float3 r_ray = reflect(-v, n_ray);
    float2 ab = env_brdf(roughness, ndv);
    float3 weight = (0.04 * ab.x + ab.y) * exp(-optical_depth(distance, c.z));
    float2 h = hash2(uint2(texel) + uint2(0u, 4096u * frame));
    float3 t1 = normalize(cross(r_ray, n) + 1e-6);
    float3 t2 = cross(r_ray, t1);
    float lobe = 1.5 * roughness * roughness;
    float3 ray = normalize(r_ray + (t1 * ((h.x - 0.5) * 0.7) + t2 * ((h.y - 0.5) * 2.0)) * (2.0 * lobe));
    if (dot(ray, n) < 0.02)
        ray = dot(r_ray, n) < 0.02 ? reflect(-v, n) : r_ray;

    float4 h0 = mul(view_proj, float4(c, 1.0));
    float4 dh = mul(view_proj, float4(ray, 0.0));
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
    float t_min = SSR_START / max(length(span), 1e-6);
    if (t_max <= t_min * 1.5)
        return float4(0.0, 0.0, 0.0, depth);

    uint2 q = texel & 3;
    float jitter = frac((BAYER[q.y * 4 + q.x] + 0.5) / 16.0 + 0.618034 * frame);
    float prev = t_min, z_prev = 1.0 / lerp(k0, k1, t_min);
    float t_hit = -1.0;
    uint mips, ignore_w, ignore_h;
    ao_depth_tex.GetDimensions(0, ignore_w, ignore_h, mips);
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
            mip[k] = (uint)clamp(log_step + log2(2.0 * i + 1.0) - 3.0, 0.0, mips - 1.0);
            scene[k] = march_depth(lerp(s0, s1, t[k]), mip[k]);
        }
        [unroll] for (int k2 = 0; k2 < SSR_BATCH; ++k2)
        {
            if (t_hit < 0.0)
            {
                float z_ray = 1.0 / lerp(k0, k1, t[k2]);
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
    float z_hit = 1.0 / lerp(k0, k1, t_hit);
    float gap = z_hit - NEAR / max(ao_depth_tex.Load(int3(int2(s) / 2, 0)), 1e-12);
    float near_enough = 0.3 + 0.02 * z_hit;
    float along = len * t_hit * k1 / lerp(k0, k1, t_hit);
    float2 edge = min(s - lo, hi - s) / (0.08 * base.zw);
    float sure = saturate(min(edge.x, edge.y)) * (1.0 - smoothstep(0.5 * SSR_MAX_DISTANCE, SSR_MAX_DISTANCE, along))
               * (1.0 - smoothstep(3.0, 6.0, roughness * roughness * along))
               * (1.0 - smoothstep(near_enough, 2.0 * near_enough, gap))
               * saturate((SSR_ROUGHNESS - roughness) / (SSR_ROUGHNESS - 0.1));
    float3 sky = sky_specular(r, roughness);
    return float4((min(hit, MAX_RADIANCE) - sky) * (weight * sure), depth);
}

static const float SSR_STREAK = 12.0;
static const int SSR_STREAK_TAPS = 5;
static const float SSR_HISTORY = 0.8;

float same_surface(float w, float expected)
{
    return saturate(1.0 - abs(w - expected) / (0.05 * expected + 0.02));
}

float4 ssr_history(Texture2D<float4> tex, float2 s, float rz, float2 grad, int2 lo, int2 hi)
{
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
        float expected = NEAR / max(rz + dot(grad, float2(t * int2(2, 4)) + 0.5 - s), 1e-12);
        float b = (o.x ? f.x : 1.0 - f.x) * (o.y ? f.y : 1.0 - f.y);
        float k_w = b * same_surface(h.w, expected);
        sum += h.rgb * k_w;
        weight += k_w;
    }
    return float4(sum / max(weight, 1e-6), weight);
}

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

float4 shade_glass(float roughness, float3 wpos, float3 nrm)
{
    if (diagnosing())
        discard;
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

float4 shade_blended(PSIn i, bool front)
{
    if (diagnosing() || (!front && !two_sided()))
        discard;
    float4 c = shade_lit(facing_viewer(i, front), LIT_CAR);
    return float4(c.rgb, saturate(cover_alpha(i.uv)));
}

float4 ps_spokes(PSIn i, bool front : SV_IsFrontFace) : SV_Target
{
    uint kind = (uint)(surface.x + 0.5);
    if (kind == DETAIL_GLASS)
        return shade_glass(base.w, i.wpos, i.nrm);
    if (kind != DETAIL_SPOKES)
        return shade_blended(i, front);
    float radius = length(i.uv);
    float angle = atan2(i.uv.x, i.uv.y);
    float footprint = radius > 1e-4 ? length(fwidth(i.uv)) / radius : 0.0;
    float swept = max(abs(surface.y), footprint);
    float cover = spoke_coverage(angle, radius, surface.z, surface.w, swept);
    float4 c = shade(base.rgb * i.col, base.w, emissive.w, normal_scale.w, emissive.rgb, i.wpos, i.nrm);
    return float4(c.rgb, cover);
}

static const uint PARTICLE_SPRAY = 0;
static const uint PARTICLE_MIST = 1;
static const uint PARTICLE_DUST = 2;
static const uint PARTICLE_GRASS = 3;
static const uint PARTICLE_SMOKE = 4;
static const uint PARTICLE_SPARK = 5;
static const uint PARTICLE_STONE = 6;

bool particle_solid(uint kind)
{
    return kind == PARTICLE_GRASS || kind == PARTICLE_STONE;
}
static const float SPARK_SHUTTER = 1.0 / 60.0;

static const float PARTICLE_FADE_SIZE = 0.4;
static const float PARTICLE_CULL_SIZE = 0.7;
static const float PARTICLE_SIZE_OPACITY = 0.22;
static const float PARTICLE_PEAK = 1.35;
static const float PARTICLE_MIN_ALPHA = 1.0 / 256.0;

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
    float4 pos_radius : POSITION;
    float4 params : PARAMS;
    float4 velocity : VELOCITY;
    float4 glow : GLOW;
    uint corner : SV_VertexID;
};

struct PSParticleIn
{
    float4 pos : SV_Position;
    float2 uv : TEXCOORD0;
    float4 color : TEXCOORD1;
    float depth : TEXCOORD2;
    nointerpolation float3 info : TEXCOORD3;
};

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
        float cover = (2.0 * radius / width) * (2.0 * radius / max(len, width));
        o.color = float4(min(col, MAX_RADIANCE), saturate(i.params.x * cover));
        return o;
    }
    const float2 corners[6] = { float2(-1, -1), float2(1, -1), float2(1, 1), float2(-1, -1), float2(1, 1), float2(-1, 1) };
    float2 k = corners[i.corner % 6];
    float3 f = c / max(length(c), 1e-4);
    float3 side = cross(f, float3(0.0, 0.0, 1.0));
    side = dot(side, side) > 1e-6 ? normalize(side) : float3(1.0, 0.0, 0.0);
    float3 up = cross(side, f);
    float2 shape = kind == PARTICLE_GRASS ? float2(1.0, 0.45) : (kind == PARTICLE_STONE ? float2(1.0, 0.75) : float2(1.0, 1.0));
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

    float3 v = -f;
    float sun = sun_visibility(c, sun_dir.xyz) * cloud_shadow(c);
    float cos_t = dot(-v, sun_dir.xyz);
    float3 albedo;
    float3 scatter;
    if (particle_solid(kind))
    {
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
    if (diagnosing())
        discard;
    uint kind = (uint)(i.info.x + 0.5);
    float seed = i.info.y;
    float radius = i.info.z;
    float d = length(i.uv);
    float alpha;
    if (kind == PARTICLE_SPARK)
    {
        return float4(i.color.rgb, saturate(i.color.a * (1.0 - abs(i.uv.x)) * 2.0));
    }
    if (particle_solid(kind))
    {
        float edge = max(fwidth(d), 1e-3);
        alpha = saturate((0.85 - d) / edge);
    }
    else
    {
        float density = exp(-2.5 * d * d) * saturate(1.0 - d);
        if (density * PARTICLE_PEAK * i.color.a < PARTICLE_MIN_ALPHA)
            discard;
        float3 q = float3(i.uv * 1.7, seed * 37.0);
        float n = noise3(q * 1.3) * 0.6 + noise3(q * 3.1 + 11.0) * 0.4;
        alpha = density * lerp(0.45, PARTICLE_PEAK, n);
        float scene = LOAD_DEPTH(int2(i.pos.xy));
        float scene_depth = scene > 0.0 ? NEAR / scene : 1e6;
        alpha *= saturate((scene_depth - i.depth) / (0.6 * radius + 0.05));
    }
    alpha *= saturate((i.depth - 0.25) / 0.75);
    return float4(i.color.rgb, saturate(alpha * i.color.a));
}

static const float RAIN_FALL = 6.5;
static const float RAIN_SHUTTER = 1.0 / 60.0;
static const float RAIN_DROP_WIDTH = 0.002;

struct PSRainIn
{
    float4 pos : SV_Position;
    float2 uv : TEXCOORD0;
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
    float pixel = 2.0 * dist / (base.w * length(view_proj[1].xyz));
    float width = max(RAIN_DROP_WIDTH, pixel);
    float3 p = lerp(tail, head, k.y) + across * (k.x * 0.5 * width);
    o.pos = mul(view_proj, float4(p, 1.0));
    o.uv = k;
    float edge = 1.0 - smoothstep(0.35 * box, 0.5 * box, max(abs(head.x), max(abs(head.y), abs(head.z))));
    float near_fade = saturate((dist - 0.3) / 0.7);
    o.alpha = 0.3 * RAIN_DROP_WIDTH / width * edge * near_fade;
    float glint = pow(saturate(dot(normalize(mid), sun_dir.xyz)), 8.0) * cloud_shadow(mid);
    o.color = sky_diffuse(float3(0.0, 0.0, 1.0)) * 1.3 + sun_light.rgb * glint * 0.02;
    return o;
}

float4 ps_rain(PSRainIn i) : SV_Target
{
    if (diagnosing())
        discard;
    float profile = 1.0 - abs(i.uv.x);
    return float4(i.color, saturate(i.alpha * profile * 2.0));
}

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

float3 tonemap(float3 c)
{
    const float3x3 to_aces = { 0.59719, 0.35458, 0.04823, 0.07600, 0.90834, 0.01566, 0.02840, 0.13383, 0.83777 };
    const float3x3 from_aces = { 1.60475, -0.53108, -0.07367, -0.10208, 1.10813, -0.00605, -0.00327, -0.07276, 1.07602 };
    c = mul(to_aces, c);
    float3 a = c * (c + 0.0245786) - 0.000090537;
    float3 b = c * (0.983729 * c + 0.4329510) + 0.238081;
    return saturate(mul(from_aces, a / b));
}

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

float3 grade_image(float3 s)
{
    float y = dot(s, float3(0.2126, 0.7152, 0.0722));
    float curved = lerp(y, y * y * (3.0 - 2.0 * y), grade.x);
    float3 c = s + (curved - y);
    return saturate(curved + (c - curved) * grade.y);
}

static const float VISOR_CELLS = 18.0;

struct PSVisorIn
{
    float4 pos : SV_Position;
    float2 e : TEXCOORD0;
    nointerpolation float3 info : TEXCOORD1;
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
    float2 run = normalize((drop.xy * h / VISOR_CELLS - 0.5 * base.zw) / h + float2(0.0, -0.6));
    float2 across = float2(-run.y, run.x);
    float2 centre = drop.xy - run * (blow * age * 0.3);
    float2 q = centre + run * (k.x * r * (1.0 + 1.5 * blow)) + across * (k.y * r);
    float2 px = q * h / VISOR_CELLS;
    o.pos = float4(px.x / base.z * 2.0 - 1.0, 1.0 - px.y / h * 2.0, 0.0, 1.0);
    o.e = k;
    float life = saturate(age / 0.08) * saturate((1.0 - age) / 0.4);
    o.info = float3(r * h / VISOR_CELLS, (frac(drop.x) - 0.3) / 0.4, life);
    return o;
}

float4 ps_visor_drop(PSVisorIn i) : SV_Target
{
    if (diagnosing())
        discard;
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

float4 diagnostic_pixel(int2 p, float d0, float ao)
{
    uint view = diagnostic_view();
    if (view == VIEW_DEPTH)
    {
        float v = d0 > 0.0 ? saturate(log2(1.0 / d0) / log2(VIEW_DEPTH_FAR / NEAR)) : 1.0;
        return float4(v, v, v, 1.0);
    }
    float3 c = 0.0;
    [unroll] for (int s = 0; s < MSAA_SAMPLES; ++s)
        c += LOAD_HDR(p, s).rgb;
    c /= MSAA_SAMPLES;
    if (view == VIEW_OCCLUSION && d0 > 0.0)
        c *= ao;
    return float4(saturate(c), 1.0);
}

float4 ps_composite(float4 pos : SV_Position) : SV_Target
{
    int2 p = int2(pos.xy);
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
    [branch] if (diagnosing())
        return diagnostic_pixel(p, d0, ao);
    float4 h0 = LOAD_HDR(p, 0);
    float3 reflection = 0.0;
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
    float2 r = hash2(uint2(pos.xy));
    return float4(c + (r.x + r.y - 1.0) / 255.0, 1.0);
}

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

float overlay_distance(uint kind, float2 p, float4 s)
{
    if (kind == 1)
    {
        float2 q = abs(p) - s.xy + s.z;
        float d = length(max(q, 0.0)) + min(max(q.x, q.y), 0.0) - s.z;
        return select(s.w > 0.0, abs(d + s.w) - s.w, d);
    }
    if (kind == 2)
    {
        return length(float2(p.x - clamp(p.x, 0.0, s.x), p.y)) - s.y;
    }
    if (kind == 3)
    {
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

void ps_shadow_cut_out(PSCutShadowIn i)
{
    if (cut_away(i.uv))
        discard;
}

struct SkinSource
{
    float3 position;
    float3 normal;
    float3 color;
    float2 uv;
    uint2 joints;
    float4 weights;
};

struct SkinJoint
{
    float4 rotation;
    float4 translation;
};

struct SkinOut
{
    float3 position;
    float3 normal;
    float3 color;
    float2 uv;
};

struct SkinParams
{
    uint vertices;
    uint joint_base;
    uint dual;
    uint unused;
};

ConstantBuffer<SkinParams> skin_params : register(b0, space1);
StructuredBuffer<SkinSource> skin_sources : register(t0, space1);
StructuredBuffer<SkinJoint> skin_joints : register(t1, space1);
RWStructuredBuffer<SkinOut> skin_out : register(u0, space1);

float3 quat_rotate(float4 q, float3 v)
{
    float3 t = 2.0 * cross(q.xyz, v);
    return v + q.w * t + cross(q.xyz, t);
}

float4 quat_mul(float4 a, float4 b)
{
    return float4(a.w * b.xyz + b.w * a.xyz + cross(a.xyz, b.xyz), a.w * b.w - dot(a.xyz, b.xyz));
}

[numthreads(64, 1, 1)]
void cs_skin(uint3 id : SV_DispatchThreadID)
{
    if (id.x >= skin_params.vertices)
    {
        return;
    }
    SkinSource s = skin_sources[id.x];
    uint joint[4] = { s.joints.x & 0xffff, s.joints.x >> 16, s.joints.y & 0xffff, s.joints.y >> 16 };
    float weight[4] = { s.weights.x, s.weights.y, s.weights.z, s.weights.w };
    float3 position = 0.0;
    float3 normal = 0.0;
    if (skin_params.dual != 0)
    {
        float4 real = 0.0;
        float4 dual = 0.0;
        float4 lead = skin_joints[skin_params.joint_base + joint[0]].rotation;
        [unroll]
        for (uint k = 0; k < 4; k++)
        {
            if (weight[k] > 0.0)
            {
                SkinJoint j = skin_joints[skin_params.joint_base + joint[k]];
                float w = dot(lead, j.rotation) < 0.0 ? -weight[k] : weight[k];
                real += w * j.rotation;
                dual += w * 0.5 * quat_mul(float4(j.translation.xyz, 0.0), j.rotation);
            }
        }
        float len = length(real);
        real /= len;
        dual /= len;
        float3 t = 2.0 * quat_mul(dual, float4(-real.xyz, real.w)).xyz;
        position = quat_rotate(real, s.position) + t;
        normal = quat_rotate(real, s.normal);
    }
    else
    {
        [unroll]
        for (uint k = 0; k < 4; k++)
        {
            if (weight[k] > 0.0)
            {
                SkinJoint j = skin_joints[skin_params.joint_base + joint[k]];
                position += weight[k] * (quat_rotate(j.rotation, s.position) + j.translation.xyz);
                normal += weight[k] * quat_rotate(j.rotation, s.normal);
            }
        }
    }
    float n = length(normal);
    SkinOut o;
    o.position = position;
    o.normal = n > 1e-12 ? normal / n : s.normal;
    o.color = s.color;
    o.uv = s.uv;
    skin_out[id.x] = o;
}
