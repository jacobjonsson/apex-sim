// apex-sim shaders. Compiled at startup with D3DCompile (shader model 5.1).
//
// Positions arrive camera-relative (the CPU subtracts the camera position in
// double precision), so world-space distances here are distances from the eye.

cbuffer Draw : register(b0)
{
    row_major float4x4 view_proj; // camera-relative world -> clip
    row_major float4x4 world;     // object -> camera-relative world
    float4 color;                 // linear RGB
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
};

PSIn vs_main(VSIn i)
{
    PSIn o;
    float4 w = mul(world, float4(i.pos, 1.0));
    o.wpos = w.xyz;
    o.pos = mul(view_proj, w);
    o.nrm = mul((float3x3)world, i.nrm);
    return o;
}

// Static meshes (the track) carry a colour per vertex.
struct VSColoredIn
{
    float3 pos : POSITION;
    float3 nrm : NORMAL;
    float3 col : COLOR;
};

struct PSColoredIn
{
    float4 pos : SV_Position;
    float3 wpos : TEXCOORD0;
    float3 nrm : TEXCOORD1;
    float3 col : TEXCOORD2;
};

PSColoredIn vs_colored(VSColoredIn i)
{
    PSColoredIn o;
    float4 w = mul(world, float4(i.pos, 1.0));
    o.wpos = w.xyz;
    o.pos = mul(view_proj, w);
    o.nrm = i.nrm;
    o.col = i.col;
    return o;
}

float3 fog(float3 c, float distance)
{
    return lerp(SKY, c, exp(-distance / 1500.0));
}

float4 ps_mesh(PSIn i) : SV_Target
{
    float3 n = normalize(i.nrm);
    float light = 0.3 + 0.7 * saturate(dot(n, SUN));
    return float4(fog(color.rgb * light, length(i.wpos)), 1.0);
}

float4 ps_colored(PSColoredIn i) : SV_Target
{
    float3 n = normalize(i.nrm);
    float light = 0.3 + 0.7 * saturate(dot(n, SUN));
    return float4(fog(i.col * light, length(i.wpos)), 1.0);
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
