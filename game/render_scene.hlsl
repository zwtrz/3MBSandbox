cbuffer Frame : register(b0) {
    row_major float4x4 viewProjection;
    row_major float4x4 lightProjection;
    float4 eye;
    float4 forwardTan;
    float4 rightTan;
    float4 cameraUp;
    float4 screen;                // width, height, target flag, shadow texel size
    float4 sunDirection;
    float4 probeOrigin;           // first cell in world grid coordinates
    float4 inverseProbeSpacing;
    float4 probeDimensions;
    float4 palette[12];
};
Texture2D<float> shadowDepth : register(t0);
Texture3D<float4> irradiance : register(t1);
Texture3D<float4> irradianceX : register(t2);
Texture3D<float4> irradianceY : register(t3);
Texture3D<float4> irradianceZ : register(t4);
SamplerComparisonState shadowSampler : register(s0);
SamplerState probeSampler : register(s1);

struct Vertex {
    float3 position : POSITION;
    float3 normal : NORMAL;
    float3 xAxis : AXIS0;
    float3 yAxis : AXIS1;
    float3 zAxis : AXIS2;
    float4 translation : TRANSLATION;
    float4 tint : COLOR0;
    float3 halfSize : HALFSIZE;
};
struct Surface {
    float4 position : SV_POSITION;
    float3 world : TEXCOORD0;
    float3 normal : TEXCOORD1;
    float3 local : TEXCOORD2;
    float3 localNormal : TEXCOORD3;
    nointerpolation float3 tint : COLOR0;
    nointerpolation uint material : MATERIAL;
};
float3 worldPosition(Vertex v) {
    return v.translation.xyz + v.xAxis * v.position.x + v.yAxis * v.position.y + v.zAxis * v.position.z;
}
Surface sceneVS(Vertex v) {
    Surface s;
    s.world = worldPosition(v);
    s.position = mul(float4(s.world, 1), viewProjection);
    float3 reciprocalSquare = 1 / (v.halfSize * v.halfSize);
    s.normal = v.xAxis * (v.normal.x * reciprocalSquare.x)
             + v.yAxis * (v.normal.y * reciprocalSquare.y)
             + v.zAxis * (v.normal.z * reciprocalSquare.z);
    s.local = v.position * v.halfSize;
    s.localNormal = v.normal;
    s.tint = v.tint.xyz;
    s.material = (uint)v.translation.w;
    return s;
}
float4 shadowVS(Vertex v) : SV_POSITION {
    return mul(float4(worldPosition(v), 1), lightProjection);
}

float hash21(float2 p) {
    float3 q = frac(p.xyx * .1031);
    q += dot(q, q.yzx + 33.33);
    return frac((q.x + q.y) * q.z);
}
float noise(float2 p) {
    float2 cell = floor(p);
    float2 f = frac(p);
    f = f * f * (3 - 2 * f);
    return lerp(lerp(hash21(cell), hash21(cell + float2(1, 0)), f.x),
                lerp(hash21(cell + float2(0, 1)), hash21(cell + 1), f.x), f.y);
}
float tileLine(float x, float size) {
    float distanceToLine = abs(frac(x + .5) - .5);
    float transition = clamp(fwidth(x), .008, .35);
    return 1 - smoothstep(size, size + transition, distanceToLine);
}
float2 surfaceUV(float3 local, float3 n) {
    float3 axis = abs(n);
    if (axis.y >= max(axis.x, axis.z)) return local.xz;
    return axis.x >= axis.z ? local.zy : local.xy;
}
float3 materialColor(Surface s, out float woodGrain) {
    woodGrain = .5;
    float3 base = palette[s.material].rgb * s.tint;
    float2 uv = surfaceUV(s.local, s.localNormal);
    float grit = lerp(noise(uv * 39), .5, saturate(length(fwidth(uv)) * 43));
    float variation = noise(uv * 3.7);
    [branch] switch (s.material) {
    case 0: {                       // grass
        float fields = noise(s.world.xz * .095);
        return base * lerp(float3(.68, .83, .62), float3(1.33, 1.13, .74), fields)
               * (.75 + .37 * variation + .22 * grit);
    }
    case 1:                         // earth
        return base * (.62 + .44 * variation + .29 * grit);
    case 2:                         // asphalt
        return base * (.82 + .18 * variation + .23 * grit);
    case 3: {                       // stone or stone paving
        float2 blocks = uv * float2(1.8, 3.6);
        blocks.x += floor(blocks.y) * .5;
        float seam = max(tileLine(blocks.x, .012), tileLine(blocks.y, .023));
        return base * (.79 + .23 * variation + .2 * grit - .065 * seam);
    }
    case 4:                         // painted plaster
        return base * (.91 + .12 * variation + .14 * grit);
    case 5: {                       // wood
        float2 grainUV = uv * float2(1.6, 31);
        woodGrain = lerp(noise(grainUV + noise(uv * 1.7)), .5, saturate(length(fwidth(grainUV))));
        float joint = tileLine(uv.y * 4.5, .021);
        return base * (.73 + .13 * variation + .29 * woodGrain + .12 * grit - .17 * joint);
    }
    case 6: {                       // roof facing
        float courses = uv.y * 4.2;
        float joint = max(tileLine(courses, .025), tileLine(uv.x * 3.1 + .5 * floor(courses), .014));
        return base * (.8 + .19 * variation + .11 * grit - .20 * joint);
    }
    case 7:                         // brushed metal
        return base * (.86 + .15 * noise(uv * float2(2, 66)) + .08 * grit);
    case 8:                         // leaves
        return base * (.67 + .31 * variation + .27 * grit);
    case 9:                         // reflective glazing
        return base * (.90 + .23 * variation);
    case 10:                        // upholstery
        return base * (.82 + .12 * variation + .22 * grit);
    default:                        // rubber
        return base * (.79 + .17 * grit - .12 * tileLine(uv.y * 9, .04));
    }
}

float3 woodNormal(float3 normal, float3 gx, float3 gy, float dhx, float dhy) {
    const float3 u = cross(gy, normal), v = cross(normal, gx);
    const float determinant = dot(gx, u);
    const float3 slope = (u * dhx + v * dhy) * sign(determinant) / max(abs(determinant), 1e-9);
    return normalize(normal - clamp(slope, -.45, .45));
}

float2 shadowUv(float3 ndc) { return ndc.xy * float2(.5, -.5) + .5; }
float sunlight(float3 world, float3 normal) {
    float3 light = mul(float4(world + normal * .042, 1), lightProjection).xyz;
    float2 uv = shadowUv(light);
    float edge = min(min(uv.x, uv.y), min(1 - uv.x, 1 - uv.y));
    if (edge < .001 || light.z < 0 || light.z > 1) return 1;
    float texel = screen.w * .76;
    float visibility =
        shadowDepth.SampleCmpLevelZero(shadowSampler, uv + float2(-texel, -texel), light.z) +
        shadowDepth.SampleCmpLevelZero(shadowSampler, uv + float2( texel, -texel), light.z) +
        shadowDepth.SampleCmpLevelZero(shadowSampler, uv + float2(-texel,  texel), light.z) +
        shadowDepth.SampleCmpLevelZero(shadowSampler, uv + float2( texel,  texel), light.z);
    return lerp(1, .25 * visibility, saturate(edge * 20));
}

float3 ambient(float3 world, float3 n, float shadow) {
    float up = n.y * .5 + .5;
    float3 fallback = lerp(float3(.080, .078, .076), float3(.230, .275, .310), up);
    fallback *= lerp(.63, 1, shadow);
    float3 grid = (world + n * .57) * inverseProbeSpacing.xyz;
    float3 cell = grid - probeOrigin.xyz;
    float3 edge = min(cell, probeDimensions.xyz - 1 - cell);
    float border = saturate(min(edge.x, min(edge.y, edge.z)));
    if (border <= 0) return fallback;

    // A surface-facing offset and zero-confidence solid probes reduce interpolation through thin walls.
    float3 uvw = (cell + .5) / probeDimensions.xyz;
    float4 constant = irradiance.SampleLevel(probeSampler, uvw, 0);
    float3 lobe = n.x * irradianceX.SampleLevel(probeSampler, uvw, 0).rgb
                + n.y * irradianceY.SampleLevel(probeSampler, uvw, 0).rgb
                + n.z * irradianceZ.SampleLevel(probeSampler, uvw, 0).rgb;
    float3 cached = max(constant.rgb + lobe, .045 * constant.a);
    return fallback * (1 - border * constant.a) + cached * border;
}

float3 atmosphere(float3 direction) {
    const float3 horizon = float3(.62, .76, .82);
    const float3 zenith = float3(.16, .40, .66);
    float up = smoothstep(-.02, .78, direction.y);
    float sun = saturate(dot(direction, sunDirection.xyz));
    return lerp(horizon, zenith, up) + float3(.32, .19, .073) * pow(sun, 10);
}
float3 displayColor(float3 radiance) {
    float3 mapped = radiance / (.54 + radiance);
    return sqrt(saturate(mapped));
}

float4 scenePS(Surface s) : SV_TARGET {
    float3 surfaceNormal = normalize(s.normal);
    float woodGrain;
    const float3 albedo = materialColor(s, woodGrain);
    float3 gx = ddx(s.world), gy = ddy(s.world);
    float dhx = ddx(woodGrain) * .002, dhy = ddy(woodGrain) * .002;
    float3 normal = s.material == 5 ? woodNormal(surfaceNormal, gx, gy, dhx, dhy) : surfaceNormal;
    float3 viewer = normalize(eye.xyz - s.world);
    float lambert = dot(normal, sunDirection.xyz);
    float shadow = sunlight(s.world, surfaceNormal);
    float diffuse = saturate(lambert);
    if (s.material == 8) diffuse = saturate((lambert + .33) * .75);
    float3 warmSun = float3(1.55, 1.43, 1.25);
    float3 light = warmSun * (diffuse * shadow) + ambient(s.world, normal, shadow);
    float3 color = albedo * light;

    // Material-dependent highlights give untextured shapes readable curvature.
    float3 halfVector = normalize(sunDirection.xyz + viewer + .0001);
    float metallic = palette[s.material].a;
    float roughness = .78 + .12 * woodGrain;
    float specularPower = s.material == 5 ? lerp(34, 22, roughness) : lerp(18, 76, metallic);
    float specular = pow(saturate(dot(normal, halfVector)), specularPower);
    color += warmSun * (diffuse * shadow * specular * lerp(.027, .32, metallic));
    if (s.material == 9) {
        float3 reflection = reflect(-viewer, normal);
        float fresnel = .26 + .46 * pow(1 - saturate(dot(normal, viewer)), 4);
        color = lerp(color, atmosphere(reflection) * s.tint, fresnel);
    }
    float distanceFromEye = length(eye.xyz - s.world);
    float fog = 1 - exp(-max(distanceFromEye - 26, 0) * .008);
    color = lerp(color, atmosphere(-viewer), fog);
    return float4(displayColor(color), 1);
}

struct ScreenVertex {
    float4 position : SV_POSITION;
    float2 uv : TEXCOORD0;
};
ScreenVertex fullVS(uint id : SV_VertexID) {
    ScreenVertex v;
    v.uv = float2((id << 1) & 2, id & 2);
    v.position = float4(v.uv * float2(2, -2) + float2(-1, 1), 1, 1);
    return v;
}
float4 skyPS(ScreenVertex v) : SV_TARGET {
    float2 cameraPlane = v.uv * float2(2, -2) + float2(-1, 1);
    float3 ray = normalize(forwardTan.xyz + cameraPlane.x * rightTan.xyz * rightTan.w
                         + cameraPlane.y * cameraUp.xyz * forwardTan.w);
    float3 sky = atmosphere(ray);
    if (ray.y > .045) {
        float2 perspective = ray.xz / (ray.y + .24);
        float clouds = noise(perspective * 2.5) * .64 + noise(perspective * 6.7) * .25
                     + noise(perspective * 15) * .11;
        sky = lerp(sky, float3(.90, .93, .91), smoothstep(.56, .76, clouds) * smoothstep(.045, .24, ray.y) * .71);
    }
    float sunDisc = smoothstep(.99971, .99986, dot(ray, sunDirection.xyz));
    sky += sunDisc * float3(7, 5.5, 3.5);
    return float4(displayColor(sky), 1);
}
float4 hudPS(ScreenVertex v) : SV_TARGET {
    float2 q = abs(v.position.xy - screen.xy * .5);
    float2 arms = float2(max(max(4 - q.x, q.x - 10), q.y - 1),
                        max(max(4 - q.y, q.y - 10), q.x - 1));
    float shape = min(arms.x, arms.y);
    clip(1.05 - shape);
    float3 ink = screen.z > .5 ? float3(1, .77, .35) : float3(.96, .96, .93);
    return float4(lerp(float3(.08, .08, .085), ink, 1 - smoothstep(-.45, .45, shape)), 1);
}

Texture2D<float4> overlayAtlas : register(t5);
SamplerState overlaySampler : register(s2);
struct OverlayVertex { float2 position : POSITION; float2 uv : TEXCOORD0; float4 color : COLOR0; };
struct OverlayPixel { float4 position : SV_POSITION; float2 uv : TEXCOORD0; float4 color : COLOR0; };
OverlayPixel overlayVS(OverlayVertex v) {
    OverlayPixel o; o.position = float4(v.position, 0, 1); o.uv = v.uv; o.color = v.color; return o;
}
float4 overlayPS(OverlayPixel v) : SV_TARGET {
    return float4(v.color.rgb, v.color.a * overlayAtlas.Sample(overlaySampler, v.uv).r);
}
