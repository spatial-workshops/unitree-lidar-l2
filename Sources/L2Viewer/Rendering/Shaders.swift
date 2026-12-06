// Metal shader source, compiled at runtime with `MTLDevice.makeLibrary(source:)`.
// Keeping it as a string means the package builds with plain `swift build` and no
// separate Metal toolchain step.

let shaderSource = """
#include <metal_stdlib>
using namespace metal;

struct Uniforms {
    float4x4 mvp;
    float pointSize;
    uint colorField;   // 0 = height (z), 1 = distance, 2 = intensity
    float rangeMin;
    float rangeMax;
    uint stride;       // draw every stride-th point (level of detail)
};

struct PointOut {
    float4 position [[position]];
    float pointSize [[point_size]];
    float4 color;
};

// "Turbo" rainbow colormap (Google, Apache-2.0), polynomial approximation.
static float3 turbo(float x) {
    const float4 kRedVec4   = float4(0.13572138, 4.61539260, -42.66032258, 132.13108234);
    const float4 kGreenVec4 = float4(0.09140261, 2.19418839, 4.84296658, -14.18503333);
    const float4 kBlueVec4  = float4(0.10667330, 12.64194608, -60.58204836, 110.36276771);
    const float2 kRedVec2   = float2(-152.94239396, 59.28637943);
    const float2 kGreenVec2 = float2(4.27729857, 2.82956604);
    const float2 kBlueVec2  = float2(-89.90310912, 27.34824973);
    x = saturate(x);
    float4 v4 = float4(1.0, x, x * x, x * x * x);
    float2 v2 = v4.zw * v4.z;
    return float3(dot(v4, kRedVec4)   + dot(v2, kRedVec2),
                  dot(v4, kGreenVec4) + dot(v2, kGreenVec2),
                  dot(v4, kBlueVec4)  + dot(v2, kBlueVec2));
}

vertex PointOut point_vertex(uint vid [[vertex_id]],
                             const device float4 *points [[buffer(0)]],
                             constant Uniforms &u [[buffer(1)]]) {
    float4 p = points[vid * u.stride];
    float value;
    if (u.colorField == 1) {
        value = length(p.xyz);
    } else if (u.colorField == 2) {
        value = p.w;
    } else {
        value = p.z;
    }
    float t = (value - u.rangeMin) / max(u.rangeMax - u.rangeMin, 1e-6);

    PointOut out;
    out.position = u.mvp * float4(p.xyz, 1.0);
    out.pointSize = u.pointSize;
    out.color = float4(turbo(t), 1.0);
    return out;
}

fragment float4 point_fragment(PointOut in [[stage_in]],
                               float2 pc [[point_coord]]) {
    // Round points.
    float2 d = pc - float2(0.5);
    if (dot(d, d) > 0.25) {
        discard_fragment();
    }
    return in.color;
}

struct LineVertex {
    float4 position;
    float4 color;
};

struct LineOut {
    float4 position [[position]];
    float4 color;
};

vertex LineOut line_vertex(uint vid [[vertex_id]],
                           const device LineVertex *verts [[buffer(0)]],
                           constant Uniforms &u [[buffer(1)]]) {
    LineOut out;
    out.position = u.mvp * float4(verts[vid].position.xyz, 1.0);
    out.color = verts[vid].color;
    return out;
}

fragment float4 line_fragment(LineOut in [[stage_in]]) {
    return in.color;
}
"""
