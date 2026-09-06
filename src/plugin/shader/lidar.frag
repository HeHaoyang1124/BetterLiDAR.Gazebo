#version 330 core
in vec3 vWorldPos;
in vec3 vWorldNorm;
in vec3 vLocalRay;
in vec3 vLocalDir;
in float vReflectance;
uniform vec3 uLidarPos;
uniform float uMaxIntensity;
uniform float uNearP;
uniform float uFarP;
uniform uint uFrameCounter;
uniform float uPositionNoiseStd;
uniform float uIntensityNoiseStd;
uniform sampler2D uChannelTex;
uniform int uGroupIndex;

layout(location = 0) out vec4 FragResult;

uint pcgHash(uint v) {
    uint state = v * 747796405u + 2891336453u;
    uint word = ((state >> ((state >> 28u) + 4u)) ^ state) * 277803537u;
    return (word >> 22u) ^ word;
}

float randFloat01(uint v) {
    return float(v) / 4294967295.0;
}

vec2 randNormal2(uvec2 seed) {
    float u1 = randFloat01(pcgHash(seed.x));
    float u2 = randFloat01(pcgHash(seed.y));
    float r = sqrt(-2.0 * log(max(u1, 1e-10)));
    return r * vec2(cos(6.28318530718 * u2), sin(6.28318530718 * u2));
}

vec4 randNormal4(uvec2 seed) {
    vec2 a = randNormal2(seed);
    vec2 b = randNormal2(seed + uvec2(0x9E3779B9u, 0x85EBCA6Bu));
    return vec4(a, b);
}

void main() {
    if (vLocalDir.x <= 0.0) {
        discard;
    }

    int row = int(gl_FragCoord.y);
    vec4 ch = texelFetch(uChannelTex, ivec2(0, row), 0);
    if (int(ch.a) != uGroupIndex) {
        discard;
    }

    vec3 hitNorm = normalize(vWorldNorm);
    vec3 ray = vWorldPos - uLidarPos;
    float dist = length(ray);
    if (dist < 0.01) {
        FragResult = vec4(vLocalRay, 0.0);
        return;
    }
    if (dist < ch.r || dist > ch.g) {
        FragResult = vec4(vLocalRay, 0.0);
        return;
    }
    vec3 rayDir = ray / dist;
    float cosTheta = max(0.0, dot(-hitNorm, rayDir));

    float intensity = min(uMaxIntensity * vReflectance * cosTheta, uMaxIntensity);

    vec3 outPos = vLocalRay;
    float outIntensity = intensity;

    if (uPositionNoiseStd > 0.0 || uIntensityNoiseStd > 0.0) {
        uvec2 seed = uvec2(
            uint(gl_FragCoord.x) + uFrameCounter * 127u,
            uint(gl_FragCoord.y) + uFrameCounter * 311u
        );
        vec4 n = randNormal4(seed);

        if (uPositionNoiseStd > 0.0) {
            outPos += n.xyz * uPositionNoiseStd;
        }
        if (uIntensityNoiseStd > 0.0) {
            outIntensity = intensity + n.w * uIntensityNoiseStd;
        }
    }

    FragResult = vec4(outPos, outIntensity);
}