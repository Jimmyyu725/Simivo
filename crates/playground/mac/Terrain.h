#ifndef PG_TERRAIN_H
#define PG_TERRAIN_H

#include <metal_stdlib>
using namespace metal;

// Pure procedural Metal fragment helper for Simivo Playground terrain.
// Keeps all internal symbols prefixed with `pg` to avoid colliding with Map.metal.

inline uint pgHashU(uint x) {
    x ^= x >> 16;
    x *= 0x7feb352du;
    x ^= x >> 15;
    x *= 0x846ca68bu;
    x ^= x >> 16;
    return x;
}

inline uint pgHash2u(int2 p) {
    uint hx = uint(p.x) + 0x9e3779b9u;
    uint hy = uint(p.y) + 0x85ebca6bu;
    return pgHashU(hx ^ pgHashU(hy * 0x27d4eb2du));
}

inline float4 pgRand4(int2 p) {
    uint h = pgHash2u(p);
    return float4(
        float(h & 255u),
        float((h >> 8) & 255u),
        float((h >> 16) & 255u),
        float(h >> 24)
    ) * (1.0f / 255.0f);
}

inline float pgValNoise(int2 p) {
    return float(pgHash2u(p) & 65535u) * (1.0f / 65535.0f);
}

// Quintic 2D value noise returning float3(value, dValue/dx, dValue/dy).
inline float3 pgNoiseD(float2 p) {
    float2 i = floor(p);
    float2 f = p - i;
    int2 ii = int2(i);
    float2 u = f * f * f * (f * (f * 6.0f - 15.0f) + 10.0f);
    float2 du = 30.0f * f * f * (f * (f - 2.0f) + 1.0f);

    float a = pgValNoise(ii);
    float b = pgValNoise(ii + int2(1, 0));
    float c = pgValNoise(ii + int2(0, 1));
    float d = pgValNoise(ii + int2(1, 1));

    float k1 = b - a;
    float k2 = c - a;
    float k3 = a - b - c + d;

    float val = a + k1 * u.x + k2 * u.y + k3 * u.x * u.y;
    float2 grad = float2(k1 + k3 * u.y, k2 + k3 * u.x) * du;
    return float3(val, grad.x, grad.y);
}

// Antiderivative of a unit-period pulse of duty cycle r on [0, r].
inline float pgPulseIntegral(float x, float r) {
    return floor(x) * r + min(fract(x), r);
}

// Exact 1D box-filtered periodic stripe centered on integers; moire-free at all zooms.
inline float pgPulse1(float u, float duty, float du) {
    float r = clamp(duty, 0.0f, 1.0f);
    float w = max(du, 1e-5f);
    float x = u + 0.5f * r;
    float a = pgPulseIntegral(x - 0.5f * w, r);
    float b = pgPulseIntegral(x + 0.5f * w, r);
    return saturate((b - a) / w);
}

inline float pgGrid2(float2 u, float2 duty, float2 du) {
    float gx = pgPulse1(u.x, duty.x, du.x);
    float gy = pgPulse1(u.y, duty.y, du.y);
    return gx + gy - gx * gy;
}

inline float pgBoxSdf(float2 q, float2 halfSize) {
    float2 d = abs(q) - halfSize;
    return length(max(d, 0.0f)) + min(max(d.x, d.y), 0.0f);
}

inline float pgRoundBoxSdf(float2 q, float2 halfSize, float radius) {
    float2 d = abs(q) - (halfSize - radius);
    return length(max(d, 0.0f)) + min(max(d.x, d.y), 0.0f) - radius;
}

inline float pgAaFill(float sdf, float aaWidth) {
    float w = max(aaWidth, 1e-5f);
    return 1.0f - smoothstep(-w, w, sdf);
}

inline float pgAaStroke(float distPx, float halfWidthPx) {
    float hw = max(halfWidthPx, 0.0f);
    return 1.0f - smoothstep(hw, hw + 1.0f, distPx);
}

struct pgBuildHit {
    float height;
    float sdf;
    float roofTier;
    float2 localUv;
    float4 lotRand;
};

// Evaluates architectural footprints inside normalized parcel coordinates u in [0, 1]^2.
// Coordinates outside [0, 1]^2 stay strictly outside all footprints so shadows cast
// cleanly onto sidewalks without creating wrapped phantom geometry.
inline pgBuildHit pgEvalParcel(float2 u, int2 blockId, float4 br, float density) {
    pgBuildHit hit;
    hit.height = 0.0f;
    hit.sdf = 1.0f;
    hit.roofTier = 0.0f;
    hit.localUv = float2(0.5f);
    hit.lotRand = br;

    if (u.x < -0.25f || u.x > 1.25f || u.y < -0.25f || u.y > 1.25f) {
        return hit;
    }

    float towerCutoff = 0.84f - 0.14f * density;
    if (br.x > towerCutoff) {
        // High-rise podium + offset tower + rooftop mechanical crown.
        float2 podHalf = float2(0.45f, 0.45f);
        float sdfPod = pgBoxSdf(u - 0.5f, podHalf);
        float2 towHalf = float2(0.24f + 0.08f * br.z, 0.24f + 0.08f * br.w);
        float2 towCenter = float2(0.5f) + (br.zw - 0.5f) * 0.13f;
        float sdfTow = pgBoxSdf(u - towCenter, towHalf);

        if (sdfTow <= 0.0f) {
            hit.height = 0.72f + 0.28f * density;
            hit.sdf = sdfTow;
            hit.localUv = saturate((u - (towCenter - towHalf)) / (2.0f * towHalf));
            float2 crownHalf = max(towHalf - 0.095f, float2(0.06f));
            float2 crownCenter = towCenter + (br.xy - 0.5f) * 0.04f;
            hit.roofTier = pgBoxSdf(u - crownCenter, crownHalf) < 0.0f ? 1.0f : 0.0f;
            hit.lotRand = pgRand4(blockId * 3 + int2(5, 11));
        } else if (sdfPod <= 0.0f) {
            hit.height = 0.36f + 0.12f * br.y;
            hit.sdf = sdfPod;
            hit.localUv = saturate((u - (0.5f - podHalf)) / (2.0f * podHalf));
            hit.lotRand = br;
        } else {
            hit.sdf = sdfPod;
        }
        return hit;
    }

    if (br.x > 0.56f) {
        // Twin architectural slab buildings separated by a central courtyard.
        bool splitX = br.y > 0.5f;
        float2 g = splitX ? float2(u.x * 2.0f, u.y) : float2(u.x, u.y * 2.0f);
        int side = int(clamp(floor(splitX ? g.x : g.y), 0.0f, 1.0f));
        float2 lv = splitX ? float2(g.x - float(side), g.y) : float2(g.x, g.y - float(side));
        float4 lr = pgRand4(blockId * 3 + int2(side, splitX ? 1 : 2));

        float2 bMin = splitX
            ? float2(0.10f + 0.06f * lr.x, 0.06f + 0.08f * lr.y)
            : float2(0.06f + 0.08f * lr.y, 0.10f + 0.06f * lr.x);
        float2 bMax = splitX
            ? float2(0.90f - 0.06f * lr.z, 0.94f - 0.08f * lr.w)
            : float2(0.94f - 0.08f * lr.w, 0.90f - 0.06f * lr.z);
        float2 bCenter = 0.5f * (bMin + bMax);
        float2 bHalf = 0.5f * (bMax - bMin);
        float2 axisScale = splitX ? float2(0.5f, 1.0f) : float2(1.0f, 0.5f);
        float sdf = pgBoxSdf((lv - bCenter) * axisScale, bHalf * axisScale);
        hit.sdf = sdf;
        hit.lotRand = lr;
        if (sdf <= 0.0f) {
            hit.height = 0.42f + 0.34f * lr.x + 0.18f * density;
            hit.localUv = saturate((lv - bMin) / max(bMax - bMin, float2(1e-4f)));
            float2 penCenter = float2(0.35f + 0.30f * lr.z, 0.35f + 0.30f * lr.w);
            float2 penHalf = float2(0.22f, 0.22f);
            hit.roofTier = (lr.y > 0.30f && pgBoxSdf(hit.localUv - penCenter, penHalf) < 0.0f) ? 1.0f : 0.0f;
        }
        return hit;
    }

    // Classic 2x2 urban lots with narrow internal alleys and varied setbacks.
    float2 g = u * 2.0f;
    int2 lot = int2(clamp(floor(g), 0.0f, 1.0f));
    float2 lv = g - float2(lot);
    float4 lr = pgRand4(blockId * 2 + lot + int2(17, 31));
    hit.lotRand = lr;

    if (lr.w < 0.09f && density < 0.72f) {
        return hit;
    }

    float2 bMin = float2(0.08f + 0.08f * lr.x, 0.08f + 0.08f * lr.y);
    float2 bMax = float2(0.92f - 0.08f * lr.z, 0.92f - 0.08f * lr.w);
    float2 bCenter = 0.5f * (bMin + bMax);
    float2 bHalf = 0.5f * (bMax - bMin);
    float sdf = pgBoxSdf(lv - bCenter, bHalf) * 0.5f;

    hit.sdf = sdf;
    if (sdf <= 0.0f) {
        hit.height = 0.32f + 0.42f * lr.x + 0.22f * density;
        hit.localUv = saturate((lv - bMin) / max(bMax - bMin, float2(1e-4f)));
        float2 penCenter = float2(0.36f + 0.28f * lr.z, 0.36f + 0.28f * lr.w);
        float2 penHalf = float2(0.24f, 0.22f);
        hit.roofTier = (lr.y > 0.35f && pgBoxSdf(hit.localUv - penCenter, penHalf) < 0.0f) ? 1.0f : 0.0f;
    }
    return hit;
}

inline float pgEvalParcelHeight(float2 u, int2 blockId, float4 br, float density, float aaU) {
    pgBuildHit h = pgEvalParcel(u, blockId, br, density);
    return h.height * pgAaFill(h.sdf, aaU);
}

// Renders detailed buildings, cast shadows, roof relief, window lights, or pocket parks
// inside normalized parcel coordinates u in [0, 1]^2 (also shades shadows cast onto sidewalks).
inline float3 pgShadeParcel(
    float3 baseSurface,
    float2 u,
    float2 parcelSize,
    float parcelMask,
    int2 blockId,
    float4 br,
    float density,
    bool isPark,
    float worldPerPx,
    float lodDetail,
    float lodFine
) {
    float minSpan = max(min(parcelSize.x, parcelSize.y), 1.0f);
    float aaU = clamp(0.75f * worldPerPx / minSpan, 0.002f, 0.025f);

    if (isPark) {
        float parkMask = pgAaFill(pgBoxSdf(u - 0.5f, float2(0.48f)), aaU) * parcelMask;
        if (parkMask <= 0.001f) {
            return baseSurface;
        }
        float3 lawn = mix(float3(0.046f, 0.114f, 0.132f), float3(0.062f, 0.142f, 0.156f), br.y);
        float2 dCenter = abs(u - 0.5f);
        float pathCross = max(
            1.0f - smoothstep(0.038f, 0.038f + aaU * 1.4f, dCenter.x),
            1.0f - smoothstep(0.038f, 0.038f + aaU * 1.4f, dCenter.y)
        );
        float rMid = length(u - 0.5f);
        float plazaRing = 1.0f - smoothstep(0.16f, 0.16f + aaU * 1.4f, rMid);
        float pool = 1.0f - smoothstep(0.095f, 0.095f + aaU * 1.4f, rMid);
        float3 c = mix(lawn, float3(0.106f, 0.156f, 0.198f), max(pathCross, plazaRing));
        c = mix(c, float3(0.048f, 0.132f, 0.184f), pool);

        // One hashed tree cluster per park quadrant with SE drop shadow.
        float2 g = u * 2.0f;
        int2 quad = int2(clamp(floor(g), 0.0f, 1.0f));
        float2 qv = g - float2(quad);
        float4 tr = pgRand4(blockId * 2 + quad + int2(53, 79));
        float2 treePos = float2(0.32f + 0.36f * tr.x, 0.32f + 0.36f * tr.y);
        float treeR = 0.19f + 0.11f * tr.z;
        float dSh = length(qv - (treePos + float2(0.08f, 0.10f)));
        float shMask = (1.0f - smoothstep(treeR - aaU * 2.0f, treeR + aaU * 2.0f, dSh)) * (1.0f - plazaRing);
        c *= mix(1.0f, 0.62f, shMask);
        float dTree = length(qv - treePos);
        float treeMask = (1.0f - smoothstep(treeR - aaU * 2.0f, treeR + aaU * 2.0f, dTree)) * (1.0f - plazaRing);
        float crownLit = saturate(0.5f - dot(qv - treePos, float2(1.0f, 1.0f)) / max(treeR, 0.05f));
        float3 canopy = mix(float3(0.044f, 0.106f, 0.122f), float3(0.084f, 0.178f, 0.182f), crownLit);
        c = mix(c, canopy, treeMask);

        if (lodDetail > 0.01f) {
            float lampD = length(dCenter - float2(0.145f, 0.145f));
            float lampGlow = saturate(1.0f - lampD * 10.0f);
            c += float3(0.42f, 0.33f, 0.17f) * (lampGlow * lampGlow) * lodDetail;
        }
        return mix(baseSurface, c, parkMask);
    }

    pgBuildHit b = pgEvalParcel(u, blockId, br, density);
    float bMask = pgAaFill(b.sdf, aaU) * parcelMask;
    float selfH = b.height * bMask;

    // Two-tap directional shadow query (NW light -> SE cast shadow).
    float2 shStepNear = float2(1.65f, 1.95f) / parcelSize;
    float2 shStepFar = float2(3.35f, 3.95f) / parcelSize;
    float hNear = pgEvalParcelHeight(u - shStepNear, blockId, br, density, aaU);
    float hFar = pgEvalParcelHeight(u - shStepFar, blockId, br, density, aaU);

    float shNear = smoothstep(0.06f, 0.24f, hNear - selfH);
    float shFar = smoothstep(0.44f, 0.72f, hFar - selfH) * 0.82f;
    float shadow = max(shNear, shFar);

    float3 col = baseSurface;
    if (bMask > 0.001f) {
        float3 roofLo = mix(float3(0.106f, 0.156f, 0.214f), float3(0.128f, 0.194f, 0.262f), density);
        float3 roofHi = mix(float3(0.152f, 0.228f, 0.296f), float3(0.178f, 0.268f, 0.342f), density);
        float3 roof = mix(roofLo, roofHi, b.lotRand.z * 0.65f + b.height * 0.35f);
        if (b.lotRand.y > 0.78f) {
            roof = mix(roof, float3(0.122f, 0.232f, 0.268f), 0.48f);
        }

        // Subtle roof directional gradient + crisp NW rim highlight & SE parapet shadow.
        float2 lv = b.localUv;
        float nwEdge = min(lv.x, lv.y);
        float seEdge = min(1.0f - lv.x, 1.0f - lv.y);
        float rimW = clamp(0.075f + aaU * 1.5f, 0.06f, 0.16f);
        float nwRim = 1.0f - smoothstep(0.0f, rimW, nwEdge);
        float seRim = 1.0f - smoothstep(0.0f, rimW, seEdge);
        roof *= 0.96f + 0.07f * (1.0f - 0.5f * (lv.x + lv.y));
        roof += float3(0.048f, 0.072f, 0.095f) * nwRim * (0.55f + 0.45f * b.height);
        roof -= float3(0.036f, 0.046f, 0.056f) * seRim;

        // Stepped rooftop mechanical penthouse or skylight terrace.
        if (b.roofTier > 0.5f) {
            roof = mix(roof, roof * 1.18f + float3(0.015f, 0.025f, 0.036f), 0.65f * lodDetail);
        }

        // Architectural window bands & lit skylights (strictly LOD-gated for zero moire).
        if (lodDetail > 0.01f) {
            float perim = min(nwEdge, seEdge);
            float winBand = smoothstep(0.035f, 0.065f, perim) * (1.0f - smoothstep(0.115f, 0.155f, perim));
            if (winBand > 0.01f) {
                bool onVert = min(lv.x, 1.0f - lv.x) < min(lv.y, 1.0f - lv.y);
                float along = onVert ? lv.y : lv.x;
                float segCount = 5.0f;
                float segF = along * segCount;
                int segId = int(floor(segF));
                float sf = fract(segF);
                float pane = smoothstep(0.14f, 0.26f, sf) * (1.0f - smoothstep(0.74f, 0.86f, sf));
                uint wh = pgHash2u(blockId * 7 + int2(segId + (onVert ? 19 : 0), int(b.lotRand.x * 31.0f)));
                float wOn = ((wh & 7u) < (density > 0.45f ? 4u : 3u)) ? 1.0f : 0.0f;
                bool coolLight = ((wh >> 4) & 3u) == 0u;
                float3 lightCol = coolLight ? float3(0.44f, 0.80f, 0.96f) : float3(0.96f, 0.72f, 0.35f);
                float wStrength = winBand * pane * wOn * lodDetail * (0.48f + 0.26f * lodFine);
                roof = mix(roof, lightCol, wStrength);
            }
            if (b.roofTier > 0.5f && b.lotRand.w > 0.76f) {
                float sky = 1.0f - smoothstep(0.06f, 0.14f, length(lv - 0.5f));
                float3 skyCol = b.lotRand.z > 0.5f ? float3(0.45f, 0.82f, 0.94f) : float3(0.95f, 0.74f, 0.40f);
                roof = mix(roof, skyCol, sky * 0.42f * lodDetail);
            }
        }

        col = mix(col, roof, bMask);
    }

    // Apply cool indigo-tinted cast shadows over ground, sidewalks, and lower roofs.
    float3 shadowTint = mix(float3(1.0f), float3(0.46f, 0.51f, 0.63f), shadow * 0.88f);
    return col * shadowTint;
}

inline float3 pgCityGround(
    float2 p,
    float zoom,
    float scale,
    device const uchar* grid,
    bool jam
) {
    float z = max(zoom, 1e-4f);
    float s = max(scale, 0.5f);
    float worldPerPx = 1.0f / z;
    float blockPx = 32.0f * z;

    // Street centerlines align exactly to junction centers (nx*32 + 16, ny*32 + 16).
    // Arterials run every 5 streets (nx, ny = 0, 5, ..., 25, ..., 50, ..., 75, ..., 95).
    float2 ps = p - 16.0f;
    float2 k = ps * (1.0f / 32.0f);
    int2 cell = int2(floor(k));
    float2 bl = (k - float2(cell)) * 32.0f;
    float4 br = pgRand4(cell);

    // Urban density peaks around downtown (1616,1616) and the four district hubs.
    float dCore = length(p - float2(1616.0f, 1616.0f)) * (1.0f / 680.0f);
    float2 qHub = abs(p - float2(1616.0f, 1616.0f)) - float2(800.0f, 800.0f);
    float dHub = length(qHub) * (1.0f / 420.0f);
    float urbanDensity = saturate(max(1.0f - dCore, (1.0f - dHub) * 0.88f));
    bool isPark = (br.x < 0.085f) && (dCore > 0.22f) && (dHub > 0.24f);

    // --- Anti-aliased overview layer (zero moire at any zoom) ---
    float3 farBlock = mix(
        float3(0.088f, 0.132f, 0.184f),
        float3(0.138f, 0.208f, 0.272f),
        br.z * 0.55f + urbanDensity * 0.45f
    );
    if (isPark) {
        farBlock = mix(float3(0.056f, 0.134f, 0.148f), float3(0.072f, 0.164f, 0.172f), br.y);
    } else if (br.x > 0.88f) {
        farBlock = mix(farBlock, float3(0.102f, 0.198f, 0.236f), 0.45f);
    }

    float localW = max(4.8f, 0.72f * s * worldPerPx);
    float artW = max(7.6f, 1.35f * s * worldPerPx);
    float artCoreW = max(1.6f, 0.65f * s * worldPerPx);

    float localRoadCov = pgGrid2(k, float2(localW * (1.0f / 32.0f)), float2(worldPerPx * (1.0f / 32.0f)));
    float artRoadCov = pgGrid2(k * 0.2f, float2(artW * (1.0f / 160.0f)), float2(worldPerPx * (1.0f / 160.0f)));
    float artLineCov = pgGrid2(k * 0.2f, float2(artCoreW * (1.0f / 160.0f)), float2(worldPerPx * (1.0f / 160.0f)));

    // Gently fade dense local roads only if a full city block compresses below ~6 physical px.
    float localVis = smoothstep(3.5f, 8.5f, blockPx);
    float3 asphaltLocal = float3(0.048f, 0.074f, 0.108f);
    float3 asphaltArt = float3(0.040f, 0.066f, 0.100f);

    float3 cFar = mix(farBlock, asphaltLocal, localRoadCov * 0.92f * localVis);
    cFar = mix(cFar, asphaltArt, artRoadCov * 0.95f);
    cFar += float3(0.042f, 0.074f, 0.094f) * localRoadCov * localVis * (1.0f - artRoadCov) * 0.42f;
    cFar += float3(0.068f, 0.152f, 0.184f) * artLineCov;

    // --- Close-up architectural layer (sidewalks, curbs, buildings, shadows, lights) ---
    float lodBlock = smoothstep(14.0f, 34.0f, blockPx);
    float3 c = cFar;

    if (lodBlock > 0.001f) {
        float lodDetail = smoothstep(28.0f, 64.0f, blockPx);
        float lodFine = smoothstep(54.0f, 112.0f, blockPx);

        bool artL = (cell.x % 5) == 0;
        bool artR = ((cell.x + 1) % 5) == 0;
        bool artT = (cell.y % 5) == 0;
        bool artB = ((cell.y + 1) % 5) == 0;

        float rL = artL ? 3.8f : 2.4f;
        float rR = artR ? 3.8f : 2.4f;
        float rT = artT ? 3.8f : 2.4f;
        float rB = artB ? 3.8f : 2.4f;

        float2 blkMin = float2(rL, rT);
        float2 blkMax = float2(32.0f - rR, 32.0f - rB);
        float2 blkCenter = 0.5f * (blkMin + blkMax);
        float2 blkHalf = 0.5f * (blkMax - blkMin);

        float curbSdf = pgRoundBoxSdf(bl - blkCenter, blkHalf, 1.85f);
        float aaWorld = 0.75f * worldPerPx;

        // Road surface with subtle arterial sheen, lane dashes, and intersection crosswalks.
        bool onArtX = (bl.x < rL && artL) || (bl.x > 32.0f - rR && artR);
        bool onArtY = (bl.y < rT && artT) || (bl.y > 32.0f - rB && artB);
        bool onArterial = onArtX || onArtY;
        float3 roadCol = onArterial ? asphaltArt : asphaltLocal;

        // Continuous arterial median & close-up lane markings / crosswalks.
        float distRoadX = min(bl.x, 32.0f - bl.x);
        float distRoadY = min(bl.y, 32.0f - bl.y);
        if (onArterial) {
            float artAxisDist = min(onArtX ? distRoadX : 99.0f, onArtY ? distRoadY : 99.0f);
            float centerGlow = 1.0f - smoothstep(0.0f, 3.8f, artAxisDist);
            roadCol += float3(0.016f, 0.040f, 0.052f) * centerGlow;
            float artMidVis = smoothstep(20.0f, 44.0f, blockPx);
            if (curbSdf > -0.25f) {
                if (onArtX && distRoadY > 6.2f && distRoadX < 1.3f) {
                    float med = pgAaStroke(abs(distRoadX - 0.32f) * z, 0.28f * s);
                    roadCol += float3(0.075f, 0.165f, 0.200f) * med * artMidVis;
                }
                if (onArtY && distRoadX > 6.2f && distRoadY < 1.3f) {
                    float med = pgAaStroke(abs(distRoadY - 0.32f) * z, 0.28f * s);
                    roadCol += float3(0.075f, 0.165f, 0.200f) * med * artMidVis;
                }
            }
        }

        if (lodFine > 0.01f && curbSdf > -0.25f) {
            bool inCrossX = (distRoadY > 4.6f && distRoadY < 6.4f) && (distRoadX < (onArtX ? 3.2f : 1.9f));
            bool inCrossY = (distRoadX > 4.6f && distRoadX < 6.4f) && (distRoadY < (onArtY ? 3.2f : 1.9f));
            if (inCrossX) {
                float zebra = pgPulse1(bl.x * 0.9f, 0.48f, worldPerPx * 0.9f);
                roadCol += float3(0.095f, 0.132f, 0.162f) * zebra * lodFine;
            }
            if (inCrossY) {
                float zebra = pgPulse1(bl.y * 0.9f, 0.48f, worldPerPx * 0.9f);
                roadCol += float3(0.095f, 0.132f, 0.162f) * zebra * lodFine;
            }
            // Local street dashed centerlines between intersections.
            if (!onArtX && distRoadY > 6.8f && distRoadX < 1.0f) {
                float lineMark = pgAaStroke(distRoadX * z, 0.20f * s) * pgPulse1(bl.y * 0.32f, 0.42f, worldPerPx * 0.32f);
                roadCol += float3(0.08f, 0.11f, 0.14f) * lineMark * lodFine;
            }
            if (!onArtY && distRoadX > 6.8f && distRoadY < 1.0f) {
                float lineMark = pgAaStroke(distRoadY * z, 0.20f * s) * pgPulse1(bl.x * 0.32f, 0.42f, worldPerPx * 0.32f);
                roadCol += float3(0.08f, 0.11f, 0.14f) * lineMark * lodFine;
            }
        }

        // Sidewalk band & raised curb edge around every block.
        float swWidth = 1.65f;
        float islandMask = pgAaFill(curbSdf, aaWorld);
        float parcelMask = pgAaFill(curbSdf + swWidth, aaWorld);

        float3 sidewalkCol = float3(0.110f, 0.160f, 0.212f);
        float curbEdge = pgAaStroke(abs(curbSdf) * z, 0.45f * s);
        float innerEdge = pgAaStroke(abs(curbSdf + swWidth) * z, 0.35f * s);
        sidewalkCol += float3(0.055f, 0.075f, 0.092f) * curbEdge;
        sidewalkCol -= float3(0.024f, 0.032f, 0.040f) * innerEdge;

        float3 alleyFloor = float3(0.058f, 0.088f, 0.124f);
        float3 nearSurface = mix(roadCol, sidewalkCol, islandMask);
        nearSurface = mix(nearSurface, alleyFloor, parcelMask);

        // Buildings, shadows, roof details, and lights inside the parcel (and shadows onto sidewalk).
        float2 pMin = blkMin + swWidth;
        float2 pMax = blkMax - swWidth;
        float2 pSize = max(pMax - pMin, float2(4.0f));
        float2 uParcel = (bl - pMin) / pSize;

        float3 cNear = pgShadeParcel(
            nearSurface,
            uParcel,
            pSize,
            parcelMask,
            cell,
            br,
            urbanDensity,
            isPark,
            worldPerPx,
            lodDetail,
            lodFine
        );

        // Curbed streetlights casting warm pools onto sidewalks & adjacent asphalt.
        if (lodDetail > 0.01f) {
            float2 qSym = abs(bl - blkCenter);
            float dLampH = length(qSym - float2(5.2f, blkHalf.y - 0.58f));
            float dLampV = length(qSym - float2(blkHalf.x - 0.58f, 5.2f));
            float dLamp = min(dLampH, dLampV);
            float pool = saturate(1.0f - dLamp * (1.0f / 2.75f));
            float core = 1.0f - smoothstep(0.18f, 0.42f + aaWorld, dLamp);
            float artBoost = onArterial ? 1.0f : 0.72f;
            float3 lampTint = float3(0.92f, 0.78f, 0.52f);
            cNear += lampTint * (pool * pool * pool * 0.24f + core * 0.55f) * lodDetail * artBoost;
        }

        c = mix(cFar, cNear, lodBlock);
    }

    // Subtle geometric hub ring markers at the 4 district hubs & central downtown node.
    float hubRingD = min(abs(length(p - float2(1616.0f, 1616.0f)) - 14.0f), abs(length(qHub) - 12.0f));
    c += float3(0.055f, 0.145f, 0.170f) * pgAaStroke(hubRingD * z, 0.55f * s) * (1.0f - 0.45f * lodBlock);

    // Real-time traffic queue heatmap from the 100x100 single-byte grid (0..255).
    uint ix = uint(clamp(int(floor(p.x * (1.0f / 32.0f))), 0, 99));
    uint iy = uint(clamp(int(floor(p.y * (1.0f / 32.0f))), 0, 99));
    float qCount = float(grid[iy * 100u + ix]);
    float heat = smoothstep(jam ? 5.0f : 12.0f, 105.0f, qCount);
    if (heat > 0.001f) {
        float2 jOff = fract(p * (1.0f / 32.0f)) - 0.5f;
        float radial = 1.0f - smoothstep(0.05f, 0.48f, length(jOff));
        float crossArm = max(
            (1.0f - smoothstep(0.08f, 0.18f, abs(jOff.x))) * (1.0f - smoothstep(0.18f, 0.48f, abs(jOff.y))),
            (1.0f - smoothstep(0.08f, 0.18f, abs(jOff.y))) * (1.0f - smoothstep(0.18f, 0.48f, abs(jOff.x)))
        );
        float spot = mix(radial, max(radial * 0.78f, crossArm), lodBlock);
        float3 heatCol = mix(float3(0.94f, 0.50f, 0.19f), float3(0.98f, 0.32f, 0.14f), smoothstep(95.0f, 210.0f, qCount));
        c = mix(c, heatCol, heat * spot * 0.62f);
    }

    // Visual feedback when intersection signal throttling (jam) is active.
    if (jam) {
        float2 jOff = fract(p * (1.0f / 32.0f)) - 0.5f;
        float jDot = 1.0f - smoothstep(0.05f, 0.14f, length(jOff));
        c += float3(0.32f, 0.15f, 0.04f) * jDot * lodBlock * 0.65f;
        float rCenter = length(p - float2(1600.0f, 1600.0f));
        float jamRing = pgAaStroke(abs(rCenter - 112.0f) * z, 0.85f * s);
        float jamGlow = 1.0f - smoothstep(0.0f, 150.0f, rCenter);
        c += float3(0.34f, 0.12f, 0.03f) * (jamRing + 0.24f * jamGlow);
    }

    return saturate(c);
}

inline float3 pgSandboxGround(
    float2 p,
    float zoom,
    float scale,
    bool jam
) {
    // Sandbox NEVER accesses `grid`.
    // Exact alignment with crates/sandbox/src/world.rs:
    // 16x16 blocks of 128 u; streets at 128*k (k=0..16), opposing lanes at +/-3 u;
    // major avenues every 4 blocks at 0, 512, 1024, 1536, 2048 intersecting at central plaza (1024,1024).
    float z = max(zoom, 1e-4f);
    float s = max(scale, 0.5f);
    float worldPerPx = 1.0f / z;

    float2 k = p * (1.0f / 128.0f);
    int2 cell = int2(floor(k));
    float2 bl = (k - float2(cell)) * 128.0f;
    float4 br = pgRand4(cell + int2(401, 211));

    float blockPx = 128.0f * z;
    float subPx = 35.0f * z;
    float dCenter = length(p - float2(1024.0f, 1024.0f));
    float urbanDensity = saturate(1.0f - dCenter * (1.0f / 920.0f));

    // --- Anti-aliased overview layer ---
    float3 farBlock = mix(
        float3(0.084f, 0.130f, 0.184f),
        float3(0.130f, 0.200f, 0.264f),
        br.z * 0.55f + urbanDensity * 0.45f
    );
    bool isParkBlock = (br.x < 0.09f) && (dCenter > 220.0f);
    if (isParkBlock) {
        farBlock = float3(0.056f, 0.136f, 0.152f);
    }

    float localW = max(13.0f, 0.90f * s * worldPerPx);
    float artW = max(18.0f, 1.55f * s * worldPerPx);
    float artCoreW = max(2.2f, 0.72f * s * worldPerPx);
    float localCoreW = max(1.2f, 0.42f * s * worldPerPx);

    float localRoadCov = pgGrid2(k, float2(localW * (1.0f / 128.0f)), float2(worldPerPx * (1.0f / 128.0f)));
    float artRoadCov = pgGrid2(k * 0.25f, float2(artW * (1.0f / 512.0f)), float2(worldPerPx * (1.0f / 512.0f)));
    float localLineCov = pgGrid2(k, float2(localCoreW * (1.0f / 128.0f)), float2(worldPerPx * (1.0f / 128.0f)));
    float artLineCov = pgGrid2(k * 0.25f, float2(artCoreW * (1.0f / 512.0f)), float2(worldPerPx * (1.0f / 512.0f)));

    float3 asphaltLocal = float3(0.046f, 0.072f, 0.106f);
    float3 asphaltArt = float3(0.038f, 0.064f, 0.098f);

    float3 cFar = mix(farBlock, asphaltLocal, localRoadCov * 0.95f);
    cFar = mix(cFar, asphaltArt, artRoadCov * 0.96f);
    cFar += float3(0.038f, 0.088f, 0.112f) * localLineCov * (1.0f - artRoadCov);
    cFar += float3(0.072f, 0.162f, 0.196f) * artLineCov;

    // --- Detailed streetscape + 3x3 sub-blocks inside each 128x128 block ---
    float lodBlock = smoothstep(26.0f, 64.0f, blockPx);
    float3 c = cFar;

    if (lodBlock > 0.001f) {
        float lodSub = smoothstep(14.0f, 34.0f, subPx);
        float lodDetail = smoothstep(28.0f, 64.0f, subPx);
        float lodFine = smoothstep(52.0f, 108.0f, subPx);

        bool artL = (cell.x & 3) == 0;
        bool artR = ((cell.x + 1) & 3) == 0;
        bool artT = (cell.y & 3) == 0;
        bool artB = ((cell.y + 1) & 3) == 0;

        float rL = artL ? 9.0f : 6.5f;
        float rR = artR ? 9.0f : 6.5f;
        float rT = artT ? 9.0f : 6.5f;
        float rB = artB ? 9.0f : 6.5f;

        float2 blkMin = float2(rL, rT);
        float2 blkMax = float2(128.0f - rR, 128.0f - rB);
        float2 blkCenter = 0.5f * (blkMin + blkMax);
        float2 blkHalf = 0.5f * (blkMax - blkMin);

        float curbSdf = pgRoundBoxSdf(bl - blkCenter, blkHalf, 4.2f);
        float aaWorld = 0.75f * worldPerPx;

        bool onArtX = (bl.x < rL && artL) || (bl.x > 128.0f - rR && artR);
        bool onArtY = (bl.y < rT && artT) || (bl.y > 128.0f - rB && artB);
        bool onArterial = onArtX || onArtY;
        float3 roadCol = onArterial ? asphaltArt : asphaltLocal;

        float distRoadX = min(bl.x, 128.0f - bl.x);
        float distRoadY = min(bl.y, 128.0f - bl.y);
        if (onArterial) {
            float artAxisDist = min(onArtX ? distRoadX : 99.0f, onArtY ? distRoadY : 99.0f);
            roadCol += float3(0.015f, 0.040f, 0.054f) * (1.0f - smoothstep(0.0f, 9.0f, artAxisDist));
        }

        // Lane dividers framing the actual +/-3.0 unit Sandbox vehicle lanes + crosswalks.
        if (curbSdf > -0.35f) {
            float laneMarkVis = smoothstep(42.0f, 96.0f, blockPx);
            if (distRoadY > 13.5f && distRoadX < 6.0f) {
                float centerDiv = onArtX
                    ? pgAaStroke(abs(distRoadX - 0.55f) * z, 0.30f * s)
                    : pgAaStroke(distRoadX * z, 0.25f * s) * pgPulse1(bl.y * 0.10f, 0.42f, worldPerPx * 0.10f);
                float3 mCol = onArtX ? float3(0.088f, 0.185f, 0.228f) : float3(0.068f, 0.118f, 0.152f);
                roadCol += mCol * centerDiv * laneMarkVis;
            }
            if (distRoadX > 13.5f && distRoadY < 6.0f) {
                float centerDiv = onArtY
                    ? pgAaStroke(abs(distRoadY - 0.55f) * z, 0.30f * s)
                    : pgAaStroke(distRoadY * z, 0.25f * s) * pgPulse1(bl.x * 0.10f, 0.42f, worldPerPx * 0.10f);
                float3 mCol = onArtY ? float3(0.088f, 0.185f, 0.228f) : float3(0.068f, 0.118f, 0.152f);
                roadCol += mCol * centerDiv * laneMarkVis;
            }
            if (lodDetail > 0.01f) {
                bool inCrossX = (distRoadY > 10.0f && distRoadY < 13.2f) && (distRoadX < (onArtX ? 7.6f : 5.4f));
                bool inCrossY = (distRoadX > 10.0f && distRoadX < 13.2f) && (distRoadY < (onArtY ? 7.6f : 5.4f));
                if (inCrossX) {
                    float zebra = pgPulse1(bl.x * 0.45f, 0.48f, worldPerPx * 0.45f);
                    roadCol += float3(0.095f, 0.138f, 0.170f) * zebra * lodDetail;
                }
                if (inCrossY) {
                    float zebra = pgPulse1(bl.y * 0.45f, 0.48f, worldPerPx * 0.45f);
                    roadCol += float3(0.095f, 0.138f, 0.170f) * zebra * lodDetail;
                }
            }
        }

        // Sidewalks & curb trim around the 128x128 block.
        float swWidth = 3.4f;
        float islandMask = pgAaFill(curbSdf, aaWorld);
        float parcelMask = pgAaFill(curbSdf + swWidth, aaWorld);

        float3 sidewalkCol = float3(0.110f, 0.160f, 0.212f);
        sidewalkCol += float3(0.056f, 0.078f, 0.096f) * pgAaStroke(abs(curbSdf) * z, 0.50f * s);
        sidewalkCol -= float3(0.022f, 0.032f, 0.040f) * pgAaStroke(abs(curbSdf + swWidth) * z, 0.35f * s);

        float3 alleyFloor = float3(0.058f, 0.088f, 0.124f);
        float3 cNear = mix(roadCol, sidewalkCol, islandMask);
        cNear = mix(cNear, alleyFloor, parcelMask);

        // Subdivide each 128x128 parcel into a 3x3 grid of architectural sub-lots (~35u each).
        if (lodSub > 0.001f) {
            float2 pMin = blkMin + swWidth;
            float2 pMax = blkMax - swWidth;
            float2 pSize = max(pMax - pMin, float2(12.0f));
            float2 uBlk = (bl - pMin) / pSize;

            float2 gSub = uBlk * 3.0f;
            int2 sub = int2(clamp(floor(gSub), 0.0f, 2.0f));
            float2 uSub = gSub - float2(sub);
            int2 subId = cell * 3 + sub + int2(97, 131);
            float4 sr = pgRand4(subId);
            bool subPark = isParkBlock || (sr.x < 0.08f && dCenter > 160.0f);

            float3 builtCol = pgShadeParcel(
                cNear,
                uSub,
                pSize * (1.0f / 3.0f),
                parcelMask,
                subId,
                sr,
                urbanDensity,
                subPark,
                worldPerPx,
                lodDetail,
                lodFine
            );
            cNear = mix(cNear, builtCol, lodSub);
        }

        // Evenly spaced streetlights along straight Sandbox block sidewalks.
        if (lodDetail > 0.01f) {
            float2 qSym = abs(bl - blkCenter);
            float lampStep = 28.0f;
            float dxLamp = abs(fract((bl.x - blkMin.x) / lampStep) - 0.5f) * lampStep;
            float dyLamp = abs(fract((bl.y - blkMin.y) / lampStep) - 0.5f) * lampStep;
            bool inSpanX = (bl.x > blkMin.x + 6.0f && bl.x < blkMax.x - 6.0f);
            bool inSpanY = (bl.y > blkMin.y + 6.0f && bl.y < blkMax.y - 6.0f);
            float dH = inSpanX ? length(float2(dxLamp, qSym.y - (blkHalf.y - 1.2f))) : 99.0f;
            float dV = inSpanY ? length(float2(qSym.x - (blkHalf.x - 1.2f), dyLamp)) : 99.0f;
            float dLamp = min(dH, dV);
            float pool = saturate(1.0f - dLamp * (1.0f / 5.2f));
            float core = 1.0f - smoothstep(0.32f, 0.72f + aaWorld, dLamp);
            float3 lampTint = float3(0.92f, 0.78f, 0.52f);
            cNear += lampTint * (pool * pool * pool * 0.22f + core * 0.50f) * lodDetail;
        }

        c = mix(cFar, cNear, lodBlock);
    }

    // Major 4-block intersection plaza nodes (512-unit cadence, including central 1024,1024).
    float2 qMajor = (fract(p * (1.0f / 512.0f) + 0.5f) - 0.5f) * 512.0f;
    float majorNode = 1.0f - smoothstep(3.0f, 5.5f + worldPerPx, length(qMajor));
    c += float3(0.085f, 0.205f, 0.240f) * majorNode * (1.0f - 0.55f * lodBlock);

    // Central transit plaza ring at (1024, 1024).
    float plazaRing = pgAaStroke(abs(dCenter - 26.0f) * z, 0.65f * s);
    c += float3(0.068f, 0.168f, 0.196f) * plazaRing;

    // Sandbox jam bottleneck zone centered at (1024, 1024) (holding bays +/-96, plaza radius 160).
    if (jam) {
        float innerRing = pgAaStroke(abs(dCenter - 112.0f) * z, 0.95f * s);
        float outerRing = pgAaStroke(abs(dCenter - 158.0f) * z, 0.60f * s);
        float band1 = 1.0f - smoothstep(0.0f, 158.0f, dCenter);
        float band2 = 1.0f - smoothstep(0.0f, 96.0f, dCenter);
        c += float3(0.36f, 0.13f, 0.032f) * (innerRing + 0.55f * outerRing + 0.24f * band1 + 0.18f * band2);
    }

    return saturate(c);
}

// Exact signed distance (in world units) to the real impassable wall cells in crates/battle/src/path.rs.
// Negative inside solid obstacles, zero on exact 16x16 cell boundaries, positive in open terrain.
inline float pgBattleWallSdf(float2 p, bool dense) {
    float dx;
    float dy;
    if (dense) {
        // Dense: single front along columns 63..64 (x in [1008, 1040]),
        // 4-cell wall segments with 4-cell gaps, central 4-cell gap, and 2-cell open flanks.
        dx = abs(p.x - 1024.0f) - 16.0f;
        float ay = abs(p.y - 1024.0f);
        float m = clamp(floor(ay * (1.0f / 128.0f)), 0.0f, 7.0f);
        dy = abs(ay - (64.0f + 128.0f * m)) - 32.0f;
    } else {
        // Dispersed: 4x4 sectors of 512x512, each with walls along local columns 15..16 (x_local in [240, 272]),
        // 2-cell wall segments with 2-cell gaps, central 2-cell gap, and 1-cell sector flanks.
        float sx = clamp(floor(p.x * (1.0f / 512.0f)), 0.0f, 3.0f);
        float sy = clamp(floor(p.y * (1.0f / 512.0f)), 0.0f, 3.0f);
        float2 sc = float2(256.0f + 512.0f * sx, 256.0f + 512.0f * sy);
        dx = abs(p.x - sc.x) - 16.0f;
        float ay = abs(p.y - sc.y);
        float m = clamp(floor(ay * (1.0f / 64.0f)), 0.0f, 3.0f);
        dy = abs(ay - (32.0f + 64.0f * m)) - 16.0f;
    }
    float2 d = float2(dx, dy);
    return length(max(d, 0.0f)) + min(max(d.x, d.y), 0.0f);
}

// Strict zero-leakage Battle fog visibility from the 128x128 Team A mask (0 hidden, 255 visible).
// Every pixel in a hidden cell strictly evaluates to 0.0; visible cells feather smoothly inward
// against hidden neighbors so fog edges curve naturally without bleeding visibility into fog.
inline float pgBattleFogVis(float2 p, device const uchar* grid) {
    float2 gCoord = p * (1.0f / 16.0f);
    int fx = clamp(int(floor(gCoord.x)), 0, 127);
    int fy = clamp(int(floor(gCoord.y)), 0, 127);
    if (grid[uint(fy) * 128u + uint(fx)] < 128u) {
        return 0.0f;
    }

    float2 u = saturate(gCoord - float2(float(fx), float(fy)));
    int sx = (u.x < 0.5f) ? -1 : 1;
    int sy = (u.y < 0.5f) ? -1 : 1;
    int nx = clamp(fx + sx, 0, 127);
    int ny = clamp(fy + sy, 0, 127);

    bool vx = grid[uint(fy) * 128u + uint(nx)] >= 128u;
    bool vy = grid[uint(ny) * 128u + uint(fx)] >= 128u;
    bool vd = grid[uint(ny) * 128u + uint(nx)] >= 128u;

    float dx = min(u.x, 1.0f - u.x);
    float dy = min(u.y, 1.0f - u.y);
    float feather = 0.44f;

    float wx = vx ? 1.0f : smoothstep(0.0f, feather, dx);
    float wy = vy ? 1.0f : smoothstep(0.0f, feather, dy);
    float wd = (vx && vy && !vd) ? smoothstep(0.0f, feather, length(float2(dx, dy))) : 1.0f;
    return wx * wy * wd;
}

inline float3 pgBattleGround(
    float2 p,
    float zoom,
    float scale,
    device const uchar* grid,
    bool fog,
    bool dense
) {
    float z = max(zoom, 1e-4f);
    float s = max(scale, 0.5f);
    float worldPerPx = 1.0f / z;

    // 3-octave quintic fBM with exact analytical gradient for shaded relief & uniform contours.
    float f0 = 1.0f / 260.0f;
    float f1 = 1.0f / 112.0f;
    float f2 = 1.0f / 46.0f;
    float3 n0 = pgNoiseD(p * f0);
    float3 n1 = pgNoiseD(p * f1 + float2(17.3f, 9.1f));
    float3 n2 = pgNoiseD(p * f2 + float2(41.7f, 23.4f));

    float h = n0.x * 0.58f + n1.x * 0.28f + n2.x * 0.14f;
    float2 gradH = n0.yz * (0.58f * f0) + n1.yz * (0.28f * f1) + n2.yz * (0.14f * f2);

    // Subtle elevated terrain shelf around real obstacle walls so ridges feel grounded.
    float wallSdf = pgBattleWallSdf(p, dense);
    float ridgeLift = (1.0f - smoothstep(0.0f, 34.0f, max(wallSdf, 0.0f))) * 0.14f;
    float hMap = saturate(h * 0.92f + ridgeLift);

    // Deep blue-green layered bathymetric / topographic palette.
    float3 lowCol = float3(0.032f, 0.070f, 0.088f);
    float3 midCol = float3(0.056f, 0.126f, 0.136f);
    float3 highCol = float3(0.094f, 0.186f, 0.180f);
    float3 c = (hMap < 0.5f)
        ? mix(lowCol, midCol, hMap * 2.0f)
        : mix(midCol, highCol, (hMap - 0.5f) * 2.0f);

    // Directional hillshade from NW for clear topographic hierarchy.
    float2 lightDir = float2(-0.7071f, -0.7071f);
    float hill = clamp(dot(gradH * 140.0f, lightDir), -0.45f, 0.45f);
    c *= 1.0f + hill * 0.42f;

    // Subtle close-range ground grain (strictly LOD-gated to avoid far-zoom shimmer).
    float grainLod = smoothstep(1.2f, 3.5f, z);
    if (grainLod > 0.01f) {
        float gMicro = pgNoiseD(p * (1.0f / 10.0f) + float2(7.1f, 3.7f)).x;
        c *= 1.0f + (gMicro - 0.5f) * 0.075f * grainLod;
    }

    // Gradient-normalized topographic contours (index + intermediate), moire-safe on steep slopes.
    float gradMag = max(length(gradH), 1e-5f);
    float minorLevels = 12.0f;
    float minorGradPx = gradMag * minorLevels * worldPerPx;
    float minorDistPx = abs(fract(h * minorLevels + 0.5f) - 0.5f) / max(minorGradPx, 1e-4f);
    float minorFade = (1.0f - smoothstep(0.16f, 0.42f, minorGradPx)) * smoothstep(0.32f, 0.90f, z);
    float minorIso = pgAaStroke(minorDistPx, 0.25f * s) * minorFade;

    float majorLevels = 3.0f;
    float majorGradPx = gradMag * majorLevels * worldPerPx;
    float majorDistPx = abs(fract(h * majorLevels + 0.5f) - 0.5f) / max(majorGradPx, 1e-4f);
    float majorFade = 1.0f - smoothstep(0.22f, 0.52f, majorGradPx);
    float majorIso = pgAaStroke(majorDistPx, 0.42f * s) * majorFade;

    c += float3(0.016f, 0.036f, 0.034f) * minorIso;
    c += float3(0.030f, 0.066f, 0.060f) * majorIso;

    // Tactical grid: 128u minor cells + 512u sector grid (matches Dispersed 4x4 sectors).
    float minorGridW = 0.45f * s * worldPerPx;
    float sectorGridW = (dense ? 0.65f : 0.90f) * s * worldPerPx;
    float minorGrid = pgGrid2(p * (1.0f / 128.0f), float2(minorGridW * (1.0f / 128.0f)), float2(worldPerPx * (1.0f / 128.0f)));
    float sectorGrid = pgGrid2(p * (1.0f / 512.0f), float2(sectorGridW * (1.0f / 512.0f)), float2(worldPerPx * (1.0f / 512.0f)));
    c += float3(0.020f, 0.044f, 0.048f) * minorGrid * 0.72f;
    c += float3(0.036f, 0.076f, 0.080f) * sectorGrid * (dense ? 0.70f : 0.95f);

    // Restrained west-vs-east tactical front balance (never depends on unit state).
    float frontAxis = dense
        ? (p.x - 1024.0f) * (1.0f / 140.0f)
        : ((fract(p.x * (1.0f / 512.0f)) - 0.5f) * 512.0f) * (1.0f / 90.0f);
    float sideBias = smoothstep(-1.0f, 1.0f, frontAxis) - 0.5f;
    c += float3(0.020f, 0.004f, -0.010f) * sideBias;

    // Real impassable obstacle bastions / fortified ridges matching crates/battle/src/path.rs.
    float aaWorld = 0.75f * worldPerPx;
    if (wallSdf > -aaWorld) {
        // Directional drop shadow cast SE from real obstacles + grounded base apron.
        float wShadow = pgBattleWallSdf(p - float2(5.5f, 6.5f), dense);
        float shMask = 1.0f - smoothstep(-1.5f, 3.0f + aaWorld, wShadow);
        float apron = (1.0f - smoothstep(0.0f, 5.5f, max(wallSdf, 0.0f))) * 0.22f;
        c *= mix(1.0f, 0.44f, shMask) * (1.0f - apron);
    }
    if (wallSdf < aaWorld) {
        float insideMask = pgAaFill(wallSdf, aaWorld);
        float wallDepth = saturate(-wallSdf * (1.0f / 13.0f));

        // Single probe toward SE inside wall gives crisp NW-lit vs SE-shaded escarpment bevel.
        float wProbe = pgBattleWallSdf(p + float2(2.2f, 2.2f), dense);
        float bevel = clamp((wallSdf - wProbe) * 0.36f, -1.0f, 1.0f);
        float rock = pgNoiseD(p * (1.0f / 13.0f) + float2(3.3f, 8.9f)).x;

        float3 wallBase = mix(float3(0.105f, 0.162f, 0.178f), float3(0.162f, 0.236f, 0.246f), wallDepth * 0.70f + rock * 0.30f);
        wallBase += float3(0.078f, 0.112f, 0.114f) * max(bevel, 0.0f);
        wallBase -= float3(0.056f, 0.078f, 0.082f) * max(-bevel, 0.0f);

        // Tactical diagonal ridge hatching at mid/close zoom so obstacles read immediately.
        float hatchLod = smoothstep(0.65f, 1.90f, z);
        if (hatchLod > 0.01f) {
            float diagU = (p.x + p.y) * (1.0f / 8.0f);
            float hatch = pgPulse1(diagU, 0.20f, worldPerPx * 0.177f);
            wallBase *= 1.0f - 0.16f * hatch * hatchLod * (0.4f + 0.6f * wallDepth);
        }

        // Crisp fortified perimeter rim.
        float rim = pgAaStroke(abs(wallSdf) * z, 0.65f * s);
        wallBase = mix(wallBase, float3(0.245f, 0.368f, 0.376f), rim * 0.58f);
        c = mix(c, wallBase, insideMask);
    }

    // Fog of war: strictly driven by Team A visibility grid; zero leakage into hidden cells.
    if (fog) {
        float vis = pgBattleFogVis(p, grid);
        float luma = dot(c, float3(0.299f, 0.587f, 0.114f));
        float mist = (n1.x - 0.5f) * 0.016f;
        float3 fogged = mix(float3(luma) * float3(0.20f, 0.30f, 0.36f), c * 0.30f, 0.44f) + float3(mist * 0.6f, mist, mist * 1.15f);
        c = mix(fogged, c, vis);
        // Subtle cool atmospheric frontier strictly inside the visible transition edge.
        float frontier = 4.0f * vis * (1.0f - vis);
        c += float3(0.022f, 0.048f, 0.058f) * frontier;
    }

    return saturate(c);
}

inline uchar pgEvacCell(device const uchar* grid, int ix, int iy) {
    uint x = uint(clamp(ix, 0, 127));
    uint y = uint(clamp(iy, 0, 127));
    return grid[y * 128u + x];
}

// Architectural disaster-district ground driven by the 128x128 Evacuation bitfield
// (16 world units per cell): bit0=static wall, bit1=dynamic debris barricade,
// bit2=smoke/heat hazard, bit3=safe-haven sanctuary, bits4..7=crowd/distress density (0..15).
inline float3 pgEvacuationGround(
    float2 p,
    float zoom,
    float scale,
    device const uchar* grid,
    bool aftershock
) {
    float z = max(zoom, 1e-4f);
    float s = max(scale, 0.5f);
    float worldPerPx = 1.0f / z;
    float cellPx = 16.0f * z;
    float lodCell = smoothstep(5.0f, 14.0f, cellPx);
    float lodDetail = smoothstep(14.0f, 34.0f, cellPx);

    float2 gCoord = p * (1.0f / 16.0f);
    int ix = clamp(int(floor(gCoord.x)), 0, 127);
    int iy = clamp(int(floor(gCoord.y)), 0, 127);
    float2 uv = saturate(gCoord - float2(float(ix), float(iy)));

    uint val = uint(pgEvacCell(grid, ix, iy));
    bool isWall = (val & 1u) != 0u;
    bool isDebris = (val & 2u) != 0u;
    bool isHazard = (val & 4u) != 0u;
    bool isSafe = (val & 8u) != 0u;

    // 1. Base blueprint / poured-concrete district floor (moire-free 16u and 128u grid).
    int2 bayId = int2(clamp(floor(p * (1.0f / 128.0f)), 0.0f, 15.0f));
    float4 bayRand = pgRand4(bayId + int2(709, 353));
    float3 c = mix(float3(0.052f, 0.078f, 0.108f), float3(0.068f, 0.098f, 0.132f), bayRand.x);

    if (lodDetail > 0.01f) {
        float grain = pgNoiseD(p * (1.0f / 11.0f) + float2(5.3f, 11.7f)).x;
        c *= 1.0f + (grain - 0.5f) * 0.065f * lodDetail;
    }

    float fineW = max(0.32f, 0.48f * s * worldPerPx);
    float bayW = max(0.85f, 0.85f * s * worldPerPx);
    float fineGrid = pgGrid2(gCoord, float2(fineW * (1.0f / 16.0f)), float2(worldPerPx * (1.0f / 16.0f)));
    float bayGrid = pgGrid2(p * (1.0f / 128.0f), float2(bayW * (1.0f / 128.0f)), float2(worldPerPx * (1.0f / 128.0f)));
    c += float3(0.020f, 0.036f, 0.050f) * fineGrid * lodCell * 0.82f;
    c += float3(0.040f, 0.074f, 0.096f) * bayGrid * 0.90f;

    // 2. Smooth bilinear crowd / distress density + hazard presence from clamped neighbor cells.
    float2 bc = gCoord - 0.5f;
    int2 b0 = int2(floor(bc));
    float2 bf = saturate(bc - float2(b0));
    uint v00 = uint(pgEvacCell(grid, b0.x, b0.y));
    uint v10 = uint(pgEvacCell(grid, b0.x + 1, b0.y));
    uint v01 = uint(pgEvacCell(grid, b0.x, b0.y + 1));
    uint v11 = uint(pgEvacCell(grid, b0.x + 1, b0.y + 1));

    float d00 = float((v00 >> 4u) & 15u) * (1.0f / 15.0f);
    float d10 = float((v10 >> 4u) & 15u) * (1.0f / 15.0f);
    float d01 = float((v01 >> 4u) & 15u) * (1.0f / 15.0f);
    float d11 = float((v11 >> 4u) & 15u) * (1.0f / 15.0f);
    float smoothDens = mix(mix(d00, d10, bf.x), mix(d01, d11, bf.x), bf.y);
    float cellDens = float((val >> 4u) & 15u) * (1.0f / 15.0f);
    float dens = max(smoothDens, cellDens * 0.65f);

    if (!isWall && !isDebris && dens > 0.01f) {
        float warm = smoothstep(0.06f, 0.88f, dens);
        c = mix(c, float3(0.165f, 0.145f, 0.105f), warm * 0.42f);
    }

    // 3. Perimeter safe-haven exit sanctuary (bit 3): emerald-teal zone + crisp outer frame.
    if (isSafe && !isWall && !isDebris) {
        bool sL = (ix > 0) && ((uint(pgEvacCell(grid, ix - 1, iy)) & 8u) != 0u);
        bool sR = (ix < 127) && ((uint(pgEvacCell(grid, ix + 1, iy)) & 8u) != 0u);
        bool sT = (iy > 0) && ((uint(pgEvacCell(grid, ix, iy - 1)) & 8u) != 0u);
        bool sB = (iy < 127) && ((uint(pgEvacCell(grid, ix, iy + 1)) & 8u) != 0u);

        float3 safeFloor = float3(0.052f, 0.228f, 0.188f);
        if (lodCell > 0.01f) {
            float diag = pgPulse1((p.x - p.y) * (1.0f / 10.0f), 0.22f, worldPerPx * (1.0f / 10.0f));
            safeFloor += float3(0.028f, 0.095f, 0.075f) * diag * lodCell;
        }
        c = mix(c, safeFloor, 0.86f);

        float edgeDist = 99.0f;
        if (!sL) edgeDist = min(edgeDist, uv.x);
        if (!sR) edgeDist = min(edgeDist, 1.0f - uv.x);
        if (!sT) edgeDist = min(edgeDist, uv.y);
        if (!sB) edgeDist = min(edgeDist, 1.0f - uv.y);
        if (edgeDist < 1.0f) {
            float frame = pgAaStroke(edgeDist * cellPx, max(0.85f * s, 0.09f * cellPx));
            float innerGlow = 1.0f - smoothstep(0.0f, 0.42f, edgeDist);
            c = mix(c, float3(0.28f, 0.92f, 0.72f), max(frame * 0.88f, innerGlow * 0.24f));
        }
    }

    // 4. Cast SE drop shadows onto floor from neighboring static walls & debris barricades.
    if (!isWall && !isDebris) {
        bool occL = (ix > 0) && ((uint(pgEvacCell(grid, ix - 1, iy)) & 3u) != 0u);
        bool occT = (iy > 0) && ((uint(pgEvacCell(grid, ix, iy - 1)) & 3u) != 0u);
        bool occTL = (ix > 0 && iy > 0) && ((uint(pgEvacCell(grid, ix - 1, iy - 1)) & 3u) != 0u);
        float sh = 0.0f;
        if (occL) sh = max(sh, 1.0f - smoothstep(0.0f, 0.26f, uv.x));
        if (occT) sh = max(sh, 1.0f - smoothstep(0.0f, 0.26f, uv.y));
        if (occTL) sh = max(sh, (1.0f - smoothstep(0.0f, 0.26f, uv.x)) * (1.0f - smoothstep(0.0f, 0.26f, uv.y)));
        c *= mix(1.0f, 0.48f, sh * 0.85f);
    }

    // 5. Static structural walls (bit 0): beveled slate-steel masonry merged across wall neighbors.
    if (isWall) {
        bool wL = (ix > 0) && ((uint(pgEvacCell(grid, ix - 1, iy)) & 1u) != 0u);
        bool wR = (ix < 127) && ((uint(pgEvacCell(grid, ix + 1, iy)) & 1u) != 0u);
        bool wT = (iy > 0) && ((uint(pgEvacCell(grid, ix, iy - 1)) & 1u) != 0u);
        bool wB = (iy < 127) && ((uint(pgEvacCell(grid, ix, iy + 1)) & 1u) != 0u);

        float4 wr = pgRand4(int2(ix, iy) + int2(19, 43));
        float3 wallCol = mix(float3(0.145f, 0.205f, 0.268f), float3(0.178f, 0.246f, 0.312f), wr.x * 0.55f + 0.25f);
        if (lodDetail > 0.01f) {
            float rib = pgPulse1((p.x + p.y) * (1.0f / 8.0f), 0.18f, worldPerPx * (1.0f / 8.0f));
            wallCol *= 1.0f - 0.10f * rib * lodDetail;
        }

        float bevelW = clamp(0.14f + 0.65f / max(cellPx, 2.0f), 0.14f, 0.30f);
        float nwBevel = max(
            !wL ? (1.0f - smoothstep(0.0f, bevelW, uv.x)) : 0.0f,
            !wT ? (1.0f - smoothstep(0.0f, bevelW, uv.y)) : 0.0f
        );
        float seBevel = max(
            !wR ? (1.0f - smoothstep(0.0f, bevelW, 1.0f - uv.x)) : 0.0f,
            !wB ? (1.0f - smoothstep(0.0f, bevelW, 1.0f - uv.y)) : 0.0f
        );
        wallCol += float3(0.095f, 0.132f, 0.168f) * nwBevel;
        wallCol -= float3(0.062f, 0.082f, 0.102f) * seBevel;

        float expDist = 99.0f;
        if (!wL) expDist = min(expDist, uv.x);
        if (!wR) expDist = min(expDist, 1.0f - uv.x);
        if (!wT) expDist = min(expDist, uv.y);
        if (!wB) expDist = min(expDist, 1.0f - uv.y);
        if (expDist < 1.0f) {
            float rim = pgAaStroke(expDist * cellPx, 0.65f * s);
            wallCol = mix(wallCol, float3(0.34f, 0.46f, 0.57f), rim * 0.62f);
        }
        c = wallCol;
    }

    // 6. Dynamic collapsed debris barricades (bit 1): hazard-striped rust/amber rubble blocks.
    if (isDebris) {
        bool dL = (ix > 0) && ((uint(pgEvacCell(grid, ix - 1, iy)) & 2u) != 0u);
        bool dR = (ix < 127) && ((uint(pgEvacCell(grid, ix + 1, iy)) & 2u) != 0u);
        bool dT = (iy > 0) && ((uint(pgEvacCell(grid, ix, iy - 1)) & 2u) != 0u);
        bool dB = (iy < 127) && ((uint(pgEvacCell(grid, ix, iy + 1)) & 2u) != 0u);

        float rubble = pgNoiseD(p * (1.0f / 5.5f) + float2(13.1f, 29.7f)).x;
        float3 rustCore = mix(float3(0.34f, 0.16f, 0.085f), float3(0.62f, 0.31f, 0.12f), rubble);
        float stripe = pgPulse1((p.x + p.y) * (1.0f / 7.5f), 0.46f, worldPerPx * (1.0f / 7.5f));
        float3 hazardCol = mix(float3(0.22f, 0.12f, 0.075f), float3(0.96f, 0.59f, 0.14f), stripe);
        float3 debrisCol = mix(rustCore, hazardCol, 0.52f + 0.24f * lodCell);

        float expDist = 99.0f;
        if (!dL) expDist = min(expDist, uv.x);
        if (!dR) expDist = min(expDist, 1.0f - uv.x);
        if (!dT) expDist = min(expDist, uv.y);
        if (!dB) expDist = min(expDist, 1.0f - uv.y);
        if (expDist < 1.0f) {
            float rim = pgAaStroke(expDist * cellPx, max(0.80f * s, 0.10f * cellPx));
            debrisCol = mix(debrisCol, float3(1.0f, 0.74f, 0.24f), rim * 0.85f);
        }
        c = debrisCol;
    }

    // 7. Smoke / heat hazard sensor zone (bit 2): layered warm crimson-amber cloud glow.
    float h00 = (v00 & 4u) != 0u ? 1.0f : 0.0f;
    float h10 = (v10 & 4u) != 0u ? 1.0f : 0.0f;
    float h01 = (v01 & 4u) != 0u ? 1.0f : 0.0f;
    float h11 = (v11 & 4u) != 0u ? 1.0f : 0.0f;
    float smoothHaz = mix(mix(h00, h10, bf.x), mix(h01, h11, bf.x), bf.y);
    float haz = max(smoothHaz, isHazard ? 0.62f : 0.0f);
    if (haz > 0.01f) {
        float plume0 = pgNoiseD(p * (1.0f / 42.0f) + float2(7.7f, 19.3f)).x;
        float plume1 = pgNoiseD(p * (1.0f / 17.0f) + float2(31.2f, 4.9f)).x;
        float cloud = saturate(0.45f + 0.40f * plume0 + 0.22f * plume1);
        float surge = aftershock ? 1.28f : 1.0f;
        float3 smokeOuter = float3(0.54f, 0.15f, 0.075f);
        float3 heatInner = float3(0.95f, 0.38f, 0.11f);
        float3 hazCol = mix(smokeOuter, heatInner, saturate(haz * cloud * surge));
        float blendA = saturate(haz * (isWall ? 0.30f : 0.64f) * (0.72f + 0.28f * cloud) * (aftershock ? 1.15f : 1.0f));
        c = mix(c, hazCol, blendA);
        if (isHazard && !isWall) {
            c += float3(0.18f, 0.055f, 0.015f) * cloud * (aftershock ? 1.35f : 0.75f);
        }
    }

    // Subtle seismic surge perimeter cue when aftershock is active.
    if (aftershock) {
        float2 edgeMin = min(p, float2(2048.0f) - p);
        float borderBand = 1.0f - smoothstep(0.0f, 52.0f, min(edgeMin.x, edgeMin.y));
        c += float3(0.16f, 0.055f, 0.018f) * borderBand;
    }

    return saturate(c);
}

inline float3 pgGround(
    float2 p,
    float zoom,
    float scale,
    uint mode,
    device const uchar* grid,
    bool fog,
    bool jam,
    bool dense
) {
    if (mode == 0u) {
        return pgCityGround(p, zoom, scale, grid, jam);
    }
    if (mode == 1u) {
        return pgBattleGround(p, zoom, scale, grid, fog, dense);
    }
    if (mode == 3u) {
        return pgEvacuationGround(p, zoom, scale, grid, jam);
    }
    return pgSandboxGround(p, zoom, scale, jam);
}

#endif // PG_TERRAIN_H
