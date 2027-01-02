#ifndef SIMIVO_PLAYGROUND_UNITS_H
#define SIMIVO_PLAYGROUND_UNITS_H

#include <metal_stdlib>
using namespace metal;

namespace pg_detail {

inline float cov(float d, float aa) {
    return 1.0f - smoothstep(-aa, aa, d);
}

inline float sdRoundBox(float2 p, float2 b, float r) {
    float2 d = abs(p) - (b - float2(r));
    return length(max(d, float2(0.0f))) + min(max(d.x, d.y), 0.0f) - r;
}

inline float sdCapsule(float2 p, float2 a, float2 b, float r) {
    float2 pa = p - a;
    float2 ba = b - a;
    float h = clamp(dot(pa, ba) / max(dot(ba, ba), 1e-6f), 0.0f, 1.0f);
    return length(pa - ba * h) - r;
}

// Straight (col, a) over premultiplied acc.
inline float4 over(float4 acc, float3 col, float a) {
    float ca = saturate(a);
    return float4(col * ca + acc.rgb * (1.0f - ca), ca + acc.a * (1.0f - ca));
}

// Premultiplied src over premultiplied dst.
inline float4 overPremul(float4 dst, float4 src) {
    return src + dst * (1.0f - src.a);
}

// Screen-aligned tactical health bar occupying the top band of uv.
inline float4 healthBar(float2 uv, float hp, float px, float barY0, float barH) {
    float h = saturate(hp);
    float barCy = barY0 + barH * 0.5f;
    float aa = clamp(px * 0.55f, 0.004f, 0.020f);
    float outerR = min(barH * 0.30f, 0.026f);
    float dOuter = sdRoundBox(uv - float2(0.5f, barCy), float2(0.40f, barH * 0.5f), outerR);
    float frameA = cov(dOuter, aa);
    if (frameA < 0.008f) {
        return float4(0.0f);
    }

    float borderY = min(barH * 0.19f, 0.022f);
    float borderX = clamp(px * 0.65f, 0.016f, 0.028f);
    float innerHalfW = 0.40f - borderX;
    float innerHalfH = max(barH * 0.5f - borderY, 0.012f);
    float dInner = sdRoundBox(
        uv - float2(0.5f, barCy),
        float2(innerHalfW, innerHalfH),
        min(innerHalfH * 0.35f, 0.012f)
    );
    float innerA = cov(dInner, aa);

    float innerL = 0.5f - innerHalfW;
    float fillT = (uv.x - innerL) / max(innerHalfW * 2.0f, 1e-4f);
    float fillMask;
    if (h >= 0.999f) {
        fillMask = 1.0f;
    } else if (h <= 0.001f) {
        fillMask = 0.0f;
    } else {
        float edgeAA = clamp(px * 0.65f, 0.005f, 0.040f);
        fillMask = 1.0f - smoothstep(h - edgeAA, h + edgeAA, fillT);
    }

    float3 hpCol = mix(
        float3(0.98f, 0.28f, 0.22f),
        mix(float3(0.98f, 0.74f, 0.22f), float3(0.38f, 0.94f, 0.52f), smoothstep(0.45f, 0.75f, h)),
        smoothstep(0.18f, 0.45f, h)
    );
    float vGrad = saturate((uv.y - (barCy - innerHalfH)) / max(innerHalfH * 2.0f, 1e-4f));
    hpCol *= (1.06f - 0.14f * vGrad);

    float3 troughCol = float3(0.10f, 0.14f, 0.19f);
    float3 innerCol = mix(troughCol, hpCol, fillMask);
    float3 bezelCol = float3(0.03f, 0.05f, 0.07f);

    float4 acc = float4(0.0f);
    acc = over(acc, bezelCol, frameA * 0.92f);
    acc = over(acc, innerCol, innerA * 0.98f);
    return acc;
}

// Crisp ground selection ring in body-normalized space (r <= 0.5).
inline float4 selectionRing(float2 p, float r, float lpx, float sPx) {
    float aa = clamp(lpx * 0.55f, 0.005f, 0.09f);
    float ringOuter = min(0.482f, 0.496f - 0.30f * lpx);
    float ringW = clamp(max(0.036f, 1.25f * lpx), 0.036f, 0.115f);
    float ringR = ringOuter - ringW * 0.5f;

    float bracketLod = smoothstep(14.0f, 24.0f, sPx);
    float diag = min(abs(p.x), abs(p.y)) / max(r, 1e-4f);
    float bracket = smoothstep(0.36f, 0.54f, diag) * bracketLod;

    float halfW = ringW * 0.5f + bracket * 0.007f;
    float dRing = abs(r - ringR) - halfW;
    float haloW = max(0.012f, 0.55f * lpx);
    float haloA = cov(dRing - haloW, aa * 1.2f) * 0.56f;
    float ringA = cov(dRing, aa);

    float coreRidge = 1.0f - smoothstep(0.0f, max(halfW * 0.85f, 0.008f), abs(r - ringR));
    float3 ringCol = mix(float3(0.84f, 1.0f, 0.44f), float3(0.96f, 1.0f, 0.74f), coreRidge * 0.45f + bracket * 0.35f);
    float ringOpacity = mix(0.82f, 0.98f, max(bracket, 1.0f - bracketLod * 0.75f));

    float4 acc = float4(0.0f);
    acc = over(acc, float3(0.02f, 0.04f, 0.06f), haloA);
    acc = over(acc, ringCol, ringA * ringOpacity);
    return acc;
}

// Fast far-LOD marker: dot-like tactical glyph keeping both armies unmistakable.
inline float4 farUnit(float2 p, float r, float3 base, bool tank, bool selected, float lpx, float sPx) {
    float aa = clamp(lpx * 0.55f, 0.010f, 0.16f);
    float tinyBoost = (1.0f - smoothstep(2.5f, 5.5f, sPx)) * (selected ? 0.02f : 0.09f);
    float outlineFade = smoothstep(3.5f, 6.5f, sPx);
    float outlineW = clamp(lpx * 0.55f, 0.014f, 0.055f) * outlineFade;

    float d;
    if (tank) {
        float halfS = 0.285f + tinyBoost * 0.80f;
        d = sdRoundBox(p, float2(halfS, halfS * 0.92f), 0.068f);
    } else {
        float rad = 0.270f + tinyBoost;
        d = r - rad;
    }

    float3 outlineCol = base * 0.16f + float3(0.02f, 0.03f, 0.04f);
    float3 hiCol = mix(base, float3(1.0f, 1.0f, 1.0f), 0.46f);
    float corePip = 1.0f - smoothstep(0.0f, tank ? 0.16f : 0.15f, length(p + float2(0.04f, 0.05f)));
    float3 fillCol = mix(base * 1.04f, hiCol, corePip * (tank ? 0.42f : 0.34f));

    float4 acc = float4(0.0f);
    if (outlineFade > 0.001f) {
        acc = over(acc, outlineCol, cov(d - outlineW, aa) * outlineFade);
    }
    acc = over(acc, fillCol, cov(d, aa));
    return acc;
}

// Close/mid-range top-down armored tank in local frame (+x forward, +y starboard).
inline float4 tankUnit(float2 lp, float2 lpSh, float light, float3 base, float lpx, float fine) {
    float aa = clamp(lpx * 0.55f, 0.004f, 0.045f);
    float outlineW = clamp(lpx * 0.55f, 0.011f, 0.024f);

    float3 outlineCol = base * 0.14f + float3(0.02f, 0.03f, 0.04f);
    float3 trackCol   = mix(float3(0.14f, 0.17f, 0.21f), base * 0.24f, 0.16f);
    float3 hullDark   = base * 0.56f + float3(0.03f, 0.04f, 0.05f);
    float3 hullMid    = mix(base, float3(0.90f, 0.94f, 0.97f), 0.06f) * 0.92f;
    float3 turretCol  = mix(base, float3(1.0f, 1.0f, 1.0f), 0.22f);
    float3 hiCol      = mix(base, float3(1.0f, 1.0f, 1.0f), 0.50f);
    float3 barrelCol  = mix(float3(0.24f, 0.28f, 0.33f), base * 0.35f, 0.22f);
    float3 steelHi    = mix(float3(0.74f, 0.80f, 0.86f), hiCol, 0.25f);

    float4 acc = float4(0.0f);

    // 1. Ground contact shadow.
    float dShHull = sdRoundBox(lpSh - float2(-0.015f, 0.0f), float2(0.265f, 0.232f), 0.032f);
    float dShGun  = sdCapsule(lpSh, float2(0.10f, 0.0f), float2(0.352f, 0.0f), 0.024f);
    float dSh = min(dShHull, dShGun);
    float shA = (1.0f - smoothstep(-0.012f, 0.034f + 1.4f * lpx, dSh)) * 0.42f;
    acc = over(acc, float3(0.01f, 0.02f, 0.03f), shA);

    // 2. Twin armored tracks (mirrored across centerline).
    float2 tp = float2(lp.x + 0.015f, abs(lp.y) - 0.175f);
    float dTracks = sdRoundBox(tp, float2(0.265f, 0.056f), 0.022f);
    acc = over(acc, outlineCol, cov(dTracks - outlineW, aa));

    float3 tCol = trackCol * (0.94f + 0.24f * light);
    if (fine > 0.001f) {
        float cleat = smoothstep(0.28f, 0.56f, abs(fract(lp.x * 17.0f) - 0.5f) * 2.0f);
        float outerEdge = smoothstep(0.024f, 0.044f, abs(tp.y));
        tCol *= mix(1.0f, 0.78f + 0.34f * cleat + 0.12f * outerEdge, fine);
    }
    acc = over(acc, tCol, cov(dTracks, aa));

    // 3. Chamfered main armored hull.
    float2 hpLoc = lp - float2(-0.015f, 0.0f);
    float dHull = sdRoundBox(hpLoc, float2(0.245f, 0.155f), 0.026f);
    float frontCut = (lp.x * 0.72f + abs(lp.y) * 0.69f) - 0.240f;
    dHull = max(dHull, frontCut);
    acc = over(acc, outlineCol, cov(dHull - outlineW, aa));

    float glacis = smoothstep(0.08f, 0.20f, lp.x);
    float sideBevel = smoothstep(0.115f, 0.150f, abs(lp.y));
    float3 hCol = mix(hullMid, hiCol, glacis * 0.38f);
    hCol = mix(hCol, hullDark, sideBevel * 0.45f);
    hCol *= (0.95f + 0.28f * light);

    float stripe = cov(abs(lp.x - 0.155f) - 0.015f, aa) * cov(abs(lp.y) - 0.086f, aa);
    hCol = mix(hCol, hiCol * 1.06f, stripe * 0.52f);

    if (fine > 0.001f) {
        float dDeck = sdRoundBox(lp - float2(-0.185f, 0.0f), float2(0.048f, 0.104f), 0.012f);
        float deckA = cov(dDeck, aa) * fine;
        float vent = smoothstep(0.32f, 0.58f, abs(fract(lp.x * 34.0f) - 0.5f) * 2.0f);
        float splitBar = 1.0f - cov(abs(lp.y) - 0.012f, aa);
        float3 deckCol = mix(outlineCol * 1.15f, hullDark * 0.85f, vent);
        hCol = mix(hCol, deckCol, deckA * (0.42f + 0.45f * splitBar));
    }
    float hullCov = cov(dHull, aa);
    acc = over(acc, hCol, hullCov);

    // 4. Turret cast shadow onto hull.
    float2 tpTurSh = lpSh - float2(-0.025f, 0.0f);
    float dTurSh = sdRoundBox(tpTurSh, float2(0.138f, 0.116f), 0.030f);
    float turShA = (1.0f - smoothstep(-0.010f, 0.028f + lpx, dTurSh)) * hullCov * 0.34f;
    acc = over(acc, float3(0.01f, 0.02f, 0.03f), turShA);

    // 5. Main cannon barrel with bore evacuator and muzzle collar.
    float barrelR = max(0.020f, 0.55f * lpx);
    float dBarrel = sdCapsule(lp, float2(0.105f, 0.0f), float2(0.352f, 0.0f), barrelR);
    float dBore   = sdRoundBox(lp - float2(0.225f, 0.0f), float2(0.026f, barrelR + fine * 0.010f), 0.008f);
    float dMuzzle = sdRoundBox(lp - float2(0.342f, 0.0f), float2(0.017f, barrelR + fine * 0.008f), 0.006f);
    float dGun = min(dBarrel, min(dBore, dMuzzle));

    acc = over(acc, outlineCol, cov(dGun - outlineW * 0.85f, aa));
    float cyl = 1.0f - saturate(abs(lp.y + 0.006f) / max(barrelR + 0.010f, 1e-4f));
    float3 gCol = mix(barrelCol, steelHi, cyl * 0.58f);
    if (fine > 0.001f) {
        float muzzleEnd = smoothstep(0.344f, 0.360f, lp.x) * cov(dMuzzle, aa) * fine;
        gCol = mix(gCol, outlineCol * 1.25f, muzzleEnd * 0.40f);
    }
    acc = over(acc, gCol, cov(dGun, aa));

    // 6. Gun mantlet.
    float dMantlet = sdRoundBox(lp - float2(0.112f, 0.0f), float2(0.026f, 0.044f), 0.010f);
    acc = over(acc, outlineCol, cov(dMantlet - outlineW * 0.70f, aa));
    acc = over(acc, mix(barrelCol, turretCol, 0.35f) * (0.95f + 0.24f * light), cov(dMantlet, aa));

    // 7. Angular armored turret with roof bevel and commander cupola.
    float2 tpTur = lp - float2(-0.025f, 0.0f);
    float dTurret = sdRoundBox(tpTur, float2(0.138f, 0.116f), 0.030f);
    float cheek = (tpTur.x * 0.62f + abs(tpTur.y) * 0.78f) - 0.140f;
    dTurret = max(dTurret, cheek);
    acc = over(acc, outlineCol, cov(dTurret - outlineW, aa));

    float topPlate = cov(dTurret + 0.026f, aa * 1.4f);
    float3 turCol = mix(hullMid * 0.90f, turretCol, topPlate);
    turCol = mix(turCol, hiCol, topPlate * clamp(0.26f + light * 0.72f, 0.0f, 0.65f));
    if (fine > 0.001f) {
        float dHatch = length(lp - float2(-0.058f, -0.042f)) - 0.036f;
        float hatchRing = cov(abs(dHatch) - 0.007f, aa) * fine;
        float hatchFill = cov(dHatch, aa) * fine;
        turCol = mix(turCol, hullDark * 0.95f, hatchFill * 0.45f);
        turCol = mix(turCol, outlineCol, hatchRing * 0.75f);
        float hatchHi = cov(length(lp - float2(-0.064f, -0.048f)) - 0.014f, aa) * fine;
        turCol = mix(turCol, hiCol, hatchHi * 0.55f);

        float dPort = sdRoundBox(lp - float2(-0.068f, 0.048f), float2(0.020f, 0.018f), 0.006f);
        turCol = mix(turCol, outlineCol * 1.25f, cov(dPort, aa) * fine * 0.70f);
    }
    acc = over(acc, turCol, cov(dTurret, aa));
    return acc;
}

// Close/mid-range top-down infantry soldier with rifle in local frame (+x forward, +y starboard).
inline float4 infantryUnit(
    float2 lp,
    float2 lpSh,
    float2 p,
    float ca,
    float sa,
    float light,
    float3 base,
    float lpx,
    float fine
) {
    float aa = clamp(lpx * 0.55f, 0.004f, 0.045f);
    float outlineW = clamp(lpx * 0.55f, 0.011f, 0.024f);

    float3 outlineCol = base * 0.14f + float3(0.02f, 0.03f, 0.04f);
    float3 gearDark   = mix(float3(0.14f, 0.17f, 0.21f), base * 0.22f, 0.18f);
    float3 vestDark   = base * 0.54f + float3(0.03f, 0.04f, 0.05f);
    float3 vestMid    = mix(base, float3(0.92f, 0.96f, 0.99f), 0.08f) * 0.96f;
    float3 helmCol    = mix(base, float3(1.0f, 1.0f, 1.0f), 0.24f);
    float3 hiCol      = mix(base, float3(1.0f, 1.0f, 1.0f), 0.55f);
    float3 rifleCol   = float3(0.20f, 0.23f, 0.28f);
    float3 rifleHi    = float3(0.68f, 0.74f, 0.80f);

    float4 acc = float4(0.0f);

    // 1. Ground contact shadow.
    float dShBody = sdCapsule(lpSh, float2(-0.045f, -0.135f), float2(-0.045f, 0.135f), 0.092f);
    float dShGun  = sdCapsule(lpSh, float2(0.02f, 0.10f), float2(0.345f, 0.045f), 0.022f);
    float dSh = min(dShBody, dShGun);
    float shA = (1.0f - smoothstep(-0.015f, 0.040f + 1.5f * lpx, dSh)) * 0.38f;
    acc = over(acc, float3(0.01f, 0.02f, 0.03f), shA);

    // 2. Tactical backpack behind shoulders.
    float dPack = sdRoundBox(lp - float2(-0.145f, 0.0f), float2(0.048f, 0.092f), 0.022f);
    acc = over(acc, outlineCol, cov(dPack - outlineW * 0.85f, aa));
    float3 packCol = gearDark * (0.95f + 0.26f * light);
    if (fine > 0.001f) {
        float strap = cov(abs(abs(lp.y) - 0.048f) - 0.010f, aa) * fine;
        packCol = mix(packCol, vestDark, strap * 0.55f);
    }
    acc = over(acc, packCol, cov(dPack, aa));

    // 3. Shoulders, armored vest, and asymmetric firing arms.
    float dShoulders = sdCapsule(lp, float2(-0.045f, -0.140f), float2(-0.045f, 0.140f), 0.086f);
    float dArmR = sdCapsule(lp, float2(-0.035f,  0.148f), float2(0.095f, 0.112f), 0.043f);
    float dArmL = sdCapsule(lp, float2(-0.030f, -0.142f), float2(0.142f, 0.062f), 0.041f);
    float dTorso = min(dShoulders, min(dArmR, dArmL));
    acc = over(acc, outlineCol, cov(dTorso - outlineW, aa));

    float padMask = smoothstep(0.085f, 0.145f, abs(lp.y)) * (1.0f - smoothstep(0.03f, 0.09f, lp.x));
    float gloveMask = smoothstep(0.075f, 0.105f, lp.x);
    float3 bodyCol = mix(vestMid, hiCol, padMask * 0.30f);
    bodyCol = mix(bodyCol, gearDark * 1.15f, gloveMask * 0.72f);
    bodyCol *= (0.94f + 0.30f * light);
    if (fine > 0.001f) {
        float seam = cov(abs(dShoulders + 0.012f) - 0.007f, aa) * smoothstep(-0.02f, 0.04f, lp.x) * fine;
        bodyCol = mix(bodyCol, vestDark, seam * 0.55f);
    }
    float torsoCov = cov(dTorso, aa);
    acc = over(acc, bodyCol, torsoCov);

    // 4. Carbine / rifle oriented slightly across sightline.
    float rRec = max(0.025f, 0.55f * lpx);
    float rBar = max(0.015f, 0.42f * lpx);
    float dRec = sdCapsule(lp, float2(0.012f, 0.112f), float2(0.210f, 0.072f), rRec);
    float dBar = sdCapsule(lp, float2(0.195f, 0.075f), float2(0.352f, 0.044f), rBar);
    float dRifle = min(dRec, dBar);
    acc = over(acc, outlineCol, cov(dRifle - outlineW * 0.85f, aa));

    float barrelPart = smoothstep(0.195f, 0.225f, lp.x);
    // Unit normal perpendicular to rifle axis (0.340, -0.068).
    float2 rPerp = float2(0.1961161f, 0.9805807f);
    float rOff = dot(lp - float2(0.012f, 0.112f), rPerp);
    float rHighlight = 1.0f - smoothstep(0.0f, rRec * 0.85f, abs(rOff + 0.007f));
    float3 wCol = mix(rifleCol, rifleCol * 1.25f, barrelPart);
    wCol = mix(wCol, rifleHi, rHighlight * 0.48f);
    if (fine > 0.001f) {
        float muzzleTip = smoothstep(0.320f, 0.352f, lp.x) * fine;
        wCol = mix(wCol, rifleHi * 1.08f, muzzleTip * 0.55f);
    }
    acc = over(acc, wCol, cov(dRifle, aa));

    // 5. Head / tactical helmet with cast neck shadow and front visor.
    float2 hc = float2(0.008f, -0.004f);
    float dHeadSh = length((lpSh - hc) * float2(0.94f, 1.04f)) - 0.100f;
    float headShA = (1.0f - smoothstep(-0.010f, 0.032f + lpx, dHeadSh)) * torsoCov * 0.36f;
    acc = over(acc, float3(0.01f, 0.02f, 0.03f), headShA);

    float2 hpHead = (lp - hc) * float2(0.94f, 1.04f);
    float rHeadRaw = length(hpHead);
    float dHead = rHeadRaw - 0.100f;
    acc = over(acc, outlineCol, cov(dHead - outlineW, aa));

    float rHead = min(rHeadRaw / 0.100f, 1.0f);
    float dome = sqrt(max(0.0f, 1.0f - rHead * rHead));
    float2 hcScreen = float2(hc.x * ca - hc.y * sa, hc.x * sa + hc.y * ca);
    float2 hScreen = (p - hcScreen) / 0.100f;
    float ndl = saturate(dot(float3(hScreen, dome), float3(-0.519f, -0.619f, 0.589f)));

    float3 hCol = mix(vestDark, helmCol, 0.35f + 0.65f * dome);
    hCol = mix(hCol, hiCol, ndl * ndl * 0.62f);

    float dVisor = sdRoundBox(lp - float2(0.088f, -0.004f), float2(0.024f, 0.054f), 0.012f);
    float visorA = cov(dVisor, aa) * smoothstep(0.055f, 0.078f, lp.x);
    float visorGlint = (1.0f - smoothstep(-0.030f, 0.012f, lp.y)) * 0.38f * fine;
    float3 visorCol = mix(float3(0.05f, 0.08f, 0.11f), float3(0.55f, 0.78f, 0.90f), visorGlint);
    hCol = mix(hCol, visorCol, visorA * 0.92f);

    if (fine > 0.001f) {
        float crest = cov(abs(lp.y + 0.004f) - 0.018f, aa)
                    * (1.0f - visorA)
                    * smoothstep(-0.075f, 0.055f, lp.x)
                    * fine;
        hCol = mix(hCol, hiCol, crest * 0.32f);
    }
    acc = over(acc, hCol, cov(dHead, aa));
    return acc;
}

} // namespace pg_detail

// Procedural LOD top-down tactical unit fragment.
// uv: point_coord (0..1 top-left); angle: radians (0 right, + down);
// sizePx: rasterized point diameter in pixels; tint: faction RGBA; hp: 0..1;
// tank: true=tank, false=infantry; selected: crisp outer ring; bars: top unrotated HP bar.
inline float4 pgUnit(
    float2 uv,
    float angle,
    float sizePx,
    float4 tint,
    float hp,
    bool tank,
    bool selected,
    bool bars
) {
    float baseAlpha = saturate(tint.a);
    if (baseAlpha < 0.008f) {
        discard_fragment();
        return float4(0.0f);
    }

    float sPx = max(sizePx, 1.0f);
    float px = 1.0f / sPx;

    // Unrotated top health bar occupies an isolated top band when enabled.
    float2 center = float2(0.5f, 0.5f);
    float bodyScale = 1.0f;
    if (bars) {
        float barY0 = 0.018f;
        float barH = clamp(max(0.100f, 1.9f * px), 0.100f, 0.132f);
        float barSplit = barY0 + barH + min(px * 0.60f, 0.014f);
        if (uv.y < barSplit) {
            float4 barAcc = pg_detail::healthBar(uv, hp, px, barY0, barH);
            float outA = saturate(barAcc.a * baseAlpha);
            if (outA < 0.008f || barAcc.a < 0.008f) {
                discard_fragment();
                return float4(0.0f);
            }
            return float4(saturate(barAcc.rgb / barAcc.a), outA);
        }
        center = float2(0.5f, 0.578f);
        bodyScale = 0.84f;
    }

    float2 p = (uv - center) / bodyScale;
    float r2 = dot(p, p);
    float maxR = (selected || sPx < 4.5f) ? 0.50f : 0.45f;
    if (r2 > maxR * maxR) {
        discard_fragment();
        return float4(0.0f);
    }

    float r = sqrt(r2);
    float lpx = px / bodyScale;
    float4 acc = selected ? pg_detail::selectionRing(p, r, lpx, sPx) : float4(0.0f);

    float detail = smoothstep(8.5f, 17.5f, sPx);
    float4 unitAcc;
    if (detail <= 0.0001f) {
        // Ultra-fast far-LOD path: zero trig, zero complex SDFs.
        unitAcc = pg_detail::farUnit(p, r, tint.rgb, tank, selected, lpx, sPx);
    } else {
        float ca = cos(angle);
        float sa = sin(angle);
        float2 lp = float2(p.x * ca + p.y * sa, -p.x * sa + p.y * ca);
        float2 pSh = p - float2(0.026f, 0.032f);
        float2 lpSh = float2(pSh.x * ca + pSh.y * sa, -pSh.x * sa + pSh.y * ca);
        float light = clamp(dot(p, float2(-1.45f, -1.75f)), -0.35f, 0.35f);
        float fine = smoothstep(22.0f, 36.0f, sPx);

        float4 detAcc = tank
            ? pg_detail::tankUnit(lp, lpSh, light, tint.rgb, lpx, fine)
            : pg_detail::infantryUnit(lp, lpSh, p, ca, sa, light, tint.rgb, lpx, fine);

        if (detail < 0.9999f) {
            float4 farAcc = pg_detail::farUnit(p, r, tint.rgb, tank, selected, lpx, sPx);
            unitAcc = mix(farAcc, detAcc, detail);
        } else {
            unitAcc = detAcc;
        }
    }

    acc = pg_detail::overPremul(acc, unitAcc);
    if (acc.a < 0.008f) {
        discard_fragment();
        return float4(0.0f);
    }
    float outA = saturate(acc.a * baseAlpha);
    if (outA < 0.008f) {
        discard_fragment();
        return float4(0.0f);
    }
    return float4(saturate(acc.rgb / acc.a), outA);
}

// Non-combat top-down emergency responder badge for Evacuation.
// Rounded helmet/vest with bright white/mint rescue cross, directional visor arrow,
// crisp selection ring, and fast far-LOD fallback (zero weapons or combat parts).
inline float4 pgRescuer(
    float2 uv,
    float angle,
    float sizePx,
    float4 tint,
    bool selected
) {
    float baseAlpha = saturate(tint.a);
    if (baseAlpha < 0.008f) {
        discard_fragment();
        return float4(0.0f);
    }

    float sPx = max(sizePx, 1.0f);
    float px = 1.0f / sPx;
    float2 p = uv - float2(0.5f, 0.5f);
    float r2 = dot(p, p);
    float maxR = (selected || sPx < 4.5f) ? 0.50f : 0.46f;
    if (r2 > maxR * maxR) {
        discard_fragment();
        return float4(0.0f);
    }

    float r = sqrt(r2);
    float aa = clamp(px * 0.55f, 0.005f, 0.14f);
    float4 acc = selected ? pg_detail::selectionRing(p, r, px, sPx) : float4(0.0f);

    float3 base = tint.rgb;
    float3 outlineCol = base * 0.14f + float3(0.02f, 0.04f, 0.05f);
    float3 crossCol = float3(0.95f, 1.0f, 0.98f);
    float detail = smoothstep(8.5f, 17.0f, sPx);

    float4 badgeAcc = float4(0.0f);
    if (detail < 0.9999f) {
        // Fast far-LOD emergency badge: rounded responder disc with crisp white/mint rescue cross.
        float rad = 0.305f + (1.0f - smoothstep(3.0f, 6.0f, sPx)) * (selected ? 0.015f : 0.065f);
        float dDisc = r - rad;
        float outFade = smoothstep(3.5f, 6.5f, sPx);
        float outW = clamp(px * 0.55f, 0.016f, 0.055f) * outFade;
        if (outFade > 0.001f) {
            badgeAcc = pg_detail::over(badgeAcc, outlineCol, pg_detail::cov(dDisc - outW, aa) * outFade);
        }
        float hi = 1.0f - smoothstep(0.0f, rad * 0.95f, length(p + float2(0.05f, 0.06f)));
        float3 discCol = mix(base * 0.88f, mix(base, crossCol, 0.35f), hi * 0.45f);
        float crossVis = smoothstep(5.5f, 10.5f, sPx);
        if (crossVis > 0.001f) {
            float dCh = pg_detail::sdRoundBox(p, float2(0.145f, 0.048f), 0.012f);
            float dCv = pg_detail::sdRoundBox(p, float2(0.048f, 0.145f), 0.012f);
            discCol = mix(discCol, crossCol, pg_detail::cov(min(dCh, dCv), aa) * crossVis);
        }
        badgeAcc = pg_detail::over(badgeAcc, discCol, pg_detail::cov(dDisc, aa));
    }

    if (detail > 0.0001f) {
        float ca = cos(angle);
        float sa = sin(angle);
        float2 lp = float2(p.x * ca + p.y * sa, -p.x * sa + p.y * ca);
        float2 pSh = p - float2(0.025f, 0.030f);
        float2 lpSh = float2(pSh.x * ca + pSh.y * sa, -pSh.x * sa + pSh.y * ca);
        float light = clamp(dot(p, float2(-1.45f, -1.75f)), -0.35f, 0.35f);
        float fine = smoothstep(19.0f, 32.0f, sPx);
        float outlineW = clamp(px * 0.55f, 0.011f, 0.024f);

        float3 vestDark = base * 0.48f + float3(0.02f, 0.05f, 0.06f);
        float3 vestMid = mix(base, float3(0.92f, 1.0f, 0.98f), 0.08f) * 0.96f;
        float3 vestStripe = float3(0.84f, 1.0f, 0.64f);
        float3 helmDark = mix(vestDark, float3(0.07f, 0.24f, 0.28f), 0.45f);
        float3 helmTop = mix(base, float3(0.92f, 1.0f, 0.98f), 0.24f);

        float4 detAcc = float4(0.0f);

        // 1. Soft ground contact shadow.
        float dShBody = pg_detail::sdCapsule(lpSh, float2(-0.040f, -0.145f), float2(-0.040f, 0.145f), 0.098f);
        float shA = (1.0f - smoothstep(-0.014f, 0.038f + 1.4f * px, dShBody)) * 0.38f;
        detAcc = pg_detail::over(detAcc, float3(0.01f, 0.02f, 0.03f), shA);

        // 2. Compact rescue medical / gear pack on back.
        float dPack = pg_detail::sdRoundBox(lp - float2(-0.150f, 0.0f), float2(0.048f, 0.098f), 0.022f);
        detAcc = pg_detail::over(detAcc, outlineCol, pg_detail::cov(dPack - outlineW * 0.85f, aa));
        float3 packCol = float3(0.14f, 0.24f, 0.28f) * (0.95f + 0.26f * light);
        if (fine > 0.001f) {
            float strip = pg_detail::cov(abs(lp.x + 0.165f) - 0.012f, aa)
                        * pg_detail::cov(abs(lp.y) - 0.068f, aa) * fine;
            packCol = mix(packCol, vestStripe, strip * 0.80f);
        }
        detAcc = pg_detail::over(detAcc, packCol, pg_detail::cov(dPack, aa));

        // 3. Rounded high-visibility rescue vest & shoulders.
        float dVest = pg_detail::sdCapsule(lp, float2(-0.040f, -0.148f), float2(-0.040f, 0.148f), 0.094f);
        detAcc = pg_detail::over(detAcc, outlineCol, pg_detail::cov(dVest - outlineW, aa));
        float3 vCol = vestMid * (0.95f + 0.28f * light);
        float refBand = pg_detail::cov(abs(abs(lp.y) - 0.118f) - 0.020f, aa)
                      * pg_detail::cov(abs(lp.x + 0.040f) - 0.072f, aa);
        vCol = mix(vCol, vestStripe, refBand * (0.62f + 0.24f * fine));
        float vestCov = pg_detail::cov(dVest, aa);
        detAcc = pg_detail::over(detAcc, vCol, vestCov);

        // 4. Directional forward visor arrow (+x heading indicator).
        float2 ap = float2(lp.x, abs(lp.y));
        float arrowR = clamp(0.50f * px, 0.020f, 0.034f);
        float dArrow = pg_detail::sdCapsule(ap, float2(0.176f, 0.072f), float2(0.258f, 0.0f), arrowR);
        detAcc = pg_detail::over(detAcc, outlineCol, pg_detail::cov(dArrow - outlineW * 0.80f, aa));
        float tipLit = smoothstep(0.175f, 0.258f, lp.x);
        float3 arrowCol = mix(base * 1.10f, crossCol, 0.52f + 0.36f * tipLit);
        detAcc = pg_detail::over(detAcc, arrowCol, pg_detail::cov(dArrow, aa));

        // 5. Rounded emergency rescue helmet with front safety visor & bright white/mint rescue cross.
        float2 hc = float2(0.006f, 0.0f);
        float helmR = 0.130f;
        float dHelmSh = length(lpSh - hc) - helmR;
        float helmShA = (1.0f - smoothstep(-0.010f, 0.032f + px, dHelmSh)) * vestCov * 0.34f;
        detAcc = pg_detail::over(detAcc, float3(0.01f, 0.02f, 0.03f), helmShA);

        float2 hp = lp - hc;
        float rHelmRaw = length(hp);
        float dHelm = rHelmRaw - helmR;
        detAcc = pg_detail::over(detAcc, outlineCol, pg_detail::cov(dHelm - outlineW, aa));

        float rHelm = min(rHelmRaw / helmR, 1.0f);
        float dome = sqrt(max(0.0f, 1.0f - rHelm * rHelm));
        float2 hcScreen = float2(hc.x * ca - hc.y * sa, hc.x * sa + hc.y * ca);
        float2 hScreen = (p - hcScreen) / helmR;
        float ndl = saturate(dot(float3(hScreen, dome), float3(-0.519f, -0.619f, 0.589f)));

        float3 hCol = mix(helmDark, helmTop, 0.36f + 0.64f * dome);
        hCol = mix(hCol, crossCol, ndl * ndl * 0.42f);

        // Front tinted protective visor band.
        float dVisor = pg_detail::sdRoundBox(lp - float2(0.112f, 0.0f), float2(0.028f, 0.068f), 0.014f);
        float visorA = pg_detail::cov(dVisor, aa) * smoothstep(0.078f, 0.100f, lp.x);
        float visorGlint = (1.0f - smoothstep(-0.035f, 0.018f, lp.y)) * 0.45f * fine;
        float3 visorCol = mix(float3(0.04f, 0.10f, 0.14f), float3(0.68f, 0.96f, 0.94f), visorGlint);
        hCol = mix(hCol, visorCol, visorA * 0.92f);

        // Bright white/mint rescue cross centered on helmet crown.
        float2 cp = hp - float2(-0.012f, 0.0f);
        float armW = clamp(0.55f * px, 0.022f, 0.032f);
        float dCrossH = pg_detail::sdRoundBox(cp, float2(0.068f, armW), 0.007f);
        float dCrossV = pg_detail::sdRoundBox(cp, float2(armW, 0.068f), 0.007f);
        float dCross = min(dCrossH, dCrossV);
        float crossMask = pg_detail::cov(dCross, aa) * (1.0f - visorA);
        hCol = mix(hCol, crossCol, crossMask * 0.96f);

        detAcc = pg_detail::over(detAcc, hCol, pg_detail::cov(dHelm, aa));
        badgeAcc = (detail < 0.9999f) ? mix(badgeAcc, detAcc, detail) : detAcc;
    }

    acc = pg_detail::overPremul(acc, badgeAcc);
    if (acc.a < 0.008f) {
        discard_fragment();
        return float4(0.0f);
    }
    float outA = saturate(acc.a * baseAlpha);
    if (outA < 0.008f) {
        discard_fragment();
        return float4(0.0f);
    }
    return float4(saturate(acc.rgb / acc.a), outA);
}

// Procedural projectile and impact effect fragment.
// uv: point_coord (0..1 top-left); angle: radians (0 right, + down);
// kind: 4/5 projectile tracer, 6/7 hit impact; tint: effect RGBA.
inline float4 pgEffect(float2 uv, float angle, uint kind, float4 tint) {
    // Evaluate derivatives unconditionally before any control flow or discard.
    float px = clamp(max(fwidth(uv.x), fwidth(uv.y)), 0.012f, 0.35f);

    float baseAlpha = saturate(tint.a);
    if (baseAlpha < 0.008f) {
        discard_fragment();
        return float4(0.0f);
    }

    float2 p = uv - float2(0.5f, 0.5f);
    float r2 = dot(p, p);
    if (r2 > 0.495f * 0.495f) {
        discard_fragment();
        return float4(0.0f);
    }

    float r = sqrt(r2);
    float edgeFade = 1.0f - smoothstep(0.39f, 0.492f, r);

    // Projectiles (kind 4: team A sleek bolt, kind 5: team B heavy tracer).
    if (kind == 4u || kind == 5u) {
        bool heavy = (kind == 5u);
        float ca = cos(angle);
        float sa = sin(angle);
        float2 lp = float2(p.x * ca + p.y * sa, -p.x * sa + p.y * ca);

        float tailX = heavy ? -0.28f : -0.32f;
        float headX = heavy ?  0.24f :  0.26f;
        float t = clamp((lp.x - tailX) / (headX - tailX), 0.0f, 1.0f);
        float bodyW = (heavy ? 0.105f : 0.088f) * (0.28f + 0.72f * sqrt(t));
        float minW = clamp(px * 0.42f, 0.015f, 0.11f);
        float effW = max(bodyW, minW);

        float cx = clamp(lp.x, tailX, headX);
        float dBolt = length(float2(lp.x - cx, lp.y)) - effW;
        float aa = clamp(px * 0.58f, 0.010f, 0.16f);
        float boltCore = pg_detail::cov(dBolt, aa);

        float tipR = max(heavy ? 0.075f : 0.060f, minW * 0.90f);
        float tipGlow = 1.0f - smoothstep(0.0f, tipR + aa * 1.4f, length(lp - float2(headX - 0.03f, 0.0f)));

        float2 gp = float2((lp.x + 0.04f) * (heavy ? 1.55f : 1.45f), lp.y * (heavy ? 2.6f : 3.1f));
        float halo = exp(-dot(gp, gp) * 3.8f) * (0.35f + 0.65f * t) * edgeFade;

        float tailAlpha = smoothstep(0.0f, 0.35f, t);
        float coreA = boltCore * (0.28f + 0.72f * tailAlpha) * edgeFade;
        float alpha = saturate(max(coreA, halo * 0.78f)) * baseAlpha;
        if (alpha < 0.008f) {
            discard_fragment();
            return float4(0.0f);
        }

        float3 hotTarget = heavy ? float3(1.0f, 0.97f, 0.84f) : float3(0.95f, 1.0f, 1.0f);
        float hotMix = clamp(coreA * (0.38f + 0.48f * t) + tipGlow * 0.55f, 0.0f, 0.92f);
        float3 col = mix(tint.rgb, hotTarget, hotMix);
        return float4(saturate(col), alpha);
    }

    // Hit impacts (kind 6: team A precision burst, kind 7: team B heavy blast).
    if (kind == 6u || kind == 7u) {
        bool heavy = (kind == 7u);
        float ca = cos(angle);
        float sa = sin(angle);
        float2 lp = float2(p.x * ca + p.y * sa, -p.x * sa + p.y * ca);

        float a = (r > 1e-4f) ? atan2(lp.y, lp.x) : 0.0f;
        float ringMod;
        float rays;
        float rayLen;
        if (heavy) {
            float c5 = saturate(cos(a * 5.0f) * 0.5f + 0.5f);
            rays = c5 * c5 * c5;
            ringMod = 0.82f + 0.18f * c5;
            rayLen = 0.45f;
        } else {
            float c3 = abs(cos(a * 3.0f));
            rays = c3 * c3;
            rays *= rays;
            ringMod = 0.82f + 0.18f * c3;
            rayLen = 0.42f;
        }

        float dirBias = 0.88f + 0.12f * (lp.x / max(r, 1e-4f));
        float spikeMask = rays * dirBias
                        * (1.0f - smoothstep(0.04f, rayLen, r))
                        * smoothstep(0.01f, 0.07f, r)
                        * edgeFade;

        float ringR = heavy ? 0.315f : 0.345f;
        float ringW = clamp(max(heavy ? 0.044f : 0.036f, px * 0.85f), 0.036f, 0.11f);
        float aa = clamp(px * 0.58f, 0.010f, 0.14f);
        float dRing = abs(r - ringR) - ringW * 0.5f;
        float ringA = pg_detail::cov(dRing, aa) * ringMod * edgeFade;

        float core = exp(-r2 * (heavy ? 32.0f : 44.0f));
        float bloom = exp(-r2 * (heavy ? 10.5f : 13.5f)) * (heavy ? 0.48f : 0.36f) * edgeFade;

        float alpha = saturate(max(max(ringA * 0.92f, core), max(spikeMask * 0.88f, bloom))) * baseAlpha;
        if (alpha < 0.008f) {
            discard_fragment();
            return float4(0.0f);
        }

        float3 hotTarget = heavy ? float3(1.0f, 0.96f, 0.82f) : float3(0.95f, 1.0f, 1.0f);
        float3 ringTint  = heavy
            ? mix(tint.rgb, float3(1.0f, 0.62f, 0.22f), 0.18f)
            : mix(tint.rgb, float3(0.92f, 1.0f, 1.0f), 0.20f);
        float heat = clamp(core * 0.90f + spikeMask * 0.42f + ringA * 0.28f, 0.0f, 0.95f);
        float3 baseCol = mix(tint.rgb, ringTint, ringA * 0.70f);
        float3 col = mix(baseCol, hotTarget, heat);
        return float4(saturate(col), alpha);
    }

    // Defensive fallback for unknown effect kinds.
    float aa = clamp(px * 0.58f, 0.010f, 0.16f);
    float spark = pg_detail::cov(r - 0.24f, aa) * edgeFade;
    float alpha = saturate(max(spark, exp(-r2 * 18.0f) * 0.65f * edgeFade)) * baseAlpha;
    if (alpha < 0.008f) {
        discard_fragment();
        return float4(0.0f);
    }
    return float4(saturate(mix(tint.rgb, float3(1.0f), spark * 0.45f)), alpha);
}

#endif // SIMIVO_PLAYGROUND_UNITS_H
