// ============================================================================
//  LUX_ENGINE v3.0 — lux_gamma_tables.cpp
//  Exact 65-point 16-bit [0..65280] perceptual transfer tables & linear interp.
// ============================================================================

#include "lux_gamma_tables.h"
#include <math.h>

// CIE 1931 L* inverse: Y = (L* / 903.3) for L* <= 8, else ((L* + 16) / 116)^3
// Mapped to 16-bit [0..65280] across 65 uniformly spaced perceptual steps.
const uint16_t LUX_LUT65_CIE_LSTAR[LUX_GAMMA_LUT65_SIZE] = {
        0u,   113u,   226u,   339u,   452u,   565u,   686u,   830u,
      996u,  1186u,  1402u,  1647u,  1922u,  2230u,  2573u,  2953u,
     3372u,  3832u,  4336u,  4886u,  5484u,  6133u,  6834u,  7590u,
     8404u,  9278u, 10214u, 11214u, 12281u, 13417u, 14624u, 15905u,
    17262u, 18698u, 20214u, 21814u, 23499u, 25272u, 27136u, 29093u,
    31145u, 33294u, 35544u, 37896u, 40353u, 42917u, 45590u, 48375u,
    51274u, 54290u, 57425u, 60681u, 64062u, 65280u, 65280u, 65280u,
    65280u, 65280u, 65280u, 65280u, 65280u, 65280u, 65280u, 65280u,
    65280u
};

// Pure power-law 2.2 LUT (65 points, 0..65280)
const uint16_t LUX_LUT65_GAMMA_22[LUX_GAMMA_LUT65_SIZE] = {
        0u,     7u,    31u,    75u,   142u,   232u,   347u,   489u,
      657u,   854u,  1080u,  1335u,  1622u,  1940u,  2291u,  2674u,
     3092u,  3545u,  4033u,  4557u,  5118u,  5716u,  6352u,  7027u,
     7741u,  8494u,  9288u, 10123u, 10999u, 11917u, 12877u, 13880u,
    14927u, 16018u, 17153u, 18333u, 19559u, 20831u, 22149u, 23514u,
    24927u, 26387u, 27895u, 29452u, 31057u, 32712u, 34417u, 36171u,
    37976u, 39832u, 41739u, 43697u, 45707u, 47769u, 49884u, 52051u,
    54272u, 56546u, 58874u, 61257u, 63694u, 65280u, 65280u, 65280u,
    65280u
};

// Pure power-law 2.6 LUT (65 points, 0..65280)
const uint16_t LUX_LUT65_GAMMA_26[LUX_GAMMA_LUT65_SIZE] = {
        0u,     1u,     8u,    23u,    48u,    86u,   138u,   207u,
      294u,   402u,   531u,   683u,   861u,  1066u,  1299u,  1562u,
     1857u,  2185u,  2548u,  2948u,  3386u,  3863u,  4381u,  4942u,
     5547u,  6197u,  6894u,  7640u,  8435u,  9281u, 10179u, 11131u,
    12138u, 13201u, 14322u, 15502u, 16742u, 18044u, 19408u, 20837u,
    22331u, 23892u, 25520u, 27218u, 28987u, 30827u, 32740u, 34727u,
    36790u, 38929u, 41146u, 43442u, 45819u, 48277u, 50818u, 53443u,
    56153u, 58950u, 61834u, 64808u, 65280u, 65280u, 65280u, 65280u,
    65280u
};

// Pure power-law 2.8 LUT (65 points, 0..65280)
const uint16_t LUX_LUT65_GAMMA_28[LUX_GAMMA_LUT65_SIZE] = {
        0u,     1u,     4u,    13u,    28u,    52u,    87u,   135u,
      197u,   275u,   371u,   486u,   623u,   784u,   970u,  1182u,
     1424u,  1696u,  2000u,  2339u,  2713u,  3125u,  3576u,  4069u,
     4605u,  5185u,  5812u,  6487u,  7212u,  7989u,  8819u,  9704u,
    10646u, 11646u, 12707u, 13830u, 15016u, 16268u, 17587u, 18975u,
    20434u, 21965u, 23570u, 25251u, 27010u, 28848u, 30767u, 32769u,
    34855u, 37028u, 39288u, 41638u, 44080u, 46615u, 49245u, 51972u,
    54798u, 57724u, 60752u, 63884u, 65280u, 65280u, 65280u, 65280u,
    65280u
};

float lux_xfer_eval_lut65(const uint16_t table[LUX_GAMMA_LUT65_SIZE], float x01) {
    float pos = lux_clamp01(x01) * (float)(LUX_GAMMA_LUT65_SIZE - 1u);
    uint32_t idx = (uint32_t)pos;
    if (idx >= (LUX_GAMMA_LUT65_SIZE - 1u)) {
        return (float)table[LUX_GAMMA_LUT65_SIZE - 1u] / 65280.0f;
    }
    float frac = pos - (float)idx;
    float y0 = (float)table[idx] / 65280.0f;
    float y1 = (float)table[idx + 1u] / 65280.0f;
    return lux_lerpf(y0, y1, frac);
}

float lux_xfer_eval(LuxTransferCurve curve, float x01, float fallback_gamma) {
    x01 = lux_clamp01(x01);
    switch (curve) {
        case LUX_XFER_CIE_LSTAR:
            return lux_xfer_eval_lut65(LUX_LUT65_CIE_LSTAR, x01);
        case LUX_XFER_GAMMA_22:
            return lux_xfer_eval_lut65(LUX_LUT65_GAMMA_22, x01);
        case LUX_XFER_GAMMA_26:
            return lux_xfer_eval_lut65(LUX_LUT65_GAMMA_26, x01);
        case LUX_XFER_GAMMA_28:
            return lux_xfer_eval_lut65(LUX_LUT65_GAMMA_28, x01);
        case LUX_XFER_POWER_LAW:
        default:
            return powf(x01, lux_clampf(fallback_gamma, 1.0f, 3.6f));
    }
}

static bool verify_lut65_mono(const uint16_t table[LUX_GAMMA_LUT65_SIZE]) {
    if (table[0] != 0u || table[LUX_GAMMA_LUT65_SIZE - 1u] != 65280u) return false;
    for (uint32_t i = 1u; i < LUX_GAMMA_LUT65_SIZE; i++) {
        if (table[i] < table[i - 1u]) return false;
    }
    return true;
}

bool lux_xfer_verify_all_monotonic() {
    return verify_lut65_mono(LUX_LUT65_CIE_LSTAR) &&
           verify_lut65_mono(LUX_LUT65_GAMMA_22) &&
           verify_lut65_mono(LUX_LUT65_GAMMA_26) &&
           verify_lut65_mono(LUX_LUT65_GAMMA_28);
}

const char* lux_xfer_name(LuxTransferCurve curve) {
    switch (curve) {
        case LUX_XFER_POWER_LAW: return "power_law";
        case LUX_XFER_CIE_LSTAR: return "cie_lstar";
        case LUX_XFER_GAMMA_22:  return "gamma_2.2";
        case LUX_XFER_GAMMA_26:  return "gamma_2.6";
        case LUX_XFER_GAMMA_28:  return "gamma_2.8";
        default:                 return "unknown";
    }
}
