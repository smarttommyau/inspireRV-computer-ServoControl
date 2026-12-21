/**
 * @file neuron.h
 * @brief Embedded (CH32V003) version of the calculations in the neuron.py prototype.
 *
 * Neuron pre-activation:   z = w1*x1 + w2*x2 + b      (x1, x2 in {0, 1})
 *
 * NUMBER FORMAT (no floating point, the CH32V003 has no FPU)
 *   Every real value is stored as an integer in thousandths ("milli" units):
 *       1.000 -> 1000       0.350 -> 350       -0.5 -> -500
 *   Weights and bias are limited to -1000..1000 (same range as the sliders).
 *   Angles are stored in hundredths of a degree: 45.00 deg -> 4500.
 *   Only <stdint.h> is needed; no libm.
 *   From Aden's https://github.com/aiden-llama/InspireLab.RV-Emulator
 */

#ifndef NEURON_H
#define NEURON_H

#include <stdint.h>

/* ========================================================================== */
/* Constants and types                                                        */
/* ========================================================================== */

#define NEURON_ONE 1000          /* the value 1.0 in milli units               */
#define NEURON_MIN (-NEURON_ONE) /* lowest allowed w1 / w2 / b                 */
#define NEURON_MAX (NEURON_ONE)  /* highest allowed w1 / w2 / b                */

#define NEURON_MAX_POLY 5

typedef enum { NEURON_RED = 0, NEURON_GREEN = 1 } NeuronColor;

typedef struct {
    int16_t x;
    int16_t y;
    int16_t z;
} NeuronVertex;

typedef struct {
    NeuronVertex v[NEURON_MAX_POLY];
    uint8_t count;
} NeuronPolygon;

/* ========================================================================== */
/* INPUTS  (write these, then call neuron_update())                           */
/* ========================================================================== */

static int16_t neuron_in_w1 = 0; /* weight 1, -1000..1000 (milli)             */
static int16_t neuron_in_w2 = 0; /* weight 2, -1000..1000 (milli)             */
static int16_t neuron_in_b = 0;  /* bias,     -1000..1000 (milli)             */
static uint8_t neuron_in_x1 = 0; /* w1 input: 0 = OFF, anything else = ON     */
static uint8_t neuron_in_x2 = 0; /* w2 input: 0 = OFF, anything else = ON     */

/* ========================================================================== */
/* OUTPUTS  (filled in by neuron_update())                                    */
/* ========================================================================== */

static int16_t neuron_out_w1 = 0;
static int16_t neuron_out_w2 = 0;
static int16_t neuron_out_b = 0;
static uint8_t neuron_out_x1 = 0;
static uint8_t neuron_out_x2 = 0;

static int16_t neuron_out_line_w1_at0 = 0;
static int16_t neuron_out_line_w1_at1 = 0;
static int16_t neuron_out_dot_w1 = 0;
static NeuronColor neuron_out_dot_w1_color = NEURON_GREEN;
static int16_t neuron_out_angle_w1 = 0;

static int16_t neuron_out_line_w2_at0 = 0;
static int16_t neuron_out_line_w2_at1 = 0;
static int16_t neuron_out_dot_w2 = 0;
static NeuronColor neuron_out_dot_w2_color = NEURON_GREEN;
static int16_t neuron_out_angle_w2 = 0;

static int16_t neuron_out_z = 0;
static NeuronColor neuron_out_z_color = NEURON_GREEN;
static int16_t neuron_out_z00 = 0;
static int16_t neuron_out_z10 = 0;
static int16_t neuron_out_z01 = 0;
static int16_t neuron_out_z11 = 0;
static NeuronPolygon neuron_out_plane_above;
static NeuronPolygon neuron_out_plane_below;

/* ========================================================================== */
/* Helper functions                                                           */
/* ========================================================================== */

static inline int16_t neuron_clamp(int32_t v) {
    if (v < NEURON_MIN) return NEURON_MIN;
    if (v > NEURON_MAX) return NEURON_MAX;
    return (int16_t)v;
}

static inline int32_t neuron_div_round(int32_t n, int32_t d) {
    if ((n < 0) != (d < 0)) return (n - d / 2) / d;
    return (n + d / 2) / d;
}

static inline uint8_t neuron_is_active(int16_t value) { return value >= 0; }

static inline NeuronColor neuron_dot_color(int16_t value) {
    return neuron_is_active(value) ? NEURON_GREEN : NEURON_RED;
}

static inline int16_t neuron_line_value(int16_t w, int16_t b, uint8_t x) {
    return (int16_t)((x ? w : 0) + b);
}

static inline int16_t neuron_pre_activation(
    int16_t w1, int16_t w2, int16_t b, uint8_t x1, uint8_t x2) {
    return (int16_t)((x1 ? w1 : 0) + (x2 ? w2 : 0) + b);
}

static const int16_t neuron_atan_table[21] = {
    0, 286, 571, 853, 1131, 1404, 1670,
    1929, 2180, 2423, 2657, 2881, 3096, 3302,
    3499, 3687, 3866, 4036, 4199, 4353, 4500};

static inline int16_t neuron_angle_cdeg(int16_t w) {
    int32_t a = (w < 0) ? -(int32_t)w : (int32_t)w;
    int32_t idx = a / 50;
    int32_t frac = a % 50;
    int32_t result;
    if (idx >= 20) {
        result = neuron_atan_table[20];
    } else {
        int32_t lo = neuron_atan_table[idx];
        int32_t hi = neuron_atan_table[idx + 1];
        result = lo + neuron_div_round((hi - lo) * frac, 50);
    }
    return (int16_t)((w < 0) ? -result : result);
}

static inline void neuron_poly_add(
    NeuronPolygon *poly, int16_t x, int16_t y, int16_t z) {
    if (poly->count < NEURON_MAX_POLY) {
        poly->v[poly->count].x = x;
        poly->v[poly->count].y = y;
        poly->v[poly->count].z = z;
        poly->count++;
    }
}

static inline void neuron_split_plane(
    int16_t w1, int16_t w2, int16_t b, NeuronPolygon *above, NeuronPolygon *below) {
    static const uint8_t cx[4] = {0, 1, 1, 0};
    static const uint8_t cy[4] = {0, 0, 1, 1};

    above->count = 0;
    below->count = 0;

    for (uint8_t i = 0; i < 4; i++) {
        uint8_t j = (uint8_t)((i + 1) & 3);
        uint8_t px = cx[i], py = cy[i];
        uint8_t qx = cx[j], qy = cy[j];
        int16_t fp = neuron_pre_activation(w1, w2, b, px, py);
        int16_t fq = neuron_pre_activation(w1, w2, b, qx, qy);

        if (fp >= 0) neuron_poly_add(above, (int16_t)(px * NEURON_ONE), (int16_t)(py * NEURON_ONE), fp);
        if (fp <= 0) neuron_poly_add(below, (int16_t)(px * NEURON_ONE), (int16_t)(py * NEURON_ONE), fp);

        if ((fp > 0 && fq < 0) || (fp < 0 && fq > 0)) {
            int32_t d = (int32_t)fp - (int32_t)fq;
            int16_t cut_x = (int16_t)(px * NEURON_ONE +
                neuron_div_round((int32_t)fp * ((int32_t)qx - px) * NEURON_ONE, d));
            int16_t cut_y = (int16_t)(py * NEURON_ONE +
                neuron_div_round((int32_t)fp * ((int32_t)qy - py) * NEURON_ONE, d));
            neuron_poly_add(above, cut_x, cut_y, 0);
            neuron_poly_add(below, cut_x, cut_y, 0);
        }
    }
}

static inline void neuron_update(void) {
    int16_t w1 = neuron_clamp(neuron_in_w1);
    int16_t w2 = neuron_clamp(neuron_in_w2);
    int16_t b = neuron_clamp(neuron_in_b);
    uint8_t x1 = neuron_in_x1 ? 1 : 0;
    uint8_t x2 = neuron_in_x2 ? 1 : 0;

    neuron_out_w1 = w1;
    neuron_out_w2 = w2;
    neuron_out_b = b;
    neuron_out_x1 = x1;
    neuron_out_x2 = x2;

    neuron_out_line_w1_at0 = neuron_line_value(w1, b, 0);
    neuron_out_line_w1_at1 = neuron_line_value(w1, b, 1);
    neuron_out_dot_w1 = neuron_line_value(w1, b, x1);
    neuron_out_dot_w1_color = neuron_dot_color(neuron_out_dot_w1);
    neuron_out_angle_w1 = neuron_angle_cdeg(w1);

    neuron_out_line_w2_at0 = neuron_line_value(w2, b, 0);
    neuron_out_line_w2_at1 = neuron_line_value(w2, b, 1);
    neuron_out_dot_w2 = neuron_line_value(w2, b, x2);
    neuron_out_dot_w2_color = neuron_dot_color(neuron_out_dot_w2);
    neuron_out_angle_w2 = neuron_angle_cdeg(w2);

    neuron_out_z00 = neuron_pre_activation(w1, w2, b, 0, 0);
    neuron_out_z10 = neuron_pre_activation(w1, w2, b, 1, 0);
    neuron_out_z01 = neuron_pre_activation(w1, w2, b, 0, 1);
    neuron_out_z11 = neuron_pre_activation(w1, w2, b, 1, 1);

    neuron_out_z = neuron_pre_activation(w1, w2, b, x1, x2);
    neuron_out_z_color = neuron_dot_color(neuron_out_z);

    neuron_split_plane(w1, w2, b, &neuron_out_plane_above, &neuron_out_plane_below);
}

#endif /* NEURON_H */
