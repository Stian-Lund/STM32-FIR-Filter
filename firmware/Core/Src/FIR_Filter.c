#include "FIR_Filter.h"

static inline float biquad_process(Biquad *q, float x) {
    float y = q->b0 * x + q->s1;
    q->s1 = q->b1 * x - q->a1 * y + q->s2;
    q->s2 = q->b2 * x - q->a2 * y;
    return y;
}

float biquad_cascade_process(Biquad *sections, int num_sections, float x, float gain) {
    float y = x;
    for (int i = 0; i < num_sections; i++) {
        y = biquad_process(&sections[i], y);
    }
    return y * gain;
}
void biquad_cascade_reset(Biquad *sections, int num_sections) {
    for (int i = 0; i < num_sections; i++) {
        sections[i].s1 = 0.0f;
        sections[i].s2 = 0.0f;
    }
}
