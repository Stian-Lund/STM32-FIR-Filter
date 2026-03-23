#ifndef FIR_FILTER_H_
#define FIR_FILTER_H_

typedef struct {
    float b0, b1, b2;
    float a1, a2;
    float s1, s2;
} Biquad;

static inline float biquad_process(Biquad *q, float x);
float biquad_cascade_process(Biquad *sections, int num_sections, float x, float gain);
void biquad_cascade_reset(Biquad *sections, int num_sections);

#endif // FIR_FILTER_H_

