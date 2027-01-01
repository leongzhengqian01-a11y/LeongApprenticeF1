#ifndef EMA_H
#define EMA_H
#include <stdbool.h>
typedef struct {
    float alpha;
    float output_deg_s;
    bool has_sample;
} Ema_t;
bool Ema_Init(Ema_t *ema, float alpha);
bool Ema_Update(Ema_t *ema, float sample_deg_s);
void Ema_Reset(Ema_t *ema);
float Ema_GetOutputDegS(const Ema_t *ema);
#endif
