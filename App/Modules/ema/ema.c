#include "ema.h"
#include <math.h>
#include <stddef.h>
bool Ema_Init(Ema_t *ema, float alpha)
{
    if (ema == NULL || !isfinite(alpha) || alpha <= 0.0f || alpha > 1.0f) return false;
    ema->alpha = alpha;
    Ema_Reset(ema);
    return true;
}
bool Ema_Update(Ema_t *ema, float sample_deg_s)
{
    if (ema == NULL || !isfinite(sample_deg_s) || !isfinite(ema->alpha) || ema->alpha <= 0.0f || ema->alpha > 1.0f) return false;
    float output_deg_s;
    if (!ema->has_sample) output_deg_s = sample_deg_s;
    else output_deg_s = (1.0f - ema->alpha) * ema->output_deg_s + ema->alpha * sample_deg_s;
    if (!isfinite(output_deg_s)) return false;
    ema->output_deg_s = output_deg_s;
    ema->has_sample = true;
    return true;
}
void Ema_Reset(Ema_t *ema)
{
    if (ema == NULL) return;
    ema->output_deg_s = 0.0f;
    ema->has_sample = false;
}
float Ema_GetOutputDegS(const Ema_t *ema)
{
    if (ema == NULL || !ema->has_sample) return 0.0f;
    return ema->output_deg_s;
}
