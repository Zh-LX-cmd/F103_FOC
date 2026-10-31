#include "filter.h"

float low_pass_filter(float input, LowPassFilter_t *state)
{
    if (!state->initialized)
    {
        state->last_output = input;
        state->output = input;
        state->initialized = true;
    }
    else
    {
        state->last_output = state->output;
        state->output = state->alpha * input + (1.0f - state->alpha) * state->last_output;
    }

    return state->output;
}
