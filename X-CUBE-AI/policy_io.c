#include "policy_io.h"
#include <math.h>

bool PolicyObserver_Build(float *dst, size_t size, const PolicyObservation *sample,
                          PolicySignal previous, const PolicyField *fields, size_t count)
{
    if (!dst || !size || !sample || !fields) return false;
    size_t pos = 0;
    for (size_t i = 0; i < count; ++i) {
        const PolicyField *field = &fields[i];
        PolicySignal signal = {0};
        if (field->source == POLICY_PREVIOUS_ACTION) {
            signal = previous;
        } else if (field->source != POLICY_ZEROS) {
            if (field->source < 0 || (size_t)field->source >= sample->count || !sample->signals)
                return false;
            signal = sample->signals[field->source];
        }
        if (!field->count || field->count > size - pos ||
            (field->source != POLICY_ZEROS && (!signal.values || signal.count < field->count)) ||
            (field->clip && !(field->minimum <= field->maximum))) return false;
        for (size_t j = 0; j < field->count; ++j) {
            float v = signal.values ? signal.values[j] : 0.0f;
            if (field->offset) v -= field->offset[j];
            if (field->direction) v *= field->direction[j];
            if (field->clip) v = fminf(field->maximum, fmaxf(field->minimum, v));
            dst[pos++] = v * field->scale;
        }
    }
    return pos == size;
}

bool PolicyActions_Decode(float *dst, size_t size, PolicySignal output,
                          const PolicyActionChannel *channels)
{
    if (!dst || !size || !output.values || (!channels && size != output.count)) return false;
    for (size_t i = 0; i < size; ++i) {
        size_t source = channels ? channels[i].source : i;
        if (source >= output.count) return false;
        float v = output.values[source];
        if (channels) v = v * channels[i].scale + channels[i].offset;
        if (!isfinite(v)) return false;
        dst[i] = v;
    }
    return true;
}
