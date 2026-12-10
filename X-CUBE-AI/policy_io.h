#ifndef POLICY_IO_H
#define POLICY_IO_H

#include "policy_pipeline.h"

typedef struct { const float *values; size_t count; } PolicySignal;
typedef struct { const PolicySignal *signals; size_t count; } PolicyObservation;

enum { POLICY_PREVIOUS_ACTION = -1, POLICY_ZEROS = -2 };

/* Fields are concatenated in order. Offset and direction are optional arrays
 * of field.count elements. Apply (value-offset)*direction, clip, then scale. */
typedef struct {
    int source;
    size_t count;
    float scale;
    bool clip;
    float minimum, maximum;
    const float *offset, *direction;
} PolicyField;

typedef struct { size_t source; float scale, offset; } PolicyActionChannel;

bool PolicyObserver_Build(float *dst, size_t size, const PolicyObservation *sample,
                          PolicySignal previous, const PolicyField *fields, size_t count);
bool PolicyActions_Decode(float *dst, size_t size, PolicySignal output,
                          const PolicyActionChannel *channels);


#endif
