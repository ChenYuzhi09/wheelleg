#include "Control_Task.h"
#include <assert.h>
#include <stdio.h>

int main(void)
{
    HipHandover s = {0};
    float v[6] = {0};
    float t[6] = {10, -10, 10, -10, 1, -1};

    float kd = HipHandover_Update(&s, t, v, true, false);
    assert(s.initialized && fabsf(kd - HIP_MIT_LOCAL_KD) < 1e-6f);
    assert(t[0] == 10 && t[1] == -10);

    kd = HipHandover_Update(&s, t, v, true, true);
    assert(fabsf(kd - HIP_MIT_JUMP_LOCAL_KD) < 1e-6f && t[0] == 10);

    v[0] = HIP_NO_LOAD_SPEED_RAD_S;
    t[0] = 5.0f;
    t[1] = -5.0f;
    v[1] = HIP_NO_LOAD_SPEED_RAD_S;
    HipHandover_Update(&s, t, v, true, false);
    assert(t[0] == 0.0f && t[1] == -5.0f);

    for (int i = 0; i < 6; ++i) t[i] = 3.0f;
    kd = HipHandover_Update(&s, t, v, false, false);
    assert(!s.initialized && kd == 0.0f);
    for (int i = 0; i < 6; ++i) assert(t[i] == 0.0f);

    s.initialized = true; /* 自救交 Normal 起点标记，不重复起步斜坡 */
    HipHandover_Update(&s, t, v, true, false);
    assert(s.initialized);

    puts("hip_handover checks passed");
    return 0;
}
