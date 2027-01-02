#include "Detect_Task.h"
#include "Policy_Task.h"
#include <assert.h>
#include <stdio.h>

static void check_fall(float angle, float lateral, int ticks)
{
    FallGuard f = {0};
    for (int i=1; i<=ticks; ++i) {
        FallGuard_Update(&f, angle, lateral, .002f);
        assert(f.fallen == (i == ticks));
    }
    FallGuard_Update(&f, 41, 0, .002f);
    assert(f.fallen);
    FallGuard_Update(&f, 30, 0, .002f);
    assert(!f.fallen);
}

int main(void)
{
    check_fall(48, 0, 210);
    check_fall(90, 0, 40);
    check_fall(180, 0, 40);
    check_fall(55, .82f, 80);
    float ramp=POLICY_RECOVER_RAMP_S;
    for(int i=1; i<=5; ++i)
        assert(fabsf(Recovery_CommandGain(&ramp,.02f)-i*.2f)<1e-5f);
    puts("Synthetic checks passed");
    FallGuard f={0};
    int n=0, entries=0;
    float tilt, lateral;
    while(scanf("%f %f",&tilt,&lateral)==2) {
        bool prev=f.fallen;
        FallGuard_Update(&f,tilt,lateral,.002f);
        entries += !prev && f.fallen;
        ++n;
    }
    printf("Replay: %d ticks, %d fall entries\n",n,entries);
    return !n || entries;
}
