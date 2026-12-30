#include "Control_Task.h"
#include <assert.h>
#include <stdio.h>
int main(void) {
    HipHandover s = {0};
    RecoveryMotion motion = {0};
    float q[6] = {3.13f}, vel[6] = {0}, gyro[3] = {0}, tau[6];
    assert(RecoveryMotion_Update(&motion,q,vel,gyro,.001f));
    q[0] = -3.13f;
    assert(!RecoveryMotion_Update(&motion,q,vel,gyro,.001f));
    assert(!RecoveryMotion_Update(&motion,q,vel,gyro,.001f));
    motion = (RecoveryMotion){0};
    vel[2] = RECOVER_SPEED_RAD_S;
    assert(!RecoveryMotion_Update(&motion,q,vel,gyro,.001f));
    motion = (RecoveryMotion){0};
    vel[2] = 0;
    gyro[0] = 3; gyro[2] = 4;
    const int safe_steps = (int)((1.8f * PI - 5.0f * CONTROL_PERIOD_S) / 0.005f);
    for (int i=0; i<safe_steps; i++) assert(RecoveryMotion_Update(&motion,q,vel,gyro,.001f));
    assert(!RecoveryMotion_Update(&motion,q,vel,gyro,.001f));
    motion = (RecoveryMotion){0};
    gyro[0]=gyro[2]=0;
    motion.elapsed=RECOVER_TIMEOUT_S-.0005f;
    assert(!RecoveryMotion_Update(&motion,q,vel,gyro,.001f));
    s.kd = 1;
    vel[0]=3;
    for (int i=0;i<6;i++) tau[i]=30;
    Recovery_LimitTorque(&s,tau,vel,0);
    assert(fabsf(tau[0] - s.kd*vel[0] + RECOVER_SPEED_GAIN*vel[0]) < .001f);
    assert(tau[4] == 0 && tau[5] == 0);
    vel[0]=5;
    for (int i=0;i<6;i++) tau[i]=30;
    Recovery_LimitTorque(&s,tau,vel,0);
    assert(fabsf(tau[0] - s.kd*vel[0] + RECOVER_HIP_TORQUE) < .001f);
    for (int i=-94; i<=94; ++i) {
        vel[0]=.1f*i;
        for (int j=-50;j<=50;++j) {
            for(int k=0;k<6;k++) tau[k]=(float)j;
            Recovery_LimitTorque(&s,tau,vel,.2f);
            assert(fabsf(tau[0])<=RECOVER_HIP_TORQUE+0.001f && fabsf(tau[0]-vel[0])<=RECOVER_HIP_TORQUE+0.001f);
            if (fabsf(vel[0])>RECOVER_BRAKE_RAD_S) assert(tau[0]*vel[0]<=0);
        }
    }
    s = (HipHandover){0};
    float t[6] = {-10.93f,12.92f,10.72f,-12.99f,1,-1}, v[6] = {0};
    HipHandover_Update(&s,t,v,true,true,false,.001f);
    float prev=t[0], kd=s.kd;
    for (int i=0;i<200;++i) {
        t[0]=38.55f; t[1]=t[2]=40; t[3]=6.61f;
        float k=HipHandover_Update(&s,t,v,true,false,true,.001f);
        assert(fabsf(k-kd)<=fabsf(HIP_MIT_LOCAL_KD-HIP_MIT_JUMP_LOCAL_KD)*.001f/HIP_RECOVER_BLEND_S+1e-4f && fabsf(t[0]-prev)<.601f && t[4]==1 && t[5]==-1);
        kd=k; prev=t[0];
        if(i==19) printf("20 ms left front %.2f Nm\n",t[0]);
    }
    assert(fabsf(kd - HIP_MIT_JUMP_LOCAL_KD) < .001f && fabsf(t[0] - 38.55f) < .001f);
    for (int i=0;i<120;++i) {
        t[0]=38.55f; t[1]=t[2]=40; t[3]=6.61f;
        kd=HipHandover_Update(&s,t,v,true,false,false,.001f);
    }
    assert(fabsf(kd - HIP_MIT_LOCAL_KD) < .001f);
    v[0]=20;
    HipHandover_Update(&s,t,v,true,false,true,.001f);
    assert(t[0]==0);
    HipHandover_Update(&s,t,v,false,false,false,.001f);
    assert(!s.initialized);
    for(int i=0;i<6;i++)assert(!t[i]);
}
