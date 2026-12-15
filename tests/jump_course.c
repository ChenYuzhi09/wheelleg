#include "Policy_Task.h"
#include "policy_firmware.h"
#include <assert.h>
int main(void) {
    JumpCourse course;
    float act[6]={1,2,-3,-4,5,-6};
    float cmd[3]={1.5f,0,0};
    JumpCourse_Begin(&course,3.14f,0);
    assert(fabsf(JumpCourse_Error(&course,-3.14f))<.004f);
    cmd[2]=2.7f;
    JumpCourse_Command(&course,Jump_Crouch,3.14f,cmd);
    assert(cmd[2]==0);
    JumpCourse_Action(&course,Jump_Crouch,3.14f,0,1.5f,act);
    assert(act[0]==-act[3] && act[1]==-act[2]);
    assert(fabsf(act[4]-act[5]-11)<1e-5f);
    JumpCourse_Action(&course,Jump_Flight,2,1,1.5f,act);
    assert(act[4]==-act[5]);
    cmd[2]=.6f;
    JumpCourse_Command(&course,Jump_Land,3.14f,cmd);
    assert(cmd[2]==.6f && !course.straight);
    JumpCourse_Begin(&course,0,1);
    assert(!course.straight);
    float obs[35],tail[7],zeros[6]={0};
    jump_tail(tail,0,.2f);
    policy_observation(obs,cmd,.22f,zeros,zeros,zeros,zeros,zeros,NULL,tail);
    assert(obs[15]==1.5f && obs[32]==1 && obs[33]==0 && obs[34]==.2f);
    normal_tail(tail);
    policy_observation(obs,cmd,.22f,zeros,zeros,zeros,zeros,zeros,NULL,tail);
    assert(obs[15]==0 && obs[28]==1);
    gyro_tail(tail,.1f,0,0);
    policy_observation(obs,cmd,.22f,zeros,zeros,zeros,zeros,zeros,NULL,tail);
    assert(obs[15]==0);
}
