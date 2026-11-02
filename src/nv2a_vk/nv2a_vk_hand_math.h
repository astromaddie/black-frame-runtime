#ifndef NV2A_VK_HAND_MATH_H
#define NV2A_VK_HAND_MATH_H
#include <math.h>
#include <string.h>
#include "nv2a_vk_hand.h"

/* Same inverse anchor rotation used by stereo eyes. Positions are metres;
 * the yaw anchor/recentre never changes the scale or the eye-hand separation. */
static inline int nvk_hand_relative(float position[3], float rotation[4],
        const float ap[3], const float a[4], const float p[3], const float q[4])
{
    float d[3], r[4], norm=0.f;
    for (int i=0;i<3;++i) { d[i]=p[i]-ap[i];if (!isfinite(d[i])) return 0; }
    r[0]=a[3]*q[0]-a[0]*q[3]-a[1]*q[2]+a[2]*q[1];
    r[1]=a[3]*q[1]+a[0]*q[2]-a[1]*q[3]-a[2]*q[0];
    r[2]=a[3]*q[2]-a[0]*q[1]+a[1]*q[0]-a[2]*q[3];
    r[3]=a[3]*q[3]+a[0]*q[0]+a[1]*q[1]+a[2]*q[2];
    for (int i=0;i<4;++i) norm+=r[i]*r[i];
    if (!isfinite(norm) || norm<.99f || norm>1.01f) return 0;
    /* Quaternion conjugate rotation, with normalized OpenXR/anchor inputs. */
    float tx=2.f*(-a[1]*d[2]+a[2]*d[1]);
    float ty=2.f*(-a[2]*d[0]+a[0]*d[2]);
    float tz=2.f*(-a[0]*d[1]+a[1]*d[0]);
    position[0]=d[0]+a[3]*tx-a[1]*tz+a[2]*ty;
    position[1]=d[1]+a[3]*ty-a[2]*tx+a[0]*tz;
    position[2]=d[2]+a[3]*tz-a[0]*ty+a[1]*tx;
    memcpy(rotation,r,sizeof r);
    return 1;
}

static inline int nvk_hand_synthetic(Nv2aHandSample *sample, const float p[6])
{
    for (int i=0;i<6;++i) if (!isfinite(p[i]) || fabsf(p[i])>(i<3 ? 2.f:180.f)) return 0;
    memset(sample,0,sizeof *sample);
    memcpy(sample->aim_pos,p,3*sizeof(float));
    memcpy(sample->grip_pos,p,3*sizeof(float));
    const float d=.008726646259971648f;
    float sy=sinf(p[3]*d),cy=cosf(p[3]*d),sx=sinf(p[4]*d),cx=cosf(p[4]*d),sz=sinf(p[5]*d),cz=cosf(p[5]*d);
    sample->aim_quat[0]=cy*sx*cz+sy*cx*sz;
    sample->aim_quat[1]=sy*cx*cz-cy*sx*sz;
    sample->aim_quat[2]=cy*cx*sz-sy*sx*cz;
    sample->aim_quat[3]=cy*cx*cz+sy*sx*sz;
    memcpy(sample->grip_quat,sample->aim_quat,sizeof sample->aim_quat);
    sample->synthetic=1;
    return 1;
}
#endif
