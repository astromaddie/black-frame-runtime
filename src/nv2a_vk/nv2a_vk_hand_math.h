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

/* Nominal 20 metre direction marker, not a collision prediction. Project
 * with the exact epoch eye pose/FOV; never clamp a behind/offscreen ray. */
static inline int nvk_hand_project(float ndc[2], const Nv2aHandRay *ray,
        const float eye_pos[3], const float eye_q[4], const float tan_fov[4])
{
    float point[3], local[3], q[4], norm=0.f;
    for (int i=0;i<3;++i) norm+=ray->direction[i]*ray->direction[i];
    if (!isfinite(norm) || norm<.99f || norm>1.01f) return 0;
    for (int i=0;i<3;++i) point[i]=ray->origin[i]+20.f*ray->direction[i];
    if (!nvk_hand_relative(local,q,eye_pos,eye_q,point,eye_q) || local[2]>=-.01f) return 0;
    const float l=tan_fov[0],r=tan_fov[1],u=tan_fov[2],d=tan_fov[3];
    if (!(r>l) || !(u>d)) return 0;
    ndc[0]=(2.f*local[0]/-local[2]-(r+l))/(r-l);
    ndc[1]=-(2.f*local[1]/-local[2]-(u+d))/(u-d);
    return isfinite(ndc[0]) && isfinite(ndc[1]) && fabsf(ndc[0])<1.f && fabsf(ndc[1])<1.f;
}

/* Actual BLACK inventory: eight vertices, bounds +/- .013 x .022. The
 * surrounding eight-vertex tutorial draw spans most of the screen. */
static inline int nvk_hand_center_dot(const float box[4], unsigned vertices)
{
    if (vertices!=8) return 0;
    for (int i=0;i<4;++i) if (!isfinite(box[i])) return 0;
    return box[0]<0.f && box[1]<0.f && box[2]>0.f && box[3]>0.f &&
        box[0]>-.04f && box[1]>-.04f && box[2]<.04f && box[3]<.04f &&
        fabsf(box[0]+box[2])<.01f && fabsf(box[1]+box[3])<.01f;
}
#endif
