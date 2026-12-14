/* Runtime float32 controller; generated gains header remains untouched. */
#ifndef CTRL_RUNTIME_H
#define CTRL_RUNTIME_H
#include <math.h>
#include <stdint.h>
#include <string.h>
#include "lqg_gains.h"
typedef struct {
 float x[6][6],u[6],u_kf[6],yq_d[6],yw_d[6],e_q[6];
 int32_t hold[6];
} ctrl_state_t;
static inline void ctrl_reset(ctrl_state_t*s){memset(s,0,sizeof(*s));}
static inline uint8_t ctrl_mode_request(ctrl_state_t*s,uint8_t*mode,uint8_t*apply,uint8_t requested,uint8_t enable,uint8_t busy){
 if(requested>2u || enable>1u)return 1u;
 if(busy)return 2u;
 ctrl_reset(s);*mode=requested;*apply=(uint8_t)(enable && requested);return 0u;
}
/* LQR encoder proxy: q_l=q_m, w_l=w_m, d=0. Not true load-side state feedback. */
static inline void ctrl_step(ctrl_state_t*s,const float yq[6],const float yw[6],const float dqref[6],uint8_t mode,uint8_t apply){
 for(unsigned j=0;j<6;j++){
  float xn[6]={0},xp[6];
  if(mode==2){
   float v0=0.0f,v1=0.0f;
   for(unsigned c=0;c<6;c++){v0+=(float)LQG_C[j][0][c]*s->x[j][c];v1+=(float)LQG_C[j][1][c]*s->x[j][c];}
   float e0=s->yq_d[j]-v0,e1=s->yw_d[j]-v1;s->e_q[j]=e0;
   for(unsigned a=0;a<6;a++)xp[a]=(s->x[j][a]+(float)LQG_L[j][a][0]*e0)+(float)LQG_L[j][a][1]*e1;
   for(unsigned a=0;a<6;a++){float z=(float)LQG_B[j][a]*s->u_kf[j];for(unsigned c=0;c<6;c++)z+=(float)LQG_A[j][a][c]*xp[c];xn[a]=z;}
  }else if(mode==1){xn[0]=s->yq_d[j];xn[1]=xn[0];xn[2]=s->yw_d[j];xn[3]=xn[2];xn[5]=s->u_kf[j];s->e_q[j]=0;}
  memcpy(s->x[j],xn,sizeof xn);
  float uff=LQG_FF_ON?(float)LQG_FF[j]*tanhf(dqref[j]/(float)LQG_FF_EPS):0.0f;
  float xs[6]={uff,uff,0,0,0,uff},v=uff;
  for(unsigned c=0;c<6;c++)v-=(float)LQG_K[j][c]*(xn[c]-xs[c]);
  float up=s->u[j],step=(float)LQG_RATE[j]*(float)LQG_TS,du=v-up;
  if(du>step)du=step;else if(du< -step)du=-step;
  float un=up+du,umax=(float)LQG_UMAX[j];if(un>umax)un=umax;else if(un< -umax)un=-umax;
  if(mode==0)un=0.0f;
  /* Faulted/nonfinite feedback must never become a pulse target. */
  if(!isfinite(un)){un=0;memset(s->x[j],0,sizeof s->x[j]);}
  s->u[j]=un;s->u_kf[j]=(mode && apply)?un:0.0f;
  float target=un/(float)LQG_DQ_STEP[j];
  if(fabsf(target-(float)s->hold[j])>(float)LQG_HYST)s->hold[j]=(int32_t)lroundf(target);
  if(mode==0)s->hold[j]=0;
  s->yq_d[j]=yq[j];s->yw_d[j]=yw[j];
 }
}
#endif
