#include "ctrl_runtime.h"
#include "telemetry21.h"
#ifdef _WIN32
#define API __declspec(dllexport)
#else
#define API
#endif
static ctrl_state_t s;
API void host_reset(void){ctrl_reset(&s);}
API void host_step_tau(const float*q,const float*w,const float*v,const float*tau,int mode,int apply,float*out){
 ctrl_step_tau(&s,q,w,v,tau,(uint8_t)mode,(uint8_t)apply);
 unsigned k=0;for(unsigned j=0;j<6;j++)out[k++]=s.u[j];
 for(unsigned j=0;j<6;j++)for(unsigned a=0;a<6;a++)out[k++]=s.x[j][a];
 for(unsigned j=0;j<6;j++)out[k++]=(float)s.hold[j];
}
API void host_step(const float*q,const float*w,const float*v,int mode,int apply,float*out){
 host_step_tau(q,w,v,NULL,mode,apply,out);
}
API int host_mode(int m,int a,int busy){uint8_t mode=0,ap=0;return ctrl_mode_request(&s,&mode,&ap,(uint8_t)m,(uint8_t)a,(uint8_t)busy);}
API unsigned host_packet(unsigned page,uint8_t*out){ctrl_telem_t t;memset(&t,0,sizeof t);t.mode=2;t.apply=1;t.seq=65534;t.t_us=123456;t.isr_cycles=1000;
 for(unsigned j=0;j<6;j++){t.ref[j]=(int32_t)j*10-25;t.enc[j]=(int32_t)j*100-250;t.vel[j]=(float)j*.01f;t.vref[j]=(float)j*.02f-.03f;t.u[j]=(float)j*.00001f;t.corr[j]=(int16_t)j;for(unsigned a=0;a<6;a++)t.xh[j][a]=(float)(j+a)*.0001f;}return ctrl_telem_pack(out,&t,page);}
