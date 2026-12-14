#ifndef TELEMETRY21_H
#define TELEMETRY21_H
#include <stdint.h>
#include <math.h>
#include <string.h>
#define CTRL_MODE_CMD 22u
#define CTRL_TELEM 21u
#define CTRL_FAST_SIZE 116u
#define CTRL_STATE_SIZE 92u
/* schema 2 (14/12/2026): KHONG IMU - nguoi dung chi co phan hoi goc + van toc tu encoder.
 * Header byte10 va byte12..15 de trong (0). Page0 offset104: 6 i16 v_ref (rad/s phia khop, x0.001). */
#define CTRL_TELEM_SCHEMA 2u
typedef struct {uint32_t t_us,isr_cycles;uint16_t seq;uint8_t mode,apply,flags;int32_t ref[6],enc[6];float vel[6],vref[6],u[6],xh[6][6];int16_t corr[6];} ctrl_telem_t;
static inline void cput16(uint8_t*p,uint16_t x){p[0]=(uint8_t)x;p[1]=(uint8_t)(x>>8);}
static inline void cput32(uint8_t*p,uint32_t x){for(unsigned i=0;i<4;i++)p[i]=(uint8_t)(x>>(8*i));}
static inline int16_t cq16(float v,float scale,uint8_t*flags){float x=v/scale;if(!isfinite(x)){*flags|=1;return 0;}if(x>32767){*flags|=1;return 32767;}if(x< -32768){*flags|=1;return -32768;}return(int16_t)lroundf(x);}
static inline unsigned ctrl_telem_pack(uint8_t*p,const ctrl_telem_t*t,unsigned page){
 p[0]=(uint8_t)page;p[1]=(uint8_t)CTRL_TELEM_SCHEMA;cput16(p+2,t->seq);cput32(p+4,t->t_us);p[8]=t->mode;p[9]=t->apply;p[10]=0;p[11]=t->flags;cput32(p+12,0u);cput32(p+16,t->isr_cycles);
 if(page==0){
  for(unsigned j=0;j<6;j++){cput32(p+20+4*j,(uint32_t)t->ref[j]);cput32(p+44+4*j,(uint32_t)t->enc[j]);cput16(p+68+2*j,(uint16_t)cq16(t->vel[j],.001f,p+11));cput16(p+80+2*j,(uint16_t)cq16(t->u[j],.000001f,p+11));cput16(p+92+2*j,(uint16_t)t->corr[j]);}
  for(unsigned j=0;j<6;j++)cput16(p+104+2*j,(uint16_t)cq16(t->vref[j],.001f,p+11));
  return CTRL_FAST_SIZE;
 }
 static const float scale[6]={.00001f,.00001f,.001f,.001f,.1f,.000001f};
 for(unsigned j=0;j<6;j++){for(unsigned a=0;a<6;a++){cput16(p+20+2*(j*6+a),(uint16_t)cq16(t->xh[j][a],scale[a],p+11));}}
 return CTRL_STATE_SIZE;
}
#endif
