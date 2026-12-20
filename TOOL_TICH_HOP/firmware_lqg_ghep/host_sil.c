/* SIL: chay lqg_ghep_step voi du lieu doc tu stdin, in hold + u. 20/12 Claude */
#include <stdio.h>
#include "lqg_ghep_v461.h"
int main(void){ lqg_ghep_state_t s; lqg_ghep_reset(&s); float yq[6],tau[6]; int inj[6]; int ap; int h[6];
 while(1){ for(int i=0;i<6;i++) if(scanf("%f",&yq[i])!=1) return 0; for(int i=0;i<6;i++) scanf("%f",&tau[i]);
  for(int i=0;i<6;i++) scanf("%d",&inj[i]); scanf("%d",&ap);
  lqg_ghep_step(&s,yq,tau,inj,(uint8_t)ap,h);
  for(int i=0;i<6;i++) printf("%d ",h[i]); for(int i=0;i<6;i++) printf("%.9e ",s.u[i]); printf("\n"); } }
