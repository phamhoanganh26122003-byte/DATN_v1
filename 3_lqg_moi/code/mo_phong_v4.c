/* Mô phỏng cả hệ, bước 1 ms, chạy ĐÚNG mã C bộ điều khiển trên STM32 (ma_c_stm32/lqg_rung_khau_v461.c).
 * che_do: 0 KHÔNG bù; 1 LQR; 2 LQG trước 26/12; 3 CHỈ khử gợn (LQR = 0); 4 LQG: đường p đã cộng phần LQR nhìn trước, ở đây chạy Kalman và khử gợn (STM32 chế độ 4).
 * loi25[k] = 1: vòng 1 ms thứ k đọc trúng lúc bộ phát tạm báo nghỉ (v, a tham chiếu = 0, mô hình coi xung bù = 0) - lỗi có thật trên STM32 24/12.
 * phan_le = 0: như STM32 nay (quỹ đạo tròn xung ở từng nút, xung bù tròn riêng); 1: giữ phần lẻ, cộng quỹ đạo + bù rồi mới tròn một lần.
 * Trạng thái robot là ĐỘ LỆCH so với đường p (xung, chưa tròn). */
#include "lqg_rung_khau_v461.c"
#include "lenh17_config.h"
#if LQG_PHAN_LECH_BAT
#include "lqg_phan_lech_v461.h"
#endif
static long tron(double v){return (long)floor(v+0.5);}
int chay(int n,int che_do,int phan_le,const double*Msys,const double*Ef,const double*p/*n×6 xung, đường lệnh kể từ HOME*/,const double*v/*xung/s*/,const double*a/*xung/s2*/,
 const int*loi25,const int*tre_enc/*trễ đường lệnh tới encoder*/,const int*tre_thuan/*trễ thuần khớp 1, 6*/,const double*pha_enc,const double*gon/*6×8: cos,sin của bước sóng 80,40,80/3,20 xung*/,const double*nhieu/*n×6 xung hoặc NULL*/,
 const double*x0,int het/*vòng bắt đầu kéo bù về 0*/,double*lech_khau/*n×6 rad*/,double*lech_dc/*n×6 rad*/,int*xung_bu,double*enc/*n×6: encoder − đường lệnh, xung*/,double*u_ra/*n×6 xung*/)
{
 static const int cap[6]={2,4,5,4,4,1}; lqgrk_state_t s; lqgrk_gon_quen(); lqgrk_reset(&s); lqgrk_bu_gon=che_do>0; lqgrk_hieu_chinh=che_do==2||che_do==4; lqgrk_duong_da_bu=che_do==4;

#if LQG_PHAN_LECH_BAT
 lqgl_tick=1000000000u; /* bài mới */
#endif
 double x[36]={0},in[6]; static double mot[64][6],UH[64][6]; memset(mot,0,sizeof mot); memset(UH,0,sizeof UH); int32_t inj[6]={0}; double bu_le[6]={0};
 for(int k=0;k<n;k++){
  for(int j=0;j<6;j++)mot[k%64][j]=x[j];
  long X[6]; for(int j=0;j<6;j++)X[j]=tron(p[6*k+j]);
  double e[6]; for(int j=0;j<6;j++){int kr=k-tre_enc[j];if(kr<0)kr=0;int km=k-(tre_enc[j]<3?tre_enc[j]:0);if(tre_thuan[j])km=k;double d=km>=0?mot[(km+64)%64][j]/LQGRK_DQ_STEP[j]:0.;
   e[j]=floor(p[6*kr+j]+d+pha_enc[j])-floor(pha_enc[j])-X[j];enc[6*k+j]=e[j];}
  if(che_do){
   float yq[6],yw[6]={0},qr[6],vr[6],ar[6],t[6]={0};int32_t xa[6],h[6]; const int nghi=loi25&&loi25[k];
   for(int j=0;j<6;j++){yq[j]=(float)(e[j]*LQGRK_DQ_STEP[j]);qr[j]=(float)(X[j]*LQGRK_DQ_STEP[j]);vr[j]=nghi?0.f:(float)(v[6*k+j]*LQGRK_DQ_STEP[j]);ar[j]=nghi?0.f:(float)(a[6*k+j]*LQGRK_DQ_STEP[j]);xa[j]=(int32_t)(tron(x0[j])+X[j]);}
   if(che_do!=3)lqgrk_tau_ref(ar,vr,qr,t);
   lqgrk_dat_tham_chieu(&s,qr);lqgrk_dat_vi_tri(xa);lqgrk_capnhat(&s,yq,yw,t,h);
#if LQG_PHAN_LECH_BAT
   if(che_do==4)for(int j=0;j<6;j++)h[j]=lqg_phan_lech((unsigned)j,h[j],inj[j],(int32_t)e[j]-lqgrk_da_bu_san(&s,(unsigned)j),xa[j],4u,(uint32_t)k); /* như main.c */
#endif
   for(int j=0;j<6;j++){double u=s.u[j]/LQGRK_DQ_STEP[j];
    if(LQGRK_GON_KHOP[j]){float c,m;gon_cs(xa[j],&c,&m);const lqgrk_gon_t*g=&lqgrk_gon;u-=g->a[j][0]*c+g->b[j][0]*m+g->a[j][1]*(c*c-m*m)+g->b[j][1]*2.f*c*m;}
    u_ra[6*k+j]=u; if(k>=het){u=0;h[j]=0;}
    double dl=u-bu_le[j];if(dl>cap[j])dl=cap[j];if(dl<-cap[j])dl=-cap[j];bu_le[j]+=dl;
    long d=h[j]-inj[j];if(d>cap[j])d=cap[j];if(d<-cap[j])d=-cap[j];if(!nghi)inj[j]+=(int32_t)d;}
   int32_t gui[6];for(int j=0;j<6;j++)gui[j]=phan_le?(int32_t)tron(bu_le[j]):inj[j];
   lqgrk_du_doan(&s,gui,t,(uint8_t)!nghi);
  } else for(int j=0;j<6;j++)u_ra[6*k+j]=0;
  for(int j=0;j<6;j++){double pk=p[6*k+j],c=che_do?(phan_le?tron(pk+bu_le[j])-pk:X[j]+inj[j]-pk):X[j]-pk;UH[k%64][j]=c;in[j]=c;xung_bu[6*k+j]=che_do?(phan_le?(int)tron(bu_le[j]):inj[j]):0;
   if(tre_thuan[j]>0){int q=k-tre_thuan[j];in[j]=(q>=0?UH[q%64][j]+p[6*q+j]:0.)-pk;}
   double th=6.283185307179586*(x0[j]+pk)/80.,g=0;for(int m=0;m<4;m++)g+=gon[8*j+2*m]*cos((m+1)*th)+gon[8*j+2*m+1]*sin((m+1)*th);
   x[24+j]=(in[j]+g+(nhieu?nhieu[6*k+j]:0.))*LQGRK_DQ_STEP[j];}
  for(int j=0;j<6;j++){lech_khau[6*k+j]=x[6+j];lech_dc[6*k+j]=x[j];}
  double y[24];for(int r=0;r<24;r++){double z=Ef[24*k+r];for(int c=0;c<36;c++)z+=Msys[36*r+c]*x[c];y[r]=z;}
  for(int j=0;j<6;j++)x[30+j]=x[24+j];memcpy(x,y,sizeof y);
 }
 return s.da_tat_hc;
}
