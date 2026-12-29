/* Chay main.c THAT (duong DMA + vong 1 ms) tren may tinh. Khong sua gi trong main.c; chi phan cung la gia. */
#include MAIN_C
#include <stdio.h>
#include <stdlib.h>
#include <sys/mman.h>
volatile uint32_t uwTick;
uint32_t HAL_GetTick(void){ return uwTick; }
void robot_test_pin(void *p,uint16_t a,int b){ (void)p;(void)a;(void)b; }
void robot_test_capture(const uint8_t*d,size_t n){ (void)d;(void)n; }
/* Than cua DMA1_Stream4_IRQHandler (main.c bo ham nay khi ROBOT_RUNTIME_TEST): dung cac dong tinh vi tri, nap nua bo dem, ket thuc. */
static void ngat_dma(unsigned half){
    for(unsigned i=0;i<AXES;i++) commanded[i]+=dma_half_delta[half][i];
    for(unsigned i=0;i<AXES;i++) { ctrl_inj_done[i]+=ctrl_inj_half[half][i]; ctrl_inj_half[half][i]=0; }   /* nhu DMA1_Stream4_IRQHandler */
    dma_last_half=(uint8_t)(half^1u); feed_ramp(32u); dma_fill_half(half);
    int pending=dma_half_busy[0]||dma_half_busy[1];
    if(!dma_generating&&!count&&!pending){ dma_running=0; moving=0; }
}
static int N; static int32_t *dt,*dp,*v0,*v1; static int nxt;
static void nap_hang(void){
    while(nxt<N && count<QUEUE_CAP-2u){
        segment s; int32_t r[AXES]; int16_t a[AXES],b[AXES]; for(int i=0;i<6;i++){a[i]=(int16_t)v0[6*nxt+i];b[i]=(int16_t)v1[6*nxt+i];}
        uint8_t re=pvt_prepare_segment_axes((uint32_t)dt[nxt],&dp[6*nxt],a,b,(uint8_t)nxt,&s,r);
        if(re){fprintf(stderr,"doan %d bi tu choi: %u\n",nxt,re);exit(3);}
        q[head]=s; head=(uint8_t)((head+1u)&(QUEUE_CAP-1u)); count++; nxt++;
    }
}
int main(int c,char**v){
    const char*vao=v[1],*ra=v[2]; const int mode=atoi(v[3]),apply=atoi(v[4]),pha=atoi(v[5]); const double gA=atof(v[6]),gP=atof(v[7]);
    if(mmap((void*)0x40000000UL,0x20000000UL,PROT_READ|PROT_WRITE,MAP_PRIVATE|MAP_ANONYMOUS|MAP_FIXED|MAP_NORESERVE,-1,0)==MAP_FAILED){perror("mmap");return 2;}
    FILE*f=fopen(vao,"rb"); if(!f||fread(&N,4,1,f)!=1)return 2;
    dt=malloc(4*N);dp=malloc(24*N);v0=malloc(24*N);v1=malloc(24*N);
    if(fread(dt,4,N,f)!=(size_t)N||fread(dp,24,N,f)!=(size_t)N||fread(v0,24,N,f)!=(size_t)N||fread(v1,24,N,f)!=(size_t)N)return 2; fclose(f);
    f=fopen(ra,"wb");
    armed=1;on_enabled=1;brake_released=1;homed=1;driver_mask=0x3f;feed_q24=feed_phase_q24=FEED_ONE_Q24;g_feed_override_q24=FEED_ONE_Q24;
    feed_ramp_start_q24=feed_ramp_goal_q24=feed_ramp_prev_q24=FEED_ONE_Q24;feed_ramp_u_q24=FEED_ONE_Q24;feed_ramp_axis=AXES;
    robot_frame fr; memset(&fr,0,sizeof fr); fr.type=ROBOT_CTRL_MODE; fr.len=2; fr.payload[0]=(uint8_t)mode; fr.payload[1]=(uint8_t)apply;
    command(&fr,0);
    if(ctrl_v461_mode!=mode){fprintf(stderr,"che do %d bi tu choi\n",mode);return 4;}
    dma_pvt_mode=1;dma_active_slots=2*PVT_DMA_HALF;dma_active_half=PVT_DMA_HALF;
    nap_hang(); for(unsigned i=0;i<AXES;i++)dma_producer_pos[i]=commanded[i];
    dma_fill_half(0);dma_fill_half(1);dma_running=1;moving=1;
    static const int tre[6]={18,1,2,2,0,20}; static int32_t ls[64][6]; long k=0; int half=0; double tk=1.+pha; long ket=0;
    for(long t=1;ket<400*50;t++){   /* t: o 2,5 us */
        if(t%PVT_DMA_HALF==0){ if(dma_running)ngat_dma((unsigned)half); half^=1; nap_hang(); }
        if((double)t>=tk){ tk+=275000./687.;   /* 1 ms = 275000 nhip; 1 o = 687 nhip (TIM8 ARR 686 + 1 @275 MHz, main.c) */
            for(int i=0;i<6;i++)ls[k&63][i]=commanded[i];
            for(int i=0;i<6;i++){ long z=k-tre[i]; if(z<0)z=0; double x=ls[z&63][i]; if(i==3)x+=gA*(cos(6.283185307179586*commanded[3]/80.+gP)-cos(gP)); enc[i].tim->CNT=(uint32_t)(int32_t)floor(x+.5); }
            const int32_t gr=(dma_pvt_mode&&dma_generating);
            sample_encoders(); ctrl_v461_tick_1khz();
            int32_t o[22]={gr,PVT_CO,(int32_t)count,ctrl_inj_trip}; for(int i=0;i<6;i++){o[4+i]=ctrl_v461.hold[i];o[10+i]=ctrl_inj_req_total[i];o[16+i]=commanded[i];} fwrite(o,4,22,f); k++; uwTick++;
        }
        if(nxt>=N&&!count&&!dma_generating)ket++;
    }
    fclose(f); return 0;
}
