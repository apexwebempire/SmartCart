/* Generates a dataset from the real follow_logic.c in randomized simulated runs.
 * One CSV row per 200 ms (like the SD "follow" line): run,t,mode,d,az,up,hdg,los,clos,usF,usL,usR,L,R */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "follow_logic.h"
#define DEG (3.14159265f/180.0f)
static float fr(float a){return a*(2.0f*rand()/(float)RAND_MAX-1.0f);}
static float u01(void){return rand()/(float)RAND_MAX;}
static float brg(float x1,float y1,float x2,float y2){float b=atan2f(x2-x1,y2-y1)/DEG;return b<0?b+360:b;}
int main(int argc,char**argv){
  int runs=argc>1?atoi(argv[1]):300; srand(42);
  printf("run,t,mode,d,az,up,hdg,los,clos,usF,usL,usR,L,R\n");
  for(int run=0;run<runs;run++){
    follow_params_t p; follow_logic_default_params(&p); follow_state_t s; follow_logic_reset(&s);
    float cx=0,cy=0,ch=fmodf(fr(70)+360,360), ux=fr(150), uy=150+u01()*300;
    float uvx=fr(50), uvy=fr(50); float walk_start=u01()*5, walk_end=walk_start+3+u01()*10;
    int phone_ok = u01()<0.6f; float off=fr(20), wob=u01()*15, sc=0.35f+u01()*0.35f;
    float obst_t0 = u01()<0.3f ? 3+u01()*15 : -1, obst_len=1+u01()*3;
    float side_t0 = u01()<0.3f ? 2+u01()*15 : -1; int side_left = u01()<0.5f;
    const float dt=0.1f,kv=1.5f,kw=2.0f;
    for(int i=0;i<250;i++){ float t=i*dt;
      if(t>=walk_start&&t<walk_end){ux+=uvx*dt;uy+=uvy*dt;}
      float dtrue=hypotf(ux-cx,uy-cy), b=brg(ux,uy,cx,cy), ph=b+off+wob*sinf(t*1.3f), az=fmodf(ph-b+540,360)-180;
      follow_inputs_t in; memset(&in,0,sizeof in);
      in.uwb_valid=1; in.uwb_cm=dtrue+fr(8); in.uwb_age_ms=100;
      in.pose_valid=phone_ok; in.pose_upright=phone_ok; in.az_valid=phone_ok; in.heading_valid=phone_ok;
      in.az_deg=phone_ok? az*sc+fr(3):0; in.heading_deg=phone_ok? fmodf(ph+720,360):0; in.pose_age_ms=100;
      for(int k=0;k<3;k++){in.us_valid[k]=1;in.us_cm[k]=400;in.us_age_ms[k]=100;}
      if(obst_t0>0&&t>=obst_t0&&t<obst_t0+obst_len) in.us_cm[0]=15+u01()*50;
      if(side_t0>0&&t>=side_t0&&t<side_t0+2) in.us_cm[side_left?1:2]=10+u01()*35;
      in.dt_s=dt; follow_output_t o; follow_logic_step(&p,&s,&in,&o);
      float v=kv*0.5f*(o.left_pct+o.right_pct), w=kw*(o.left_pct-o.right_pct);
      ch=fmodf(ch+w*dt+360,360); cx+=v*sinf(ch*DEG)*dt; cy+=v*cosf(ch*DEG)*dt;
      if(i%2==0) printf("%d,%.1f,%s,%.0f,%.1f,%d,%.1f,%.2f,%.2f,%.0f,%.0f,%.0f,%.1f,%.1f\n",run,t,follow_mode_name(o.mode),in.uwb_cm,
        phone_ok?in.az_deg:0,phone_ok,phone_ok?in.heading_deg:0,o.los_rate_dps,o.closing_cm_s,in.us_cm[0],in.us_cm[1],in.us_cm[2],o.left_pct,o.right_pct);
    }
  }
}
