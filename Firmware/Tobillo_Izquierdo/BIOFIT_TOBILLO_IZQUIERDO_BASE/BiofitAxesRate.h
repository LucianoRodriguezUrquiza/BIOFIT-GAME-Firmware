#pragma once
#include <stdint.h>
#include <math.h>

// AXES only. Never feed these values to UP, LIFT, calibration or NVS.
// Nominal fs=224.2 Hz; 3rd order elliptic, 1 dB passband, 35 dB stopband.
// 50 Hz: pass 12 Hz, stop >=25 Hz. 100 Hz: pass 25 Hz, stop >=50 Hz.
// Input/output in existing wire units (mg, 0.1 deg/s).
namespace BiofitRate {
struct Section { float b0,b1,b2,a1,a2; };
inline Section Coeff(uint8_t hz,int k) {
  if(hz==50) return k==0 ? Section{.0165259188f,.0165259188f,0,-.8326270938f,0}
                         : Section{1,-1.4656225481f,1,-1.7601531498f,.8656789314f};
  return k==0 ? Section{.0410724241f,.0410724241f,0,-.6714287585f,0}
              : Section{1,-.3332076366f,1,-1.3368651783f,.7535736066f};
}
inline bool ValidRate(unsigned hz){return hz==20||hz==50||hz==100;}
inline int16_t Quantize(float x){
  if(!isfinite(x))return 0;
  if(x>32767.f)return 32767;
  if(x< -32768.f)return -32768;
  return (int16_t)lroundf(x);
}
struct Filter {
  float z[6][2][2]={};
  bool ready=false;
  void Reset(){ready=false;}
  void Push(uint8_t hz,const int16_t in[6],int16_t out[6]){
    for(int ch=0;ch<6;++ch){
      float x=in[ch];
      for(int k=0;k<2;++k){
        const Section c=Coeff(hz,k);
        float *s=z[ch][k];
        if(!ready){
          const float gain=(c.b0+c.b1+c.b2)/(1+c.a1+c.a2);
          s[0]=(gain-c.b0)*x; s[1]=(c.b2-c.a2*gain)*x;
        }
        const float y=c.b0*x+s[0];
        s[0]=c.b1*x-c.a1*y+s[1]; s[1]=c.b2*x-c.a2*y;
        x=y;
      }
      out[ch]=Quantize(x);
    }
    ready=true;
  }
};
// Phase follows the acquisition clock; select first actual sample at/after
// each deadline. Never manufacture samples, repeat a timestamp or catch up.
struct Scheduler {
  uint32_t next=0; bool ready=false;
  void Reset(){ready=false;}
  uint32_t Due(uint32_t us,uint8_t hz){
    const uint32_t period=1000000UL/hz;
    if(!ready){ready=true;next=us+period;return 1;}
    const int32_t late=(int32_t)(us-next);
    if(late<0)return 0;
    const uint32_t slots=1+(uint32_t)late/period;
    next+=slots*period;
    return slots;
  }
};
}
