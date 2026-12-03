#include "../../Firmware/Tobillo_Izquierdo/BIOFIT_TOBILLO_IZQUIERDO_BASE/BiofitAxesRate.h"
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <initializer_list>
using namespace BiofitRate;
static double rmsRatio(unsigned rate,double f) {
  Filter filter; double energy=0,reference=0;
  for(int i=0;i<4484;++i){
    int16_t in[6]={},out[6]={};
    in[0]=Quantize(10000.f*sinf(2*3.14159265358979323846*f*i/224.2));
    filter.Push(rate,in,out);
    if(i>448){energy+=double(out[0])*out[0];reference+=double(in[0])*in[0];}
    for(int k=1;k<6;++k)assert(out[k]==0);
  }
  return sqrt(energy/reference);
}
int main(){
  assert(ValidRate(20)&&ValidRate(50)&&ValidRate(100)&&!ValidRate(0)&&!ValidRate(99));
  for(unsigned rate : {50u,100u}){
    Filter filter; int16_t in[6]={1000,-3000,0,150,5000,-5000},out[6]={};
    for(int i=0;i<1000;++i){filter.Push(rate,in,out);for(int j=0;j<6;++j)assert(abs(out[j]-in[j])<=2);}
    filter.Reset();in[0]=-4000;filter.Push(rate,in,out);assert(abs(out[0]+4000)<=2);
    Scheduler sch;
    uint32_t slots=0,selected=0;
    for(int i=0;i<2242;++i){uint32_t n=sch.Due(uint32_t(i*1000000.0/224.2),rate);slots+=n;selected+=(n>0);assert(n<=1);}
    assert(slots==selected&&abs(int(slots)-int(rate*10))<=1);
    sch.Reset();assert(sch.Due(0xfffff000u,rate)==1);
    assert(sch.Due(0xfffff100u,rate)==0);
    assert(sch.Due(uint32_t(0xfffff000u+1000000u/rate),rate)==1);
    assert(sch.Due(uint32_t(0xfffff000u+4*(1000000u/rate)),rate)==3);
    const double pass=rate==50?12.:25., stop=rate==50?25.:50.;
    for(double f=1;f<=pass;f+=1)assert(rmsRatio(rate,f)>.88 && rmsRatio(rate,f)<1.02);
    for(double f=stop;f<111;f+=2.5)assert(rmsRatio(rate,f)<.020);
  }
  assert(Quantize(40000)==32767&&Quantize(-40000)==-32768);
  puts("PASS: 50/100 Hz scheduling, rollover, gap accounting, six-channel isolation, DC, passband, stopband");
}
