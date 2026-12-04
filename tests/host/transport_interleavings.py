"""Astra FW300 audit: exercise real transport/publication with mocked clock/GATT.
Run from any working directory; no BLE hardware is accessed.
The original cases were reproduced on FW300 at 2790047; this regression
requires the corrected AXREV1 outcomes, not the original buggy outcomes.
"""
from pathlib import Path
import subprocess,tempfile
ROOT=Path(__file__).resolve().parents[2]
head=r'''
#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <cassert>
#include <cstdio>
#include <cstring>
#include <deque>
#include <vector>
#include <string>
#include <cmath>
#include "BiofitAxesRate.h"
using std::min;using std::max;
using UBaseType_t=unsigned;
using QueueHandle_t=void*;using portMUX_TYPE=int;
constexpr int TRACKER_ID=1,pdTRUE=1,portMUX_INITIALIZER_UNLOCKED=0;
int dataMux=0;unsigned mockNow=100;uint32_t millis(){return mockNow;}
void portENTER_CRITICAL(int*);void portEXIT_CRITICAL(int*){}
int uxQueueMessagesWaiting(void*);int xQueueReceive(void*,void*,int);int xQueueSend(void*,void*,int);
void vTaskDelay(int){}int pdMS_TO_TICKS(int x){return x;}
struct SerialMock{template<class... T>void printf(T...){}} Serial;
bool serialPlotMode=true;
struct BLECharacteristic{
 int count=0;std::vector<uint8_t> last;
 void setValue(uint8_t* p,size_t n){last.assign(p,p+n);}
 void notify(){++count;}
};
bool arrange=false,inject=false;
struct BLE2902{bool getNotifications(){if(arrange){inject=true;arrange=false;}return true;}};
struct BLEServer{};
namespace BiofitDiag{constexpr int Version=300;}
struct RuntimeConfig{float upOnG=0,upActG=0,upVms=0,movOffG=0,filterHz=0,movOnDps=0,movOffDps=0,movOnG=0;uint16_t upGapMs=0,confirmMs=0,releaseMs=0;};
RuntimeConfig configSnapshot(){return {};}
constexpr int STATUS_EVERY_MS=100,AXES_EVERY_MS=50,RAW_EVERY_MS=50,AUTO_REST_MS=2000;
uint32_t i2cErrors=0,lastStatus=100,lastRaw=100,lastAxes=0;
'''
impl=r'''
std::deque<EventPacket> events;
int uxQueueMessagesWaiting(void*){return events.size();}
int xQueueSend(void*,void* p,int){events.push_back(*static_cast<EventPacket*>(p));return pdTRUE;}
int xQueueReceive(void*,void* p,int){if(events.empty())return 0;*static_cast<EventPacket*>(p)=events.front();events.pop_front();return pdTRUE;}
void portENTER_CRITICAL(int* m){
 if(m==&axesMux && inject){inject=false;mockNow=101;axesMode.sampleMs=mockNow;axesMode.pending=true;axesMode.sequence=2;}
}
'''
main=r'''
int main(int argc,char** argv){
 assert(argc==2);
 BLECharacteristic cs[6];BLE2902 cccd;
 chrEvents=&cs[0];chrAxes=&cs[1];chrAxesRef=&cs[2];chrStatus=&cs[3];chrRaw=&cs[4];chrTransport=&cs[5];
 eventsCccd=axesCccd=axesRefCccd=&cccd;
 axesConnection(true);axesMode.enabled=true;axesMode.hz=100;axesMode.filtered=false;
 LiveData d={};d.flags=0x24;d.ms=100;
 acquiredConfig=axesConfig();acquiredEpoch=acquiredConfig.epoch;acquiredGeneration=acquiredConfig.generation;
 setLive(d);
 std::string name=argv[1];int actual=-1,expected=-1;
 if(name=="reloj_mailbox"){arrange=true;transportTask(nullptr);actual=cs[1].count;expected=1;}
 if(name=="evento_reconexion"||name=="evento_vigente"){
   pushEvent(3,99,21,.15f,0x13);
   if(name=="evento_reconexion"){axesConnection(false);axesConnection(true);}
   transportTask(nullptr);actual=cs[0].count;expected=name=="evento_reconexion"?0:1;
   if(actual){assert(cs[0].last.size()==16 && cs[0].last[2]==3 && cs[0].last[3]==0x93);}
 }
 if(name=="snapshot_anterior_20"){resetAxesLocked();axesMode.hz=20;transportTask(nullptr);actual=cs[1].count;expected=0;}
 if(name=="20_duplicado"){axesMode.hz=20;transportTask(nullptr);mockNow=155;transportTask(nullptr);actual=cs[1].count;expected=1;}
 if(name=="stream_raw"){streamRaw=true;axesConnection(false);axesConnection(true);actual=streamRaw;expected=0;}
 if(name=="pausa_larga"){
    publishFastAxes(d,100000,true);axesMode.pending=false;
    d.ms=2200100;publishFastAxes(d,2200100000u,true);actual=axesMode.pending;expected=1;
 }
 if(name=="ref_anterior"){axesMode.reference=true;transportTask(nullptr);mockNow=151;
   d.ms=150;acquiredGeneration--;
   setLive(d);transportTask(nullptr);actual=cs[2].count;expected=0;
 }
 if(name=="fin_calibracion_20"){axesMode.hz=20;setLive(d,false);transportTask(nullptr);actual=cs[1].count;expected=0;}
 if(name=="pair_two"||name=="pair_expired"||name=="pair_epoch"||name=="pair_overwrite"){
   axesMode.paired=true;axesMode.mtu=64;acquiredConfig=axesConfig();
   d.ms=100;d.bodyAxMg=123;publishFastAxes(d,100000,true);transportTask(nullptr);
   assert(cs[1].count==0);
   mockNow=112;d.ms=112;d.bodyAxMg=-456;publishFastAxes(d,112000,true);
   if(name=="pair_expired"){mockNow=145;transportTask(nullptr);actual=cs[1].count;expected=0;assert(axesMode.skipped==2);}
   else if(name=="pair_epoch"){axesConnection(false);axesConnection(true);transportTask(nullptr);actual=cs[1].count;expected=0;}
   else {
     if(name=="pair_overwrite"){mockNow=122;d.ms=122;d.bodyAxMg=789;publishFastAxes(d,122000,true);}
     transportTask(nullptr);actual=cs[1].count;expected=1;
     auto b=cs[1].last;assert(b.size()==42&&b[0]==0xA2&&b[1]==2&&b[2]==2&&b[22]==2);
     assert(b[6]==(name=="pair_overwrite"?112:100)&&b[26]==(name=="pair_overwrite"?122:112));
     assert(axesMode.attempts==2);
     assert(axesMode.skipped==(name=="pair_overwrite"?1u:0u));
   }
 }
 if(name=="pair_timeout"||name=="pair_bad_mtu"){
   axesMode.paired=true;axesMode.mtu=name=="pair_bad_mtu"?23:64;acquiredConfig=axesConfig();
   d.ms=100;publishFastAxes(d,100000,true);transportTask(nullptr);
   assert(cs[1].count==0);mockNow=115;transportTask(nullptr);
   actual=cs[1].count;expected=name=="pair_timeout"?1:0;
   if(actual)assert(cs[1].last.size()==20&&axesMode.attempts==1);
 }
 if(name=="pair_event_priority"){
   axesMode.paired=true;axesMode.mtu=64;acquiredConfig=axesConfig();
   d.ms=100;publishFastAxes(d,100000,true);transportTask(nullptr);
   pushEvent(3,101,21,.15f,0x13);mockNow=112;d.ms=112;publishFastAxes(d,112000,true);
   transportTask(nullptr);actual=cs[0].count;expected=1;assert(cs[1].last.size()==42);
 }
 if(name=="wrap_millis"){
   mockNow=4;lastStatus=4;d.ms=0xfffffffeu;setLive(d);
   axesMode.sampleMs=d.ms;axesMode.pending=true;transportTask(nullptr);actual=cs[1].count;expected=1;
 }
 assert(expected>=0);
 printf("%s observado=%d esperado=%d\n",argv[1],actual,expected);
 return actual==expected?0:3;
}
'''
cases=['reloj_mailbox','evento_reconexion','evento_vigente','snapshot_anterior_20','20_duplicado','stream_raw','pausa_larga','ref_anterior','fin_calibracion_20','wrap_millis','pair_two','pair_expired','pair_epoch','pair_overwrite','pair_timeout','pair_bad_mtu','pair_event_priority']
def run():
    p=next((ROOT/'Firmware').rglob('*IZQUIERDO*.ino'))
    s=p.read_text()
    support='uint32_t acquiredEpoch=0, acquiredGeneration=0;\n'+s[s.index('struct LiveData {'):s.index('class TransportCallbacks')]
    notify=s[s.index('void timedNotify('):s.index('class BiofitServerCallbacks')]
    tx=s[s.index('void transportTask(void*) {'):].replace('for (;;) {','do {',1)
    ix=tx.rindex('  }');tx=tx[:ix]+'  }while(false);'+tx[ix+3:]
    with tempfile.TemporaryDirectory() as tmp:
        temp=Path(tmp)
        path=temp/'run.cpp';path.write_text(head+support+impl+notify+tx+main)
        exe=temp/'test'
        subprocess.run(['g++','-std=c++17','-O1','-fsanitize=undefined','-I'+str(p.parent),str(path),'-o',str(exe)],check=True)
        for case in cases:subprocess.run([exe,case],check=True)
    print('PASS: 17 legacy + paired AXREV2 transport scenarios (mock hardware)')
if __name__=='__main__':run()
