"""Source/protocol regression checks, not an ESP32 build or physical validation."""
from pathlib import Path
import re, subprocess, struct
root = Path(__file__).resolve().parents[1]
paths = sorted(root.glob('Firmware/**/*.ino'))
a,b = (p.read_text() for p in paths)
assert re.sub(r'#define TRACKER_ID [12]', '#define TRACKER_ID X',a) == re.sub(r'#define TRACKER_ID [12]', '#define TRACKER_ID X',b)
assert '#define TRACKER_ID 2' in a and '#define TRACKER_ID 1' in b
headers=sorted(root.glob('Firmware/**/BiofitPhaseEvidence.h'))
assert len(headers)==2 and headers[0].read_bytes()==headers[1].read_bytes()
lift_headers=sorted(root.glob('Firmware/**/BiofitLiftCycle.h'))
assert len(lift_headers)==2 and lift_headers[0].read_bytes()==lift_headers[1].read_bytes()
for p in paths:
    now=p.read_text()
    old=subprocess.check_output(['git','show','9bb4183:'+str(p.relative_to(root))],cwd=root,text=True)
    def function(src,name):
        start=src.index(name+'(')
        # Skip declarations; find the actual definition.
        pattern=r'(?:void|bool|RuntimeConfig) '+name+r'\([^;]*?\)\s*\{'
        m=re.search(pattern,src); assert m,name
        begin=m.start(); level=0
        for i in range(src.index('{',m.start()),len(src)):
            if src[i]=='{': level+=1
            if src[i]=='}':
                level-=1
                if level==0:return src[begin:i+1]
    for name in ['loadConfig','saveConfig','loadSavedAxisMap','saveAxisMapInMainLoop','tryRestoreSavedAxisMap','applyAutoRest']:
        new=function(now,name).replace('  liftCycle.Reset();\n','').replace('  phaseEvidence.Reset(); // only after 2-second verified raw stationary window\n','')
        assert function(old,name).replace('s.us / 1000UL','s.ms')==new,name
    assert now.count('liftCycle.Reset();')==2
    assert 'pushEvent(4,ms,gyro,fUp-liftCycle.biasG,0x20)' in now
    assert 'uint8_t l[20]={3,TRACKER_ID,d.liftState,d.liftReason}' in now
    assert now.count('phaseEvidence.Reset();') == 2  # CAL and auto-rest only
    assert 'pushEvent(3,ms,gyro,fUp,(uint8_t)(0x03 | (phaseReady ? 0x10 : 0x00)))' in now
    assert 'phaseEvidence.Observe(ms,fUp,gyro,fActivity,aNorm,gravityNorm)' in now
    assert 'put16(q+18,BiofitDiag::Version)' in now
    assert now.count('d.restCount=(uint16_t)min(')==2
    assert 's.us/1000UL' not in now and 's.us / 1000UL' not in now
    tx=now[now.index('void transportTask(void*) {'):]
    tx=re.sub(r'//[^\n]*','',tx)
    assert 'Serial.' not in tx and 'lcd->' not in tx and 'prefs.' not in tx
    assert 'put16(evt.b+14,age)' in tx and 'evt.b[3] |= 0x80' in tx
    assert 'BLEUUID(UUID_SERVICE), 40' in now
    assert 'f9710000-6d68-4b7d-a742-6fae7b5f0008' in now
    assert 'VERSION 3.0' in now
    assert 'STATUS_EVERY_MS = 100' in now
    packet=struct.pack('<BBBBHIhhH',2,1,3,0x81,65535,0xffffffff,250,120,1500)
    assert len(packet)==16 and struct.unpack_from('<H',packet,14)[0]==1500
print('PASS: mirror identity, NVS/map/reanchor preservation, clock source, TX isolation and 16-byte protocol. Static checks only.')

diagnostic_headers=sorted(root.glob('Firmware/**/BiofitDiagnostic.h'))
assert len(diagnostic_headers)==2 and diagnostic_headers[0].read_bytes()==diagnostic_headers[1].read_bytes()
for p in paths:
    s=p.read_text()
    assert 'BiofitDiag::Control diagnosticControl;' in s
    assert 'BiofitDiag::Trace<1024>' in s
    assert 'if(!(diagMask&BiofitDiag::IsolateLiftTx))' in s
    assert 'diagnosticControl.Request(args[0],args[1],now)' in s
    assert 'diagnosticTrace.Read(args[0],args[1],sample)' in s
    cmd=s.split('void runDiagnosticCommand(',1)[1].split('void runCommand(',1)[0]
    assert all(x not in cmd for x in ('prefs.', 'saveConfig(', 'setConfig(', 'requestCalibration=', 'pushEvent('))
print('PASS: v230 mirrored diagnostics, RAM-only command and bounded trace contract')

# FW300: compare actual processing against frozen FW231, stripping ONLY
# the two observer calls (new transport is not allowed to alter detection).
import tempfile
rate_headers=sorted(root.glob('Firmware/**/BiofitAxesRate.h'))
assert len(rate_headers)==2 and rate_headers[0].read_bytes()==rate_headers[1].read_bytes()
for p in paths:
    s=p.read_text()
    base=subprocess.check_output(['git','show','58372c5927c75792395a68606ff9f40fd061fc5b:'+str(p.relative_to(root))],cwd=root,text=True)
    current=function(s,'processSample')
    current=current.replace('    publishFastAxes(d,s.us,false);\n','').replace('  publishFastAxes(d,s.us,(d.flags&0x24)==0x24 && !(d.flags&0x10));\n','')
    marker='    setLive(d,false); // calibration branch did not calculate anatomical components'
    assert current.count(marker)==1
    current=current.replace(marker,'    setLive(d);')
    assert current==function(base,'processSample'), 'detector drift'
    origin='  p.connectionEpoch = acquiredEpoch;\n'
    assert function(s,'pushEvent').count(origin)==1
    assert function(s,'pushEvent').replace(origin,'')==function(base,'pushEvent')
    assert 'AXREV,300,2' in s
    assert 'AXMTU,' in s and 'AXPAIR,1' in s
    assert 'axesMode.mtu<45' in s and 'p[0]=0xA2;p[1]=2;' in s
    assert 'd.sourceGeneration==ac.generation' in s
    assert 'if(!evt.connectionEpoch || !linkMatches(evt.connectionEpoch))' in s
    tx=function(s,'transportTask')
    assert tx.index('timedNotify(chrEvents)')<tx.index('timedNotify(chrAxes)')
    assert 'constexpr uint32_t AXES_EVERY_MS = 50' in s
    assert 'axesMode.enabled=false;axesMode.hz=20' in s
    assert 'constexpr uint16_t Version=300;' in (p.parent/'BiofitDiagnostic.h').read_text()
with tempfile.TemporaryDirectory() as tmp:
    exe=str(Path(tmp)/'axes_rate')
    subprocess.run(['g++','-std=c++17','-Wall','-Wextra','-Werror',str(root/'tests/host/axes_rate.cpp'),'-o',exe],check=True)
    subprocess.run([exe],check=True)
print('PASS: FW231 detector exact source identity, FW300 AXES contract and DSP host checks')

import sys
subprocess.run([sys.executable,str(root/'tests/host/transport_interleavings.py')],check=True)
