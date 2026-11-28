#!/usr/bin/env python3
# restart_test.py: AMYboard USB expander stream restart test.
# Each cycle: idle 5-30 s, then 10 s of duplex audio, alternating
#   alsa:    arecord 10 s + aplay (1 kHz -12 dBFS) starting 1 s later, plain alsa-utils
#   rtaudio: amyx-test meter --backend rtaudio-alsa --split --frames 128 --rt 70 (440 Hz tone)
# Board stats are read 3.5 s after start (A) and ~1 s before the end (B). Asserts:
#   |in_corr_ppm| never reaches the 1000 ppm clamp; in_ring_avg within +-64 of
#   in_target at A; between A and B no underrun/overrun/missed USB frame either way;
#   capture glitch-free (alsa: sine-recurrence residual on the looped 1 kHz tone;
#   rtaudio: amyx-test's discontinuity count).
import serial, sys, time, ast, random, subprocess, wave, os
# Needs: the expander firmware on the board, its REPL at /dev/amyboard-repl,
# alsa-utils, pyserial, numpy, and a built ../amyx-test. The alsa mode checks
# the capture through an analog line-out -> line-in loop cable.
# usage: restart_test.py [CYCLES=20] [SEED=1] [WORKDIR=/tmp] [OUT_CHANNELS=2]
#   OUT_CHANNELS=4 plays 4 channels (UAC2 alt 2; ch 3/4 = copy of 1/2, which the
#   board ignores unless an AMY AUDIO_EXT oscillator is running).
import numpy as np
N=int(sys.argv[1]) if len(sys.argv)>1 else 20
random.seed(int(sys.argv[2]) if len(sys.argv)>2 else 1)
SP=sys.argv[3] if len(sys.argv)>3 else '/tmp'
OC=int(sys.argv[4]) if len(sys.argv)>4 else 2
AMYX=os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),'amyx-test')
TONE=os.path.join(SP,'restart_tone1k_%dch.wav' % OC)
if not os.path.exists(TONE):
    sr=44100; t=np.arange(8*sr)/sr; v=(10**(-12/20)*32767*np.sin(2*np.pi*1000*t)).astype('<i2')
    w=wave.open(TONE,'wb'); w.setnchannels(OC); w.setsampwidth(2); w.setframerate(sr); w.writeframes(np.repeat(v[:,None],OC,1).tobytes()); w.close()
DEV='hw:CARD=AMYboard,DEV=0'
ser=serial.Serial('/dev/amyboard-repl',115200,timeout=0.05)
def repl(cmd, want=b'}'):
    ser.reset_input_buffer(); ser.write(cmd.encode()+b'\r\n'); out=b''; t=time.time()
    while want not in out and time.time()-t<3: out+=ser.read(8192)
    return out
repl('import tulip', b'>>>')
def stats(reset=False):
    out=repl('print(tulip.usb_audio_stats(%s))' % ('True' if reset else ''))
    return ast.literal_eval(out[out.index(b'{'):out.index(b'}')+1].decode())
target=ast.literal_eval(repl('print(tulip.usb_audio())').split(b'\n')[1].strip().decode())['in_target']
def glitches_alsa(path):
    w=wave.open(path); x=np.frombuffer(w.readframes(w.getnframes()),'<i2').reshape(-1,2).astype(float)
    sr=44100; env=np.abs(x[:,0]); onset=np.argmax(env>2000)
    a=onset+int(0.3*sr); b=min(len(x), onset+int(8.0*sr)) - int(0.3*sr)
    if b<=a: return 1e9, 0
    y=x[a:b]; worst=0; ev=0
    for c in range(2):
        v=y[:,c]; pk=np.max(np.abs(v)); w0=2*np.pi*1000/sr
        r=np.abs(v[2:]-2*np.cos(w0)*v[1:-1]+v[:-2]); thr=max(0.01*pk,8)
        bad=np.where(r>thr)[0]; ev+=int(np.sum(np.diff(bad)>8)+ (1 if len(bad) else 0)); worst=max(worst,r.max()/pk)
    return ev, worst
fails=0
print("cyc mode   idle | corr_min corr_max avgA | dUnderO dOverO dUnderI dOverI dMissO dMissI | glitches | result")
for cyc in range(N):
    idle=random.uniform(5,30); time.sleep(idle)
    mode='alsa' if cyc%2==0 else 'rtaudio'
    stats(True)
    t0=time.time()
    if mode=='alsa':
        cap=os.path.join(SP,'rt_cap.wav')
        pa=subprocess.Popen(['arecord','-q','-D',DEV,'-f','S16_LE','-r','44100','-c','2','-d','10',cap])
        time.sleep(1.0)
        pp=subprocess.Popen(['aplay','-q','-D',DEV,TONE])
    else:
        pa=subprocess.Popen([AMYX,'meter','--backend','rtaudio-alsa','--split','--out-channels',str(OC),'--frames','128','--rt','70','--tone','--tone-freq','440','--level','-12','--seconds','10'],stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
        pp=None
    time.sleep(max(0,3.5-(time.time()-t0))); A=stats()
    time.sleep(max(0,9.0-(time.time()-t0))); B=stats()
    if pp: pp.wait()
    out=pa.communicate()[0] if mode=='rtaudio' else (pa.wait() and '')
    C=stats()
    if mode=='alsa': g,worst=glitches_alsa(cap)
    else:
        line=[l for l in (out or '').splitlines() if l.startswith('summary')]
        g=int(line[0].split('discontinuities L ')[1].split()[0])+int(line[0].split(' R ')[1].split(',')[0]) if line else 1e9
    d=lambda k: B[k]-A[k]
    deltas=[d('out_underruns'),d('out_overruns'),d('in_underruns'),d('in_overruns'),d('out_usb_frames_missed'),d('in_usb_frames_missed')]
    ok = max(abs(C['in_corr_min']),abs(C['in_corr_max']))<1000 and abs(A['in_ring_avg']-target)<=64 and not any(deltas) and g==0
    fails+= not ok
    print(f"{cyc:3d} {mode:7s} {idle:4.1f} | {C['in_corr_min']:5d} {C['in_corr_max']:5d} {A['in_ring_avg']:4d} | "+' '.join(f"{v:6d}" for v in deltas)+f" | {g} | {'OK' if ok else 'FAIL'}", flush=True)
print(f"{N-fails}/{N} cycles OK")
sys.exit(1 if fails else 0)
