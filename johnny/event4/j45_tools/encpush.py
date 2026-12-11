import serial,time,re
s=serial.Serial("/dev/serial/by-id/usb-STMicroelectronics_STM32_STLink_0671FF575251717867104619-if02",115200,timeout=0.3,exclusive=True)
t0=time.time(); base=None; last=0
def wrap(d): return (d+32768)%65536-32768
acc={'E1':0,'E2':0,'X2':0}; prev=None
print("ready: push the car 1.00 m forward", flush=True)
while time.time()-t0<300:
    l=s.readline().decode(errors="replace").strip()
    f=dict(re.findall(r'(\w+)=([^\s]+)', l))
    if not all(k in f for k in ('E1','E2','X2')): continue
    cur={k:int(f[k]) for k in ('E1','E2','X2')}
    if prev:
        for k in acc: acc[k]+=wrap(cur[k]-prev[k])
    prev=cur
    if time.time()-last>=2:
        last=time.time()
        print(f"{time.time()-t0:5.0f} s  E1 {acc['E1']:+6d} ({acc['E1']/5783:+.3f} m)  E2 {acc['E2']:+6d} ({acc['E2']/5783:+.3f} m)  X2 bad edges +{acc['X2']}  FW {f.get('FW')}", flush=True)
