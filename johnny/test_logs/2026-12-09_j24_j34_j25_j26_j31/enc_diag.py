import serial,time,sys
s=serial.Serial("/dev/serial/by-id/usb-STMicroelectronics_STM32_STLink_0671FF575251717867104619-if02",115200,timeout=0.3,exclusive=True)
end=time.time()+900; buf=b""; last=None; t0=time.time()
keys=("E1","E2","P2","A2","B2","X2","G2","C2")
with open(sys.argv[1],"w") as f:
  while time.time()<end:
    buf+=s.read(4096); *ls,buf=buf.split(b"\n")
    for raw in ls:
      l=raw.decode("ascii","ignore").strip()
      if " E1=" not in l: continue
      d=dict(p.split("=",1) for p in l.split() if "=" in p)
      k=tuple(d.get(x) for x in keys)
      if k!=last:
        f.write(f"{time.time()-t0:6.1f}s "+" ".join(f"{x}={d.get(x)}" for x in keys)+"\n"); f.flush(); last=k
