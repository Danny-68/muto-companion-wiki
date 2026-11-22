import json, socket, sys, time, gpiod
label, seconds = sys.argv[1], float(sys.argv[2])
PINS=[26,19,13]
def beep(n=3):
    s=socket.create_connection(("127.0.0.1",8420),timeout=2)
    s.sendall((json.dumps({"op":"buzzer","timeout":n})+"\n").encode()); s.recv(1024); s.close()
chip=gpiod.Chip("gpiochip15"); lines={}
for p in PINS:
    l=chip.get_line(p); l.request(consumer="press_win",type=gpiod.LINE_REQ_DIR_IN,flags=gpiod.LINE_REQ_FLAG_BIAS_PULL_UP); lines[p]=l
time.sleep(0.05)
prev={p:lines[p].get_value() for p in PINS}
print(f"[{label}] start:", {f"GPIO{p}":v for p,v in prev.items()}, flush=True)
beep(3)
t0=time.time(); presses={p:0 for p in PINS}; ev=[]
while time.time()-t0<seconds:
    for p in PINS:
        v=lines[p].get_value()
        if v!=prev[p]:
            if v==0: presses[p]+=1
            ev.append((round(time.time()-t0,1),p,v)); prev[p]=v
    time.sleep(0.002)
print(f"[{label}] keer ingedrukt per pin:", {f"GPIO{p}":presses[p] for p in PINS})
print(f"[{label}] eindstand:", {f"GPIO{p}":prev[p] for p in PINS})
for p in PINS: lines[p].release()
chip.close()
