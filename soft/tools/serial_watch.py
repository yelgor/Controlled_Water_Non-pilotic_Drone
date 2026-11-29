import serial, re, time, sys, os
log = open(sys.argv[1], 'a'); cmdf = sys.argv[2]
pat = re.compile(r"link:(\S+)\s+(\S+) \| газ CH3=\s*(\d+) кермо CH1=\s*(\d+) \| L=\s*(\d+) R=\s*(\d+).*поворот\s+([-+\d.]+)°/с кут\s+([-+\d]+)° компас\s+(\d+)°")
last_state=None; last_emit=0; last_yaw=None; was_err=False
while True:
    try:
        s = serial.Serial('/dev/ttyACM0', 115200, timeout=0.3)
        if was_err: print('плата знову підключена', flush=True); was_err=False
        while True:
            if os.path.exists(cmdf) and os.path.getsize(cmdf):
                c=open(cmdf).read(); open(cmdf,'w').close(); s.write((c.strip()+"\n").encode()); print("-> sent:", c.strip(), flush=True)
            line = s.readline().decode(errors='replace').strip()
            if not line: continue
            log.write(line+"\n"); log.flush()
            m = pat.search(line)
            if not m:
                if not line.startswith('link') and len(line) > 8: print("ESP:", line, flush=True)
                continue
            link, st, thr, ste, L, R, gz, yaw, mag = m.groups()
            gz=float(gz); yaw=int(yaw); now=time.time()
            state=(link,st)
            active = int(thr) > 200 or abs(gz) > 3 or (last_yaw is not None and abs(yaw-last_yaw) > 5)
            if state != last_state or (active and now-last_emit > 1.5):
                print(f"{link} {st} газ={thr} кермо={ste} L={L} R={R} | поворот {gz:+.1f}°/с кут {yaw:+d}° компас {mag}°", flush=True)
                last_state=state; last_emit=now; last_yaw=yaw
    except Exception as e:
        if not was_err: print("плату від'єднано від USB", flush=True)
        was_err=True; time.sleep(2)
