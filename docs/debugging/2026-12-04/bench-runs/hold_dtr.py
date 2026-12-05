import sys, time, serial
from serial.tools import list_ports
# Hold COM7 open with DTR up, read nothing. Every open is under a process-level timeout set by the caller.
hold = float(sys.argv[1]) if len(sys.argv) > 1 else 60.0
poll = float(sys.argv[2]) if len(sys.argv) > 2 else 8.0
t0 = time.time()
while time.time() - t0 < poll:
    if any(p.device.upper() == "COM7" for p in list_ports.comports()):
        break
    time.sleep(0.1)
else:
    print("NO_PORT after %.1fs" % (time.time() - t0)); sys.exit(3)
print("found_after=%.2fs" % (time.time() - t0), flush=True)
try:
    s = serial.Serial(port=None, baudrate=115200, timeout=1, write_timeout=1)
    s.port = "COM7"
    s.dtr = True
    s.rts = False
    s.open()
    s.dtr = True
except Exception as e:
    print("OPEN_FAIL", e); sys.exit(4)
print("opened=%s dtr=%s" % (time.strftime("%H:%M:%S"), s.dtr), flush=True)
time.sleep(hold)   # no read, no write
s.close()
print("closed=%s held=%.1fs" % (time.strftime("%H:%M:%S"), hold))
