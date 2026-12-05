import sys, time, serial
# usage: wdump.py OUTFILE   (station only: x -> dashboard to CLI menu, q -> debug, w -> flash stall). Never sends X.
out = sys.argv[1]
t0 = time.time()
try:
    s = serial.Serial(port=None, baudrate=115200, timeout=0.3, write_timeout=1)
    s.port = "COM7"
    s.open()
except Exception as e:
    open(out, "w").write("OPEN_FAIL %s\n" % e); sys.exit(4)
buf = bytearray()
def rd(sec):
    end = time.time() + sec
    while time.time() < end:
        buf.extend(s.read(4096))
def send(k, wait):
    buf.extend(("\n<<SEND %r at +%.1fs>>\n" % (k, time.time() - t0)).encode())
    s.write(k)
    rd(wait)
rd(1.0)
send(b"x", 1.0)
send(b"q", 1.0)
send(b"w", 6.0)
s.close()
open(out, "wb").write(bytes(buf))
print("bytes", len(buf))
