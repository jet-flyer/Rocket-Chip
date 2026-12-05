import argparse, re, sys, time
import serial
from serial.tools import list_ports

def com_names():
    return [p.device.upper() for p in list_ports.comports()]

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seconds", type=float, default=6.0)
    ap.add_argument("--wait", type=float, default=0.0)
    ap.add_argument("--require-banner", action="store_true")
    args = ap.parse_args()

    t0 = time.time()
    listed = "COM7" in com_names()
    while not listed and (time.time() - t0) < args.wait:
        time.sleep(0.25)
        listed = "COM7" in com_names()
    print("time=" + time.strftime("%Y-%m-%d %H:%M:%S"))
    print("listed=" + str(listed).lower())
    if not listed:
        print("STATUS=NO_PORT")
        return 3

    try:
        p = serial.Serial("COM7", 115200, timeout=1, write_timeout=1)
    except Exception as e:
        print("open fail " + str(e))
        print("STATUS=OPEN_FAIL")
        return 4

    buf = b""
    end = time.time() + args.seconds
    try:
        while time.time() < end:
            buf += p.read(512)
    finally:
        p.close()

    text = buf.decode("latin1", errors="replace")
    print("bytes=" + str(len(buf)))
    ups = re.findall(r"Up:\s*(\d+)\s*s", text)
    if ups:
        print("uptime_s=" + ups[-1])
    veh = re.findall(r"Veh up:\s*(\d+)\s*s", text)
    if veh:
        print("veh_up_s=" + veh[-1])

    fault_re = re.compile(r"QP|Q_ASSERT|assert|FAULT|fault handler|g_crash|panic", re.I)
    faults = []
    for line in text.splitlines():
        if "CRCERR" in line:
            continue
        if fault_re.search(line):
            faults.append(line.strip()[:200])
    if faults:
        print("FAULT_LINES")
        for line in faults[:12]:
            print(line)

    banner = bool(re.search(r"RocketChip Ground Station|station flight|dashboard", text, re.I))
    menu = ("?  help" in text) or ("preflight" in text) or ("[main]" in text)
    mac = ("[SC] MAC" in text) or ("MAC enter" in text)
    talking = len(buf) > 0 and (banner or menu or mac or len(buf) >= 80)
    if len(buf) == 0:
        print("STATUS=SILENT")
        return 2
    if args.require_banner and not (banner or menu):
        print("STATUS=DATA_NO_BANNER")
        print(text[-400:])
        return 5
    print("STATUS=TALKING")
    print("--- tail ---")
    print(text[-600:])
    return 0

if __name__ == "__main__":
    sys.exit(main())
