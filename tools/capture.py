#!/usr/bin/env python3
"""Save everything the robot prints into logs/, straight from the USB port.

For long outputs (Tune: PID Data prints a few hundred KB) that the VS Code
terminal would cut off. Plug the brain (or the controller) into the Mac by USB,
close the VEX extension's terminal so it lets go of the port, then:

    python3 tools/capture.py                 # finds the port, saves to logs/
    python3 tools/capture.py --port /dev/cu.usbmodem1103
    python3 tools/capture.py --until "PID DATA END"    # the default

Start it BEFORE running the routine. It stops on its own when it sees the
--until text, or on Ctrl-C, and prints the file name.

The brain shows up as two ports; it listens on all of them and keeps whatever
arrives. Needs pyserial (`pip3 install pyserial`).
"""
import datetime
import glob
import os
import sys
import time

try:
    import serial
except ImportError:
    sys.exit("needs pyserial: pip3 install pyserial")

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def arg(name, default=None):
    if name in sys.argv:
        i = sys.argv.index(name)
        if i + 1 < len(sys.argv):
            return sys.argv[i + 1]
    return default


def main():
    port = arg("--port")
    until = arg("--until", "PID DATA END")
    ports = [port] if port else sorted(glob.glob("/dev/cu.usbmodem*"))
    if not ports:
        sys.exit("no /dev/cu.usbmodem* port: is the brain plugged in by USB and on?")

    opened = []
    for p in ports:
        try:
            opened.append(serial.Serial(p, 115200, timeout=0))
        except serial.SerialException as e:
            print("can't open %s (%s) -- close the VEX terminal if it is open" % (p, e))
    if not opened:
        sys.exit("no port could be opened")

    os.makedirs(os.path.join(REPO, "logs"), exist_ok=True)
    name = "serial-%s.txt" % datetime.datetime.now().strftime("%m%d-%H%M%S")
    path = os.path.join(REPO, "logs", name)
    print("listening on %s" % ", ".join(s.port for s in opened))
    print("saving to logs/%s -- run the routine now; Ctrl-C to stop" % name)

    total = 0
    tail = b""
    last_report = time.time()
    with open(path, "wb") as f:
        try:
            while True:
                got = False
                for s in opened:
                    data = s.read(65536)
                    if data:
                        got = True
                        f.write(data)
                        total += len(data)
                        tail = (tail + data)[-4096:]
                if until and until.encode() in tail:
                    # Give the last lines a moment to arrive.
                    end = time.time() + 1.0
                    while time.time() < end:
                        for s in opened:
                            data = s.read(65536)
                            if data:
                                f.write(data)
                                total += len(data)
                        time.sleep(0.05)
                    print("\nsaw '%s', stopping" % until)
                    break
                if time.time() - last_report > 2:
                    sys.stdout.write("\r%d KB" % (total // 1024))
                    sys.stdout.flush()
                    last_report = time.time()
                if not got:
                    time.sleep(0.01)
        except KeyboardInterrupt:
            print("\nstopped")
    print("%d KB saved to logs/%s" % (total // 1024, name))
    if "PID DATA" in open(path, errors="replace").read(100000000):
        print("next: python3 tools/piddata.py logs/%s" % name)


if __name__ == "__main__":
    main()
