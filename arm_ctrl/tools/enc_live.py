#!/usr/bin/env python3
"""Live encoder count from the kernel rotary-encoder device (no extra modules).

    python3 tools/enc_live.py            # Ctrl+C to stop
Turn the arm by hand and read the count. Press Enter to zero it.
"""
import glob, os, select, struct, sys

EV_REL = 2
FMT = 'llHHi'                     # struct input_event on 64-bit Linux
SZ = struct.calcsize(FMT)


def find_device():
    for d in glob.glob('/sys/class/input/event*'):
        try:
            if 'rotary' in open(d + '/device/name').read():
                return '/dev/input/' + os.path.basename(d)
        except OSError:
            pass
    sys.exit('no rotary encoder device found (check config.txt overlay)')


def main():
    path = find_device()
    fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK)
    count = 0
    watch = [fd, sys.stdin]
    print(f'reading {path}. Turn the arm; press Enter to zero, Ctrl+C to quit.\n')
    try:
        while True:
            r, _, _ = select.select(watch, [], [], 0.2)
            if sys.stdin in r:
                if sys.stdin.readline():
                    count = 0
                else:                      # no keyboard (stdin closed)
                    watch = [fd]
            if fd in r:
                data = os.read(fd, SZ * 64)
                for i in range(0, len(data) - SZ + 1, SZ):
                    _, _, typ, _, val = struct.unpack(FMT, data[i:i + SZ])
                    if typ == EV_REL:
                        count += val
            sys.stdout.write(f'\r  count = {count:7d}     ')
            sys.stdout.flush()
    except KeyboardInterrupt:
        print(f'\nfinal count = {count}')


if __name__ == '__main__':
    main()
