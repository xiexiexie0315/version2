"""PTY hardware substitute. Independent wire encoder; assert viewer never writes bytes."""
import errno
import os
import pty
import select
import struct
import subprocess
import sys
import tempfile
import time
import tty
from pathlib import Path

def crc(data, poly, initial):
    value = initial
    for byte in data:
        value ^= byte
        for _ in range(8):
            value = (value >> 1) ^ (poly if value & 1 else 0)
    return value

def frame(timestamp, ident=2):
    payload = struct.pack("<I9f", timestamp, 0.9238795, 0, 0.3826834, 0,
                          0.25, 0.5, -0.125, -0.25, 0) if ident == 2 else struct.pack("<I3f",timestamp,0,0,0)
    head = bytes([0x5a,len(payload),ident])
    data = head+bytes([crc(head,0x8c,0xff)])+payload
    return data+struct.pack("<H",crc(data,0x8408,0xffff))

master, slave = pty.openpty()
tty.setraw(slave)
os.set_blocking(master,False)
# PTYs do not implement USB DTR/RTS ioctls. This test shim ignores only those
# unsupported PTY line-control calls, without affecting actual serial I/O.
shim = r"""
#define _GNU_SOURCE
#include <dlfcn.h>
#include <stdarg.h>
#include <sys/ioctl.h>
#include <unistd.h>
int ioctl(int fd, unsigned long req, ...) {
  va_list ap; va_start(ap,req); void *arg=va_arg(ap,void*); va_end(ap);
  if (isatty(fd) && (req==TIOCMBIS || req==TIOCMBIC || req==TIOCMSET)) return 0;
  return ((int(*)(int,unsigned long,...))dlsym(RTLD_NEXT,"ioctl"))(fd,req,arg);
}
"""
with tempfile.TemporaryDirectory(prefix="handeye_pty_") as folder:
    src=Path(folder)/"shim.c"; lib=Path(folder)/"shim.so"
    src.write_text(shim)
    subprocess.run(["cc","-shared","-fPIC",str(src),"-ldl","-o",str(lib)],check=True)
    env=dict(os.environ,LD_PRELOAD=str(lib))
    with tempfile.TemporaryFile(mode="w+") as log:
        process=subprocess.Popen([sys.argv[1],"--session-config",sys.argv[2],
                                  "--port",os.ttyname(slave),"--duration","2"],
                                 stdout=log,stderr=log,env=env)
        timestamp=0
        try:
            start=time.monotonic()
            while process.poll() is None and time.monotonic()-start<8:
                timestamp+=20
                data=frame(timestamp,8)+frame(timestamp)
                os.write(master,data[:7]); os.write(master,data[7:])
                if select.select([master],[],[],0.018)[0]:
                    returned=os.read(master,4096)
                    assert not returned, "RX-only viewer sent wire bytes: "+repr(returned)
            assert process.wait(timeout=2)==0
            log.seek(0); output=log.read()
            assert "q_wxyz=[" in output and "bullet_speed_m_s=0" in output, output
            assert "-0.3826834" in output, "viewer did not convert q y/z to SP FLU: "+output
            assert "crc8=0 crc16=0" in output, output
            print("PASS: actual C++ viewer receives fragmented mixed-ID frames and sends no bytes")
        finally:
            if process.poll() is None: process.kill(); process.wait()
os.close(master);os.close(slave)
