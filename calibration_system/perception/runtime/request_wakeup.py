"""Linux request-directory notifications; payloads still use the strict exchange."""
import ctypes
import os
import select
import math


class RequestWakeup:
    def __init__(self, directory):
        libc = ctypes.CDLL(None, use_errno=True)
        libc.inotify_init1.argtypes = [ctypes.c_int]
        libc.inotify_init1.restype = ctypes.c_int
        libc.inotify_add_watch.argtypes = [ctypes.c_int, ctypes.c_char_p, ctypes.c_uint32]
        libc.inotify_add_watch.restype = ctypes.c_int
        self.fd = libc.inotify_init1(os.O_CLOEXEC | os.O_NONBLOCK)
        if self.fd < 0:
            raise OSError(ctypes.get_errno(), 'inotify_init1')
        # Atomic replace (MOVED_TO) and legacy write-in-place (CLOSE_WRITE).
        if libc.inotify_add_watch(self.fd, os.fsencode(directory), 0x80 | 0x08) < 0:
            error = ctypes.get_errno()
            self.close()
            raise OSError(error, 'inotify_add_watch')

    def wait(self, timeout):
        # poll handles descriptor numbers above select()'s FD_SETSIZE limit.
        poller = select.poll()
        poller.register(self.fd, select.POLLIN)
        if poller.poll(max(0, math.ceil(timeout * 1000))):
            try:
                # Drain one bounded packet. Remaining notifications simply
                # trigger the next pass; all work is revalidated via exchange.
                os.read(self.fd, 65536)
            except BlockingIOError:
                pass

    def close(self):
        fd, self.fd = getattr(self, 'fd', -1), -1
        if fd >= 0:
            os.close(fd)
