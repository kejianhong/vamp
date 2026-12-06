import ctypes
import os
import sys
from typing import IO


class RedirectStream:
    stream: IO[str]
    file: str
    fd: IO[str]
    dup_stream: int

    @staticmethod
    def _flush_c_stream(stream: IO[str]) -> None:
        try:
            streamname = stream.name[1:-1]
            libc = ctypes.CDLL(None)
            libc.fflush(ctypes.c_void_p.in_dll(libc, streamname))
        except Exception:
            ...

    def __init__(self, stream: IO[str] = sys.stdout, file: str = os.devnull) -> None:
        self.stream = stream
        self.file = file

    def __enter__(self) -> None:
        self.stream.flush()  # ensures python stream unaffected
        self.fd = open(self.file, "w+")
        self.dup_stream = os.dup(self.stream.fileno())
        os.dup2(self.fd.fileno(), self.stream.fileno())  # replaces stream

    def __exit__(self, *_: object) -> None:
        RedirectStream._flush_c_stream(self.stream)  # ensures C stream buffer empty
        os.dup2(self.dup_stream, self.stream.fileno())  # restores stream
        os.close(self.dup_stream)
        self.fd.close()
