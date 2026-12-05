"""Type stubs for :mod:`vamp.redirect_stream`."""

from typing import IO

class RedirectStream:
    stream: IO[str]
    file: str
    fd: IO[str]
    dup_stream: int
    @staticmethod
    def _flush_c_stream(stream: IO[str]) -> None: ...
    def __init__(self, stream: IO[str] = ..., file: str = ...) -> None: ...
    def __enter__(self) -> None: ...
    def __exit__(self, *_: object) -> None: ...
