"""Small C files beside the Python they speed up, compiled on first use.

`load("righting_servo")` compiles `righting_servo.c` with the system's `cc`
against the installed mujoco's headers and returns it as a ctypes library, or
None (after one warning) when there is no compiler: every caller keeps its
Python path, which is the reference. No package to install and nothing to
build by hand. `AOW_NATIVE=0` turns all of it off.

The library goes in ~/.cache/aow-sim, not the checkout (which syncs between
machines), named by a hash of the source, the flags, mujoco's version and the
platform, so an edit or an upgrade rebuilds it. 32 training workers starting
together each build their own copy and move it into place: the last one wins
and they are all the same file.
"""

from __future__ import annotations

import ctypes
import functools
import hashlib
import os
import platform
import subprocess
import tempfile
import warnings
from pathlib import Path

#: -ffp-contract=off: no fused multiply-adds, so the C rounds as Python does.
FLAGS = ["-O2", "-ffp-contract=off", "-fPIC", "-shared"]


def enabled() -> bool:
    return os.environ.get("AOW_NATIVE", "1") != "0"


@functools.lru_cache(maxsize=None)
def load(name: str):
    import mujoco
    src = Path(__file__).with_name(f"{name}.c")
    inc = Path(mujoco.__file__).parent / "include"
    key = hashlib.sha256(b"\0".join([
        src.read_bytes(), " ".join(FLAGS).encode(), mujoco.__version__.encode(),
        platform.platform().encode(), platform.machine().encode()])).hexdigest()[:16]
    cache = Path(os.environ.get("XDG_CACHE_HOME", Path.home() / ".cache")) / "aow-sim"
    lib = cache / f"{name}-{key}.so"
    try:
        if not lib.exists():
            cache.mkdir(parents=True, exist_ok=True)
            fd, tmp = tempfile.mkstemp(suffix=".so", dir=cache)
            os.close(fd)
            try:
                subprocess.run([os.environ.get("CC", "cc"), *FLAGS, f"-I{inc}", str(src),
                                "-o", tmp, "-lm"], check=True, capture_output=True, text=True)
                os.replace(tmp, lib)
            finally:
                Path(tmp).unlink(missing_ok=True)
        return ctypes.CDLL(str(lib))
    except (OSError, subprocess.CalledProcessError) as e:
        why = (getattr(e, "stderr", None) or str(e)).strip()
        warnings.warn(f"{src.name} did not compile, running its Python instead "
                      f"(slower, same results): {why[:400]}", RuntimeWarning, stacklevel=2)
        return None
