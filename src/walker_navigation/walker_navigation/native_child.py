"""Tie one native server's lifetime to its owning coordinator on Linux."""
import ctypes
import os
import signal
import sys


def main():
    parent = int(sys.argv[1])
    if sys.platform != "linux":
        raise RuntimeError("Native Nav2 process containment requires Linux")
    # Run in the fresh interpreter, before exec, avoiding preexec_fn in a multithreaded ROS parent.
    libc = ctypes.CDLL(None, use_errno=True)
    if libc.prctl(1, int(signal.SIGKILL), 0, 0, 0) != 0:  # PR_SET_PDEATHSIG
        error = ctypes.get_errno()
        raise OSError(error, os.strerror(error))
    if os.getppid() != parent:
        sys.exit(1)
    os.execv(sys.argv[2], sys.argv[2:])


if __name__ == "__main__":
    main()
