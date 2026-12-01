"""Publish a completed sibling directory without replacing an occupied name."""
import ctypes
import errno
import os
import sys

from .contracts import Refusal


def publish_bundle(stage, output):
    libc = ctypes.CDLL(None, use_errno=True)
    source, destination = os.fsencode(stage), os.fsencode(output)
    if sys.platform == 'darwin' and hasattr(libc, 'renamex_np'):
        result = libc.renamex_np(source, destination, 4)  # RENAME_EXCL
    elif sys.platform.startswith('linux') and hasattr(libc, 'renameat2'):
        result = libc.renameat2(-100, source, -100, destination, 1)  # AT_FDCWD, RENAME_NOREPLACE
    else:
        raise Refusal('unsupported', 'Exclusive directory publication unavailable')
    if result:
        error = ctypes.get_errno()
        if error in (errno.EEXIST, errno.ENOTEMPTY):
            raise Refusal('conflict', f'Bundle destination already occupied: {output}')
        raise OSError(error, os.strerror(error), output)
