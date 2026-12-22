"""Stage Windows DM_Device DLLs for backends using ANSI LoadLibrary paths.

File preparation only: no native loading, adapter access or CAN operations.
"""
from __future__ import annotations

import hashlib
import os
import tempfile
from pathlib import Path


def _write_atomic(path, data):
    if path.exists() and path.read_bytes() == data:
        return
    fd, temporary = tempfile.mkstemp(prefix=path.name + ".", suffix=".tmp", dir=path.parent)
    try:
        with os.fdopen(fd, "wb") as handle:
            handle.write(data)
        os.replace(temporary, path)
    finally:
        Path(temporary).unlink(missing_ok=True)


def prepare_windows_sdk(sdk_path, cache_root=None):
    """Return an absolute ASCII SDK path, preserving original bundled files.

    The cache key covers names and contents, including the adjacent libusb DLL.
    New SDK/dependency versions therefore get separate immutable cache paths.
    """
    source = Path(sdk_path).resolve()
    if not source.is_file():
        raise FileNotFoundError(f"DM_Device SDK missing: {source}")
    if str(source).isascii():
        return source
    payloads = {source.name: source.read_bytes()}
    usb = source.with_name("libusb-1.0.dll")
    if usb.is_file():
        payloads[usb.name] = usb.read_bytes()
    digest = hashlib.sha256()
    for name, data in sorted(payloads.items()):
        digest.update(name.encode("utf-8") + b"\0")
        digest.update(hashlib.sha256(data).digest())
    roots = [Path(cache_root)] if cache_root is not None else [
        Path(__file__).resolve().parents[1] / ".large-arm-dm-sdk",
        Path(tempfile.gettempdir()) / ".large-arm-dm-sdk",
    ]
    errors = []
    for root in roots:
        destination = root.resolve() / digest.hexdigest()[:16]
        if not str(destination / source.name).isascii():
            errors.append(f"cache path is not ASCII: {destination}")
            continue
        try:
            destination.mkdir(parents=True, exist_ok=True)
            for name, data in payloads.items():
                _write_atomic(destination / name, data)
            return destination / source.name
        except OSError as exc:
            errors.append(f"{destination}: {exc}")
    raise RuntimeError("Cannot prepare ASCII DM_Device SDK cache: " + "; ".join(errors))
