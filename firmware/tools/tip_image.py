"""stub.hex + firmware.bin -> tip.bin, the one file that goes on a fingertip. Runs by itself after `pio run -e fingertip_v3`."""

import zlib
from pathlib import Path

PAGE, MAGIC = 2048, 0x33504954  # must match src/fingertip/tip_boot.h


def seal(app: bytes) -> bytes:
    """Put magic, length and CRC into the vector table's unused words."""
    app = bytearray(app + b"\xff" * (-len(app) % 8))
    if any(app[0x1C:0x28]) or len(app) > 62 * 1024:
        raise ValueError("not a fingertip firmware.bin")
    app[0x1C:0x20], app[0x20:0x24] = MAGIC.to_bytes(4, "little"), len(app).to_bytes(4, "little")
    app[0x24:0x28] = zlib.crc32(app[0x28:], zlib.crc32(app[:0x24])).to_bytes(4, "little")
    return bytes(app)


def image(stub: bytes, app: bytes) -> bytes:
    if len(stub) > PAGE:
        raise ValueError("the stub is larger than its page")
    return stub.ljust(PAGE, b"\xff") + seal(app)


def _build(target, source, env):
    d = Path(env.subst("$BUILD_DIR"))
    stub = bytes.fromhex(
        (Path(env.subst("$PROJECT_DIR")) / "src/fingertip_stub/stub.hex").read_text()
    )
    (d / "tip.bin").write_bytes(image(stub, (d / "firmware.bin").read_bytes()))
    print("wrote", d / "tip.bin")


try:
    Import("env")  # noqa: F821  only exists inside PlatformIO
except NameError:
    pass
else:
    env.AddPostAction("$BUILD_DIR/firmware.bin", _build)  # noqa: F821
