"""Read DM software versions and TIMEOUT on the patched Ubuntu reader."""
from datetime import datetime
from pathlib import Path
import time

from real_robot.protocol import unpack
from ..core import save


def read_version(bus, tx, rx):
    if bus.allow_control or bus.config["arm_channel"] != "can1":
        raise RuntimeError("Requires read-only arm bus on can1")
    # Fixed 0x33 read command. Keep the control protocol's RID table unchanged.
    header = tx.to_bytes(2, "little") + bytes([0x33, 14])
    bus.send(0x7FF, header + bytes(4))
    deadline = time.monotonic() + .25
    while time.monotonic() < deadline:
        try:
            raw, _, flags, _ = bus.sock.recvmsg(72)
        except BlockingIOError:
            time.sleep(.001)
            continue
        frame = unpack(raw, flags)
        if frame and frame[0] == rx and len(frame[1]) == 8 and frame[1][:4] == header:
            return int.from_bytes(frame[1][4:], "little")
    return None


def main():
    from ..drive import Reader
    reader = Reader("runs/hardware.json", read_only_probe=True)
    rows = []
    try:
        bus = reader.bus
        for m in bus.config["motors"]:
            reader.state()
            if any(s["status"] != 0 for s in bus.states.values()):
                raise RuntimeError("Expected disabled feedback on all seven axes")
            tx, rx = m["tx"], m["rx"]
            version = read_version(bus, tx, rx)
            timeout = bus.parameters[tx, 9]
            label = "no reply" if version is None else f"{version} (0x{version:08X})"
            print(f"J{tx} {m['model']} SW_RAW={label} TIMEOUT_RAW={timeout}")
            rows.append(dict(tx=tx, rx=rx, model=m["model"], sw_raw=version,
                             timeout_raw=timeout))
    finally:
        reader.close()
    dest = Path("runs") / datetime.now().strftime("dm_versions_%Y%m%d_%H%M%S_%f.json")
    save(dest, dict(read_only=True, timeout_unit_verified=False, motors=rows))
    print("Report", dest)


if __name__ == "__main__":
    main()
