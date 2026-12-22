"""Read-only Ubuntu check. No control bus, motor enable or parameter writes."""
import argparse
from datetime import datetime
from pathlib import Path
import subprocess
import sys
import time

import numpy as np
from ..core import load, save


def capture(reader):
    bus = reader.bus
    if bus.allow_control or bus.config["arm_channel"] != "can1":
        raise RuntimeError("Expected read-only can1")
    ids = [m["tx"] for m in bus.config["motors"]]
    raw = [bus.parameters[tx, 9] for tx in ids]
    print("TIMEOUT RID 9 raw J1..J7 (units unverified)", raw)
    records = []
    for _ in range(30):
        q, v, torque, stamp = reader.state()
        status = [bus.states[tx]["status"] for tx in ids]
        if any(status):
            raise RuntimeError(f"Expected disabled feedback only, status={status}")
        records.append([*q, *v, *torque, stamp])
        time.sleep(.025)
    a = np.array(records)
    if a.shape != (30, 22) or not np.isfinite(a).all() or np.any(np.diff(a[:, -1]) <= 0):
        raise RuntimeError("Invalid or stale samples")
    spread = np.ptp(a[:, :7], axis=0)
    print("Joint span deg", np.degrees(spread).round(4))
    return dict(read_only=True, timeout_raw=raw, samples_q_dq_torque_time=a,
                q_rad=np.median(a[:, :7], axis=0), span_rad=spread)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--height-mm", type=float, required=True)
    args = p.parse_args()
    if not 698 <= args.height_mm <= 1500:
        p.error("Enter J1 to metal base underside in mm (698..1500)")
    from ..drive import Reader
    reader = Reader("runs/hardware.json", read_only_probe=True)
    try:
        data = capture(reader)
    finally:
        reader.close()
    dest = Path("runs") / datetime.now().strftime("snapshot_%Y%m%d_%H%M%S_%f.json")
    save(dest, data)
    print("Snapshot", dest, "site board mm", load("runs/site.json")["board_mm"])
    if max(data["span_rad"]) > .005:
        raise RuntimeError("Position varied by >0.005 rad; no single start inferred")
    degrees = np.degrees(data["q_rad"])
    print("Median start deg", degrees, flush=True)
    subprocess.run([sys.executable, "-m", "calibration.scene_seed.audit",
                    "--height-mm", str(args.height_mm), "--start-deg", *map(str, degrees)],
                   check=True)


if __name__ == "__main__":
    main()
