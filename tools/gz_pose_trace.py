"""Lê `gz topic -e -t .../pose/info` na entrada padrão e imprime `t_s,x_m,y_m,yaw_rad` do modelo dado."""
import math
import re
import sys

NUMBER = r"([-+0-9.eE]+)"


def field(block: str, name: str) -> float:
    match = re.search(rf"^\s*{name}: {NUMBER}", block, re.MULTILINE)
    return float(match.group(1)) if match else 0.0


def main(model: str) -> None:
    buffer: list[str] = []
    for line in sys.stdin:
        if line.strip():
            buffer.append(line)
            continue
        text = "".join(buffer)
        buffer = []
        marker = f'  name: "{model}"'
        start = text.find(marker)
        header = re.search(r"sec: (\d+)\s+nsec: (\d+)", text)
        if start < 0 or header is None:
            continue
        pose = text[start:].split("pose {")[0]
        position = pose.split("orientation")[0]
        orientation = pose.split("orientation")[1] if "orientation" in pose else ""
        yaw = 2 * math.atan2(field(orientation, "z"), field(orientation, "w") or 1.0)
        t_s = int(header.group(1)) + int(header.group(2)) * 1e-9
        print(f"{t_s:.3f},{field(position, 'x'):.4f},{field(position, 'y'):.4f},{yaw:.4f}", flush=True)


if __name__ == "__main__":
    main(sys.argv[1])
