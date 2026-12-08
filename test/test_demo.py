from pathlib import Path
import math
import sys
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
from avoidance import velocity


def test_crossing():
    poses = ET.parse(ROOT / "worlds/twelve_robots.sdf").findall(".//include/pose")
    states = [(*map(float, p.text.split()[:2]), 0., 0.) for p in poses]
    goals = [(200-x, -y) for x, y, _, _ in states]
    minimum = math.inf
    for _ in range(1800):
        updated = []
        for i, (x, y, _, _) in enumerate(states):
            vx, vy = velocity(i, states, goals[i], 12., 5.)
            assert math.hypot(vx, vy) <= 5.000001
            updated.append((x + .05*vx, y + .05*vy, vx, vy))
        states = updated
        minimum = min(minimum, *(math.dist(a[:2], b[:2]) for i, a in enumerate(states)
                                 for b in states[i+1:]))
    error = max(math.dist(s[:2], g) for s, g in zip(states, goals))
    print(f"minimum separation {minimum:.3f}, maximum final error {error:.3f}")
    assert minimum >= 12 and error < 1


if __name__ == "__main__":
    test_crossing()
