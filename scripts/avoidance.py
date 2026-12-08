"""World-frame velocity policy for the quick demo."""
from math import hypot


def velocity(index, states, goal, safety, speed):
    x, y, _, _ = states[index]
    vx, vy = goal[0] - x, goal[1] - y
    scale = speed / max(speed, hypot(vx, vy))
    vx, vy = vx * scale, vy * scale
    for j, (nx, ny, nvx, nvy) in enumerate(states):
        if j == index:
            continue
        dx, dy = x - nx, y - ny
        distance = hypot(dx, dy)
        if distance == 0:
            return 0.0, 0.0
        ux, uy = dx / distance, dy / distance
        closing = max(0.0, (nvx - vx) * ux + (nvy - vy) * uy)
        influence = 3 * safety + min(closing, 2 * speed)
        strength = 2 * speed * max(0.0, (influence - distance) / (influence - safety))
        # Outward repulsion plus a common passing side to break head-on symmetry.
        vx += strength * (ux - uy)
        vy += strength * (uy + ux)
    scale = speed / max(speed, hypot(vx, vy))
    return vx * scale, vy * scale
