import math
import os

# adds n vertices in a cycle around the origin, with cycle edges
def add_cycle(lines: list[str], n: int, radius: float, start_angle: float, next_vertex: int) -> list[int]:
    vertices = list(range(next_vertex, next_vertex + n))
    for (i, v) in enumerate(vertices):
        angle = 2 * math.pi * i / n
        x = int(round(radius * math.sin(angle + start_angle)))
        y = int(round(radius * math.cos(angle + start_angle)))
        lines.append(f"V{v}({x},{y})")
    
    lines.append(f"P({vertices[0]}..={vertices[-1]}, {vertices[0]})")
        
    return vertices


def build_graph(n: int):
    lines = []
    
    r0 = 800
    tau = 2 * math.pi
    dv = tau * r0 / n
    inner_vs = add_cycle(lines, n, r0, 0.0, 0)
    outher_vs1 = add_cycle(lines, n + 1, r0 + dv, tau / (2 * (n + 1)), inner_vs[-1] + 1)
    outher_vs2 = add_cycle(lines, n + 1, r0 + 2 * dv, -0.5 * tau / (2 * (n + 1)), outher_vs1[-1] + 1)
    
    for (i, u, v1, v2) in zip(range(0, n - 1), inner_vs, outher_vs1, outher_vs2):
        lines.append(f"E{u},{v1}")
        lines.append(f"E{u},{v2}")
    lines.append(f"E{inner_vs[-1]},{outher_vs1[-2]}")
    lines.append(f"E{inner_vs[0]},{outher_vs1[-1]}")
    lines.append(f"E{inner_vs[-2]},{outher_vs2[-2]}")
    lines.append(f"E{inner_vs[-1]},{outher_vs2[-1]}")
    
    for i in range(2, n - 3):
        lines.append(f"E{inner_vs[-1]},{inner_vs[i]}")
    
    filename = f"{n}.txt"
    with open(filename, "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")

if __name__ == "__main__":
    # creates graphs with resolution from 3 to including 100.
    for num_vertices in range(3, 100 + 1):
        build_graph(num_vertices)
