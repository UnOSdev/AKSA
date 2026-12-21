"""Terrain height grid shared by the world generator, entity_mover and perception.

The grid is a square centred on the world origin, in Gazebo ENU metres. Each cell is split into
two triangles along the diagonal from its (low x, low y) corner to its (high x, high y) corner.
The generator builds the visual mesh with the same split, so height() returns exactly the surface
that the cameras see. Standard library only.
"""
import json


class Terrain:
    def __init__(self, half, step, heights):
        """heights[i][j] is the height at x = -half + i * step, y = -half + j * step."""
        self.half = float(half)
        self.step = float(step)
        self.heights = heights
        self.size = len(heights)

    @classmethod
    def load(cls, path):
        with open(path) as f:
            d = json.load(f)
        return cls(d["half"], d["step"], d["heights"])

    def save(self, path):
        with open(path, "w") as f:
            json.dump(
                {"half": self.half, "step": self.step, "heights": self.heights},
                f,
                separators=(",", ":"),
            )
            f.write("\n")

    def height(self, x, y):
        """Ground height at (x, y); points outside the grid take the value at its edge."""
        last = self.size - 1
        u = min(max((x + self.half) / self.step, 0.0), float(last))
        v = min(max((y + self.half) / self.step, 0.0), float(last))
        i, j = min(int(u), last - 1), min(int(v), last - 1)
        fx, fy = u - i, v - j
        h00, h11 = self.heights[i][j], self.heights[i + 1][j + 1]
        if fy <= fx:
            h10 = self.heights[i + 1][j]
            return h00 + (h10 - h00) * fx + (h11 - h10) * fy
        h01 = self.heights[i][j + 1]
        return h00 + (h11 - h01) * fx + (h01 - h00) * fy
