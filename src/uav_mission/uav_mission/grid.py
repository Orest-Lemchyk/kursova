import math

FREE, UNKNOWN, BLOCKED = 0, -1, 100


class Grid:

    def __init__(self, width, height, resolution, origin, cells):
        self.width = width
        self.height = height
        self.resolution = resolution
        self.origin = origin
        self.cells = list(cells)

    @classmethod
    def blank(cls, origin, size, resolution):
        n = round(size / resolution)
        return cls(n, n, resolution, origin, [UNKNOWN] * (n * n))

    @classmethod
    def from_msg(cls, msg):
        info = msg.info
        origin = (info.origin.position.x, info.origin.position.y)
        return cls(info.width, info.height, info.resolution, origin, msg.data)

    def to_cell(self, x, y):
        col = math.floor((x - self.origin[0]) / self.resolution)
        row = math.floor((y - self.origin[1]) / self.resolution)
        return col, row

    def to_world(self, col, row):
        x = self.origin[0] + (col + 0.5) * self.resolution
        y = self.origin[1] + (row + 0.5) * self.resolution
        return x, y

    def inside(self, col, row):
        return 0 <= col < self.width and 0 <= row < self.height

    def value(self, col, row):
        return self.cells[row * self.width + col]

    def is_blocked(self, col, row):
        return not self.inside(col, row) or self.value(col, row) >= 50

    def copy(self):
        return Grid(self.width, self.height, self.resolution, self.origin, self.cells)

    def paste(self, other):
        for row in range(other.height):
            for col in range(other.width):
                value = other.value(col, row)
                if value < 0:
                    continue
                c, r = self.to_cell(*other.to_world(col, row))
                if self.inside(c, r):
                    self.cells[r * self.width + c] = value

    def clear_around(self, cell, radius):
        for dr in range(-radius, radius + 1):
            for dc in range(-radius, radius + 1):
                c, r = cell[0] + dc, cell[1] + dr
                if self.inside(c, r) and dc * dc + dr * dr <= radius * radius:
                    self.cells[r * self.width + c] = FREE

    def occupied_points(self):
        return [self.to_world(i % self.width, i // self.width)
                for i, value in enumerate(self.cells) if value >= 50]

    def inflate(self, margin):
        radius = math.ceil(margin / self.resolution)
        result = self.copy()
        for row in range(self.height):
            for col in range(self.width):
                if self.value(col, row) < 50:
                    continue
                for dr in range(-radius, radius + 1):
                    for dc in range(-radius, radius + 1):
                        c, r = col + dc, row + dr
                        if self.inside(c, r) and dc * dc + dr * dr <= radius * radius:
                            result.cells[r * self.width + c] = BLOCKED
        return result

    def line_is_free(self, a, b):
        steps = max(abs(b[0] - a[0]), abs(b[1] - a[1])) * 2
        for i in range(steps + 1):
            t = i / steps if steps else 0.0
            col = round(a[0] + (b[0] - a[0]) * t)
            row = round(a[1] + (b[1] - a[1]) * t)
            if self.is_blocked(col, row):
                return False
        return True
