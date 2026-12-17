import math


def smooth(grid, cells, iterations=-1):
    points = list(cells)
    done = 0
    while iterations < 0 or done < iterations:
        shorter = shortcut_pass(grid, points)
        done += 1
        if len(shorter) == len(points):
            break
        points = shorter
    return points


def shortcut_pass(grid, points):
    if len(points) < 3:
        return points
    result = [points[0]]
    i = 0
    while i < len(points) - 1:
        j = len(points) - 1
        while j > i + 1 and not grid.line_is_free(points[i], points[j]):
            j -= 1
        result.append(points[j])
        i = j
    return result


def path_length(points):
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))


def count_turns(points):
    turns = 0
    for a, b, c in zip(points, points[1:], points[2:]):
        first = math.atan2(b[1] - a[1], b[0] - a[0])
        second = math.atan2(c[1] - b[1], c[0] - b[0])
        if abs(math.remainder(second - first, math.tau)) > 1e-3:
            turns += 1
    return turns


def count_moves(cells):
    straight = diagonal = 0
    for a, b in zip(cells, cells[1:]):
        if a[0] != b[0] and a[1] != b[1]:
            diagonal += 1
        else:
            straight += 1
    return straight, diagonal
