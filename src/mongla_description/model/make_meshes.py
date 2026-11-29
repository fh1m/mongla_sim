"""Generate original proxy meshes, not a redistribution of Onshape solids."""
import math
from pathlib import Path
import sys
from struct import pack


def quad(a, b, c, d):
    return [(a, b, c), (a, c, d)]


def tube(outer, inner, half, samples=64):
    def ring(r, z, i):
        a = math.tau * i / samples
        return (r * math.cos(a), r * math.sin(a), z)
    for i in range(samples):
        j = i + 1
        ol, OL = ring(outer, -half, i), ring(outer, -half, j)
        ou, OU = ring(outer, half, i), ring(outer, half, j)
        il, IL = ring(inner, -half, i), ring(inner, -half, j)
        iu, IU = ring(inner, half, i), ring(inner, half, j)
        yield from quad(ol, OL, OU, ou)
        yield from quad(il, iu, IU, IL)
        yield from quad(ou, OU, IU, iu)
        yield from quad(ol, il, IL, OL)


def fairing(sign, samples=80, count=56):
    # Cosmetic thin shell. Openings approximate projected tunnel apertures.
    def surface(i, j):
        u = i / count
        angle = math.tau * j / samples
        scale = 1 - 0.47 * u**2
        return (sign * (0.121 + 0.230*u), 0.086*scale*math.cos(angle),
                0.083*scale*math.sin(angle))
    for i in range(count):
        for j in range(samples):
            ring = (surface(i, j), surface(i+1, j),
                    surface(i+1, j+1), surface(i, j+1))
            x, y, z = (sum(p[k] for p in ring) / 4 for k in range(3))
            sway_x = 0.178858 if sign == 1 else -0.174199
            if ((x - sway_x)**2 + (z + 0.001061)**2 < 0.040**2
                    or (abs(x) - 0.2595)**2 + y*y < 0.040**2):
                continue
            yield from quad(*(ring[::-1] if sign == 1 else ring))


def rotor(samples=18):
    # Three pitched blades; deliberately original, not a measured propeller.
    for blade in range(3):
        a = math.tau * blade / 3
        for i in range(samples):
            def p(j, edge, side):
                u = j / samples
                r = 0.009 + 0.027*u
                width = (0.002 + 0.005*math.sin(math.pi*u))
                angle = a + 0.50*u + edge*width/r
                return (r*math.cos(angle), r*math.sin(angle),
                        edge*width*0.40 + side*0.0007)
            for side in (-1, 1):
                q = (p(i, -1, side), p(i+1, -1, side),
                     p(i+1, 1, side), p(i, 1, side))
                yield from quad(*(q if side == 1 else q[::-1]))
            for e in (-1, 1):
                yield from quad(p(i,e,-1), p(i+1,e,-1), p(i+1,e,1), p(i,e,1))
            if i in (0, samples - 1):
                j = 0 if i == 0 else samples
                yield from quad(p(j,-1,-1), p(j,1,-1), p(j,1,1), p(j,-1,1))


def stl(path, triangles):
    records = []
    for a, b, c in triangles:
        ux, uy, uz = (x-y for x, y in zip(b, a))
        vx, vy, vz = (x-y for x, y in zip(c, a))
        n = (uy*vz - uz*vy, uz*vx - ux*vz, ux*vy - uy*vx)
        mag = math.hypot(*n)
        if mag:
            records.append(pack('<12fH', *(x/mag for x in n), *a, *b, *c, 0))
    path.write_bytes(b'Mongla original proxy'.ljust(80, b'\0') +
                     pack('<I', len(records)) + b''.join(records))


def main(directory):
    directory.mkdir(parents=True, exist_ok=True)
    stl(directory / 'fairing_fore.stl', fairing(1))
    stl(directory / 'fairing_aft.stl', fairing(-1))
    stl(directory / 'shroud.stl', tube(0.0415, 0.0381, 0.020))
    stl(directory / 'rotor.stl', rotor())


if __name__ == '__main__':
    main(Path(sys.argv[1]))
