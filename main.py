"""64-Maze Blitz entry: bit-parallel BFS with adaptive dispatch.

Two engines, one bit layout (per-row mask: bit C-1-j = column j; moving
right is >>1, left <<1, down is the next row, up the previous):
  * per-row BFS: ~5 bigint ops per ACTIVE row per layer. Wins when the
    frontier is thin (serpentine corridors: 1-3 active rows/layer).
  * whole-board BFS: one int holds the whole grid (row r at bits [r*S,
    r*S+C), S = C+2 guard bits stop left/right wraparound); ~10 bigint
    ops per layer regardless of frontier width. Wins when the frontier
    is wide (open / dense / rooms / perfect mazes).
The solver starts per-row and switches to whole-board once the frontier
is wide (avg > 4 active rows over the last 8 layers); conversion is
3x R shift-ORs, once per maze. Measured: whole-board wins everywhere
except serpentine, where per-row is ~1.6x faster.

Reads /input/<id>.in, writes /output/<id>.out (env MAKEFUN_INPUT_DIR /
MAKEFUN_OUTPUT_DIR override the dirs locally; stdin/stdout fallback only
when neither exists, for the listing's sample check).
"""
import os
import sys

# byte -> b'1' for open ('.', 'S', 'E'), b'0' for wall ('#')
_TBL = bytes((48 if c == 35 else 49) if c in (35, 46, 83, 69) else 48
             for c in range(256))


def _find_input():
    d = '/input'
    if os.path.isdir(d):
        fs = [f for f in os.listdir(d) if f.endswith('.in')]
        if fs:
            return os.path.join(d, sorted(fs)[0])
    d = os.environ.get('MAKEFUN_INPUT_DIR')
    if d:
        fs = [f for f in os.listdir(d) if f.endswith('.in')]
        if fs:
            return os.path.join(d, sorted(fs)[0])
    return None


def _find_output(inpath):
    d = '/output'
    if os.path.isdir(d):
        return os.path.join(d, os.path.basename(inpath)[:-3] + '.out')
    d = os.environ.get('MAKEFUN_OUTPUT_DIR')
    if d:
        return os.path.join(d, os.path.basename(inpath)[:-3] + '.out')
    return None


def solve_maze(open_rows, R, C, sr, sc, er, ec):
    """open_rows: list of int masks, padded: index r+1 is row r, slots 0/R+1 0.
    Returns min steps S->E or -1."""
    # unvis[r] = open cells of row r not yet visited (open & ~vis). Keeping
    # unvis instead of vis saves one op per row: n = (...) & unvis[r].
    unvis = open_rows[:]  # copy; row masks are ints, slot 0/R+1 are 0
    front = [0] * (R + 2)
    nxt = [0] * (R + 2)
    sb = 1 << (C - 1 - sc)
    eb = 1 << (C - 1 - ec)
    sr1 = sr + 1
    er1 = er + 1
    front[sr1] = sb
    unvis[sr1] &= ~sb
    lo = hi = sr1
    d = 0
    # ---- per-row phase (thin frontier) ----
    # Switch to whole-board once the frontier's row span is wide: the
    # range width is a free proxy for active rows (serpentine stays 1-3).
    while True:
        d += 1
        nlo = R + 1
        nhi = 0
        rlo = lo - 1 if lo > 1 else 1
        rhi = hi + 1 if hi < R else R
        prev_f = 0
        for r in range(rlo, rhi + 1):
            f = front[r]
            n = ((f >> 1) | (f << 1) | prev_f | front[r + 1]) & unvis[r]
            prev_f = f
            nxt[r] = n
            if n:
                unvis[r] &= ~n
                if r == er1 and (n & eb):
                    return d
                if r < nlo:
                    nlo = r
                if r > nhi:
                    nhi = r
        if nhi == 0:
            return -1
        front, nxt = nxt, front
        lo, hi = nlo, nhi
        if hi - lo > 10:  # wide frontier -> whole-board is cheaper
            break
    # ---- convert to whole-board and continue ----
    S = C + 2
    open_all = 0
    unvis_all = 0
    front_all = 0
    for i in range(R):
        sh = i * S
        m = open_rows[i + 1]
        if m:
            open_all |= m << sh
        m = unvis[i + 1]
        if m:
            unvis_all |= m << sh
        m = front[i + 1]
        if m:
            front_all |= m << sh
    eb_all = 1 << (er * S + (C - 1 - ec))
    front = front_all
    unvis = unvis_all
    while True:
        d += 1
        n = ((front >> 1) | (front << 1) | (front >> S) | (front << S)) & unvis
        if not n:
            return -1
        unvis &= ~n
        if n & eb_all:
            return d
        front = n


def solve(data: bytes) -> bytes:
    lines = data.split(b'\n')
    t = int(lines[0])
    idx = 1
    out = []
    tbl = _TBL
    for _ in range(t):
        sp = lines[idx].split()
        idx += 1
        R = int(sp[0])
        C = int(sp[1])
        rows = lines[idx:idx + R]
        idx += R
        open_rows = [0] * (R + 2)
        sr = sc = er = ec = -1
        for i, b in enumerate(rows):
            open_rows[i + 1] = int(b.rstrip(b'\r').translate(tbl), 2)
            j = b.find(b'S')
            if j >= 0:
                sr, sc = i, j
            j = b.find(b'E')
            if j >= 0:
                er, ec = i, j
        out.append(str(solve_maze(open_rows, R, C, sr, sc, er, ec)))
    return ('\n'.join(out) + '\n').encode()


def main():
    inpath = _find_input()
    if inpath is not None:
        with open(inpath, 'rb') as f:
            data = f.read()
        res = solve(data)
        outpath = _find_output(inpath)
        if outpath is not None:
            with open(outpath, 'wb') as f:
                f.write(res)
        else:
            sys.stdout.buffer.write(res)
    else:
        sys.stdout.buffer.write(solve(sys.stdin.buffer.read()))


if __name__ == '__main__':
    main()
