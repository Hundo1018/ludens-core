"""Jump Point Search moves on a grid of D = 2 or 3 axes, without corner cutting (ROADMAP 17.109, issue #174). Used by
`nav.grid.GridAStar.find(jump=True)`.

Which turns a search must consider (Harabor & Grastien 2011, written for any D). Take a cell reached by the step `d`
from `p`, and a next step `e` to `n`. On open ground the route p -> n that takes its longest diagonal steps first is
shorter than `d` then `e`, or as long and earlier in that order, unless `e` moves along some of the axes of `d` in the
same senses. So those `e` ("natural") are always followed, and any other is needed only where the longest-first route
from `p` to `n` is blocked ("forced"). `_Turns` works this out once per D from the cells each step needs (with the
no-corner-cutting rule: the whole box between two cells).

A jump repeats a step until it meets the goal or a cell with a forced turn. A diagonal jump also stops where a jump
along some of its axes finds something, so in 3D one jump along a space diagonal looks along three planes and three
lines at each cell. To make that cheap the straight jumps read bitmaps (Harabor & Grastien 2014, block scanning): per
axis one bit per cell for "open" and one per sense for "a turn is forced here", so a line is searched 64 cells at a
time. `JumpMap.build` makes them from the whole grid in one pass."""

from std.bit import count_leading_zeros, count_trailing_zeros
from std.memory import pack_bits

comptime _Cell = SIMD[DType.int64, 4]
comptime NOTHING = -1


struct _Turns[D: Int](Movable):
    """Per step code (sum of (offset + 1) 3^axis): the cells it needs, its natural turns and its possible forced
    turns. A cell of the 3^D block around a cell is the bit of its step code."""

    var count: Int
    var off: List[_Cell]
    var axes: List[Int]  # axes moved
    var needs: List[UInt32]
    var sub_start: List[Int]  # into `sub`: the steps along some of its axes, longest first
    var sub: List[Int]
    var turn_start: List[Int]  # into `turn` and `gone`
    var turn: List[Int]
    var gone: List[UInt32]  # the turn is forced when one of these cells is blocked
    var full: UInt32

    def __init__(out self):
        self.count = 9 if Self.D == 2 else 27
        self.off = List[_Cell]()
        self.axes = List[Int]()
        self.needs = List[UInt32]()
        self.sub_start = List[Int]()
        self.sub = List[Int]()
        self.turn_start = List[Int]()
        self.turn = List[Int]()
        self.gone = List[UInt32]()
        self.full = UInt32((1 << self.count) - 1)
        for code in range(self.count):
            self._add(code)
        for d in range(self.count):
            self._turns_of(d)
        self.sub_start.append(len(self.sub))
        self.turn_start.append(len(self.turn))

    def _add(mut self, code: Int):
        var o = _Cell(0)
        var r = code
        var k = 0
        comptime for a in range(Self.D):
            o[a] = Int64(r % 3 - 1)
            r //= 3
            k += Int(o[a] != 0)
        self.off.append(o)
        self.axes.append(k)
        self.needs.append(self._box(_Cell(0), o) & ~self._bit(_Cell(0)))

    @staticmethod
    def code_of(o: _Cell) -> Int:
        var c = 0
        comptime for k in range(Self.D):
            c = c * 3 + Int(o[Self.D - 1 - k]) + 1
        return c

    @staticmethod
    def _bit(o: _Cell) -> UInt32:
        return UInt32(1) << UInt32(Self.code_of(o))

    def _box(self, a: _Cell, b: _Cell) -> UInt32:
        """The cells of the box with corners `a` and `b`."""
        var lo = min(a, b)
        var hi = max(a, b)
        var m = UInt32(0)
        for z in range(Int(lo[2]), Int(hi[2]) + 1):
            for y in range(Int(lo[1]), Int(hi[1]) + 1):
                for x in range(Int(lo[0]), Int(hi[0]) + 1):
                    m |= self._bit(_Cell(Int64(x), Int64(y), Int64(z), 0))
        return m

    def _turns_of(mut self, d: Int):
        self.sub_start.append(len(self.sub))
        self.turn_start.append(len(self.turn))
        var od = self.off[d]
        if self.axes[d] == 0:
            return
        for want in range(self.axes[d] - 1, 0, -1):
            for e in range(self.count):
                if self.axes[e] == want and self._within(self.off[e], od):
                    self.sub.append(e)
        for e in range(self.count):
            var oe = self.off[e]
            if self.axes[e] == 0 or self._within(oe, od):
                continue
            # the longest-first route from -d to e
            var at = -od
            var cells = UInt32(0)
            while True:
                var step = _Cell(0)
                var left = False
                comptime for a in range(Self.D):
                    var v = oe[a] - at[a]
                    step[a] = Int64(1) if v > 0 else (Int64(-1) if v < 0 else Int64(0))
                    left = left or v != 0
                if not left:
                    break
                cells |= self._box(at, at + step)
                at += step
            var gone = cells & ~(self._box(_Cell(0), oe) | self._box(-od, _Cell(0)))
            if gone != 0:
                self.turn.append(e)
                self.gone.append(gone)

    @staticmethod
    def _within(e: _Cell, d: _Cell) -> Bool:
        """Every axis `e` moves along, `d` moves along in the same sense."""
        comptime for a in range(Self.D):
            if e[a] != 0 and e[a] != d[a]:
                return False
        return True


struct JumpMap[D: Int](Movable):
    """The bitmaps of one grid; coordinates here are the grid's plus 1, so that a blocked border surrounds it."""

    var turns: _Turns[Self.D]
    var size: _Cell  # with the border
    # A line of bits along an axis per pair of the other coordinates. The first words of all lines come first, then
    # the second words of all lines, so that neighbouring lines are read with one SIMD load.
    var words: _Cell  # words per line, per axis, and one of zeros more
    var next: _Cell  # per axis: from a word to the next one of its line
    var step: List[Int]  # [axis * 3 + other axis]: from a line to the next one along the other axis
    var open: List[List[UInt64]]  # per axis
    var stop: List[List[UInt64]]  # [2 * axis + (0 up, 1 down)]: open, and a turn is forced for a jump that arrives here

    def __init__(out self):
        self.turns = _Turns[Self.D]()
        self.size = _Cell(0)
        self.words = _Cell(0)
        self.next = _Cell(0)
        self.step = List[Int](length=9, fill=0)
        self.open = List[List[UInt64]]()
        self.stop = List[List[UInt64]]()
        for _ in range(Self.D):
            self.open.append(List[UInt64]())
            self.stop.append(List[UInt64]())
            self.stop.append(List[UInt64]())

    def build(mut self, size: _Cell, cost: List[UInt8], owner: List[Int32]) -> Int:
        """Read the grid. Returns the one cost all its passable cells have, or 0 (costs differ, or none is passable);
        the map is only usable when it is not 0."""
        self._shape(size)
        var one = 0
        var nx = Int(size[0])
        var next = Int(self.next[0])
        var row = 0  # index of the first cell of a row along x
        for z in range(Int(size[2]) if Self.D == 3 else 1):
            for y in range(Int(size[1])):
                var line = self._line(_Cell(0, Int64(y + 1), Int64(z + 1 if Self.D == 3 else 0), 0), 0)
                var out = self.open[0].unsafe_ptr().unsafe_offset(line)
                for w in range((nx + 63) >> 6):
                    var first = row + w * 64
                    var n = min(64, nx - w * 64)
                    var bits = UInt64(0)
                    var other = False
                    if n == 64:
                        var c = cost.unsafe_ptr().unsafe_offset(first).unsafe_load[64]()
                        var may = c.ne(0) & owner.unsafe_ptr().unsafe_offset(first).unsafe_load[64]().lt(0)
                        bits = pack_bits(may)
                        if bits != 0 and one == 0:
                            one = Int(cost[first + Int(count_trailing_zeros(bits))])
                        other = (may & c.ne(UInt8(one))).reduce_or()
                    else:
                        for k in range(n):
                            var v = Int(cost[first + k])
                            if v != 0 and owner[first + k] < 0:
                                bits |= UInt64(1) << UInt64(k)
                                one = v if one == 0 else one
                                other = other or v != one
                    if other:
                        return 0
                    out.unsafe_offset(w * next)[] |= bits << 1
                    out.unsafe_offset((w + 1) * next)[] |= bits >> 63
                row += nx
        if one != 0:
            comptime for a in range(1, Self.D):
                self._turn_lines(a)
            comptime for a in range(Self.D):
                self._stops(a)
        return one

    def _shape(mut self, size: _Cell):
        self.size = _Cell(1)
        comptime for a in range(Self.D):
            self.size[a] = size[a] + 2
            self.words[a] = (size[a] + 2 + 63) >> 6
        comptime for a in range(Self.D):
            var n = 1
            comptime for b in range(Self.D):
                if b != a:
                    self.step[a * 3 + b] = n
                    n *= Int(self.size[b])
            self.next[a] = Int64(n)
            n *= Int(self.words[a]) + 1
            self.open[a].clear()
            self.open[a].resize(n, 0)
            self.stop[2 * a].clear()
            self.stop[2 * a].resize(n, 0)
            self.stop[2 * a + 1].clear()
            self.stop[2 * a + 1].resize(n, 0)

    def _turn_lines(mut self, a: Int):
        """`open` along axis `a` from `open` along x: transposes blocks of 64 x 64 bits."""
        var b = 3 - a
        var many = Int(self.size[b]) if Self.D == 3 else 1
        var rows = Array[UInt64, 64](fill=0)
        var from0 = self.open[0].unsafe_ptr()
        var to = self.open[a].unsafe_ptr()
        for k in range(many):
            var src = k * self.step[b] if Self.D == 3 else 0
            var dst = k * self.step[a * 3 + b] if Self.D == 3 else 0
            for wx in range(Int(self.words[0])):
                var nx = min(64, Int(self.size[0]) - wx * 64)
                for w in range(Int(self.words[a])):
                    var n = min(64, Int(self.size[a]) - w * 64)
                    for r in range(64):
                        rows[r] = from0.unsafe_offset(src + (w * 64 + r) * self.step[a] + wx * Int(self.next[0]))[] if r < n else 0
                    _transpose(rows)
                    for x in range(nx):
                        to.unsafe_offset(dst + (wx * 64 + x) * self.step[a * 3] + w * Int(self.next[a]))[] = rows[x]

    @always_inline
    def _line(self, c: _Cell, a: Int) -> Int:
        var i = 0
        comptime for b in range(Self.D):
            if b != a:
                i += self.step[a * 3 + b] * Int(c[b])
        return i

    def _stops(mut self, a: Int):
        """Arriving along `a`, a turn is forced where a cell beside the line (with the cells between, for one beside
        it diagonally) is open and the same one step back is not."""
        var b = 1 if a == 0 else 0
        var c = 3 - a - b
        var many = Int(self.size[c]) if Self.D == 3 else 3
        for k in range(1, many - 1):
            var line = k * self.step[a * 3 + c] + 1 if Self.D == 3 else 1
            var end = line + Int(self.size[b]) - 2
            for w in range(Int(self.words[a])):
                var j = line
                while j + 8 <= end:
                    self._stops_at[8](a, j, w)
                    j += 8
                while j < end:
                    self._stops_at[1](a, j, w)
                    j += 1

    @always_inline
    def _stops_at[W: Int](mut self, a: Int, line: Int, w: Int):
        """Word `w` of the `W` lines from `line`."""
        var next = Int(self.next[a])
        var o = self.open[a].unsafe_ptr().unsafe_offset(line + w * next)
        var here = o.unsafe_load[W]()
        if here.reduce_or() == 0:
            return
        var up = SIMD[DType.uint64, W](0)
        var down = up
        # the lines beside this one along each other axis: b (1 line away) and c
        var c = self.step[a * 3 + (3 - a - (1 if a == 0 else 0))] if Self.D == 3 else 0
        comptime for side in range(8 if Self.D == 3 else 2):
            comptime db = [-1, 1, 0, 0, -1, 1, -1, 1][side]
            comptime dc = [0, 0, -1, 1, -1, -1, 1, 1][side]
            var x = c * dc
            # cells beside: one line, or for a diagonal one the two lines between as well; the word before and after
            var now = o.unsafe_offset(db + x).unsafe_load[W]()
            var after = o.unsafe_offset(db + x + next).unsafe_load[W]()
            var before = SIMD[DType.uint64, W](0)
            if w > 0:
                before = o.unsafe_offset(db + x - next).unsafe_load[W]()
            comptime if side >= 4:
                now &= o.unsafe_offset(db).unsafe_load[W]() & o.unsafe_offset(x).unsafe_load[W]()
                after &= o.unsafe_offset(db + next).unsafe_load[W]() & o.unsafe_offset(x + next).unsafe_load[W]()
                if w > 0:
                    before &= o.unsafe_offset(db - next).unsafe_load[W]() & o.unsafe_offset(x - next).unsafe_load[W]()
            up |= now & ~((now << 1) | (before >> 63))
            down |= now & ~((now >> 1) | (after << 63))
        self.stop[2 * a].unsafe_ptr().unsafe_store(line + w * next, up & here)
        self.stop[2 * a + 1].unsafe_ptr().unsafe_store(line + w * next, down & here)

    @always_inline
    def block(self, c: _Cell) -> UInt32:
        """The open cells of the 3^D block around `c` (not on the border)."""
        var b = Int(c[0]) - 1
        var w = b >> 6
        var s = UInt64(b & 63)
        var o = self.open[0].unsafe_ptr()
        var next = Int(self.next[0])
        var line = self._line(c, 0) + w * next
        var m = UInt32(0)
        comptime for k in range(9 if Self.D == 3 else 3):
            var l = line + (k % 3 - 1) * self.step[1]
            comptime if Self.D == 3:
                l += (k // 3 - 1) * self.step[2]
            var bits = (o.unsafe_offset(l)[] >> s) | ((o.unsafe_offset(l + next)[] << 1) << (63 - s))
            m |= UInt32(bits & 7) << UInt32(3 * k)
        return m

    def forced(self, m: UInt32, d: Int) -> Bool:
        """Whether a cell with the block `m`, reached by step `d`, has a forced turn."""
        if m == self.turns.full:
            return False
        for t in range(self.turns.turn_start[d], self.turns.turn_start[d + 1]):
            if self._is_forced(m, t):
                return True
        return False

    @always_inline
    def _is_forced(self, m: UInt32, t: Int) -> Bool:
        var needs = self.turns.needs[self.turns.turn[t]]
        return (m & needs) == needs and (m & self.turns.gone[t]) != self.turns.gone[t]

    def steps_from(self, c: _Cell, d: Int, mut out: List[Int]):
        """The steps to follow from `c`, reached by step `d` (-1: the start, all of them)."""
        out.clear()
        if d < 0:
            for e in range(self.turns.count):
                if self.turns.axes[e] > 0:
                    out.append(e)
            return
        out.append(d)
        for k in range(self.turns.sub_start[d], self.turns.sub_start[d + 1]):
            out.append(self.turns.sub[k])
        var m = self.block(c)
        if m == self.turns.full:
            return
        for t in range(self.turns.turn_start[d], self.turns.turn_start[d + 1]):
            if self._is_forced(m, t):
                out.append(self.turns.turn[t])

    def jump(self, start: _Cell, d: Int, goal: _Cell) -> Int:
        """How many steps `d` lead from `start` to the first cell to search from, or `NOTHING`."""
        var o = self.turns.off[d]
        if self.turns.axes[d] == 1:
            comptime for a in range(Self.D):
                if o[a] != 0:
                    return self._jump_line(start, a, o[a] > 0, goal)
        var needs = self.turns.needs[d]
        var c = start
        var m = self.block(c)
        var n = 0
        while (m & needs) == needs:
            c += o
            n += 1
            if c == goal:
                return n
            m = self.block(c)
            if self.forced(m, d):
                return n
            for k in range(self.turns.sub_start[d], self.turns.sub_start[d + 1]):
                if self.jump(c, self.turns.sub[k], goal) != NOTHING:
                    return n
        return NOTHING

    def _jump_line(self, c: _Cell, a: Int, up: Bool, goal: _Cell) -> Int:
        var line = self._line(c, a)
        var o = self.open[a].unsafe_ptr().unsafe_offset(line)
        var s = self.stop[2 * a + Int(not up)].unsafe_ptr().unsafe_offset(line)
        var next = Int(self.next[a])
        var p = Int(c[a])
        var hit: Int
        if up:
            var w = (p + 1) >> 6
            var m = (s.unsafe_offset(w * next)[] | ~o.unsafe_offset(w * next)[]) & (~UInt64(0) << UInt64((p + 1) & 63))
            while m == 0:  # the border is not open
                w += 1
                m = s.unsafe_offset(w * next)[] | ~o.unsafe_offset(w * next)[]
            hit = w * 64 + Int(count_trailing_zeros(m))
        else:
            var w = (p - 1) >> 6
            var m = (s.unsafe_offset(w * next)[] | ~o.unsafe_offset(w * next)[]) & (~UInt64(0) >> UInt64(63 - ((p - 1) & 63)))
            while m == 0:
                w -= 1
                m = s.unsafe_offset(w * next)[] | ~o.unsafe_offset(w * next)[]
            hit = w * 64 + 63 - Int(count_leading_zeros(m))
        var on_line = True
        comptime for b in range(Self.D):
            on_line = on_line and (b == a or goal[b] == c[b])
        if on_line:
            var g = Int(goal[a])
            if (p < g <= hit) if up else (hit <= g < p):
                return abs(g - p)
        if (o.unsafe_offset((hit >> 6) * next)[] >> UInt64(hit & 63)) & 1 == 0:
            return NOTHING
        return abs(hit - p)


def _transpose(mut m: Array[UInt64, 64]):
    """Bit k of row r becomes bit r of row k (Warren, Hacker's Delight, 7-3)."""
    var half = 32
    var mask = UInt64(0xFFFFFFFF)
    while half > 0:
        var r = 0
        while r < 64:
            for i in range(r, r + half):
                var t = ((m[i] >> UInt64(half)) ^ m[i + half]) & mask
                m[i] ^= t << UInt64(half)
                m[i + half] ^= t
            r += 2 * half
        half >>= 1
        mask ^= mask << UInt64(half)

