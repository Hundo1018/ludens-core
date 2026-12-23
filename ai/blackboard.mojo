"""Blackboard: keyed agent memory shared by decision makers (ROADMAP 17.15).

Keys are small integers the game defines (comptime constants); every key
holds a `Vec3` (a scalar lives in lane 0, a flag is 0 / 1), a set / unset
bit and a version that bumps on every write. Decision makers read it; the
host and perception write it. A blackboard is a plain value: copy one per
agent, or share one between a squad (several agents reading the same
`Blackboard` -- `test_ai_decision` covers that case).
"""

from geometry.vec import Real, Vec3


enum Cmp(Equatable, ImplicitlyCopyable, Writable):
    """A condition on one blackboard key (`Blackboard.test`)."""

    case is_set
    case is_unset
    case lt  # lane 0 < value; this and the next five are false on an unset key
    case le
    case gt
    case ge
    case eq
    case ne
    case is_true  # set and lane 0 != 0
    case is_false  # unset or lane 0 == 0


struct Blackboard(Copyable, Movable, Sized):
    var value: List[Vec3]
    var is_set: List[Bool]
    var version: List[Int]

    def __init__(out self, keys: Int):
        self.value = List[Vec3](length=keys, fill=Vec3(0))
        self.is_set = List[Bool](length=keys, fill=False)
        self.version = List[Int](length=keys, fill=0)

    def __len__(self) -> Int:
        return len(self.value)

    def set(mut self, k: Int, v: Real):
        self.value[k] = Vec3(v, 0, 0, 0)
        self.is_set[k] = True
        self.version[k] += 1

    def set_vec(mut self, k: Int, v: Vec3):
        self.value[k] = v
        self.is_set[k] = True
        self.version[k] += 1

    def set_flag(mut self, k: Int, b: Bool):
        self.set(k, Real(1) if b else Real(0))

    def clear(mut self, k: Int):
        if self.is_set[k]:
            self.is_set[k] = False
            self.version[k] += 1

    def has(self, k: Int) -> Bool:
        return self.is_set[k]

    def get(self, k: Int) -> Real:
        return self.value[k][0]

    def get_vec(self, k: Int) -> Vec3:
        return self.value[k]

    def flag(self, k: Int) -> Bool:
        return self.is_set[k] and self.value[k][0] != 0

    def test(self, k: Int, op: Cmp, v: Real) -> Bool:
        """Data-driven condition."""
        var known = self.is_set[k]
        var x = self.value[k][0]
        match op:
            case .is_set:
                return known
            case .is_unset:
                return not known
            case .is_true:
                return known and x != 0
            case .is_false:
                return not (known and x != 0)
            case .lt:
                return known and x < v
            case .le:
                return known and x <= v
            case .gt:
                return known and x > v
            case .ge:
                return known and x >= v
            case .eq:
                return known and x == v
            case .ne:
                return known and x != v
