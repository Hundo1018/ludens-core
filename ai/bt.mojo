"""Behavior trees (ROADMAP 17.15).

A `BehaviorTree` is a shared, data-only definition (flat node arrays, built
with `add_*`); each agent owns a `BtState` (per-node running child, counters,
timers), so 10 000 agents share one tree. Leaves are executed by the host's
`BtHost` (comptime generic): actions return a `BtStatus`,
custom conditions return a Bool, services run on an interval.

Node kinds:
- composites: `sequence` / `selector` remember their running child between
  ticks; the `reactive` flag re-evaluates from the first child every tick, so
  a higher-priority branch preempts a running lower one (the lower one is
  aborted through `BtHost.abort`); `parallel` ticks every unfinished child
  (a finished child keeps its status) and succeeds when `need` children
  succeeded, fails when that became impossible, aborting the rest;
- decorators: `inverter`, `succeeder`, `repeat(n)` (n <= 0: forever),
  `cooldown(ticks)`, `guard(key, op, value, abort)` -- the child runs only
  while the blackboard condition holds; with `abort` it is re-checked every
  tick and a running child is aborted when it stops holding --, `service(id,
  interval)` -- runs the host service every `interval` ticks while the
  subtree is active;
- leaves: `action(id)`, `condition(key, op, value)` (blackboard),
  `check(id)` (host condition), `wait(ticks)`.

Determinism: same tree, same blackboard writes, same host answers -> same
leaf sequence. The tick is iterative (explicit frame stack), so depth is not
limited by the call stack (`test_ai_bt` runs a 20 000-deep decorator chain;
the recursive first version overflowed the stack near 2000).
"""

from geometry.vec import Real
from ai.blackboard import Blackboard, Cmp


enum BtStatus(Equatable, ImplicitlyCopyable, Writable):
    """What a node reports for one tick."""

    case success
    case failure
    case running


union BtNode(ImplicitlyCopyable):
    """One node of the shared tree with the data its kind needs."""

    case sequence(Bool)  # reactive
    case selector(Bool)  # reactive
    case parallel(Int)  # children that must succeed
    case inverter()
    case succeeder()
    case repeat(Int)  # iterations, <= 0: forever
    case cooldown(Int)  # ticks
    case gate(Int, Cmp, Real, Bool)  # blackboard key, comparison, value, abort a running child
    case service(Int, Int)  # service id, interval in ticks
    case action(Int)  # action id
    case condition(Int, Cmp, Real)  # blackboard key, comparison, value
    case check(Int)  # condition id
    case wait(Int)  # ticks

    def arity(self) -> BtArity:
        match self:
            case .sequence(_) | .selector(_) | .parallel(_):
                return .many
            case .inverter() | .succeeder() | .repeat(_) | .cooldown(_) | .gate(_, _, _, _) | .service(_, _):
                return .one
            case .action(_) | .condition(_, _, _) | .check(_) | .wait(_):
                return .none


enum BtArity(Equatable, ImplicitlyCopyable, Writable):
    """How many children a node takes."""

    case none
    case one
    case many


trait BtHost(Movable):
    def run(mut self, agent: Int, action: Int, mut bb: Blackboard) -> BtStatus:
        """Execute leaf `action` for one tick."""
        ...

    def abort(mut self, agent: Int, action: Int, mut bb: Blackboard):
        """A running action was preempted (reactive composite or guard)."""
        ...

    def check(mut self, agent: Int, cond: Int, bb: Blackboard) -> Bool:
        """Host-defined condition leaf."""
        ...

    def service(mut self, agent: Int, svc: Int, mut bb: Blackboard):
        """Periodic background update attached to a subtree."""
        ...


struct BehaviorTree(Movable, Sized):
    var nodes: List[BtNode]
    var children: List[List[Int]]
    var root: Int

    def __init__(out self):
        self.nodes = List[BtNode]()
        self.children = List[List[Int]]()
        self.root = -1

    def __len__(self) -> Int:
        return len(self.nodes)

    def _node(mut self, node: BtNode) -> Int:
        self.nodes.append(node)
        self.children.append(List[Int]())
        if self.root < 0:
            self.root = len(self.nodes) - 1
        return len(self.nodes) - 1

    def add_child(mut self, parent: Int, child: Int) raises:
        var arity = self.nodes[parent].arity()
        if arity == .none:
            raise Error("BehaviorTree.add_child: leaves have no children")
        if arity == .one and len(self.children[parent]) >= 1:
            raise Error("BehaviorTree.add_child: a decorator has exactly one child")
        if child == self.root:
            raise Error("BehaviorTree.add_child: the root cannot be a child")
        self.children[parent].append(child)

    def set_root(mut self, n: Int):
        self.root = n

    def sequence(mut self, reactive: Bool = False) -> Int:
        return self._node(.sequence(reactive))

    def selector(mut self, reactive: Bool = False) -> Int:
        return self._node(.selector(reactive))

    def parallel(mut self, need: Int) -> Int:
        """Succeeds once `need` children succeeded."""
        return self._node(.parallel(need))

    def inverter(mut self) -> Int:
        return self._node(.inverter())

    def succeeder(mut self) -> Int:
        return self._node(.succeeder())

    def repeat(mut self, n: Int) -> Int:
        return self._node(.repeat(n))

    def cooldown(mut self, ticks: Int) -> Int:
        return self._node(.cooldown(ticks))

    def guard(mut self, key: Int, op: Cmp, value: Real = 0, abort: Bool = True) -> Int:
        return self._node(.gate(key, op, value, abort))

    def service(mut self, svc: Int, interval: Int) -> Int:
        return self._node(.service(svc, max(1, interval)))

    def action(mut self, id: Int) -> Int:
        return self._node(.action(id))

    def condition(mut self, key: Int, op: Cmp, value: Real = 0) -> Int:
        return self._node(.condition(key, op, value))

    def check(mut self, id: Int) -> Int:
        return self._node(.check(id))

    def wait(mut self, ticks: Int) -> Int:
        return self._node(.wait(ticks))

    def validate(self) raises:
        """Every composite has children, every decorator exactly one, no node
        has two parents, and the root reaches every node (a tree)."""
        if self.root < 0:
            raise Error("BehaviorTree: empty tree")
        var parents = List[Int](length=len(self.nodes), fill=0)
        for n in range(len(self.nodes)):
            var arity = self.nodes[n].arity()
            var nc = len(self.children[n])
            if arity == .many and nc == 0:
                raise Error("BehaviorTree: composite without children")
            if arity == .one and nc != 1:
                raise Error("BehaviorTree: decorator needs exactly one child")
            for c in self.children[n]:
                parents[c] += 1
        for n in range(len(self.nodes)):
            if parents[n] > 1:
                raise Error("BehaviorTree: node with two parents")
            if n != self.root and parents[n] == 0:
                raise Error("BehaviorTree: node unreachable from the root")


@fieldwise_init
struct _Frame(ImplicitlyCopyable):
    """One entry of the tick's explicit stack."""

    var node: Int
    var child: Int  # child being ticked, -1 = the node is being entered
    var succeeded: Int  # parallel: children done so far, by status
    var failed: Int


struct BtState(Copyable, Movable):
    """Per-agent execution state for one tree."""

    var running: List[Int]  # composite: index of the running child, -1 = none
    var counter: List[Int]  # repeat: iterations done; wait: ticks waited
    var ready_at: List[Int]  # cooldown: tick the child may run again
    var last_service: List[Int]
    var active: List[Bool]  # node was running after the last tick
    var finished: List[Optional[BtStatus]]  # child of a parallel: status once done, None = still to run
    var tick: Int
    var leaves_run: List[Int]  # actions ticked by the last `tick`, in order
    # frame-stack scratch for the iterative tick, kept to avoid per-tick allocation
    var _frames: List[_Frame]

    def __init__(out self, tree: BehaviorTree):
        var n = len(tree)
        self.running = List[Int](length=n, fill=-1)
        self.counter = List[Int](length=n, fill=0)
        self.ready_at = List[Int](length=n, fill=0)
        self.last_service = List[Int](length=n, fill=-1 << 30)
        self.active = List[Bool](length=n, fill=False)
        self.finished = List[Optional[BtStatus]](length=n, fill=None)
        self.tick = 0
        self.leaves_run = List[Int]()
        self._frames = List[_Frame]()


def bt_tick[H: BtHost](tree: BehaviorTree, mut st: BtState, mut host: H, agent: Int, mut bb: Blackboard) -> BtStatus:
    """Tick the tree once from the root; returns the root's status.

    Iterative: an explicit frame stack (node, next child, parallel tallies)
    replaces recursion, so tree depth is bounded by memory, not the call
    stack. A frame with `i == -1` is being entered; otherwise `ret` holds the
    status of its child `i`, just finished."""
    st.leaves_run.clear()
    st._frames.clear()
    st._frames.append(_Frame(tree.root, -1, 0, 0))
    var ret = BtStatus.running  # status of the child just finished (read only when `i >= 0`)
    while len(st._frames) > 0:
        var top = len(st._frames) - 1
        var n = st._frames[top].node
        var i = st._frames[top].child
        var entering = i < 0
        var done = BtStatus.running  # this frame's result, when `push` stays -1
        var push = -1  # child to descend into
        match tree.nodes[n]:
            case .action(id):
                st.leaves_run.append(id)
                done = host.run(agent, id, bb)
            case .condition(key, op, value):
                done = .success if bb.test(key, op, value) else .failure
            case .check(id):
                done = .success if host.check(agent, id, bb) else .failure
            case .wait(ticks):
                st.counter[n] += 1
                if st.counter[n] >= ticks:
                    st.counter[n] = 0
                    done = .success
            case .sequence(reactive):
                push, done = _chain(tree, st, host, agent, bb, n, i, ret, reactive, stop_on=.failure)
            case .selector(reactive):
                push, done = _chain(tree, st, host, agent, bb, n, i, ret, reactive, stop_on=.success)
            case .parallel(want):
                var nc = len(tree.children[n])
                if entering:
                    i = 0
                else:
                    match ret:
                        case .success:
                            st._frames[top].succeeded += 1
                            st.finished[tree.children[n][i]] = ret
                        case .failure:
                            st._frames[top].failed += 1
                            st.finished[tree.children[n][i]] = ret
                        case .running:
                            pass
                    i += 1
                # skip children that already finished in an earlier tick
                while i < nc:
                    guard case .some(status) = st.finished[tree.children[n][i]] else:
                        break
                    if status == .success:
                        st._frames[top].succeeded += 1
                    else:
                        st._frames[top].failed += 1
                    i += 1
                if i < nc:
                    push = i
                else:
                    var need = min(max(want, 1), nc)
                    if st._frames[top].succeeded >= need or nc - st._frames[top].failed < need:
                        for c in tree.children[n]:
                            _abort(tree, st, host, agent, bb, c)
                            st.finished[c] = None
                        done = .success if st._frames[top].succeeded >= need else .failure
            case .inverter():
                if entering:
                    push = 0
                else:
                    match ret:
                        case .success:
                            done = .failure
                        case .failure:
                            done = .success
                        case .running:
                            pass
            case .succeeder():
                if entering:
                    push = 0
                elif ret != .running:
                    done = .success
            case .repeat(count):
                if entering:
                    push = 0
                else:
                    match ret:
                        case .running:
                            pass
                        case .failure:
                            st.counter[n] = 0
                            done = .failure
                        case .success:
                            st.counter[n] += 1
                            if count > 0 and st.counter[n] >= count:
                                st.counter[n] = 0
                                done = .success
            case .cooldown(ticks):
                if not entering:
                    if ret != .running:
                        st.ready_at[n] = st.tick + ticks
                    done = ret
                elif st.tick < st.ready_at[n] and not st.active[tree.children[n][0]]:
                    done = .failure
                else:
                    push = 0
            case .gate(key, op, value, abort):
                var child = tree.children[n][0]
                if not entering:
                    done = ret
                elif bb.test(key, op, value) or (st.active[child] and not abort):
                    push = 0
                else:
                    if st.active[child]:
                        _abort(tree, st, host, agent, bb, child)
                    done = .failure
            case .service(svc, interval):
                if entering:
                    if st.tick - st.last_service[n] >= interval:
                        host.service(agent, svc, bb)
                        st.last_service[n] = st.tick
                    push = 0
                else:
                    done = ret
        if push >= 0:
            st._frames[top].child = push
            st._frames.append(_Frame(tree.children[n][push], -1, 0, 0))
            continue
        st.active[n] = done == .running
        _ = st._frames.pop()
        ret = done
    st.tick += 1
    return ret


@always_inline
def _chain[H: BtHost](
    tree: BehaviorTree, mut st: BtState, mut host: H, agent: Int, mut bb: Blackboard,
    n: Int, i: Int, ret: BtStatus, reactive: Bool, stop_on: BtStatus,
) -> Tuple[Int, BtStatus]:
    """One step of a sequence (`stop_on` failure) or a selector (`stop_on` success). Returns the child to descend into,
    or -1 and the node's own status."""
    var next = i + 1
    if i < 0:
        next = 0 if reactive or st.running[n] < 0 else st.running[n]
    elif ret == .running or ret == stop_on:
        # a reactive composite preempts the previously running child
        var prev = st.running[n]
        if prev >= 0 and prev != i:
            _abort(tree, st, host, agent, bb, tree.children[n][prev])
        st.running[n] = i if ret == .running else -1
        return (-1, ret)
    if next < len(tree.children[n]):
        return (next, BtStatus.running)
    st.running[n] = -1
    return (-1, BtStatus.success if stop_on == .failure else BtStatus.failure)


def _abort[H: BtHost](tree: BehaviorTree, mut st: BtState, mut host: H, agent: Int, mut bb: Blackboard, n: Int):
    """Abort a subtree that was running (iterative): running actions get
    `host.abort`, composites forget their running child, waits / repeats
    reset, parallel children forget their finished status."""
    var stack = List[Int]()
    stack.append(n)
    while len(stack) > 0:
        var m = stack.pop()
        if not st.active[m]:
            continue
        st.active[m] = False
        if case .action(id) = tree.nodes[m]:
            host.abort(agent, id, bb)
            continue
        st.running[m] = -1
        st.counter[m] = 0
        for c in tree.children[m]:
            st.finished[c] = None
            stack.append(c)
