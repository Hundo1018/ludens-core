"""Hierarchical state machine (UML-statechart flavour), data-driven.

States form a tree (leaf or composite); transitions are (from, event, to)
triples. `fire(event)` searches from the current leaf UP through its ancestors
for a matching transition (event bubbling), then performs the LCA exit/enter
dance: exit up to the least-common-ancestor of {current, target}, enter down
into the target, and descend into the target's initial (or, with shallow
history, last-active) child. `is_in(s)` is true for the current leaf AND every
ancestor, so `is_in(grounded)` holds while in idle/walk/run.

Actions are observable without callbacks: every `fire` (and `start`) records
the states it exited and entered into `exited` / `entered`, which the caller
reads or drains. Same events from the same start -> same state path
(`test_fsm`), so it is safe inside the deterministic game loop.

State and event ids are positions in data, not cases of an enum: a machine is built at run time. They are two types,
`StateId` and `EventId`, so one cannot be passed for the other. "No state" (no parent, no initial child, not started)
is `None`.
"""


@fieldwise_init
struct StateId(Copyable, Equatable, ImplicitlyCopyable, Movable):
    """A state of one `StateMachine`: what `add_state` returned, `index` = the order of the calls."""

    var index: Int


@fieldwise_init
struct EventId(Copyable, Equatable, ImplicitlyCopyable, Movable):
    """An event; the caller chooses the numbers."""

    var index: Int


@fieldwise_init
struct Transition(Copyable, ImplicitlyCopyable, Movable):
    var frm: StateId
    var event: EventId
    var to: StateId


struct StateMachine(Movable, Deinitable):
    var parent: List[Optional[StateId]]  # by state; None = top level
    var initial: List[Optional[StateId]]  # composite: child entered by default (None = leaf)
    var history: List[Bool]  # composite: resume last-active child on entry
    var last_child: List[Optional[StateId]]  # remembered active child (shallow history)
    var transitions: List[Transition]  # in the order added; the first match wins
    var current: Optional[StateId]  # active LEAF state (None before start)
    var entered: List[StateId]  # states entered by the last fire/start (outer->inner)
    var exited: List[StateId]  # states exited by the last fire (inner->outer)

    def __init__(out self):
        self.parent = List[Optional[StateId]]()
        self.initial = List[Optional[StateId]]()
        self.history = List[Bool]()
        self.last_child = List[Optional[StateId]]()
        self.transitions = List[Transition]()
        self.current = None
        self.entered = List[StateId]()
        self.exited = List[StateId]()

    def add_state(
        mut self, parent: Optional[StateId] = None, initial: Optional[StateId] = None, history: Bool = False
    ) -> StateId:
        """Register a state under `parent` (None = top). A composite state names
        its default `initial` child (set later via set_initial if the child id
        isn't known yet)."""
        self.parent.append(parent)
        self.initial.append(initial)
        self.history.append(history)
        self.last_child.append(None)
        return StateId(len(self.parent) - 1)

    def set_initial(mut self, composite: StateId, child: StateId):
        self.initial[composite.index] = child

    def add_transition(mut self, frm: StateId, event: EventId, to: StateId):
        self.transitions.append(Transition(frm, event, to))

    def _is_ancestor(self, a: StateId, s: Optional[StateId]) -> Bool:
        """True if `a` is `s` or an ancestor of `s`."""
        var at = s
        while True:
            guard case .some(x) = at else:
                return False
            if x == a:
                return True
            at = self.parent[x.index]

    def _enter(mut self, state: StateId, above: Optional[StateId]):
        """Enter from below `above` (None: from the top) down to `state`, outermost first, then on into its
        initial / history children."""
        var chain = List[StateId]()
        var at: Optional[StateId] = state
        while at != above:
            guard case .some(x) = at else:
                break
            chain.append(x)
            at = self.parent[x.index]
        for i in range(len(chain) - 1, -1, -1):
            self.entered.append(chain[i])
        var s = state
        while True:
            guard case .some(first) = self.initial[s.index] else:
                break
            var child = first
            if self.history[s.index]:
                child = self.last_child[s.index].or_else(first)
            self.entered.append(child)
            s = child
        self.current = s

    def start(mut self, state: StateId):
        """Enter `state` from nothing, descending into its initial children."""
        self.entered = List[StateId]()
        self.exited = List[StateId]()
        self._enter(state, None)

    def fire(mut self, event: EventId) -> Bool:
        """Process one event; return whether a transition fired."""
        self.entered = List[StateId]()
        self.exited = List[StateId]()
        # bubble up from the current leaf looking for a matching transition
        var at = self.current
        while True:
            guard case .some(src) = at else:
                return False
            for i in range(len(self.transitions)):
                var t = self.transitions[i]
                if t.frm == src and t.event == event:
                    self._transition(t)
                    return True
            at = self.parent[src.index]

    def _transition(mut self, t: Transition):
        # least common ancestor of the transition's source and the target
        var lca: Optional[StateId] = t.frm
        while True:
            guard case .some(a) = lca else:
                break
            if self._is_ancestor(a, t.to):
                break
            lca = self.parent[a.index]
        # exit from the current leaf up to (not including) lca, recording
        # history at each composite we leave
        var at = self.current
        while at != lca:
            guard case .some(x) = at else:
                break
            self.exited.append(x)
            var up = self.parent[x.index]
            if case .some(p) = up:
                self.last_child[p.index] = x
            at = up
        self._enter(t.to, lca)

    def is_in(self, state: StateId) -> Bool:
        """True if `state` is the current leaf or one of its ancestors."""
        return self._is_ancestor(state, self.current)
