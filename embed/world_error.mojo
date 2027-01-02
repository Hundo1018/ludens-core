"""The error of the embedding boundary (ROADMAP 12.1): what a call was refused for, and the text for the host.

`EmbedWorld` and the modules under it raise a `WorldError`, so the C layer (`capi.mojo`) picks the status code from
`kind` and never from the text. An `Error` from a lower layer (physics, collision, ecs) becomes one of kind `refused` by
the implicit conversion; only the place that looks a handle up knows that it is stale and says so.
"""

from std.collections.dict import DictKeyError


enum WorldErrorKind(Equatable, ImplicitlyCopyable, Writable):
    case stale
    """A handle in the call names a body or an entity that is gone or never was."""
    case refused
    """Anything else: a bad argument, or a state in which the call is not allowed."""


@fieldwise_init
struct WorldError(Copyable, Writable):
    var kind: WorldErrorKind
    var text: String

    @implicit
    def __init__(out self, e: Error):
        self.kind = .refused
        self.text = String(e)

    @implicit
    def __init__[K: KeyElement](out self, e: DictKeyError[K]):
        self.kind = .refused
        self.text = String(e)

    @staticmethod
    def stale(what: String) -> Self:
        """`what` is the kind of handle: "body", "entity"."""
        return Self(.stale, "stale or unknown " + what + " handle")

    def write_to[W: Writer](self, mut w: W):
        w.write(self.text)
