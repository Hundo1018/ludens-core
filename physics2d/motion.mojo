"""How a body of `World[D]` moves."""


enum Motion(Equatable, ImplicitlyCopyable, Writable):
    """What may move a body."""

    case static  # nothing
    case kinematic  # only the velocity the game gives it
    case dynamic  # forces and contacts
