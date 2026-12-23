"""How a 2D body moves: shared by `World2` and `World[D]`."""


enum Motion(Equatable, ImplicitlyCopyable, Writable):
    """What may move a body."""

    case static  # nothing
    case kinematic  # only the velocity the game gives it
    case dynamic  # forces and contacts
