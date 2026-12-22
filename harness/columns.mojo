"""Field names of a struct by reflection, for tests that check a list written by hand against the struct it describes."""


def field_names[T: AnyType]() -> List[String]:
    var out = List[String]()
    comptime names = reflect[T].field_names()
    comptime for i in range(reflect[T].field_count()):
        out.append(String(materialize[names[i]]()))
    return out^


def list_columns[T: AnyType]() -> List[String]:
    """The names of the fields that are a `List`."""
    var out = List[String]()
    comptime names = reflect[T].field_names()
    comptime for i in range(reflect[T].field_count()):
        if String(reflect[reflect[T].field_at[i].T].base_name()) == "List":
            out.append(String(materialize[names[i]]()))
    return out^
