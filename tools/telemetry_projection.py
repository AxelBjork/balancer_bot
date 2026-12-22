"""Lightweight stdlib-only flat field projection for reflected telemetry dataclasses."""
from __future__ import annotations

import dataclasses
from functools import lru_cache
from operator import attrgetter
from typing import Any, Callable, get_type_hints


@dataclasses.dataclass(frozen=True)
class TelemetryProjection:
    """Precomputed flat scalar projection over a (possibly nested) dataclass."""

    names: tuple[str, ...]
    extract: Callable[[Any], tuple[Any, ...]]

    def row_dict(self, sample: Any) -> dict[str, Any]:
        """Return a flat dict mapping leaf field names to projected values."""
        return dict(zip(self.names, self.extract(sample)))


@lru_cache(maxsize=None)
def flat_telemetry_projection(value_type: type[Any]) -> TelemetryProjection:
    """Keep archived column names and wire order when fields move into groups."""
    paths: dict[str, str] = {}

    def visit(group: type[Any], prefix: str) -> None:
        hints = get_type_hints(group)
        for field in dataclasses.fields(group):
            name = field.name
            path = prefix + name
            if dataclasses.is_dataclass(hints[name]):
                visit(hints[name], path + ".")
            elif name in paths:
                raise ValueError(
                    f"Duplicate telemetry leaf field {name!r}: {paths[name]!r} and {path!r}"
                )
            else:
                paths[name] = path

    visit(value_type, "")
    # attrgetter returns a scalar for one path and requires at least one path.
    if len(paths) < 2:
        getters = tuple(map(attrgetter, paths.values()))
        return TelemetryProjection(tuple(paths), lambda sample: tuple(get(sample) for get in getters))
    return TelemetryProjection(tuple(paths), attrgetter(*paths.values()))
