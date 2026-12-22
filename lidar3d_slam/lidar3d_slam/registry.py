"""Name -> class registry, one table per module kind (the plugin mechanism of the 2-D framework)."""

from __future__ import annotations

_REG: dict[str, dict[str, type]] = {}


def register(kind: str, name: str):
    def deco(cls):
        _REG.setdefault(kind, {})[name] = cls
        cls.name = name
        return cls

    return deco


def build(kind: str, name: str, **cfg):
    try:
        cls = _REG[kind][name]
    except KeyError as e:
        raise KeyError(
            f"no {kind} module '{name}'; have {sorted(_REG.get(kind, {}))}"
        ) from e
    return cls(**cfg)


def available(kind: str):
    return sorted(_REG.get(kind, {}))
