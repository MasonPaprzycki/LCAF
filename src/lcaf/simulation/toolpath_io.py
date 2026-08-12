"""Shared JSONL toolpath loading for the physics simulation backends.

``lcaf.toolpathing`` (see ``docs/toolpath_slicer.md``) writes one JSON object
per line -- the exact format ``ForgeBrain.load_jsonl()`` (see
``docs/state_machine.md``, ``lcaf/control/forge_brain.py``) consumes on the
machine. This module reads that same file for JAXFEM/Genesis, independent of
``lcaf.control`` -- it must import cleanly on a simulation workstation that
has no `linuxcnc`/`hal` modules installed at all.

Deliberately dependency-free (``json``/``dataclasses``/``pathlib`` only) so
both simulation backends can import it without pulling in JAX, Genesis, or
each other.

Only ``STRIKE`` operations carry the die/material geometry a physics
simulation needs (x/y/die_gap/rotation plus the slicer's own metadata --
stock radius, per-strike reduction, die dimensions, material). Every other
``operation`` value (``REHEAT``, ``INSPECT``, ``MOVE_ONLY``, ``DWELL``,
``CUSTOM``) is loaded but has no physical strike to simulate -- see
``docs/state_machine.md``'s EXECUTE_OPERATION notes: the current control
software does not yet distinguish them either, and
``lcaf.toolpathing.toolpath_slicer`` only ever emits ``STRIKE``.
"""

from __future__ import annotations

import json
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any


class ToolpathLoadError(ValueError):
    """Raised when a JSONL toolpath file cannot be parsed."""


@dataclass(frozen=True)
class StrikeSpec:
    """One ``STRIKE`` operation's physically-relevant fields, flattened out
    of its raw JSON dict (top-level fields plus the slicer's own
    ``metadata``) so a simulation backend never has to know the JSONL's own
    key layout.

    Units match the JSONL file itself: millimetres, degrees, Celsius --
    each backend converts to its own native unit system (JAX-FEM is
    unit-agnostic and used in mm here; Genesis's MPM solver is SI/metres,
    see ``GenesisForge.py``'s own ``INCH`` constant for the same pattern).

    ``die_gap_mm`` is the machine Z command, not a physical gap (see
    ``docs/toolpath_slicer.md``); it is not itself useful for simulation.
    ``radial_reduction_mm`` (from ``metadata``) is the quantity that
    actually matters -- how far this strike presses into the material,
    measured from the pristine stock radius -- and what both backends drive
    their die/punch displacement boundary condition from. It is the
    *cumulative* reduction at this (segment, rotation) as of this pass, not
    a delta since the previous pass, so a simulation should treat it as an
    absolute target depth for this strike, not an incremental stroke.
    """

    step: int
    operation: str
    x_mm: float
    y_mm: float
    die_gap_mm: float
    rotation_deg: float
    target_temperature_c: float

    material: str = "steel"
    stock_radius_mm: float = 0.0
    radial_reduction_mm: float = 0.0
    target_support_mm: float = 0.0
    die_width_mm: float | None = None
    die_length_mm: float | None = None
    die_corner_radius_mm: float = 0.0
    upper_die_radius_mm: float | None = None
    segment_index: int = 0
    segment_x_start_mm: float = 0.0
    segment_x_end_mm: float = 0.0
    cycle_index: int = 0
    strike_index: int = 0
    strike_pass: int = 1
    strike_pass_count: int = 1

    raw: dict[str, Any] = field(default_factory=dict, repr=False, compare=False)

    @property
    def is_strike(self) -> bool:
        return self.operation == "STRIKE"


@dataclass(frozen=True)
class LoadedToolpath:
    """Every operation from one JSONL file, split into the strikes a
    physics backend can actually simulate and the raw count of everything
    else (present in the file but not yet physically modelled -- see the
    module docstring)."""

    source: Path
    strikes: tuple[StrikeSpec, ...]
    skipped_operations: tuple[str, ...]

    @property
    def stock_radius_mm(self) -> float:
        """The stock radius every strike in this file was planned against.

        All strikes in one plan share the same ``stock_radius_mm`` (it is a
        ``SliceSettings`` input, not per-operation) -- this just reads it
        off the first strike for convenience. Returns 0.0 for an empty plan.
        """
        return self.strikes[0].stock_radius_mm if self.strikes else 0.0

    @property
    def material(self) -> str:
        """The material of the first strike, for convenience -- see
        ``materials_used`` if a plan mixes materials across strikes (the
        slicer itself never does this in one run, but a hand-edited or
        concatenated JSONL could)."""
        return self.strikes[0].material if self.strikes else "steel"

    @property
    def materials_used(self) -> tuple[str, ...]:
        seen: list[str] = []
        for strike in self.strikes:
            if strike.material not in seen:
                seen.append(strike.material)
        return tuple(seen)

    @property
    def x_extent_mm(self) -> tuple[float, float]:
        """(min, max) machine X commanded across every strike, 0/0 if empty."""
        if not self.strikes:
            return (0.0, 0.0)
        xs = [strike.x_mm for strike in self.strikes]
        return (min(xs), max(xs))


def _as_float(value: Any, default: float = 0.0) -> float:
    try:
        return float(value)
    except (TypeError, ValueError):
        return default


def load_toolpath(path: str | Path) -> LoadedToolpath:
    """Parse a JSONL toolpath file into :class:`LoadedToolpath`.

    Mirrors ``ForgeBrain.load_jsonl()``'s own parsing (``lcaf/control/
    forge_brain.py``) but deliberately does *not* apply its
    ``_retracted_offset_mm`` correction: that offset re-bases a coordinate
    onto this specific machine's configured retract/standoff position for
    LinuxCNC MDI motion, which has no meaning for a simulation driven
    directly off the slicer's own planned strike geometry. A simulation
    consumes the same x/y/die_gap/rotation the JSONL already carries, at
    the coordinates the planner itself computed (see
    ``docs/toolpath_slicer.md``).
    """
    file_path = Path(path)
    if not file_path.exists():
        raise ToolpathLoadError(f"Toolpath file does not exist: {file_path}")

    strikes: list[StrikeSpec] = []
    skipped: list[str] = []

    with open(file_path, "r", encoding="utf-8") as handle:
        for line_number, raw_line in enumerate(handle, start=1):
            line = raw_line.strip()
            if not line:
                continue
            try:
                data = json.loads(line)
            except json.JSONDecodeError as error:
                raise ToolpathLoadError(
                    f"{file_path}:{line_number}: invalid JSON ({error})"
                ) from error

            try:
                operation = str(data["operation"]).upper()
                step = int(data["step"])
            except KeyError as error:
                raise ToolpathLoadError(
                    f"{file_path}:{line_number}: missing required field {error}"
                ) from error

            if operation != "STRIKE":
                skipped.append(operation)
                continue

            metadata = data.get("metadata", {}) or {}
            die_width_mm = metadata.get("die_width_mm")
            die_length_mm = metadata.get("die_length_mm")
            upper_die_radius_mm = metadata.get("upper_die_radius_mm")

            strikes.append(
                StrikeSpec(
                    step=step,
                    operation=operation,
                    x_mm=_as_float(data.get("x")),
                    y_mm=_as_float(data.get("y")),
                    die_gap_mm=_as_float(data.get("die_gap")),
                    rotation_deg=_as_float(data.get("rotation")),
                    target_temperature_c=_as_float(data.get("target_temperature")),
                    material=str(metadata.get("material", "steel")),
                    stock_radius_mm=_as_float(metadata.get("stock_radius_mm")),
                    radial_reduction_mm=_as_float(metadata.get("radial_reduction_mm")),
                    target_support_mm=_as_float(metadata.get("target_support_mm")),
                    die_width_mm=_as_float(die_width_mm) if die_width_mm is not None else None,
                    die_length_mm=_as_float(die_length_mm) if die_length_mm is not None else None,
                    die_corner_radius_mm=_as_float(metadata.get("die_corner_radius_mm")),
                    upper_die_radius_mm=(
                        _as_float(upper_die_radius_mm) if upper_die_radius_mm is not None else None
                    ),
                    segment_index=int(metadata.get("segment_index", 0)),
                    segment_x_start_mm=_as_float(metadata.get("segment_x_start_mm")),
                    segment_x_end_mm=_as_float(metadata.get("segment_x_end_mm")),
                    cycle_index=int(metadata.get("cycle_index", 0)),
                    strike_index=int(metadata.get("strike_index", 0)),
                    strike_pass=int(metadata.get("strike_pass", 1)),
                    strike_pass_count=int(metadata.get("strike_pass_count", 1)),
                    raw=data,
                )
            )

    return LoadedToolpath(source=file_path, strikes=tuple(strikes), skipped_operations=tuple(skipped))
