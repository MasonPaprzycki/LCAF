"""Elastic-plastic constants for the JAXFEM/Genesis physics backends.

``lcaf.toolpathing.material`` deliberately only exposes ``formability``,
``flow_stress_mpa``, and ``friction_coefficient`` (see its own module
docstring) -- enough to drive a geometric bulge heuristic and a slab-method
hand calculation, not a real constitutive model. A finite-element/MPM solve
additionally needs an elastic modulus, Poisson's ratio, density, a yield
stress, and a hardening modulus, none of which that module claims to
provide. This module supplies those, keyed by the same material strings
(``lcaf.toolpathing.material.MATERIALS``) so a JSONL toolpath's own
``metadata.material``/``target_temperature`` selects one consistent set of
numbers across the slicer's preview, its force estimate, and both physics
backends.

Like ``lcaf.toolpathing.material``, every constant here is a deliberately
rough, order-of-magnitude engineering estimate (textbook hot/cold-working
ranges for each family), not a sourced alloy datasheet or a fitted
Johnson-Cook/Voce model. ``Hexagon.py`` already used exactly this kind of
placeholder for hot steel (``E~50 GPa, yield~15 MPa`` at ~1150 C); this
module generalises that same idea across every family/temperature band
``lcaf.toolpathing.material`` defines, instead of leaving it hardcoded once
per simulation script.
"""

from __future__ import annotations

from dataclasses import dataclass

from lcaf.toolpathing.material import MaterialBand, resolve_material_band


@dataclass(frozen=True)
class ElastoplasticProperties:
    """Constants a J2-plasticity FEM solve or an MPM ``ElastoPlastic``
    material both need, in SI units (Pascals, kg/m^3) -- the unit system
    ``GenesisForge.py`` already uses; JAXFEM callers should convert (JAX-FEM
    itself is unit-agnostic, see ``SimulateOnePress.py``)."""

    young_modulus_pa: float
    poisson_ratio: float
    density_kg_m3: float
    yield_stress_pa: float
    hardening_modulus_pa: float


# Room/near-room-temperature elastic modulus per family, before the
# temperature-band softening below is applied. Order-of-magnitude
# handbook values: mild steel ~200 GPa, aluminum alloys ~69-71 GPa,
# oil-based modelling clay/plasticine is soft-solid-like, not metal --
# ~1 MPa is a common "very compliant, quasi-incompressible" fit used for
# plasticine-forging analogue-experiment literature.
_COLD_YOUNG_MODULUS_PA: dict[str, float] = {
    "plasticine": 1.0e6,
    "aluminum": 69.0e9,
    "steel": 200.0e9,
}

_POISSON_RATIO: dict[str, float] = {
    "plasticine": 0.45,  # nearly incompressible, like most soft solids/rubbers
    "aluminum": 0.33,
    "steel": 0.29,
}

_DENSITY_KG_M3: dict[str, float] = {
    "plasticine": 1750.0,
    "aluminum": 2700.0,
    "steel": 7700.0,
}

# Hot-working modulus knockdown: hot metal is dramatically more compliant
# than its room-temperature modulus (this is exactly the E~50 GPa @
# ~1150 C vs. E~200 GPa cold that Hexagon.py's own comment calls out for
# steel). formability (0..1, from lcaf.toolpathing.material) already
# encodes "how hot/soft this band is" -- reuse it directly rather than
# inventing a second temperature curve: cold/low-formability bands keep
# close to the full cold modulus, hot/high-formability bands are knocked
# down toward a soft floor.
_HOT_MODULUS_FLOOR_FRACTION = 0.20  # a fully "hot" band keeps >=20% of cold E


def _family(material: str) -> str:
    return material.strip().lower().split("_", 1)[0]


def resolve_elastoplastic_properties(material: str, temperature_c: float) -> ElastoplasticProperties:
    """Resolve elastic-plastic constants for one material/temperature.

    ``material`` accepts any key ``lcaf.toolpathing.material.MATERIALS``
    does (a bare family or a named grade, e.g. ``"steel_4140"``) -- the
    family (the part before the first ``_``) selects the base modulus/
    density/Poisson's ratio table above, while the exact grade's own
    ``MaterialBand`` (``resolve_material_band``) supplies flow stress and
    formability the same way the slicer's preview/force-estimate already
    do, so a harder-graded steel reports a higher yield stress than a
    mild one at the same temperature.
    """
    band: MaterialBand = resolve_material_band(material, temperature_c)
    family = _family(material)

    cold_modulus_pa = _COLD_YOUNG_MODULUS_PA.get(family, _COLD_YOUNG_MODULUS_PA["steel"])
    poisson_ratio = _POISSON_RATIO.get(family, _POISSON_RATIO["steel"])
    density_kg_m3 = _DENSITY_KG_M3.get(family, _DENSITY_KG_M3["steel"])

    modulus_fraction = 1.0 - band.formability * (1.0 - _HOT_MODULUS_FLOOR_FRACTION)
    young_modulus_pa = cold_modulus_pa * modulus_fraction

    yield_stress_pa = band.flow_stress_mpa * 1.0e6
    # Light isotropic hardening, proportional to the initial yield stress --
    # matches Hexagon.py's own hardcoded ratio (yield=15 MPa, hardening=100
    # MPa, ~6.7x) closely enough to serve as a general default across
    # materials/temperatures without a separate hardening table.
    hardening_modulus_pa = yield_stress_pa * 6.5

    return ElastoplasticProperties(
        young_modulus_pa=young_modulus_pa,
        poisson_ratio=poisson_ratio,
        density_kg_m3=density_kg_m3,
        yield_stress_pa=yield_stress_pa,
        hardening_modulus_pa=hardening_modulus_pa,
    )
