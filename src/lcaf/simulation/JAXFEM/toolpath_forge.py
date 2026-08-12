"""Run a JAX-FEM elastoplastic forging simulation over a prescribed JSONL toolpath.

``Hexagon.py`` in this same package proved out a J2-elastoplasticity
architecture (mesh + incremental Dirichlet-BC press/release passes + VTK/
video export) for one hardcoded two-phase hex-bar schedule. This module
generalises that same architecture to *any* JSONL toolpath produced by
``lcaf.toolpathing`` (see ``docs/toolpath_slicer.md``) or loadable by
``ForgeBrain.load_jsonl()`` (``docs/state_machine.md``) -- an arbitrary
number of strikes at arbitrary axial regions/rotations, not just six 60-deg
passes over two fixed phases.

Scope and honesty, mirrored from ``docs/toolpath_slicer.md``'s own "Limits
of the computational-geometry model" section:

- No contact mechanics. Like ``Hexagon.py``/``SimulateOnePress.py``, the die
  and anvil are Dirichlet displacement boundary conditions, not rigid
  bodies -- there is no normal/friction contact solve.
- No remeshing and no updated-Lagrangian geometry: the mesh is built once,
  reused unmodified for every strike (small-strain incremental formulation,
  exactly as in ``Hexagon.py``). Plastic history (stress, equivalent
  plastic strain) accumulates correctly across strikes through the
  ``ForgingPlasticity`` internal variables; the *reference* geometry the
  mesh coordinates describe never updates. Large cumulative reductions
  (most of the stock radius) are outside what a small-strain formulation
  can represent faithfully.
- One material/temperature per run, resolved from the *first* strike in
  the file -- matching ``lcaf.toolpathing.toolpath_slicer.SliceSettings``,
  which is itself a single material/temperature for an entire plan.
- Every strike presses (0 -> full commanded depth) then fully releases
  (commanded depth -> 0) before the next strike's boundary condition is
  applied, matching ``Hexagon.py``'s own press/release pattern and, not
  coincidentally, the real machine's own per-operation retract sequence
  (see ``docs/state_machine.md``'s ``MotionCoordinator`` retract-Z step
  before every operation).
- Elastic modulus/yield/hardening are order-of-magnitude engineering
  placeholders (``lcaf.simulation.material_properties``), not a sourced
  alloy datasheet or a fitted Johnson-Cook/Voce model -- see that module's
  own docstring.

None of the above is a defect to silently trust around, same as
``docs/toolpath_slicer.md`` says about the computational-geometry preview:
treat this as a process-planning/review aid, not a substitute for physical
proving.
"""

from __future__ import annotations

import argparse
import json
import math
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable

import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

from lcaf.simulation.material_properties import (  # noqa: E402
    ElastoplasticProperties,
    resolve_elastoplastic_properties,
)
from lcaf.simulation.toolpath_io import LoadedToolpath, StrikeSpec, load_toolpath  # noqa: E402

_ATOL_MM = 1e-6
_NODE_BAND_MM = 1.5  # tolerance band (mm) for selecting "on the die face" nodes


class SimulationDependencyError(RuntimeError):
    """Raised when jax/jax_fem is not importable in this environment."""


def _import_jax_fem():
    """Deferred import so this module (loader, mesh/BC math, CLI parsing)
    stays importable and testable on a machine without jax_fem installed --
    only actually running a simulation requires it."""
    try:
        import jax  # noqa: F401
        import jax.numpy as jnp
        from jax_fem.generate_mesh import Mesh, box_mesh_gmsh, get_meshio_cell_type
        from jax_fem.problem import Problem
        from jax_fem.solver import solver
        from jax_fem.utils import save_sol
    except ImportError as error:
        raise SimulationDependencyError(
            "jax/jax_fem is not installed in this Python environment. This "
            "backend runs on a simulation workstation, not the Raspberry Pi "
            "control image -- see docs/physics_simulation.md for install "
            f"steps. Original error: {error}"
        ) from error
    return jax, jnp, Mesh, box_mesh_gmsh, get_meshio_cell_type, Problem, solver, save_sol


# ---------------------------------------------------------------------------
# Mesh
# ---------------------------------------------------------------------------


def _build_mesh(*, length_mm: float, half_width_mm: float, nx: int, ny: int, nz: int, data_dir: Path):
    _, _, Mesh, box_mesh_gmsh, get_meshio_cell_type, _, _, _ = _import_jax_fem()
    ele_type = "HEX8"
    cell_type = get_meshio_cell_type(ele_type)
    meshio_mesh = box_mesh_gmsh(
        Nx=nx,
        Ny=ny,
        Nz=nz,
        domain_x=length_mm,
        domain_y=2.0 * half_width_mm,
        domain_z=2.0 * half_width_mm,
        data_dir=str(data_dir),
        ele_type=ele_type,
    )
    mesh = Mesh(np.array(meshio_mesh.points), meshio_mesh.cells_dict[cell_type])
    mesh.points = np.array(mesh.points)
    # X: [0, length_mm], clamp end already at X=0 (docs/toolpath_slicer.md's
    # own machine axis convention -- "X=0 is the clamp").
    # Y: recentre to [-half_width, +half_width] (billet centreline at Y=0).
    # Z: left at [0, 2*half_width] -- billet bottom (anvil contact) at Z=0,
    #    exactly Hexagon.py's own convention.
    mesh.points[:, 1] -= half_width_mm
    return mesh, ele_type


# ---------------------------------------------------------------------------
# J2 plasticity problem, parameterised by material instead of hardcoded
# ---------------------------------------------------------------------------


def _make_forging_plasticity_class(props: ElastoplasticProperties):
    """Build a ``Problem`` subclass closing over this run's material
    constants. Architecture is Hexagon.py's ``ForgingPlasticity`` verbatim
    (incremental J2 radial return with linear isotropic hardening); only
    the constants come from :mod:`lcaf.simulation.material_properties`
    instead of a hardcoded hot-steel placeholder.
    """
    _, jnp, _, _, _, Problem, _, _ = _import_jax_fem()

    mu = props.young_modulus_pa / (2.0 * (1.0 + props.poisson_ratio))
    lam = (
        props.young_modulus_pa
        * props.poisson_ratio
        / ((1.0 + props.poisson_ratio) * (1.0 - 2.0 * props.poisson_ratio))
    )
    sig0 = float(props.yield_stress_pa)
    hardening = float(props.hardening_modulus_pa)
    dim = 3

    class ForgingPlasticity(Problem):
        def custom_init(self):
            self.fe = self.fes[0]
            nc = len(self.fe.cells)
            nq = self.fe.num_quads

            self.sigmas_old = np.zeros((nc, nq, dim, dim))
            self.epsilons_old = np.zeros((nc, nq, dim, dim))
            self.eps_p_eq_old = np.zeros((nc, nq))

            self.internal_vars = [self.sigmas_old, self.epsilons_old, self.eps_p_eq_old]

        def get_tensor_map(self):
            _, stress_return_map = self._get_constitutive_maps()
            return stress_return_map

        def _get_constitutive_maps(self):
            def safe_sqrt(x):
                return jnp.where(x > 0.0, jnp.sqrt(x), 0.0)

            def safe_div(x, y):
                return jnp.where(y == 0.0, 0.0, x / y)

            def strain_from_grad(u_grad):
                return 0.5 * (u_grad + u_grad.T)

            def elastic_stress(eps):
                return lam * jnp.trace(eps) * jnp.eye(dim) + 2.0 * mu * eps

            def stress_return_map(u_grad, sigma_old, epsilon_old, eps_p_eq_old):
                eps_crt = strain_from_grad(u_grad)
                delta_eps = eps_crt - epsilon_old
                sigma_tr = sigma_old + elastic_stress(delta_eps)

                s_dev = sigma_tr - (1.0 / dim) * jnp.trace(sigma_tr) * jnp.eye(dim)
                s_norm = safe_sqrt(1.5 * jnp.sum(s_dev * s_dev))

                sig_y = sig0 + hardening * eps_p_eq_old
                f_yield = s_norm - sig_y

                d_gamma = jnp.where(
                    f_yield > 0.0, f_yield / (2.0 * mu + (2.0 / 3.0) * hardening), 0.0
                )

                n_hat = safe_div(s_dev, s_norm)
                return sigma_tr - 2.0 * mu * d_gamma * n_hat

            return strain_from_grad, stress_return_map

        def stress_strain_fns(self):
            import jax

            strain_fn, srm = self._get_constitutive_maps()
            return jax.vmap(jax.vmap(strain_fn)), jax.vmap(jax.vmap(srm))

        def update_internal_vars(self, sol):
            u_grads = self.fe.sol_to_grad(sol)
            vmap_strain, vmap_srm = self.stress_strain_fns()

            new_sigma = vmap_srm(u_grads, self.sigmas_old, self.epsilons_old, self.eps_p_eq_old)
            new_epsilon = vmap_strain(u_grads)

            delta_eps = new_epsilon - self.epsilons_old
            sigma_tr = self.sigmas_old + (
                lam * jnp.trace(delta_eps, axis1=-2, axis2=-1)[..., None, None] * jnp.eye(dim)
                + 2.0 * mu * delta_eps
            )
            s_dev = (
                sigma_tr
                - (1.0 / 3.0) * jnp.trace(sigma_tr, axis1=-2, axis2=-1)[..., None, None] * jnp.eye(dim)
            )
            s_norm = jnp.sqrt(jnp.maximum(1.5 * jnp.sum(s_dev * s_dev, axis=(-2, -1)), 0.0))
            sig_y = sig0 + hardening * self.eps_p_eq_old
            f_y = s_norm - sig_y
            d_gamma = jnp.where(f_y > 0.0, f_y / (2.0 * mu + (2.0 / 3.0) * hardening), 0.0)
            new_eps_p_eq = self.eps_p_eq_old + (
                jnp.sqrt(2.0 / 3.0) * 2.0 * mu / (2.0 * mu + (2.0 / 3.0) * hardening)
            ) * d_gamma

            self.sigmas_old = np.array(new_sigma)
            self.epsilons_old = np.array(new_epsilon)
            self.eps_p_eq_old = np.array(new_eps_p_eq)
            self.internal_vars = [self.sigmas_old, self.epsilons_old, self.eps_p_eq_old]

        def get_von_mises(self):
            s = self.sigmas_old
            s_dev = s - (1.0 / 3.0) * np.trace(s, axis1=-2, axis2=-1)[..., None, None] * np.eye(dim)
            return np.sqrt(1.5 * np.sum(s_dev * s_dev, axis=(-2, -1)))

    return ForgingPlasticity


# ---------------------------------------------------------------------------
# Boundary conditions -- one strike's die/anvil/clamp Dirichlet BC set
# ---------------------------------------------------------------------------


def make_strike_bc_info(
    *,
    x0_mm: float,
    x1_mm: float,
    angle_deg: float,
    disp_mag_mm: float,
    frac: float,
    stock_radius_mm: float,
    clamp_x_mm: float = 0.0,
    y_centre_mm: float = 0.0,
    z_centre_mm: float,
) -> list:
    """Build ``dirichlet_bc_info`` for one load increment of one strike.

    Directly generalises ``Hexagon.py``'s ``make_bc_info``: instead of a
    fixed hex-face angle table, ``x0_mm``/``x1_mm``/``angle_deg`` come
    straight from one JSONL ``STRIKE`` operation's own
    ``segment_x_start_mm``/``segment_x_end_mm``/``rotation`` -- the
    machine's own billet-rotates-about-X convention (see
    ``docs/toolpath_slicer.md``'s "Machine axis convention") already
    matches Hexagon.py's own angle parameterisation (0 deg = the +Z top
    face) exactly, so no remapping is needed.

    Three BCs act together:
      1. Anvil support (Z=0, fixed in Z) along the whole billet length --
         the real anvil supports the billet everywhere, not just under the
         die.
      2. The die face itself (nodes in ``[x0_mm, x1_mm]`` within
         ``_NODE_BAND_MM`` of the pristine ``stock_radius_mm`` surface in
         the strike's own direction), displaced inward by
         ``frac * disp_mag_mm``.
      3. A rigid clamp at ``clamp_x_mm`` (all three displacement
         components fixed) -- the real machine's X=0 clamp
         (``docs/toolpath_slicer.md``), unlike Hexagon.py's free-floating
         rod (which only pinned X at both ends to remove rigid-body
         motion, since it modelled an already-clamped mid-bar segment).
    """
    theta = math.radians(angle_deg)
    ny = math.sin(theta)
    nz = math.cos(theta)
    disp = frac * disp_mag_mm

    def bottom_z(point):
        return abs(point[2]) < _ATOL_MM

    def zero_disp(point):
        return 0.0

    def die_face_loc(point):
        in_x = (point[0] >= x0_mm - _ATOL_MM) and (point[0] <= x1_mm + _ATOL_MM)
        proj = ny * (point[1] - y_centre_mm) + nz * (point[2] - z_centre_mm)
        on_face = proj >= (stock_radius_mm - _NODE_BAND_MM)
        return in_x and on_face

    def die_disp_y(point):
        return -ny * disp

    def die_disp_z(point):
        return -nz * disp

    def clamp_face(point):
        return abs(point[0] - clamp_x_mm) < _ATOL_MM

    location_fns = [bottom_z, die_face_loc, die_face_loc, clamp_face, clamp_face, clamp_face]
    vecs = [2, 1, 2, 0, 1, 2]
    value_fns = [zero_disp, die_disp_y, die_disp_z, zero_disp, zero_disp, zero_disp]
    return [location_fns, vecs, value_fns]


# ---------------------------------------------------------------------------
# Per-strike pass runner
# ---------------------------------------------------------------------------


def _run_strike(
    problem,
    *,
    strike: StrikeSpec,
    stock_radius_mm: float,
    z_centre_mm: float,
    clamp_x_mm: float,
    press_increments: int,
    release_increments: int,
    vtk_dir: Path | None,
    label: str,
):
    _, _, _, _, _, _, solver, save_sol = _import_jax_fem()

    sol_list = None

    def _solve_at(frac: float):
        nonlocal sol_list
        bc_info = make_strike_bc_info(
            x0_mm=strike.segment_x_start_mm,
            x1_mm=strike.segment_x_end_mm,
            angle_deg=strike.rotation_deg,
            disp_mag_mm=strike.radial_reduction_mm,
            frac=frac,
            stock_radius_mm=stock_radius_mm,
            clamp_x_mm=clamp_x_mm,
            z_centre_mm=z_centre_mm,
        )
        problem.fe.update_Dirichlet_boundary_conditions(bc_info)
        try:
            result = solver(problem, solver_options={"petsc_solver": {}})
        except Exception as error:  # pragma: no cover - solver failure path
            print(f"    [WARNING] {label}: solver failed at frac={frac:.2f}: {error}")
            return
        sol_list = result
        problem.update_internal_vars(sol_list[0])

    for inc in range(press_increments + 1):
        _solve_at(inc / press_increments if press_increments else 1.0)

    peak_eps_p = float(problem.eps_p_eq_old.max())
    peak_von_mises_pa = float(problem.get_von_mises().max())
    peak_sol = sol_list

    for inc in range(release_increments + 1):
        _solve_at(1.0 - inc / release_increments if release_increments else 0.0)

    if vtk_dir is not None and peak_sol is not None:
        save_sol(problem.fe, peak_sol[0], str(vtk_dir / f"{label}.vtu"))

    return peak_sol, peak_eps_p, peak_von_mises_pa


# ---------------------------------------------------------------------------
# Rendering (lightweight -- one scatter frame per strike, no external mesh
# geometry lib beyond matplotlib, unlike GenesisForge.py/Hexagon.py which
# also pull in scipy/scikit-image for convex-hull/marching-cubes surfaces)
# ---------------------------------------------------------------------------


def _render_strike_frame(
    *,
    points_mm: "np.ndarray",
    cells: "np.ndarray",
    eps_p,
    label: str,
    length_mm: float,
    half_width_mm: float,
    frame_path: Path,
) -> None:
    n_cells = cells.shape[0]
    cell_pts = points_mm[cells.reshape(-1)].reshape(n_cells, 8, 3)
    centroids = cell_pts.mean(axis=1)
    cell_eps = np.asarray(eps_p).mean(axis=-1)
    eps_max = max(float(cell_eps.max()), 1e-8)

    fig = plt.figure(figsize=(9, 7), dpi=100)
    fig.patch.set_facecolor("#0d0d0d")
    ax = fig.add_subplot(111, projection="3d")
    ax.set_facecolor("#0d0d0d")

    sc = ax.scatter(
        centroids[:, 0],
        centroids[:, 1],
        centroids[:, 2],
        c=cell_eps,
        cmap="plasma",
        vmin=0.0,
        vmax=eps_max,
        s=6,
        alpha=0.9,
        linewidths=0,
    )
    ax.set_xlim(0.0, length_mm)
    ax.set_ylim(-half_width_mm * 1.3, half_width_mm * 1.3)
    ax.set_zlim(-half_width_mm * 0.3, half_width_mm * 2.3)
    ax.view_init(22, -48)
    ax.set_title(f"JAX-FEM forging -- {label}", color="white", fontsize=10, fontweight="bold")
    for fn, lbl in [(ax.set_xlabel, "X (mm)"), (ax.set_ylabel, "Y (mm)"), (ax.set_zlabel, "Z (mm)")]:
        fn(lbl, color="#999999", fontsize=8)
    ax.tick_params(colors="#666666", labelsize=6)
    for pane in (ax.xaxis.pane, ax.yaxis.pane, ax.zaxis.pane):
        pane.fill = False
        pane.set_edgecolor("#222222")
    cb = fig.colorbar(sc, ax=ax, shrink=0.6, pad=0.08)
    cb.set_label("Equivalent plastic strain", color="white", fontsize=8)
    plt.setp(plt.getp(cb.ax.axes, "yticklabels"), color="white")

    fig.savefig(frame_path, facecolor=fig.get_facecolor())
    plt.close(fig)


def _write_video(frame_paths: list[Path], video_path: Path, fps: int = 2) -> bool:
    try:
        import cv2
    except ImportError:
        print("    [note] opencv-python not installed -- skipping video export (PNG frames still written).")
        return False
    if not frame_paths:
        return False
    first = cv2.imread(str(frame_paths[0]))
    if first is None:
        return False
    height, width = first.shape[:2]
    writer = cv2.VideoWriter(str(video_path), cv2.VideoWriter_fourcc(*"mp4v"), fps, (width, height))
    for frame_path in frame_paths:
        image = cv2.imread(str(frame_path))
        if image is None:
            continue
        if image.shape[:2] != (height, width):
            image = cv2.resize(image, (width, height))
        writer.write(image)
    writer.release()
    return True


# ---------------------------------------------------------------------------
# Public entry point
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class StrikeResult:
    step: int
    label: str
    peak_equivalent_plastic_strain: float
    peak_von_mises_mpa: float


@dataclass(frozen=True)
class SimulationSummary:
    output_dir: Path
    vtk_dir: Path
    frames_dir: Path
    video_path: Path | None
    n_strikes_simulated: int
    n_operations_skipped: int
    strike_results: tuple[StrikeResult, ...] = field(default_factory=tuple)
    max_equivalent_plastic_strain: float = 0.0
    elapsed_seconds: float = 0.0

    def write_json(self, path: str | Path) -> Path:
        out_path = Path(path)
        out_path.write_text(
            json.dumps(
                {
                    "output_dir": str(self.output_dir),
                    "vtk_dir": str(self.vtk_dir),
                    "frames_dir": str(self.frames_dir),
                    "video_path": str(self.video_path) if self.video_path else None,
                    "n_strikes_simulated": self.n_strikes_simulated,
                    "n_operations_skipped": self.n_operations_skipped,
                    "max_equivalent_plastic_strain": self.max_equivalent_plastic_strain,
                    "elapsed_seconds": self.elapsed_seconds,
                    "strikes": [
                        {
                            "step": result.step,
                            "label": result.label,
                            "peak_equivalent_plastic_strain": result.peak_equivalent_plastic_strain,
                            "peak_von_mises_mpa": result.peak_von_mises_mpa,
                        }
                        for result in self.strike_results
                    ],
                },
                indent=2,
            ),
            encoding="utf-8",
        )
        return out_path


def simulate_toolpath(
    jsonl_path: str | Path,
    output_dir: str | Path,
    *,
    mesh_resolution: tuple[int, int, int] = (48, 10, 10),
    press_increments: int = 6,
    release_increments: int = 3,
    make_video: bool = True,
    video_fps: int = 2,
    progress_callback: Callable[[int, int, str], None] | None = None,
) -> SimulationSummary:
    """Simulate every ``STRIKE`` operation in ``jsonl_path`` in order,
    against one J2-elastoplastic mesh sized from the plan's own stock
    radius and axial extent. See the module docstring for scope/limits.
    """
    loaded: LoadedToolpath = load_toolpath(jsonl_path)
    if not loaded.strikes:
        raise ValueError(f"No STRIKE operations found in {jsonl_path}")

    out_dir = Path(output_dir)
    vtk_dir = out_dir / "vtk"
    frames_dir = out_dir / "frames"
    mesh_dir = out_dir / "mesh"
    vtk_dir.mkdir(parents=True, exist_ok=True)
    frames_dir.mkdir(parents=True, exist_ok=True)
    mesh_dir.mkdir(parents=True, exist_ok=True)

    stock_radius_mm = loaded.stock_radius_mm or 20.0
    _, x_max = loaded.x_extent_mm
    segment_x_max = max((strike.segment_x_end_mm for strike in loaded.strikes), default=x_max)
    length_mm = max(segment_x_max, x_max) + stock_radius_mm  # margin past the last strike, for the free end
    length_mm = max(length_mm, 4.0 * stock_radius_mm)

    first_strike = loaded.strikes[0]
    props = resolve_elastoplastic_properties(first_strike.material, first_strike.target_temperature_c)
    print(
        f"Material: {first_strike.material} @ {first_strike.target_temperature_c:.0f} C -> "
        f"E={props.young_modulus_pa / 1e9:.2f} GPa, yield={props.yield_stress_pa / 1e6:.1f} MPa"
    )

    forging_plasticity_cls = _make_forging_plasticity_class(props)

    nx, ny, nz = mesh_resolution
    mesh, ele_type = _build_mesh(
        length_mm=length_mm, half_width_mm=stock_radius_mm, nx=nx, ny=ny, nz=nz, data_dir=mesh_dir
    )
    z_centre_mm = stock_radius_mm
    clamp_x_mm = 0.0

    print(f"Mesh: {nx}x{ny}x{nz} elements over {length_mm:.1f} x {2 * stock_radius_mm:.1f} x {2 * stock_radius_mm:.1f} mm")
    print(f"Strikes to simulate: {len(loaded.strikes)} (skipped {len(loaded.skipped_operations)} non-STRIKE operations)")

    initial_bc = make_strike_bc_info(
        x0_mm=0.0,
        x1_mm=0.0,
        angle_deg=0.0,
        disp_mag_mm=0.0,
        frac=0.0,
        stock_radius_mm=stock_radius_mm,
        clamp_x_mm=clamp_x_mm,
        z_centre_mm=z_centre_mm,
    )
    problem = forging_plasticity_cls(
        mesh=mesh, vec=3, dim=3, ele_type=ele_type, dirichlet_bc_info=initial_bc
    )

    strike_results: list[StrikeResult] = []
    frame_paths: list[Path] = []
    max_eps_p = 0.0
    start_time = time.time()

    for index, strike in enumerate(loaded.strikes):
        label = (
            f"step{strike.step:04d}_seg{strike.segment_index:02d}"
            f"_rot{strike.rotation_deg:.0f}_pass{strike.strike_pass}of{strike.strike_pass_count}"
        )
        print(f"[{index + 1}/{len(loaded.strikes)}] {label}: pressing to {strike.radial_reduction_mm:.2f} mm reduction")
        if progress_callback is not None:
            progress_callback(index + 1, len(loaded.strikes), label)

        peak_sol, peak_eps_p, peak_von_mises_pa = _run_strike(
            problem,
            strike=strike,
            stock_radius_mm=stock_radius_mm,
            z_centre_mm=z_centre_mm,
            clamp_x_mm=clamp_x_mm,
            press_increments=press_increments,
            release_increments=release_increments,
            vtk_dir=vtk_dir,
            label=label,
        )
        max_eps_p = max(max_eps_p, peak_eps_p)
        strike_results.append(
            StrikeResult(
                step=strike.step,
                label=label,
                peak_equivalent_plastic_strain=peak_eps_p,
                peak_von_mises_mpa=peak_von_mises_pa / 1.0e6,
            )
        )
        print(f"    peak eq. plastic strain={peak_eps_p:.4f}  peak von Mises={peak_von_mises_pa / 1e6:.1f} MPa")

        if peak_sol is not None:
            frame_path = frames_dir / f"{label}.png"
            points_displaced = mesh.points + np.array(peak_sol[0]).reshape(-1, 3)
            _render_strike_frame(
                points_mm=points_displaced,
                cells=np.array(mesh.cells),
                eps_p=problem.eps_p_eq_old,
                label=label,
                length_mm=length_mm,
                half_width_mm=stock_radius_mm,
                frame_path=frame_path,
            )
            frame_paths.append(frame_path)

    video_path: Path | None = None
    if make_video and frame_paths:
        candidate = out_dir / "forge_jaxfem.mp4"
        if _write_video(frame_paths, candidate, fps=video_fps):
            video_path = candidate

    summary = SimulationSummary(
        output_dir=out_dir,
        vtk_dir=vtk_dir,
        frames_dir=frames_dir,
        video_path=video_path,
        n_strikes_simulated=len(loaded.strikes),
        n_operations_skipped=len(loaded.skipped_operations),
        strike_results=tuple(strike_results),
        max_equivalent_plastic_strain=max_eps_p,
        elapsed_seconds=time.time() - start_time,
    )
    summary.write_json(out_dir / "summary.json")
    return summary


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=(
            "Run a JAX-FEM elastoplastic forging simulation over a JSONL toolpath -- the "
            "same file lcaf.toolpathing exports and ForgeBrain.load_jsonl() executes on the "
            "machine (see docs/toolpath_slicer.md, docs/state_machine.md)."
        )
    )
    parser.add_argument("toolpath", type=Path, help="JSONL toolpath file")
    parser.add_argument("--out", type=Path, default=Path("output_jaxfem"), help="Output directory")
    parser.add_argument("--mesh-nx", type=int, default=48, help="Elements along the billet's long (X) axis")
    parser.add_argument("--mesh-ny", type=int, default=10, help="Elements across Y")
    parser.add_argument("--mesh-nz", type=int, default=10, help="Elements across Z")
    parser.add_argument("--press-increments", type=int, default=6, help="Load steps ramping 0 -> full depth per strike")
    parser.add_argument("--release-increments", type=int, default=3, help="Load steps ramping full depth -> 0 per strike")
    parser.add_argument("--no-video", action="store_true", help="Skip mp4 assembly (PNG frames/VTK are always written)")
    parser.add_argument("--video-fps", type=int, default=2, help="Frames per second for the assembled mp4 (one frame per strike)")
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_arg_parser().parse_args(argv)
    try:
        summary = simulate_toolpath(
            args.toolpath,
            args.out,
            mesh_resolution=(args.mesh_nx, args.mesh_ny, args.mesh_nz),
            press_increments=args.press_increments,
            release_increments=args.release_increments,
            make_video=not args.no_video,
            video_fps=args.video_fps,
        )
    except SimulationDependencyError as error:
        print(f"Cannot run: {error}")
        return 3
    except (ValueError, FileNotFoundError) as error:
        print(f"Simulation not run: {error}")
        return 2

    print()
    print(f"Simulated {summary.n_strikes_simulated} strikes "
          f"({summary.n_operations_skipped} non-STRIKE operations in the file were skipped).")
    print(f"Peak equivalent plastic strain: {summary.max_equivalent_plastic_strain:.4f}")
    print(f"VTK output: {summary.vtk_dir} (open in ParaView)")
    print(f"PNG frames: {summary.frames_dir}")
    if summary.video_path is not None:
        print(f"Video: {summary.video_path}")
    print(f"Summary JSON: {summary.output_dir / 'summary.json'}")
    print(f"Elapsed: {summary.elapsed_seconds:.1f}s")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
