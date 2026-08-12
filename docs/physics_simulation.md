# Physics simulation: JAX-FEM and Genesis on a prescribed toolpath

`lcaf.simulation` holds two independent physics backends -- a JAX-FEM
elastoplastic finite-element solver and a Genesis material-point-method
(MPM) solver -- that both now consume the exact same JSONL toolpath format
`ForgeBrain.load_jsonl()` executes on the real machine (see
[state_machine.md](state_machine.md)) and `lcaf.toolpathing` exports (see
[toolpath_slicer.md](toolpath_slicer.md)). Both are launchable as local
subprocesses from the same toolpath slicer GUI
(`python -m lcaf.toolpathing.ui`, see
[toolpath_slicer_ui_guide.md](toolpath_slicer_ui_guide.md)) that already
shows the computational-geometry preview -- section **5. Physics
simulation** there runs either engine against whatever plan is currently
generated, without leaving that window.

Neither backend is required to use the toolpath slicer, ForgeBrain, or
LinuxCNC. They are optional, offline process-review tools for a workstation
with the right GPU/Python stack -- not something the Raspberry Pi control
image (`docs/software_setup.md`) needs or should run.

## Why two backends

- **JAX-FEM** (`lcaf.simulation.JAXFEM`) is a continuum, mesh-based
  small-strain J2-elastoplasticity solver. It is far cheaper per strike and
  gives a clean stress/plastic-strain field, at the cost of no contact
  mechanics, no remeshing, and an implicit small-cumulative-strain
  assumption (see its own scope section below).
- **Genesis** (`lcaf.simulation.Genesis`) is a particle-based MPM solver.
  It handles large, topology-changing deformation more naturally (particles,
  not a fixed mesh) at a much higher computational cost, and needs the
  aggressive remeshing-between-strikes strategy `GenesisForge.py`'s own
  header comment documents at length (its bug history is preserved there
  deliberately -- read it before trusting a result).

Both are order-of-magnitude engineering tools for reviewing a toolpath
before cutting real material, not a substitute for physical proving --
exactly the same caveat `toolpath_slicer.md`'s own "Limits of the
computational-geometry model" section already makes about the preview one
level up.

## Shared plumbing

- **`lcaf.simulation.toolpath_io.load_toolpath(path)`** parses a JSONL file
  into a `LoadedToolpath` of `StrikeSpec` objects -- one per `STRIKE`
  operation, with the slicer's own metadata (`stock_radius_mm`,
  `radial_reduction_mm`, die dimensions, `material`, segment bounds, ...)
  already flattened out. It deliberately does **not** apply
  `ForgeBrain._retracted_offset_mm()`'s machine-standoff correction -- a
  simulation drives directly off the planner's own coordinates, not a
  specific machine's configured retract position. Every non-`STRIKE`
  operation (`REHEAT`, `INSPECT`, `MOVE_ONLY`, `DWELL`, `CUSTOM`) is counted
  but not physically simulated, matching `state_machine.md`'s own note that
  `lcaf.toolpathing` only ever emits `STRIKE` and the controller does not
  yet distinguish the others.
- **`lcaf.simulation.material_properties.resolve_elastoplastic_properties`**
  bridges a JSONL strike's own `material`/`target_temperature` (the same
  picker `lcaf.toolpathing.material` and the slicer GUI already use) into
  the elastic modulus, Poisson's ratio, density, yield stress, and
  hardening modulus a FEM/MPM solve needs, which
  `lcaf.toolpathing.material` deliberately does not provide (see that
  module's own docstring -- it only exposes what the geometric preview and
  a slab-method hand estimate need). Like `lcaf.toolpathing.material`,
  every constant here is a rough, order-of-magnitude engineering estimate,
  not a sourced alloy datasheet or a fitted Johnson-Cook/Voce model.
- One material/temperature per run, resolved from the plan's *first*
  strike -- `SliceSettings` (and so every JSONL a real plan produces) is
  itself one material/temperature for an entire plan, never per-operation.

## Installing the dependencies

Neither engine is a dependency of `lcaf.control`, `lcaf.toolpathing`, or
`lcaf.toolpathing.ui` -- that Tk UI stays importable and usable with no
`jax`/`genesis` installed at all; it only ever shells out to these
backends as a subprocess, and reports a clean "not installed" message in
its log panel if you try to run one that is not (see
[toolpath_slicer_ui_guide.md](toolpath_slicer_ui_guide.md)).

**JAX-FEM** (`lcaf.simulation.JAXFEM`):

```
pip install jax jaxlib jax-fem meshio matplotlib
```

Use the CPU or CUDA `jaxlib` build appropriate for your workstation (see
the JAX project's own install matrix); everything in this package is
otherwise plain JAX with no GPU-specific code of its own.
`opencv-python` (`cv2`) is optional -- if it is not installed, `.mp4`
export is skipped and a note is printed, but VTK/PNG output is unaffected.

**Genesis** (`lcaf.simulation.Genesis`), reproduced from
`GenesisInstallation.py`:

```
# 1. PyTorch, matching your platform:
pip install torch --index-url https://download.pytorch.org/whl/cu121   # NVIDIA CUDA
pip install torch --index-url https://download.pytorch.org/whl/rocm6.0 # AMD ROCm
pip install torch                                                      # Apple Silicon / CPU

# 2. Genesis itself:
pip install genesis-world
```

`GenesisForge.py` additionally needs `numpy`, `matplotlib`, `scipy`,
`opencv-python`, and `scikit-image` (all hard dependencies of that script,
used for its rendering/rotation pipeline).

## Running against a JSONL toolpath

Either from the toolpath slicer GUI's **5. Physics simulation** section
(pick an engine, an output folder, **Run physics simulation** -- it writes
the current plan to `<output folder>/toolpath.jsonl` and launches the
chosen engine as a subprocess, streaming its output into the log panel),
or directly from the command line:

```powershell
$env:PYTHONPATH = (Resolve-Path .\src)

python -m lcaf.simulation.JAXFEM.toolpath_forge toolpaths\my_plan.jsonl --out output_jaxfem

python -m lcaf.simulation.Genesis.GenesisForge --jsonl toolpaths\my_plan.jsonl --workdir output_genesis
```

`GenesisForge.py` runs its original hardcoded two-strike demo unchanged
when `--jsonl` is omitted (`python -m lcaf.simulation.Genesis.GenesisForge`
with no arguments) -- `--jsonl` only replaces the tool path and material,
never the rest of the simulation/rendering pipeline. `--workdir` chooses
where that script's own `output/` tree is created (default: the current
directory, i.e. `./output`, exactly as before); each JSONL-driven UI run
picks a fresh `--workdir` so repeated runs do not overwrite each other's
video/CSV output.

## How a JSONL strike becomes a simulated load step

Both backends drive their boundary conditions from the same fields:

- **`x` / `rotation`** select which axial region and which rotated face of
  the billet a strike acts on -- directly, since `docs/toolpath_slicer.md`'s
  own machine axis convention (X = billet's long axis, billet rotates
  about X, Z = the direction the upper die travels) already matches both
  engines' existing die/rotation conventions.
- **`metadata.radial_reduction_mm`** (not `die_gap`, which is a machine Z
  command -- see `toolpath_slicer.md`) is the quantity both engines
  actually press to: the cumulative reduction from the pristine stock
  radius as of that exact pass. Both loaders (`toolpath_forge.py`'s
  per-strike BC, `GenesisForge.py`'s `_build_tool_path_from_jsonl`) treat
  it as an absolute target, tracking each (segment, rotation)'s own
  previous pass so a multi-pass strike (deep reductions the slicer split
  across several retract/re-strike passes, see `toolpath_slicer.md`)
  presses only the *additional* depth each subsequent pass needs, not the
  full amount again from scratch.
- **`metadata.stock_radius_mm`**, **`die_width_mm`**, **`die_length_mm`**,
  **`upper_die_radius_mm`** size the simulated billet cross-section and
  die/anvil/punch geometry.
- **`metadata.material`** / **`target_temperature`** resolve one
  `ElastoplasticProperties` for the whole run (see above).

Every strike presses from zero to its full commanded depth, then fully
retracts back to zero, before the next strike's boundary condition is
applied -- both engines already worked this way (`Hexagon.py`'s own
press/release pass structure; `GenesisForge.py`'s mandatory
remesh-before-every-strike, which always starts from a relaxed geometry).
This is not just a numerical convenience: it mirrors the real machine's
own per-operation retract sequence (`docs/state_machine.md`'s
`MotionCoordinator` retracts Z, then X/Y, before every single operation).

## JAX-FEM (`lcaf.simulation.JAXFEM.toolpath_forge`)

Generalises `Hexagon.py`'s own hardcoded two-phase hex-bar architecture (a
J2-elastoplastic mesh with incremental Dirichlet-BC press/release passes)
to an arbitrary JSONL toolpath -- any number of strikes at any axial
region/rotation, not just six 60-degree passes over two fixed regions.
(`Hexagon.py` itself is left as a standalone worked example; its own
`die_face_loc` reference-before-definition bug, which would have crashed
on the very first BC build, is fixed in place since this module reuses
that exact BC-selection approach.)

**Scope, read literally, not as a hedge** (mirrors
`toolpath_slicer.md`'s own "Limits" section):

- **No contact mechanics.** The die and anvil are Dirichlet displacement
  boundary conditions on selected mesh nodes, not rigid bodies -- there is
  no normal/friction contact solve.
- **No remeshing, no updated-Lagrangian geometry.** The mesh is built once
  from the plan's stock radius and axial extent and reused, unmodified,
  for every strike (a small-strain incremental formulation, exactly as in
  `Hexagon.py`). Plastic history (stress, equivalent plastic strain)
  correctly accumulates across strikes through the `ForgingPlasticity`
  internal variables, but the *reference* geometry the mesh coordinates
  describe never updates. A plan whose strikes remove a large fraction of
  the stock radius is outside what this small-strain assumption can
  represent faithfully -- treat results as increasingly approximate as
  cumulative reduction grows, not as a hard cutoff.
- **One material/temperature for the whole run** (see above).
- **Elastic modulus/yield/hardening are placeholders**
  (`lcaf.simulation.material_properties`), not sourced data.
- A rigid clamp (all three displacements fixed) is applied at machine
  X=0 -- matching `toolpath_slicer.md`'s own axis convention ("X=0 is the
  clamp") -- plus a Z-fixed anvil-support condition along the whole
  billet length; `Hexagon.py`'s own free-floating-rod approximation (only
  pinning X at both ends to remove rigid-body motion) does not apply here
  since a real JSONL toolpath always starts from the actual clamped end.

**Output** (under `--out`): `vtk/*.vtu` (one per strike, open in ParaView),
`frames/*.png` (one dark-themed 3D scatter of cell centroids coloured by
equivalent plastic strain per strike), `forge_jaxfem.mp4` (assembled from
those frames, skipped if `opencv-python` is not installed), and
`summary.json` (per-strike peak equivalent plastic strain / von Mises
stress, plus totals).

## Genesis (`lcaf.simulation.Genesis.GenesisForge`)

`--jsonl` replaces only the tool path (`TOOL_PATH`), billet/anvil/punch
sizing (`cfg`), and material (`steel`) with values derived from the file;
the scene-building, mandatory-remesh-per-strike, and rendering/export
pipeline documented at length in this script's own header comment (bug
history, remeshing design, rotation-via-marching-cubes, tool-drive
pattern) are completely unchanged, and everything that comment already
says about MPM at forging temperatures being numerically difficult, slow,
and not experimentally validated applies equally to a JSONL-driven run.

`_build_tool_path_from_jsonl` expands each `STRIKE` operation, in file
order, into this script's own `translate`/`rotate`/`punch` step vocabulary
-- a rotate step whenever the commanded rotation changes, a translate step
whenever the commanded X changes, then a punch step -- mirroring
`MotionCoordinator`'s own retract/rotate/move sequence
(`docs/state_machine.md`) at the level this simulation actually models.

**Output** (under `--workdir`, inside its own `output/` subfolder):
`forge_camera.mp4`, `forge_particles.mp4`, `forge_solid_3d.mp4`,
`forge_solid_xz.mp4`, `forge_solid_xy.mp4`, `diagnostics.csv` (per-step
strain/Jacobian/CFL diagnostics and warning flags), `npy/*.npy` (raw
particle positions), and PNG stills alongside each video. See the CFL/
Jacobian-inversion/particle-mass warning thresholds in `SolverConfig` and
the flag logic in `export_frame` before trusting a run that reports any of
them.

## What neither backend predicts

Same list `toolpath_slicer.md` already gives for the computational-geometry
preview, and it applies here too, physics solve or not: true metal
flow/grain flow beyond what each solver's own strain field represents,
flash formation, springback after die release beyond what elastic
unloading in the model itself produces, die deflection/compliance,
friction distribution across a contact face (neither engine models
friction at all here), strain-hardening-rate effects, adiabatic heating or
any in-process temperature evolution (`target_temperature` is a fixed,
plan-wide constant, not simulated), grain structure, or tooling/fixture
collisions. Treat every output here as a process-planning and review aid,
the same way `toolpath_slicer.md` asks you to treat its own preview --
never as a substitute for physical proving.
