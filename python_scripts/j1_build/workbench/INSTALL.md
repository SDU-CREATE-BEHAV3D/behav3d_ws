# Run the workbench on another machine

Validated here: **Windows x64, CPython 3.12.8**, native desktop graphics.
Install Python 3.12 x64 and Git. Internet access is needed for dependencies and
the DDS download. **No ROS, colcon build or running robot is required.**

## Install and launch (PowerShell)

```powershell
git clone --branch oriented-bead-dev https://github.com/SDU-CREATE-BEHAV3D/behav3d_ws.git
cd behav3d_ws
py -3.12 -m venv behav3d
.\behav3d\Scripts\python.exe -m pip install -r python_scripts/j1_build/requirements-windows-lock.txt
.\behav3d\Scripts\python.exe -c "import dds, numpy, scipy, open3d, potpourri3d, pyvista, pyvistaqt, fcl, collada; from PySide6 import QtWidgets; print('Workbench dependencies OK')"
.\python_scripts\j1_build\run_workbench.cmd
```

Run these commands from the repository root. No environment activation or
PowerShell execution-policy changes are needed. Keep the environment at
`behav3d_ws/behav3d`: the Windows launcher expects that location. Create a fresh
environment on the new machine; do not copy the existing venv.

`requirements-windows-lock.txt` records the installed Windows versions.
If an exact pinned version has no wheel on the new machine, keep Python 3.12
x64 and use `python_scripts/j1_build/requirements.txt` in a fresh environment
instead. That file installs DDS with its `formats,viz` extras, including the Qt
viewer dependencies. Record any version changes and verify the desktop preview
before using the new installation for experiments.

## Inputs and outputs

Keep the repository's `mesh/` folder. Current startup inputs are:

- `mesh/ScanMesh_simple_centered_30.stl`
- `mesh/fields/field_state_centered_30_subdiv1.npz`
- `mesh/fields/field_state_centered_30.npz` (original goal for width-field mode)
- `mesh/fields/width_field_inverse_heat_centered_30.npz` (optional width map)

Collision checking also needs the repository's
`src/custom_workcell/ur20_workcell/urdf/workcell_macro.xacro` and
`src/custom_workcell/ur20_workcell/meshes/ram_extruder_v2_simplified.dae`.
The checker finds these locally; no ROS installation is needed to read them.

Set startup inputs in `python_scripts/j1_build/workbench/config.py`, under
`InputOptions`. Do not copy `workbench/user_defaults.json` from another PC:
saved defaults override config and can contain absolute paths. To resume an
advanced run, transfer its `.b3dstate` file and use **Open state**.
New sessions go into `python_scripts/j1_build/workbench/outputs/`.

## Libraries used by this installation

- [3DP-DDS](https://github.com/ozgucbertug/3DP-DDS): bead simulation; pinned to
  commit `66161c037d0d29fbb073aaa1027d436cbe2ba5f5` in both requirements files.
- [Open3D](https://www.open3d.org/): mesh operations and raycasting, 0.19.0.
- [Potpourri3D](https://github.com/nmwsharp/potpourri3d): heat fields, 1.4.0.
- [PyVista](https://docs.pyvista.org/) 0.49.2 / VTK 9.7.1, PyVistaQt 0.13.2 and
  [PySide6](https://doc.qt.io/qtforpython-6/) 6.12.0: desktop viewer and panels.
- [python-fcl](https://github.com/BerkeleyAutomation/python-fcl) 0.7.0.11 and
  [pycollada](https://pycollada.readthedocs.io/en/latest/) 0.9.3: collision checks
  and tool mesh loading. NumPy 2.5.4 and SciPy 1.18.1 support numerical work.

## Prompt for a coding assistant

> Set up and launch the Python-only simulator from this repository's
> `oriented-bead-dev` branch. Follow `python_scripts/j1_build/workbench/INSTALL.md`.
> Create a Python 3.12 x64 venv named `behav3d` at the repository root, install
> the documented requirements, check imports and input files, then open the
> native workbench. Preserve the existing simulation algorithms and report any
> installation errors or necessary version changes. Do not install ROS.
