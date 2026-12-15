# Experiment Campaign

## General Parameters

- Bead height: 20 mm
- Bead Width: 40 mm (+- 2)
- Bead spacing: 36 mm (35mm in pilots)
- Net dot steps: 18002 (19002 in pilots)
- Nominal volume per bead: 22.09 mL
- Scan every: 10 targets

## E01

- [x] **Offline Lattice**

- **Targets:** `/home/lab/behav3d_ws/yaml/E01/targets_lattice.yaml`
- **Config:** `/home/lab/behav3d_ws/src/behav3d_orchestrator/config/print_yaml_and_scan_sequence_config.yaml`
- **Sequence:** `/home/lab/behav3d_ws/src/behav3d_orchestrator/behav3d_orchestrator/print_yaml_and_scan_sequence.py`

- **Pilot run:** ``

- [x] **Offline Rule-Based**

- **Targets:** `/home/lab/behav3d_ws/yaml/E01/targets_rule_based.yaml`
- **Config:** `/home/lab/behav3d_ws/src/behav3d_orchestrator/config/print_yaml_and_scan_sequence_config.yaml`
- **Sequence:** `/home/lab/behav3d_ws/src/behav3d_orchestrator/behav3d_orchestrator/print_yaml_and_scan_sequence.py`

- **Pilot run:** `/home/lab/behav3d_ws/captures/261113_112808`

- [x] **Iterative**

- **Field:** `/home/lab/behav3d_ws/mesh/fields/field_state_centered_30.npz`
- **Config:** `/home/lab/behav3d_ws/src/behav3d_orchestrator/config/geometry_representation_scan_print_loop_config.yaml`
- **Sequence:** `/home/lab/behav3d_ws/src/behav3d_orchestrator/behav3d_orchestrator/geometry_representation_scan_print_loop.py`

## E02

### A: Fault Region

- Extrusion_reduction_pct: 50.0%

- [x] **Offline Rule-Based (Fault Region)**

- **Targets:** `/home/lab/behav3d_ws/yaml/E01/targets_rule_based.yaml`
- **Mesh:** `/home/lab/behav3d_ws/mesh/fault_region.stl`
- **Config:** `/home/lab/behav3d_ws/src/behav3d_orchestrator/config/print_yaml_fault_and_scan_sequence_config.yaml`
- **Sequence:** `/home/lab/behav3d_ws/src/behav3d_orchestrator/behav3d_orchestrator/print_yaml_fault_and_scan_sequence.py`

- [x] **Iterative (Fault Region)**

- **Field:** `/home/lab/behav3d_ws/mesh/fields/field_state_centered_30.npz`
- **Config:** `/home/lab/behav3d_ws/src/behav3d_orchestrator/config/geometry_representation_fault_scan_print_loop_config.yaml`
- **Mesh:** `/home/lab/behav3d_ws/mesh/fault_region.stl`
- **Sequence:** `/home/lab/behav3d_ws/src/behav3d_orchestrator/behav3d_orchestrator/geometry_representation_fault_scan_print_loop.py`

- **Pilot run:** `/home/lab/behav3d_ws/captures/261123_141938`

### B: Every N Beads

- Fault_every_n_beads: 5
- Extrusion_reduction_pct: 100.0%
- Targets per cycle: 10
- Skipped extrusion: targets 5, 10, 15, ...; no forward or retract steps
- Bead count: attempted targets across cycles; starts at 1 for each run

- [x] **Offline Rule-Based (Periodic Fault)**

- **Targets:** `/home/lab/behav3d_ws/yaml/E01/targets_rule_based.yaml`
- **Config:** `/home/lab/behav3d_ws/src/behav3d_orchestrator/config/print_yaml_periodic_fault_and_scan_sequence_config.yaml`
- **Sequence:** `/home/lab/behav3d_ws/src/behav3d_orchestrator/behav3d_orchestrator/print_yaml_periodic_fault_and_scan_sequence.py`

- [x] **Iterative (Periodic Fault)**

- **Field:** `/home/lab/behav3d_ws/mesh/fields/field_state_centered_30_base.npz`
- **Config:** `/home/lab/behav3d_ws/src/behav3d_orchestrator/config/geometry_representation_periodic_fault_scan_print_loop_config.yaml`
- **Sequence:** `/home/lab/behav3d_ws/src/behav3d_orchestrator/behav3d_orchestrator/geometry_representation_periodic_fault_scan_print_loop.py`

## E03

- [ ] **Iterative Addition**

- **Field:** `/home/lab/behav3d_ws/mesh/fields/field_state_centered_30.npz`
- **Config:** ``
- **Sequence:** ``

- [ ] **Iterative Removal**

- **Field:** `/home/lab/behav3d_ws/mesh/fields/field_state_centered_30.npz`
- **Config:** ``
- **Sequence:** ``
