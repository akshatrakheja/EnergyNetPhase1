# EnergyNet Phase 1 — Energy Router Power Electronics (OpenModelica)

Phase 1 of the EnergyNet simulation stack. This repository models a single
energy router at the power-electronics layer — validating converter behavior at
the microsecond-to-millisecond timescale and producing the port efficiency
datasheet consumed by Phase 2.

> **Phase 2** (community DC microgrid dispatch and power flow):
> [github.com/akshatrakheja/EnergyNetSimulation](https://github.com/akshatrakheja/EnergyNetSimulation)

---

## What EnergyNet is

EnergyNet is an Internet-inspired architecture for decentralized electricity
distribution. It draws on lessons from the telecom industry's shift from
centralized circuit switching to decentralized packet switching, applying the
same architectural logic to energy: software-defined routers, DC backplane
cables, and an open Energy Protocol for inter-domain negotiation.

> Birgersson et al., "EnergyNet Explained: Internetification of Energy
> Distribution," arXiv:2509.08152 (2025).
> [https://arxiv.org/abs/2509.08152](https://arxiv.org/abs/2509.08152)

---

## What this repository contains

### Converter models (`.mo`)

Each port of an energy router is a bidirectional DC–DC converter. Models
progress from open-loop to closed-loop to full loss parameterization:

| File | Converter | Stage |
|---|---|---|
| `DabOpenLoop.mo` | Dual Active Bridge (peer port) | Open-loop, ideal |
| `DabClosedLoop.mo` | DAB | PI-controlled |
| `DabClosedLoopLossy.mo` | DAB | Closed-loop + full loss model |
| `LlcOpenLoop.mo` | LLC resonant (solar port) | Open-loop |
| `LlcOpenLoopv2.mo` | LLC | Refined open-loop |
| `LlcClosedLoop.mo` | LLC | PI-controlled |
| `LlcClosedLoopLossy.mo` | LLC | Closed-loop + full loss model |
| `BuckBoostSync.mo` | Synchronous buck-boost (battery port) | Ideal |
| `BuckBoostSyncLossy.mo` | Synchronous buck-boost | Full loss model |
| `GridTiePort.mo` | Full AC stack (DAB + inverter, grid port) | Lossy |
| `FullStackPort.mo` | All four ports on a shared DC bus | Ideal |
| `FullStackPortLossy.mo` | All four ports on a shared DC bus | Full loss model |
| `MultiPortRouter.mo` | Complete router with EROS-lite droop control | Full |

`MultiPortRouter.mo` is the capstone model: four converter ports sharing a
400 V DC backplane, coordinated by a droop-based control law that mimics the
Energy Router Operating System (EROS). Battery is the primary swing reserve,
grid is the last resort.

### Characterization scripts (`.mos`)

OpenModelica scripts that sweep each port across its operating range and print
CSV output for efficiency curves, settling times, and standby power:

| Script group | What it measures |
|---|---|
| `eta_sweep_*.mos` | η(P) curve from 250 W to 5 kW in 250 W steps |
| `tau_*.mos` | Step-response settling time (10%→90%) |
| `standby_*.mos` | No-load converter draw (W) |

Ports covered: `battery`, `solar`, `peer`, `grid`.

### Results (Phase 2 handoff)

The scripts above produce the port datasheet used in Phase 2:

| Port | P_max | Peak η | τ | P_standby |
|---|---|---|---|---|
| Peer (DAB) | 5 kW | 0.989 | ~2.4 ms | 38.4 W |
| Battery (buck-boost) | 5 kW | 0.980 | ~0.45 ms | 3.9 W |
| Solar (LLC) | 5 kW | 0.976 | ~0.5 ms | 42.0 W |
| Grid (AC stack) | 5 kW | 0.937 | ~20 ms | 57.9 W |

These η(P) curves are loaded by `src/ports.py` in Phase 2 as lumped parameters
for the quasi-static dispatch simulation.

---

## Requirements

- [OpenModelica](https://openmodelica.org/) 1.21 or later (free, open-source)
- Modelica Standard Library 4.0 (bundled with OMEdit)

To run a characterization sweep from the OMC scripting environment:

```
cd("/path/to/energynet_phase1");
runScript("eta_sweep_battery.mos");
```

Output is printed as CSV to stdout and can be redirected to a file.

---

## References

- Birgersson et al., "EnergyNet Explained: Internetification of Energy
  Distribution," arXiv:2509.08152 (2025).
  [https://arxiv.org/abs/2509.08152](https://arxiv.org/abs/2509.08152)
- EnergyNet Task Force specification:
  [https://github.com/energyetf/energynet](https://github.com/energyetf/energynet)
- Modelica Association, Modelica Standard Library 4.0,
  [https://github.com/modelica/ModelicaStandardLibrary](https://github.com/modelica/ModelicaStandardLibrary)
