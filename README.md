# 6-DOF Flight Dynamics - Natural Mode Analysis

Builds the decoupled longitudinal and lateral-directional linear state-space
models of a representative general-aviation aircraft (Navion-class stability
derivatives from standard flight-dynamics texts, cruise at U₀ = 176 ft/s) and
extracts the aircraft's natural modes. Eigenvalues, damping ratios, natural
frequencies and periods are computed live; each mode is excited by an
initial-condition response, and an s-plane map summarises them.

**Author:** Ali Murtaza · **Type:** Personal project · **Period:** Mar-Apr 2026
**Tools:** MATLAB R2026a, Control System Toolbox

## Models
- **Longitudinal** `[u, w, q, θ]` - short-period and phugoid modes.
- **Lateral-directional** `[β, p, r, φ]` - Dutch roll, roll subsidence, spiral.

## Computed modes (verified run)

| Mode | ωn (rad/s) | ζ | Period (s) | Character |
|---|---|---|---|---|
| Short-period | 3.60 | 0.69 | 2.42 | fast, well damped |
| Phugoid | 0.214 | 0.080 | 29.4 | slow, lightly damped |
| Dutch roll | 2.38 | 0.20 | 2.69 | moderately damped |
| Roll subsidence | - | - | τ = 0.12 s (t½ = 0.08 s) | fast, non-oscillatory |
| Spiral | - | - | t½ = 77.6 s | slow, marginally stable |

All modes lie in the left-half plane (stable), consistent with published
Navion-class results.

### Figures
| | |
|---|---|
| ![s-plane modes](assets/01_splane_modes.png) | ![Longitudinal modes](assets/02_longitudinal_modes.png) |
| ![Lateral modes](assets/03_lateral_modes.png) | |

## Run it
```matlab
cd src
flight_modes
```

## What this demonstrates
Linear flight-dynamics modelling, eigenstructure/modal analysis, damping and
frequency characterisation, and interpretation of aircraft handling-quality
modes in both the frequency (s-plane) and time domains.

## License
MIT - see [LICENSE](LICENSE).
