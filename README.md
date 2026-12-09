# CAROL: Coordinated Aggregate Robotics with Online control Lyapunov and barrier functions

[![Kotlin](https://img.shields.io/badge/dynamic/toml?url=https%3A%2F%2Fraw.githubusercontent.com%2Fangelacorte%2Fcarol-experiments%2Fmaster%2Fgradle%2Flibs.versions.toml&query=%24.versions.kotlin&label=Kotlin&color=blue)](https://kotlinlang.org)
[![Collektive](https://img.shields.io/badge/dynamic/toml?url=https%3A%2F%2Fraw.githubusercontent.com%2Fangelacorte%2Fcarol-experiments%2Fmaster%2Fgradle%2Flibs.versions.toml&query=%24.versions.collektive&label=Collektive&color=purple)](https://github.com/Collektive/collektive)
[![CI/CD](https://github.com/angelacorte/carol-experiments/actions/workflows/dispatcher.yml/badge.svg?branch=master)](https://github.com/angelacorte/carol-experiments/actions/workflows/dispatcher.yml)
[![Gurobi](https://img.shields.io/badge/dynamic/toml?url=https%3A%2F%2Fraw.githubusercontent.com%2Fangelacorte%2Fcarol-experiments%2Fmaster%2Fgradle%2Flibs.versions.toml&query=%24.versions.gurobi&label=Gurobi&color=orange)](https://www.gurobi.com/)
[![Release](https://img.shields.io/github/v/release/angelacorte/carol-experiments?sort=semver)](https://github.com/angelacorte/carol-experiments/releases)
[![License](https://img.shields.io/badge/License-Apache_2.0-green.svg)](https://github.com/angelacorte/carol-experiments)

**CAROL** is a fully distributed, multi-robot control framework written in Kotlin. It bridges the gap between **Aggregate Programming** (via the Collektive framework) and **Optimization-based Control** using Control Lyapunov Functions (CLFs) and Control Barrier Functions (CBFs).

By leveraging the **Alternating Direction Method of Multipliers (ADMM)**, CAROL allows a swarm of robots to negotiate safe and optimal trajectories in a fully distributed manner, ensuring goal convergence, obstacle avoidance, inter-robot collision avoidance, and communication range maintenance.



## ✨ Key Features

* **Distributed Consensus (ADMM)**: Solves coupled multi-agent Quadratic Programs (QPs) using local and pairwise micro-iterations, eliminating the need for a central coordinator.
* **Safety & Connectivity (CBFs)**:
    * *Obstacle Avoidance*: Hard constraints to dodge static environment hazards.
    * *Collision Avoidance*: Hard constraints to maintain a minimum safe distance between neighbors.
    * *Communication Range*: Soft constraints (with L1 penalty) to maintain network connectivity without causing solver freezing when physical boundaries force a split.
* **Goal Tracking (CLFs)**: Proportional nominal controllers paired with CLFs to ensure asymptotic convergence to target destinations.
* **Zero-Order Hold (ZOH) Discretization**: Exact discrete-time robustification of continuous-time dynamics, ensuring the QP solver remains strictly affine and mathematically sound.
* **Formula DSL for CLF/CBF constraints**: CLFs and CBFs are declared through a small Kotlin DSL that keeps formulas readable while updating state-dependent coefficients at runtime.
* **Stateless Architecture**: Completely thread-safe and immutable constraint definitions, ready for parallelized processing and coroutines.

## Current experiments

Scenarios are Alchemist Kotlin DSL scripts under `simulation/src/main/kts/` and have matching effects in `effects/`.

| Experiment | Brief description | Script | Entrypoint | Active CBFs |
| --- | --- | --- | --- | --- |
| No obstacle, split targets | Two robot groups track two different targets in free space; focuses on coordination and collision/speed safety without obstacle constraints. | `noObstacle.alchemist.kts` | `NoObstacleKt.noObstacleEntrypoint` | `MaxSpeedCBF`, `CollisionAvoidanceCBF` |
| Common moving target | All robots track one moving target while avoiding a static obstacle and preserving connectivity when possible. | `followTarget.alchemist.kts` | `CommonTargetKt.commonTargetEntrypoint` | `ObstacleAvoidanceCBF`, `MaxSpeedCBF`, `CollisionAvoidanceCBF`, `CommunicationRangeCBF` |
| Leader-follower | A distributedly elected leader follows the target; neighbors follow the leader while respecting obstacle, collision, and range constraints. | `followLeader.alchemist.kts` | `FollowLeaderKt.followLeaderEntrypoint` | `ObstacleAvoidanceCBF`, `MaxSpeedCBF`, `CollisionAvoidanceCBF`, `CommunicationRangeCBF` |
| Different targets | Robots are assigned different `TargetID` values and split toward separate goals with obstacle and pairwise safety constraints. | `differentTargets.alchemist.kts` | `MultipleTargetsKt.multipleTargetEntrypoint` | `ObstacleAvoidanceCBF`, `MaxSpeedCBF`, `CollisionAvoidanceCBF` |

## 🏗️ Project Structure

The build has two Gradle modules:

* `core`: the reusable library (ADMM, CLF/CBF DSL, Gurobi solver). It does not depend on Alchemist
  and is the module meant to be published.
* `simulation`: Alchemist integration, scenarios and run tasks. It depends on `core` and is not published.

```text
core/src/main/kotlin/it/unibo/collektive/
├── admm/                                   ADMM entrypoint, state and core loop
├── device/                                 TimeSensor and Actuator interfaces to plug in a runtime
├── control/                                CLF/CBF definitions and nominal control
│   └── dsl/                                Formula DSL for reusable CLF/CBF constraints
├── solver/gurobi/                          Gurobi integration, constraints, license setup
├── mathutils/                              Vector and numeric utilities
└── model/                                  Domain models (Device, Target, Obstacle, ...)

simulation/src/main/
├── kts/                                    Alchemist simulation scenarios (Kotlin DSL scripts)
└── kotlin/it/unibo/
    ├── alchemist/                          Custom Alchemist actions/effects
    └── collektive/
        ├── entrypoints/                    Scenario entrypoints (NoObstacle, FollowLeader, ...)
        └── alchemist/                      Alchemist actuator/sensors, environment bridge, SolverProperty
```

## CLF/CBF formula DSL

Control functions are defined in `core/src/main/kotlin/it/unibo/collektive/control/`.
The reusable formula machinery lives in `core/src/main/kotlin/it/unibo/collektive/control/dsl/`.

The DSL keeps the important solver invariant explicit: formulas are built once when the reusable
Gurobi model is installed, while robot positions, neighbor state, time step, safety margins, speed
bounds, and other runtime values are evaluated again at every solver update. This lets constraints
such as collision avoidance stay readable:

```kotlin
override fun ControlFunctionScope.formula(): ConstraintFormula {
    val distance = self.position - other.position
    val minDistance = max(self.safeMargin, other.safeMargin)
    val h = squaredNorm(distance) - squared(minDistance)
    return 2.0 * dot(distance, self.u - other.u) + slack greaterThanOrEqualTo
        -(eta / timeStep) * h
}
```

To add a new control function:

- extend `CBF` or `CLF`;
- implement `ControlFunctionScope.formula()`;
- express changing values through `self`, `other`, `timeStep`, `scalar { ... }`, or `vector { ... }`;
- use `syncFrom` when the installed function must refresh dynamic providers such as moving targets
  or obstacles.

More details, including the extension rules and available expression operators, are documented in
`core/src/main/kotlin/it/unibo/collektive/control/dsl/README.md`.

## 🚀 Prerequisites

- JDK 17+ (project compiles on JVM 17).
- Gurobi Optimizer installed.
- A valid Gurobi license of your own (see below).

### Gurobi license

No Gurobi license is bundled with this project or its published artifacts: every user must provide their own
at runtime. When a solver starts, the license is looked up as follows:

1. If `GRB_WLSACCESSID`, `GRB_WLSSECRET` and `GRB_LICENSEID` are all set, they are used as
   [Web License Service](https://www.gurobi.com/features/web-license-service/) credentials.
2. Otherwise Gurobi resolves the license itself: first the `GRB_LICENSE_FILE` environment variable,
   then its [default locations](https://support.gurobi.com/hc/en-us/articles/360013417211)
   (e.g. `~/gurobi.lic`, `/opt/gurobi/gurobi.lic` on Linux, `/Library/gurobi/gurobi.lic` on macOS).

`GRB_LICENSE_FILE` must be an environment variable: a JVM system property (`-DGRB_LICENSE_FILE=...`) is not
seen by Gurobi's native library.
If your license is not in a default location, pass it explicitly to Gradle:

```bash
GRB_LICENSE_FILE="/absolute/path/to/gurobi.lic" ./gradlew runNoObstacleGraphic
GRB_LICENSE_FILE="/absolute/path/to/gurobi.lic" ./gradlew runAllBatch
```

When using the library programmatically, `GurobiSolver` (the default `Solver` implementation in `core`) takes
the `GRBEnv` to use, so you fully control how the Gurobi environment is created (e.g. a compute server or custom
parameters) and can share one environment among the solvers of many devices; `defaultGurobiEnv(logEnabled)`
creates one with the license supplied at runtime. In the simulations, `SolverProperty` accepts an
`envFactory: (QpSettings) -> GRBEnv` for the same purpose (default: `defaultGurobiEnv(settings.logEnabled)`).

## 🛠️ Configuration and Usage

Common molecules/parameters used by entrypoints:

- `TargetID`: target to track for each robot.
- `MaxSpeed`: robot max speed bound.
- `SafeMargin`: robot safety margin (and obstacle margin where applicable).
- `ControlPeriodMS`: control loop period used by ADMM step execution.
- `PrimalTolerance` / `DualTolerance`: ADMM stopping tolerances.
- `CommunicationDistance`: required in scenarios using communication-range constraints (`followTarget`, `followLeader`).
- `RhoADMM` (default `10.0`)
- `RhoResidual` (default `0.5`)
- `RhoSlack` (default `2.0`)
- `LogEnabled` (default `false`)

Base environment/scheduler values (frequency, network distance, obstacle radius/margin, target move times, etc.) are set in each scenario script; shared defaults and building blocks (`robot`, `target`, `obstacle`, `moveTarget`) are in `simulation/src/main/kotlin/it/unibo/collektive/alchemist/ScenarioDsl.kt`.

### Running the Simulation
Ensure your Gurobi license is properly set up.
Run one scenario (examples):

```bash
./gradlew runFollowTargetGraphic
```

Gradle auto-generates `run<Name>Graphic` and `run<Name>Batch` tasks from every `.alchemist.kts` file in `simulation/src/main/kts/`.

## 🧪 Mathematical Details

The control model is discrete-time with zero-order hold (ZOH):

```text
p(k+1) = p(k) + Delta_t * u(k)
```

At each control step, each robot solves a local QP that keeps control close to a nominal command while enforcing safety and consensus terms. A simplified objective is:

```text
min_u,s   ||u - u_nom||^2 + rho_slack * ||s||_1 + ADMM augmented terms
```

- CLF terms push the state toward the assigned target (goal convergence).
- CBF terms impose forward-invariance-style inequalities for safety (speed, obstacle, and pairwise collision limits).
- Communication range (when enabled) is relaxed via slack `s` to degrade gracefully instead of making the QP infeasible.

ADMM terminates when primal and dual residuals are below `PrimalTolerance` and `DualTolerance` (per robot molecules), or when scenario iteration/time limits are reached.
