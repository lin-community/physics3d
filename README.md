# physics3d

English | [简体中文](README.zh-CN.md)

Pure-Lin (`[pure]`), deterministic 3D rigid-body physics engine depending only on `lin-community/vecmath`.

## Features

- **Dynamic SAH BVH Broadphase**: Flat-Arena tree with Surface Area Heuristic insertion, AVL balancing, predictive fat AABBs, and lexicographically sorted deterministic pair collection.
- **Convex Narrowphase**: Analytic fast paths (`Sphere-Sphere`, `Sphere-Box`, `Capsule-Sphere`), face-biased SAT `Box-Box`, and general **GJK + EPA** supporting `Sphere`, `Box`, `Capsule`, and `ConvexHull` with degenerate simplex and octahedron EPA fallbacks and tight initial EPA capacities.
- **4-Point Contact Manifolds & Warm Starting**: Sutherland-Hodgman face clipping for `Box-Box`, area-maximizing 4-point reduction, deterministic `featureId` encoding, and persistent impulse warm starting.
- **`@NoGC` SoA Sequential Impulse Solver**: Reusable Structure-of-Arrays workspace with `fixed` raw-pointer loops, isotropic Coulomb friction cone clamping, and Baumgarte pseudo-position correction (no restitution energy injection on resting stacks).
- **Island Sleeping**: Flat-array Union-Find contact islands (static/kinematic bodies never merge islands) with cascading wake propagation.
- **Read-Only Spatial Queries**: BVH-accelerated `Raycast`, `SweepSphere`, and `OverlapAabb` using stack-allocated BVH query traversal (concurrently safe under `--race`).
- **Pre-Alloc Safety Budgets**: Configurable `Physics3dLimits` validated before allocating or iterating, structured `Physics3dError` diagnostics, and finite-value guards across every entry point.

## Installation

Add `physics3d` to your `lin.toml`:

```toml
[dependencies]
"lin-community/physics3d" = "0.1.3"
```

Requires Lin `>=0.22.0`.

## Quick Start

```lin
import physics3d
import vecmath

fun Example() -> Unit ! physics3d.Physics3dError {
	var opts = physics3d.Physics3dOptions.Default()
	var world = try physics3d.World3d.New(opts)

	_ = try world.AddBody(physics3d.Body3d.Static(
		.Box{ halfExtents: vecmath.Vec3.New(10.0, 0.5, 10.0) },
		vecmath.Vec3.New(0.0, -0.5, 0.0)
	))

	let boxId = try world.AddBody(physics3d.Body3d.Dynamic(
		.Box{ halfExtents: vecmath.Vec3.New(0.5, 0.5, 0.5) },
		vecmath.Vec3.New(0.0, 3.0, 0.0),
		1.0
	))

	var step = 0
	for step < 60 {
		try world.Step(1.0 / 60.0)
		step += 1
	}

	let hit = world.Raycast(
		vecmath.Ray3.New(vecmath.Vec3.New(0.0, 10.0, 0.0), vecmath.Vec3.New(0.0, -1.0, 0.0)),
		20.0
	)
	_ = boxId
	_ = hit
	.Ok(.())
}
```

## API Overview

- **Types**: `World3d`, `BodyId3d`, `Body3d`, `BodyType3d`, `Collider3d` (`.Sphere`, `.Box`, `.Capsule`, `.ConvexHull`), `ContactPoint3d`, `ContactManifold3d`, `RaycastHit3d`, `Physics3dOptions`, `Physics3dLimits`, `Physics3dErrorKind`, `Physics3dError`.
- **Simulation**: `World3d.New`, `AddBody`, `RemoveBody`, `GetBody`, `SetTransform`, `ApplyImpulse`, `ApplyForce`, `WakeBody`, `BodyCount`, `ManifoldCount`, `Step`.
- **Spatial Queries**: `World3d.Raycast`, `World3d.SweepSphere`, `World3d.OverlapAabb(queryAabb, var out)`.

## Performance Baselines

Measured with `lin bench --opt speed --samples 5 --time 300ms .` on `Lin 0.22.0-rc.1` (`aarch64-macos`) — **all 4 benchmarks achieve `0 B / 0 allocs`**:

| Benchmark | `0.1.2` Median | `0.1.3` Median | Speedup | B/op (`0.1.2 -> 0.1.3`) | allocs/op (`0.1.2 -> 0.1.3`) |
| :--- | ---: | ---: | ---: | ---: | ---: |
| `BenchBroadphaseBvh200Bodies` | 150.0 us | **45.8 us** | **3.28x** | 0 B -> **0 B** | 0 -> **0** |
| `BenchGjkEpaConvexPairs500` | 6.0 ms | **3.9 ms** | **1.54x** | 2.4 MB -> **0 B** | 3,000 -> **0** |
| `BenchWorldStepStack50Boxes` | 919.0 us | **606.7 us** | **1.51x** | 42.8 KB -> **0 B** | 744 -> **0** |
| `BenchRaycastWorld500Rays` | 583.0 us | **420.9 us** | **1.39x** | 0 B -> **0 B** | 0 -> **0** |

All steady-state simulation paths — dynamic BVH pair collection, GJK+EPA narrowphase (stack-allocated polytope with automatic heap fallback for oversized custom limits), 4-point Sutherland-Hodgman manifold clipping, SoA sequential impulse solver, and front-to-back BVH raycasting — run with **zero heap allocations**.

## Known Limitations

- Discrete collision detection (DCD) is used per `Step` (with `SweepSphere` available for continuous queries). Continuous collision detection (CCD / TOI) between fast dynamic rigid bodies is not yet built in; clamp velocities or sub-step for thin walls.
- Static concave triangle meshes (`TriMesh`) and joints (hinge, ball-socket, cone-twist) are planned for a future release.
- Very tall single-column stacks (20+ layers) may exhibit slight compression at `velocityIterations = 8`; increase iterations or reduce `dtSec` (e.g., `1.0 / 120.0`).
- `Collider3d` enum variants use Lin struct-variant syntax (`.Sphere{ radius }`, `.Box{ halfExtents }`, `.Capsule{ halfHeight; radius }`, `.ConvexHull{ vertices }`).

## License

Apache-2.0 — see [LICENSE](LICENSE).
