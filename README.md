# physics3d

English | [简体中文](README.zh-CN.md)

Pure-Lin (`[pure]`), deterministic 3D rigid-body physics engine depending only on `lin-community/vecmath`.

## Features

- **Dynamic SAH BVH Broadphase**: Flat-Arena tree with Surface Area Heuristic insertion, AVL balancing, predictive fat AABBs, and lexicographically sorted deterministic pair collection.
- **Convex Narrowphase**: Analytic fast paths (`Sphere-Sphere`, `Sphere-Box`, `Capsule-Sphere`), face-biased SAT `Box-Box`, and general **GJK + EPA** supporting `Sphere`, `Box`, `Capsule`, and `ConvexHull` with degenerate simplex and octahedron EPA fallbacks and tight initial EPA capacities.
- **4-Point Contact Manifolds & Warm Starting**: Sutherland-Hodgman face clipping for `Box-Box`, area-maximizing 4-point reduction, deterministic `featureId` encoding, and persistent impulse warm starting.
- **`@NoGC` SoA Sequential Impulse Solver**: Reusable Structure-of-Arrays workspace with `fixed` raw-pointer loops, isotropic Coulomb friction cone clamping, and Baumgarte pseudo-position correction (no restitution energy injection on resting stacks).
- **Analytic CCD / TOI Solvers (`0.2.0`)**: Zero-allocation exact swept-sphere TOI (`SweepSpherePlane`, `SweepSphereSphere`, exact face/edge/corner `SweepSphereAabb`), exact rotated `RayObb`, BVH-accelerated read-only `SweepSphereWorld` / `World3d.SweepSphereCcd`, and anti-tunneling `World3d.AdvanceSphereBodyCcd`.
- **Articulated Constraints & Deterministic PGS Solver (`0.2.0`)**: `DistanceJoint` (fixed rod or bounded range with compliance/damping), 3-DOF `BallSocketJoint` (exact 3×3 effective-mass coupling), 5-DOF `HingeJoint` (anchor + 2-DOF axis alignment + angle limits + motor drive + `HingeCurrentAngle`), `JointSet` (zero-allocation steady-state scratch), `SolveJoints`, and lag-free `World3d.StepWithJoints`.
- **Island Sleeping**: Flat-array Union-Find contact islands (static/kinematic bodies never merge islands) with cascading wake propagation.
- **Read-Only Spatial Queries**: BVH-accelerated `Raycast`, `SweepSphere`, `SweepSphereCcd`, and `OverlapAabb` using stack-allocated BVH query traversal (concurrently safe under `--race`).
- **Pre-Alloc Safety Budgets**: Configurable `Physics3dLimits` validated before allocating or iterating, structured `Physics3dError` diagnostics, and finite-value guards across every entry point.

## Installation

Add `physics3d` to your `lin.toml`:

```toml
[dependencies]
"lin-community/physics3d" = "0.2.0"
```

Requires Lin `>=0.22.0`.

## Quick Start

```lin
import physics3d
import vecmath

fun Example() -> Unit ! physics3d.Physics3dError {
	var opts = physics3d.Physics3dOptions.Default()
	var world = try physics3d.World3d.New(opts)

	let anchor = try world.AddBody(physics3d.Body3d.Static(
		.Sphere{ radius: 0.1 },
		vecmath.Vec3.New(0.0, 5.0, 0.0)
	))
	let bob = try world.AddBody(physics3d.Body3d.Dynamic(
		.Sphere{ radius: 0.25 },
		vecmath.Vec3.New(2.0, 5.0, 0.0),
		1.0
	))

	var joints = physics3d.JointSet.New()
	_ = joints.AddDistance(physics3d.DistanceJoint.Fixed(
		anchor,
		bob,
		vecmath.Vec3.Zero(),
		vecmath.Vec3.Zero(),
		2.0
	))
	let cfg = physics3d.JointSolverConfig.Default()

	var step = 0
	for step < 60 {
		try world.StepWithJoints(var joints, 1.0 / 60.0, cfg)
		step += 1
	}

	let ccd = physics3d.SweepSphereAabb(
		vecmath.Vec3.New(-5.0, 0.0, 0.0),
		0.5,
		vecmath.Vec3.New(20.0, 0.0, 0.0),
		vecmath.Vec3.New(-0.02, -5.0, -5.0),
		vecmath.Vec3.New(0.02, 5.0, 5.0)
	)
	_ = ccd
	.Ok(.())
}
```

## API Overview

- **Core Types**: `World3d`, `BodyId3d`, `Body3d`, `BodyType3d`, `Collider3d` (`.Sphere`, `.Box`, `.Capsule`, `.ConvexHull`), `ContactPoint3d`, `ContactManifold3d`, `RaycastHit3d`, `Physics3dOptions`, `Physics3dLimits`, `Physics3dErrorKind`, `Physics3dError`.
- **Simulation**: `World3d.New`, `AddBody`, `RemoveBody`, `GetBody`, `SetTransform`, `ApplyImpulse`, `ApplyForce`, `WakeBody`, `BodyCount`, `ManifoldCount`, `Step`, `StepWithJoints`.
- **Spatial Queries**: `World3d.Raycast`, `World3d.SweepSphere`, `World3d.OverlapAabb(queryAabb, var out)`.
- **CCD / TOI (`0.2.0`)**: `CcdHit`, `SweepSpherePlane`, `SweepSphereAabb`, `SweepSphereSphere`, `RayObb`, `SweepSphereWorld`, `World3d.SweepSphereCcd`, `World3d.AdvanceSphereBodyCcd`.
- **Articulated Joints (`0.2.0`)**: `DistanceJoint` (`Fixed`, `Range`), `BallSocketJoint` (`New`), `HingeJoint` (`New`), `JointSolverConfig` (`Default`), `JointSet` (`New`, `AddDistance`, `AddBallSocket`, `AddHinge`, `Clear`, `Count`), `SolveJoints`, `HingeCurrentAngle`.

## Performance Baselines

Measured with `lin bench --opt speed --time 100ms --samples 3 --compare pre_opt .` on `Lin 0.22.0` (`aarch64-macos`) — **all 7 benchmarks achieve `0 B / 0 allocs`**:

| Benchmark | `0.2.0` Median | B/op | allocs/op | Notes |
| :--- | ---: | ---: | ---: | :--- |
| `BenchCcdSweepSphereAabb` | **96.7 us** | **0 B** | **0** | 256 exact swept-sphere vs AABB TOI queries |
| `BenchCcdRayObb` | **38.5 us** | **0 B** | **0** | 256 rotated ray-OBB slab intersections |
| `BenchJointsPgsChain16` | **45.9 us** | **0 B** | **0** | 16-link ball-socket chain × 12 PGS iterations |
| `BenchBroadphaseBvh200Bodies` | **45.8 us** | **0 B** | **0** | 200 dynamic bodies BVH update + pair collection |
| `BenchGjkEpaConvexPairs500` | **3.5 ms** | **0 B** | **0** | 500 rotated Box-Capsule / Box-Hull GJK+EPA pairs |
| `BenchWorldStepStack50Boxes` | **730.6 us** | **0 B** | **0** | 50 stacked dynamic boxes full simulation step |
| `BenchRaycastWorld500Rays` | **503.5 us** | **0 B** | **0** | 500 BVH raycasts over 200 bodies |

All steady-state simulation, CCD, joint solver, and spatial-query hot paths run with **zero heap allocations**.

## Known Limitations

- `World3d.Step` uses discrete collision detection (DCD) by default; call `World3d.AdvanceSphereBodyCcd` / `World3d.SweepSphereCcd` for high-speed projectiles against thin walls.
- Static concave triangle meshes (`TriMesh`) and cone-twist / slider joints are planned for a future release.
- Very tall single-column stacks (20+ layers) may exhibit slight compression at `velocityIterations = 8`; increase iterations or reduce `dtSec` (e.g., `1.0 / 120.0`).
- `Collider3d` enum variants use Lin struct-variant syntax (`.Sphere{ radius }`, `.Box{ halfExtents }`, `.Capsule{ halfHeight; radius }`, `.ConvexHull{ vertices }`).

## License

Apache-2.0 — see [LICENSE](LICENSE).
