# physics3d

[English](README.md) | 简体中文

纯 Lin（`[pure]`）、确定性 3D 刚体物理引擎，仅依赖 `lin-community/vecmath`。

## 特性

- **动态 SAH BVH 宽相**：扁平 Arena 树，支持表面积启发式（SAH）插入、AVL 旋转平衡、预测性胖 AABB 更新与字典序确定性 Pair 收集。
- **凸体窄相**：`Sphere-Sphere` / `Sphere-Box` / `Capsule-Sphere` 解析快路径、面向堆叠偏置的 SAT `Box-Box`，以及支持 `Sphere` / `Box` / `Capsule` / `ConvexHull` 的通用 **GJK + EPA**（含退化单纯形、八面体 EPA 初始化回退与紧凑的初始 EPA 容量）。
- **4 点接触流形与 Warm Starting**：`Box-Box` Sutherland-Hodgman 面裁剪、面积最大化 4 点缩减、确定性 `featureId` 编码与跨帧冲量热启动。
- **`@NoGC` SoA 顺序冲量求解器**：可复用 SoA 工作区 + `fixed` 原始指针紧循环、各向同性库仑摩擦圆锥钳制，以及不向静止堆叠注入弹性反弹能量的 Baumgarte 伪位置修正。
- **解析 CCD / TOI 连续碰撞检测（`0.2.0`）**：零堆分配精确扫掠球 TOI 求解（`SweepSpherePlane`、`SweepSphereSphere`、含面/边/角精确细分与死区处理的 `SweepSphereAabb`）、旋转 `RayObb`、BVH 加速只读 `SweepSphereWorld` / `World3d.SweepSphereCcd`，以及防高速穿透的 `World3d.AdvanceSphereBodyCcd`。
- **关节约束与确定性 PGS 求解器（`0.2.0`）**：`DistanceJoint`（定长刚性杆 / 区间限距，支持柔度与阻尼）、3-DOF `BallSocketJoint`（精确 3×3 有效质量矩阵）、5-DOF `HingeJoint`（3-DOF 锚点 + 2-DOF 轴向对齐 + 角度限位 + 电机驱动 + `HingeCurrentAngle`）、稳态零分配 `JointSet`、`SolveJoints` 与无单帧滞后的 `World3d.StepWithJoints`。
- **睡眠岛（Island Sleeping）**：扁平数组 Union-Find 接触岛（Static / Kinematic 不合并岛屿），支持级联唤醒传播。
- **只读空间查询**：采用栈分配遍历的 BVH 加速 `Raycast`、`SweepSphere`、`SweepSphereCcd`、`OverlapAabb`（零状态变异，`--race` 并发安全）。
- **分配前硬预算**：可配置 `Physics3dLimits` 预校验、结构化 `Physics3dError` 错误与全入口有限值保护。

## 安装

在 `lin.toml` 中添加依赖：

```toml
[dependencies]
"lin-community/physics3d" = "0.2.0"
```

要求 Lin `>=0.22.0`。

## 快速开始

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

## API 概览

- **核心类型**：`World3d`、`BodyId3d`、`Body3d`、`BodyType3d`、`Collider3d`（`.Sphere`、`.Box`、`.Capsule`、`.ConvexHull`）、`ContactPoint3d`、`ContactManifold3d`、`RaycastHit3d`、`Physics3dOptions`、`Physics3dLimits`、`Physics3dErrorKind`、`Physics3dError`。
- **仿真**：`World3d.New`、`AddBody`、`RemoveBody`、`GetBody`、`SetTransform`、`ApplyImpulse`、`ApplyForce`、`WakeBody`、`BodyCount`、`ManifoldCount`、`Step`、`StepWithJoints`。
- **空间查询**：`World3d.Raycast`、`World3d.SweepSphere`、`World3d.OverlapAabb(queryAabb, var out)`。
- **CCD / TOI（`0.2.0`）**：`CcdHit`、`SweepSpherePlane`、`SweepSphereAabb`、`SweepSphereSphere`、`RayObb`、`SweepSphereWorld`、`World3d.SweepSphereCcd`、`World3d.AdvanceSphereBodyCcd`。
- **关节约束（`0.2.0`）**：`DistanceJoint`（`Fixed`、`Range`）、`BallSocketJoint`（`New`）、`HingeJoint`（`New`）、`JointSolverConfig`（`Default`）、`JointSet`（`New`、`AddDistance`、`AddBallSocket`、`AddHinge`、`Clear`、`Count`）、`SolveJoints`、`HingeCurrentAngle`。

## 性能基准

在 `Lin 0.22.0`（`aarch64-macos`，`lin bench --opt speed --time 100ms --samples 3 --compare pre_opt .`）下实测 — **全部 7 项基准均达成 `0 B / 0 allocs`**：

| 基准函数 | `0.2.0` 中位数 | B/op | allocs/op | 说明 |
| :--- | ---: | ---: | ---: | :--- |
| `BenchCcdSweepSphereAabb` | **96.7 us** | **0 B** | **0** | 256 次精确扫掠球-AABB TOI 求解 |
| `BenchCcdRayObb` | **38.5 us** | **0 B** | **0** | 256 次旋转 OBB 射线求交 |
| `BenchJointsPgsChain16` | **45.9 us** | **0 B** | **0** | 16 节球窝关节链 × 12 轮 PGS 迭代 |
| `BenchBroadphaseBvh200Bodies` | **45.8 us** | **0 B** | **0** | 200 个动态刚体 BVH 更新与配对 |
| `BenchGjkEpaConvexPairs500` | **3.5 ms** | **0 B** | **0** | 500 对旋转凸体 GJK+EPA 窄相 |
| `BenchWorldStepStack50Boxes` | **730.6 us** | **0 B** | **0** | 50 个堆叠动态盒完整单步仿真 |
| `BenchRaycastWorld500Rays` | **503.5 us** | **0 B** | **0** | 200 刚体场景 500 条 BVH 射线查询 |

全部稳态仿真、CCD 扫掠、关节 PGS 求解与空间查询热路径均已实现**零堆分配**。

## Known Limitations（已知限制）

- `World3d.Step` 默认使用离散碰撞检测（DCD）；针对高速弹丸与薄壁，请使用 `World3d.AdvanceSphereBodyCcd` / `World3d.SweepSphereCcd`。
- 静态凹三角形网格（Concave TriMesh）与锥扭/滑块关节计划在后续版本支持。
- 超高单列堆叠（20 层以上）在 `velocityIterations = 8` 下可能发生轻微压缩沉降，可提高迭代次数或减小步长（如 `1.0 / 120.0`）。
- `Collider3d` 枚举变体采用 Lin 结构体变体语法（`.Sphere{ radius }`、`.Box{ halfExtents }`、`.Capsule{ halfHeight; radius }`、`.ConvexHull{ vertices }`）。

## 许可证

Apache-2.0 — 详见 [LICENSE](LICENSE)。
