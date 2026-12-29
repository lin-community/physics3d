# physics3d

[English](README.md) | 简体中文

纯 Lin（`[pure]`）、确定性 3D 刚体物理引擎，仅依赖 `lin-community/vecmath`。

## 特性

- **动态 SAH BVH 宽相**：扁平 Arena 树，支持表面积启发式（SAH）插入、AVL 旋转平衡、预测性胖 AABB 更新与字典序确定性 Pair 收集。
- **凸体窄相**：`Sphere-Sphere` / `Sphere-Box` / `Capsule-Sphere` 解析快路径、面向堆叠偏置的 SAT `Box-Box`，以及支持 `Sphere` / `Box` / `Capsule` / `ConvexHull` 的通用 **GJK + EPA**（含退化单纯形、八面体 EPA 初始化回退与紧凑的初始 EPA 容量）。
- **4 点接触流形与 Warm Starting**：`Box-Box` Sutherland-Hodgman 面裁剪、面积最大化 4 点缩减、确定性 `featureId` 编码与跨帧冲量热启动。
- **`@NoGC` SoA 顺序冲量求解器**：可复用 SoA 工作区 + `fixed` 原始指针紧循环、各向同性库仑摩擦圆锥钳制，以及不向静止堆叠注入弹性反弹能量的 Baumgarte 伪位置修正。
- **睡眠岛（Island Sleeping）**：扁平数组 Union-Find 接触岛（Static / Kinematic 不合并岛屿），支持级联唤醒传播。
- **只读空间查询**：采用栈分配遍历的 BVH 加速 `Raycast`、`SweepSphere`、`OverlapAabb`（零状态变异，`--race` 并发安全）。
- **分配前硬预算**：可配置 `Physics3dLimits` 预校验、结构化 `Physics3dError` 错误与全入口有限值保护。

## 安装

在 `lin.toml` 中添加依赖：

```toml
[dependencies]
"lin-community/physics3d" = "0.1.3"
```

要求 Lin `>=0.22.0`。

## 快速开始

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

## API 概览

- **类型**：`World3d`、`BodyId3d`、`Body3d`、`BodyType3d`、`Collider3d`（`.Sphere`、`.Box`、`.Capsule`、`.ConvexHull`）、`ContactPoint3d`、`ContactManifold3d`、`RaycastHit3d`、`Physics3dOptions`、`Physics3dLimits`、`Physics3dErrorKind`、`Physics3dError`。
- **仿真**：`World3d.New`、`AddBody`、`RemoveBody`、`GetBody`、`SetTransform`、`ApplyImpulse`、`ApplyForce`、`WakeBody`、`BodyCount`、`ManifoldCount`、`Step`。
- **空间查询**：`World3d.Raycast`、`World3d.SweepSphere`、`World3d.OverlapAabb(queryAabb, var out)`。

## 性能基准

在 `Lin 0.22.0-rc.1`（`aarch64-macos`，`--opt speed --samples 5 --time 300ms`）下实测 — **全部 4 项基准均达成 `0 B / 0 allocs`**：

| 基准函数 | `0.1.2` 中位数 | `0.1.3` 中位数 | 加速比 | B/op (`0.1.2 -> 0.1.3`) | allocs/op (`0.1.2 -> 0.1.3`) |
| :--- | ---: | ---: | ---: | ---: | ---: |
| `BenchBroadphaseBvh200Bodies` | 150.0 us | **45.8 us** | **3.28x** | 0 B -> **0 B** | 0 -> **0** |
| `BenchGjkEpaConvexPairs500` | 6.0 ms | **3.9 ms** | **1.54x** | 2.4 MB -> **0 B** | 3,000 -> **0** |
| `BenchWorldStepStack50Boxes` | 919.0 us | **606.7 us** | **1.51x** | 42.8 KB -> **0 B** | 744 -> **0** |
| `BenchRaycastWorld500Rays` | 583.0 us | **420.9 us** | **1.39x** | 0 B -> **0 B** | 0 -> **0** |

全部稳态仿真热路径——动态 BVH 宽相配对、栈上 GJK+EPA 窄相（超大自定义预算自动回退堆）、4 点 Sutherland-Hodgman 流形裁剪、SoA 顺序冲量求解器与由近及远 BVH 射线查询——均已实现**零堆分配**。

## Known Limitations（已知限制）

- 当前版本每次 `Step` 使用离散碰撞检测（DCD），连续查询可通过 `SweepSphere` 完成；刚体间自动连续碰撞检测（CCD / TOI）暂未内置，针对高速细长物体与薄壁建议限速或子步长（Sub-stepping）。
- 静态凹三角形网格（Concave TriMesh）窄相与关节约束（Hinge / BallSocket / ConeTwist）计划在后续版本支持。
- 超高单列堆叠（20 层以上）在 `velocityIterations = 8` 下可能发生轻微压缩沉降，可提高迭代次数或减小步长（如 `1.0 / 120.0`）。
- `Collider3d` 枚举变体采用 Lin 结构体变体语法（`.Sphere{ radius }`、`.Box{ halfExtents }`、`.Capsule{ halfHeight; radius }`、`.ConvexHull{ vertices }`）。

## 许可证

Apache-2.0 — 详见 [LICENSE](LICENSE)。
