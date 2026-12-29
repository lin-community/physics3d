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
"lin-community/physics3d" = "0.1.2"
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

## Performance Baselines（性能基准）

历史基线，实测环境：`lin bench 0.21.3`（`aarch64-macos`，`samples=5`，`warmup=50ms`，`time=200ms`），早于栈分配 BVH 查询遍历与紧凑 EPA 初始容量优化：

| 基准函数 | Median | 波动 | Allocs/op |
| :--- | :---: | :---: | :---: |
| `BenchBroadphaseBvh200Bodies` | `347.0 us` | `±8.8%` | `0 B / 0` |
| `BenchGjkEpaConvexPairs500` | `12.5 ms` | `±1.6%` | `3.0 MB / 6993` |
| `BenchWorldStepStack50Boxes` | `1.8 ms` | `±1.0%` | `40.0 KB / 730` |
| `BenchRaycastWorld500Rays` | `2.3 ms` | `±0.8%` | `41.6 KB / 1332` |

`BenchBroadphaseBvh200Bodies` 已达成 `0 B / 0` 零分配并落在参考目标内。只读 BVH 查询遍历已改用栈分配状态；EPA 多面体缓冲池化（实现窄相零分配）将作为后续 v0.2 优化目标。

## Known Limitations（已知限制）

- 当前版本每次 `Step` 使用离散碰撞检测（DCD），连续查询可通过 `SweepSphere` 完成；刚体间自动连续碰撞检测（CCD / TOI）暂未内置，针对高速细长物体与薄壁建议限速或子步长（Sub-stepping）。
- 静态凹三角形网格（Concave TriMesh）窄相与关节约束（Hinge / BallSocket / ConeTwist）计划在后续版本支持。
- 超高单列堆叠（20 层以上）在 `velocityIterations = 8` 下可能发生轻微压缩沉降，可提高迭代次数或减小步长（如 `1.0 / 120.0`）。
- `Collider3d` 枚举变体采用 Lin 结构体变体语法（`.Sphere{ radius }`、`.Box{ halfExtents }`、`.Capsule{ halfHeight; radius }`、`.ConvexHull{ vertices }`）。

## 许可证

Apache-2.0 — 详见 [LICENSE](LICENSE)。
