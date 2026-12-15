**English** | [简体中文](README.zh-CN.md)

---

# Recast Navigation (Go Port)

A Go port of [recastnavigation/recastnavigation](https://github.com/recastnavigation/recastnavigation).

> Upstream project: an industry-standard library for **navmesh generation** and **pathfinding**, used by engines such as Unity, Unreal Engine, and Godot.

## Package Layout

| Go Package | Upstream C++ Directory | Purpose |
|------------|------------------------|---------|
| `recast` | `Recast/` | Navmesh generation (build navmesh from raw geometry) |
| `detour` | `Detour/` | Runtime pathfinding and navmesh queries (A*, raycast, polygon queries) |
| `detour_crowd` | `DetourCrowd/` | Multi-agent movement, local avoidance, and crowd simulation |
| `detour_tile_cache` | `DetourTileCache/` | Streaming navmesh tiles with dynamic obstacles |
| `debug_utils` | `DebugUtils/` | Debug visualization interfaces |

## Upstream Sync

- Upstream repository: https://github.com/recastnavigation/recastnavigation
- Current sync baseline: commit `9f4ce64` (`Fix crash on large-scale navmesh generation (#796)`)
- Branch: `main`

### Upstream Version Tracking

| Upstream Commit | Translation Status | Notes |
|-----------------|--------------------|-------|
| `9f4ce64` (main HEAD) | ✅ Synced | Matches current upstream code |
| v1.6.0 | ✅ Translated | Base version |

## Current Status

| Package | Status | Notes |
|---------|--------|-------|
| `recast` | ✅ Complete | Core navmesh generation, ported C++ unit tests, deterministic/stress tests, C++ parity checks |
| `detour` | ✅ Complete | Pathfinding and queries, serialization, **0 alloc** pathfinding, C++ parity and randomized stress tests |
| `detour_crowd` | ✅ Complete | Crowd movement and local avoidance, ported C++ tests, randomized obstacle-avoidance and scale stress tests |
| `detour_tile_cache` | ✅ Complete | Streaming tiles and dynamic obstacles, Go/C++ comparison and randomized obstacle tests |
| `debug_utils` | ✅ Mostly complete | Debug draw interfaces |

## Testing and Verification

```bash
go vet ./...
go test ./...
go test -race -count=1 ./...
```

Run C++ parity checks (golden values generated from upstream commit `9f4ce64`):

```bash
go test -run 'TestCppParityMatrix|TestCppRecastParityMatrix' ./detour/ ./recast/
```

Run stress and randomized tests:

```bash
go test -run '^TestStress' ./detour/ ./recast/ ./detour_crowd/ ./detour_tile_cache/
```

Run benchmarks:

```bash
go test -run=^$ -bench=. -benchtime=500ms -benchmem ./detour/
go test -run=^$ -bench=. -benchtime=500ms -benchmem ./recast/
go test -run=^$ -bench=. -benchtime=300ms -benchmem ./detour_crowd/
go test -run=^$ -bench=. -benchtime=300ms -benchmem ./detour_tile_cache/
```

## Performance Benchmarks

Environment: Intel Core i7-13700F, Go 1.25.8, C++ built with `g++ -O3 -DNDEBUG` from upstream commit `9f4ce64`. Absolute timings vary between runs; ratios are approximate.

### Pathfinding (`detour`, 20×20 grid, 800 polygons, 0 allocs)

| Benchmark | Go (ns/op) | C++ (ns/op) | Go / C++ | B/op | allocs/op |
|-----------|-----------:|------------:|---------:|-----:|----------:|
| **FindPath** (5 cells) | 509 | 423 | ~1.20× | 0 | 0 |
| **FindPath** (10 cells) | 1,065 | 920 | ~1.16× | 0 | 0 |
| **FindPath** (19 cells) | 1,969 | 1,741 | ~1.13× | 0 | 0 |
| **FindStraightPath** (19-cell path) | 671 | 588 | ~1.14× | 0 | 0 |
| **Raycast** (5 cells) | 143 | 139 | ~1.03× | 0 | 0 |
| **Raycast** (10 cells) | 355 | 318 | ~1.12× | 0 | 0 |
| **Raycast** (19 cells) | 638 | 568 | ~1.12× | 0 | 0 |
| **FindPolysAroundCircle** (r=50) | 9,994 | 8,480 | ~1.18× | 0 | 0 |
| **FindPolysAroundCircle** (r=100) | 38,511 | 31,385 | ~1.23× | 0 | 0 |
| **FindPolysAroundCircle** (r=150) | 44,452 | 37,788 | ~1.18× | 0 | 0 |
| **FindPathSliced/full** | 1,956 | — | — | 0 | 0 |
| **FindPathSliced/update_5** | 368 | — | — | 0 | 0 |

### Navmesh Build (`recast`, 60×60 grid)

| Benchmark | Go | C++ | Go / C++ | B/op | allocs/op |
|-----------|----|-----|---------:|-----:|----------:|
| **Full pipeline (flat)** | 1.175 ms | 0.668 ms | ~1.76× | 430,010 | 64 |
| **Full pipeline (hilly)** | 1.156 ms | 0.672 ms | ~1.72× | 430,010 | 64 |
| **Rasterize (hilly)** | 457 µs | — | — | 147,456 | 3 |

### Crowd (`detour_crowd`, Go only, 0 allocs/op)

| Benchmark | Time | B/op | allocs/op |
|-----------|-----:|-----:|----------:|
| **Crowd Update** (16 agents) | 106,763 ns/op | 8 | 0 |
| **Crowd Update** (64 agents) | 503,044 ns/op | 33 | 0 |
| **Obstacle Avoidance Grid** (empty) | 5,159 ns/op | 0 | 0 |
| **Obstacle Avoidance Grid** (6 obstacles) | 11,663 ns/op | 0 | 0 |
| **Obstacle Avoidance Adaptive** (empty) | 608 ns/op | 0 | 0 |
| **Obstacle Avoidance Adaptive** (6 obstacles) | 1,250 ns/op | 0 | 0 |

### Tile Cache (`detour_tile_cache`, 20×20 tile, add + remove obstacle)

| Benchmark | Time | B/op | allocs/op |
|-----------|-----:|-----:|----------:|
| **Update (20×20)** | 14,881 ns/op | 10,784 | 48 |
| **Cylinder obstacle** | 17,092 ns/op | 10,904 | 48 |
| **Box obstacle** | 16,281 ns/op | 10,688 | 48 |
| **Oriented box obstacle** | 10,719 ns/op | 8,458 | 42 |

## Example Programs

Standalone runnable examples are in [`examples/`](examples/):

| Example | Packages | Purpose |
|---------|----------|---------|
| [quickstart](examples/quickstart/main.go) | `recast` + `detour` | Full navmesh build pipeline + A* pathfinding |
| [crowd](examples/crowd/main.go) | `detour_crowd` + `detour` | Multi-agent crowd movement simulation |
| [tilecache](examples/tilecache/main.go) | `detour_tile_cache` + `detour` | Dynamic obstacle add/remove and tile rebuild |

Run directly:

```bash
go run ./examples/quickstart/
go run ./examples/crowd/
go run ./examples/tilecache/
```

### Installation

```bash
go get github.com/actfuns/recastnavigation
```

### Complete Example

The example below builds a Detour navmesh directly without the Recast pipeline and runs A* pathfinding. See [examples/quickstart/main.go](examples/quickstart/main.go) for a full example that includes the Recast build pipeline.

```go
package main

import (
	"fmt"

	"github.com/actfuns/recastnavigation/detour"
)

func main() {
	// Build a 10×10 grid navmesh directly.
	const gridSize = 10
	const stride = gridSize + 1

	verts := make([]uint16, 0, stride*stride*3)
	for z := 0; z <= gridSize; z++ {
		for x := 0; x <= gridSize; x++ {
			verts = append(verts, uint16(x), 0, uint16(z))
		}
	}

	polys := make([]uint16, 0, gridSize*gridSize*12)
	flags := make([]uint16, 0, gridSize*gridSize)
	areas := make([]uint8, 0, gridSize*gridSize)
	const boundaryMask uint16 = 0x800f

	for z := 0; z < gridSize; z++ {
		for x := 0; x < gridSize; x++ {
			idx := z*stride + x
			polys = append(polys,
				uint16(idx), uint16(idx+1), uint16(idx+gridSize+2),
				uint16(idx), uint16(idx+gridSize+2), uint16(idx+gridSize+1),
			)
			if z > 0 {
				polys = append(polys, uint16((z-1)*gridSize+x))
			} else {
				polys = append(polys, boundaryMask)
			}
			if x < gridSize-1 {
				polys = append(polys, uint16(z*gridSize+x+1))
			} else {
				polys = append(polys, boundaryMask)
			}
			polys = append(polys, boundaryMask, boundaryMask)
			if z < gridSize-1 {
				polys = append(polys, uint16((z+1)*gridSize+x))
			} else {
				polys = append(polys, boundaryMask)
			}
			if x > 0 {
				polys = append(polys, uint16(z*gridSize+x-1))
			} else {
				polys = append(polys, boundaryMask)
			}
			flags = append(flags, 0xffff)
			areas = append(areas, 63)
		}
	}

	params := &detour.NavMeshCreateParams{
		Verts:          verts,
		VertCount:      stride * stride,
		Polys:          polys,
		PolyAreas:      areas,
		PolyFlags:      flags,
		PolyCount:      gridSize * gridSize,
		Nvp:            6,
		WalkableHeight: 2.0,
		WalkableRadius: 0.6,
		WalkableClimb:  1.0,
		Cs:             1.0,
		Ch:             0.2,
		BuildBvTree:    false,
		Bmin:           [3]float32{0, 0, 0},
		Bmax:           [3]float32{gridSize, 1, gridSize},
	}

	data, _, ok := detour.CreateNavMeshData(params)
	if !ok || data == nil {
		panic("CreateNavMeshData failed")
	}

	nav := &detour.NavMesh{}
	if err := nav.Init(&detour.NavMeshParams{
		Orig:       [3]float32{0, 0, 0},
		TileWidth:  gridSize,
		TileHeight: gridSize,
		MaxTiles:   2,
		MaxPolys:   4096,
	}); err != nil {
		panic(fmt.Sprintf("NavMesh.Init: %v", err))
	}
	if _, err := nav.AddTile(data, 0, 0); err != nil {
		panic(fmt.Sprintf("AddTile: %v", err))
	}

	query := detour.NewNavMeshQuery()
	if err := query.Init(nav, 4096); err != nil {
		panic(fmt.Sprintf("NavMeshQuery.Init: %v", err))
	}

	filter := &detour.QueryFilter{}
	filter.IncludeFlags = 0xffff
	for i := range filter.AreaCost {
		filter.AreaCost[i] = 1.0
	}

	halfExtents := [3]float32{2, 4, 2}
	startRef, startPt, _ := query.FindNearestPoly([3]float32{1, 0, 1}, halfExtents, filter)
	endRef, endPt, _ := query.FindNearestPoly([3]float32{9, 0, 9}, halfExtents, filter)

	path := make([]detour.PolyRef, 4096)
	npath, _ := query.FindPath(startRef, endRef, startPt, endPt, filter, path)
	path = path[:npath]

	straightPath := make([]float32, 4096*3)
	straightFlags := make([]uint8, 4096)
	straightRefs := make([]detour.PolyRef, 4096)
	nstraight, _ := query.FindStraightPath(startPt, endPt, path, npath,
		straightPath, straightFlags, straightRefs, 4096, 0)

	fmt.Printf("Found path with %d waypoints\n", nstraight)
	for i := 0; i < nstraight; i++ {
		fmt.Printf("  %d: (%.2f, %.2f, %.2f)\n",
			i, straightPath[i*3], straightPath[i*3+1], straightPath[i*3+2])
	}
}
```

## Differences from Upstream C++

- Uses Go's `[3]float32` fixed arrays instead of C++ `float*` / `float[3]` to avoid slice bounds issues.
- Uses multiple return values (`result, err`) instead of output parameters plus status codes; hot-path internal functions use pointer parameters to reduce copies (e.g. `getPortalPoints`).
- Uses manual binary serialization (`encoding/binary`) instead of `memcpy` struct serialization to maintain binary compatibility.
- Uses Go garbage collection instead of manual C++ memory pool management where applicable.
- Replaces C++ virtual callback interfaces with Go interfaces.
- Uses Go helper functions (including generic `Swap`) for common operations.
- Algorithm behavior matches C++ (core functions are verified with C++ parity tests and golden values from upstream commit `9f4ce64`).

## License

Same as upstream — Zlib License.
