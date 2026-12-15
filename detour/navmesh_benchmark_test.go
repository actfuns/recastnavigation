package detour

import (
	"fmt"
	"testing"
)

// Benchmark grid navmesh configuration.
// 20x20 grid = 800 polygons, 441 vertices.
const (
	benchRows     = 20
	benchCols     = 20
	benchCellSize = 10.0
)

// benchSetup builds the benchmark navmesh and query once.
func benchSetup(b *testing.B) (*NavMesh, *NavMeshQuery, *QueryFilter, [3]float32) {
	b.Helper()
	m := buildTestGridNavmesh(b, benchRows, benchCols, benchCellSize)
	q := NewNavMeshQuery()
	if err := q.Init(m, 65535); err != nil {
		b.Fatalf("NavMeshQuery.Init: %v", err)
	}

	filter := &QueryFilter{IncludeFlags: 0xffff, ExcludeFlags: 0}
	for i := range filter.AreaCost {
		filter.AreaCost[i] = 1.0
	}
	halfExtents := [3]float32{benchCellSize, 2, benchCellSize}
	return m, q, filter, halfExtents
}

// benchRef finds the nearest poly ref, skipping benchmark on failure.
func benchRef(b *testing.B, q *NavMeshQuery, pos [3]float32, filter *QueryFilter, halfExtents [3]float32) PolyRef {
	b.Helper()
	ref, _, err := q.FindNearestPoly(pos, halfExtents, filter)
	if err != nil || ref == 0 {
		b.Skipf("no poly near (%.0f,%.0f,%.0f)", pos[0], pos[1], pos[2])
	}
	return ref
}

// benchPath pre-computes a reference path, skipping benchmark on failure.
func benchPath(b *testing.B, q *NavMeshQuery, startRef, endRef PolyRef, startPos, endPos [3]float32) ([]PolyRef, int) {
	b.Helper()
	path := make([]PolyRef, 4096)
	n, err := q.FindPath(startRef, endRef, startPos, endPos, filter, path)
	if err != nil || n == 0 {
		b.Skip("no path found")
	}
	return path, n
}

var (
	filter      *QueryFilter
	halfExtents [3]float32
	query       *NavMeshQuery
)

// ---------------------------------------------------------------------------
// FindPath: near, mid, far
// ---------------------------------------------------------------------------

func BenchmarkFindPath(b *testing.B) {
	_, q, f, he := benchSetup(b)
	filter = f
	halfExtents = he
	query = q

	type benchCase struct {
		name       string
		start, end [3]float32
	}
	cases := []benchCase{
		{"near_5cells", [3]float32{2, 0, 2}, [3]float32{42, 0, 2}},
		{"mid_10cells", [3]float32{2, 0, 2}, [3]float32{102, 0, 2}},
		{"far_19cells", [3]float32{2, 0, 2}, [3]float32{192, 0, 2}},
	}

	for _, c := range cases {
		startRef := benchRef(b, q, c.start, f, he)
		endRef := benchRef(b, q, c.end, f, he)

		b.Run(c.name, func(b *testing.B) {
			path := make([]PolyRef, 4096)
			b.ResetTimer()
			for i := 0; i < b.N; i++ {
				n, err := q.FindPath(startRef, endRef, c.start, c.end, f, path)
				if err != nil {
					b.Fatalf("FindPath: %v", err)
				}
				if n == 0 {
					b.Fatal("empty path")
				}
			}
		})
	}
}

// ---------------------------------------------------------------------------
// FindStraightPath on the long horizontal path
// ---------------------------------------------------------------------------

func BenchmarkFindStraightPath(b *testing.B) {
	_, q, f, he := benchSetup(b)
	filter = f

	start := [3]float32{2, 0, 2}
	end := [3]float32{192, 0, 2}

	startRef := benchRef(b, q, start, f, he)
	endRef := benchRef(b, q, end, f, he)
	path, pathCount := benchPath(b, q, startRef, endRef, start, end)

	straight := make([]float32, 256*3)
	flags := make([]uint8, 256)
	refs := make([]PolyRef, 256)

	b.ResetTimer()
	for i := 0; i < b.N; i++ {
		n, err := q.FindStraightPath(start, end, path, pathCount, straight, flags, refs, 256, 0)
		if err != nil {
			b.Fatalf("FindStraightPath: %v", err)
		}
		if n < 2 {
			b.Fatal("too short")
		}
	}
}

// ---------------------------------------------------------------------------
// Raycast: short, mid, long, diagonal
// ---------------------------------------------------------------------------

func BenchmarkRaycast(b *testing.B) {
	_, q, f, he := benchSetup(b)

	type rayCase struct {
		name       string
		start, end [3]float32
	}
	cases := []rayCase{
		{"short_5cells", [3]float32{2, 0, 2}, [3]float32{42, 0, 2}},
		{"mid_10cells", [3]float32{2, 0, 2}, [3]float32{102, 0, 2}},
		{"long_19cells", [3]float32{2, 0, 2}, [3]float32{192, 0, 2}},
	}

	for _, c := range cases {
		startRef := benchRef(b, q, c.start, f, he)

		b.Run(c.name, func(b *testing.B) {
			hit := &RaycastHit{}
			b.ResetTimer()
			for i := 0; i < b.N; i++ {
				err := q.Raycast(startRef, c.start, c.end, f, 0, 0, hit)
				if err != nil {
					b.Fatalf("Raycast: %v", err)
				}
			}
		})
	}
}

// ---------------------------------------------------------------------------
// FindPolysAroundCircle: increasing radii
// ---------------------------------------------------------------------------

func BenchmarkFindPolysAroundCircle(b *testing.B) {
	_, q, f, he := benchSetup(b)

	maxResult := 4096
	resultRef := make([]PolyRef, maxResult)
	resultParent := make([]PolyRef, maxResult)
	resultCost := make([]float32, maxResult)

	center := [3]float32{102, 0, 102}
	ref := benchRef(b, q, center, f, he)

	for _, radius := range []float32{50, 100, 150} {
		b.Run(fmt.Sprintf("r%.0f", radius), func(b *testing.B) {
			b.ResetTimer()
			for i := 0; i < b.N; i++ {
				n, err := q.FindPolysAroundCircle(ref, center, radius, f,
					resultRef, resultParent, resultCost, maxResult)
				if err != nil {
					b.Fatalf("FindPolysAroundCircle: %v", err)
				}
				_ = n
			}
		})
	}
}

// ---------------------------------------------------------------------------
// Navmesh build stress: 10×10, 50×50, 100×100 grids
// ---------------------------------------------------------------------------

func BenchmarkBuildNavmesh(b *testing.B) {
	for _, s := range []struct {
		name       string
		rows, cols int
	}{
		{"10x10_200polys", 10, 10},
		{"50x50_5000polys", 50, 50},
		{"100x100_20000polys", 100, 100},
	} {
		b.Run(s.name, func(b *testing.B) {
			for i := 0; i < b.N; i++ {
				data := buildGridNavmeshBytes(b, s.rows, s.cols, 10)
				m := &NavMesh{}
				err := m.InitSingleTile(data, 0)
				if err != nil {
					b.Fatalf("InitSingleTile: %v", err)
				}
				_ = m
			}
		})
	}
}

// ---------------------------------------------------------------------------
// Extended API benchmarks
// ---------------------------------------------------------------------------

func BenchmarkFindNearestPoly(b *testing.B) {
	_, q, f, he := benchSetup(b)
	cases := []struct {
		name string
		pos  [3]float32
	}{
		{"corner", [3]float32{2, 0, 2}},
		{"center", [3]float32{102, 0, 102}},
		{"far", [3]float32{192, 0, 192}},
		{"outside", [3]float32{-5, 0, 2}},
	}
	for _, c := range cases {
		b.Run(c.name, func(b *testing.B) {
			b.ResetTimer()
			for i := 0; i < b.N; i++ {
				ref, _, err := q.FindNearestPoly(c.pos, he, f)
				if err != nil {
					b.Fatalf("FindNearestPoly: %v", err)
				}
				_ = ref
			}
		})
	}
}

func BenchmarkClosestPointOnPoly(b *testing.B) {
	_, q, f, he := benchSetup(b)
	ref := benchRef(b, q, [3]float32{102, 0, 102}, f, he)
	cases := []struct {
		name string
		pos  [3]float32
	}{
		{"inside", [3]float32{102, 5, 102}},
		{"near_edge", [3]float32{101, 5, 100.5}},
		{"outside_poly", [3]float32{95, 5, 95}},
	}
	for _, c := range cases {
		b.Run(c.name, func(b *testing.B) {
			b.ResetTimer()
			for i := 0; i < b.N; i++ {
				_, _, err := q.ClosestPointOnPoly(ref, c.pos)
				if err != nil {
					b.Fatalf("ClosestPointOnPoly: %v", err)
				}
			}
		})
	}
}

func BenchmarkMoveAlongSurface(b *testing.B) {
	_, q, f, he := benchSetup(b)
	start := [3]float32{2, 0, 2}
	startRef := benchRef(b, q, start, f, he)
	cases := []struct {
		name string
		end  [3]float32
	}{
		{"short", [3]float32{22, 0, 2}},
		{"mid", [3]float32{102, 0, 2}},
		{"long", [3]float32{192, 0, 2}},
	}
	result := make([]float32, 16*3)
	visited := make([]PolyRef, 16)
	for _, c := range cases {
		b.Run(c.name, func(b *testing.B) {
			b.ResetTimer()
			for i := 0; i < b.N; i++ {
				n, err := q.MoveAlongSurface(startRef, start, c.end, f, result, visited, 16)
				if err != nil && err != ErrBufferTooSmall {
					b.Fatalf("MoveAlongSurface: %v", err)
				}
				if n == 0 {
					b.Fatal("MoveAlongSurface returned 0")
				}
			}
		})
	}
}

func BenchmarkFindLocalNeighbourhood(b *testing.B) {
	_, q, f, he := benchSetup(b)
	center := [3]float32{102, 0, 102}
	ref := benchRef(b, q, center, f, he)
	refs := make([]PolyRef, 4096)
	parents := make([]PolyRef, 4096)
	for _, radius := range []float32{10, 25, 50} {
		b.Run(fmt.Sprintf("r%.0f", radius), func(b *testing.B) {
			b.ResetTimer()
			for i := 0; i < b.N; i++ {
				n, err := q.FindLocalNeighbourhood(ref, center, radius, f, refs, parents, 4096)
				if err != nil {
					b.Fatalf("FindLocalNeighbourhood: %v", err)
				}
				if n == 0 {
					b.Fatal("empty neighbourhood")
				}
			}
		})
	}
}

func BenchmarkQueryPolygons(b *testing.B) {
	_, q, f, _ := benchSetup(b)
	cases := []struct {
		name string
		c, h [3]float32
	}{
		{"small", [3]float32{102, 0, 102}, [3]float32{10, 2, 10}},
		{"medium", [3]float32{102, 0, 102}, [3]float32{30, 2, 30}},
		{"corner", [3]float32{10, 0, 10}, [3]float32{20, 2, 20}},
	}
	polys := make([]PolyRef, 4096)
	for _, c := range cases {
		b.Run(c.name, func(b *testing.B) {
			b.ResetTimer()
			for i := 0; i < b.N; i++ {
				n, err := q.QueryPolygons(c.c, c.h, f, polys, 4096)
				if err != nil {
					b.Fatalf("QueryPolygons: %v", err)
				}
				if n == 0 {
					b.Fatal("no polygons")
				}
			}
		})
	}
}

func BenchmarkFindPolysAroundShape(b *testing.B) {
	_, q, f, he := benchSetup(b)
	center := [3]float32{102, 0, 102}
	ref := benchRef(b, q, center, f, he)
	shapes := []struct {
		name  string
		verts []float32
	}{
		{"square_r20", []float32{82, 0, 82, 122, 0, 82, 122, 0, 122, 82, 0, 122}},
		{"square_r40", []float32{62, 0, 62, 142, 0, 62, 142, 0, 142, 62, 0, 142}},
	}
	refs := make([]PolyRef, 4096)
	parents := make([]PolyRef, 4096)
	costs := make([]float32, 4096)
	for _, s := range shapes {
		b.Run(s.name, func(b *testing.B) {
			b.ResetTimer()
			for i := 0; i < b.N; i++ {
				n, err := q.FindPolysAroundShape(ref, s.verts, 4, f, refs, parents, costs, 4096)
				if err != nil {
					b.Fatalf("FindPolysAroundShape: %v", err)
				}
				if n == 0 {
					b.Fatal("empty result")
				}
			}
		})
	}
}

func BenchmarkFindPathSliced(b *testing.B) {
	_, q, f, he := benchSetup(b)
	start := [3]float32{2, 0, 2}
	end := [3]float32{192, 0, 2}
	startRef := benchRef(b, q, start, f, he)
	endRef := benchRef(b, q, end, f, he)
	path := make([]PolyRef, 256)
	b.Run("full", func(b *testing.B) {
		b.ResetTimer()
		for i := 0; i < b.N; i++ {
			if err := q.FindPathSliced(startRef, endRef, start, end, f, 0); err != nil && err != ErrInProgress {
				b.Fatalf("FindPathSliced: %v", err)
			}
			if err := q.UpdateSlicedPath(100); err != nil && err != ErrInProgress {
				b.Fatalf("UpdateSlicedPath: %v", err)
			}
			n, err := q.GetPathFromSlicedPath(path, 256)
			if err != nil && err != ErrInProgress {
				b.Fatalf("GetPathFromSlicedPath: %v", err)
			}
			if n == 0 {
				b.Fatal("empty sliced path")
			}
		}
	})
	b.Run("update_5", func(b *testing.B) {
		for i := 0; i < b.N; i++ {
			if err := q.FindPathSliced(startRef, endRef, start, end, f, 0); err != nil && err != ErrInProgress {
				b.Fatalf("FindPathSliced: %v", err)
			}
			if err := q.UpdateSlicedPath(5); err != nil && err != ErrInProgress {
				b.Fatalf("UpdateSlicedPath: %v", err)
			}
		}
	})
}

func BenchmarkGetPolyWallSegments(b *testing.B) {
	_, q, f, he := benchSetup(b)
	ref := benchRef(b, q, [3]float32{102, 0, 102}, f, he)
	segs := make([]NeighbourSeg, 32)
	b.ResetTimer()
	for i := 0; i < b.N; i++ {
		n, err := q.GetPolyWallSegments(ref, f, segs, 32)
		if err != nil {
			b.Fatalf("GetPolyWallSegments: %v", err)
		}
		if n == 0 {
			b.Fatal("no wall segments")
		}
	}
}
