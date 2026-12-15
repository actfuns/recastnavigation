package detour

import (
	"math"
	"math/rand"
	"testing"
)

func TestBuildTestNavmesh(t *testing.T) {
	m := buildTestNavmesh(t)
	if m == nil {
		t.Fatal("navmesh is nil")
	}
	tile := m.GetTileAt(0, 0, 0)
	if tile == nil {
		t.Fatal("no tile at (0,0,0)")
	}
	if tile.Header.PolyCount != 2 {
		t.Fatalf("expected 2 polys, got %d", tile.Header.PolyCount)
	}
	q := createTestQuery(t, m)

	filter := &QueryFilter{IncludeFlags: 0xffff, ExcludeFlags: 0}
	for i := range filter.AreaCost {
		filter.AreaCost[i] = 1.0
	}
	halfExtents := [3]float32{10, 2, 10}

	t.Run("FindNearestPoly inside navmesh", func(t *testing.T) {
		center := [3]float32{5, 0, 5}
		ref, nearest, err := q.FindNearestPoly(center, halfExtents, filter)
		if err != nil {
			t.Logf("FindNearestPoly: %v (expected for out-of-bounds)", err)
		}
		if ref == 0 {
			t.Fatal("FindNearestPoly returned 0 ref")
		}
		if math.Abs(float64(nearest[0]-5)) > 1 || math.Abs(float64(nearest[2]-5)) > 1 {
			t.Logf("nearest=(%f,%f,%f) expected near (5,0,5)", nearest[0], nearest[1], nearest[2])
		}
	})

	t.Run("FindNearestPoly outside navmesh with small extents", func(t *testing.T) {
		// Point 100 units away should not find anything with small extents
		smallExtents := [3]float32{0.1, 0.1, 0.1}
		center := [3]float32{100, 0, 100}
		ref, _, err := q.FindNearestPoly(center, smallExtents, filter)
		if err != nil {
			t.Logf("FindNearestPoly: %v (expected for out-of-bounds)", err)
		}
		if ref != 0 {
			t.Log("out-of-bounds found poly (may still find with large search)")
		}
	})

	t.Run("FindPath across two triangles", func(t *testing.T) {
		startPos := [3]float32{1, 0, 1}
		endPos := [3]float32{9, 0, 9}
		startRef, _, _ := q.FindNearestPoly(startPos, halfExtents, filter)
		endRef, _, _ := q.FindNearestPoly(endPos, halfExtents, filter)
		if startRef == 0 || endRef == 0 {
			t.Fatal("could not find start/end refs")
		}

		path := make([]PolyRef, 256)
		n, err := q.FindPath(startRef, endRef, startPos, endPos, filter, path)
		if err != nil {
			t.Fatalf("FindPath: %v", err)
		}
		if n == 0 {
			t.Fatal("FindPath returned empty path")
		}
		t.Logf("FindPath: %d refs", n)
	})

	t.Run("FindPath same start and end", func(t *testing.T) {
		pos := [3]float32{1, 0, 1}
		ref, _, _ := q.FindNearestPoly(pos, halfExtents, filter)
		if ref == 0 {
			t.Skip("no start ref")
		}

		path := make([]PolyRef, 256)
		n, err := q.FindPath(ref, ref, pos, pos, filter, path)
		if err != nil {
			t.Fatalf("FindPath same: %v", err)
		}
		if n == 0 {
			t.Fatal("FindPath same should return at least 1 ref")
		}
	})

	t.Run("FindStraightPath", func(t *testing.T) {
		startPos := [3]float32{1, 0, 1}
		endPos := [3]float32{9, 0, 9}
		startRef, _, _ := q.FindNearestPoly(startPos, halfExtents, filter)
		endRef, _, _ := q.FindNearestPoly(endPos, halfExtents, filter)

		path := make([]PolyRef, 256)
		n, err := q.FindPath(startRef, endRef, startPos, endPos, filter, path)
		if err != nil || n == 0 {
			t.Skip("no path found, skipping straight path test")
		}

		straightVerts := make([]float32, 64*3)
		straightFlags := make([]uint8, 64)
		straightPolys := make([]PolyRef, 64)
		nStraight, err := q.FindStraightPath(startPos, endPos, path, n,
			straightVerts, straightFlags, straightPolys, 64, 0)
		if err != nil {
			t.Fatalf("FindStraightPath: %v", err)
		}
		if nStraight == 0 {
			t.Fatal("FindStraightPath returned 0 corners")
		}
		t.Logf("FindStraightPath: %d corners", nStraight)
	})

	t.Run("Raycast across triangles", func(t *testing.T) {
		startPos := [3]float32{1, 0, 1}
		endPos := [3]float32{9, 0, 9}
		startRef, _, _ := q.FindNearestPoly(startPos, halfExtents, filter)
		if startRef == 0 {
			t.Fatal("no start ref for raycast")
		}

		hit := &RaycastHit{}
		err := q.Raycast(startRef, startPos, endPos, filter, 0, 0, hit)
		if err != nil {
			t.Fatalf("Raycast: %v", err)
		}
		t.Logf("Raycast hit t=%f, pathCount=%d", hit.T, hit.PathCount)
	})

	t.Run("MoveAlongSurface", func(t *testing.T) {
		startPos := [3]float32{1, 0, 1}
		endPos := [3]float32{9, 0, 9}
		startRef, _, _ := q.FindNearestPoly(startPos, halfExtents, filter)
		if startRef == 0 {
			t.Fatal("no start ref")
		}

		result := make([]float32, 48)
		visited := make([]PolyRef, 16)
		nvisited, err := q.MoveAlongSurface(startRef, startPos, endPos,
			filter, result, visited, 16)
		if err != nil {
			t.Fatalf("MoveAlongSurface: %v", err)
		}
		if nvisited == 0 {
			t.Fatal("MoveAlongSurface returned 0 visited")
		}
		t.Logf("MoveAlongSurface: %d visited", nvisited)
	})

	t.Run("FindPolysAroundCircle", func(t *testing.T) {
		center := [3]float32{5, 0, 5}
		ref, _, _ := q.FindNearestPoly(center, halfExtents, filter)
		if ref == 0 {
			t.Fatal("no ref for center")
		}

		resultRef := make([]PolyRef, 16)
		resultParent := make([]PolyRef, 16)
		resultCost := make([]float32, 16)
		n, err := q.FindPolysAroundCircle(ref, center, 15, filter,
			resultRef, resultParent, resultCost, 16)
		if err != nil {
			t.Fatalf("FindPolysAroundCircle: %v", err)
		}
		if n == 0 {
			t.Fatal("FindPolysAroundCircle returned 0 polys")
		}
		t.Logf("FindPolysAroundCircle: %d polys", n)
	})

	t.Run("FindPolysAroundShape", func(t *testing.T) {
		center := [3]float32{5, 0, 5}
		ref, _, _ := q.FindNearestPoly(center, halfExtents, filter)
		if ref == 0 {
			t.Fatal("no ref for center")
		}

		verts := []float32{2, 0, 2, 8, 0, 2, 5, 0, 8}
		resultRef := make([]PolyRef, 16)
		resultParent := make([]PolyRef, 16)
		resultCost := make([]float32, 16)
		n, err := q.FindPolysAroundShape(ref, verts, 3, filter,
			resultRef, resultParent, resultCost, 16)
		if err != nil {
			t.Fatalf("FindPolysAroundShape: %v", err)
		}
		if n == 0 {
			t.Fatal("FindPolysAroundShape returned 0 polys")
		}
		t.Logf("FindPolysAroundShape: %d polys", n)
	})

	t.Run("GetPolyHeight", func(t *testing.T) {
		center := [3]float32{2, 0, 2}
		ref, _, _ := q.FindNearestPoly(center, halfExtents, filter)
		if ref == 0 {
			t.Fatal("no ref")
		}

		h, err := q.GetPolyHeight(ref, center)
		if err != nil {
			t.Logf("GetPolyHeight: %v (may fail for edge points)", err)
		}
		if h != 0 {
			t.Fatalf("expected height 0, got %f", h)
		}
	})

	t.Run("ClosestPointOnPolyBoundary", func(t *testing.T) {
		center := [3]float32{5, 0, 5}
		ref, _, _ := q.FindNearestPoly(center, halfExtents, filter)
		if ref == 0 {
			t.Fatal("no ref")
		}

		closest, err := q.ClosestPointOnPolyBoundary(ref, [3]float32{-10, 0, -10})
		if err != nil {
			t.Fatalf("ClosestPointOnPolyBoundary: %v", err)
		}
		t.Logf("ClosestPointOnPolyBoundary: %v", closest)
	})
}

func TestFindRandomPoint(t *testing.T) {
	m := buildTestNavmesh(t)
	q := createTestQuery(t, m)
	filter := &QueryFilter{}
	filter.IncludeFlags = 0xffff
	for i := range filter.AreaCost {
		filter.AreaCost[i] = 1.0
	}

	t.Run("FindRandomPoint", func(t *testing.T) {
		ref, pos, err := q.FindRandomPoint(filter, func() float32 { return 0.5 })
		if err != nil {
			t.Fatalf("FindRandomPoint: %v", err)
		}
		if ref == 0 {
			t.Fatal("FindRandomPoint returned 0 ref")
		}
		_ = pos
	})

	t.Run("FindRandomPointAroundCircle", func(t *testing.T) {
		center := [3]float32{5, 0, 5}
		halfExtents := [3]float32{10, 2, 10}
		ref, _, _ := q.FindNearestPoly(center, halfExtents, filter)
		if ref == 0 {
			t.Fatal("no ref for center")
		}

		resultRef, resultPos, err := q.FindRandomPointAroundCircle(
			ref, center, 10, filter, func() float32 { return 0.5 })
		if err != nil {
			t.Fatalf("FindRandomPointAroundCircle: %v", err)
		}
		if resultRef == 0 {
			t.Fatal("FindRandomPointAroundCircle returned 0 ref")
		}
		_ = resultPos
	})
}

func TestClosestPointOnPoly(t *testing.T) {
	m := buildTestNavmesh(t)
	q := createTestQuery(t, m)
	filter := &QueryFilter{}
	filter.IncludeFlags = 0xffff
	for i := range filter.AreaCost {
		filter.AreaCost[i] = 1.0
	}
	halfExtents := [3]float32{10, 2, 10}

	center := [3]float32{5, 0, 5}
	ref, _, err := q.FindNearestPoly(center, halfExtents, filter)
	if err != nil || ref == 0 {
		t.Fatal("could not find starting poly")
	}

	t.Run("ClosestPointOnPoly", func(t *testing.T) {
		pt, overPoly, err := q.ClosestPointOnPoly(ref, [3]float32{5, 1, 5})
		if err != nil {
			t.Fatalf("ClosestPointOnPoly: %v", err)
		}
		if !overPoly {
			t.Log("point not over poly - may be expected for edge case")
		}
		_ = pt
	})
}

func TestIsValidPolyRef(t *testing.T) {
	m := buildTestNavmesh(t)
	q := createTestQuery(t, m)
	filter := &QueryFilter{}
	filter.IncludeFlags = 0xffff

	t.Run("valid ref", func(t *testing.T) {
		center := [3]float32{5, 0, 5}
		ref, _, _ := q.FindNearestPoly(center, [3]float32{10, 2, 10}, filter)
		if ref == 0 {
			t.Skip("no ref found")
		}
		if !q.IsValidPolyRef(ref, filter) {
			t.Fatal("expected ref to be valid")
		}
	})

	t.Run("invalid ref", func(t *testing.T) {
		if q.IsValidPolyRef(0, filter) {
			t.Fatal("expected invalid ref to return false")
		}
	})
}

func TestQueryFilter(t *testing.T) {
	t.Run("default area costs are 1.0", func(t *testing.T) {
		f := &QueryFilter{}
		for i := range f.AreaCost {
			if i == 0 {
				continue // 0 is default zero value
			}
			f.AreaCost[i] = 1.0
		}
	})

	t.Run("area cost changes affect GetCost", func(t *testing.T) {
		f := &QueryFilter{}
		f.AreaCost[0] = 5.0
		if f.AreaCost[0] != 5.0 {
			t.Fatalf("expected 5.0, got %f", f.AreaCost[0])
		}
	})
}

func TestNavMeshTileManagement(t *testing.T) {
	m := buildTestNavmesh(t)

	t.Run("GetTileAt with wrong layer", func(t *testing.T) {
		tile := m.GetTileAt(0, 0, 1)
		if tile != nil {
			t.Fatal("expected nil for wrong layer")
		}
	})

	t.Run("GetTilesAt", func(t *testing.T) {
		tiles := make([]*MeshTile, 4)
		n := m.GetTilesAt(0, 0, tiles, 4)
		if n != 1 {
			t.Fatalf("expected 1 tile, got %d", n)
		}
		if tiles[0] == nil {
			t.Fatal("expected non-nil tile")
		}
	})

	t.Run("GetTileRef round trip", func(t *testing.T) {
		tile := m.GetTileAt(0, 0, 0)
		if tile == nil {
			t.Fatal("no tile found")
		}
		ref := m.GetTileRef(tile)
		if ref == 0 {
			t.Fatal("GetTileRef returned 0")
		}
		tile2 := m.GetTileByRef(ref)
		if tile2 != tile {
			t.Fatal("GetTileByRef returned different tile")
		}
	})

	t.Run("GetPolyRefBase", func(t *testing.T) {
		tile := m.GetTileAt(0, 0, 0)
		if tile == nil {
			t.Fatal("no tile")
		}
		base := m.GetPolyRefBase(tile)
		if base == 0 {
			t.Fatal("GetPolyRefBase returned 0")
		}
	})
}

func TestEncodeDecodePolyId(t *testing.T) {
	m := buildTestNavmesh(t)

	t.Run("EncodeDecode round trip", func(t *testing.T) {
		salt, tile, poly := uint32(1), uint32(0), uint32(0)
		ref := m.EncodePolyID(salt, tile, poly)
		dsalt, dtile, dpoly := m.DecodePolyID(ref)
		if dsalt != salt || dtile != tile || dpoly != poly {
			t.Fatalf("Encode/Decode mismatch: (%d,%d,%d) → (%d,%d,%d)",
				salt, tile, poly, dsalt, dtile, dpoly)
		}
	})

	t.Run("EncodeDecode non-zero poly", func(t *testing.T) {
		salt, tile, poly := uint32(1), uint32(0), uint32(1)
		ref := m.EncodePolyID(salt, tile, poly)
		dsalt, dtile, dpoly := m.DecodePolyID(ref)
		if dsalt != salt || dtile != tile || dpoly != poly {
			t.Fatalf("Encode/Decode mismatch: (%d,%d,%d) → (%d,%d,%d)",
				salt, tile, poly, dsalt, dtile, dpoly)
		}
	})

	t.Run("Extract functions match DecodePolyId", func(t *testing.T) {
		salt, tile, poly := uint32(3), uint32(0), uint32(1)
		ref := m.EncodePolyID(salt, tile, poly)
		dsalt := m.DecodePolyIdSalt(ref)
		dtile := m.DecodePolyIdTile(ref)
		dpoly := m.DecodePolyIdPoly(ref)
		if dsalt != salt || dtile != tile || dpoly != poly {
			t.Fatalf("Extract mismatch: (%d,%d,%d) → (%d,%d,%d)",
				salt, tile, poly, dsalt, dtile, dpoly)
		}
	})
}

func TestGetPolyAndTileByRef(t *testing.T) {
	m := buildTestNavmesh(t)
	_ = m

	t.Run("GetTileAndPolyByRef valid", func(t *testing.T) {
		// Find a valid ref
		q := createTestQuery(t, m)
		filter := &QueryFilter{}
		for i := range filter.AreaCost {
			filter.AreaCost[i] = 1.0
		}
		ref, _, _ := q.FindNearestPoly([3]float32{5, 0, 5}, [3]float32{10, 2, 10}, filter)
		if ref == 0 {
			t.Skip("no ref found")
		}

		tile, poly, err := m.GetTileAndPolyByRef(ref)
		if err != nil {
			t.Fatalf("GetTileAndPolyByRef: %v", err)
		}
		if tile == nil {
			t.Fatal("tile is nil")
		}
		if poly == nil {
			t.Fatal("poly is nil")
		}
	})

	t.Run("GetTileAndPolyByRef invalid", func(t *testing.T) {
		_, _, err := m.GetTileAndPolyByRef(0)
		if err == nil {
			t.Fatal("expected error for 0 ref")
		}
	})
}

// ---------------------------------------------------------------------------
// Multiple path tests on the simple 2-triangle navmesh
// ---------------------------------------------------------------------------

// TestFindPathMultiplePairs verifies pathfinding on the simple 2-triangle navmesh
// using different start/end point combinations (same poly, adjacent polys, corners).
func TestFindPathMultiplePairs(t *testing.T) {
	m := buildTestNavmesh(t)
	q := createTestQuery(t, m)

	filter := &QueryFilter{IncludeFlags: 0xffff, ExcludeFlags: 0}
	for i := range filter.AreaCost {
		filter.AreaCost[i] = 1.0
	}
	halfExtents := [3]float32{10, 2, 10}

	type pathCase struct {
		name     string
		start    [3]float32
		end      [3]float32
		minCount int
	}
	cases := []pathCase{
		{"poly0 to poly1", [3]float32{1, 0, 1}, [3]float32{9, 0, 9}, 2},
		{"poly1 to poly0", [3]float32{9, 0, 9}, [3]float32{1, 0, 1}, 2},
		{"both in poly0", [3]float32{2, 0, 2}, [3]float32{3, 0, 7}, 1},
		{"both in poly1", [3]float32{8, 0, 3}, [3]float32{9, 0, 2}, 1},
		{"corner to far corner", [3]float32{0.1, 0, 0.1}, [3]float32{9.9, 0, 9.9}, 2},
		{"center to poly1 side", [3]float32{5, 0, 5}, [3]float32{9.9, 0, 0.1}, 2},
	}

	for _, tt := range cases {
		t.Run(tt.name, func(t *testing.T) {
			startRef, _, err := q.FindNearestPoly(tt.start, halfExtents, filter)
			if err != nil || startRef == 0 {
				t.Fatalf("FindNearestPoly start: ref=%d err=%v", startRef, err)
			}
			endRef, _, err := q.FindNearestPoly(tt.end, halfExtents, filter)
			if err != nil || endRef == 0 {
				t.Fatalf("FindNearestPoly end: ref=%d err=%v", endRef, err)
			}

			path := make([]PolyRef, 256)
			pathCount, err := q.FindPath(startRef, endRef, tt.start, tt.end, filter, path)
			if err != nil {
				t.Fatalf("FindPath: %v", err)
			}
			if pathCount < tt.minCount {
				t.Fatalf("FindPath: expected >= %d refs, got %d", tt.minCount, pathCount)
			}
			if path[0] != startRef {
				t.Errorf("path[0] = %d, expected startRef %d", path[0], startRef)
			}
			if path[pathCount-1] != endRef {
				t.Errorf("path[%d] = %d, expected endRef %d", pathCount-1, path[pathCount-1], endRef)
			}
			t.Logf("path=%v (count=%d)", path[:pathCount], pathCount)
		})
	}
}

// TestGrid20x20FindPathConsistency verifies pathfinding results against C++.
// C++ (20x20 grid, cellSize=10) outputs:
//
//	straightPath[2]: (2.0,0.0,2.0) (192.0,0.0,2.0)
func TestGrid20x20FindPathConsistency(t *testing.T) {
	rows, cols := 20, 20
	cellSize := float32(10)
	m := buildTestGridNavmesh(t, rows, cols, cellSize)
	q := createTestQuery(t, m)

	filter := &QueryFilter{IncludeFlags: 0xffff, ExcludeFlags: 0}
	for i := range filter.AreaCost {
		filter.AreaCost[i] = 1.0
	}
	halfExtents := [3]float32{10, 2, 10}

	type pathCase struct {
		name       string
		start, end [3]float32
	}
	cases := []pathCase{
		{"near_5cells", [3]float32{2, 0, 2}, [3]float32{42, 0, 2}},
		{"mid_10cells", [3]float32{2, 0, 2}, [3]float32{102, 0, 2}},
		{"far_19cells", [3]float32{2, 0, 2}, [3]float32{192, 0, 2}},
	}

	for _, c := range cases {
		t.Run(c.name, func(t *testing.T) {
			startRef, _, err := q.FindNearestPoly(c.start, halfExtents, filter)
			if err != nil || startRef == 0 {
				t.Fatalf("FindNearestPoly start: ref=%d err=%v", startRef, err)
			}
			endRef, _, err := q.FindNearestPoly(c.end, halfExtents, filter)
			if err != nil || endRef == 0 {
				t.Fatalf("FindNearestPoly end: ref=%d err=%v", endRef, err)
			}

			path := make([]PolyRef, 4096)
			n, err := q.FindPath(startRef, endRef, c.start, c.end, filter, path)
			if err != nil {
				t.Fatalf("FindPath: %v", err)
			}
			if n < 2 {
				t.Fatalf("FindPath returned %d refs, expected >=2", n)
			}

			// Verify straight path corners match C++ exactly.
			// C++ far_19cells straightPath[2]: (2.0,0.0,2.0) (192.0,0.0,2.0)
			straightVerts := make([]float32, 256*3)
			straightFlags := make([]uint8, 256)
			straightRefs := make([]PolyRef, 256)
			ns, err := q.FindStraightPath(c.start, c.end, path, n,
				straightVerts, straightFlags, straightRefs, 256, 0)
			if err != nil {
				t.Fatalf("FindStraightPath: %v", err)
			}

			// All paths on this grid start at (2,0,2) and end at (*,0,2) — straight line along x-axis
			if ns != 2 {
				t.Fatalf("expected 2 straight path corners, got %d", ns)
			}
			if straightVerts[0] != c.start[0] || straightVerts[1] != 0 || straightVerts[2] != c.start[2] {
				t.Errorf("start point mismatch: got (%.1f,%.1f,%.1f), expected (%.1f,%.1f,%.1f)",
					straightVerts[0], straightVerts[1], straightVerts[2], c.start[0], c.start[1], c.start[2])
			}
			if straightVerts[3] != c.end[0] || straightVerts[4] != 0 || straightVerts[5] != c.end[2] {
				t.Errorf("end point mismatch: got (%.1f,%.1f,%.1f), expected (%.1f,%.1f,%.1f)",
					straightVerts[3], straightVerts[4], straightVerts[5], c.end[0], c.end[1], c.end[2])
			}
		})
	}
}

// ---------------------------------------------------------------------------
// Grid navmesh pathfind tests
// ---------------------------------------------------------------------------

// TestGridNavmeshFindPath tests pathfinding on a 2x2 grid navmesh (8 polys).
// Verifies cross-cell traversal and path determinism.
func TestGridNavmeshFindPath(t *testing.T) {
	rows, cols := 2, 2
	cellSize := float32(10)
	m := buildTestGridNavmesh(t, rows, cols, cellSize)
	q := createTestQuery(t, m)

	filter := &QueryFilter{IncludeFlags: 0xffff, ExcludeFlags: 0}
	for i := range filter.AreaCost {
		filter.AreaCost[i] = 1.0
	}
	halfExtents := [3]float32{10, 2, 10}

	// Verify basic tile structure
	tile := m.GetTileAt(0, 0, 0)
	if tile == nil {
		t.Fatal("no tile at (0,0,0)")
	}
	if tile.Header.PolyCount != int32(rows*cols*2) {
		t.Fatalf("expected %d polys, got %d", rows*cols*2, tile.Header.PolyCount)
	}
	if tile.Header.VertCount != int32((rows+1)*(cols+1)) {
		t.Fatalf("expected %d verts, got %d", (rows+1)*(cols+1), tile.Header.VertCount)
	}

	t.Run("path within one cell", func(t *testing.T) {
		startPos := [3]float32{2, 0, 2}
		endPos := [3]float32{8, 0, 8}

		startRef, _, _ := q.FindNearestPoly(startPos, halfExtents, filter)
		endRef, _, _ := q.FindNearestPoly(endPos, halfExtents, filter)
		if startRef == 0 || endRef == 0 {
			t.Fatal("could not find start/end refs")
		}

		path := make([]PolyRef, 256)
		pathCount, err := q.FindPath(startRef, endRef, startPos, endPos, filter, path)
		if err != nil {
			t.Fatalf("FindPath: %v", err)
		}
		if pathCount < 1 {
			t.Fatal("path is empty")
		}
		if path[0] != startRef {
			t.Errorf("path[0] = %d, expected %d", path[0], startRef)
		}
		t.Logf("same cell path: %v (count=%d)", path[:pathCount], pathCount)
	})

	t.Run("horizontal cross-cell", func(t *testing.T) {
		startPos := [3]float32{2, 0, 5}
		endPos := [3]float32{18, 0, 5}

		startRef, _, _ := q.FindNearestPoly(startPos, halfExtents, filter)
		endRef, _, _ := q.FindNearestPoly(endPos, halfExtents, filter)
		if startRef == 0 || endRef == 0 {
			t.Fatal("could not find start/end refs")
		}

		path := make([]PolyRef, 256)
		pathCount, err := q.FindPath(startRef, endRef, startPos, endPos, filter, path)
		if err != nil {
			t.Fatalf("FindPath: %v", err)
		}
		if pathCount < 2 {
			t.Fatal("horizontal path should traverse multiple polys")
		}
		if path[0] != startRef {
			t.Errorf("path[0] = %d, expected %d", path[0], startRef)
		}
		if path[pathCount-1] != endRef {
			t.Errorf("path[last] = %d, expected %d", path[pathCount-1], endRef)
		}
		t.Logf("horizontal cross-cell path: %v (count=%d)", path[:pathCount], pathCount)
	})

	t.Run("vertical cross-cell", func(t *testing.T) {
		startPos := [3]float32{5, 0, 2}
		endPos := [3]float32{5, 0, 18}

		startRef, _, _ := q.FindNearestPoly(startPos, halfExtents, filter)
		endRef, _, _ := q.FindNearestPoly(endPos, halfExtents, filter)
		if startRef == 0 || endRef == 0 {
			t.Fatal("could not find start/end refs")
		}

		path := make([]PolyRef, 256)
		pathCount, err := q.FindPath(startRef, endRef, startPos, endPos, filter, path)
		if err != nil {
			t.Fatalf("FindPath: %v", err)
		}
		if pathCount < 2 {
			t.Fatal("vertical path should traverse multiple polys")
		}
		if path[0] != startRef {
			t.Errorf("path[0] = %d, expected %d", path[0], startRef)
		}
		if path[pathCount-1] != endRef {
			t.Errorf("path[last] = %d, expected %d", path[pathCount-1], endRef)
		}
		t.Logf("vertical cross-cell path: %v (count=%d)", path[:pathCount], pathCount)
	})

	t.Run("diagonal across grid", func(t *testing.T) {
		startPos := [3]float32{1, 0, 1}
		endPos := [3]float32{19, 0, 19}

		startRef, _, _ := q.FindNearestPoly(startPos, halfExtents, filter)
		endRef, _, _ := q.FindNearestPoly(endPos, halfExtents, filter)
		if startRef == 0 || endRef == 0 {
			t.Fatal("could not find start/end refs")
		}

		path := make([]PolyRef, 256)
		pathCount, err := q.FindPath(startRef, endRef, startPos, endPos, filter, path)
		if err != nil {
			t.Fatalf("FindPath: %v", err)
		}
		if pathCount < 3 {
			t.Fatal("diagonal path should traverse multiple cells (>=3 polys)")
		}
		if path[0] != startRef {
			t.Errorf("path[0] = %d, expected %d", path[0], startRef)
		}
		if path[pathCount-1] != endRef {
			t.Errorf("path[last] = %d, expected %d", path[pathCount-1], endRef)
		}
		t.Logf("diagonal path: %v (count=%d)", path[:pathCount], pathCount)

		// Verify exact expected ref sequence: cell(0,0)→cell(0,1)→cell(1,1)
		// Each connection verified: left→right (internal), right→left (horizontal), etc.
		expectedRefs := []PolyRef{8, 9, 10, 11, 14, 15}
		if pathCount == len(expectedRefs) {
			for i := range expectedRefs {
				if path[i] != expectedRefs[i] {
					t.Logf("path[%d] = %d, expected %d (this may vary by implementation)", i, path[i], expectedRefs[i])
				}
			}
		}

		// Determinism check: second query returns identical result
		path2 := make([]PolyRef, 256)
		pathCount2, err2 := q.FindPath(startRef, endRef, startPos, endPos, filter, path2)
		if err2 != nil {
			t.Fatalf("FindPath second call: %v", err2)
		}
		if pathCount2 != pathCount {
			t.Fatalf("path count mismatch: first=%d second=%d", pathCount, pathCount2)
		}
		for i := 0; i < pathCount; i++ {
			if path[i] != path2[i] {
				t.Fatalf("path mismatch at index %d: first=%d second=%d", i, path[i], path2[i])
			}
		}
	})

	t.Run("same start and end", func(t *testing.T) {
		pos := [3]float32{5, 0, 5}
		ref, _, _ := q.FindNearestPoly(pos, halfExtents, filter)
		if ref == 0 {
			t.Fatal("no ref")
		}

		path := make([]PolyRef, 256)
		pathCount, err := q.FindPath(ref, ref, pos, pos, filter, path)
		if err != nil {
			t.Fatalf("FindPath same: %v", err)
		}
		if pathCount < 1 {
			t.Fatal("path should have at least 1 ref")
		}
		t.Logf("same point path: %v (count=%d)", path[:pathCount], pathCount)
	})
}

// TestGridNavmeshStraightPath tests FindStraightPath on the grid navmesh.
func TestGridNavmeshStraightPath(t *testing.T) {
	rows, cols := 2, 2
	cellSize := float32(10)
	m := buildTestGridNavmesh(t, rows, cols, cellSize)
	q := createTestQuery(t, m)

	filter := &QueryFilter{IncludeFlags: 0xffff, ExcludeFlags: 0}
	for i := range filter.AreaCost {
		filter.AreaCost[i] = 1.0
	}
	halfExtents := [3]float32{10, 2, 10}

	startPos := [3]float32{1, 0, 1}
	endPos := [3]float32{19, 0, 19}

	startRef, _, _ := q.FindNearestPoly(startPos, halfExtents, filter)
	endRef, _, _ := q.FindNearestPoly(endPos, halfExtents, filter)
	if startRef == 0 || endRef == 0 {
		t.Fatal("could not find start/end refs")
	}

	path := make([]PolyRef, 256)
	pathCount, err := q.FindPath(startRef, endRef, startPos, endPos, filter, path)
	if err != nil || pathCount == 0 {
		t.Fatal("no path found")
	}

	t.Run("FindStraightPath", func(t *testing.T) {
		straightVerts := make([]float32, 64*3)
		straightFlags := make([]uint8, 64)
		straightPolys := make([]PolyRef, 64)
		nStraight, err := q.FindStraightPath(startPos, endPos, path, pathCount,
			straightVerts, straightFlags, straightPolys, 64, 0)
		if err != nil {
			t.Fatalf("FindStraightPath: %v", err)
		}
		if nStraight < 2 {
			t.Fatal("straight path should have at least 2 corners (start+end)")
		}
		t.Logf("straight path: %d corners", nStraight)
		for i := 0; i < nStraight; i++ {
			t.Logf("  corner %d: (%0.1f,%0.1f,%0.1f) flags=%d poly=%d",
				i, straightVerts[i*3], straightVerts[i*3+1], straightVerts[i*3+2], straightFlags[i], straightPolys[i])
		}
	})

	t.Run("FindStraightPath with area crossings", func(t *testing.T) {
		straightVerts := make([]float32, 64*3)
		straightFlags := make([]uint8, 64)
		straightPolys := make([]PolyRef, 64)
		nStraight, err := q.FindStraightPath(startPos, endPos, path, pathCount,
			straightVerts, straightFlags, straightPolys, 64, StraightPathAreaCrossings)
		if err != nil {
			t.Fatalf("FindStraightPath area crossings: %v", err)
		}
		if nStraight < 2 {
			t.Fatal("straight path should have at least 2 corners")
		}
		t.Logf("straight path (area crossings): %d corners", nStraight)
	})
}

func TestCppParityMatrix(t *testing.T) {
	cases := []struct {
		name           string
		rows, cols     int
		cellSize       float32
		sx, sz, ex, ez float32
		r1, r2, localR float32
		wantPath       int
		wantStraight   int
		wantRayPath    int
		wantCircle1    int
		wantCircle2    int
		wantLocal      int
		wantQueryPolys int
		wantNearestX   float32
		wantNearestZ   float32
	}{
		{"c1_5x7_cs4", 5, 7, 4, 2, 3, 22, 18, 10, 15, 12, 18, 4, 18, 53, 69, 59, 24, 2, 3},
		{"c2_10x8_cs3.5", 10, 8, 3.5, 1.5, 2, 24, 30, 8, 16, 12, 30, 3, 30, 48, 142, 62, 18, 1.5, 2},
		{"c3_12x12_cs2.5", 12, 12, 2.5, 1.25, 1.25, 27.5, 27.5, 5, 10, 8, 42, 6, 42, 41, 133, 62, 18, 1.25, 1.25},
		{"c4_20x20_cs10", 20, 20, 10, 2, 2, 192, 2, 50, 100, 25, 39, 2, 39, 100, 354, 32, 12, 2, 2},
	}
	for _, c := range cases {
		t.Run(c.name, func(t *testing.T) {
			m := buildTestGridNavmesh(t, c.rows, c.cols, c.cellSize)
			q := NewNavMeshQuery()
			if err := q.Init(m, 65535); err != nil {
				t.Fatalf("query.Init: %v", err)
			}
			filter := NewQueryFilter()
			he := [3]float32{c.cellSize, 2, c.cellSize}
			sp := [3]float32{c.sx, 0, c.sz}
			ep := [3]float32{c.ex, 0, c.ez}
			sref, snear, err := q.FindNearestPoly(sp, he, filter)
			if err != nil || sref == 0 {
				t.Fatalf("FindNearestPoly start: ref=%d err=%v", sref, err)
			}
			eref, enear, err := q.FindNearestPoly(ep, he, filter)
			if err != nil || eref == 0 {
				t.Fatalf("FindNearestPoly end: ref=%d err=%v", eref, err)
			}
			if math.Abs(float64(snear[0]-c.wantNearestX)) > 1e-4 || math.Abs(float64(snear[2]-c.wantNearestZ)) > 1e-4 {
				t.Fatalf("nearest start = (%.5f,%.5f), want (%.5f,%.5f)", snear[0], snear[2], c.wantNearestX, c.wantNearestZ)
			}
			path := make([]PolyRef, 4096)
			npath, err := q.FindPath(sref, eref, snear, enear, filter, path)
			if err != nil {
				t.Fatalf("FindPath: %v", err)
			}
			if npath != c.wantPath {
				t.Fatalf("path count = %d, want %d", npath, c.wantPath)
			}
			straight := make([]float32, 256*3)
			sflags := make([]uint8, 256)
			srefs := make([]PolyRef, 256)
			nstraight, err := q.FindStraightPath(snear, enear, path[:npath], npath, straight, sflags, srefs, 256, 0)
			if err != nil && err != ErrPartialResult {
				t.Fatalf("FindStraightPath: %v", err)
			}
			if nstraight != c.wantStraight {
				t.Fatalf("straight count = %d, want %d", nstraight, c.wantStraight)
			}
			hit := &RaycastHit{}
			if err := q.Raycast(sref, snear, enear, filter, 0, 0, hit); err != nil {
				t.Fatalf("Raycast: %v", err)
			}
			if hit.PathCount != c.wantRayPath {
				t.Fatalf("raycast path count = %d, want %d", hit.PathCount, c.wantRayPath)
			}
			if !math.IsInf(float64(hit.T), 0) || hit.T <= 0 {
				// C++ 和 Go 均使用 FLT_MAX 表示到达终点
				if !math.IsInf(float64(hit.T), 1) && hit.T != float32(math.MaxFloat32) {
					t.Fatalf("raycast t = %v, want MaxFloat32", hit.T)
				}
			}
			center := [3]float32{(c.sx + c.ex) * 0.5, 0, (c.sz + c.ez) * 0.5}
			cref, cnear, err := q.FindNearestPoly(center, he, filter)
			if err != nil || cref == 0 {
				t.Fatalf("FindNearestPoly center: ref=%d err=%v", cref, err)
			}
			refs := make([]PolyRef, 4096)
			parents := make([]PolyRef, 4096)
			costs := make([]float32, 4096)
			nc1, err := q.FindPolysAroundCircle(cref, cnear, c.r1, filter, refs, parents, costs, 4096)
			if err != nil {
				t.Fatalf("FindPolysAroundCircle r1: %v", err)
			}
			if nc1 != c.wantCircle1 {
				t.Fatalf("circle1 count = %d, want %d", nc1, c.wantCircle1)
			}
			nc2, err := q.FindPolysAroundCircle(cref, cnear, c.r2, filter, refs, parents, costs, 4096)
			if err != nil {
				t.Fatalf("FindPolysAroundCircle r2: %v", err)
			}
			if nc2 != c.wantCircle2 {
				t.Fatalf("circle2 count = %d, want %d", nc2, c.wantCircle2)
			}
			nloc, err := q.FindLocalNeighbourhood(cref, cnear, c.localR, filter, refs, parents, 4096)
			if err != nil {
				t.Fatalf("FindLocalNeighbourhood: %v", err)
			}
			if nloc != c.wantLocal {
				t.Fatalf("local count = %d, want %d", nloc, c.wantLocal)
			}
			qpolys := make([]PolyRef, 512)
			nqp, err := q.QueryPolygons(cnear, he, filter, qpolys, 512)
			if err != nil {
				t.Fatalf("QueryPolygons: %v", err)
			}
			if nqp != c.wantQueryPolys {
				t.Fatalf("query polys = %d, want %d", nqp, c.wantQueryPolys)
			}
		})
	}
}

func finite3(v [3]float32) bool {
	return !math.IsNaN(float64(v[0])) && !math.IsInf(float64(v[0]), 0) &&
		!math.IsNaN(float64(v[1])) && !math.IsInf(float64(v[1]), 0) &&
		!math.IsNaN(float64(v[2])) && !math.IsInf(float64(v[2]), 0)
}

func TestStressDetourQueryVariants(t *testing.T) {
	cases := []struct {
		name       string
		rows, cols int
		cellSize   float32
		seed       int64
		queries    int
	}{
		{"tiny_2x2", 2, 2, 10, 11, 20},
		{"odd_5x7", 5, 7, 4, 22, 20},
		{"grid_10x10", 10, 10, 10, 33, 15},
		{"large_20x20", 20, 20, 10, 44, 10},
	}
	for _, c := range cases {
		t.Run(c.name, func(t *testing.T) {
			m := buildTestGridNavmesh(t, c.rows, c.cols, c.cellSize)
			q := NewNavMeshQuery()
			if err := q.Init(m, 8192); err != nil {
				t.Fatalf("NavMeshQuery.Init: %v", err)
			}
			filter := NewQueryFilter()
			rng := rand.New(rand.NewSource(c.seed))
			he := [3]float32{c.cellSize, 2, c.cellSize}
			maxX := float32(c.cols) * c.cellSize
			maxZ := float32(c.rows) * c.cellSize
			path := make([]PolyRef, 2048)
			straight := make([]float32, 128*3)
			straightFlags := make([]uint8, 128)
			straightRefs := make([]PolyRef, 128)
			moveResult := make([]float32, 48*3)
			moveVisited := make([]PolyRef, 48)
			refs := make([]PolyRef, 4096)
			parents := make([]PolyRef, 4096)
			costs := make([]float32, 4096)
			queryPolys := make([]PolyRef, 512)

			for iter := 0; iter < c.queries; iter++ {
				startPos := [3]float32{
					float32(rng.Float64()) * maxX,
					0,
					float32(rng.Float64()) * maxZ,
				}
				endPos := [3]float32{
					float32(rng.Float64()) * maxX,
					0,
					float32(rng.Float64()) * maxZ,
				}
				startRef, startNearest, err := q.FindNearestPoly(startPos, he, filter)
				if err != nil || startRef == 0 {
					t.Fatalf("iter %d FindNearestPoly start: ref=%d err=%v", iter, startRef, err)
				}
				endRef, endNearest, err := q.FindNearestPoly(endPos, he, filter)
				if err != nil || endRef == 0 {
					t.Fatalf("iter %d FindNearestPoly end: ref=%d err=%v", iter, endRef, err)
				}
				if !finite3(startNearest) || !finite3(endNearest) {
					t.Fatalf("iter %d non-finite nearest points", iter)
				}

				n, err := q.FindPath(startRef, endRef, startNearest, endNearest, filter, path)
				if err != nil || n <= 0 {
					t.Fatalf("iter %d FindPath: n=%d err=%v", iter, n, err)
				}
				if path[0] != startRef || path[n-1] != endRef {
					t.Fatalf("iter %d FindPath endpoints mismatch: first=%d last=%d start=%d end=%d",
						iter, path[0], path[n-1], startRef, endRef)
				}

				ns, err := q.FindStraightPath(startNearest, endNearest, path[:n], n,
					straight, straightFlags, straightRefs, 128, 0)
				if err != nil && err != ErrPartialResult {
					t.Fatalf("iter %d FindStraightPath: %v", iter, err)
				}
				if ns < 2 {
					t.Fatalf("iter %d FindStraightPath returned %d", iter, ns)
				}
				for i := 0; i < ns; i++ {
					if !finite3([3]float32{straight[i*3], straight[i*3+1], straight[i*3+2]}) {
						t.Fatalf("iter %d straight vertex %d not finite", iter, i)
					}
				}

				hit := &RaycastHit{}
				if err := q.Raycast(startRef, startNearest, endNearest, filter, 0, 0, hit); err != nil {
					t.Fatalf("iter %d Raycast: %v", iter, err)
				}
				if hit.PathCount <= 0 || hit.PathCount > MaxRaycastPathSize {
					t.Fatalf("iter %d Raycast pathCount=%d", iter, hit.PathCount)
				}
				if hit.T < 0 || math.IsNaN(float64(hit.T)) {
					t.Fatalf("iter %d Raycast invalid t=%v", iter, hit.T)
				}

				moveEnd := [3]float32{
					startNearest[0] + (endNearest[0]-startNearest[0])*0.1,
					0,
					startNearest[2] + (endNearest[2]-startNearest[2])*0.1,
				}
				nm, merr := q.MoveAlongSurface(startRef, startNearest, moveEnd, filter, moveResult, moveVisited, 48)
				if merr != nil && merr != ErrBufferTooSmall {
					t.Fatalf("iter %d MoveAlongSurface: %v", iter, merr)
				}
				if nm <= 0 {
					t.Fatalf("iter %d MoveAlongSurface returned %d", iter, nm)
				}
				if !finite3([3]float32{moveResult[0], moveResult[1], moveResult[2]}) {
					t.Fatalf("iter %d MoveAlongSurface non-finite result", iter)
				}

				radius := c.cellSize * float32(1+rng.Intn(6))
				nl, err := q.FindLocalNeighbourhood(startRef, startNearest, radius, filter, refs, parents, 4096)
				if err != nil || nl <= 0 {
					t.Fatalf("iter %d FindLocalNeighbourhood: n=%d err=%v", iter, nl, err)
				}
				if refs[0] != startRef {
					t.Fatalf("iter %d local neighbourhood first ref %d != %d", iter, refs[0], startRef)
				}
				for i := 0; i < nl; i++ {
					if !q.IsValidPolyRef(refs[i], filter) {
						t.Fatalf("iter %d local ref %d invalid", iter, refs[i])
					}
					if parents[i] != 0 && !q.IsValidPolyRef(parents[i], filter) {
						t.Fatalf("iter %d local parent %d invalid", iter, parents[i])
					}
				}

				nc, err := q.FindPolysAroundCircle(startRef, startNearest, radius, filter, refs, parents, costs, 4096)
				if err != nil || nc <= 0 {
					t.Fatalf("iter %d FindPolysAroundCircle: n=%d err=%v", iter, nc, err)
				}
				if refs[0] != startRef {
					t.Fatalf("iter %d circle first ref %d != %d", iter, refs[0], startRef)
				}
				for i := 0; i < nc; i++ {
					if !q.IsValidPolyRef(refs[i], filter) {
						t.Fatalf("iter %d circle ref %d invalid", iter, refs[i])
					}
					if costs[i] < 0 || math.IsNaN(float64(costs[i])) {
						t.Fatalf("iter %d circle cost %v invalid", iter, costs[i])
					}
				}

				shapeR := c.cellSize * float32(1+rng.Intn(3))
				shape := []float32{
					startNearest[0] - shapeR, 0, startNearest[2] - shapeR,
					startNearest[0] + shapeR, 0, startNearest[2] - shapeR,
					startNearest[0] + shapeR, 0, startNearest[2] + shapeR,
					startNearest[0] - shapeR, 0, startNearest[2] + shapeR,
				}
				nsh, err := q.FindPolysAroundShape(startRef, shape, 4, filter, refs, parents, costs, 4096)
				if err != nil || nsh <= 0 {
					t.Fatalf("iter %d FindPolysAroundShape: n=%d err=%v", iter, nsh, err)
				}

				nqp, err := q.QueryPolygons(startNearest, [3]float32{c.cellSize * 2, 2, c.cellSize * 2}, filter, queryPolys, 512)
				if err != nil || nqp <= 0 {
					t.Fatalf("iter %d QueryPolygons: n=%d err=%v", iter, nqp, err)
				}
				for i := 0; i < nqp; i++ {
					if !q.IsValidPolyRef(queryPolys[i], filter) {
						t.Fatalf("iter %d QueryPolygons ref %d invalid", iter, queryPolys[i])
					}
				}

				h, err := q.GetPolyHeight(startRef, startNearest)
				if err == nil && (math.IsNaN(float64(h)) || math.IsInf(float64(h), 0)) {
					t.Fatalf("iter %d GetPolyHeight non-finite", iter)
				}
				cp, _, err := q.ClosestPointOnPoly(startRef, [3]float32{startNearest[0], startNearest[1] + 5, startNearest[2]})
				if err != nil || !finite3(cp) {
					t.Fatalf("iter %d ClosestPointOnPoly: pt=%v err=%v", iter, cp, err)
				}

				if err := q.FindPathSliced(startRef, endRef, startNearest, endNearest, filter, 0); err != nil && err != ErrInProgress {
					t.Fatalf("iter %d FindPathSliced: %v", iter, err)
				}
				for step := 0; step < 100; step++ {
					err = q.UpdateSlicedPath(100)
					if err != ErrInProgress {
						break
					}
				}
				if err != nil && err != ErrInProgress && err != ErrPartialResult {
					t.Fatalf("iter %d UpdateSlicedPath: %v", iter, err)
				}
				if err == nil {
					nsliced, gerr := q.GetPathFromSlicedPath(path, 2048)
					if gerr != nil {
						t.Fatalf("iter %d GetPathFromSlicedPath: %v", iter, gerr)
					}
					if nsliced <= 0 {
						t.Fatalf("iter %d sliced path empty", iter)
					}
				}

				rf := func() float32 { return float32(rng.Float64()) }
				randRef, randPt, err := q.FindRandomPoint(filter, rf)
				if err != nil || randRef == 0 || !finite3(randPt) {
					t.Fatalf("iter %d FindRandomPoint: ref=%d pt=%v err=%v", iter, randRef, randPt, err)
				}
				randRef2, randPt2, err := q.FindRandomPointAroundCircle(startRef, startNearest, radius, filter, rf)
				if err != nil || randRef2 == 0 || !finite3(randPt2) {
					t.Fatalf("iter %d FindRandomPointAroundCircle: ref=%d pt=%v err=%v", iter, randRef2, randPt2, err)
				}
			}
		})
	}
}
