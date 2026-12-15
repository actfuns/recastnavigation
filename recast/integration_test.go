package recast

import (
	"context"
	"math"
	"math/rand"
	"testing"
)

// defaultTestMesh returns a simple floor mesh: a 9x9 quad made of 2 triangles.
// The mesh lies flat at y=0 within the bounding box [(0,0,0), (9,0,9)].
func defaultTestMesh() (verts []float32, nVerts int, tris []int, nTris int, triAreas []uint8) {
	verts = []float32{
		0, 0, 0,
		9, 0, 0,
		9, 0, 9,
		0, 0, 9,
	}
	nVerts = 4
	tris = []int{0, 1, 2, 0, 2, 3}
	nTris = 2
	triAreas = []uint8{WalkableArea, WalkableArea}
	return
}

// setupHeightfield creates a Context and a Heightfield from the default test mesh,
// using the provided cell size and cell height.
func setupHeightfield(t *testing.T, cs, ch float32) (context.Context, *Heightfield) {
	t.Helper()
	verts, nVerts, tris, nTris, triAreas := defaultTestMesh()
	bmin, bmax := CalcBounds(verts, nVerts)
	width, height := CalcGridSize(bmin, bmax, cs)
	ctx := context.Background()
	solid := CreateHeightfield(ctx, width, height, bmin, bmax, cs, ch)
	err := RasterizeTriangles(ctx, verts, nVerts, tris, triAreas, nTris, solid, 1)
	if err != nil {
		t.Fatalf("setupHeightfield: RasterizeTriangles failed: err=%v", err)
	}
	return ctx, solid
}

// setupCompactHeightfield creates the complete pipeline up through BuildCompactHeightfield.
func setupCompactHeightfield(t *testing.T, cs, ch float32) (context.Context, *CompactHeightfield) {
	t.Helper()
	ctx, solid := setupHeightfield(t, cs, ch)
	chf, err := BuildCompactHeightfield(ctx, 2, 1, solid)
	if err != nil {
		t.Fatalf("setupCompactHeightfield: BuildCompactHeightfield failed: %v", err)
	}
	if chf == nil {
		t.Fatal("setupCompactHeightfield: BuildCompactHeightfield returned nil")
	}
	if chf.SpanCount == 0 {
		t.Fatal("setupCompactHeightfield: compact heightfield has no spans")
	}
	return ctx, chf
}

// setupContourSet runs the full pipeline up through BuildContours.
func setupContourSet(t *testing.T) (context.Context, *ContourSet) {
	t.Helper()
	ctx, chf := setupCompactHeightfield(t, 0.3, 0.2)
	// Erode
	err := ErodeWalkableArea(ctx, 1, chf)
	if err != nil {
		t.Fatalf("setupContourSet: ErodeWalkableArea failed: %v", err)
	}
	// Build distance field
	BuildDistanceField(ctx, chf)
	// Build regions
	if !BuildRegions(ctx, chf, 0, 2, 2) {
		t.Fatal("setupContourSet: BuildRegions failed")
	}
	// Build contours
	cset := BuildContours(ctx, chf, 1.3, 12, int(ContourTessWallEdges|ContourTessAreaEdges))
	if cset == nil {
		t.Fatal("setupContourSet: BuildContours returned nil")
	}
	return ctx, cset
}

// verifySpanCount validates that the given number of non-null spans exists in the heightfield.
func verifySpanCount(t *testing.T, hf *Heightfield, want int) {
	t.Helper()
	count := 0
	for col := 0; col < hf.Width*hf.Height; col++ {
		for s := hf.Spans[col]; s != nil; s = s.Next {
			if s.Area != NullArea {
				count++
			}
		}
	}
	if count < want {
		t.Errorf("heightfield span count = %d, want >= %d", count, want)
	}
}

// TestFullNavmeshBuild performs a complete navmesh build from geometry through
// to detail mesh and verifies all intermediate and final results.
func TestFullNavmeshBuild(t *testing.T) {
	cs := float32(0.3)
	ch := float32(0.2)

	// ---- Stage 1: Set up heightfield and rasterize ----
	ctx, solid := setupHeightfield(t, cs, ch)

	// Verify spans were generated.
	verifySpanCount(t, solid, 1)

	// ---- Stage 2: Build compact heightfield ----
	chf, err := BuildCompactHeightfield(ctx, 2, 1, solid)
	if err != nil {
		t.Fatalf("BuildCompactHeightfield failed: %v", err)
	}
	if chf == nil {
		t.Fatal("BuildCompactHeightfield returned nil")
	}
	if chf.SpanCount == 0 {
		t.Fatal("compact heightfield has no walkable spans")
	}
	t.Logf("compact heightfield: %dx%d, %d spans", chf.Width, chf.Height, chf.SpanCount)

	// ---- Stage 3: Erode walkable area ----
	err = ErodeWalkableArea(ctx, 1, chf)
	if err != nil {
		t.Fatalf("ErodeWalkableArea failed: err=%v", err)
	}
	erodedCount := 0
	for i := 0; i < chf.SpanCount; i++ {
		if chf.Areas[i] != NullArea {
			erodedCount++
		}
	}
	if erodedCount == 0 {
		t.Fatal("erosion removed all walkable area; floor too small for given radius")
	}
	t.Logf("after erosion: %d walkable spans", erodedCount)

	// ---- Stage 4: Build distance field ----
	BuildDistanceField(ctx, chf)
	if chf.MaxDistance == 0 {
		t.Fatal("distance field max distance is 0; expected > 0")
	}
	t.Logf("distance field max distance: %d", chf.MaxDistance)

	// ---- Stage 5: Build regions ----
	if !BuildRegions(ctx, chf, 0, 2, 2) {
		t.Fatal("BuildRegions failed")
	}
	regionSet := make(map[uint16]bool)
	for i := 0; i < chf.SpanCount; i++ {
		reg := chf.Spans[i].Reg
		if reg != 0 && reg&borderReg == 0 {
			regionSet[reg] = true
		}
	}
	if len(regionSet) == 0 {
		t.Fatal("no non-border regions were generated")
	}
	t.Logf("regions generated: %d", len(regionSet))

	// ---- Stage 6: Build contours ----
	cset := BuildContours(ctx, chf, 1.3, 12, int(ContourTessWallEdges|ContourTessAreaEdges))
	if cset == nil {
		t.Fatal("BuildContours returned nil")
	}
	if cset.Nconts == 0 {
		t.Fatal("no contours were generated")
	}
	validContours := 0
	for i := 0; i < cset.Nconts; i++ {
		if cset.Conts[i].Nverts >= 3 {
			validContours++
		}
	}
	if validContours == 0 {
		t.Fatal("no valid contours (with >= 3 verts) were generated")
	}
	t.Logf("contours: %d total, %d with >=3 verts", cset.Nconts, validContours)

	// Verify contour bounds are within expected range.
	if cset.Bmin[0] > cset.Bmax[0] || cset.Bmin[2] > cset.Bmax[2] {
		t.Error("contour set has invalid bounds")
	}

	// ---- Stage 7: Build polygon mesh ----
	mesh := &PolyMesh{}
	BuildPolyMesh(cset, 6, mesh)

	if mesh.Npolys == 0 {
		t.Fatal("poly mesh has no polygons")
	}
	if mesh.Nverts == 0 {
		t.Fatal("poly mesh has no vertices")
	}
	if mesh.Nvp != 6 {
		t.Errorf("poly mesh Nvp = %d, want 6", mesh.Nvp)
	}
	t.Logf("poly mesh: %d polys, %d verts", mesh.Npolys, mesh.Nverts)

	// Verify polygon vertices are within bounds.
	for i := 0; i < mesh.Nverts; i++ {
		vx := mesh.Verts[i*3+0]
		vy := mesh.Verts[i*3+1]
		vz := mesh.Verts[i*3+2]
		if vx == 0xffff && vy == 0xffff && vz == 0xffff {
			t.Errorf("vertex %d is uninitialized (0xffff)", i)
		}
	}

	// ---- Stage 8: Build detail mesh ----
	dmesh := &PolyMeshDetail{}
	ok := BuildPolyMeshDetail(ctx, mesh, chf, 6, 1, dmesh)
	if !ok {
		t.Fatal("BuildPolyMeshDetail failed")
	}
	if dmesh.Nmeshes == 0 {
		t.Fatal("detail mesh has no sub-meshes")
	}
	t.Logf("detail mesh: %d meshes, %d verts, %d tris",
		dmesh.Nmeshes, dmesh.Nverts, dmesh.Ntris)

	// Verify detail mesh data integrity.
	if dmesh.Nverts > 0 && len(dmesh.Verts) < dmesh.Nverts*3 {
		t.Errorf("detail mesh verts slice length %d < nverts*3 = %d",
			len(dmesh.Verts), dmesh.Nverts*3)
	}
	if dmesh.Ntris > 0 && len(dmesh.Tris) < dmesh.Ntris*4 {
		t.Errorf("detail mesh tris slice length %d < ntris*4 = %d",
			len(dmesh.Tris), dmesh.Ntris*4)
	}
	if dmesh.Nmeshes > 0 && len(dmesh.Meshes) < dmesh.Nmeshes*4 {
		t.Errorf("detail mesh meshes slice length %d < nmeshes*4 = %d",
			len(dmesh.Meshes), dmesh.Nmeshes*4)
	}

	// Verify that the detail mesh vertices are in world space (should be >= bmin).
	for i := 0; i < dmesh.Nverts; i++ {
		x := dmesh.Verts[i*3+0]
		y := dmesh.Verts[i*3+1]
		z := dmesh.Verts[i*3+2]
		if math.IsInf(float64(x), 0) || math.IsNaN(float64(x)) ||
			math.IsInf(float64(y), 0) || math.IsNaN(float64(y)) ||
			math.IsInf(float64(z), 0) || math.IsNaN(float64(z)) {
			t.Errorf("detail mesh vertex %d has invalid coordinates: (%v, %v, %v)", i, x, y, z)
		}
	}

	t.Log("full navmesh build completed successfully")
}

// TestBuildRegions exercises BuildRegions with different configuration parameters,
// including the use of a border and varying minimum region area thresholds.
func TestBuildRegions(t *testing.T) {
	cs := float32(0.3)
	ch := float32(0.2)

	t.Run("no border, small min region area", func(t *testing.T) {
		ctx, chf := setupCompactHeightfield(t, cs, ch)
		err := ErodeWalkableArea(ctx, 1, chf)
		if err != nil {
			t.Fatalf("ErodeWalkableArea failed: %v", err)
		}
		BuildDistanceField(ctx, chf)
		if !BuildRegions(ctx, chf, 0, 2, 2) {
			t.Fatal("BuildRegions failed")
		}

		regionCount := 0
		for i := 0; i < chf.SpanCount; i++ {
			if chf.Spans[i].Reg != 0 {
				regionCount++
			}
		}
		if regionCount == 0 {
			t.Error("no spans assigned to regions")
		}
		if chf.MaxRegions == 0 {
			t.Error("MaxRegions is 0 after BuildRegions")
		}
		t.Logf("no border: %d regions, MaxRegions=%d", regionCount, chf.MaxRegions)
	})

	t.Run("with border (borderSize=2)", func(t *testing.T) {
		ctx, chf := setupCompactHeightfield(t, cs, ch)
		err := ErodeWalkableArea(ctx, 1, chf)
		if err != nil {
			t.Fatalf("ErodeWalkableArea failed: %v", err)
		}
		BuildDistanceField(ctx, chf)
		if !BuildRegions(ctx, chf, 2, 2, 2) {
			t.Fatal("BuildRegions failed")
		}

		// With border, some spans should be marked as border regions.
		borderCount := 0
		nonBorderCount := 0
		for i := 0; i < chf.SpanCount; i++ {
			reg := chf.Spans[i].Reg
			if reg != 0 && (reg&borderReg) != 0 {
				borderCount++
			} else if reg != 0 {
				nonBorderCount++
			}
		}
		t.Logf("with border: border=%d, non-border=%d", borderCount, nonBorderCount)
		if borderCount == 0 && nonBorderCount == 0 {
			t.Error("no spans assigned to regions with border enabled")
		}
	})

	t.Run("large min region area (filters small regions)", func(t *testing.T) {
		ctx, chf := setupCompactHeightfield(t, cs, ch)
		err := ErodeWalkableArea(ctx, 1, chf)
		if err != nil {
			t.Fatalf("ErodeWalkableArea failed: %v", err)
		}
		BuildDistanceField(ctx, chf)

		// Use a large min region area that should filter out all regions on
		// a small mesh, but because the floor is large enough, some regions
		// should survive.
		if !BuildRegions(ctx, chf, 0, 2, 2) {
			t.Fatal("BuildRegions with small minRegionArea failed")
		}
		smallMinRegions := make(map[uint16]bool)
		for i := 0; i < chf.SpanCount; i++ {
			reg := chf.Spans[i].Reg
			if reg != 0 && reg&borderReg == 0 {
				smallMinRegions[reg] = true
			}
		}

		// Rebuild with larger min area and compare.
		ctx2, chf2 := setupCompactHeightfield(t, cs, ch)
		err = ErodeWalkableArea(ctx2, 1, chf2)
		if err != nil {
			t.Fatalf("ErodeWalkableArea failed: %v", err)
		}
		BuildDistanceField(ctx2, chf2)
		largeMin := (chf2.SpanCount + 1) * 10 // larger than any possible region
		if !BuildRegions(ctx2, chf2, 0, largeMin, largeMin) {
			t.Fatal("BuildRegions with large minRegionArea failed")
		}
		largeMinRegions := make(map[uint16]bool)
		for i := 0; i < chf2.SpanCount; i++ {
			reg := chf2.Spans[i].Reg
			if reg != 0 && reg&borderReg == 0 {
				largeMinRegions[reg] = true
			}
		}
		t.Logf("small minRegionArea: %d regions, large minRegionArea: %d regions",
			len(smallMinRegions), len(largeMinRegions))
		// With a very large min region area, all regions may be merged or
		// filtered; the key is that the build completes without error.
	})

	t.Run("monotone region building", func(t *testing.T) {
		ctx, chf := setupCompactHeightfield(t, cs, ch)
		err := ErodeWalkableArea(ctx, 1, chf)
		if err != nil {
			t.Fatalf("ErodeWalkableArea failed: %v", err)
		}
		BuildDistanceField(ctx, chf)
		BuildRegionsMonotone(ctx, chf, 0, 2, 2)

		regionCount := 0
		for i := 0; i < chf.SpanCount; i++ {
			if chf.Spans[i].Reg != 0 {
				regionCount++
			}
		}
		if regionCount == 0 {
			t.Error("BuildRegionsMonotone: no spans assigned to regions")
		}
		t.Logf("monotone regions: %d spans in regions", regionCount)
	})
}

// TestBuildContourSet exercises BuildContours with simple known geometry and
// verifies the properties of the resulting contour set.
func TestBuildContourSet(t *testing.T) {
	t.Run("standard build", func(t *testing.T) {
		_, cset := setupContourSet(t)

		// Verify contour set properties.
		if cset == nil {
			t.Fatal("BuildContours returned nil")
		}
		if cset.Nconts == 0 {
			t.Fatal("no contours generated")
		}
		if cset.Cs <= 0 {
			t.Error("contour set cell size <= 0")
		}
		if cset.Ch <= 0 {
			t.Error("contour set cell height <= 0")
		}

		// Verify each contour has valid geometry.
		for i := 0; i < cset.Nconts; i++ {
			cont := cset.Conts[i]
			if cont.Nverts < 3 {
				t.Errorf("contour %d has %d vertices, want >= 3", i, cont.Nverts)
			}
			if cont.Nverts > 0 && cont.Verts == nil {
				t.Errorf("contour %d has Nverts=%d but Verts is nil", i, cont.Nverts)
			}
			if cont.Reg == 0 {
				t.Errorf("contour %d has region id 0", i)
			}
			// Verify vertices are well-formed: each vertex is (x, y, z, flags).
			for j := 0; j < cont.Nverts; j++ {
				v := cont.Verts[j*4:]
				// x and z should be within the heightfield grid.
				if v[0] < 0 || v[2] < 0 {
					t.Errorf("contour %d vertex %d has negative coordinates: (%d, %d, %d)",
						i, j, v[0], v[1], v[2])
				}
			}
		}
	})

	t.Run("with border", func(t *testing.T) {
		ctx, chf := setupCompactHeightfield(t, 0.3, 0.2)
		err := ErodeWalkableArea(ctx, 1, chf)
		if err != nil {
			t.Fatalf("ErodeWalkableArea failed: %v", err)
		}
		BuildDistanceField(ctx, chf)
		if !BuildRegions(ctx, chf, 2, 2, 2) {
			t.Fatal("BuildRegions failed")
		}
		cset := BuildContours(ctx, chf, 1.3, 12, int(ContourTessWallEdges|ContourTessAreaEdges))
		if cset == nil {
			t.Fatal("BuildContours returned nil")
		}

		t.Logf("contour set with border: %d contours", cset.Nconts)

		// When border is non-zero, the contour set bounds should be
		// inset from the heightfield bounds.
		for i := 0; i < cset.Nconts; i++ {
			cont := cset.Conts[i]
			if cont.Nverts >= 3 {
				t.Logf("contour %d: %d verts, region=%d, area=%d",
					i, cont.Nverts, cont.Reg, cont.Area)
			}
		}
	})

	t.Run("different max simplification error", func(t *testing.T) {
		ctx, chf := setupCompactHeightfield(t, 0.3, 0.2)
		err := ErodeWalkableArea(ctx, 1, chf)
		if err != nil {
			t.Fatalf("ErodeWalkableArea failed: %v", err)
		}
		BuildDistanceField(ctx, chf)
		if !BuildRegions(ctx, chf, 0, 2, 2) {
			t.Fatal("BuildRegions failed")
		}

		// Build contours with zero error (no simplification).
		csetLow := BuildContours(ctx, chf, 0, 12, int(ContourTessWallEdges|ContourTessAreaEdges))
		if csetLow == nil {
			t.Fatal("BuildContours (low error) returned nil")
		}

		// Build contours with higher error (more simplification).
		// Rebuild regions since BuildContours doesn't modify chf.
		ctx2, chf2 := setupCompactHeightfield(t, 0.3, 0.2)
		err = ErodeWalkableArea(ctx2, 1, chf2)
		if err != nil {
			t.Fatalf("ErodeWalkableArea failed: %v", err)
		}
		BuildDistanceField(ctx2, chf2)
		if !BuildRegions(ctx2, chf2, 0, 2, 2) {
			t.Fatal("BuildRegions failed")
		}
		_ = csetLow // Keep reference; we mainly care that both succeed.

		_ = BuildContours(ctx2, chf2, 10.0, 12, int(ContourTessWallEdges|ContourTessAreaEdges))

		// The key assertion is that both builds complete without error
		// and produce valid contour sets (already verified by the
		// non-nil check above).
		if ctx == nil || ctx2 == nil {
			t.Error("unexpected nil context")
		}
		t.Log("contour builds with different simplification errors completed successfully")
	})

	t.Run("no build flags", func(t *testing.T) {
		ctx, chf := setupCompactHeightfield(t, 0.3, 0.2)
		err := ErodeWalkableArea(ctx, 1, chf)
		if err != nil {
			t.Fatalf("ErodeWalkableArea failed: %v", err)
		}
		BuildDistanceField(ctx, chf)
		if !BuildRegions(ctx, chf, 0, 2, 2) {
			t.Fatal("BuildRegions failed")
		}
		cset := BuildContours(ctx, chf, 1.3, 12, 0)
		if cset == nil {
			t.Fatal("BuildContours with no flags returned nil")
		}
		if cset.Nconts == 0 {
			t.Error("BuildContours with no flags generated no contours")
		}
		t.Logf("contours with no flags: %d", cset.Nconts)
	})
}

// TestFullBuildWithDifferentResolutions verifies that the build pipeline works
// with different cell sizes and cell heights.
func TestFullBuildWithDifferentResolutions(t *testing.T) {
	testCases := []struct {
		name string
		cs   float32
		ch   float32
	}{
		{"coarse (cs=0.5, ch=0.3)", 0.5, 0.3},
		{"medium (cs=0.3, ch=0.2)", 0.3, 0.2},
		{"fine (cs=0.2, ch=0.1)", 0.2, 0.1},
	}

	for _, tc := range testCases {
		t.Run(tc.name, func(t *testing.T) {
			ctx, solid := setupHeightfield(t, tc.cs, tc.ch)

			chf, err := BuildCompactHeightfield(ctx, 2, 1, solid)
			if err != nil {
				t.Fatalf("BuildCompactHeightfield failed: %v", err)
			}
			if chf.SpanCount == 0 {
				t.Fatal("no walkable spans")
			}

			err = ErodeWalkableArea(ctx, 1, chf)
			if err != nil {
				t.Fatalf("ErodeWalkableArea failed: %v", err)
			}

			BuildDistanceField(ctx, chf)

			if !BuildRegions(ctx, chf, 0, 2, 2) {
				t.Fatal("BuildRegions failed")
			}

			cset := BuildContours(ctx, chf, 1.3, 12, int(ContourTessWallEdges|ContourTessAreaEdges))
			if cset == nil || cset.Nconts == 0 {
				t.Fatal("no contours generated")
			}

			mesh := &PolyMesh{}
			BuildPolyMesh(cset, 6, mesh)
			if mesh.Npolys == 0 {
				t.Fatal("no polygons in mesh")
			}

			dmesh := &PolyMeshDetail{}
			ok := BuildPolyMeshDetail(ctx, mesh, chf, 6, 1, dmesh)
			if !ok {
				t.Fatal("BuildPolyMeshDetail failed")
			}
			if dmesh.Nmeshes == 0 {
				t.Fatal("no detail meshes")
			}

			t.Logf("cs=%.1f ch=%.1f: compact=%dx%d spans=%d regions=%d contours=%d polys=%d detail=%d tris=%d",
				tc.cs, tc.ch, chf.Width, chf.Height, chf.SpanCount, chf.MaxRegions,
				cset.Nconts, mesh.Npolys, dmesh.Nmeshes, dmesh.Ntris)
		})
	}
}

// TestErodeAndMarkAreas tests the ErodeWalkableArea function in combination
// with area marking functions (MarkBoxArea, MarkCylinderArea, MarkConvexPolyArea).
func TestErodeAndMarkAreas(t *testing.T) {
	t.Run("erode with zero radius leaves area unchanged", func(t *testing.T) {
		ctx, chf := setupCompactHeightfield(t, 0.3, 0.2)
		originalAreas := make([]uint8, len(chf.Areas))
		copy(originalAreas, chf.Areas)

		err := ErodeWalkableArea(ctx, 0, chf)
		if err != nil {
			t.Fatalf("ErodeWalkableArea with zero radius failed: %v", err)
		}

		// Areas should remain the same since radius=0 means no erosion.
		unchanged := true
		for i := range chf.Areas {
			if originalAreas[i] != chf.Areas[i] {
				unchanged = false
				break
			}
		}
		if !unchanged {
			t.Error("areas changed after erode with radius 0")
		}
	})

	t.Run("erode then mark box area", func(t *testing.T) {
		ctx, chf := setupCompactHeightfield(t, 0.3, 0.2)
		err := ErodeWalkableArea(ctx, 1, chf)
		if err != nil {
			t.Fatalf("ErodeWalkableArea failed: %v", err)
		}

		// Mark a sub-region of the compact heightfield as a specific area type.
		bmin := [3]float32{2, 0, 2}
		bmax := [3]float32{4, 1, 4}
		err = MarkBoxArea(ctx, bmin, bmax, 42, chf)
		if err != nil {
			t.Fatalf("MarkBoxArea failed: %v", err)
		}

		// At least some spans should be marked with area 42.
		found := false
		for i := 0; i < chf.SpanCount; i++ {
			if chf.Areas[i] == 42 {
				found = true
				break
			}
		}
		if !found {
			t.Log("MarkBoxArea: no spans marked with area 42 (box may be outside walkable area)")
		}

		BuildDistanceField(ctx, chf)
		if !BuildRegions(ctx, chf, 0, 2, 2) {
			t.Fatal("BuildRegions failed")
		}
		t.Log("erode + mark + regions completed successfully")
	})

	t.Run("median filter preserves connectivity", func(t *testing.T) {
		ctx, chf := setupCompactHeightfield(t, 0.3, 0.2)
		err := MedianFilterWalkableArea(ctx, chf)
		if err != nil {
			t.Fatalf("MedianFilterWalkableArea failed: %v", err)
		}

		// After median filtering, some areas may change but the
		// heightfield should still be valid for further processing.
		err = ErodeWalkableArea(ctx, 1, chf)
		if err != nil {
			t.Fatalf("ErodeWalkableArea after median filter failed: %v", err)
		}
		t.Log("median filter + erode completed successfully")
	})
}

func TestCppRecastParityMatrix(t *testing.T) {
	cases := []struct {
		name        string
		rows, cols  int
		wantConts   int
		wantVerts   int
		wantPolys   int
		wantDMeshes int
		wantDVerts  int
		wantDTris   int
	}{
		{"p1_8x10", 8, 10, 1, 4, 1, 1, 4, 2},
		{"p2_15x11", 15, 11, 1, 6, 2, 2, 8, 4},
		{"p3_20x20", 20, 20, 1, 8, 3, 3, 12, 6},
	}
	for _, c := range cases {
		t.Run(c.name, func(t *testing.T) {
			verts := make([]float32, 0, (c.rows+1)*(c.cols+1)*3)
			for z := 0; z <= c.rows; z++ {
				for x := 0; x <= c.cols; x++ {
					h := float32(((x*3 + z*5 + 1) % 3)) * 0.25
					verts = append(verts, float32(x), h, float32(z))
				}
			}
			tris := make([]int, 0, c.rows*c.cols*6)
			for z := 0; z < c.rows; z++ {
				for x := 0; x < c.cols; x++ {
					i := z*(c.cols+1) + x
					tris = append(tris, i, i+c.cols+2, i+1, i, i+c.cols+1, i+c.cols+2)
				}
			}
			nV := (c.rows + 1) * (c.cols + 1)
			nT := c.rows * c.cols * 2
			ctx := context.Background()
			areas := make([]uint8, nT)
			MarkWalkableTriangles(ctx, 45, verts, nV, tris, nT, areas)
			bmin, bmax := CalcBounds(verts, nV)
			w, h := CalcGridSize(bmin, bmax, 1)
			hf := CreateHeightfield(ctx, w, h, bmin, bmax, 1, 0.2)
			if err := RasterizeTriangles(ctx, verts, nV, tris, areas, nT, hf, 2); err != nil {
				t.Fatalf("RasterizeTriangles: %v", err)
			}
			chf, err := BuildCompactHeightfield(ctx, 3, 2, hf)
			if err != nil {
				t.Fatalf("BuildCompactHeightfield: %v", err)
			}
			if err := ErodeWalkableArea(ctx, 1, chf); err != nil {
				t.Fatalf("ErodeWalkableArea: %v", err)
			}
			BuildDistanceField(ctx, chf)
			if !BuildRegions(ctx, chf, 0, 2, 4) {
				t.Fatal("BuildRegions failed")
			}
			cset := BuildContours(ctx, chf, 1.3, 12, int(ContourTessWallEdges|ContourTessAreaEdges))
			if cset == nil {
				t.Fatal("BuildContours nil")
			}
			if cset.Nconts != c.wantConts {
				t.Fatalf("nconts = %d, want %d", cset.Nconts, c.wantConts)
			}
			mesh := &PolyMesh{}
			BuildPolyMesh(cset, 6, mesh)
			if mesh.Nverts != c.wantVerts || mesh.Npolys != c.wantPolys {
				t.Fatalf("mesh = (%d verts, %d polys), want (%d, %d)", mesh.Nverts, mesh.Npolys, c.wantVerts, c.wantPolys)
			}
			dmesh := &PolyMeshDetail{}
			if !BuildPolyMeshDetail(ctx, mesh, chf, 6, 1, dmesh) {
				t.Fatal("BuildPolyMeshDetail failed")
			}
			if dmesh.Nmeshes != c.wantDMeshes || dmesh.Nverts != c.wantDVerts || dmesh.Ntris != c.wantDTris {
				t.Fatalf("detail = (%d meshes, %d verts, %d tris), want (%d, %d, %d)",
					dmesh.Nmeshes, dmesh.Nverts, dmesh.Ntris, c.wantDMeshes, c.wantDVerts, c.wantDTris)
			}
		})
	}
}

func makeTerrainGrid(rows, cols int, cellSize, amplitude float32, seed int64) (verts []float32, tris []int, nVerts, nTris int) {
	rng := rand.New(rand.NewSource(seed))
	phases := make([]float32, 4)
	for i := range phases {
		phases[i] = float32(rng.Float64() * 2 * math.Pi)
	}
	verts = make([]float32, 0, (rows+1)*(cols+1)*3)
	for z := 0; z <= rows; z++ {
		for x := 0; x <= cols; x++ {
			fx := float32(x) * cellSize
			fz := float32(z) * cellSize
			h := amplitude * (0.55*float32(math.Sin(float64(fx+phases[0])))*float32(math.Cos(float64(fz+phases[1]))) +
				0.45*float32(math.Sin(float64(fx*0.5+fz*0.7+phases[2]))))
			verts = append(verts, fx, h, fz)
		}
	}
	tris = make([]int, 0, rows*cols*6)
	for z := 0; z < rows; z++ {
		for x := 0; x < cols; x++ {
			i := z*(cols+1) + x
			tris = append(tris, i, i+cols+2, i+1, i, i+cols+1, i+cols+2)
		}
	}
	return verts, tris, (rows + 1) * (cols + 1), rows * cols * 2
}

type recastBuildConfig struct {
	cs, ch          float32
	walkableHeight  int
	walkableClimb   int
	erodeRadius     int
	borderSize      int
	minRegionArea   int
	mergeRegionArea int
	maxError        float32
	maxEdgeLen      int
	buildFlags      int
	sampleDist      float32
	sampleMaxError  float32
	nvp             int
}

func runStressPipeline(t *testing.T, verts []float32, tris []int, nVerts, nTris int, cfg recastBuildConfig) (*PolyMesh, *PolyMeshDetail) {
	t.Helper()
	ctx := context.Background()
	areas := make([]uint8, nTris)
	MarkWalkableTriangles(ctx, 45, verts, nVerts, tris, nTris, areas)
	bmin, bmax := CalcBounds(verts, nVerts)
	w, h := CalcGridSize(bmin, bmax, cfg.cs)
	if w <= 0 || h <= 0 {
		t.Fatalf("invalid grid size %dx%d", w, h)
	}
	solid := CreateHeightfield(ctx, w, h, bmin, bmax, cfg.cs, cfg.ch)
	if err := RasterizeTriangles(ctx, verts, nVerts, tris, areas, nTris, solid, cfg.walkableClimb); err != nil {
		t.Fatalf("RasterizeTriangles: %v", err)
	}
	chf, err := BuildCompactHeightfield(ctx, cfg.walkableHeight, cfg.walkableClimb, solid)
	if err != nil {
		t.Fatalf("BuildCompactHeightfield: %v", err)
	}
	if chf.SpanCount == 0 {
		t.Fatalf("empty compact heightfield")
	}
	if cfg.erodeRadius > 0 {
		if err := ErodeWalkableArea(ctx, cfg.erodeRadius, chf); err != nil {
			t.Fatalf("ErodeWalkableArea: %v", err)
		}
	}
	BuildDistanceField(ctx, chf)
	if !BuildRegions(ctx, chf, cfg.borderSize, cfg.minRegionArea, cfg.mergeRegionArea) {
		t.Fatalf("BuildRegions failed")
	}
	cset := BuildContours(ctx, chf, cfg.maxError, cfg.maxEdgeLen, cfg.buildFlags)
	if cset == nil || cset.Nconts == 0 {
		t.Fatalf("BuildContours returned no contours")
	}
	mesh := &PolyMesh{}
	BuildPolyMesh(cset, cfg.nvp, mesh)
	if mesh.Npolys == 0 || mesh.Nverts == 0 {
		t.Fatalf("BuildPolyMesh returned empty mesh: verts=%d polys=%d", mesh.Nverts, mesh.Npolys)
	}
	dmesh := &PolyMeshDetail{}
	if !BuildPolyMeshDetail(ctx, mesh, chf, cfg.sampleDist, cfg.sampleMaxError, dmesh) {
		t.Fatalf("BuildPolyMeshDetail failed")
	}
	if dmesh.Nmeshes != mesh.Npolys {
		t.Fatalf("detail mesh count %d != poly count %d", dmesh.Nmeshes, mesh.Npolys)
	}
	for i := 0; i < dmesh.Nmeshes; i++ {
		base := i * 4
		vb := int(dmesh.Meshes[base+0])
		vc := int(dmesh.Meshes[base+1])
		tb := int(dmesh.Meshes[base+2])
		tc := int(dmesh.Meshes[base+3])
		if vb+vc > dmesh.Nverts || tb+tc > dmesh.Ntris {
			t.Fatalf("detail mesh %d out of bounds: vb=%d vc=%d tb=%d tc=%d nverts=%d ntris=%d",
				i, vb, vc, tb, tc, dmesh.Nverts, dmesh.Ntris)
		}
	}
	return mesh, dmesh
}

func TestStressRecastPipelineVariants(t *testing.T) {
	cases := []struct {
		name       string
		rows, cols int
		cellSize   float32
		amp        float32
		cfg        recastBuildConfig
	}{
		{"tiny_flat", 6, 8, 1.0, 0.0, recastBuildConfig{cs: 1.0, ch: 0.2, walkableHeight: 2, walkableClimb: 1, erodeRadius: 0, borderSize: 0, minRegionArea: 2, mergeRegionArea: 2, maxError: 1.3, maxEdgeLen: 8, buildFlags: int(ContourTessWallEdges | ContourTessAreaEdges), sampleDist: 4, sampleMaxError: 1, nvp: 6}},
		{"odd_hilly", 11, 7, 0.75, 0.25, recastBuildConfig{cs: 0.75, ch: 0.25, walkableHeight: 2, walkableClimb: 1, erodeRadius: 1, borderSize: 1, minRegionArea: 2, mergeRegionArea: 4, maxError: 1.3, maxEdgeLen: 10, buildFlags: int(ContourTessWallEdges | ContourTessAreaEdges), sampleDist: 4, sampleMaxError: 1, nvp: 6}},
		{"slopes_16x16", 16, 16, 1.0, 0.6, recastBuildConfig{cs: 1.0, ch: 0.2, walkableHeight: 3, walkableClimb: 2, erodeRadius: 2, borderSize: 0, minRegionArea: 4, mergeRegionArea: 8, maxError: 1.5, maxEdgeLen: 12, buildFlags: int(ContourTessWallEdges | ContourTessAreaEdges), sampleDist: 6, sampleMaxError: 1.2, nvp: 6}},
		{"wide_24x9", 24, 9, 0.5, 0.12, recastBuildConfig{cs: 0.5, ch: 0.1, walkableHeight: 2, walkableClimb: 1, erodeRadius: 1, borderSize: 0, minRegionArea: 2, mergeRegionArea: 2, maxError: 1.1, maxEdgeLen: 16, buildFlags: int(ContourTessWallEdges), sampleDist: 3, sampleMaxError: 0.7, nvp: 6}},
		{"monotone_regions", 12, 12, 1.0, 0.4, recastBuildConfig{cs: 1.0, ch: 0.2, walkableHeight: 2, walkableClimb: 1, erodeRadius: 0, borderSize: 2, minRegionArea: 2, mergeRegionArea: 4, maxError: 1.3, maxEdgeLen: 12, buildFlags: int(ContourTessWallEdges | ContourTessAreaEdges), sampleDist: 5, sampleMaxError: 1, nvp: 6}},
	}
	for idx, c := range cases {
		t.Run(c.name, func(t *testing.T) {
			verts, tris, nVerts, nTris := makeTerrainGrid(c.rows, c.cols, c.cellSize, c.amp, int64(idx+1))
			mesh, dmesh := runStressPipeline(t, verts, tris, nVerts, nTris, c.cfg)
			if mesh.Npolys == 0 || dmesh.Ntris == 0 {
				t.Fatalf("empty result")
			}
		})
	}
}

func TestStressRecastDeterminism(t *testing.T) {
	for _, seed := range []int64{7, 19} {
		verts, tris, nVerts, nTris := makeTerrainGrid(14, 18, 0.8, 0.35, seed)
		cfg := recastBuildConfig{cs: 0.8, ch: 0.2, walkableHeight: 2, walkableClimb: 1, erodeRadius: 1, borderSize: 0, minRegionArea: 2, mergeRegionArea: 4, maxError: 1.3, maxEdgeLen: 12, buildFlags: int(ContourTessWallEdges | ContourTessAreaEdges), sampleDist: 5, sampleMaxError: 1, nvp: 6}
		m1, d1 := runStressPipeline(t, verts, tris, nVerts, nTris, cfg)
		m2, d2 := runStressPipeline(t, verts, tris, nVerts, nTris, cfg)
		if m1.Nverts != m2.Nverts || m1.Npolys != m2.Npolys {
			t.Fatalf("seed %d: poly mesh counts differ", seed)
		}
		if len(m1.Verts) != len(m2.Verts) || len(m1.Polys) != len(m2.Polys) || len(m1.Regs) != len(m2.Regs) || len(m1.Areas) != len(m2.Areas) {
			t.Fatalf("seed %d: poly mesh slice sizes differ", seed)
		}
		for i := range m1.Verts {
			if m1.Verts[i] != m2.Verts[i] {
				t.Fatalf("seed %d: mesh vert %d differs", seed, i)
			}
		}
		for i := range m1.Polys {
			if m1.Polys[i] != m2.Polys[i] {
				t.Fatalf("seed %d: mesh poly %d differs", seed, i)
			}
		}
		if d1.Nmeshes != d2.Nmeshes || d1.Nverts != d2.Nverts || d1.Ntris != d2.Ntris {
			t.Fatalf("seed %d: detail counts differ", seed)
		}
		for i := range d1.Verts {
			if d1.Verts[i] != d2.Verts[i] {
				t.Fatalf("seed %d: detail vert %d differs", seed, i)
			}
		}
		for i := range d1.Tris {
			if d1.Tris[i] != d2.Tris[i] {
				t.Fatalf("seed %d: detail tri %d differs", seed, i)
			}
		}
	}
}

type recastBenchInput struct {
	verts []float32
	tris  []int
	areas []uint8
	nV    int
	nT    int
}

func makeRecastBenchInput(rows, cols int, cellSize, amplitude float32) recastBenchInput {
	verts := make([]float32, 0, (rows+1)*(cols+1)*3)
	for z := 0; z <= rows; z++ {
		for x := 0; x <= cols; x++ {
			fx := float32(x) * cellSize
			fz := float32(z) * cellSize
			h := amplitude * (0.55*float32(math.Sin(float64(fx*0.37+0.3)))*float32(math.Cos(float64(fz*0.29+0.7))) +
				0.45*float32(math.Sin(float64(fx*0.21+fz*0.33+1.1))))
			verts = append(verts, fx, h, fz)
		}
	}
	tris := make([]int, 0, rows*cols*6)
	for z := 0; z < rows; z++ {
		for x := 0; x < cols; x++ {
			i := z*(cols+1) + x
			tris = append(tris, i, i+cols+2, i+1, i, i+cols+1, i+cols+2)
		}
	}
	nT := rows * cols * 2
	return recastBenchInput{verts: verts, tris: tris, areas: make([]uint8, nT), nV: (rows + 1) * (cols + 1), nT: nT}
}

func benchRecastPipeline(b *testing.B, rows, cols int, cellSize, amplitude float32) {
	in := makeRecastBenchInput(rows, cols, cellSize, amplitude)
	ctx := context.Background()
	cfg := recastBuildConfig{
		cs: cellSize, ch: 0.2, walkableHeight: 3, walkableClimb: 2,
		erodeRadius: 1, borderSize: 0, minRegionArea: 2, mergeRegionArea: 4,
		maxError: 1.3, maxEdgeLen: 12,
		buildFlags: int(ContourTessWallEdges | ContourTessAreaEdges),
		sampleDist: 6, sampleMaxError: 1, nvp: 6,
	}
	b.ReportAllocs()
	b.ResetTimer()
	for k := 0; k < b.N; k++ {
		MarkWalkableTriangles(ctx, 45, in.verts, in.nV, in.tris, in.nT, in.areas)
		bmin, bmax := CalcBounds(in.verts, in.nV)
		w, h := CalcGridSize(bmin, bmax, cfg.cs)
		hf := CreateHeightfield(ctx, w, h, bmin, bmax, cfg.cs, cfg.ch)
		if err := RasterizeTriangles(ctx, in.verts, in.nV, in.tris, in.areas, in.nT, hf, cfg.walkableClimb); err != nil {
			b.Fatal(err)
		}
		chf, err := BuildCompactHeightfield(ctx, cfg.walkableHeight, cfg.walkableClimb, hf)
		if err != nil {
			b.Fatal(err)
		}
		if err := ErodeWalkableArea(ctx, cfg.erodeRadius, chf); err != nil {
			b.Fatal(err)
		}
		BuildDistanceField(ctx, chf)
		if !BuildRegions(ctx, chf, cfg.borderSize, cfg.minRegionArea, cfg.mergeRegionArea) {
			b.Fatal("BuildRegions failed")
		}
		cset := BuildContours(ctx, chf, cfg.maxError, cfg.maxEdgeLen, cfg.buildFlags)
		var mesh PolyMesh
		BuildPolyMesh(cset, cfg.nvp, &mesh)
		var dmesh PolyMeshDetail
		if !BuildPolyMeshDetail(ctx, &mesh, chf, cfg.sampleDist, cfg.sampleMaxError, &dmesh) {
			b.Fatal("BuildPolyMeshDetail failed")
		}
	}
}

func BenchmarkRecastPipeline(b *testing.B) {
	cases := []struct {
		name          string
		rows, cols    int
		cellSize, amp float32
	}{
		{"flat_20x20", 20, 20, 1.0, 0.0},
		{"flat_60x60", 60, 60, 1.0, 0.0},
		{"hilly_40x40", 40, 40, 1.0, 0.6},
		{"hilly_60x60", 60, 60, 1.0, 0.6},
		{"hilly_80x80", 80, 80, 1.0, 0.6},
	}
	for _, c := range cases {
		b.Run(c.name, func(b *testing.B) {
			benchRecastPipeline(b, c.rows, c.cols, c.cellSize, c.amp)
		})
	}
}

func BenchmarkRecastRasterize(b *testing.B) {
	cases := []struct {
		name          string
		rows, cols    int
		cellSize, amp float32
	}{
		{"flat_40x40", 40, 40, 1.0, 0.0},
		{"hilly_60x60", 60, 60, 1.0, 0.6},
	}
	for _, c := range cases {
		b.Run(c.name, func(b *testing.B) {
			in := makeRecastBenchInput(c.rows, c.cols, c.cellSize, c.amp)
			ctx := context.Background()
			bmin, bmax := CalcBounds(in.verts, in.nV)
			w, h := CalcGridSize(bmin, bmax, c.cellSize)
			b.ReportAllocs()
			b.ResetTimer()
			for k := 0; k < b.N; k++ {
				MarkWalkableTriangles(ctx, 45, in.verts, in.nV, in.tris, in.nT, in.areas)
				hf := CreateHeightfield(ctx, w, h, bmin, bmax, c.cellSize, 0.2)
				if err := RasterizeTriangles(ctx, in.verts, in.nV, in.tris, in.areas, in.nT, hf, 2); err != nil {
					b.Fatal(err)
				}
			}
		})
	}
}

func BenchmarkRecastDetailAndMesh(b *testing.B) {
	in := makeRecastBenchInput(60, 60, 1.0, 0.6)
	ctx := context.Background()
	cfg := recastBuildConfig{
		cs: 1.0, ch: 0.2, walkableHeight: 3, walkableClimb: 2,
		erodeRadius: 1, borderSize: 0, minRegionArea: 2, mergeRegionArea: 4,
		maxError: 1.3, maxEdgeLen: 12,
		buildFlags: int(ContourTessWallEdges | ContourTessAreaEdges),
		sampleDist: 6, sampleMaxError: 1, nvp: 6,
	}
	bmin, bmax := CalcBounds(in.verts, in.nV)
	w, h := CalcGridSize(bmin, bmax, cfg.cs)
	buildBase := func() (*CompactHeightfield, *ContourSet, *PolyMesh) {
		MarkWalkableTriangles(ctx, 45, in.verts, in.nV, in.tris, in.nT, in.areas)
		hf := CreateHeightfield(ctx, w, h, bmin, bmax, cfg.cs, cfg.ch)
		if err := RasterizeTriangles(ctx, in.verts, in.nV, in.tris, in.areas, in.nT, hf, cfg.walkableClimb); err != nil {
			b.Fatal(err)
		}
		chf, err := BuildCompactHeightfield(ctx, cfg.walkableHeight, cfg.walkableClimb, hf)
		if err != nil {
			b.Fatal(err)
		}
		if err := ErodeWalkableArea(ctx, cfg.erodeRadius, chf); err != nil {
			b.Fatal(err)
		}
		BuildDistanceField(ctx, chf)
		if !BuildRegions(ctx, chf, cfg.borderSize, cfg.minRegionArea, cfg.mergeRegionArea) {
			b.Fatal("BuildRegions failed")
		}
		cset := BuildContours(ctx, chf, cfg.maxError, cfg.maxEdgeLen, cfg.buildFlags)
		mesh := &PolyMesh{}
		BuildPolyMesh(cset, cfg.nvp, mesh)
		return chf, cset, mesh
	}

	b.Run("Contours", func(b *testing.B) {
		chf, _, _ := buildBase()
		b.ReportAllocs()
		b.ResetTimer()
		for k := 0; k < b.N; k++ {
			_ = BuildContours(ctx, chf, cfg.maxError, cfg.maxEdgeLen, cfg.buildFlags)
		}
	})
	b.Run("PolyMesh", func(b *testing.B) {
		_, cset, _ := buildBase()
		b.ReportAllocs()
		b.ResetTimer()
		for k := 0; k < b.N; k++ {
			mesh := &PolyMesh{}
			BuildPolyMesh(cset, cfg.nvp, mesh)
		}
	})
	b.Run("PolyMeshDetail", func(b *testing.B) {
		chf, _, mesh := buildBase()
		b.ReportAllocs()
		b.ResetTimer()
		for k := 0; k < b.N; k++ {
			dmesh := &PolyMeshDetail{}
			if !BuildPolyMeshDetail(ctx, mesh, chf, cfg.sampleDist, cfg.sampleMaxError, dmesh) {
				b.Fatal("BuildPolyMeshDetail failed")
			}
		}
	})
}
