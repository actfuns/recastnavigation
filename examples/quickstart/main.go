// A complete recastnavigation quickstart example:
// 1. Generate test geometry (flat plane)
// 2. Build navmesh using recast pipeline
// 3. Pathfinding with detour (A*, raycast, query)
package main

import (
	"context"
	"fmt"
	"math"

	"github.com/actfuns/recastnavigation/detour"
	"github.com/actfuns/recastnavigation/recast"
)

// generateTestScene creates a 12x12 grid plane (288 triangles).
// All triangles face upward (CCW winding when viewed from +Y),
// so MarkWalkableTriangles correctly identifies them as walkable.
func generateTestScene() (verts []float32, nVerts int, tris []int, nTris int) {
	const size = 12
	for z := 0; z <= size; z++ {
		for x := 0; x <= size; x++ {
			verts = append(verts, float32(x), 0, float32(z))
		}
	}
	for z := 0; z < size; z++ {
		for x := 0; x < size; x++ {
			idx := z*(size+1) + x
			// Split each quad along the diagonal from the first vertex
			// to the opposite vertex (idx -> idx+size+2). This ensures
			// both triangles have normals pointing upward (+Y).
			tris = append(tris,
				idx, idx+size+2, idx+1,
				idx, idx+size+1, idx+size+2,
			)
		}
	}
	return verts, (size + 1) * (size + 1), tris, size * size * 2
}

func reportErr(stage string, err error) {
	if err != nil {
		fmt.Printf("  FAIL: %s - %v\n", stage, err)
	} else {
		fmt.Printf("  OK: %s\n", stage)
	}
}

func main() {
	fmt.Println("=== RecastNavigation Go - Quickstart ===")
	fmt.Println()

	// 1. Generate test geometry
	fmt.Println("Step 1: Generate test geometry")
	verts, nVerts, tris, nTris := generateTestScene()
	fmt.Printf("  vertices: %d, triangles: %d\n", nVerts, nTris)
	fmt.Println()

	// 2. Configure Recast build params
	fmt.Println("Step 2: Configure build parameters")
	bmin, bmax := recast.CalcBounds(verts, nVerts)
	cs, ch := float32(0.3), float32(0.2)
	w, h := recast.CalcGridSize(bmin, bmax, cs)
	fmt.Printf("  bounds: (%.1f,%.1f,%.1f)-(%.1f,%.1f,%.1f)\n",
		bmin[0], bmin[1], bmin[2], bmax[0], bmax[1], bmax[2])
	fmt.Printf("  grid: %dx%d (cs=%.1f, ch=%.1f)\n", w, h, cs, ch)

	cfg := &recast.Config{
		Width:                  w,
		Height:                 h,
		Cs:                     cs,
		Ch:                     ch,
		Bmin:                   bmin,
		Bmax:                   bmax,
		WalkableSlopeAngle:     45,
		WalkableHeight:         2,
		WalkableClimb:          1,
		WalkableRadius:         1,
		MaxEdgeLen:             12,
		MaxSimplificationError: 1.3,
		MinRegionArea:          8,
		MergeRegionArea:        20,
		MaxVertsPerPoly:        6,
		DetailSampleDist:       6,
		DetailSampleMaxError:   1,
	}
	fmt.Println()

	// 3. Build heightfield and rasterize
	fmt.Println("Step 3: Build heightfield and rasterize triangles")
	ctx := context.Background()
	solid := recast.CreateHeightfield(ctx, cfg.Width, cfg.Height, cfg.Bmin, cfg.Bmax, cfg.Cs, cfg.Ch)

	triAreas := make([]uint8, nTris)
	recast.MarkWalkableTriangles(ctx, cfg.WalkableSlopeAngle, verts, nVerts, tris, nTris, triAreas)

	err := recast.RasterizeTriangles(ctx, verts, nVerts, tris, triAreas, nTris, solid, cfg.WalkableClimb)
	reportErr("RasterizeTriangles", err)
	if err != nil {
		return
	}
	recast.FilterLowHangingWalkableObstacles(ctx, cfg.WalkableClimb, solid)
	recast.FilterLedgeSpans(ctx, cfg.WalkableHeight, cfg.WalkableClimb, solid)
	recast.FilterWalkableLowHeightSpans(ctx, cfg.WalkableHeight, solid)
	fmt.Printf("  span count: %d\n", recast.HeightFieldSpanCount(ctx, solid))
	fmt.Println()

	// 4. Build compact heightfield
	fmt.Println("Step 4: Build compact heightfield")
	chf, err := recast.BuildCompactHeightfield(ctx, cfg.WalkableHeight, cfg.WalkableClimb, solid)
	reportErr("BuildCompactHeightfield", err)
	if err != nil {
		return
	}
	fmt.Printf("  compact: %dx%d, %d spans\n", chf.Width, chf.Height, chf.SpanCount)
	fmt.Println()

	// 5. Partition into regions
	fmt.Println("Step 5: Partition into regions")
	err = recast.ErodeWalkableArea(ctx, cfg.WalkableRadius, chf)
	reportErr("ErodeWalkableArea", err)
	if err != nil {
		return
	}
	recast.BuildDistanceField(ctx, chf)
	fmt.Printf("  max distance: %d\n", chf.MaxDistance)

	if !recast.BuildRegions(ctx, chf, 0, cfg.MinRegionArea, cfg.MergeRegionArea) {
		fmt.Println("  FAIL: BuildRegions")
		return
	}
	regionSet := make(map[uint16]bool)
	for i := 0; i < chf.SpanCount; i++ {
		reg := chf.Spans[i].Reg
		if reg != 0 && reg&0x8000 == 0 {
			regionSet[reg] = true
		}
	}
	fmt.Printf("  regions: %d\n", len(regionSet))
	fmt.Println()

	// 6. Build contours
	fmt.Println("Step 6: Build contours")
	cset := recast.BuildContours(ctx, chf, cfg.MaxSimplificationError, cfg.MaxEdgeLen,
		int(recast.ContourTessWallEdges|recast.ContourTessAreaEdges))
	if cset == nil || cset.Nconts == 0 {
		fmt.Println("  FAIL: BuildContours returned nil or empty")
		return
	}
	fmt.Printf("  contours: %d\n", cset.Nconts)
	fmt.Println()

	// 7. Build polygon mesh
	fmt.Println("Step 7: Build polygon mesh")
	mesh := &recast.PolyMesh{}
	recast.BuildPolyMesh(cset, cfg.MaxVertsPerPoly, mesh)
	fmt.Printf("  polys: %d, verts: %d\n", mesh.Npolys, mesh.Nverts)
	for i := 0; i < mesh.Npolys; i++ {
		mesh.Flags[i] = 0x01
	}
	fmt.Println()

	// 8. Build detail mesh
	fmt.Println("Step 8: Build detail mesh")
	dmesh := &recast.PolyMeshDetail{}
	if !recast.BuildPolyMeshDetail(ctx, mesh, chf, cfg.DetailSampleDist, cfg.DetailSampleMaxError, dmesh) {
		fmt.Println("  WARN: BuildPolyMeshDetail returned false")
	}
	fmt.Printf("  meshes: %d, detail verts: %d, detail tris: %d\n",
		dmesh.Nmeshes, dmesh.Nverts, dmesh.Ntris)
	fmt.Println()

	// 9. Build Detour navmesh
	fmt.Println("Step 9: Build Detour navmesh")
	navCreateParams := &detour.NavMeshCreateParams{
		Verts:          mesh.Verts,
		VertCount:      mesh.Nverts,
		Polys:          mesh.Polys,
		PolyAreas:      mesh.Areas,
		PolyFlags:      mesh.Flags,
		PolyCount:      mesh.Npolys,
		Nvp:            mesh.Nvp,
		WalkableHeight: float32(cfg.WalkableHeight) * cfg.Ch,
		WalkableRadius: float32(cfg.WalkableRadius) * cfg.Cs,
		WalkableClimb:  float32(cfg.WalkableClimb) * cfg.Ch,
		Cs:             cfg.Cs,
		Ch:             cfg.Ch,
		BuildBvTree:    true,
		Bmin:           mesh.Bmin,
		Bmax:           mesh.Bmax,
	}
	if dmesh.Nmeshes > 0 {
		navCreateParams.DetailMeshes = dmesh.Meshes
		navCreateParams.DetailVerts = dmesh.Verts
		navCreateParams.DetailVertsCount = dmesh.Nverts
		navCreateParams.DetailTris = dmesh.Tris
		navCreateParams.DetailTriCount = dmesh.Ntris
	}
	data, dataSize, ok := detour.CreateNavMeshData(navCreateParams)
	if !ok || data == nil {
		fmt.Println("  FAIL: CreateNavMeshData")
		return
	}
	fmt.Printf("  navmesh data: %d bytes\n", dataSize)

	nav := &detour.NavMesh{}
	err = nav.Init(&detour.NavMeshParams{
		Orig:       cfg.Bmin,
		TileWidth:  12,
		TileHeight: 12,
		MaxTiles:   2,
		MaxPolys:   4096,
	})
	reportErr("NavMesh.Init", err)
	if err != nil {
		return
	}
	_, err = nav.AddTile(data, 0, 0)
	reportErr("NavMesh.AddTile", err)
	if err != nil {
		return
	}
	fmt.Println()

	// 10. Create query
	fmt.Println("Step 10: Create query")
	query := detour.NewNavMeshQuery()
	err = query.Init(nav, 4096)
	reportErr("NavMeshQuery.Init", err)
	if err != nil {
		return
	}
	filter := &detour.QueryFilter{}
	filter.IncludeFlags = 0xffff
	filter.ExcludeFlags = 0
	for i := range filter.AreaCost {
		filter.AreaCost[i] = 1.0
	}
	fmt.Println()

	// 11. Pathfinding
	fmt.Println("Step 11: Pathfinding tests")

	halfExtents := [3]float32{2, 4, 2}
	startRef, startPt, err := query.FindNearestPoly(
		[3]float32{1, 0, 1}, halfExtents, filter)
	if err != nil || startRef == 0 {
		fmt.Printf("  FAIL: start not found: %v\n", err)
		return
	}
	fmt.Printf("  start: (%.2f, %.2f, %.2f) ref=%d\n",
		startPt[0], startPt[1], startPt[2], startRef)

	endRef, endPt, err := query.FindNearestPoly(
		[3]float32{11, 0, 11}, halfExtents, filter)
	if err != nil || endRef == 0 {
		fmt.Printf("  FAIL: end not found: %v\n", err)
		return
	}
	fmt.Printf("  end: (%.2f, %.2f, %.2f) ref=%d\n",
		endPt[0], endPt[1], endPt[2], endRef)

	// A* pathfinding
	fmt.Println("  -- A* (FindPath) --")
	path := make([]detour.PolyRef, 4096)
	npath, err := query.FindPath(startRef, endRef, startPt, endPt, filter, path)
	if err != nil || npath == 0 {
		fmt.Printf("  FAIL: %v\n", err)
		return
	}
	fmt.Printf("  path polys: %d\n", npath)

	// Straight path
	fmt.Println("  -- Straight path (FindStraightPath) --")
	straightPath := make([]float32, 4096*3)
	straightFlags := make([]uint8, 4096)
	straightRefs := make([]detour.PolyRef, 4096)
	nstraight, err := query.FindStraightPath(
		startPt, endPt, path, npath,
		straightPath, straightFlags, straightRefs, 4096, 0)
	if err != nil {
		fmt.Printf("  FAIL: %v\n", err)
		return
	}
	fmt.Printf("  waypoints: %d\n", nstraight)
	for i := 0; i < nstraight; i++ {
		fmt.Printf("    [%2d] (%.2f, %.2f, %.2f)\n",
			i, straightPath[i*3], straightPath[i*3+1], straightPath[i*3+2])
	}

	// Raycast
	fmt.Println("  -- Raycast --")
	hit := &detour.RaycastHit{}
	err = query.Raycast(startRef, startPt, [3]float32{6, 0, 6}, filter, 0, 0, hit)
	if err != nil {
		fmt.Printf("  WARN: %v\n", err)
	} else if hit.T > 1 {
		fmt.Println("  clear shot, no obstacles")
	} else {
		fmt.Printf("  hit at t=%.3f\n", hit.T)
	}

	// Query polys around circle
	fmt.Println("  -- FindPolysAroundCircle --")
	resultRef := make([]detour.PolyRef, 256)
	resultParent := make([]detour.PolyRef, 256)
	resultCost := make([]float32, 256)
	ncircle, err := query.FindPolysAroundCircle(
		startRef, startPt, 5.0, filter,
		resultRef, resultParent, resultCost, 256)
	if err != nil {
		fmt.Printf("  WARN: %v\n", err)
	} else {
		fmt.Printf("  %d polys within radius 5.0\n", ncircle)
	}
	fmt.Println()

	// Summary
	totalLen := float32(0)
	for i := 1; i < nstraight; i++ {
		dx := straightPath[i*3] - straightPath[(i-1)*3]
		dy := straightPath[i*3+1] - straightPath[(i-1)*3+1]
		dz := straightPath[i*3+2] - straightPath[(i-1)*3+2]
		totalLen += float32(math.Sqrt(float64(dx*dx + dy*dy + dz*dz)))
	}

	fmt.Println("=== Summary ===")
	fmt.Printf("  geometry:  %d verts, %d tris\n", nVerts, nTris)
	fmt.Printf("  polymesh:  %d polys, %d verts\n", mesh.Npolys, mesh.Nverts)
	fmt.Printf("  waypoints: %d, total length: %.1f\n", nstraight, totalLen)
	fmt.Println("  DONE")
}
