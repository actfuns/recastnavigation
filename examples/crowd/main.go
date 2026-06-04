// Crowd simulation example:
// 1. Create a 10x10 grid navigation mesh
// 2. Add 8 agents with different start/target positions
// 3. Run 200 frames of simulation
package main

import (
	"fmt"
	"math"

	"github.com/actfuns/recastnavigation/detour"
	"github.com/actfuns/recastnavigation/detour_crowd"
)

// buildNavMesh creates a 10x10 grid navigation mesh
func buildNavMesh() *detour.NavMeshQuery {
	const gridSize = 10
	const stride = gridSize + 1

	verts := make([]uint16, 0, stride*stride*3)
	for z := 0; z <= gridSize; z++ {
		for x := 0; x <= gridSize; x++ {
			verts = append(verts, uint16(x), 0, uint16(z))
		}
	}

	const boundaryMask uint16 = 0x800f
	polys := make([]uint16, 0, gridSize*gridSize*12)
	flags := make([]uint16, 0, gridSize*gridSize)
	areas := make([]uint8, 0, gridSize*gridSize)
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
		Bmax:           [3]float32{float32(gridSize), 1, float32(gridSize)},
	}

	data, _, ok := detour.CreateNavMeshData(params)
	if !ok || data == nil {
		panic("CreateNavMeshData failed")
	}

	nav := &detour.NavMesh{}
	if err := nav.Init(&detour.NavMeshParams{
		Orig:       [3]float32{0, 0, 0},
		TileWidth:  float32(gridSize),
		TileHeight: float32(gridSize),
		MaxTiles:   2,
		MaxPolys:   4096,
	}); err != nil {
		panic(fmt.Sprintf("NavMesh.Init failed: %v", err))
	}

	if _, err := nav.AddTile(data, 0, 0); err != nil {
		panic(fmt.Sprintf("NavMesh.AddTile failed: %v", err))
	}

	q := detour.NewNavMeshQuery()
	if err := q.Init(nav, 4096); err != nil {
		panic(fmt.Sprintf("NavMeshQuery.Init failed: %v", err))
	}
	return q
}

func main() {
	fmt.Println("=== RecastNavigation Go - Crowd Simulation ===")
	fmt.Println()

	// 1. Build navigation mesh
	fmt.Println("Step 1: Build 10x10 navigation mesh")
	navQuery := buildNavMesh()
	fmt.Println("  OK: NavMesh ready")
	fmt.Println()

	// 2. Verify path connectivity
	fmt.Println("Step 2: Verify path connectivity")
	filter := &detour.QueryFilter{}
	filter.IncludeFlags = 0xffff
	halfExtents := [3]float32{2, 4, 2}

	startRef, startNearest, err := navQuery.FindNearestPoly(
		[3]float32{1, 0, 1}, halfExtents, filter)
	if err != nil || startRef == 0 {
		fmt.Println("  FAIL: no polygon near start")
		return
	}
	endRef, endNearest, err := navQuery.FindNearestPoly(
		[3]float32{9, 0, 9}, halfExtents, filter)
	if err != nil || endRef == 0 {
		fmt.Println("  FAIL: no polygon near end")
		return
	}
	fmt.Printf("  start ref=%d, end ref=%d\n", startRef, endRef)

	pathBuf := make([]detour.PolyRef, 4096)
	npath, err := navQuery.FindPath(startRef, endRef, startNearest, endNearest, filter, pathBuf)
	if err != nil || npath == 0 {
		fmt.Println("  FAIL: unreachable")
		return
	}
	fmt.Printf("  OK: path found (%d polys)\n", npath)

	fmt.Println()

	// 3. Create crowd system
	fmt.Println("Step 3: Create crowd system")
	crowd := detour_crowd.NewCrowd()
	if !crowd.Init(16, 0.6, navQuery) {
		fmt.Println("  FAIL: Crowd.Init")
		return
	}
	crowd.SetFilter(0, filter)
	fmt.Println("  OK: crowd initialized (max 16 agents)")
	fmt.Println()

	// 4. Add agents
	fmt.Println("Step 4: Add 8 agents")

	type agentDef struct {
		name   string
		sx, sz float32
		ex, ez float32
		idx    int
	}

	agents := []agentDef{
		{name: "Agent-A", sx: 1, sz: 1, ex: 9, ez: 9},
		{name: "Agent-B", sx: 1, sz: 3, ex: 9, ez: 5},
		{name: "Agent-C", sx: 1, sz: 5, ex: 9, ez: 3},
		{name: "Agent-D", sx: 1, sz: 7, ex: 9, ez: 1},
		{name: "Agent-E", sx: 1, sz: 9, ex: 9, ez: 9},
		{name: "Agent-F", sx: 3, sz: 1, ex: 5, ez: 9},
		{name: "Agent-G", sx: 5, sz: 1, ex: 3, ez: 9},
		{name: "Agent-H", sx: 7, sz: 1, ex: 1, ez: 9},
	}

	agentParams := &detour_crowd.CrowdAgentParams{
		Radius:                0.5,
		Height:                2.0,
		MaxAcceleration:       8.0,
		MaxSpeed:              3.5,
		CollisionQueryRange:   6,
		PathOptimizationRange: 10,
		SeparationWeight:      3.0,
		UpdateFlags:           detour_crowd.CrowdOptimizeVis | detour_crowd.CrowdOptimizeTopo | detour_crowd.CrowdObstacleAvoidance | detour_crowd.CrowdSeparation | detour_crowd.CrowdAnticipateTurns,
		ObstacleAvoidanceType: 0,
		QueryFilterType:       0,
	}

	activeCount := 0
	for i := range agents {
		a := &agents[i]
		_, startNearest, err := navQuery.FindNearestPoly(
			[3]float32{a.sx, 0, a.sz}, halfExtents, filter)
		if err != nil || startNearest == [3]float32{} {
			fmt.Printf("  WARN: %s: start not available\n", a.name)
			continue
		}

		endRef, endNearest, err := navQuery.FindNearestPoly(
			[3]float32{a.ex, 0, a.ez}, halfExtents, filter)
		if err != nil || endRef == 0 {
			fmt.Printf("  WARN: %s: end not available\n", a.name)
			continue
		}

		idx := crowd.AddAgent(startNearest, agentParams)
		if idx < 0 {
			fmt.Printf("  WARN: %s: AddAgent failed\n", a.name)
			continue
		}

		if !crowd.RequestMoveTarget(idx, endRef, endNearest) {
			fmt.Printf("  WARN: %s: RequestMoveTarget failed\n", a.name)
			crowd.RemoveAgent(idx)
			continue
		}

		a.idx = idx
		activeCount++
		dx := a.ex - a.sx
		dz := a.ez - a.sz
		dist := float32(math.Sqrt(float64(dx*dx + dz*dz)))
		fmt.Printf("  %s: (%.0f,%.0f)->(%.0f,%.0f) dist=%.1f\n",
			a.name, a.sx, a.sz, a.ex, a.ez, dist)
	}
	fmt.Printf("  %d agents added\n", activeCount)
	fmt.Println()

	// 5. Run simulation
	fmt.Println("Step 5: Run simulation (200 frames, dt=1/60)")

	const totalFrames = 200
	const dt = 1.0 / 60.0

	for frame := 1; frame <= totalFrames; frame++ {
		crowd.Update(dt, nil)

		if frame == 50 || frame == 100 || frame == 150 || frame == 200 {
			active := 0
			for _, a := range agents {
				ag := crowd.GetAgent(a.idx)
				if ag != nil && ag.IsActive() {
					active++
				}
			}
			ref, _, _ := navQuery.FindNearestPoly([3]float32{5, 0, 5}, halfExtents, filter)
			fmt.Printf("  frame %3d: active=%d/%d mesh=%v\n",
				frame, active, activeCount, ref != 0)
		}
	}
	fmt.Println()

	// 6. Final report
	fmt.Println("Step 6: Results")
	activeCount = 0
	for _, a := range agents {
		ag := crowd.GetAgent(a.idx)
		if ag == nil {
			continue
		}
		if ag.IsActive() {
			activeCount++
		}
		ref, _, _ := navQuery.FindNearestPoly(
			[3]float32{a.ex, 0, a.ez}, halfExtents, filter)
		fmt.Printf("  %s: active=%v target_reachable=%v\n",
			a.name, ag.IsActive(), ref != 0)
	}
	fmt.Println()
	fmt.Printf("  %d/%d agents active after %d frames\n", activeCount, activeCount, totalFrames)
	fmt.Println("  DONE")
}
