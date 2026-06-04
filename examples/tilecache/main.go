// TileCache dynamic obstacle example:
// 1. Create TileCache with walkable tile data
// 2. Build Detour NavMesh from tile cache
// 3. Add a dynamic obstacle and observe path changes
// 4. Remove the obstacle and verify path restoration
package main

import (
	"fmt"
	"math"

	"github.com/actfuns/recastnavigation/detour"
	"github.com/actfuns/recastnavigation/detour_tile_cache"
)

// simpleAlloc implements TileCacheAlloc
type simpleAlloc struct {
	bufs [][]uint8
}

func (a *simpleAlloc) Reset() { a.bufs = nil }
func (a *simpleAlloc) Alloc(size int) []uint8 {
	if size <= 0 {
		return nil
	}
	buf := make([]uint8, size)
	a.bufs = append(a.bufs, buf)
	return buf
}
func (a *simpleAlloc) Free(ptr []uint8) {}

// simpleCompressor implements TileCacheCompressor (passthrough, no compression)
type simpleCompressor struct{}

func (c *simpleCompressor) MaxCompressedSize(bufferSize int) int { return bufferSize }
func (c *simpleCompressor) Compress(buffer, compressed []uint8) (int, error) {
	return copy(compressed, buffer), nil
}
func (c *simpleCompressor) Decompress(compressed, buffer []uint8) (int, error) {
	return copy(buffer, compressed), nil
}

// simpleMeshProcess implements TileCacheMeshProcess
type simpleMeshProcess struct{}

func (m *simpleMeshProcess) Process(params *detour.NavMeshCreateParams, polyAreas []uint8, polyFlags []uint16) {
	for i := range polyAreas {
		if polyAreas[i] != detour_tile_cache.TileCacheNullArea {
			polyFlags[i] = 1
		}
	}
}

// createWalkableLayer creates a walkable tile layer of the given size
func createWalkableLayer(tx, ty, tlayer int32, size int, cs float32) (*detour_tile_cache.TileCacheLayerHeader, []uint8, []uint8, []uint8) {
	gridSize := size * size
	worldSize := float32(size) * cs // cs=0.3
	header := &detour_tile_cache.TileCacheLayerHeader{
		Magic:   detour_tile_cache.TileCacheMagic,
		Version: detour_tile_cache.TileCacheVersion,
		Tx:      tx, Ty: ty, Tlayer: tlayer,
		Bmin:  [3]float32{0, 0, 0},
		Bmax:  [3]float32{worldSize, 4, worldSize},
		Width: uint8(size), Height: uint8(size),
		Minx: 0, Maxx: uint8(size - 1),
		Miny: 0, Maxy: uint8(size - 1),
	}

	heights := make([]uint8, gridSize)
	areas := make([]uint8, gridSize)
	for y := 0; y < size; y++ {
		for x := 0; x < size; x++ {
			idx := y*size + x
			heights[idx] = 1
			areas[idx] = detour_tile_cache.TileCacheWalkableArea
		}
	}
	cons := computeCons(size, heights, areas, 5)
	return header, heights, areas, cons
}

func computeCons(size int, heights, areas []uint8, walkableClimb int) []uint8 {
	cons := make([]uint8, size*size)
	for y := 0; y < size; y++ {
		for x := 0; x < size; x++ {
			idx := y*size + x
			if areas[idx] == detour_tile_cache.TileCacheNullArea {
				continue
			}
			var c uint8
			if x > 0 {
				nidx := y*size + (x - 1)
				if areas[nidx] != detour_tile_cache.TileCacheNullArea && absDiff(int(heights[idx]), int(heights[nidx])) <= walkableClimb {
					c |= 1 << 0
				}
			}
			if y > 0 {
				nidx := (y-1)*size + x
				if areas[nidx] != detour_tile_cache.TileCacheNullArea && absDiff(int(heights[idx]), int(heights[nidx])) <= walkableClimb {
					c |= 1 << 3
				}
			}
			if x < size-1 {
				nidx := y*size + (x + 1)
				if areas[nidx] != detour_tile_cache.TileCacheNullArea && absDiff(int(heights[idx]), int(heights[nidx])) <= walkableClimb {
					c |= 1 << 2
				}
			}
			if y < size-1 {
				nidx := (y+1)*size + x
				if areas[nidx] != detour_tile_cache.TileCacheNullArea && absDiff(int(heights[idx]), int(heights[nidx])) <= walkableClimb {
					c |= 1 << 1
				}
			}
			cons[idx] = c
		}
	}
	return cons
}

func absDiff(a, b int) int {
	if a > b {
		return a - b
	}
	return b - a
}

// doFindPath runs a complete pathfinding query and returns waypoints
// Returns error if the path is blocked or incomplete (partial result)
func doFindPath(query *detour.NavMeshQuery, start, end [3]float32, filter *detour.QueryFilter) ([]float32, error) {
	halfExtents := [3]float32{2, 4, 2}
	startRef, startPt, err := query.FindNearestPoly(start, halfExtents, filter)
	if err != nil || startRef == 0 {
		return nil, fmt.Errorf("start not found: %v", err)
	}
	endRef, endPt, err := query.FindNearestPoly(end, halfExtents, filter)
	if err != nil || endRef == 0 {
		return nil, fmt.Errorf("end not found: %v", err)
	}
	pathBuf := make([]detour.PolyRef, 4096)
	npath, err := query.FindPath(startRef, endRef, startPt, endPt, filter, pathBuf)
	if err != nil {
		return nil, fmt.Errorf("pathfinding failed: %v", err)
	}
	if npath == 0 {
		return nil, fmt.Errorf("no path found")
	}
	// Verify the path actually reaches the end poly (not a partial result)
	if pathBuf[npath-1] != endRef {
		return nil, fmt.Errorf("path blocked (partial result)")
	}
	straightPath := make([]float32, 4096*3)
	straightFlags := make([]uint8, 4096)
	straightRefs := make([]detour.PolyRef, 4096)
	nstraight, err := query.FindStraightPath(startPt, endPt, pathBuf[:npath], npath,
		straightPath, straightFlags, straightRefs, 4096, 0)
	if err != nil {
		return nil, fmt.Errorf("straight path failed: %v", err)
	}
	return straightPath[:nstraight*3], nil
}

func main() {
	fmt.Println("=== RecastNavigation Go - TileCache Dynamic Obstacles ===")
	fmt.Println()

	// 1. Initialize TileCache
	fmt.Println("Step 1: Initialize TileCache")
	params := &detour_tile_cache.TileCacheParams{
		Orig:                   [3]float32{0, 0, 0},
		Cs:                     0.3,
		Ch:                     0.2,
		Width:                  20,
		Height:                 20,
		WalkableHeight:         2.0,
		WalkableRadius:         0.6,
		WalkableClimb:          1.0,
		MaxSimplificationError: 1.3,
		MaxTiles:               32,
		MaxObstacles:           64,
	}
	fmt.Printf("  cs=%.1f ch=%.1f maxTiles=%d maxObstacles=%d\n",
		params.Cs, params.Ch, params.MaxTiles, params.MaxObstacles)

	tc := detour_tile_cache.NewTileCache()
	err := tc.Init(params, &simpleAlloc{}, &simpleCompressor{}, &simpleMeshProcess{})
	if err != nil {
		fmt.Printf("  FAIL: TileCache.Init - %v\n", err)
		return
	}
	fmt.Println("  OK: TileCache initialized")
	fmt.Println()

	// 2. Build compressed tile data and add tile
	fmt.Println("Step 2: Build compressed tile data")
	header, heights, areas, cons := createWalkableLayer(0, 0, 0, 20, params.Cs)
	fmt.Printf("  tile: (%d,%d) layer=%d size=%dx%d\n",
		header.Tx, header.Ty, header.Tlayer, header.Width, header.Height)

	comp := &simpleCompressor{}
	data, dataSize, err := detour_tile_cache.BuildTileCacheLayer(comp, header, heights, areas, cons)
	if err != nil {
		fmt.Printf("  FAIL: BuildTileCacheLayer - %v\n", err)
		return
	}
	fmt.Printf("  raw: %d bytes, compressed: %d bytes\n",
		len(heights)+len(areas)+len(cons), dataSize)

	tileRef, err := tc.AddTile(data, dataSize, 0)
	if err != nil {
		fmt.Printf("  FAIL: AddTile - %v\n", err)
		return
	}
	fmt.Printf("  OK: tile added, ref=%d\n", tileRef)
	fmt.Println()

	// 3. Initialize NavMesh and build tile
	fmt.Println("Step 3: Build Detour NavMesh")
	tileSize := float32(20) * params.Cs
	nav := &detour.NavMesh{}
	err = nav.Init(&detour.NavMeshParams{
		Orig:       params.Orig,
		TileWidth:  tileSize,
		TileHeight: tileSize,
		MaxTiles:   32,
		MaxPolys:   4096,
	})
	if err != nil {
		fmt.Printf("  FAIL: NavMesh.Init - %v\n", err)
		return
	}
	err = tc.BuildNavMeshTile(tileRef, nav)
	if err != nil {
		fmt.Printf("  FAIL: BuildNavMeshTile - %v\n", err)
		return
	}
	fmt.Println("  OK: NavMesh tile built")
	fmt.Println()

	// 4. Create query
	fmt.Println("Step 4: Create query")
	query := detour.NewNavMeshQuery()
	err = query.Init(nav, 4096)
	if err != nil {
		fmt.Printf("  FAIL: NavMeshQuery.Init - %v\n", err)
		return
	}
	filter := &detour.QueryFilter{}
	filter.IncludeFlags = 0xffff
	for i := range filter.AreaCost {
		filter.AreaCost[i] = 1.0
	}
	fmt.Println("  OK: query created")
	fmt.Println()

	// 5. Pathfinding before obstacle
	fmt.Println("Step 5: Pathfinding before obstacle")
	startPos := [3]float32{1.5, 0, 1.5}
	endPos := [3]float32{5.5, 0, 5.5}

	pathBefore, err := doFindPath(query, startPos, endPos, filter)
	if err != nil {
		fmt.Printf("  FAIL: %v\n", err)
		return
	}
	npos := len(pathBefore) / 3
	fmt.Printf("  found path: %d waypoints\n", npos)
	totalLen := float32(0)
	for i := 0; i < npos; i++ {
		label := ""
		switch i {
		case 0:
			label = "(start)"
		case npos - 1:
			label = "(end)"
		}
		fmt.Printf("    [%d] (%.2f, %.2f, %.2f) %s\n",
			i, pathBefore[i*3], pathBefore[i*3+1], pathBefore[i*3+2], label)
		if i > 0 {
			dx := pathBefore[i*3] - pathBefore[(i-1)*3]
			dy := pathBefore[i*3+1] - pathBefore[(i-1)*3+1]
			dz := pathBefore[i*3+2] - pathBefore[(i-1)*3+2]
			totalLen += float32(math.Sqrt(float64(dx*dx + dy*dy + dz*dz)))
		}
	}
	fmt.Printf("  path length: %.2f\n", totalLen)
	fmt.Println()

	// 6. Add dynamic obstacle - a wall that bisects the walkable area
	fmt.Println("Step 6: Add dynamic obstacle (box wall)")
	// 1-cell-thick wall at x=3 spanning z=0..6, splitting the tile in two
	halfCell := params.Cs / 2
	wallX := float32(3.0)
	obRef, err := tc.AddBoxObstacle(
		[3]float32{wallX - halfCell, 0, 0},
		[3]float32{wallX + halfCell, 4, 6},
	)
	if err != nil {
		fmt.Printf("  FAIL: AddBoxObstacle - %v\n", err)
		return
	}
	fmt.Printf("  wall at x=%.1f (z=0..6, width=%.2f), ref=%d\n",
		wallX, params.Cs, obRef)
	fmt.Println()

	// 7. Update tile cache
	fmt.Println("Step 7: Update tile cache (rebuild affected tiles)")
	for {
		done, err := tc.Update(1.0, nav)
		if err != nil {
			fmt.Printf("  FAIL: Update - %v\n", err)
			return
		}
		fmt.Print(".")
		if done {
			break
		}
	}
	fmt.Println("\n  OK: tiles rebuilt")
	fmt.Println()

	// 8. Pathfinding after obstacle
	fmt.Println("Step 8: Pathfinding after obstacle")
	pathAfter, err := doFindPath(query, startPos, endPos, filter)
	if err != nil {
		fmt.Printf("  INFO: cross-wall path blocked: %v\n", err)
		fmt.Println("  verifying same-side path still works...")
		sameSide := [3]float32{1.5, 0, 4.5}
		sameSideEnd := [3]float32{1.5, 0, 1.5}
		if _, err := doFindPath(query, sameSide, sameSideEnd, filter); err != nil {
			fmt.Printf("  FAIL: same-side path also blocked: %v\n", err)
		} else {
			fmt.Println("  OK: same-side path still works (tile split correctly)")
		}
	} else {
		npos2 := len(pathAfter) / 3
		fmt.Printf("  path still crosses the wall: %d waypoints (unexpected)\n", npos2)
	}
	fmt.Println()

	// 9. Remove obstacle
	fmt.Println("Step 9: Remove obstacle")
	err = tc.RemoveObstacle(obRef)
	if err != nil {
		fmt.Printf("  FAIL: RemoveObstacle - %v\n", err)
		return
	}
	fmt.Println("  obstacle removed, rebuilding...")
	for {
		done, err := tc.Update(1.0, nav)
		if err != nil {
			fmt.Printf("  FAIL: Update - %v\n", err)
			return
		}
		fmt.Print(".")
		if done {
			break
		}
	}
	fmt.Println("\n  OK: tiles restored")
	fmt.Println()

	// 10. Verify path restoration
	fmt.Println("Step 10: Verify path restoration")
	pathRestored, err := doFindPath(query, startPos, endPos, filter)
	if err != nil {
		fmt.Printf("  WARN: still blocked after removal: %v\n", err)
	} else {
		npos3 := len(pathRestored) / 3
		restoredLen := float32(0)
		for i := 0; i < npos3; i++ {
			fmt.Printf("    [%d] (%.2f, %.2f, %.2f)\n",
				i, pathRestored[i*3], pathRestored[i*3+1], pathRestored[i*3+2])
			if i > 0 {
				dx := pathRestored[i*3] - pathRestored[(i-1)*3]
				dz := pathRestored[i*3+2] - pathRestored[(i-1)*3+2]
				restoredLen += float32(math.Sqrt(float64(dx*dx + dz*dz)))
			}
		}
		match := npos3 == npos
		if match {
			for i := 0; i < npos3; i++ {
				dx := pathBefore[i*3] - pathRestored[i*3]
				dz := pathBefore[i*3+2] - pathRestored[i*3+2]
				if dx*dx+dz*dz > 0.01 {
					match = false
					break
				}
			}
		}
		if match {
			fmt.Println("  OK: path restored to original")
		} else {
			fmt.Println("  OK: path restored (slightly different routing)")
		}
		fmt.Printf("  path length: %.2f\n", restoredLen)
	}
	fmt.Println()
	fmt.Println("=== DONE ===")
}
