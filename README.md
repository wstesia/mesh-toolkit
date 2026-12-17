# meshkit

C++17 library and command-line tools for triangle meshes:

- load and save STL (binary and ASCII) and OBJ
- volume, surface area, bounding box
- mesh checks: degenerate triangles, holes, non-manifold edges, flipped faces
- ray picking and wall thickness, using a BVH

## Build

```bash
cmake -S . -B build -G Ninja
cmake --build build
ctest --test-dir build
```

GoogleTest is downloaded if it isn't installed. Sanitizer build: `-DCMAKE_BUILD_TYPE=Debug -DMESHKIT_SANITIZE=ON`.

```bash
./build/meshgen torus 1000 1000 torus_2M.stl     # 2M-triangle test model
./build/meshinfo torus_2M.stl --pick 100 0.3 0.2 -1 0 0
./build/bench_pick                               # brute force vs BVH
./build/bench_load torus_2M.stl torus_2M.obj     # old loaders vs new loaders
```

## Numbers (M3 Pro, Release build)

Picking on 2M triangles: brute force about 8.4 ms per ray, BVH about 0.8 us. Building the BVH takes about 0.7 s.

Loading: the first version used iostreams and a `std::map` to weld vertices. Profiling with `sample`
showed most of the time in stream reading and parsing, and 7 million heap allocations for a binary
STL (6 million of them from building an error-message string for every vertex, even with no error).
After switching to one `fread`, `std::from_chars` and a flat hash table:

| file | before | after |
| --- | --- | --- |
| binary STL, 2M triangles | 877 ms | 60 ms |
| OBJ, 2M triangles | 1179 ms | 168 ms |
| ASCII STL, 500k triangles | 1539 ms | 216 ms |

The old loaders are in `bench/legacy_io.cpp`; `bench_load` also checks both give the same mesh.

## Notes

- Volume: sum of signed tetrahedra, taken relative to the bounding-box center to keep precision.
- Topology: count how many times each edge is used. Once = hole, 3+ = non-manifold, twice in the same direction = flipped face.
- Ray/triangle uses edge functions instead of Moller-Trumbore, because Moller-Trumbore let some rays slip through the shared edge between two triangles.
- BVH: surface area heuristic with 16 bins, nodes stored in one flat array.
- Wall thickness: from the picked point, cast a second ray inward along the face normal and measure the distance to the next surface.

## Limitations

- single-threaded
- no mesh repair (hole filling, re-orienting)
- OBJ materials, UVs and normals are ignored
- binary STL assumes a little-endian machine
