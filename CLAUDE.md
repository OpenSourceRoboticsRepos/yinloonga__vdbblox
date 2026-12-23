# CLAUDE.md

Guidance for working with this repository (VDBblox, IROS 2023).

## What it is

An incremental TSDF + ESDF mapper on OpenVDB grids. One ROS 1 Noetic node, C++17, CPU only.

- `vdbblox_ros/app/run.cpp`: the node (`vdbblox_ros_node`); `launch/vdbblox.launch config_file_name:=<yaml>`.
- `src/VDBbloxNode.cpp`: wiring, and the service `/save_vdb_volume` (TSDF `.vdb` + mesh `.ply`).
- `src/core/TSDFMap.cpp`: cloud queue, normals (10 neighbours), voxel-grid filter, non-projective TSDF with
  the weight of the paper, sliding window, LRU cache of the voxels handed to the ESDF.
- `src/core/ESDFMap.cpp`: FIESTA-style insert / delete / update queues on a VDB grid; Morton codes as indices.
- `src/core/transform.cpp` (poses from tf or a topic, used) and `src/core/Transform.cpp` (older class): the two
  names differ only in case, so the repository needs a case-sensitive file system.
- `config/param/*.yaml`: Cow and Lady, MaiCity, Newer College, KITTI, MARSIM.
- `MARSIM/`: a copy of the simulator, for flying with the keyboard.

`.gitignore` contains `*.txt`, so no `CMakeLists.txt` was ever committed, neither here nor in `MARSIM/`.

## Docker

```bash
docker build --progress=plain -t osrr/yinloonga__vdbblox:demo .
docker run --rm -v <data>:/data -v <out>:/out osrr/yinloonga__vdbblox:demo
```

`<data>` must hold `cow_and_lady_gt.ply` (from `voxblox_cow_extras.zip`, https://doi.org/10.3929/ethz-b-000721636);
the first 1.5 GB of `data.bag` are downloaded there. Both folders must be writable by uid 1000.

- `docker/vdbblox_ros.cmake`: the missing `CMakeLists.txt`, copied into the package inside the image.
- `docker/vdbblox_eval.cpp`: the same node; at SIGINT it dumps both grids and the mesh, with the repository's
  marching cubes and with one that reads all eight corners.
- `docker/run_map.sh NAME BAG CONFIG [key=value ...]`: one run with parameter overrides.
- `docker/eval_maps.py GT PREFIX VOXEL TRUNC MIN_WEIGHT`: errors of a dumped map.
- `docker/filter_bag.py`, `docker/mai_to_bag.py`, `docker/unindex_bag.py`: data preparation.
- `docker/baselines/`: voxblox, FIESTA, VDB-EDT and Voxfield (from the Voxfield repository) on the same bags.

## Things to know

- `update_local: true` keeps only the TSDF of the last few key frames, and limits the ESDF to `update_range`
  around the sensor. With `false` the TSDF is global, but the ESDF is not propagated (`ESDFMap::isInRange`).
- The number of threads is the host's cores minus its load average (`tools/common.h`, `getMaxNumIdealThreads`).
- Coordinates must be positive (hence `offset_*`) and fit the 32-bit Morton code.
