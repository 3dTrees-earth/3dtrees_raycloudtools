# RayCloudTools for 3Dtrees.earth

This is a fork of [csiro-robotics/raycloudtools](https://github.com/csiro-robotics/raycloudtools),
developed by Thomas Lowe, Kazys Stepanas, Tim Devereux, Tom Hines and colleagues at CSIRO.
All credit for RayCloudTools and RayExtract belongs to them.
[3Dtrees.earth](https://3dtrees.earth) runs RayExtract on every uploaded forest point cloud
(TLS, MLS and ULS) on [Galaxy Europe](https://usegalaxy.eu). To run it unattended on thousands of very
different datasets, we added a few small changes. This branch, `3dtrees`, keeps each change as one
commit on top of the upstream code, so every difference to the original is easy to see.

## If you use this code, cite the original work

> Lowe, T., & Stepanas, K. (2021). RayCloudTools: A Concise Interface for Analysis and Manipulation of Ray Clouds. IEEE Access.

> Devereux, T., Lowe, T., Rivory, J., Reckziegel, R. B., Calders, K., Aryal, R. R., Eaton, G., Cooper, Z., Levick, S., Phinn, S., & Woodgate, W. (2026). RayExtract: A fast, scalable method for tree volume reconstruction from terrestrial laser scanning. Remote Sensing of Environment, 334, 115162. https://doi.org/10.1016/j.rse.2025.115162

The 3Dtrees.earth platform is described in [arXiv:2610.37803](https://arxiv.org/abs/2610.37803).

## Licence

RayCloudTools is licensed under the CSIRO Open Source Software Licence Agreement, see
[licence.txt](licence.txt). As that licence requires, our changes on this branch are made available
under the [BSD 3-Clause licence](http://opensource.org/licenses/BSD-3-Clause), and the CSIRO copyright
notice is kept.

## What we changed, and why

Base: upstream `main` at [`95ea388`](https://github.com/csiro-robotics/raycloudtools/commit/95ea388)
(18 April 2026).

| Commit | Change | Why |
|---|---|---|
| [`24bbf70`](https://github.com/3dTrees-earth/3dtrees_raycloudtools/commit/24bbf7095531417701657fde866e55451225c4dc), [`1315d33`](https://github.com/3dTrees-earth/3dtrees_raycloudtools/commit/1315d335cc9fcab65bc42469f404dffe616b2b9b) | Hannah Greven's workaround for [issue #48](https://github.com/csiro-robotics/raycloudtools/issues/48): `getRootsAndSegment` widens `box_max` slightly, so the highest point no longer indexes outside the height field. | `rayextract trees` crashed with `malloc(): invalid size` on some clouds. |
| [`a004c4a`](https://github.com/3dTrees-earth/3dtrees_raycloudtools/commit/a004c4a2c81a91986e05155510ff6fc8e8cda7da) | Terrain: the Pareto-front search skips octree subtrees that cannot contain a lower point, and the global diagnostic counters are gone. The nearest-neighbour search objects are freed as soon as they are no longer needed. | Same terrain mesh, but faster: 371 to 384 s instead of 512 to 681 s on a 10 cm ULS tile. Some jobs on large ULS clouds had run for over three hours on shared Galaxy resources. |
| [`5647f69`](https://github.com/3dTrees-earth/3dtrees_raycloudtools/commit/5647f6960e6f96ea555a709a8c27c7fb28e20575) | Segmentation: the neighbour search runs in batches and keeps only the indices. Distances are recomputed from the unchanged coordinates when an edge is visited. | Saves the full double-precision distance matrix (about 160 bytes per point). Results are identical. |
| [`5261e1e`](https://github.com/3dTrees-earth/3dtrees_raycloudtools/commit/5261e1ec9453117409c5a842e418ba9ae268925d) | LAS point formats without GPS time are read with a time of zero. | Many uploaded files have no GPS time. The input files are not changed. |
| [`b0a4493`](https://github.com/3dTrees-earth/3dtrees_raycloudtools/commit/b0a4493ba903d14a140153cba7b169ea64441a63) | Every face of the tree mesh PLY carries `tree_id`. The header records the ID scope and tree count. | Meshes, tree table rows and per-point tree IDs must refer to the same tree in the viewer and downloads. |
| [`395c668`](https://github.com/3dTrees-earth/3dtrees_raycloudtools/commit/395c66867bc9f6162975c5848b8c6281e0ace124) | `rayextract trees --instances ids.bin` takes per-point instance IDs from another segmentation, skips its own segmentation and fits one QSM per instance, in parallel (OpenMP), with identical results for any thread count. | Compare tree models across segmentation methods (e.g. SegmentAnyTree, ForestMamba) on the same data. |

## Releases

| Release | Code | Used in |
|---|---|---|
| [`3dtrees-1.2.4`](https://github.com/3dTrees-earth/3dtrees_raycloudtools/releases/tag/3dtrees-1.2.4) | up to `b0a4493` | 3Dtrees RayCloudTools 1.2.4, default processing on 3Dtrees.earth since 24 November 2026 |
| [`3dtrees-1.3.0`](https://github.com/3dTrees-earth/3dtrees_raycloudtools/releases/tag/3dtrees-1.3.0) | up to `395c668` | 3Dtrees RayCloudTools 1.3.0 (instance mode, not yet in production) |

Both are built into the Docker image
[`ghcr.io/3dtrees-earth/3dtrees_rct`](https://github.com/orgs/3dTrees-earth/packages/container/package/3dtrees_rct)
and run through the Galaxy tool
[`3dtrees_raycloudtools`](https://github.com/bgruening/galaxytools/tree/master/tools/3dtrees_raycloudtools).

## Upstream

We would like these changes to be useful beyond 3Dtrees.earth and are happy to open pull requests
upstream for any of them.
