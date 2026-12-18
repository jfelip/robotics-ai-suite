# Food meshes

Apple and banana meshes for the simulation scenes. Both are CC0 1.0 models from
[Poly Haven](https://polyhaven.com); the license text is in
[LICENSE.txt](LICENSE.txt).

| Asset  | Source                                                | Author           |
| ------ | ----------------------------------------------------- | ---------------- |
| apple  | https://polyhaven.com/a/food_apple_01 (1k glTF)       | Oliver Harries   |
| banana | https://polyhaven.com/a/bananas (1k glTF, `mesh.011`) | Alexander Shulha |

[prepare_food_assets.py](prepare_food_assets.py) converts the downloaded glTF
packages. The meshes are Z-up and centred on their bounding box, the convention
of the object catalog in `object-manipulation-primitives`. The apple is scaled
to 8 cm and the banana to 18 cm. Collision geometry is convex: one hull for the
apple and three for the banana.

The apple texture is area-averaged to 64 px (`APPLE_TEXTURE_PIXELS`). At the cameras'
resolution the apple is about 25 px across, and the 1k texture aliases into speckle there.

The cup (`../cup`) and the teal bowl (`panda_umi_description`) are separate
assets; their frames are at the base of the object, not at the centre.
