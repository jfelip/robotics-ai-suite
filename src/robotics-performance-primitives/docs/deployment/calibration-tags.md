# AprilTag calibration targets

`online-calibration` (`online_camera_calibration_node`) estimates the extrinsic transform
(`base_frame_id -> <role>_link`) of each exterior camera from fixed AprilTag targets on the table.
You can either print the reference `tag36h11` targets (IDs `10` and `11`) shipped in this
repository or onboard your own tags with custom IDs, sizes, families, or poses.

## Shipped tag assets

The reference cell uses two `tag36h11` targets with a **128.0 mm** black-border edge length
(`size_m: 0.128`) and a **160.0 mm** outer white quiet zone (`16.0 mm` per bit cell):

| Format                     | Files                                                                                                                                                     | Dimensions                                    | Use                                                                    |
| -------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------- | --------------------------------------------- | ---------------------------------------------------------------------- |
| Printable PDF (paper)      | [apriltags-tag36h11-ids-10-11-128mm.pdf](assets/apriltags-tag36h11-ids-10-11-128mm.pdf)                                                                   | 128.0 mm black border, 160.0 mm cut border    | 2 pages (IDs `10` and `11`) with dotted cut lines and `+X`/`+Y` labels |
| 3D-printable OBJ + MTL     | [tag36h11-id10-128mm.obj](assets/tag36h11-id10-128mm.obj), [tag36h11-id11-128mm.obj](assets/tag36h11-id11-128mm.obj), [apriltag-materials.mtl](assets/apriltag-materials.mtl) | 160.0 × 160.0 × 2.0 mm (1.6 mm white + 0.4 mm black) | Watertight two-material meshes in millimeters for OrcaSlicer / Bambu Studio |
| Simulation URDF quads      | [apriltag_36h11_id10.urdf](../../rpp/environments/pick_and_sort_cell/urdf/apriltag_36h11_id10.urdf), [apriltag_36h11_id11.urdf](../../rpp/environments/pick_and_sort_cell/urdf/apriltag_36h11_id11.urdf) | 0.160 × 0.160 × 0.0 m textured quad (meters)  | Visual meshes for SAPIEN simulation only (not for 3D printing)         |

## Print the reference tags

### Option A. Print on paper (zero scaling)

Print [apriltags-tag36h11-ids-10-11-128mm.pdf](assets/apriltags-tag36h11-ids-10-11-128mm.pdf) on
**ISO A4** (`210 × 297 mm`) or **US Letter** (`215.9 × 279.4 mm`) matte paper.

1. Set the printer dialog to **100% scale** / **Actual size** (zero scaling).
   Disable *Fit to page*, *Shrink oversized pages*, and *Auto-scale*—even when printing an A4 PDF
   on US Letter paper or vice versa.
2. Avoid glossy paper or lamination that produces specular reflections under overhead lighting.
3. Measure the printed tag with a ruler or calipers before mounting:
   - Outer edge of the **black square**: **128.0 mm × 128.0 mm**
   - Dotted outer cut guide: **160.0 mm × 160.0 mm**
   - If the black square is off, update `size_m` in the config file
     (`bundle/config/calibration/online.yaml`) accordingly.
4. Cut along the dotted border and mount **completely flat** on the table (or on a rigid, flat backing
   plate) so the paper does not curl. 

### Option B. 3D print in two colors

The `.obj` files use millimeters and separate `white_parts` and `black_parts` by material.

1. Keep `apriltag-materials.mtl` in the same folder as
   [tag36h11-id10-128mm.obj](assets/tag36h11-id10-128mm.obj) and
   [tag36h11-id11-128mm.obj](assets/tag36h11-id11-128mm.obj), then import each `.obj` into
   **OrcaSlicer** or **Bambu Studio**.
2. Confirm the imported size is **160.0 × 160.0 × 2.0 mm** (do not rescale).
3. Assign matte white filament to `white` and matte black filament to `black` (AMS/MMU).
4. Verify the printed black border measures **128.0 mm × 128.0 mm** and total thickness is
   **2.0 mm** before mounting.

## Mount the reference tags at default poses

The default calibration config seeded by `prepare_site`
([online.yaml](../../deployment/config/calibration/online.yaml)) places tags `10` and `11` flat on
the worktable on either side of the robot base (`base_frame_id: panda_umi_panda_base_link`):

![Reference AprilTag layout on the worktable showing tag36h11 IDs 10 and 11 at y = +0.280 m and y = -0.280 m relative to panda_umi_panda_base_link, with default tag +X and +Y axis directions](assets/calibration-tags-setup.png)

| Tag ID | `size_m` | `translation_m` (3D-printed, 2 mm) | `translation_m` (paper flush on table) | `quaternion_xyzw`      |
| ------ | -------- | ---------------------------------- | -------------------------------------- | ---------------------- |
| `10`   | `0.128`  | `[0.0, 0.280, 0.002]`              | `[0.0, 0.280, 0.000]`                  | `[0.0, 1.0, 0.0, 0.0]` |
| `11`   | `0.128`  | `[0.0, -0.280, 0.002]`             | `[0.0, -0.280, 0.000]`                 | `[0.0, 1.0, 0.0, 0.0]` |

`translation_m` is the center of the tag on its **visible top face** in `base_frame_id`.
If you print on paper mounted flush on the table (`z = 0.0`), update the `z` coordinate from
`0.002` to `0.000` (or to the measured backing thickness in meters).
In the AprilTag detector frame, the origin sits at the **tag center**.

On the printed PDF, the small red `X` and green `Y` arrows in the bottom-left white margin show
axis directions (the corner mark is an orientation guide, not the pose origin).

## Custom tags

To use different tag IDs, families, sizes, or mounting poses, edit
`$SITE_DIR/bundle/config/calibration/online.yaml` following the
[online_camera_calibration configuration guide](../../rpp/perception/online-camera-calibration/README.md#configuration)
and the
[annotated schema template](../../rpp/perception/online-camera-calibration/config/online_camera_calibration.yaml).
After editing `online.yaml`, regenerate the site's mounted camera bundle:

```bash
python3 -m deployment.render.camera_config \
  --config "$SITE_DIR/bundle/config/cameras.yaml" \
  --output "$SITE_DIR/bundle/generated-cameras"
```

Verify that `/online_camera_calibration/status` reports `ACCEPTED` for all exterior cameras and
that point clouds align with the table and robot links while disarmed before authorizing motion.
