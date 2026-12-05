# Bundled robot visual assets

The LIMO geometry and embedded robot definition came from the supplied team
project. Gazebo and RViz use these retained optimised assets:

- `limo_base_low.dae`: 21,607 triangles.
- `limo_wheel_low.dae`: 10,660 triangles per instance.
- Body plus four wheels: 64,247 triangles.

`config/visual_meshes.json` retains source/output hashes, bounds and reduction
counts. Full-detail duplicates were removed. The generator, scene template
and URDF reference retained meshes directly. `low_detail:=false` does not
restore the removed files.

Visual simplification does not change collision boxes, inertia, joints or
LiDAR definitions. The generator separately sets the forward actuator cap
to 1.8 m/s.

This revision infers no asset ownership or redistribution licence. The supplied
package had no root LICENSE file. Keep upstream notices present in assets and
establish their original licensing before external redistribution.
