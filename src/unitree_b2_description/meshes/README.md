# Meshes

`visual/` holds one STL per link, exported from the SolidWorks model, in metres
and relative to the link's own origin. Collisions use simple shapes instead,
defined in the xacro files.

To run without the meshes, add `use_mesh:=false` to any launch command.
