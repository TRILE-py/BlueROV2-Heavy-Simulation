# Blue Robotics sensor and light visuals

The binary STL visuals come from the manufacturer CAD archives listed in the Blue Robotics technical reference. Coordinates and normals are rotated into FLU. Vertex positions are converted from millimetres to metres for Gazebo.

- `ping360.stl` comes from `PING360-ASM.STL` in [BR-100399](https://cad.bluerobotics.com/PING360_SONAR_BR-100399.zip). Triangles along the loose cable outside the housing and connector area were removed. The origin is on the scan plane at the centre of the head.
- `ping_altimeter.stl` comes from `BR-100725_RevA_PUBLIC.STL` in the [Ping Sonar CAD archive](https://cad.bluerobotics.com/PING_SONAR_BR-100725_RevA_PUBLIC.zip). The origin is at the centre of the forward transducer face.
- `lumen_r3.stl` comes from `LUMEN-ASM-R3-PUBLIC.STL` in the [official Lumen R3 CAD archive](https://cad.bluerobotics.com/LUMEN-LIGHT-R3-PUBLIC.zip). The origin is at the lens tip and the forward axis is +X. Vertex clustering on a 0.6 mm grid reduced the mesh from 347,992 to 40,034 triangles.
