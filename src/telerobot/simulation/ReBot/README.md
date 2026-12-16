# Seeed Studio reBot B601 models

The URDFs and STL meshes in this directory are adapted from Seeed Studio's
[reBot-DevArm](https://github.com/Seeed-Projects/reBot-DevArm/tree/f7835f22f1e3aba0a5dda17765b379435bc1df50)
and distributed under [CERN-OHL-W-2.0](LICENSE). The models come without warranty.

## Sources and changes made for TeLeRobot on 2026-12-14

- [RS and DM arm descriptions](https://github.com/Seeed-Projects/reBot-DevArm/tree/f7835f22f1e3aba0a5dda17765b379435bc1df50/Rebot_Arm_description)
  supply the variant-specific URDFs, link inertias, joint limits, colors and
  visual meshes. The RS URDF was exported with SolidWorks to URDF Exporter
  (originally by Stephen Brawner) and modified by YangCi on 2026-11-23.
  Meshes were renamed and simplified for rendering multiple camera feeds.
  TeLeRobot assigns contacts in MuJoCo, so the separate collision meshes
  were removed. The fixed tool frame points X down, Y left and Z forward
  relative to the palm. With the shared VR mapping, joint 4 controls pitch,
  joint 5 controls yaw and joint 6 controls roll.
- Both models use Seeed's DM representation of the shared standard gripper.
  The two 50 mm slides have opposite axes and equal travel. MuJoCo couples
  them so the controller sees one gripper opening in percent.
- The [soft finger and mount STEP files](https://github.com/Seeed-Projects/reBot-DevArm/tree/f7835f22f1e3aba0a5dda17765b379435bc1df50/hardware/reBot_B601_RS/3D_Printed_Parts/Soft_Gripper)
  were tessellated with Gmsh, converted from millimeters to meters, aligned
  to the carriage and simplified. Both gripper options use rigid meshes and
  approximate contact pads. Soft mode reduces grip stiffness and increases
  contact compliance. It retains the standard finger inertias and does not
  simulate finger deformation.
