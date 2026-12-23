# Convert scripts

Convert vendor robot models (UR, Unitree, AgileX) into Gazebo SDF files.

## Prerequisites

- Docker (the conversion runs inside the `srdg_convert` image built from
  `docker/converter/`).
- The vendor models, which are not shared in this repository. Download them
  first with `./scripts/setup_vendor.sh ur` (or `unitree`, or `agilex`). The
  `host_convert_*` scripts copy them into the container, to `/root/sas/vendor`.

## Usage

Run the `host_convert_*` scripts from the repository root, passing the robot
name as the first argument:

```console
# Universal Robots (e.g. ur3e, ur30, ur5)
./convert/host_convert_ur.sh ur3e

# Unitree (e.g. b2, go2, a1)
./convert/host_convert_unitree.sh b2

# AgileX (only ranger, see AGENTS.md)
./convert/host_convert_agilex.sh ranger
```

## Output

The script writes `<robot>.sdf` to your current working directory. Move the
result into `sdf/` if you want it to ship with the package, and correct its mesh
URIs: they name the ROS package (for UR `model://ur_description/...`), but Gazebo
needs the path below the vendor folder, e.g.
`model://Universal_Robots_ROS2_Description/...` as in `sdf/ur3e.sdf`.

See `AGENTS.md` in this folder for the detailed mechanics (host vs. container
scripts, invocation contract, per-vendor quirks).
