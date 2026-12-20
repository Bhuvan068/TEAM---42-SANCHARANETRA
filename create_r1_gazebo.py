from pathlib import Path
import xml.etree.ElementTree as ET

world_path = Path(
    "PX4-Autopilot/Tools/simulation/gz/worlds/village.sdf"
)
output = Path(
    "PX4-Autopilot/Tools/simulation/gz/worlds/r1_swarm_world.sdf"
)

tree = ET.parse(world_path)
root = tree.getroot()
world = root.find("world")

if world is None:
    raise RuntimeError("No world element found")

# Remove the existing drone includes, preserving the village environment.
for inc in list(world.findall("include")):
    uri = inc.findtext("uri", "")
    if "x500" in uri:
        world.remove(inc)

# Four lightweight visual vehicles, positioned in the four sectors.
vehicles = [
    ("uav_0", -12.0, -12.0),
    ("uav_1",  12.0, -12.0),
    ("uav_2", -12.0,  12.0),
    ("uav_3",  12.0,  12.0),
]

for name, x, y in vehicles:
    inc = ET.SubElement(world, "include")
    ET.SubElement(inc, "uri").text = "model://x500_base"
    ET.SubElement(inc, "name").text = name
    ET.SubElement(inc, "pose").text = f"{x} {y} 2 0 0 0"

tree.write(output, encoding="utf-8", xml_declaration=True)
ET.parse(output)

print("Created:", output)
print("Vehicles:", [v[0] for v in vehicles])
