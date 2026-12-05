# Adapted from our earlier group repo Rohan-Harvey/IR_Group12, parking_lot_sim/scripts/generate_world.py
# (class Builder and helpers add/numbers; LIMO_Autonomous_Parking_v0.7.4.zip, uploaded by Yu Chang,
# commit b94985b). See docs/REUSE.md.
# Copyright (c) 2026 parking_lot_sim contributors. MIT License, full text in LICENSE.parking_lot_sim.MIT.
# Changes: removed the IMU system (no IMU sensor any more), the sphere helper, the GUI layout and the
# light attenuation; shadows off (lighter rendering); world name and physics step are parameters;
# added write(); comments added.
"""WP1: build a Gazebo Harmonic SDF world with xml.etree, one element at a time."""

import copy
import xml.etree.ElementTree as ET


def add(parent, tag, value=None, **attrs):
    node = ET.SubElement(parent, tag, attrs)
    if value is not None:
        node.text = str(value)
    return node


def numbers(values):
    return " ".join(f"{x:.7f}" for x in values)


class Builder:
    def __init__(self, world_name, physics_step_s, scale=1.0):
        self.scale = scale
        self.world_name = world_name
        self.root = ET.Element("sdf", version="1.9")
        self.world = add(self.root, "world", name=world_name)
        add(self.world, "gravity", "0 0 -9.81")
        physics = add(self.world, "physics", name="fixed_step", type="ignored")
        add(physics, "max_step_size", physics_step_s)
        add(physics, "real_time_factor", "1.0")
        for filename, name in [
            ("physics", "Physics"),
            ("user-commands", "UserCommands"),
            ("scene-broadcaster", "SceneBroadcaster"),
            ("sensors", "Sensors"),
            ("contact", "Contact"),
        ]:
            plugin = add(self.world, "plugin", filename=f"gz-sim-{filename}-system",
                         name=f"gz::sim::systems::{name}")
            if name == "Sensors":
                add(plugin, "render_engine", "ogre2")
        scene = add(self.world, "scene")
        add(scene, "ambient", "0.60 0.62 0.66 1")
        add(scene, "background", "0.76 0.84 0.91 1")
        add(scene, "shadows", "false")
        light = add(self.world, "light", name="sun", type="directional")
        add(light, "pose", self.pose((0, 0, 30)))
        add(light, "cast_shadows", "false")
        add(light, "diffuse", "0.85 0.83 0.77 1")
        add(light, "specular", "0.25 0.25 0.25 1")
        add(light, "direction", "-0.4 0.2 -0.9")

    def pose(self, position, rotation=(0, 0, 0)):
        return numbers([v * self.scale for v in position] + list(rotation))

    def model(self, name, position=(0, 0, 0), yaw=0):
        """A static model with one link; returns the link."""
        model = add(self.world, "model", name=name)
        add(model, "static", "true")
        add(model, "pose", self.pose(position, (0, 0, yaw)))
        return add(model, "link", name="body")

    def shape(self, link, name, geometry, position, color, collision=True, rotation=(0, 0, 0)):
        visual = add(link, "visual", name=name)
        add(visual, "pose", self.pose(position, rotation))
        visual.append(copy.deepcopy(geometry))
        add(visual, "cast_shadows", "false")
        material = add(visual, "material")
        add(material, "ambient", color)
        add(material, "diffuse", color)
        add(material, "specular", "0.18 0.18 0.18 1")
        if collision:
            body = add(link, "collision", name=name + "_collision")
            add(body, "pose", self.pose(position, rotation))
            body.append(copy.deepcopy(geometry))

    def box(self, link, name, size, position, color, **kwargs):
        geometry = ET.Element("geometry")
        add(add(geometry, "box"), "size", numbers([x * self.scale for x in size]))
        self.shape(link, name, geometry, position, color, **kwargs)

    def cylinder(self, link, name, radius, length, position, color, **kwargs):
        geometry = ET.Element("geometry")
        cylinder = add(geometry, "cylinder")
        add(cylinder, "radius", radius * self.scale)
        add(cylinder, "length", length * self.scale)
        self.shape(link, name, geometry, position, color, **kwargs)

    def write(self, path):
        ET.indent(self.root, space="  ")
        ET.ElementTree(self.root).write(path, encoding="utf-8", xml_declaration=True)
