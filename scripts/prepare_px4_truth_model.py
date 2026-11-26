#!/usr/bin/env python3
"""Add an idempotent, measurement-only odometry plugin to the SITL x500."""
import argparse
from pathlib import Path
import xml.etree.ElementTree as ET


def add_avoidance_lidar(model, model_name, topic):
    # The pose is in the same model frame as the odometry publisher.
    link = ET.fromstring(f"""
    <link name="avoidance_body">
      <pose>0 0 0.38 0 0 0</pose>
      <inertial><mass>0.005</mass><inertia>
        <ixx>0.00001</ixx><iyy>0.00001</iyy><izz>0.00001</izz>
      </inertia></inertial>
      <sensor name="avoidance_lidar" type="gpu_lidar">
        <topic>{topic}</topic>
        <gz_frame_id>{model_name}/avoidance_lidar</gz_frame_id>
        <always_on>true</always_on><update_rate>8</update_rate>
        <lidar>
          <scan>
            <horizontal><samples>160</samples><resolution>1</resolution>
              <min_angle>-3.141593</min_angle><max_angle>3.141593</max_angle>
            </horizontal>
            <vertical><samples>9</samples><resolution>1</resolution>
              <min_angle>-1.1</min_angle><max_angle>0.9</max_angle>
            </vertical>
          </scan>
          <range><min>0.55</min><max>9</max><resolution>0.02</resolution></range>
        </lidar>
      </sensor>
    </link>""")
    model.append(link)
    model.append(ET.fromstring("""
    <joint name="avoidance_fixed" type="fixed"><parent>base_link</parent>
      <child>avoidance_body</child>
    </joint>"""))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("model_sdf")
    parser.add_argument("--output", type=Path)
    parser.add_argument("--model-name", default="x500_0")
    parser.add_argument("--odom-topic", default="/px4/ground_truth/odometry")
    parser.add_argument("--lidar-topic")
    args = parser.parse_args()
    path = Path(args.model_sdf)
    tree = ET.parse(path)
    model = tree.getroot().find("model")
    name = "gz::sim::systems::OdometryPublisher"
    plugin = next((element for element in model.findall("plugin") if element.get("name") == name), None)
    if plugin is None:
        plugin = ET.SubElement(model, "plugin", filename="gz-sim-odometry-publisher-system", name=name)
    elif args.output is None and args.lidar_topic is None:
        return
    for key, value in (("dimensions", "3"), ("odom_frame", "map"),
                       ("robot_base_frame", f"{args.model_name}/base_link"),
                       ("odom_topic", args.odom_topic),
                       ("odom_publish_frequency", "30")):
        field = plugin.find(key)
        if field is None:
            field = ET.SubElement(plugin, key)
        field.text = value
    if args.lidar_topic:
        if args.output is None:
            parser.error("--lidar-topic requires an output SDF")
        add_avoidance_lidar(model, args.model_name, args.lidar_topic)
    ET.indent(tree, space="  ")
    tree.write(args.output or path, encoding="utf-8", xml_declaration=True)


if __name__ == "__main__":
    main()
