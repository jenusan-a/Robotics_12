"""Project Nav2 configuration, generated without changing installed ROS files.

The mission only uses Nav2's planner (ComputePathToPose) over a global costmap;
it follows and audits the returned path itself.
"""

import json
import math


def footprint(robot):
    """Rear-axle-referenced footprint polygon and its x centre."""
    cx = robot["footprint_center_offset_m"][0]+robot["wheelbase_m"]/2
    length = robot["footprint_size_m"][0]
    width = robot["steered_envelope_width_m"]
    polygon = [[cx-length/2, -width/2], [cx+length/2, -width/2],
               [cx+length/2, width/2], [cx-length/2, width/2]]
    return polygon, cx, length, width


def parameters(robot, settings, exploration):
    """Planner server and global costmap parameters for the parking mission."""
    polygon, cx, length, width = footprint(robot)
    scan = {"topic": "/scan", "data_type": "LaserScan", "marking": True,
            "clearing": True, "max_obstacle_height": 3.0,
            "obstacle_min_range": 0.12, "obstacle_max_range": 20.0,
            "raytrace_min_range": 0.12, "raytrace_max_range": 30.0,
            "inf_is_valid": True}
    obstacle = {"plugin": "nav2_costmap_2d::ObstacleLayer", "enabled": True,
                "observation_sources": "scan", "scan": scan}
    # Smac's potential-field shortcut requires inflation to cover the complete
    # rear-axle-referenced footprint, including costmap padding.
    circumscribed = max(math.hypot(x, y) for x in (cx-length/2-0.12, cx+length/2+0.12)
                        for y in (-width/2-0.12, width/2+0.12))
    inflate = {"plugin": "nav2_costmap_2d::InflationLayer",
               "inflation_radius": math.ceil((circumscribed+0.15)*10)/10,
               # A steep decay can quantize the cost at the circumscribed
               # radius to zero even when inflation_radius is large enough.
               "cost_scaling_factor": 1.0}
    costmap = {"use_sim_time": True, "robot_base_frame": "rear_axle",
               "transform_tolerance": 0.5, "resolution": 0.05,
               "footprint": json.dumps(polygon), "footprint_padding": 0.12,
               "always_send_full_costmap": True,
               "obstacle_layer": obstacle, "inflation_layer": inflate,
               "global_frame": "map", "track_unknown_space": True,
               "update_frequency": 2.0, "publish_frequency": 1.0,
               "plugins": ["static_layer", "obstacle_layer", "inflation_layer"],
               "static_layer": {"plugin": "nav2_costmap_2d::StaticLayer",
                                "map_topic": "/navigation_map", "map_subscribe_transient_local": True,
                                "subscribe_to_updates": False}}
    radius = settings["planning_radius_m"]
    grid_based = {"plugin": "nav2_smac_planner::SmacPlannerHybrid", "tolerance": 0.13,
                  "allow_unknown": True, "downsample_costmap": False, "downsampling_factor": 2,
                  "motion_model_for_search": "REEDS_SHEPP", "angle_quantization_bins": 72,
                  "minimum_turning_radius": radius,
                  "reverse_penalty": 1.5, "change_penalty": 0.12, "non_straight_penalty": 1.2,
                  "cost_penalty": 2.0, "max_planning_time": 3.0,
                  "max_iterations": 1000000, "max_on_approach_iterations": 1000,
                  "analytic_expansion_ratio": 3.5, "analytic_expansion_max_length": 24.0,
                  "lookup_table_size": 8.0, "smooth_path": False,
                  "cache_obstacle_heuristic": False}
    planner = {"use_sim_time": True, "expected_planner_frequency": 1.0, "planner_plugins": ["GridBased"],
               "GridBased": grid_based}
    if exploration:
        # Plan in the mission frame over the mission's own planning map, padded by the survey margin.
        padding = settings["exploration_survey_margin_m"]
        costmap.update(global_frame=settings.get("mission_frame", "odom"), resolution=settings["grid_resolution_m"],
                       update_frequency=4.0, footprint_padding=padding,
                       plugins=["static_layer", "inflation_layer"])
        half_width = robot["steered_envelope_width_m"]/2+padding
        front = (robot["wheelbase_m"]+robot["footprint_size_m"][0])/2
        front += robot["footprint_center_offset_m"][0]+padding
        inflate["inflation_radius"] = math.ceil(10*(math.hypot(front, half_width)+0.15))/10
        costmap["static_layer"]["map_topic"] = "/parking/planning_map"
        grid_based.update(reverse_penalty=3.0, cost_penalty=3.0)
    return {"planner_server": {"ros__parameters": planner},
            "global_costmap": {"global_costmap": {"ros__parameters": costmap}}}
