"""Convert only observed features; retain unsupported observations with reasons."""

import math

from bitbots_mujoco_sim.rcssservermj_piplus import PIPLUS_LEFT_EYE_FRAME

from .protocol import child, numbers, parse, values


def point_from_polar(items):
    distance, azimuth, elevation = numbers(items, 3)
    if not 0 <= distance <= 3.4028234663852886e38:
        raise ValueError("Distance cannot be represented in the visual point cloud")
    azimuth, elevation = math.radians(azimuth), math.radians(elevation)
    forward = distance * math.cos(elevation) * math.cos(azimuth)
    left = distance * math.cos(elevation) * math.sin(azimuth)
    up = distance * math.sin(elevation)
    # Server camera site: x forward, y left, z up. ROS optical: x right, y down, z forward.
    return {"x": -left, "y": -up, "z": forward}


def convert(text):
    roots = parse(text)
    result = {
        "sim_time": None,
        "has_see": False,
        "frame_id": PIPLUS_LEFT_EYE_FRAME,
        "balls": [],
        "intersections": [],
        "goalpost_points": [],
        "players": [],
        "penalty_points": [],
        "unsupported": [],
        "game": None,
        "issues": [],
        "raw": text,
    }
    for node in roots:
        if not node:
            continue
        tag = node[0]
        try:
            if tag == "time":
                result["sim_time"] = numbers(values(node, "now"), 1)[0]
            elif tag == "GS":
                result["game"] = {
                    "phase": values(node, "gp"),
                    "state": values(node, "s"),
                    "stopped": child(node, "stop") is not None,
                    "set_play": values(node, "sp"),
                    "kicking_team": values(node, "kt"),
                    "remaining": values(node, "rt"),
                    "secondary": values(node, "st"),
                    "raw": node,
                }
            elif tag == "See":
                result["has_see"] = True
                for obj in node[1:]:
                    if not isinstance(obj, list) or not obj:
                        continue
                    try:
                        kind = obj[0]
                        if not isinstance(kind, str) or not kind:
                            raise ValueError("Missing object label")
                        if kind == "P" and child(obj, "team") is not None:
                            parts = []
                            for part in obj[1:]:
                                if isinstance(part, list) and child(part, "pol") is not None:
                                    parts.append({"name": part[0], "point": point_from_polar(values(part, "pol"))})
                            result["players"].append(
                                {
                                    "team": values(obj, "team"),
                                    "id": values(obj, "id"),
                                    "parts": parts,
                                    "bbox": None,
                                    "reason": "Only observed body markers; no full robot box",
                                }
                            )
                            continue
                        p = point_from_polar(values(obj, "pol"))
                        feature = {"source_label": kind, "center": p, "confidence": -1.0}
                        if kind == "B" or kind.lower() == "ball":
                            result["balls"].append(feature)
                        elif kind.upper() in ("L", "T", "X") or kind.lower().startswith(("l_", "t_", "x_")):
                            feature.update(num_rays={"L": 2, "T": 3, "X": 4}[kind[0].upper()], rays=[])
                            result["intersections"].append(feature)
                        elif kind.upper() == "G" or kind.lower().startswith("g_"):
                            feature.update(
                                bbox=None,
                                reason="Observed goalpost marker, no box extent; not published as GoalpostArray",
                            )
                            result["goalpost_points"].append(feature)
                        elif kind.upper() == "P" or kind.lower().startswith("p_"):
                            result["penalty_points"].append(feature)
                        else:
                            result["unsupported"].append({"label": kind, "point": p})
                    except (ValueError, TypeError, IndexError) as error:
                        result["issues"].append(f"See {obj[0]}: {error}")
        except (ValueError, TypeError, IndexError) as error:
            result["issues"].append(f"{tag}: {error}")
    result["availability"] = {
        "line_segments": "not_provided",
        "line_masks": "not_provided",
        "intersection_headings": "not_provided",
        "full_robot_boxes": "not_provided",
        "goalpost_boxes": "not_provided",
        "localization": "not_running",
        "bitbots_behavior": "outside_visual_scope",
        "tf_to_robot_base": "provided_by_teammate",
        "motors_and_imu": "outside_visual_scope",
    }
    return result
