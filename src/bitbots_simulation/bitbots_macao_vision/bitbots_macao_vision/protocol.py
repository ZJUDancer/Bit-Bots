"""Parse the shared client's decoded S-expression messages without owning transport."""

import math

from bitbots_mujoco_sim.rcssservermj_protocol import parse_sexpressions as parse

__all__ = ["child", "numbers", "parse", "values"]


def child(node, tag):
    return next((x for x in node[1:] if isinstance(x, list) and x and x[0] == tag), None)


def values(node, tag):
    item = child(node, tag)
    return None if item is None else item[1:]


def numbers(items, count=None):
    if items is None or (count is not None and len(items) != count):
        raise ValueError("Missing or wrong-sized numeric field")
    result = [float(x) for x in items]
    if not all(math.isfinite(x) for x in result):
        raise ValueError("Non-finite numeric field")
    return result
