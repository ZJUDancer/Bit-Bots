"""Parse the shared client's decoded S-expression messages without owning transport."""

import math
import re


def parse(text):
    tokens = re.findall(r'\(|\)|"(?:\\.|[^"\\])*"|[^\s()]+', text)
    roots, stack = [], []
    for token in tokens:
        if token == "(":
            node = []
            (stack[-1] if stack else roots).append(node)
            stack.append(node)
        elif token == ")":
            if not stack:
                raise ValueError("Unmatched closing parenthesis")
            stack.pop()
        else:
            if not stack:
                raise ValueError("Atom outside expression")
            stack[-1].append(token)
    if stack:
        raise ValueError("Unclosed expression")
    return roots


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
