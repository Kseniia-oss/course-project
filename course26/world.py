from xml.etree import ElementTree as ET
from math import sin, cos, radians
import numpy as np


def maze_boxes(path):
    model = ET.parse(path).find(".//model[@name='maze']")
    boxes = []
    for link in model.findall("link"):
        pose = link.find("pose")
        x, y, _, _, _, theta = map(float, pose.text.split())
        if pose.get("degrees") == "true":
            theta = radians(theta)
        col = link.find("collision")
        a, b, *_ = map(float, col.findtext("pose").split())
        w, h, _ = map(float, col.findtext("geometry/box/size").split())
        cs, sn = cos(theta), sin(theta)
        boxes.append(
            [
                round(x + a * cs - b * sn, 5),
                round(y + a * sn + b * cs, 5),
                round(abs(cs) * w + abs(sn) * h, 5),
                round(abs(sn) * w + abs(cs) * h, 5),
            ]
        )
    return boxes


def distance(p, box):
    x, y, w, h = box
    return float(np.hypot(max(abs(x - p[0]) - w / 2, 0), max(abs(y - p[1]) - h / 2, 0)))


def raycast(p, angles, boxes, maximum=10.0):
    boxes = np.array(boxes)
    vec = np.stack([np.cos(angles), np.sin(angles)], axis=1)
    vec[np.abs(vec) < 1e-12] = 1e-12
    delta = boxes[:, None, :2] - p
    a = (delta - boxes[:, None, 2:] / 2) / vec
    b = (delta + boxes[:, None, 2:] / 2) / vec
    start = np.minimum(a, b).max(axis=2)
    end = np.maximum(a, b).min(axis=2)
    hits = np.where((start <= end) & (start > 0) & (start <= maximum), start, np.inf)
    return hits.min(axis=0)


def obstacle(box, dynamic=False):
    name = "r12_dynamic" if dynamic else "r12_box"
    color = "0.04 0.36 0.95 1" if dynamic else "0.92 0.17 0.05 1"
    x, y, w, h = box
    shape = f"<geometry><box><size>{w} {h} 3.4</size></box></geometry>"
    return (
        f'<sdf version="1.9"><model name="{name}"><static>true</static>'
        f'<pose>{x} {y} 1.7 0 0 0</pose><link name="body">'
        f'<collision name="solid">{shape}</collision><visual name="red">{shape}'
        f"<material><diffuse>{color}</diffuse></material>"
        "</visual></link></model></sdf>"
    )
