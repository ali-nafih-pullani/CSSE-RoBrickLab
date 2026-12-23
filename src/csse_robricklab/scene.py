"""Extend the vendored Menagerie MJCF in memory, leaving upstream files intact."""

from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from .bricks import HEIGHT, STUD, Stack
from .gripper import add_jaws
from .joining import CAP

ASSETS = Path(__file__).parent / "assets" / "ur5e"
PICK = np.array([-.090, .48, HEIGHT / 2])
BASE = np.array([.090, .48, HEIGHT / 2])
TOOL_LENGTH = .112
HOME = np.array([-1, -1, 1, -1, -1, 0]) * np.pi / 2


def vec(values):
    return " ".join(map(str, values))


def add_brick(world, name, brick, center, *, movable=False):
    body = ET.SubElement(world, "body", name=name, pos=vec(center))
    if name == "piece" or movable:
        ET.SubElement(body, "freejoint", name=name + "_free")
    ET.SubElement(body, "geom", name=name, type="box", size=vec(brick.half_size),
                  mass=str(.00029 * brick.columns * brick.rows), rgba=brick.color,
                  solref=".005 1")
    for pos in brick.studs():
        ET.SubElement(body, "geom", type="cylinder", size=vec([.0024, STUD / 2]),
                      pos=vec(pos), mass="0", rgba=brick.color, contype="0", conaffinity="0")
    return body


def add_stud_contact(body, name, half_size, bit, mask, response_s=.005):
    """The massless upper box takes contact before the two body faces meet."""
    ET.SubElement(body, "geom", name=name+"_cap", type="box", mass="0",
                  pos=vec([0, 0, HEIGHT/2 + CAP/2]), size=vec([*half_size[:2], CAP/2]),
                  contype=str(bit), conaffinity=str(mask), solref=f"{response_s} 1", rgba="0 0 0 0")


def add_pad(wrist):
    # Wrist +Y points down. The tool site has world-aligned axes at home.
    for y, radius, length, color in [
        (.110, .032, .020, ".16 .20 .25 1"),
        (.133, .017, .026, ".15 .53 .68 1"),
        (.176, .005, .060, ".36 .41 .44 1"),
        (.209, .007, .006, ".12 .14 .17 1"),
    ]:
        ET.SubElement(wrist, "geom", type="cylinder", pos=vec([0, y, 0]),
                      size=vec([radius, length / 2]), quat="1 1 0 0", rgba=color,
                      contype="0", conaffinity="0", mass="0")
    ET.SubElement(wrist, "site", name="tool", pos=vec([0, .1 + TOOL_LENGTH, 0]),
                  quat="1 1 0 0", rgba="0 0 0 0")


def robot_scene(tool="pad", dynamic=False):
    """UR5e, gripper, table and cameras before adding any bricks."""
    root = ET.parse(ASSETS / "ur5e.xml").getroot()
    root.remove(root.find("keyframe"))
    root.find("compiler").set("meshdir", str(ASSETS / "assets"))
    root.find("option").set("timestep", ".002")
    # Shorten the settling time of the Menagerie position servos.
    for actuator, gains in zip(root.findall(".//general[@biasprm]"), ["0 -2000 -150", "0 -500 -32"]):
        actuator.set("biasprm", gains)
    world = root.find("worldbody")
    for body in world.iter("body"):
        body.set("gravcomp", "1")
    wrist = world.find(".//body[@name='wrist_3_link']")
    if tool == "pad":
        add_pad(wrist)
        if dynamic:
            # A rounded contact at the pad tip. The 1.8 mm stud clearance keeps
            # it clear of the collision box during the normal suction grasp.
            ET.SubElement(wrist, "geom", name="probe", type="sphere", size=".003",
                          pos=vec([0, .1 + TOOL_LENGTH - .003, 0]), mass="0",
                          solref=".004 1", solimp=".999 .9999 .0001", priority="2",
                          rgba="1 .7 .15 1")
    elif tool == "jaws":
        # Smaller steps and a stiff friction constraint reduce slip in tiny contacts.
        root.find("option").attrib.update(timestep=".001", cone="elliptic", impratio="100")
        add_jaws(wrist, root.find("actuator"), TOOL_LENGTH)
    else:
        raise ValueError("Tool must be 'pad' or 'jaws'")

    assets = root.find("asset")
    ET.SubElement(assets, "texture", name="grid", type="2d", builtin="checker",
                  rgb1=".305 .305 .305", rgb2=".33 .33 .33", width="128", height="128")
    ET.SubElement(assets, "material", name="mat", texture="grid", texrepeat="10 10",
                  texuniform="true", specular=".05")
    visual = ET.SubElement(root, "visual")
    ET.SubElement(visual, "global", offwidth="960", offheight="540")
    ET.SubElement(visual, "map", znear=".001", shadowscale=".6")
    ET.SubElement(visual, "headlight", ambient=".36 .36 .36", diffuse=".44 .44 .44")
    ET.SubElement(world, "light", pos=".7 1 1.5", dir="-.5 -.65 -1",
                  directional="true", diffuse=".44 .44 .44")
    ET.SubElement(world, "geom", name="bench", type="plane", size="0 0 .05",
                  material="mat", solref=".005 1")
    # Cameras face the robot from the far side of the bench.
    for name, pos, axes, fov in [
        ("arm", (-1.07, 1.52, .87), "-.77 -.64 0  .21 -.25 .944", "33"),
        ("bench", (0, .74, .174), "-1 0 0  0 -.444 .896", "29"),
        ("stack", (.135, .58, .075), "-.91 .415 0  -.207 -.455 .866", "25"),
        ("pickup", (-.19, .52, .042), "-.37 -.93 0  .21 -.084 .97", "35"),
        ("hand", (-.308, .564, .19), "-.36 -.933 0  .25 -.096 .963", "42"),
        ("overhang", (.16, .61, .094), "-.924 .383 0  -.191 -.462 .866", "24"),
    ]:
        ET.SubElement(world, "camera", name=name, pos=vec(pos), xyaxes=axes, fovy=fov)

    return root


def build_model(stack=Stack(), *, tool="pad", pickup_center=PICK, support_center=BASE, fixed=(),
                payload_x=None, dynamic=False, contact=False):
    if contact and (payload_x is not None or dynamic):
        raise ValueError("For contact joining with live strength checks use the multi-brick Assembly")
    root = robot_scene(tool, dynamic)
    world = root.find("worldbody")
    for index, (brick, center) in enumerate(fixed):
        add_brick(world, f"fixed_{index}", brick, center)
    base = add_brick(world, "support", stack.base, support_center)
    piece = add_brick(world, "piece", stack.piece, pickup_center)
    if contact:
        base.find("geom").attrib.update(contype="2", conaffinity="7")
        piece.find("geom").attrib.update(contype="4", conaffinity="7")
        add_stud_contact(base, "support", stack.base.half_size, 2, 7)
        ET.SubElement(base, "site", name="seat", pos="0 0 .0048", rgba="0 0 0 0")
    if payload_x is not None:
        # A rigidly attached point mass, initially empty during pickup and seating.
        payload = ET.SubElement(piece, "body", name="payload", pos=vec([payload_x, 0, 0]))
        ET.SubElement(payload, "inertial", pos="0 0 0", mass="0", diaginertia="0 0 0")
    for body, name, pos in [
        (piece, "pickup", [0, 0, HEIGHT / 2 + STUD]),
        (piece, "bottom", [0, 0, -HEIGHT / 2]),
        (base, "target", stack.offset + [0, 0, HEIGHT / 2]),
    ]:
        ET.SubElement(body, "site", name=name, pos=vec(pos), rgba="0 0 0 0")

    equality = ET.SubElement(root, "equality")
    welds = [("snap", "seat" if contact else "target", "bottom")]
    if tool == "pad":
        welds.insert(0, ("grip", "tool", "pickup"))
    for name, first, second in welds:
        weld = ET.SubElement(equality, "weld", name=name, site1=first, site2=second,
                             active="false", solref=".005 1", torquescale="1")
        if name == "snap" and (payload_x is not None or dynamic):
            # The default soft weld bends by tens of degrees under the test load.
            weld.set("solimp", ".9999 .9999 .001")
    return mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))


def set_payload_mass(model, mass_kg):
    """Recompute mass-dependent constants without resetting the live robot pose."""
    payload = model.body("payload")
    if payload.mass[0] != mass_kg:
        payload.mass[0] = mass_kg
        mj.mj_setConst(model, mj.MjData(model))


def reset(model, data):
    if mj.mj_name2id(model, mj.mjtObj.mjOBJ_BODY, "payload") >= 0:
        set_payload_mass(model, 0.)
    mj.mj_resetData(model, data)
    data.qpos[:6] = HOME
    data.ctrl[:6] = HOME
    mj.mj_forward(model, data)
    return data
