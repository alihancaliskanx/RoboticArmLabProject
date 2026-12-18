"""Simulation events of the motor cell, called from the station programs.

Program call: cell_events(action, motor[, screw]), e.g. cell_events(grab, 1).
The station parameters written by build_programs.m hold the data this script
needs (poses in mm, joints in deg, as RoboDK uses them); results are written
back as station parameters (angles in rad, times in s).

Actions:
  pause / resume           the cell holds after the moves under way / continues; resume
                           starts Main when no cell program runs
  stop                     every cell program and robot stops, gun off, lamp grey
  clear                    stop, then reset (the Reset item)
  reset                    parts back to the start, paint cleared, signals 0
  grab k / release k       R1 takes housing k from the input belt / leaves it in box k on the pallet
  take_cap k / fit_cap k   R2 takes cap k from the assembler belt / presses it onto housing k
  take_motor k / regrip k  R2 holds motor k by its cap / R1 holds it again, from above
  take_lid k / close_box k R1 takes lid k with its suction cup / lays it on box k
  screw k s                screw s of motor k appears under the screwdriver
  paint_start k            new spray on motor k, warning lamp red, gun on
  spray_on / spray_off     gun on / off
  paint_end                gun off, lamp grey
  inspect k                R1 turns motor k in front of the camera; the picture with
                           the least paint gives the unpainted strip
  repaint k                R1 turns the strip past the gun with the gun on, then
                           shows it to the camera again
"""
import os
import struct
import sys
import tempfile
import time
import zlib

from robodk.robolink import (Robolink, ITEM_TYPE_CAMERA, ITEM_TYPE_FRAME, ITEM_TYPE_OBJECT,
                             ITEM_TYPE_PROGRAM, ITEM_TYPE_ROBOT, ITEM_TYPE_TOOL, SPRAY_OFF, SPRAY_ON)
from robodk.robomath import Mat

RDK = Robolink()
LAMP_ON = [1.0, 0.1, 0.05, 1.0]
LAMP_OFF = [0.5, 0.5, 0.5, 1.0]
CAMERA_SETTINGS = 'SIZE=320x240 SNAPSHOT=320x240 WINDOWFIXED'
ROBOTS = ('R1 Holder', 'R2 Assembler', 'R3 Painter', 'Conveyor In', 'Conveyor Assembler')
PROGRAMS = ('Main', 'Conveyor_In', 'Conveyor_Assembler', 'R1_Holder', 'R2_Assembler', 'R3_Painter')


def item(name, kind):
    it = RDK.Item(name, kind)
    if not it.Valid() or it.Name() != name:
        raise RuntimeError('Station item not found: ' + name)
    return it


def numbers(name):
    # getParam returns a float when the whole value is one number, otherwise text.
    return [float(v) for v in str(RDK.getParam(name)).split()]


def pose(name):
    v = numbers(name)
    return Mat([v[0:4], v[4:8], v[8:12], v[12:16]])


def motor(k):
    return item('Motor %d' % k, ITEM_TYPE_OBJECT)


def box(k):
    return item('Box %d' % k, ITEM_TYPE_OBJECT)


def holder():
    return item('R1 Holder', ITEM_TYPE_ROBOT)


def lamp(on):
    item('Warning Lamp', ITEM_TYPE_OBJECT).setColor(LAMP_ON if on else LAMP_OFF)


def spray(on):
    RDK.Spray_SetState(SPRAY_ON if on else SPRAY_OFF, int(RDK.getParam('SPRAY_ID')))


def attach_to_belt(part, belt):
    """Attach part to the carriage of a conveyor mechanism, keeping its pose.

    setParentStatic keeps the pose relative to the conveyor base, so the part
    would jump by the carriage offset.
    """
    pose = part.PoseAbs()
    carriage = belt.PoseAbs() * belt.Pose()
    part.setParent(belt)
    part.setPose(carriage.inv() * pose)


def j6(offset):
    """R1 joints at the hold pose with joint 6 turned by offset (deg) in the sweep direction."""
    j = numbers('HOLD_J')
    j[5] += numbers('DIR_J6')[0] * offset
    return j


def in_range(offsets):
    """Shift J6 offsets (deg) by a full turn when they would leave the joint range."""
    lo, hi = numbers('J6_LIMITS')
    for shift in (0, 360, -360):
        if all(lo <= j6(a + shift)[5] <= hi for a in offsets):
            return [a + shift for a in offsets]
    raise RuntimeError('J6 offsets do not fit the joint range')


def read_png_rows(path, last_fraction):
    """Rows of an 8-bit RGB or RGBA PNG down to last_fraction of its height.

    Returns the rows as bytearrays, the bytes per pixel, the width and the height.
    """
    data = open(path, 'rb').read()
    pos, idat = 8, b''
    while pos < len(data):
        length, kind = struct.unpack('>I4s', data[pos:pos + 8])
        chunk = data[pos + 8:pos + 8 + length]
        if kind == b'IHDR':
            width, height, depth, ctype = struct.unpack('>IIBB', chunk[:10])
        elif kind == b'IDAT':
            idat += chunk
        pos += 12 + length
    if depth != 8 or ctype not in (2, 6):
        raise RuntimeError('Unexpected PNG format')
    bpp = 3 if ctype == 2 else 4
    stride = width * bpp
    raw = zlib.decompress(idat)
    rows, prev = [], bytearray(stride)
    for y in range(int(last_fraction * height) + 1):
        start = y * (stride + 1)
        kind = raw[start]
        line = bytearray(raw[start + 1:start + 1 + stride])
        for i in range(stride):
            a = line[i - bpp] if i >= bpp else 0
            b = prev[i]
            if kind == 1:
                line[i] = (line[i] + a) & 255
            elif kind == 2:
                line[i] = (line[i] + b) & 255
            elif kind == 3:
                line[i] = (line[i] + ((a + b) >> 1)) & 255
            elif kind == 4:
                c = prev[i - bpp] if i >= bpp else 0
                p = a + b - c
                pa, pb, pc = abs(p - a), abs(p - b), abs(p - c)
                line[i] = (line[i] + (a if pa <= pb and pa <= pc else b if pb <= pc else c)) & 255
        rows.append(line)
        prev = line
    return rows, bpp, width, height


def painted_fraction(camera):
    """Red share of the lit pixels in a narrow horizontal band of the camera picture.

    The motor axis is horizontal in the picture; the band (8 % of the height) sees
    about +-10 deg of the surface that faces the camera, so a 50 deg strip fills it.
    Its middle 12 % of the width stays on the housing between the R1 fingers and
    the end cap.
    """
    path = os.path.join(tempfile.gettempdir(), 'cell_inspection.png')
    RDK.Cam2D_Snapshot(path, camera)
    rows, bpp, width, height = read_png_rows(path, 0.54)
    red = lit = 0
    for line in rows[int(0.46 * height):]:
        for x in range(int(0.44 * width), int(0.56 * width)):
            r, g, b = line[x * bpp], line[x * bpp + 1], line[x * bpp + 2]
            is_red = r > 150 and g < 90 and b < 90
            red += is_red
            lit += is_red or r + g + b > 120
    return red / lit if lit else 0.0


def open_camera():
    camera = item('Inspection Camera View', ITEM_TYPE_CAMERA)
    camera.setParam('Open', '1')
    # Sent while the window is open; otherwise snapshots take the window size.
    camera.setParam('Settings', CAMERA_SETTINGS)
    time.sleep(1)
    return camera


def stopped():
    return float(RDK.getParam('STOPPED') or 0) == 1


def hold():
    """Wait while the cell is paused. False once the cell is stopped."""
    while float(RDK.getParam('RUN') or 0) != 1 and not stopped():
        time.sleep(0.1)
    return not stopped()


def resume():
    if any(item(name, ITEM_TYPE_PROGRAM).Busy() for name in PROGRAMS):
        RDK.setParam('RUN', '1')
    else:
        item('Main', ITEM_TYPE_PROGRAM).RunProgram()


def stop():
    """Stop the cell. A program inside a cell_events call keeps running until the
    call returns, so the long events end at the STOPPED flag and the programs are
    stopped again until none runs."""
    RDK.setParam('STOPPED', '1')
    programs = [item(name, ITEM_TYPE_PROGRAM) for name in PROGRAMS]
    for _ in range(50):
        for p in programs:
            p.Stop()
        for name in ROBOTS:
            item(name, ITEM_TYPE_ROBOT).Stop()
        if not any(p.Busy() for p in programs):
            break
        time.sleep(0.2)
    else:
        raise RuntimeError('The cell programs did not stop')
    RDK.Spray_SetState(SPRAY_OFF)
    lamp(False)
    item('Inspection Camera View', ITEM_TYPE_CAMERA).setParam('Open', '0')


def reset():
    RDK.setParam('STOPPED', '0')
    n = int(numbers('N_MOTORS')[0])
    RDK.setSimulationSpeed(numbers('SIM_SPEED')[0])
    RDK.Spray_Clear(-1)
    # The robots keep showing their active frame and tool even when every frame is hidden.
    RDK.Command('ShowCoords', '0')
    lamp(False)
    world = item('Cell', ITEM_TYPE_FRAME)
    for name in ROBOTS:
        item(name, ITEM_TYPE_ROBOT).setJoints(numbers('HOME ' + name))
    belt_in = item('Conveyor In', ITEM_TYPE_ROBOT)
    belt_caps = item('Conveyor Assembler', ITEM_TYPE_ROBOT)
    for k in range(1, n + 1):
        for name in ('Box %d' % k, 'Lid %d' % k, 'Motor %d' % k, 'Cap %d' % k):
            part = item(name, ITEM_TYPE_OBJECT)
            part.setParentStatic(world)
            part.setPoseAbs(pose('POSE ' + name))
        attach_to_belt(motor(k), belt_in)
        attach_to_belt(item('Cap %d' % k, ITEM_TYPE_OBJECT), belt_caps)
        for s in (1, 2):
            item('Screw %d.%d' % (k, s), ITEM_TYPE_OBJECT).setVisible(False)
    for name in RDK.getParam('SIGNALS').split():
        RDK.setParam(name, '0')
    RDK.setParam('RUN', '1')
    item('Inspection Camera View', ITEM_TYPE_CAMERA).setParam('Open', '0')


def inspect(k):
    camera = open_camera()
    r1 = holder()
    step = numbers('INSPECT_STEP_DEG')[0]
    angles = [i * step for i in range(int(round(360 / step)))]
    fractions = []
    for a in angles:
        if not hold():
            return
        r1.MoveJ(j6(a))
        fractions.append(painted_fraction(camera))
    i = min(range(len(angles)), key=lambda n: fractions[n])
    # The camera looks at the side of the motor opposite the gun.
    strip = (angles[i] - 180) % 360
    half = numbers('REPAINT_HALF_DEG')[0]
    window = in_range([strip - half, strip + half])
    RDK.setParam('FOUND_%d' % k, '%.6f' % (strip * 3.141592653589793 / 180))
    RDK.setParam('FRAC_GAP_%d' % k, '%.4f' % fractions[i])
    RDK.setParam('CAMERA_ANGLE_%d' % k, '%.6f' % angles[i])
    RDK.setParam('WINDOW_%d' % k, '%.6f %.6f' % tuple(window))
    RDK.ShowMessage('Motor %d: unpainted strip at %.0f deg (painted fraction %.2f)' % (k, strip, fractions[i]), False)
    r1.MoveJ(j6(window[0]))


def repaint(k):
    r1 = holder()
    window = numbers('WINDOW_%d' % k)
    if not hold():
        return
    r1.setSpeed(-1, numbers('SWEEP_SPEED_DEG')[0])
    lamp(True)
    spray(True)
    r1.MoveJ(j6(window[1]))
    spray(False)
    lamp(False)
    r1.setSpeed(-1, numbers('JOINT_SPEED_DEG')[0])
    if not hold():
        return
    r1.MoveJ(j6(numbers('CAMERA_ANGLE_%d' % k)[0]))
    camera = open_camera()
    after = painted_fraction(camera)
    RDK.setParam('FRAC_AFTER_%d' % k, '%.4f' % after)
    RDK.ShowMessage('Motor %d: painted fraction after the repaint %.2f' % (k, after), False)
    camera.setParam('Open', '0')


def main(args):
    action = args[0]
    k = int(args[1]) if len(args) > 1 else 0
    if action == 'pause':
        RDK.setParam('RUN', '0')
    elif action == 'resume':
        resume()
    elif action == 'stop':
        stop()
    elif action == 'clear':
        stop()
        reset()
    elif action == 'reset':
        reset()
    elif action == 'grab':
        motor(k).setParentStatic(item('Holder Gripper', ITEM_TYPE_TOOL))
        RDK.setParam('T_START_%d' % k, '%.3f' % time.time())
    elif action == 'release':
        motor(k).setParentStatic(box(k))
        RDK.setParam('T_END_%d' % k, '%.3f' % time.time())
    elif action == 'take_cap':
        item('Cap %d' % k, ITEM_TYPE_OBJECT).setParentStatic(item('Assembler Gripper', ITEM_TYPE_TOOL))
    elif action == 'take_motor':
        motor(k).setParentStatic(item('Assembler Gripper', ITEM_TYPE_TOOL))
    elif action == 'regrip':
        motor(k).setParentStatic(item('Holder Gripper', ITEM_TYPE_TOOL))
    elif action == 'take_lid':
        item('Lid %d' % k, ITEM_TYPE_OBJECT).setParentStatic(item('Holder Vacuum', ITEM_TYPE_TOOL))
    elif action == 'close_box':
        item('Lid %d' % k, ITEM_TYPE_OBJECT).setParentStatic(box(k))
    elif action == 'fit_cap':
        item('Cap %d' % k, ITEM_TYPE_OBJECT).setParentStatic(motor(k))
    elif action == 'screw':
        item('Screw %d.%s' % (k, args[2]), ITEM_TYPE_OBJECT).setVisible(True)
    elif action == 'paint_start':
        volume = numbers('SPRAY_VOLUME')
        points = Mat([[volume[i], volume[i + 13]] for i in range(13)])
        spray_id = RDK.Spray_Add(item('Paint Gun', ITEM_TYPE_TOOL), motor(k), RDK.getParam('SPRAY_PARAMS'), points)
        RDK.setParam('SPRAY_ID', str(spray_id))
        lamp(True)
        spray(True)
    elif action == 'spray_on':
        spray(True)
    elif action == 'spray_off':
        spray(False)
    elif action == 'paint_end':
        spray(False)
        lamp(False)
    elif action == 'inspect':
        inspect(k)
    elif action == 'repaint':
        repaint(k)
    else:
        raise RuntimeError('Unknown cell event: ' + action)


if __name__ == '__main__':
    main([a.strip() for a in sys.argv[1:]])
