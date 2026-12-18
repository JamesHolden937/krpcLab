#!/usr/bin/env python3
"""Bench test of the blade model: the Electric Warbird held on the runway by
two launch clamps, flown by the probe pilot (``bladeprobe``), with one motor
or with a second stacked under the blades.

    ./propPitch/tools/benchRig.py --write            # make the three crafts
    ./propPitch/tools/benchRig.py --instance 0 --rig stack
"""
import argparse
import os
import re
import shutil
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT)
from common import paths                                # noqa: E402

CRAFT = os.path.join(ROOT, "saves", "craft")
RIGS = {"single": "RigSingle", "stack": "RigStack", "counter": "RigCounter"}
ROTOR = "rotor.02s_4294310240"
ROTOR2 = "rotor.02s_4294310241"
ROOT_PART = "Mark2Cockpit_4294321150"
STEP = 0.42                 # a rotor.02s's own height: bottom to top node


def parts(text):
    """(header, [part blocks]) of a craft file."""
    bits = re.split(r"(?m)^(?=PART\r?$)", text)
    return bits[0], bits[1:]


def name_of(block):
    return re.search(r"part = (\S+)", block).group(1)


def shift(block, key, index, by):
    def f(m):
        v = m.group(2).split(",")
        v[index] = "%.8g" % (float(v[index]) + by)
        return m.group(1) + ",".join(v)
    return re.sub(r"(\t%s = )(\S+)" % key, f, block, count=1)


def clamp(source, i, x):
    """A launch clamp from another craft, surface-attached under the root."""
    ident = "launchClamp1_42936807%02d" % i
    b = re.sub(r"part = \S+", "part = " + ident, source, count=1)
    b = re.sub(r"persistentId = \d+", "persistentId = %d" % (3060234700 + i),
               b, count=1)
    b = re.sub(r"(\tpos = )\S+", r"\g<1>%.2f,9.2,0" % x, b, count=1)
    b = re.sub(r"(?m)^\t(link|sym) = .*\r?\n", "", b)
    b = re.sub(r"srfN = srfAttach,[^,\r\n]+,[^,\r\n]*,",
               "srfN = srfAttach,%s,," % ROOT_PART, b)
    b = re.sub(r"(\t(?:sidx|sqor|sepI|istg) = )-?\d+", r"\g<1>0", b)
    return ident, b


def build(rig):
    text = open(os.path.join(CRAFT, "SPH", "Electric Warbird.craft"),
                newline="").read()
    head, blocks = parts(text)
    head = head.replace("ship = Electric Warbird", "ship = " + RIGS[rig])
    by = {name_of(b): b for b in blocks}
    eol = "\r\n" if "\r\n" in text else "\n"
    if rig != "single":
        a = by[ROTOR]
        children = re.findall(r"(?m)^\tlink = (\S+)", a)
        top = shift(a.replace("part = " + ROTOR, "part = " + ROTOR2), "pos", 2,
                    STEP)
        top = re.sub(r"persistentId = \d+", "persistentId = 1634471788", top,
                     count=1)
        top = re.sub(r"persistentId = 101466020", "persistentId = 101466021",
                     top)
        top = re.sub(r"attN = bottom,[^_]+_\d+_",
                     "attN = bottom,%s_" % ROTOR, top)
        if rig == "counter":
            top = top.replace("inverted = False", "inverted = True", 1)
        a = re.sub(r"(?m)^\tlink = .*\r?\n", "", a)
        a = a.replace("\tattN = bottom,", "\tlink = %s%s\tattN = bottom,"
                      % (ROTOR2, eol), 1)
        a = re.sub(r"attN = top,[^|]+\|", "attN = top,%s_0|" % ROTOR2, a)
        a = re.sub(r"attN = (N\d_\d),largeFanBlade_\d+_", r"attN = \1,Null_0_", a)
        by[ROTOR] = a
        by[ROTOR2] = top
        for child in children:
            b = shift(by[child], "pos", 2, STEP)
            by[child] = b.replace("attN = bottom,%s_" % ROTOR,
                                  "attN = bottom,%s_" % ROTOR2)
    order = [name_of(b) for b in blocks]
    if rig != "single":
        order.insert(order.index(ROTOR) + 1, ROTOR2)
    donor = open(os.path.join(CRAFT, "VAB",
                              "shuttle first complete test flight.craft"),
                 newline="").read()
    source = next(b for b in parts(donor)[1]
                  if name_of(b).startswith("launchClamp1"))
    clamps = [clamp(source, i, x) for i, x in enumerate((-0.9, 0.9))]
    links = "".join("\tlink = %s%s" % (i, eol) for i, _ in clamps)
    by[ROOT_PART] = by[ROOT_PART].replace("\tattN =", links + "\tattN =", 1)
    out = head + "".join(by[n] for n in order) + "".join(b for _, b in clamps)
    with open(os.path.join(CRAFT, "SPH", RIGS[rig] + ".craft"), "w",
              newline="") as f:
        f.write(out)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--write", action="store_true")
    p.add_argument("--instance", default="0")
    p.add_argument("--rig", default="stack", choices=sorted(RIGS))
    p.add_argument("--seconds", type=float, default=30.0)
    p.add_argument("--set", action="append", default=[])
    sys.path.insert(0, os.path.join(ROOT, "tools"))
    import farmflight
    farmflight.add_arguments(p)
    args = p.parse_args()
    if args.write:
        for rig in RIGS:
            build(rig)
        return
    paths.use_venv()
    import krpc
    rpc, stream = paths.ports(args.instance)
    conn = krpc.connect(name="benchrig", port=rpc)
    sc = conn.space_center
    sdir = os.path.join(paths.instance_dir(args.instance), "saves",
                        "default")
    os.makedirs(os.path.join(sdir, "Ships", "SPH"), exist_ok=True)
    shutil.copy(os.path.join(CRAFT, "SPH", RIGS[args.rig] + ".craft"),
                os.path.join(sdir, "Ships", "SPH"))
    sc.load("qs_prop_noon")                 # noon: the RTGs' and pad's sky
    time.sleep(5.0)
    sc = conn.space_center
    sc.launch_vessel("SPH", RIGS[args.rig], "Runway", recover=True)
    time.sleep(10.0)
    v = sc.active_vessel
    v.control.throttle = 1.0
    print("on the runway: %s, %d parts, %d rotors, %s"
          % (v.name, len(v.parts.all), len(v.parts.robotic_rotors),
             v.situation), flush=True)
    farmflight.install_reaper()
    args.tree = True
    path, timed_out = farmflight.fly(
        args, "prop", "propPitch.tools.bladeprobe",
        list(args.set) + ["RUN_TIME_S=%g" % args.seconds,
                          "LOG_INTERVAL_UT=0"],
        args.seconds * 3 + 120, ports=(rpc, stream))
    print("ksp%s %s %s%s" % (args.instance, args.rig, path,
                             " TIMEOUT" if timed_out else ""))


if __name__ == "__main__":
    main()
