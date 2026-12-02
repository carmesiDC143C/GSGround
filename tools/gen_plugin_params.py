"""Generates the 3ds Max plugin's parameter block, resource IDs and dialog from one table.

Reads the core parameter list (core/include/gsg/params.h, GSG_PARAM_LIST) so the plugin can
never drift from the core. Visible UI controls are listed in VISIBLE below; every other core
parameter is still in the parameter block (saved with the scene, settable from MAXScript,
set by the Scene type preset) but has no control in the panel.

Run from the repository root:  python tools/gen_plugin_params.py
Outputs: plugin/generated/{pb_params.inc, resource.h, gsground.rc}
"""
import os
import re

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, "plugin", "generated")

src = open(os.path.join(ROOT, "core", "include", "gsg", "params.h"), encoding="utf-8").read()
CORE = [m.groups() for m in re.finditer(
    r"X\((\w), (\w+), ([-\w.]+), (\w+), ([-\w.]+), ([-\w.]+)\)", src)]

# name -> (label, tooltip, spinner step)   (order = order in the panel)
VISIBLE = {
    "ground_tolerance": ("Tolerance (m):", "Points closer than this to the ground surface count as ground. Raise for rough or noisy ground.", 0.01),
    "cloth_rigidness": ("Stiffness:", "1 = soft (hills, ridges), 2 = medium, 3 = stiff (flat urban, bridges under big buildings). Roofs showing as ground: raise it. Hilltops cut off: lower it.", 1),
    "cell_size": ("Detail (m):", "Heightfield cell size. Smaller keeps more detail, larger is faster and smoother.", 0.01),
    "fill_radius": ("Fill holes (m):", "Holes under cars, trees and buildings are filled from the surrounding ground up to this distance from data.", 0.25),
    "smooth_strength": ("Smoothing:", "0 = raw heights, 1 = strong smoothing. Curbs and steps stay sharp.", 0.05),
    "target_faces": ("Faces:", "Approximate face count. 0 = full-resolution grid.", 10000),
}

# Plugin-only parameters: (name, kind, default, lo, hi)
EXTRA = [
    ("ply_path", "filename", None, None, None),
    ("scene_type", "int", 0, 0, 3),
    ("display", "int", 0, 0, 2),
    ("auto_update", "bool", 1, 0, 1),
    ("align_node", "node", None, None, None),
    ("node_units_per_ply_unit", "float", 1.0, 1e-4, 10000.0),
    ("axis_fix", "int", 0, 0, 5),
    ("preview_points", "int", 300000, 1000, 5000000),
]

# Plugin-only parameters added later (appended after everything else, IDs stay stable)
LATE_EXTRA = [
    ("axis_override", "int", 0, 0, 7),  # 0 = from splat, 1..6 = +Z -Z +Y -Y +X -X, 7 = auto detect
]

ids = {}
next_id = [1001]


def rid(name):
    if name not in ids:
        ids[name] = next_id[0]
        next_id[0] += 1
    return name


def fnum(v):
    v = float(v)
    return repr(v) + "f" if "e" not in repr(v) else f"{v}f"


lines_enum, lines_pb, lines_read, lines_write = [], [], [], []
strings = {"IDS_LIBDESC": "GS Ground: ground mesh from Gaussian splat captures",
           "IDS_CATEGORY": "GS Tools", "IDS_CLASS_NAME": "GS Ground", "IDS_PARAMS": "GS Ground",
           "IDS_PICK_ALIGN": "Pick the Gaussian Splat object"}

# Parameter IDs are saved in .max files, so they must never move: the first LEGACY_CORE core
# parameters, then the plugin-only ones, then core parameters added later (append-only).
LEGACY_CORE = 41
core = [(n, t, d, lo, hi, True) for (t, n, d, s, lo, hi) in CORE]
all_params = core[:LEGACY_CORE] + [(n, k, d, lo, hi, False) for (n, k, d, lo, hi) in EXTRA] + core[LEGACY_CORE:] \
    + [(n, k, d, lo, hi, False) for (n, k, d, lo, hi) in LATE_EXTRA]
for name, t, d, lo, hi, is_core in all_params:
    pid = f"pb_{name}"
    lines_enum.append(pid)
    sid = rid(f"IDS_PN_{name.upper()}")
    strings[sid] = name.replace("_", " ")
    e = [f"{pid}, _T(\"{name}\")"]
    if t in ("F", "float"):
        e.append(f"TYPE_FLOAT, 0, {sid}, p_default, {fnum(d)}, p_range, {fnum(lo)}, {fnum(hi)}")
        if name in VISIBLE:
            lab, tip, step = VISIBLE[name]
            e.append(f"p_ui, TYPE_SPINNER, EDITTYPE_FLOAT, {rid('IDC_' + name.upper() + '_EDIT')}, "
                     f"{rid('IDC_' + name.upper() + '_SPIN')}, {fnum(step)}")
    elif t in ("I", "C", "int"):
        e.append(f"TYPE_INT, 0, {sid}, p_default, {int(float(d))}, p_range, {int(float(lo))}, {int(float(hi))}")
        if name in VISIBLE:
            lab, tip, step = VISIBLE[name]
            e.append(f"p_ui, TYPE_SPINNER, EDITTYPE_INT, {rid('IDC_' + name.upper() + '_EDIT')}, "
                     f"{rid('IDC_' + name.upper() + '_SPIN')}, {fnum(step)}")
    elif t in ("B", "bool"):
        e.append(f"TYPE_BOOL, 0, {sid}, p_default, {'TRUE' if int(float(d)) else 'FALSE'}")
        if name == "auto_update":
            e.append(f"p_ui, TYPE_SINGLECHECKBOX, {rid('IDC_AUTO_UPDATE')}")
    elif t == "filename":
        e.append(f"TYPE_FILENAME, 0, {sid}, p_default, _T(\"\")")
    elif t == "node":
        e.append(f"TYPE_INODE, 0, {sid}, p_ui, TYPE_PICKNODEBUTTON, {rid('IDC_ALIGN_NODE')}, p_prompt, IDS_PICK_ALIGN")
    if name in VISIBLE:
        tid = rid(f"IDS_TT_{name.upper()}")
        strings[tid] = VISIBLE[name][1]
        e.append(f"p_tooltip, {tid}")
    if name in ("scene_type", "align_node", "display"):
        e.append("p_accessor, &theGSGAccessor")
    e.append("p_end,")
    lines_pb.append("    " + ",\n        ".join(e))
    if is_core:
        if t == "F":
            lines_read.append(f"    p.{name} = (double)pb->GetFloat({pid}, t);")
            lines_write.append(f"    pb->SetValue({pid}, t, (float)p.{name});")
        elif t in ("I", "C"):
            lines_read.append(f"    p.{name} = pb->GetInt({pid}, t);")
            lines_write.append(f"    pb->SetValue({pid}, t, (int)p.{name});")
        else:
            lines_read.append(f"    p.{name} = pb->GetInt({pid}, t) != 0;")
            lines_write.append(f"    pb->SetValue({pid}, t, (int)(p.{name} ? 1 : 0));")

# ----------------------------------------------------------------- dialog layout (DLUs, 108 wide)
W = 108
rc, y = [], 4


def spinner(name):
    global y
    lab = VISIBLE[name][0]
    rc.append(f'    LTEXT           "{lab}",IDC_STATIC,4,{y + 2},52,8')
    rc.append(f'    CONTROL         "",{rid("IDC_" + name.upper() + "_EDIT")},"CustEdit",WS_TABSTOP,56,{y},40,10')
    rc.append(f'    CONTROL         "",{rid("IDC_" + name.upper() + "_SPIN")},"SpinnerControl",0x0,97,{y},7,10')
    y += 13


def combo(idc, label):
    global y
    rid(idc)
    rc.append(f'    LTEXT           "{label}",IDC_STATIC,4,{y + 2},40,8')
    rc.append(f'    COMBOBOX        {idc},44,{y},60,90,CBS_DROPDOWNLIST | WS_VSCROLL | WS_TABSTOP')
    y += 14


def button(idc, text, x=4, w=100, adv=True):
    global y
    rid(idc)
    rc.append(f'    PUSHBUTTON      "{text}",{idc},{x},{y},{w},13')
    if adv:
        y += 16


rc.append(f'    LTEXT           "Splat:",IDC_STATIC,4,{y + 2},24,8')
rc.append(f'    CONTROL         "Pick splat object",IDC_ALIGN_NODE,"CustButton",WS_TABSTOP,28,{y},76,13')
y += 16
button("IDC_REALIGN", "Refresh from splat")
combo("IDC_UP_AXIS", "Up axis:")
combo("IDC_SCENE_TYPE", "Scene type:")
for n in VISIBLE:
    spinner(n)
y += 3
combo("IDC_DISPLAY", "Display:")
rc.append(f'    CONTROL         "Auto update",IDC_AUTO_UPDATE,"Button",BS_AUTOCHECKBOX | WS_TABSTOP,4,{y + 2},54,10')
button("IDC_UPDATE", "Update", x=60, w=44)
button("IDC_EXCLUSION", "Create exclusion splines")
rid("IDC_STATUS")
rc.append(f'    LTEXT           "",IDC_STATUS,4,{y},100,64')
y += 68
rid("IDD_PANEL")

os.makedirs(OUT, exist_ok=True)
hdr = "// Generated by tools/gen_plugin_params.py. Do not edit.\n"
with open(os.path.join(OUT, "resource.h"), "w") as f:
    f.write(hdr + "#pragma once\n#ifndef IDC_STATIC\n#define IDC_STATIC (-1)\n#endif\n")
    sid = 1
    for s in ["IDS_LIBDESC", "IDS_CATEGORY", "IDS_CLASS_NAME", "IDS_PARAMS", "IDS_PICK_ALIGN"]:
        f.write(f"#define {s} {sid}\n"); sid += 1
    for k, v in ids.items():
        f.write(f"#define {k} {v}\n")

with open(os.path.join(OUT, "gsground.rc"), "w", encoding="utf-8") as f:
    f.write(hdr + "#include <windows.h>\n#include \"resource.h\"\n\nLANGUAGE LANG_ENGLISH, SUBLANG_ENGLISH_US\n\n")
    f.write(f"IDD_PANEL DIALOGEX 0, 0, {W}, {y}\nSTYLE DS_SETFONT | WS_CHILD | WS_VISIBLE\nFONT 8, \"MS Sans Serif\", 0, 0, 0x0\nBEGIN\n")
    f.write("\n".join(rc) + "\nEND\n\nSTRINGTABLE\nBEGIN\n")
    for k, v in strings.items():
        f.write(f'    {k} "{v}"\n')
    f.write("END\n\n")
    f.write('VS_VERSION_INFO VERSIONINFO\n FILEVERSION 2,0,0,0\n PRODUCTVERSION 2,0,0,0\n FILEOS 0x40004L\n FILETYPE 0x2L\nBEGIN\n'
            '    BLOCK "StringFileInfo"\n    BEGIN\n        BLOCK "040904b0"\n        BEGIN\n'
            '            VALUE "FileDescription", "GS Ground for 3ds Max"\n            VALUE "FileVersion", "2.0.0"\n'
            '            VALUE "OriginalFilename", "GSGround.dlo"\n            VALUE "ProductName", "GS Ground"\n'
            '            VALUE "ProductVersion", "2.0.0"\n        END\n    END\n'
            '    BLOCK "VarFileInfo"\n    BEGIN\n        VALUE "Translation", 0x409, 1200\n    END\nEND\n')

with open(os.path.join(OUT, "pb_params.inc"), "w") as f:
    f.write(hdr)
    f.write("#ifdef GSG_PB_ENUM\nenum GSGParamID {\n    " + ",\n    ".join(lines_enum) + "\n};\n#endif\n\n")
    f.write("#ifdef GSG_PB_DESC\n" + "\n".join(lines_pb) + "\n#endif\n\n")
    f.write("#ifdef GSG_PB_IO\nstatic void ReadCoreParams(IParamBlock2* pb, TimeValue t, gsg::Params& p) {\n"
            + "\n".join(lines_read) + "\n}\n\nstatic void WriteCoreParams(IParamBlock2* pb, TimeValue t, const gsg::Params& p) {\n"
            + "\n".join(lines_write) + "\n}\n#endif\n")
print(f"{len(all_params)} parameters, {len(VISIBLE)} visible core spinners, dialog height {y} DLU -> {OUT}")
