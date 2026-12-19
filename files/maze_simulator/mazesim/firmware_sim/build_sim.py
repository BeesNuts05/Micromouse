#!/usr/bin/env python3
"""Compile an Arduino sketch together with the fake ESP32 into a program you can run on the PC.

    python build_sim.py                      (builds firmware/micromouse)
    python build_sim.py path/to/my_sketch    (any sketch folder)

Needs a C++ compiler (g++). On Windows the easiest is w64devkit: download the zip from
https://github.com/skeeto/w64devkit/releases, unzip it to C:\\w64devkit - this script looks there.
"""
import glob, os, shutil, subprocess, sys

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_SKETCH = os.path.join(HERE, "firmware", "micromouse")


def exe_for(sketch):
    name = os.path.basename(os.path.normpath(sketch)) or "sketch"
    return os.path.join(HERE, "build", name + "_sim" + (".exe" if os.name == "nt" else ""))

WIN_GXX_PLACES = [r"C:\w64devkit\bin", r"C:\msys64\ucrt64\bin", r"C:\msys64\mingw64\bin",
                  r"C:\mingw64\bin", r"C:\winlibs\mingw64\bin", r"C:\Program Files\w64devkit\bin",
                  os.path.expanduser(r"~\w64devkit\bin"), os.path.expanduser(r"~\Desktop\w64devkit\bin"),
                  os.path.expanduser(r"~\Downloads\w64devkit\bin")]


def find_gxx():
    g = shutil.which("g++")
    if g: return g
    if os.name == "nt":
        for d in WIN_GXX_PLACES:
            p = os.path.join(d, "g++.exe")
            if os.path.exists(p): return p
        for p in (glob.glob(r"C:\*\bin\g++.exe") + glob.glob(r"C:\*\*\bin\g++.exe")
                  + glob.glob(os.path.expanduser(r"~\*\bin\g++.exe")) + glob.glob(os.path.expanduser(r"~\*\*\bin\g++.exe"))):
            return p
    return None


def sources(sketch):
    inos = sorted(glob.glob(os.path.join(sketch, "*.ino")))
    cpps = sorted(glob.glob(os.path.join(sketch, "*.cpp")) + glob.glob(os.path.join(sketch, "*.c")))
    return inos, cpps


def needs_build(sketch):
    exe = exe_for(sketch)
    if not os.path.exists(exe): return True
    t = os.path.getmtime(exe)
    files = glob.glob(os.path.join(sketch, "*")) + glob.glob(os.path.join(HERE, "sim", "**", "*"), recursive=True)
    return any(os.path.getmtime(f) > t for f in files if os.path.isfile(f))


def build(sketch=DEFAULT_SKETCH, log=print, force=False):
    """Returns (ok, exe_path_or_error_text)."""
    sketch = os.path.abspath(sketch)
    if not os.path.isdir(sketch): return False, f"Sketch folder not found: {sketch}"
    EXE = exe_for(sketch)
    if not force and not needs_build(sketch): return True, EXE
    gxx = find_gxx()
    if not gxx:
        return False, ("No C++ compiler (g++) found.\n"
                       "Windows: download w64devkit (github.com/skeeto/w64devkit/releases),\n"
                       "unzip it so that C:\\w64devkit\\bin\\g++.exe exists, then try again.\n"
                       "Mac: run  xcode-select --install   Linux: install g++.")
    inos, cpps = sources(sketch)
    if not inos: return False, f"No .ino file in {sketch}"
    os.makedirs(os.path.dirname(EXE), exist_ok=True)
    cmd = [gxx, "-std=gnu++17", "-O2", "-DMM_SIM=1", "-DARDUINO=10819", "-DESP32", "-DARDUINO_ARCH_ESP32",
           "-Wall", "-Wno-unused-function", "-Wno-unused-variable", "-Wno-misleading-indentation",
           "-I" + os.path.join(HERE, "sim", "include"), "-I" + sketch,
           "-x", "c++", *inos, "-x", "none", *cpps, os.path.join(HERE, "sim", "src", "sim_core.cpp"), os.path.join(HERE, "sim", "src", "net.cpp"),
           "-I" + os.path.join(HERE, "sim", "src"), "-o", EXE]
    if os.name == "nt": cmd += ["-static", "-lws2_32", "-lwinmm"]
    else: cmd += ["-pthread"]
    log(f"Compiling {os.path.basename(sketch)} with {gxx} ...")
    try:
        r = subprocess.run(cmd, capture_output=True, text=True,
                           creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
    except OSError as e:
        return False, f"Could not run the compiler: {e}"
    out = (r.stdout + r.stderr).strip()
    if r.returncode != 0:
        return False, out or "Compiler failed"
    if out: log(out)
    return True, EXE


if __name__ == "__main__":
    ok, res = build(sys.argv[1] if len(sys.argv) > 1 else DEFAULT_SKETCH, force=True)
    print("Built " + res if ok else res)
    sys.exit(0 if ok else 1)
