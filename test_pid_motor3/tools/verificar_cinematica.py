"""Comprueba que la cinemática del firmware da los mismos números que robot.py.

Ejemplos:
    python verificar_cinematica.py                      # sin placa: compila el código del firmware en la compu
    python verificar_cinematica.py --puerto /dev/cu.usbserial-0001   # en la placa, con el comando "cine"
    python verificar_cinematica.py --generar-header     # regenera los casos de la prueba unitaria

Qué compara, para 20 velocidades del robot (vx, vy, w):
  * las 3 velocidades de rueda (rad/s) ya saturadas, contra robot.omni_wheels(),
  * que la cinemática directa regrese la velocidad que se pidió (por el factor de escala),
  * que las constantes de src/config.h sean las de robot.py.

Sin --puerto compila tools/cine_cli.cpp + lib/control/src/control/cinematica.cpp con el
compilador de C++ de la compu. Es exactamente el mismo código que corre en la ESP32-S3.
"""

from __future__ import annotations

import argparse
import importlib.util
import math
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

TOOLS_FOLDER = Path(__file__).resolve().parent
PROJECT_FOLDER = TOOLS_FOLDER.parent
ROBOT_PY_REFERENCE = TOOLS_FOLDER / "referencia" / "robot.py"
TEST_HEADER = PROJECT_FOLDER / "test" / "test_cinematica" / "casos_robot_py.h"

# The 20 cases: the moves of the sequence, a few that saturate with robot.py's
# MAX_RPM = 440 (rim speed > ~1.2 m/s), basic.py's limits and some odd mixes.
CASES = [
    (0.30, 0.00, 0.0),     # forward
    (-0.30, 0.00, 0.0),    # backward
    (0.00, 0.30, 0.0),     # left
    (0.00, -0.30, 0.0),    # right
    (0.20, 0.20, 0.0),     # diagonal
    (-0.20, 0.15, 0.0),
    (0.00, 0.00, 6.0),     # counterclockwise spin
    (0.00, 0.00, -6.0),    # clockwise spin
    (0.50, 0.00, 8.0),     # the sequence's "saturacion" case
    (1.50, 0.00, 0.0),     # saturates: 57.7 rad/s > 46.1
    (0.00, 1.50, 0.0),     # saturates
    (1.00, 1.00, 10.0),    # saturates
    (0.80, 0.00, 8.0),     # basic.py's V_MAX and W_MAX
    (0.00, 0.00, 40.0),    # a spin that saturates
    (0.10, -0.05, 2.0),
    (0.00, 0.00, 0.0),     # standing still
    (-0.70, 0.40, -5.0),
    (0.25, -0.60, 3.5),
    (1.20, -1.20, -20.0),  # saturates
    (0.05, 0.02, 0.5),
]

# global_to_local(vx_g, vy_g, theta_degrees)
GLOBAL_CASES = [
    (1.0, 0.0, 0.0),
    (1.0, 0.0, 90.0),
    (0.0, 1.0, 90.0),
    (0.5, -0.3, 45.0),
    (-0.2, 0.7, -120.0),
    (0.3, 0.3, 180.0),
]


def load_robot_py(path):
    path = Path(path)
    if not path.exists():
        sys.exit(f"No encontré robot.py en {path}")
    spec = importlib.util.spec_from_file_location("robot_referencia", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    module.PATH = path
    return module


def expected(robot, vx, vy, w):
    """What robot.py says: saturated wheels, the factor, and the unsaturated wheels."""
    saturated = robot.omni_wheels(vx, vy, w)
    # Unsaturated: the same formula without saturate(). I evaluate it with robot.py's
    # own constants instead of copying the formula a second time.
    saved = robot.MAX_W_WHEEL
    robot.MAX_W_WHEEL = math.inf
    try:
        raw_speeds = robot.omni_wheels(vx, vy, w)
    finally:
        robot.MAX_W_WHEEL = saved
    maximum = max(abs(x) for x in raw_speeds)
    factor = robot.MAX_W_WHEEL / maximum if maximum > robot.MAX_W_WHEEL else 1.0
    return saturated, raw_speeds, factor


def pairs(line):
    """'# CINE vx=1 vy=2' → {'vx': 1.0, 'vy': 2.0}"""
    out = {}
    for token in line.lstrip("#").split():
        if "=" in token:
            k, v = token.split("=", 1)
            try:
                out[k] = float(v)
            except ValueError:
                out[k] = v
    return out


# ============================================================================
# Getting the firmware's numbers
# ============================================================================

def firmware_on_computer(cases):
    compiler = shutil.which("c++") or shutil.which("g++") or shutil.which("clang++")
    if not compiler:
        sys.exit("No encontré un compilador de C++ (c++, g++ o clang++). Usa --puerto con la placa.")
    with tempfile.TemporaryDirectory() as tmp:
        exe = Path(tmp) / "cine_cli"
        cmd = [compiler, "-std=c++17", "-O2",
               "-I", str(PROJECT_FOLDER / "lib" / "control" / "src"),
               "-I", str(PROJECT_FOLDER / "src"),
               str(TOOLS_FOLDER / "cine_cli.cpp"),
               str(PROJECT_FOLDER / "lib" / "control" / "src" / "control" / "cinematica.cpp"),
               "-o", str(exe)]
        r = subprocess.run(cmd, capture_output=True, text=True)
        if r.returncode != 0:
            sys.exit("No compiló cine_cli:\n" + r.stderr)
        entry = "\n".join(f"{vx!r} {vy!r} {w!r}" for vx, vy, w in cases) + "\n"
        r = subprocess.run([str(exe)], input=entry, capture_output=True, text=True)
        if r.returncode != 0:
            sys.exit("cine_cli falló:\n" + r.stdout + r.stderr)
    lines = r.stdout.splitlines()
    info = pairs(next(l for l in lines if l.startswith("# CINE_INFO")))
    rows = [pairs(l) for l in lines if l.startswith("# CINE ")]
    return info, rows


def firmware_on_board(cases, port, baud, board_name="esp32s3"):
    sys.path.insert(0, str(TOOLS_FOLDER))
    import prueba_pid  # noqa: E402  (needs pyserial)

    board = prueba_pid.Board(port, baud or prueba_pid.BAUD_BY_BOARD[board_name], board_name)
    rows = []
    info = {}
    try:
        board.send("cine")
        info = wait(board, "# CINE_INFO")
        for vx, vy, w in cases:
            board.send(f"cine {vx!r} {vy!r} {w!r}")
            rows.append(wait(board, "# CINE "))
    finally:
        board.close()
    return info, rows


def wait(board, prefix, timeout_s=2.0):
    import time
    end = time.time() + timeout_s
    while time.time() < end:
        line = board.read_line()
        if line and line.startswith(prefix):
            return pairs(line)
        if line and line.startswith("# ERROR"):
            sys.exit(f"La placa contestó: {line}")
    sys.exit(f"No llegó '{prefix}' de la placa.")


# ============================================================================
# Comparing
# ============================================================================

def near(a, b, rel=2e-5, abs_tol=2e-5):
    # float32 on the board against float64 in Python: ~7 significant digits.
    return abs(a - b) <= abs_tol + rel * max(abs(a), abs(b))


def compare(robot, info, rows):
    print(f"robot.py: {robot.PATH}")
    ok_total = True

    print("\nConstantes (src/config.h contra robot.py):")
    constants = [
        ("radio de rueda R", info["R"], robot.WHEEL_RADIUS),
        ("distancia al centro L", info["L"], robot.CENTRAL_DIST_WHEEL),
        ("velocidad máxima de rueda (rad/s)", info["max_rad_s"], robot.MAX_W_WHEEL),
    ]
    angles = [float(a) for a in str(info["angulos"]).split("/")]
    for i, a in enumerate(robot.ANGLES_OMNI):
        constants.append((f"ángulo rueda {i}", angles[i], float(a)))
    for name, fw, py in constants:
        ok = near(fw, py, rel=1e-6, abs_tol=1e-6)
        ok_total &= ok
        print(f"  {'OK ' if ok else 'MAL'} {name:<36} firmware {fw:<12.6g} robot.py {py:.6g}")
    expected_det = None
    if tuple(robot.ANGLES_OMNI) == (90, 180, 270):
        expected_det = 2 * robot.CENTRAL_DIST_WHEEL
        ok = near(info["det"], expected_det, rel=1e-5)
        ok_total &= ok
        print(f"  {'OK ' if ok else 'MAL'} {'determinante = 2L':<36} firmware {info['det']:.6f}"
              f"   2L {expected_det:.6f}")

    print(f"\n{'#':>2}  {'vx':>6} {'vy':>6} {'w':>6} | {'w0 fw':>9} {'w0 py':>9} {'w1 fw':>9} "
          f"{'w1 py':>9} {'w2 fw':>9} {'w2 py':>9} | {'factor':>6} | ida/vuelta | ok")
    for k, (row, (vx, vy, w)) in enumerate(zip(rows, CASES), start=1):
        sat, _, factor = expected(robot, vx, vy, w)
        fw = [row["w0"], row["w1"], row["w2"]]
        ok_wheels = all(near(a, b) for a, b in zip(fw, sat))
        ok_factor = near(row["factor"], factor)
        # Forward kinematics on the saturated wheels must give back (vx, vy, w) * factor.
        trip_out = [row["dvx"], row["dvy"], row["dw"]]
        trip_back = [vx * factor, vy * factor, w * factor]
        ok_forward = all(near(a, b, rel=5e-5, abs_tol=5e-5) for a, b in zip(trip_out, trip_back))
        ok = ok_wheels and ok_factor and ok_forward
        ok_total &= ok
        print(f"{k:>2}  {vx:>6.2f} {vy:>6.2f} {w:>6.1f} | "
              + " ".join(f"{a:>9.4f} {b:>9.4f}" for a, b in zip(fw, sat))
              + f" | {row['factor']:>6.3f} | {'sí' if ok_forward else 'NO':>10} | {'OK' if ok else 'MAL'}")

    print("\n" + ("Todo coincide con robot.py." if ok_total else "HAY DIFERENCIAS con robot.py."))
    return ok_total


# ============================================================================
# Unit-test header
# ============================================================================

def generate_header(robot, path=TEST_HEADER):
    def f(x):
        # C++ needs "440.0f", not "440f" (and "0f" would even read as octal).
        text = f"{float(x):.9g}"
        if not any(c in text for c in ".e"):
            text += ".0"
        return text + "f"

    lines = [
        "// casos_robot_py.h",
        f"// Generated by tools/verificar_cinematica.py from {Path(robot.PATH).name}. Don't edit it by hand:",
        "// run `python tools/verificar_cinematica.py --generar-header` again instead.",
        "// These are robot.py's own numbers (float64), used by test_cinematica.",
        "",
        "#pragma once",
        "",
        "namespace robot_py_cases {",
        "",
        f"constexpr float WHEEL_RADIUS = {f(robot.WHEEL_RADIUS)};",
        f"constexpr float CENTRAL_DIST_WHEEL = {f(robot.CENTRAL_DIST_WHEEL)};",
        f"constexpr float MAX_RPM = {f(robot.MAX_RPM)};",
        f"constexpr float MAX_W_WHEEL = {f(robot.MAX_W_WHEEL)};",
        "constexpr float ANGLES_OMNI[3] = {" + ", ".join(f(a) for a in robot.ANGLES_OMNI) + "};",
        "",
        "struct Case {",
        "  float vx, vy, w;",
        "  float saturated[3];    // robot.omni_wheels(vx, vy, w)",
        "  float unsaturated[3];  // the same without saturate()",
        "  float factor;",
        "};",
        "",
        "constexpr Case CASES[] = {",
    ]
    for vx, vy, w in CASES:
        sat, raw, factor = expected(robot, vx, vy, w)
        lines.append(
            f"  {{{f(vx)}, {f(vy)}, {f(w)}, {{{', '.join(f(x) for x in sat)}}}, "
            f"{{{', '.join(f(x) for x in raw)}}}, {f(factor)}}},")
    lines += [
        "};",
        "constexpr int NUM_CASES = sizeof(CASES) / sizeof(CASES[0]);",
        "",
        "struct GlobalCase {",
        "  float vx_g, vy_g, theta_deg;",
        "  float vx, vy;   // robot.global_to_local(vx_g, vy_g, theta_deg)",
        "};",
        "",
        "constexpr GlobalCase GLOBALS[] = {",
    ]
    for vxg, vyg, th in GLOBAL_CASES:
        vx, vy = robot.global_to_local(vxg, vyg, th)
        lines.append(f"  {{{f(vxg)}, {f(vyg)}, {f(th)}, {f(vx)}, {f(vy)}}},")
    lines += [
        "};",
        "constexpr int NUM_GLOBALS = sizeof(GLOBALS) / sizeof(GLOBALS[0]);",
        "",
        "}  // namespace robot_py_cases",
        "",
    ]
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("\n".join(lines), encoding="utf-8")
    print(f"Escribí {path}")


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--robot-py", default=str(ROBOT_PY_REFERENCE),
                   help="robot.py contra el que se compara (por defecto la copia en tools/referencia)")
    p.add_argument("--puerto", dest="port", metavar="PUERTO", help="comparar contra la placa (comando 'cine') en vez de la compu")
    p.add_argument("--placa", dest="board", choices=("esp32s3", "esp32", "mega"), default="esp32s3",
                   help="placa conectada (por defecto esp32s3)")
    p.add_argument("--baudios", dest="baud", metavar="BAUDIOS", type=int, default=None,
                   help="por defecto los de la placa: 921600 (esp32, esp32s3) o 500000 (mega)")
    p.add_argument("--generar-header", dest="generate_header", action="store_true",
                   help="regenerar test/test_cinematica/casos_robot_py.h y salir")
    args = p.parse_args()

    robot = load_robot_py(args.robot_py)
    if args.generate_header:
        generate_header(robot)
        return

    if args.port:
        info, rows = firmware_on_board(CASES, args.port, args.baud, args.board)
    else:
        info, rows = firmware_on_computer(CASES)
    if len(rows) != len(CASES):
        sys.exit(f"Esperaba {len(CASES)} respuestas y llegaron {len(rows)}.")
    sys.exit(0 if compare(robot, info, rows) else 1)


if __name__ == "__main__":
    main()
