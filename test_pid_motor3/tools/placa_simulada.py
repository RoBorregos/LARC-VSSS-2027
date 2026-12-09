"""The simulated board: the test firmware running on the computer with simulated
motors, so prueba_pid.py and prueba_omni.py can run without the ESP32 (--sim).

It's the same firmware code that goes on the board (pruebas, comandos, the
scheduler, the CSV formatting and lib/control), built for the computer with
"pio run -e sim". Only the pins, the encoders and the motors are fake
(lib/sim). I talk to it over stdin/stdout instead of a serial port:

    me → program:  a firmware command, or "@correr <ms>" / "@esperar <ms>" / "@salir"
    program → me:  whatever the firmware printed, then "@listo"

SimulatedBoard has the same methods as prueba_pid.Board (command, run,
send, read_line, close), so the tools don't care which one they get.

What it can catch: wrong commands, a test that doesn't stop, the CSV columns,
safety (watchdog, stall, wrong encoder direction), the kinematics, the PID
logic. What it can't: the real motor's numbers (K, τ, dead zone, current), noise,
the real serial link at 921600, the PCB pins. Those still need the board.
"""

from __future__ import annotations

import collections
import os
import shutil
import subprocess
import sys
from pathlib import Path

TOOLS_FOLDER = Path(__file__).resolve().parent
PROJECT_FOLDER = TOOLS_FOLDER.parent
sys.path.insert(0, str(TOOLS_FOLDER))

import prueba_pid  # noqa: E402

PROGRAM = PROJECT_FOLDER / ".pio" / "build" / "sim" / ("program.exe" if os.name == "nt" else "program")


def find_pio():
    """pio from the PATH, or the one the PlatformIO installer leaves in ~/.platformio."""
    for name in ("pio", "platformio"):
        path = shutil.which(name)
        if path:
            return path
    folder = Path.home() / ".platformio" / "penv" / ("Scripts" if os.name == "nt" else "bin")
    for name in ("pio", "pio.exe", "platformio", "platformio.exe"):
        if (folder / name).exists():
            return str(folder / name)
    return None


def build():
    """Builds the simulated firmware. pio only recompiles what changed, so after
    the first time this takes a second or two and the program always matches src/."""
    pio = find_pio()
    if pio is None:
        if PROGRAM.exists():
            print("  (No encontré pio; uso el simulador que ya estaba compilado.)")
            return PROGRAM
        sys.exit("No encontré PlatformIO (pio) para compilar el simulador.\n"
                 "Instálalo (README, sección 3) o compílalo tú: pio run -e sim")
    r = subprocess.run([pio, "run", "-e", "sim", "-d", str(PROJECT_FOLDER)],
                       capture_output=True, text=True)
    if r.returncode != 0 or not PROGRAM.exists():
        print((r.stdout + r.stderr)[-4000:])
        sys.exit("No compiló el firmware para la compu (pio run -e sim). El error está arriba.")
    return PROGRAM


class SimulatedBoard(prueba_pid.Board):
    """prueba_pid.Board, but the firmware runs on the computer. I only override
    the transport; command() is the real board's, so it reacts the same way."""

    def __init__(self, vbat=None, gains=None, mirrored=(), ab_swapped=(),
                 ppr_real=None, stall=None, no_channel_b=False):
        program = build()
        cmd = [str(program)]
        description = []
        if vbat is not None:
            cmd += ["--vbat", str(vbat)]
            description.append(f"batería real {vbat} V")
        if gains:
            cmd += ["--ganancias", gains]
            description.append(f"ganancias {gains}")
        for i in mirrored or ():
            cmd += ["--al-reves", str(i)]
            description.append(f"motor {i} al revés")
        for i in ab_swapped or ():
            cmd += ["--ab-al-reves", str(i)]
            description.append(f"encoder {i} con A/B al revés")
        if ppr_real is not None:
            cmd += ["--ppr-real", str(ppr_real)]
            description.append(f"ppr real {ppr_real:g}")
        if stall:
            cmd += ["--trabar", stall]
            description.append(f"trabar {stall}")
        if no_channel_b:
            cmd.append("--sin-canal-b")
            description.append("sin canal B")

        self._rest = collections.deque()
        self.proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                     text=True, bufsize=1)
        self._talk(None)      # the power-on messages (LISTO, CONFIG)
        self._rest.clear()
        print("Placa SIMULADA (firmware en la compu, motores de mentiritas)"
              + (f": {', '.join(description)}." if description else "."))

    @classmethod
    def from_args(cls, args):
        return cls(vbat=args.sim_vbat, gains=args.sim_gains,
                   mirrored=args.sim_mirrored, ab_swapped=args.sim_ab_swapped,
                   ppr_real=args.sim_ppr_real, stall=args.sim_stall,
                   no_channel_b=args.sim_no_channel_b)

    def _talk(self, line):
        """Sends one line (or nothing) and keeps everything up to '@listo'."""
        if line is not None:
            try:
                self.proc.stdin.write(line + "\n")
                self.proc.stdin.flush()
            except BrokenPipeError:
                sys.exit("El simulador se cerró antes de tiempo.")
        while True:
            out_line = self.proc.stdout.readline()
            if out_line == "":
                sys.exit("El simulador se cerró antes de tiempo.")
            out_line = out_line.strip()
            if out_line == "@listo":
                return
            if out_line:
                self._rest.append(out_line)

    # --- Same interface as prueba_pid.Board ---

    def send(self, text):
        self._talk(text)

    def read_line(self):
        return self._rest.popleft() if self._rest else None

    def run(self, text, timeout_s):
        """Sends the test and lets simulated time run until '# FIN' (pinging every
        250 ms, like the real script). timeout_s is simulated time here."""
        capture = prueba_pid.Capture(text, progress=False)
        self.send(text)
        self.send(f"@correr {int(timeout_s * 1000)}")
        while (line := self.read_line()) is not None:
            if capture.add(line):
                self._rest.clear()
                return capture.lines
        print("  Se acabó el tiempo (simulado) esperando '# FIN'; apago el motor.")
        self.send("alto")
        return capture.lines

    def close(self):
        try:
            self._talk("alto")
            self.proc.stdin.write("@salir\n")
            self.proc.stdin.close()
        except (BrokenPipeError, OSError, SystemExit):
            pass
        try:
            self.proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            self.proc.kill()


def add_arguments(parser):
    """The --sim options, shared by prueba_pid.py and prueba_omni.py."""
    g = parser.add_argument_group("sin placa (firmware simulado en la compu)")
    g.add_argument("--sim", action="store_true",
                   help="correr el firmware en la compu con motores simulados (pio run -e sim)")
    g.add_argument("--sim-vbat", type=float, help="voltaje REAL de la batería simulada (por defecto 7.4)")
    g.add_argument("--sim-ganancias", dest="sim_gains", metavar="SIM_GANANCIAS", help="ganancia de cada motor simulado, ej. 1,0.9,1.08")
    g.add_argument("--sim-al-reves", dest="sim_mirrored", type=int, action="append", choices=(0, 1, 2),
                   help="ese motor está montado al revés (se puede repetir)")
    g.add_argument("--sim-ab-al-reves", dest="sim_ab_swapped", type=int, action="append", choices=(0, 1, 2),
                   help="ese encoder tiene A y B cruzados (se puede repetir)")
    g.add_argument("--sim-ppr-real", type=float, help="pulsos por vuelta que de verdad dan (ej. 826)")
    g.add_argument("--sim-trabar", dest="sim_stall", metavar="I:DESDE:HASTA",
                   help="detener la rueda I entre DESDE y HASTA ms después de '# INICIO'")
    g.add_argument("--sim-sin-canal-b", dest="sim_no_channel_b", action="store_true", help="como si el canal B no estuviera cableado")
