"""Corre las pruebas del motor desde la compu y analiza los resultados.

Ejemplos:
    python prueba_pid.py escalon --pwm 150
    python prueba_pid.py zona
    python prueba_pid.py pid --kp 28.9 --ki 115.5 --t1 6 --t2 3
    python prueba_pid.py pid --t1 6 --t2 3 --reset --umbral 0.1        # error 2 tal cual
    python prueba_pid.py pid --t1 6 --t2 3 --reset --umbral 0.1 --fix-reset
    python prueba_pid.py vueltas --n 10
    python prueba_pid.py analizar ../datos/2026-11-27_17-02-11_escalon.csv
    python prueba_pid.py ejemplo                                       # sin placa
    python prueba_pid.py leer-eeprom --placa mega                      # lo que guardó la Mega sola
    python prueba_pid.py leer-eeprom --placa esp32s3                   # lo que guardó una ESP32 sola (LittleFS)
    python prueba_pid.py pid --t1 6 --t2 3 --sim                       # sin placa: el firmware
                                                                       # simulado (pio run -e sim)

Cada prueba se guarda en test_pid_motor/datos/AAAA-MM-DD_HH-MM-SS_<modo>.csv
(con los renglones '#' del firmware) y al lado su gráfica .png. Con --sim van a
datos/sim/ (terminan en _sim.csv) y usan su propio modelo (datos/sim/modelo_sim.json),
así nunca se mezclan con lo que mediste con el motor de verdad.

Mientras corre la prueba, el script manda "ping" cada 250 ms para que el
watchdog del firmware no apague el motor. Si cierras el script (o lo
interrumpes con Ctrl+C), el motor se apaga solo.
"""

from __future__ import annotations

import argparse
import sys
import time
from datetime import datetime
from pathlib import Path

TOOLS_FOLDER = Path(__file__).resolve().parent
sys.path.insert(0, str(TOOLS_FOLDER))

import analisis  # noqa: E402

PING_PERIOD_S = 0.25

# Baudios por placa; deben coincidir con BAUD_RATE de src/config.h y monitor_speed de
# platformio.ini. La Mega (16 MHz) no aguanta 921600: usa 500000 (error 0 %).
BAUD_BY_BOARD = {"esp32s3": 921600, "esp32": 921600, "mega": 500000}
# Abrir el puerto reinicia la Mega (DTR) y el bootloader tarda ~2 s en soltarla:
# lo que se mande antes se pierde.
MEGA_RESET_WAIT_S = 2.0


def add_board_option(parser):
    """--placa y --baudios, iguales en todos los scripts que hablan con la placa."""
    parser.add_argument("--placa", dest="board", choices=sorted(BAUD_BY_BOARD), default="esp32s3",
                        help="placa conectada (por defecto esp32s3). Fija los baudios y, en la mega, "
                             "la espera del reinicio")
    parser.add_argument("--baudios", dest="baud", metavar="BAUDIOS", type=int, default=None,
                        help="por defecto los de la placa: 921600 (esp32, esp32s3) o 500000 (mega)")


def resolve_baud(args):
    return args.baud or BAUD_BY_BOARD[getattr(args, "board", "esp32s3")]


# ============================================================================
# Talking to the board
# ============================================================================

def find_port():
    """If there's only one USB port connected, I use that one."""
    from serial.tools import list_ports

    ports = [p for p in list_ports.comports() if p.vid is not None]
    if len(ports) == 1:
        return ports[0].device
    if not ports:
        sys.exit("No encontré ninguna placa conectada por USB. ¿Está conectada?")
    listing = "\n  ".join(f"{p.device}  ({p.description})" for p in ports)
    sys.exit(f"Hay varios puertos; elige uno con --puerto:\n  {listing}")


class Capture:
    """What the firmware sends during one test, from '# CONFIG' (it prints it when
    each test starts) to '# FIN'. I use it for the real board and for the
    simulated one, so both save exactly the same thing."""

    def __init__(self, text, progress=True):
        self.text = text
        self.progress = progress
        self.capturing = False
        self.lines = []
        self.data = 0

    def add(self, line):
        """Takes one line; returns True once '# FIN' arrived."""
        if line.startswith("# CONFIG"):
            self.capturing = True
        if not self.capturing:
            if line.startswith("# ERROR"):
                sys.exit(f"La placa rechazó '{self.text}': {line}")
            if line.startswith("# AVISO"):
                print(f"  {line}")
            return False
        self.lines.append(line)
        if line.startswith("#"):
            if not line.startswith("# CONFIG"):
                print(f"  {line}")
            if line.startswith("# FIN"):
                print(f"  ({self.data} renglones de datos)")
                return True
        elif not line.startswith("tiempo_ms"):
            self.data += 1
            if self.progress and self.data % 40 == 0:
                # The row's own time, so it's right at 10 ms and at 25 ms.
                t_ms = line.split(",", 1)[0]
                try:
                    print(f"  ... {float(t_ms) / 1000:.0f} s", flush=True)
                except ValueError:
                    pass
        return False


class Board:
    def __init__(self, port, baud, board="esp32s3"):
        import serial

        self.baud = baud
        self.ser = serial.Serial()
        self.ser.port = port
        self.ser.baudrate = baud
        self.ser.timeout = 0.05
        if board != "mega":
            # On many ESP32 boards, toggling DTR/RTS when the port opens resets the board.
            self.ser.dtr = False
            self.ser.rts = False
        # On the Mega the reset on open is normal (DTR → bootloader): don't fight it, wait it out.
        self.ser.open()
        self._rest = b""
        print(f"Conectado a {port} a {baud} baudios.")
        if board == "mega":
            print(f"Esperando {MEGA_RESET_WAIT_S:g} s a que la Mega termine de reiniciarse...")
            time.sleep(MEGA_RESET_WAIT_S)
            self._wait_ready(timeout_s=8.0)
        else:
            self._wait_ready()

    def send(self, text):
        self.ser.write((text + "\n").encode())

    def read_line(self):
        """Returns a whole line, or None if it hasn't arrived yet."""
        while b"\n" not in self._rest:
            chunk = self.ser.read(256)
            if not chunk:
                return None
            self._rest += chunk
        line, self._rest = self._rest.split(b"\n", 1)
        return line.decode(errors="replace").strip()

    def _wait_ready(self, timeout_s=5.0):
        time.sleep(0.3)
        self.ser.reset_input_buffer()
        end = time.time() + timeout_s
        next_print = 0.0
        while time.time() < end:
            if time.time() >= next_print:
                self.send("alto")
                self.send("config")
                next_print = time.time() + 1.0
            line = self.read_line()
            if line and line.startswith("# CONFIG"):
                return
        sys.exit("La placa no contesta. Revisa:\n"
                 "  - que el firmware test_pid_motor esté cargado,\n"
                 f"  - el puerto (--puerto), la placa (--placa) y los baudios (--baudios; ahora {self.baud}, como en platformio.ini),\n"
                 "  - que no tengas el monitor serie (pio device monitor) abierto en el mismo puerto.")

    def command(self, text, timeout_s=1.5):
        """Sends a command and waits for '# OK' or '# ERROR'."""
        self.send(text)
        end = time.time() + timeout_s
        while time.time() < end:
            line = self.read_line()
            if not line:
                continue
            if line.startswith("# AVISO"):
                print(f"  {line}")
            elif line.startswith("# OK"):
                print(f"  > {text:<22} {line}")
                return line
            elif line.startswith("# ERROR"):
                self.send("alto")
                sys.exit(f"La placa rechazó '{text}': {line}")
        self.send("alto")
        sys.exit(f"No llegó respuesta a '{text}'.")

    def run(self, text, timeout_s):
        """Sends the test and collects everything up to '# FIN'. Returns the lines."""
        self.send(text)
        capture = Capture(text)
        end = time.time() + timeout_s
        next_ping = 0.0
        try:
            while time.time() < end:
                if time.time() >= next_ping:
                    self.send("ping")
                    next_ping = time.time() + PING_PERIOD_S
                line = self.read_line()
                if line and capture.add(line):
                    return capture.lines
            print("  Se acabó el tiempo esperando '# FIN'; apago el motor.")
        except KeyboardInterrupt:
            print("\n  Interrumpido; apago el motor.")
        self.send("alto")
        return capture.lines

    def close(self):
        try:
            self.send("alto")
            time.sleep(0.05)
        finally:
            self.ser.close()


SIM_FOLDER = analisis.DATA_FOLDER / "sim"
SIM_MODEL = SIM_FOLDER / "modelo_sim.json"


def open_board(args):
    """The real board, or the simulated one with --sim."""
    if getattr(args, "sim", False):
        import placa_simulada
        return placa_simulada.SimulatedBoard.from_args(args)
    return Board(args.port or find_port(), resolve_baud(args), getattr(args, "board", "esp32s3"))


def save(lines, mode, sim=False):
    # Simulated runs live apart so they never get mixed with real measurements.
    folder = SIM_FOLDER if sim else analisis.DATA_FOLDER
    folder.mkdir(parents=True, exist_ok=True)
    name = datetime.now().strftime("%Y-%m-%d_%H-%M-%S") + f"_{mode}" + ("_sim" if sim else "") + ".csv"
    path = folder / name
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(f"Datos guardados en: {path}")
    return path


# ============================================================================
# Tests
# ============================================================================

def common_commands(args):
    """First everything back to factory values, then whatever was asked for."""
    cmds = ["defecto"]
    if args.pwm_max is not None:
        cmds.append(f"pwmmax {args.pwm_max}")
    if args.ppr is not None:
        cmds.append(f"ppr {args.ppr}")
    if args.alpha is not None:
        cmds.append(f"alpha {args.alpha}")
    if args.period is not None:
        cmds.append(f"periodo {args.period}")
    return cmds


def pid_commands(args):
    cmds = []
    if args.robot:
        cmds.append("robot")
    for name in ("kp", "ki", "kd"):
        value = getattr(args, name)
        if value is not None:
            cmds.append(f"{name} {value}")
    if args.maxout is not None:
        cmds.append(f"maxout {args.maxout}")
    if args.minout is not None:
        cmds.append(f"minout {args.minout}")
    if args.threshold is not None:
        cmds.append(f"umbral {args.threshold}")
    if args.reset:
        cmds.append("reset 1")
    if args.fix_clamp:
        cmds.append("fixclamp 1")
    if args.fix_reset:
        cmds.append("fixreset 1")
    if args.two_directions:
        cmds.append("unadir 0")
    return cmds


# How long to wait for the board to send its whole log: the Mega's EEPROM (224 rows at most) or
# the ESP32's file (up to ~6500 three-wheel rows, ~1.3 MB of text: ~15 s at 921600 baud).
EEPROM_DUMP_TIMEOUT_S = {"mega": 30.0, "esp32": 120.0, "esp32s3": 120.0}


def read_eeprom(args, omni_analyze=None):
    """Asks the Mega for what its autonomous test stored ('volcar'), saves it in datos/ and
    analyzes it like a normal run. The rows come back as the usual CSV, so everything after
    the capture is the same as for a test run from the computer.

    Two differences from a normal run, both from the compact format on the EEPROM: the
    numbers have fewer decimals (0.001 RPS), and the rows are not 10/25 ms apart but one
    of every N (the '# EEPROM' line says how many were saved)."""
    name = getattr(args, "board", "mega")
    board = Board(args.port or find_port(), resolve_baud(args), name)
    capture = Capture("volcar", progress=False)
    try:
        # Whatever the board said while it woke up (the answers to 'config') is not the dump.
        time.sleep(0.5)
        board.ser.reset_input_buffer()
        board._rest = b""
        board.send("volcar")
        started = False
        end = time.time() + EEPROM_DUMP_TIMEOUT_S.get(name, 120.0)
        done = False
        while time.time() < end and not done:
            line = board.read_line()
            if not line:
                continue
            if not started:
                if line.startswith("# ERROR"):
                    sys.exit(f"La placa no tiene nada que volcar: {line}")
                started = line.startswith("# EEPROM")
                if started:
                    print(f"  {line}")
                continue
            done = capture.add(line)
        if not done:
            sys.exit("No llegó el final ('# FIN') del volcado. Revisa el puerto y los baudios, "
                     "y que el firmware tenga el modo autónomo.")
    finally:
        board.close()

    lines = capture.lines
    header = next((l for l in lines if l.startswith("tiempo_ms")), "")
    omni = "paso" in header.split(",")
    mode = next((l.split("modo=")[1].split()[0] for l in lines if l.startswith("# INICIO")), "eeprom")
    path = save(lines, mode)
    if omni:
        if omni_analyze is None:
            import prueba_omni
            omni_analyze = prueba_omni.analyze
        omni_analyze(path, show=not args.no_show)
    else:
        analisis.analyze_file(path, show=not args.no_show, tau_cl=args.tau_cl,
                              model_path=args.model, target=args.target)


def run_test(args):
    if args.action == "escalon":
        test = f"escalon {args.pwm} {args.ms}"
        timeout = (args.ms + 2000) / 1000 + 5
        extra = []
    elif args.action == "zona":
        test = f"zona {args.step} {args.ms}"
        timeout = 255 / args.step * args.ms / 1000 * 2 + 10
        extra = []
    elif args.action == "pid":
        test = f"pid {args.t1} {args.t2} {args.ms1} {args.ms2}"
        timeout = (args.ms1 + args.ms2 + 2000) / 1000 + 5
        extra = pid_commands(args)
    elif args.action == "vueltas":
        test = f"vueltas {args.n} {args.pwm}"
        timeout = 40
        extra = []
    else:
        raise ValueError(args.action)

    board = open_board(args)
    try:
        print("Configurando:")
        for cmd in common_commands(args) + extra:
            board.command(cmd)
        print(f"Corriendo: {test}")
        lines = board.run(test, timeout)
    finally:
        board.close()

    if not any(not l.startswith("#") and not l.startswith("tiempo_ms") for l in lines):
        sys.exit("No llegaron datos.")
    path = save(lines, args.action, sim=args.sim)
    # A simulated step must not overwrite the model you measured on the real motor.
    model = args.model or (SIM_MODEL if args.sim else None)
    analisis.analyze_file(path, show=not args.no_show, tau_cl=args.tau_cl,
                              model_path=model,
                              target=getattr(args, "t1", None) or args.target)


# ============================================================================
# Command line
# ============================================================================

def main():
    p = argparse.ArgumentParser(
        description="Pruebas del PID de velocidad con un motor real (test_pid_motor).",
        formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    sub = p.add_subparsers(dest="action", required=True)

    analysis_args = argparse.ArgumentParser(add_help=False)
    analysis_args.add_argument("--no-mostrar", dest="no_show", action="store_true",
                               help="solo guardar la gráfica, no abrir ventana")
    analysis_args.add_argument("--modelo", dest="model", metavar="MODELO", help="JSON con K, τ, θ (por defecto datos/modelo_ultimo.json)")
    analysis_args.add_argument("--tau-cl", type=float, default=None,
                               help="τ de lazo cerrado para tu fórmula (por defecto la del simulador, 0.25 s)")
    analysis_args.add_argument("--target", type=float, default=6.0,
                               help="target para revisar si la sintonía satura (por defecto 6 RPS)")

    board_args = argparse.ArgumentParser(add_help=False, parents=[analysis_args])
    board_args.add_argument("--puerto", dest="port", metavar="PUERTO", help="ej. /dev/cu.usbmodem101 o COM5 (si no, lo busca solo)")
    add_board_option(board_args)
    board_args.add_argument("--pwm-max", type=int, help="tope de seguridad del PWM (por defecto 180)")
    board_args.add_argument("--ppr", type=float, help="pulsos por vuelta de rueda (por defecto 294)")
    board_args.add_argument("--alpha", type=float, help="filtro del encoder (por defecto 0.3)")
    board_args.add_argument("--periodo", dest="period", type=int, choices=range(2, 51), metavar="MS",
                            help="periodo de control en ms (por defecto 25)")
    import placa_simulada
    placa_simulada.add_arguments(board_args)

    e = sub.add_parser("escalon", parents=[board_args], help="escalón de PWM en lazo abierto")
    e.add_argument("--pwm", type=int, default=150)
    e.add_argument("--ms", type=int, default=3000, help="cuánto dura el PWM prendido")

    z = sub.add_parser("zona", parents=[board_args], help="barrido de zona muerta")
    z.add_argument("--paso", dest="step", metavar="PASO", type=int, default=2)
    z.add_argument("--ms", type=int, default=200, help="duración de cada paso")

    q = sub.add_parser("pid", parents=[board_args], help="escalón de velocidad en lazo cerrado")
    q.add_argument("--t1", type=float, default=6.0, help="primer target en RPS")
    q.add_argument("--t2", type=float, default=3.0, help="segundo target en RPS")
    q.add_argument("--ms1", type=int, default=3000)
    q.add_argument("--ms2", type=int, default=3000)
    q.add_argument("--kp", type=float)
    q.add_argument("--ki", type=float)
    q.add_argument("--kd", type=float)
    q.add_argument("--maxout", type=float, help="max_output del PID (0 = sin límite, como el robot)")
    q.add_argument("--minout", type=float)
    q.add_argument("--umbral", dest="threshold", metavar="UMBRAL", type=float, help="error_threshold en RPS")
    q.add_argument("--reset", action="store_true", help="prender reset_within_threshold")
    q.add_argument("--fix-clamp", action="store_true", help="corregir el error 1")
    q.add_argument("--fix-reset", action="store_true", help="corregir el error 2")
    q.add_argument("--dos-direcciones", dest="two_directions", action="store_true", help="apagar one_direction_only")
    q.add_argument("--robot", action="store_true",
                   help="empezar con la config del robot (Kp 10, Ki 360, max_output 0)")

    v = sub.add_parser("vueltas", parents=[board_args], help="revisar los pulsos por vuelta")
    v.add_argument("--n", type=float, default=10)
    v.add_argument("--pwm", type=int, default=80)

    a = sub.add_parser("analizar", parents=[analysis_args], help="analizar un CSV ya guardado")
    a.add_argument("csv")
    a.add_argument("--zona-muerta", dest="dead_zone", metavar="ZONA_MUERTA", type=float, help="PWM de zona muerta para el simulador")
    a.add_argument("--vueltas-reales", dest="real_turns", metavar="VUELTAS_REALES", type=float, help="cuántas vueltas dio la rueda de verdad")

    sub.add_parser("ejemplo", parents=[analysis_args],
                   help="genera CSV de ejemplo con el simulador y los analiza (sin placa)")

    le = sub.add_parser("leer-eeprom", parents=[analysis_args],
                        help="baja lo que guardó una prueba autónoma ('auto ...' + 'volcar') y lo analiza (Mega o ESP32)")
    le.add_argument("--puerto", dest="port", metavar="PUERTO", help="ej. /dev/cu.usbserial-0001 o COM5 (si no, lo busca solo)")
    add_board_option(le)
    le.set_defaults(board="mega")

    args = p.parse_args()

    if args.action == "analizar":
        analisis.analyze_file(args.csv, show=not args.no_show, tau_cl=args.tau_cl,
                                  model_path=args.model, dead_zone=args.dead_zone,
                                  real_turns=args.real_turns, target=args.target)
    elif args.action == "ejemplo":
        import generar_ejemplo
        generar_ejemplo.main(show=not args.no_show)
    elif args.action == "leer-eeprom":
        read_eeprom(args)
    else:
        run_test(args)


if __name__ == "__main__":
    main()
