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

Cada prueba se guarda en test_pid_motor/datos/AAAA-MM-DD_HH-MM-SS_<modo>.csv
(con los renglones '#' del firmware) y al lado su gráfica .png.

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

CARPETA_TOOLS = Path(__file__).resolve().parent
sys.path.insert(0, str(CARPETA_TOOLS))

import analisis  # noqa: E402

PERIODO_PING_S = 0.25


# ============================================================================
# Comunicación con la placa
# ============================================================================

def buscar_puerto():
    """Si hay un solo puerto USB conectado, usa ese."""
    from serial.tools import list_ports

    puertos = [p for p in list_ports.comports() if p.vid is not None]
    if len(puertos) == 1:
        return puertos[0].device
    if not puertos:
        sys.exit("No encontré ninguna placa conectada por USB. ¿Está conectada?")
    lista = "\n  ".join(f"{p.device}  ({p.description})" for p in puertos)
    sys.exit(f"Hay varios puertos; elige uno con --puerto:\n  {lista}")


class Placa:
    def __init__(self, puerto, baudios):
        import serial

        self.ser = serial.Serial()
        self.ser.port = puerto
        self.ser.baudrate = baudios
        self.ser.timeout = 0.05
        # En muchas placas ESP32, mover DTR/RTS al abrir el puerto la reinicia.
        self.ser.dtr = False
        self.ser.rts = False
        self.ser.open()
        self._resto = b""
        print(f"Conectado a {puerto} a {baudios} baudios.")
        self._esperar_listo()

    def enviar(self, texto):
        self.ser.write((texto + "\n").encode())

    def leer_linea(self):
        """Regresa un renglón completo o None si todavía no llega."""
        while b"\n" not in self._resto:
            nuevo = self.ser.read(256)
            if not nuevo:
                return None
            self._resto += nuevo
        linea, self._resto = self._resto.split(b"\n", 1)
        return linea.decode(errors="replace").strip()

    def _esperar_listo(self, timeout_s=5.0):
        time.sleep(0.3)
        self.ser.reset_input_buffer()
        fin = time.time() + timeout_s
        siguiente = 0.0
        while time.time() < fin:
            if time.time() >= siguiente:
                self.enviar("alto")
                self.enviar("config")
                siguiente = time.time() + 1.0
            linea = self.leer_linea()
            if linea and linea.startswith("# CONFIG"):
                return
        sys.exit("La placa no contesta. Revisa:\n"
                 "  - que el firmware test_pid_motor esté cargado,\n"
                 "  - el puerto (--puerto) y los baudios (--baudios, 115200),\n"
                 "  - si tu placa usa el USB nativo del C6, las banderas USB en platformio.ini.")

    def comando(self, texto, timeout_s=1.5):
        """Manda un comando y espera '# OK' o '# ERROR'."""
        self.enviar(texto)
        fin = time.time() + timeout_s
        while time.time() < fin:
            linea = self.leer_linea()
            if not linea:
                continue
            if linea.startswith("# AVISO"):
                print(f"  {linea}")
            elif linea.startswith("# OK"):
                print(f"  > {texto:<22} {linea}")
                return linea
            elif linea.startswith("# ERROR"):
                self.enviar("alto")
                sys.exit(f"La placa rechazó '{texto}': {linea}")
        self.enviar("alto")
        sys.exit(f"No llegó respuesta a '{texto}'.")

    def correr(self, texto, timeout_s):
        """Manda la prueba y junta todo hasta '# FIN'. Regresa los renglones."""
        self.enviar(texto)
        capturando = False
        lineas = []
        datos = 0
        fin = time.time() + timeout_s
        siguiente_ping = 0.0
        try:
            while time.time() < fin:
                if time.time() >= siguiente_ping:
                    self.enviar("ping")
                    siguiente_ping = time.time() + PERIODO_PING_S
                linea = self.leer_linea()
                if not linea:
                    continue
                if linea.startswith("# CONFIG"):
                    capturando = True
                if not capturando:
                    if linea.startswith("# ERROR"):
                        sys.exit(f"La placa rechazó '{texto}': {linea}")
                    if linea.startswith("# AVISO"):
                        print(f"  {linea}")
                    continue
                lineas.append(linea)
                if linea.startswith("#"):
                    if not linea.startswith("# CONFIG"):
                        print(f"  {linea}")
                    if linea.startswith("# FIN"):
                        print(f"  ({datos} renglones de datos)")
                        return lineas
                elif not linea.startswith("tiempo_ms"):
                    datos += 1
                    if datos % 40 == 0:
                        print(f"  ... {datos * 25 / 1000:.0f} s", flush=True)
            print("  Se acabó el tiempo esperando '# FIN'; apago el motor.")
        except KeyboardInterrupt:
            print("\n  Interrumpido; apago el motor.")
        self.enviar("alto")
        return lineas

    def cerrar(self):
        try:
            self.enviar("alto")
            time.sleep(0.05)
        finally:
            self.ser.close()


def guardar(lineas, modo):
    analisis.CARPETA_DATOS.mkdir(parents=True, exist_ok=True)
    nombre = datetime.now().strftime("%Y-%m-%d_%H-%M-%S") + f"_{modo}.csv"
    ruta = analisis.CARPETA_DATOS / nombre
    ruta.write_text("\n".join(lineas) + "\n", encoding="utf-8")
    print(f"Datos guardados en: {ruta}")
    return ruta


# ============================================================================
# Pruebas
# ============================================================================

def comandos_comunes(args):
    """Primero todo a valores de fábrica, luego lo que se pidió."""
    cmds = ["defecto"]
    if args.pwm_max is not None:
        cmds.append(f"pwmmax {args.pwm_max}")
    if args.ppr is not None:
        cmds.append(f"ppr {args.ppr}")
    if args.alpha is not None:
        cmds.append(f"alpha {args.alpha}")
    return cmds


def comandos_pid(args):
    cmds = []
    if args.robot:
        cmds.append("robot")
    for nombre in ("kp", "ki", "kd"):
        valor = getattr(args, nombre)
        if valor is not None:
            cmds.append(f"{nombre} {valor}")
    if args.maxout is not None:
        cmds.append(f"maxout {args.maxout}")
    if args.minout is not None:
        cmds.append(f"minout {args.minout}")
    if args.umbral is not None:
        cmds.append(f"umbral {args.umbral}")
    if args.reset:
        cmds.append("reset 1")
    if args.fix_clamp:
        cmds.append("fixclamp 1")
    if args.fix_reset:
        cmds.append("fixreset 1")
    if args.dos_direcciones:
        cmds.append("unadir 0")
    return cmds


def correr_prueba(args):
    if args.accion == "escalon":
        prueba = f"escalon {args.pwm} {args.ms}"
        timeout = (args.ms + 2000) / 1000 + 5
        extra = []
    elif args.accion == "zona":
        prueba = f"zona {args.paso} {args.ms}"
        timeout = 255 / args.paso * args.ms / 1000 * 2 + 10
        extra = []
    elif args.accion == "pid":
        prueba = f"pid {args.t1} {args.t2} {args.ms1} {args.ms2}"
        timeout = (args.ms1 + args.ms2 + 2000) / 1000 + 5
        extra = comandos_pid(args)
    elif args.accion == "vueltas":
        prueba = f"vueltas {args.n} {args.pwm}"
        timeout = 40
        extra = []
    else:
        raise ValueError(args.accion)

    placa = Placa(args.puerto or buscar_puerto(), args.baudios)
    try:
        print("Configurando:")
        for cmd in comandos_comunes(args) + extra:
            placa.comando(cmd)
        print(f"Corriendo: {prueba}")
        lineas = placa.correr(prueba, timeout)
    finally:
        placa.cerrar()

    if not any(not l.startswith("#") and not l.startswith("tiempo_ms") for l in lineas):
        sys.exit("No llegaron datos.")
    ruta = guardar(lineas, args.accion)
    analisis.analizar_archivo(ruta, mostrar=not args.no_mostrar, tau_cl=args.tau_cl,
                              ruta_modelo=args.modelo,
                              target=getattr(args, "t1", None) or args.target)


# ============================================================================
# Línea de comandos
# ============================================================================

def main():
    p = argparse.ArgumentParser(
        description="Pruebas del PID de velocidad con un motor real (test_pid_motor).",
        formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    sub = p.add_subparsers(dest="accion", required=True)

    analisis_args = argparse.ArgumentParser(add_help=False)
    analisis_args.add_argument("--no-mostrar", action="store_true",
                               help="solo guardar la gráfica, no abrir ventana")
    analisis_args.add_argument("--modelo", help="JSON con K, τ, θ (por defecto datos/modelo_ultimo.json)")
    analisis_args.add_argument("--tau-cl", type=float, default=None,
                               help="τ de lazo cerrado para tu fórmula (por defecto la del simulador, 0.25 s)")
    analisis_args.add_argument("--target", type=float, default=6.0,
                               help="target para revisar si la sintonía satura (por defecto 6 RPS)")

    placa_args = argparse.ArgumentParser(add_help=False, parents=[analisis_args])
    placa_args.add_argument("--puerto", help="ej. /dev/cu.usbmodem101 o COM5 (si no, lo busca solo)")
    placa_args.add_argument("--baudios", type=int, default=115200)
    placa_args.add_argument("--pwm-max", type=int, help="tope de seguridad del PWM (por defecto 180)")
    placa_args.add_argument("--ppr", type=float, help="pulsos por vuelta de rueda (por defecto 294)")
    placa_args.add_argument("--alpha", type=float, help="filtro del encoder (por defecto 0.3)")

    e = sub.add_parser("escalon", parents=[placa_args], help="escalón de PWM en lazo abierto")
    e.add_argument("--pwm", type=int, default=150)
    e.add_argument("--ms", type=int, default=3000, help="cuánto dura el PWM prendido")

    z = sub.add_parser("zona", parents=[placa_args], help="barrido de zona muerta")
    z.add_argument("--paso", type=int, default=2)
    z.add_argument("--ms", type=int, default=200, help="duración de cada paso")

    q = sub.add_parser("pid", parents=[placa_args], help="escalón de velocidad en lazo cerrado")
    q.add_argument("--t1", type=float, default=6.0, help="primer target en RPS")
    q.add_argument("--t2", type=float, default=3.0, help="segundo target en RPS")
    q.add_argument("--ms1", type=int, default=3000)
    q.add_argument("--ms2", type=int, default=3000)
    q.add_argument("--kp", type=float)
    q.add_argument("--ki", type=float)
    q.add_argument("--kd", type=float)
    q.add_argument("--maxout", type=float, help="max_output del PID (0 = sin límite, como el robot)")
    q.add_argument("--minout", type=float)
    q.add_argument("--umbral", type=float, help="error_threshold en RPS")
    q.add_argument("--reset", action="store_true", help="prender reset_within_threshold")
    q.add_argument("--fix-clamp", action="store_true", help="corregir el error 1")
    q.add_argument("--fix-reset", action="store_true", help="corregir el error 2")
    q.add_argument("--dos-direcciones", action="store_true", help="apagar one_direction_only")
    q.add_argument("--robot", action="store_true",
                   help="empezar con la config del robot (Kp 10, Ki 360, max_output 0)")

    v = sub.add_parser("vueltas", parents=[placa_args], help="revisar los pulsos por vuelta")
    v.add_argument("--n", type=float, default=10)
    v.add_argument("--pwm", type=int, default=80)

    a = sub.add_parser("analizar", parents=[analisis_args], help="analizar un CSV ya guardado")
    a.add_argument("csv")
    a.add_argument("--zona-muerta", type=float, help="PWM de zona muerta para el simulador")
    a.add_argument("--vueltas-reales", type=float, help="cuántas vueltas dio la rueda de verdad")

    sub.add_parser("ejemplo", parents=[analisis_args],
                   help="genera CSV de ejemplo con el simulador y los analiza (sin placa)")

    args = p.parse_args()

    if args.accion == "analizar":
        analisis.analizar_archivo(args.csv, mostrar=not args.no_mostrar, tau_cl=args.tau_cl,
                                  ruta_modelo=args.modelo, zona_muerta=args.zona_muerta,
                                  vueltas_reales=args.vueltas_reales, target=args.target)
    elif args.accion == "ejemplo":
        import generar_ejemplo
        generar_ejemplo.main(mostrar=not args.no_mostrar)
    else:
        correr_prueba(args)


if __name__ == "__main__":
    main()
