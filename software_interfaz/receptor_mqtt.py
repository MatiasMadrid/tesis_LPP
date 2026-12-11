"""
receptor_mqtt.py — Software de la PC del SAPC (interfaz de usuario).

Programa "portable": se ejecuta con  python receptor_mqtt.py  y la primera vez
    1. instala las librerías de Python que falten (PyQt5, paho-mqtt, numpy,
       matplotlib) con pip,
    2. busca el broker Mosquitto; si no está instalado ofrece instalarlo
       (en Windows con winget) y lo arranca escuchando en toda la red, para
       que la ESP32-S3 se pueda conectar,
    3. crea la base de datos SQLite en la carpeta "datos_sapc", al lado de
       este archivo (plano, camas, pacientes, mediciones y eventos).

Pantallas (ver Software.md):
    Menú principal   plano con las camas: cada una es un recuadro con el ícono
                     de la cama y, a la derecha, nombre de la cama, paciente y
                     patología ("Sin paciente" si está libre). Clic: menú de
                     la cama. Botones "Informes" y "Configurar Plano".
    Configurar plano Dibujar/Borrar paredes, Agregar/Eliminar cama, Guardar.
                     Clic derecho sobre una cama gira su ícono 90°; sin ninguna
                     herramienta elegida las camas se pueden arrastrar.
    Menú cama        sin paciente: "Ingresar Paciente"; con paciente: datos,
                     mapa de presión en vivo, "Informes", "Dar de Alta",
                     "Tarar (sin paciente)" y "Calibrar". El mapa abarca la cama entera,
                     12 filas x 8 columnas en tres bloques de 4 x 8; la placa
                     actual llena solo el bloque superior.
    Informes         estado de todas las camas e historial de pacientes, con
                     el informe de cada uno (ver "Necesidad de usuario.md"):
                     historial de posiciones y tiempo medio de rotación, zonas
                     críticas por día o semana, situaciones de riesgo, mapas
                     promedio/máximo, evolución y exportación a CSV.

El NOMBRE DE LA CAMA es el tópico MQTT. Para la cama "cama01":
    cama01/vector_datos  ESP32 -> PC : "v0,v1,...,v31", respuesta calibrada en gramos,
                                       promedio móvil de 5 s, cada 5 s
                                       (calibrando: cada 1 s, sin filtrar)
                                       (-1 = sin calibrar, -2 = saturado),
                                       4 filas x 8 columnas
    cama01/vector_medido ESP32 -> PC : lo que mide cada sensor, sin offset y sin
                                       calibrar, en décimas de cuenta ADC
                                       (99999 = saturado)
    cama01/vector_presion ESP32 -> PC: cada 10 s, resultado del algoritmo de riesgo:
                                       presión filtrada en mmHg (-1 = sin calibrar)
    cama01/posicion      ESP32 -> PC : cada 10 s, "<informada>,<lectura>,<picos>,<ancha>,<pareja>"
                                       (boca_arriba, de_lado, sin_paciente o indefinida; y
                                       los tres chequeos, 0 o 1)
    cama01/vector_nivel  ESP32 -> PC : junto con el anterior, nivel de riesgo 0 a 4
    cama01/offset        PC -> ESP32 : "true"  = leer offset (tarar)
                         ESP32 -> PC : "false" = terminó la lectura
    cama01/calibrar      PC -> ESP32 : "leer" o "sensor,<fila>,<col>,<a>,<b>,<c>"
                                       (a, b, c en décimas de cuenta ADC);
                                       "modo,1" / "modo,0" = menú de calibración
                                       abierto / cerrado
    cama01/calibracion   ESP32 -> PC : "tara,<0|1>", "fin",
                                       "sensor,<fila>,<col>,<a>,<b>,<c>,<log|respaldo>"
                                       o "error,<fila>,<col>,<motivo>"
El mismo nombre se escribe en el portal de configuración de la placa
(red "SAPC-Config-XXXX"), junto con la IP de esta PC que se ve en la barra de
estado de abajo.

Opciones de línea de comandos:
    --broker IP[:PUERTO] usar un broker que corre en otro equipo
"""
from __future__ import annotations

import importlib.util
import os
import subprocess
import sys

# ======================================================================
# 0. PRIMER ARRANQUE: LIBRERÍAS DE PYTHON
# ======================================================================
# módulo a importar -> paquete de pip
DEPENDENCIAS = {
    "PyQt5": "PyQt5",
    "paho": "paho-mqtt",
    "numpy": "numpy",
    "matplotlib": "matplotlib",
}


def verificar_dependencias() -> None:
    """Instala con pip lo que falte y vuelve a lanzar el programa."""
    faltan = [pip for mod, pip in DEPENDENCIAS.items()
              if importlib.util.find_spec(mod) is None]
    if not faltan:
        return
    print("=" * 60)
    print(" Primer arranque: instalando librerías necesarias:")
    print("   " + ", ".join(faltan))
    print("=" * 60)
    base = [sys.executable, "-m", "pip", "install", "--disable-pip-version-check"]
    if subprocess.call([sys.executable, "-m", "pip", "--version"],
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL) != 0:
        subprocess.call([sys.executable, "-m", "ensurepip", "--upgrade"])
    ok = subprocess.call(base + faltan) == 0
    if not ok:                                  # sin permisos: instalar para el usuario
        ok = subprocess.call(base + ["--user"] + faltan) == 0
    if not ok:
        print("\nNo se pudieron instalar las librerías. Instalalas a mano con:\n"
              f"    {sys.executable} -m pip install " + " ".join(faltan))
        input("Enter para salir...")
        sys.exit(1)
    print("\nLibrerías instaladas. Reiniciando el programa...\n")
    sys.exit(subprocess.call([sys.executable] + sys.argv))


if __name__ == "__main__":
    verificar_dependencias()

# ----------------------------------------------------------------------
import csv
import math
import re
import shutil
import socket
import sqlite3
import threading
import time
from collections import namedtuple
from datetime import datetime, timedelta

import numpy as np
import paho.mqtt.client as mqtt
from PyQt5.QtCore import (QDate, QLineF, QObject, QPointF, QRectF, Qt, QTimer,
                          QUrl, pyqtSignal)
from PyQt5.QtGui import (QBrush, QColor, QDesktopServices, QFont, QLinearGradient,
                         QPainter, QPen)
from PyQt5.QtWidgets import (QAbstractItemView, QApplication, QComboBox,
                             QDateEdit, QDialog, QDialogButtonBox, QFileDialog,
                             QFormLayout, QFrame, QGraphicsItem,
                             QGraphicsLineItem, QGraphicsScene, QGraphicsView,
                             QGroupBox, QHBoxLayout, QHeaderView, QInputDialog,
                             QLabel, QLineEdit, QMainWindow, QMessageBox,
                             QProgressDialog, QPushButton, QSpinBox,
                             QStackedWidget, QTableWidget, QTableWidgetItem,
                             QTabWidget, QVBoxLayout, QWidget)

# ======================================================================
# 1. CONFIGURACIÓN
# ======================================================================
APP_NOMBRE = "SAPC — Monitor de presión"

if getattr(sys, "frozen", False):               # ejecutable (PyInstaller)
    CARPETA_BASE = os.path.dirname(sys.executable)
else:
    CARPETA_BASE = os.path.dirname(os.path.abspath(__file__))
CARPETA_DATOS = os.path.join(CARPETA_BASE, "datos_sapc")
RUTA_BD = os.path.join(CARPETA_DATOS, "sapc.db")

# Broker MQTT (Mosquitto). Si es local y no está corriendo, se arranca solo.
BROKER_HOST = "127.0.0.1"
BROKER_PORT = 1883
SUFIJO_DATOS = "vector_datos"
SUFIJO_OFFSET = "offset"
SUFIJO_MEDIDO = "vector_medido"
SUFIJO_PRESION = "vector_presion"
SUFIJO_NIVEL = "vector_nivel"
SUFIJO_POSICION = "posicion"
SUFIJO_CAL = "calibrar"
SUFIJO_CAL_RESP = "calibracion"
# valores especiales de los vectores (igual que el firmware)
TX_SIN_CALIBRAR, TX_SATURADO, TX_MEDIDO_SATURADO = -1, -2, 99999

# Matriz de sensores que manda la placa (igual que el firmware)
N_FILAS = 4
N_COLS = 8
N_SENSORES = N_FILAS * N_COLS
# Mapa completo de la cama: 3 bloques de 4 x 8 apilados (12 filas x 8 columnas).
# La placa llena las primeras N_FILAS filas; el resto se dibuja vacío.
FILAS_BLOQUE = 4
N_BLOQUES = 3
N_FILAS_MAPA = FILAS_BLOQUE * N_BLOQUES
V_REF = 3.3                       # tensión de referencia (V)
ADC_MAX = 4095.0                  # 12 bits
# Pesos de calibración (g), iguales a CAL_PESO_A/B/C del firmware. El medio es el
# cierre capilar (32 mmHg sobre el sensor de 2,5 x 2,5 cm).
PESOS_CAL_G = (100, 272, 1264)
PESO_MAX_G = 3000.0               # techo de diseño: por encima (o saturado) se muestra este valor
PESO_MAX_ESC_G = float(PESOS_CAL_G[2])   # tope de la escala de color

T_ENVIO_S = 5.0                   # cada cuánto manda vector_datos la placa (ENVIO_DATOS_S del firmware)
T_SIN_DATOS = 20.0                # s sin tramas -> la placa se considera desconectada (al tarar
                                  # puede pasar ~15 s sin mandar: tara + llenado del filtro)
T_SIN_ALGORITMO = 25.0            # s sin resultado del algoritmo (llega cada 10 s) -> vencido
T_TARA_MAX = 20.0                 # s máximos esperando que la placa termine de tarar
T_CAL_MAX = 8.0                   # s máximos esperando a la placa durante la calibración
T_CAL_MODO = 10.0                 # cada cuánto se le repite a la placa que se está calibrando
N_TRAMAS_CAL = 2                  # tramas (~1 s cada una) de vector_medido que se promedian al registrar un peso
INTERVALO_GUARDADO_S = 5.0        # cada cuánto se guarda una medición del paciente

# Algoritmo de riesgo, etapas E6 a E8 (ver "Algoritmo de detección de riesgo de
# lesiones por presión.md"). El tiempo de un sensor empieza a contar al llegar a
# P_CC_MMHG y solo vuelve a 0 si pasa T_ALIVIO_MIN minutos seguidos por debajo de
# P_ALIVIO_MMHG. T_ALARMA_MIN y T_ALIVIO_MIN se acuerdan con enfermería.
P_CC_MMHG = 32.0                  # cierre capilar
P_ALIVIO_MMHG = 25.0              # umbral de alivio
T_ALIVIO_MIN = 0.25               # alivio sostenido que reinicia el tiempo
T_ALARMA_MIN = 1.0                # PRUEBA: el valor real es 120.0
FRACCION_PREALARMA = 0.75         # prealarma a esta fracción de T_ALARMA_MIN
CAMBIO_POSICION_MMHG = 12.0       # cambio medio del mapa que se guarda como cambio de posición
UMBRAL_PRESION_G = 272.0          # cierre capilar en gramos (mapa de peso e informe)
# Para el informe
MMHG_POR_G = 0.1176               # gramos sobre el sensor de 6,25 cm2 -> mmHg (igual que el firmware)
T_CORTE_INFORME = 60.0            # s sin mediciones guardadas: ahí se cortó el monitoreo
PERIODOS_INFORME = [("Últimas 24 horas", 1), ("Últimos 7 días", 7), ("Últimos 15 días", 15),
                    ("Últimos 30 días", 30), ("Toda la internación", None)]

# Cómo se presenta cada unidad en el informe. Las mediciones anteriores a la
# calibración se guardaron en voltios y no se pueden pasar a gramos.
UNIDADES = {
    "g": {"dec": 0, "escala": PESO_MAX_ESC_G, "eje": PESO_MAX_G, "nombre": "Peso por sensor (g)",
          "umbral": UMBRAL_PRESION_G},
    "V": {"dec": 2, "escala": V_REF, "eje": V_REF, "nombre": "Tensión (V)",
          "umbral": 1.0},
}

# Algoritmo de riesgo del firmware (ver algoritmo.h): niveles y su presión en mmHg
COLORES_NIVEL = ["#FFFFFF", "#BBDEFB", "#FFE600", "#FF9800", "#E00000"]
TEXTOS_NIVEL = ["< 15", "15 – 32", "32 – 60", "60 – 100", "≥ 100"]

# Posición que detecta la placa: cómo se muestra cada una (texto, color)
POSICIONES = {
    "boca_arriba": ("BOCA ARRIBA", "#1565C0"),
    "de_lado": ("DE LADO", "#6A1B9A"),
    "sin_paciente": ("SIN PACIENTE", "#777777"),
    "indefinida": ("DETECTANDO...", "#B8860B"),
}

# Escala de color: blanco (0 g) -> azul -> turquesa -> verde -> amarillo -> rojo
COLORES_ESCALA = ["#FFFFFF", "#1F4FFF", "#40E0D0", "#2DB82D", "#FFE600", "#E00000"]

# Plano
ANCHO_PLANO, ALTO_PLANO = 1000.0, 700.0
GRILLA = 10.0
# Tarjeta de la cama en el plano: ícono a la izquierda; cama, paciente y patología a la derecha
TARJETA_ANCHO, TARJETA_ALTO = 220.0, 90.0
TARJETA_ICONO = 68.0              # ancho de la parte del ícono
RE_NOMBRE_CAMA = re.compile(r"^[a-z0-9_-]{1,32}$")


# ======================================================================
# 2. UTILIDADES
# ======================================================================
def cuentas_a_voltios(valores):
    return np.asarray(valores, dtype=float) * V_REF / ADC_MAX


def decimas_a_voltios(decimas):
    """Décimas de cuenta ADC (vector_medido y calibración) -> voltios."""
    return cuentas_a_voltios(decimas) / 10.0


def trama_a_gramos(valores):
    """vector_datos -> gramos. NaN = sensor sin calibrar; saturado = PESO_MAX_G."""
    g = np.array(valores, dtype=float)
    g[g == TX_SATURADO] = PESO_MAX_G             # presión muy alta: tiene que contar para la alarma
    g[g == TX_SIN_CALIBRAR] = np.nan
    return np.minimum(g, PESO_MAX_G)


def fmt_peso(g: float) -> str:
    return f"≥{PESO_MAX_G:.0f}" if g >= PESO_MAX_G else f"{g:.0f}"


def _interp_color(t: float):
    """Devuelve (r, g, b) 0-255 para t en [0, 1] según COLORES_ESCALA."""
    t = min(max(t, 0.0), 1.0)
    n = len(COLORES_ESCALA) - 1
    k = min(int(t * n), n - 1)
    f = t * n - k
    a, b = QColor(COLORES_ESCALA[k]), QColor(COLORES_ESCALA[k + 1])
    return (round(a.red() + (b.red() - a.red()) * f),
            round(a.green() + (b.green() - a.green()) * f),
            round(a.blue() + (b.blue() - a.blue()) * f))


def color_presion(g: float) -> QColor:
    return QColor(*_interp_color(g / PESO_MAX_ESC_G))


def color_texto(fondo: QColor) -> QColor:
    lum = 0.299 * fondo.red() + 0.587 * fondo.green() + 0.114 * fondo.blue()
    return QColor("white") if lum < 128 else QColor("black")


def normalizar_nombre_cama(texto: str) -> str:
    return texto.strip().strip("/").strip().lower()


def fmt_duracion(seg: float) -> str:
    seg = int(max(seg, 0))
    h, resto = divmod(seg, 3600)
    m, s = divmod(resto, 60)
    if h:
        return f"{h} h {m:02d} min"
    if m:
        return f"{m} min {s:02d} s"
    return f"{s} s"


def fmt_cronometro(seg: float) -> str:
    m, s = divmod(int(max(seg, 0)), 60)
    h, m = divmod(m, 60)
    return f"{h}:{m:02d}:{s:02d}" if h else f"{m:02d}:{s:02d}"


def fmt_fecha(ts) -> str:
    return datetime.fromtimestamp(ts).strftime("%d/%m/%Y %H:%M") if ts else "—"


def fmt_fecha_iso(iso: str) -> str:
    try:
        return datetime.strptime(iso, "%Y-%m-%d").strftime("%d/%m/%Y")
    except (TypeError, ValueError):
        return iso or "—"


def nombre_sensor(idx: int) -> str:
    return f"F{idx // N_COLS} C{idx % N_COLS}"


def matriz_pantalla(vector):
    """Vector de N_SENSORES -> matriz N_FILAS_MAPA x N_COLS del mapa completo.

    La fila 0, columna 0 es la esquina superior izquierda. Las filas sin sensor
    (bloques que todavía no usa la placa) quedan en NaN.
    """
    m = np.full((N_FILAS_MAPA, N_COLS), np.nan)
    m[:N_FILAS] = np.asarray(vector, dtype=float).reshape((N_FILAS, N_COLS))
    return m


def ip_local() -> str:
    """IP de esta PC en la red local (la que se carga en el portal de la placa)."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(("10.255.255.255", 1))        # UDP: no envía nada
        return s.getsockname()[0]
    except OSError:
        return "127.0.0.1"
    finally:
        s.close()


def puerto_abierto(host: str, puerto: int, timeout: float = 0.5) -> bool:
    try:
        with socket.create_connection((host, puerto), timeout=timeout):
            return True
    except OSError:
        return False


# ======================================================================
# 3. BASE DE DATOS (SQLite)
# ======================================================================
ESQUEMA = """
CREATE TABLE IF NOT EXISTS paredes (
    id INTEGER PRIMARY KEY,
    x1 REAL NOT NULL, y1 REAL NOT NULL, x2 REAL NOT NULL, y2 REAL NOT NULL
);
CREATE TABLE IF NOT EXISTS camas (
    id INTEGER PRIMARY KEY,
    nombre TEXT NOT NULL UNIQUE,          -- = tópico MQTT
    x REAL NOT NULL, y REAL NOT NULL,
    rotacion REAL NOT NULL DEFAULT 0
);
CREATE TABLE IF NOT EXISTS pacientes (
    id INTEGER PRIMARY KEY,
    cama TEXT NOT NULL,
    nombre TEXT NOT NULL, apellido TEXT NOT NULL,
    edad INTEGER, sexo TEXT, patologia TEXT,
    fecha_ingreso TEXT,                   -- AAAA-MM-DD (la que carga el usuario)
    ts_ingreso REAL NOT NULL,             -- momento del registro
    ts_alta REAL                          -- NULL = internado
);
CREATE TABLE IF NOT EXISTS mediciones (
    id INTEGER PRIMARY KEY,
    paciente_id INTEGER NOT NULL REFERENCES pacientes(id),
    ts REAL NOT NULL,
    valores TEXT NOT NULL,                -- N_SENSORES valores separados por coma ("nan" = sin dato)
    unidad TEXT NOT NULL DEFAULT 'V'      -- 'g' calibrado; 'V' anteriores a la calibración
);
CREATE INDEX IF NOT EXISTS idx_mediciones ON mediciones(paciente_id, ts);
CREATE TABLE IF NOT EXISTS eventos (
    id INTEGER PRIMARY KEY,
    paciente_id INTEGER,
    cama TEXT NOT NULL,
    ts REAL NOT NULL,
    tipo TEXT NOT NULL,                   -- ingreso, alta, tara, calibracion, prealarma, alarma_inicio,
                                          -- alarma_fin, cambio_posicion, posicion
    detalle TEXT
);
"""


class BaseDatos:
    def __init__(self, ruta: str):
        nueva = not os.path.exists(ruta)
        self.con = sqlite3.connect(ruta)
        self.con.row_factory = sqlite3.Row
        self.con.executescript(ESQUEMA)
        # bases creadas antes de la calibración: sus mediciones están en voltios
        if "unidad" not in [c["name"] for c in self.con.execute("PRAGMA table_info(mediciones)")]:
            self.con.execute("ALTER TABLE mediciones ADD COLUMN unidad TEXT NOT NULL DEFAULT 'V'")
        self.con.commit()
        if nueva:
            print(f"[BD] Base de datos creada en {ruta}")

    # ---------- plano ----------
    def paredes(self):
        return [tuple(r) for r in self.con.execute("SELECT x1, y1, x2, y2 FROM paredes")]

    def camas(self):
        return [tuple(r) for r in
                self.con.execute("SELECT nombre, x, y, rotacion FROM camas ORDER BY nombre")]

    def guardar_plano(self, paredes, camas):
        with self.con:
            self.con.execute("DELETE FROM paredes")
            self.con.executemany("INSERT INTO paredes (x1, y1, x2, y2) VALUES (?,?,?,?)", paredes)
            self.con.execute("DELETE FROM camas")
            self.con.executemany("INSERT INTO camas (nombre, x, y, rotacion) VALUES (?,?,?,?)", camas)

    # ---------- pacientes ----------
    def pacientes_activos(self) -> dict:
        filas = self.con.execute("SELECT * FROM pacientes WHERE ts_alta IS NULL")
        return {f["cama"]: f for f in filas}

    def paciente(self, pid: int):
        return self.con.execute("SELECT * FROM pacientes WHERE id = ?", (pid,)).fetchone()

    def todos_los_pacientes(self):
        return self.con.execute("SELECT * FROM pacientes ORDER BY ts_ingreso DESC").fetchall()

    def ingresar_paciente(self, cama: str, d: dict) -> int:
        with self.con:
            cur = self.con.execute(
                "INSERT INTO pacientes (cama, nombre, apellido, edad, sexo, patologia, "
                "fecha_ingreso, ts_ingreso) VALUES (?,?,?,?,?,?,?,?)",
                (cama, d["nombre"], d["apellido"], d["edad"], d["sexo"], d["patologia"],
                 d["fecha_ingreso"], time.time()))
        self.registrar_evento(cur.lastrowid, cama, "ingreso")
        return cur.lastrowid

    def dar_alta(self, pid: int, cama: str):
        with self.con:
            self.con.execute("UPDATE pacientes SET ts_alta = ? WHERE id = ?", (time.time(), pid))
        self.registrar_evento(pid, cama, "alta")

    # ---------- mediciones y eventos ----------
    def guardar_medicion(self, pid: int, ts: float, gramos):
        with self.con:
            self.con.execute("INSERT INTO mediciones (paciente_id, ts, valores, unidad) "
                             "VALUES (?,?,?,'g')", (pid, ts, ",".join(f"{v:.0f}" for v in gramos)))

    def mediciones(self, pid: int):
        """(tiempos, matriz, unidad, omitidas): las calibradas (g) o, si no hay, las viejas en V.

        "omitidas" son las mediciones en voltios que no se pueden mezclar con las calibradas.
        """
        filas = self.con.execute("SELECT ts, valores, unidad FROM mediciones "
                                 "WHERE paciente_id = ? ORDER BY ts", (pid,)).fetchall()
        unidad = "g" if any(f["unidad"] == "g" for f in filas) or not filas else "V"
        ts, datos = [], []
        for f in filas:
            v = np.array(f["valores"].split(","), dtype=float)
            if f["unidad"] == unidad and v.size == N_SENSORES:
                ts.append(f["ts"])
                datos.append(v)
        m = np.vstack(datos) if datos else np.zeros((0, N_SENSORES))
        omitidas = sum(1 for f in filas if f["unidad"] != unidad)
        return np.array(ts, dtype=float), m, unidad, omitidas

    def registrar_evento(self, pid, cama: str, tipo: str, detalle: str = ""):
        with self.con:
            self.con.execute("INSERT INTO eventos (paciente_id, cama, ts, tipo, detalle) "
                             "VALUES (?,?,?,?,?)", (pid, cama, time.time(), tipo, detalle))

    def eventos(self, pid: int):
        return self.con.execute("SELECT * FROM eventos WHERE paciente_id = ? ORDER BY ts",
                                (pid,)).fetchall()


# ======================================================================
# 4. BROKER MOSQUITTO (buscar, instalar y arrancar)
# ======================================================================
def buscar_mosquitto():
    exe = shutil.which("mosquitto")
    if exe:
        return exe
    candidatos = []
    if os.name == "nt":
        for var in ("ProgramFiles", "ProgramFiles(x86)", "ProgramW6432"):
            if os.environ.get(var):
                candidatos.append(os.path.join(os.environ[var], "mosquitto", "mosquitto.exe"))
    else:
        candidatos += ["/usr/sbin/mosquitto", "/usr/local/sbin/mosquitto",
                       "/opt/homebrew/sbin/mosquitto", "/usr/local/opt/mosquitto/sbin/mosquitto"]
    return next((c for c in candidatos if os.path.isfile(c)), None)


def _ejecutar_con_espera(cmd, texto: str) -> int:
    """Corre un comando largo mostrando un diálogo de espera (la GUI no se congela)."""
    dlg = QProgressDialog(texto, None, 0, 0)
    dlg.setWindowTitle(APP_NOMBRE)
    dlg.setWindowModality(Qt.ApplicationModal)
    dlg.setMinimumDuration(0)
    dlg.show()
    try:
        proc = subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    except OSError:
        dlg.close()
        return -1
    while proc.poll() is None:
        QApplication.processEvents()
        time.sleep(0.05)
    dlg.close()
    return proc.returncode


def instalar_mosquitto() -> bool:
    if os.name == "nt" and shutil.which("winget"):
        _ejecutar_con_espera(
            ["winget", "install", "-e", "--id", "EclipseFoundation.Mosquitto",
             "--accept-package-agreements", "--accept-source-agreements"],
            "Instalando Mosquitto...\n(Windows puede pedir permiso de administrador)")
        return buscar_mosquitto() is not None
    if sys.platform == "darwin" and shutil.which("brew"):
        _ejecutar_con_espera(["brew", "install", "mosquitto"], "Instalando Mosquitto con Homebrew...")
        return buscar_mosquitto() is not None
    if os.name == "nt":
        QMessageBox.information(
            None, APP_NOMBRE,
            "No se encontró 'winget' para instalar Mosquitto automáticamente.\n"
            "Se abrirá la página de descarga: instalá la versión para Windows (64 bits) "
            "y volvé a abrir este programa.")
        QDesktopServices.openUrl(QUrl("https://mosquitto.org/download/"))
    else:
        QMessageBox.information(
            None, APP_NOMBRE,
            "Instalá Mosquitto desde una terminal y volvé a abrir este programa:\n\n"
            "    sudo apt install mosquitto      (Debian/Ubuntu)\n"
            "    sudo dnf install mosquitto      (Fedora)")
    return False


def iniciar_mosquitto(exe: str, puerto: int):
    """Arranca Mosquitto escuchando en toda la red (la ESP32 se conecta desde el Wi-Fi)."""
    conf = os.path.join(CARPETA_DATOS, "mosquitto_sapc.conf")
    with open(conf, "w", encoding="utf-8") as f:
        f.write("# Generado por receptor_mqtt.py\n"
                f"listener {puerto} 0.0.0.0\n"
                "allow_anonymous true\n")
    log = open(os.path.join(CARPETA_DATOS, "mosquitto.log"), "a", encoding="utf-8")
    flags = getattr(subprocess, "CREATE_NO_WINDOW", 0)
    try:
        proc = subprocess.Popen([exe, "-c", conf], stdout=log, stderr=subprocess.STDOUT,
                                creationflags=flags)
    except OSError as e:
        print(f"[Broker] No se pudo ejecutar {exe}: {e}")
        return None
    for _ in range(40):                              # hasta 4 s
        if puerto_abierto("127.0.0.1", puerto):
            print(f"[Broker] Mosquitto iniciado ({exe}) en el puerto {puerto}")
            return proc
        if proc.poll() is not None:
            break
        time.sleep(0.1)
    print("[Broker] Mosquitto no arrancó: ver datos_sapc/mosquitto.log")
    proc.terminate()
    return None


def preparar_broker(host: str, puerto: int):
    """Devuelve (proceso_mosquitto_o_None, mensaje_para_la_barra_de_estado)."""
    if puerto_abierto(host, puerto):
        return None, f"Broker activo en {host}:{puerto}"
    if host not in ("127.0.0.1", "localhost"):
        return None, f"El broker {host}:{puerto} no responde (se sigue intentando)"

    exe = buscar_mosquitto()
    if exe is None:
        r = QMessageBox.question(
            None, APP_NOMBRE,
            "No se encontró el broker MQTT (Mosquitto), necesario para comunicarse con "
            "las placas.\n\n¿Instalarlo ahora?", QMessageBox.Yes | QMessageBox.No)
        if r == QMessageBox.Yes and instalar_mosquitto():
            exe = buscar_mosquitto()
    if exe is None:
        return None, "Sin broker MQTT: instalá Mosquitto y reiniciá el programa"
    proc = iniciar_mosquitto(exe, puerto)
    if proc is None:
        return None, "No se pudo iniciar Mosquitto (ver datos_sapc/mosquitto.log)"
    return proc, f"Mosquitto iniciado por el programa en el puerto {puerto}"


# ======================================================================
# 5. CLIENTE MQTT
# ======================================================================
def _nuevo_cliente_paho(id_cliente: str = ""):
    try:
        return mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=id_cliente)
    except AttributeError:                                   # paho-mqtt 1.x
        return mqtt.Client(client_id=id_cliente)


class ClienteMQTT(QObject):
    """Recibe las tramas de todas las camas ("+/vector_datos") y manda las órdenes
    de tara y de calibración.

    Las señales se emiten desde el hilo de paho; Qt las entrega en el hilo de la GUI.
    """
    datos = pyqtSignal(str, object)          # cama, vector en gramos (np.ndarray, NaN = sin calibrar)
    tara_terminada = pyqtSignal(str)         # cama
    medido = pyqtSignal(str, object)         # cama, vector en décimas de cuenta (NaN = saturado)
    algoritmo = pyqtSignal(str, str, object) # cama, SUFIJO_PRESION o SUFIJO_NIVEL, vector (NaN = sin calibrar)
    posicion = pyqtSignal(str, object)       # cama, campos del mensaje (list)
    calibracion = pyqtSignal(str, object)    # cama, respuesta de la placa separada por comas (list)
    conexion = pyqtSignal(bool)
    aviso = pyqtSignal(str)

    def __init__(self, host: str, puerto: int):
        super().__init__()
        self.host, self.puerto = host, puerto
        self.cliente = _nuevo_cliente_paho()
        self.cliente.on_connect = self._on_connect
        self.cliente.on_disconnect = self._on_disconnect
        self.cliente.on_message = self._on_message
        self.cliente.reconnect_delay_set(1, 10)

    def iniciar(self):
        self.cliente.connect_async(self.host, self.puerto, keepalive=30)
        self.cliente.loop_start()                # reconecta solo si se cae

    def detener(self):
        self.cliente.loop_stop()
        self.cliente.disconnect()

    def conectado(self) -> bool:
        return self.cliente.is_connected()

    def pedir_tara(self, cama: str) -> bool:
        if not self.cliente.is_connected():
            return False
        self.cliente.publish(f"{cama}/{SUFIJO_OFFSET}", "true", qos=1)
        print(f"[MQTT] '{cama}/{SUFIJO_OFFSET}' <- true (tarar)")
        return True

    def ordenar_calibracion(self, cama: str, orden: str) -> bool:
        if not self.cliente.is_connected():
            return False
        self.cliente.publish(f"{cama}/{SUFIJO_CAL}", orden, qos=1)
        print(f"[MQTT] '{cama}/{SUFIJO_CAL}' <- {orden}")
        return True

    # --- callbacks (hilo de paho) ---
    def _on_connect(self, client, userdata, flags, reason_code, properties=None):
        if reason_code == 0:
            client.subscribe([(f"+/{SUFIJO_DATOS}", 0), (f"+/{SUFIJO_OFFSET}", 1),
                              (f"+/{SUFIJO_MEDIDO}", 0), (f"+/{SUFIJO_CAL_RESP}", 1),
                              (f"+/{SUFIJO_PRESION}", 0), (f"+/{SUFIJO_NIVEL}", 0),
                              (f"+/{SUFIJO_POSICION}", 0)])
            print(f"[MQTT] Conectado a {self.host}:{self.puerto}")
            self.conexion.emit(True)
        else:
            print(f"[MQTT] Conexión rechazada: {reason_code}")
            self.conexion.emit(False)

    def _on_disconnect(self, client, userdata, *args):
        self.conexion.emit(False)

    def _on_message(self, client, userdata, msg):
        partes = msg.topic.split("/")
        if len(partes) != 2:
            return
        cama, tipo = partes
        texto = msg.payload.decode("utf-8", errors="ignore").strip()
        if tipo == SUFIJO_OFFSET:
            if texto.lower() == "false":         # "true" es el eco de nuestra orden
                self.tara_terminada.emit(cama)
            return
        if tipo == SUFIJO_POSICION:
            campos = texto.split(",")
            if len(campos) == 5 and campos[0] in POSICIONES and campos[1] in POSICIONES:
                self.posicion.emit(cama, campos)
            else:
                self.aviso.emit(f"Posición inválida de '{cama}': {texto}")
            return
        if tipo == SUFIJO_CAL_RESP:
            self.calibracion.emit(cama, texto.split(","))
            return
        try:
            valores = [float(v) for v in texto.split(",") if v.strip()]
        except ValueError:
            self.aviso.emit(f"Trama inválida de '{cama}'")
            return
        if len(valores) != N_SENSORES:
            self.aviso.emit(f"'{cama}' mandó {len(valores)} valores (se esperaban {N_SENSORES})")
            return
        if tipo == SUFIJO_MEDIDO:
            v = np.array(valores)
            v[v == TX_MEDIDO_SATURADO] = np.nan
            self.medido.emit(cama, v)
        elif tipo in (SUFIJO_PRESION, SUFIJO_NIVEL):
            v = np.array(valores)
            v[v == TX_SIN_CALIBRAR] = np.nan
            self.algoritmo.emit(cama, tipo, v)
        else:
            self.datos.emit(cama, trama_a_gramos(valores))


# ======================================================================
# 7. ESTADO DE CADA CAMA Y ALGORITMO DE RIESGO
# ======================================================================
REPOSO, CONTANDO, ALIVIANDO, EN_ALARMA = range(4)      # estados del contador de un sensor (E6)


class Region:
    """Sensores vecinos que no están en reposo (E7)."""

    def __init__(self, sensores, t: float, p_max: float):
        self.sensores = sensores             # índices
        self.t = t                           # s: el mayor de sus sensores
        self.p_max = p_max                   # mmHg
        self.alarma = t >= T_ALARMA_MIN * 60
        self.prealarma = not self.alarma and t >= FRACCION_PREALARMA * T_ALARMA_MIN * 60

    def donde(self) -> str:
        if len(self.sensores) == 1:
            return f"sensor {nombre_sensor(self.sensores[0])}"

        def rango(letra, v):
            return f"{letra}{min(v)}" + (f"–{letra}{max(v)}" if max(v) > min(v) else "")
        return (f"{len(self.sensores)} sensores en {rango('F', [s // N_COLS for s in self.sensores])}, "
                f"{rango('C', [s % N_COLS for s in self.sensores])}")

    def texto(self) -> str:
        return f"{self.donde()} · máximo {self.p_max:.0f} mmHg · {fmt_duracion(self.t)}"


def agrupar_regiones(activos):
    """Agrupa los sensores activos (bool por sensor) que se tocan por un lado."""
    pendientes = {int(s) for s in np.flatnonzero(activos)}
    grupos = []
    while pendientes:
        por_ver, grupo = [pendientes.pop()], []
        while por_ver:
            s = por_ver.pop()
            grupo.append(s)
            f, c = divmod(s, N_COLS)
            for vf, vc in ((f - 1, c), (f + 1, c), (f, c - 1), (f, c + 1)):
                vecino = vf * N_COLS + vc
                if 0 <= vf < N_FILAS and 0 <= vc < N_COLS and vecino in pendientes:
                    pendientes.remove(vecino)
                    por_ver.append(vecino)
        grupos.append(sorted(grupo))
    return sorted(grupos)


class EstadoCama:
    def __init__(self):
        self.valores = None                  # último vector (g; NaN = sin calibrar)
        self.t_ultimo = None
        # último resultado del algoritmo de la placa (NaN = sin calibrar)
        self.presion = None                  # mmHg
        self.nivel = None                    # 0 a 4
        self.t_algoritmo = None
        self.posicion = None                 # último mensaje de posición de la placa (campos)
        self.t_posicion = None
        self.posicion_registrada = None      # última que se guardó como evento del paciente
        self.presion_nueva = None            # llegó la presión, falta el nivel
        self.n_tramas = 0
        self.tarando = False
        self.t_tara = 0.0
        self.calibrando = False
        self.reiniciar_riesgo()
        self.t_guardado = 0.0

    def conectada(self) -> bool:
        return self.t_ultimo is not None and time.time() - self.t_ultimo < T_SIN_DATOS

    def vigilada(self) -> bool:
        """Está llegando el resultado del algoritmo: sin él no puede haber alarmas."""
        return self.t_algoritmo is not None and time.time() - self.t_algoritmo <= T_SIN_ALGORITMO

    @property
    def alarma(self) -> bool:
        return any(r.alarma for r in self.regiones)

    @property
    def prealarma(self) -> bool:
        return any(r.prealarma for r in self.regiones)

    def tiempo_riesgo(self) -> float:
        """Mayor tiempo bajo presión (s), avanzando también entre un resultado y otro."""
        t = float(self.t_presion.max())
        if self.con_paciente and (self.estado_sensor != REPOSO).any():
            t += min(time.time() - self.t_algoritmo, T_SIN_ALGORITMO)
        # la alarma la decide el próximo resultado: hasta entonces no se pasa del máximo
        return t if self.alarma else min(t, T_ALARMA_MIN * 60)

    def reiniciar_riesgo(self):
        self.estado_sensor = np.full(N_SENSORES, REPOSO)
        self.t_presion = np.zeros(N_SENSORES)    # s acumulados bajo presión, por sensor
        self.t_alivio = np.zeros(N_SENSORES)     # s seguidos de alivio, por sensor
        self.regiones = []
        self.posicion_registrada = None
        self.con_paciente = False                # el último resultado es de este paciente

    def _contar_tiempo(self, i: int, p: float, dt: float):
        """E6: contador de tiempo del sensor i, que ahora tiene presión p (mmHg)."""
        if np.isnan(p):                          # sin calibrar: no se sabe, queda como está
            return
        if self.estado_sensor[i] == REPOSO:
            if p >= P_CC_MMHG:
                self.estado_sensor[i] = CONTANDO
            return
        self.t_presion[i] += dt                  # también durante el alivio
        if p < P_ALIVIO_MMHG:
            self.t_alivio[i] += dt
            if self.t_alivio[i] >= T_ALIVIO_MIN * 60:         # alivio sostenido: reinicio
                self.estado_sensor[i] = REPOSO
                self.t_presion[i] = self.t_alivio[i] = 0.0
                return
        else:
            self.t_alivio[i] = 0.0               # alivio interrumpido
        if self.t_presion[i] >= T_ALARMA_MIN * 60:
            self.estado_sensor[i] = EN_ALARMA
        else:
            self.estado_sensor[i] = ALIVIANDO if p < P_ALIVIO_MMHG else CONTANDO

    def actualizar_riesgo(self, dt: float):
        """E6 a E8 con el último resultado de la placa, dt segundos después del anterior.

        Devuelve (alarmas, prealarmas): las regiones que recién entran en cada una. Una
        región que comparte sensores con otra que ya avisó es el mismo apoyo: no repite.
        """
        for i, p in enumerate(self.presion):
            self._contar_tiempo(i, p, dt)

        en_alarma = {s for r in self.regiones if r.alarma for s in r.sensores}
        avisados = en_alarma | {s for r in self.regiones if r.prealarma for s in r.sensores}
        self.regiones = []
        for sensores in agrupar_regiones(self.estado_sensor != REPOSO):
            p = self.presion[sensores]
            p_max = float(np.nanmax(p)) if not np.isnan(p).all() else float("nan")
            self.regiones.append(Region(sensores, float(self.t_presion[sensores].max()), p_max))
        return ([r for r in self.regiones if r.alarma and en_alarma.isdisjoint(r.sensores)],
                [r for r in self.regiones if r.prealarma and avisados.isdisjoint(r.sensores)])


# ======================================================================
# 8. PLANO (QGraphicsView)
# ======================================================================
class ItemCama(QGraphicsItem):
    """Tarjeta de una cama en el plano.

    Recuadro con el ícono de la cama a la izquierda y, a la derecha, tres renglones:
    nombre de la cama, nombre del paciente y patología ("Sin paciente" si está libre).
    La tarjeta siempre queda horizontal; "rotacion" solo gira el ícono.
    """

    def __init__(self, nombre, x, y, rotacion=0.0, editable=False):
        super().__init__()
        self.nombre = nombre
        self.rot = rotacion % 360
        self.paciente = None
        self.patologia = None
        self.conectada = False
        self.alarma = False
        self.prealarma = False
        self.parpadeo = False
        self.setPos(x, y)
        self.setAcceptHoverEvents(True)
        self.setZValue(2)
        if editable:
            self.setFlag(QGraphicsItem.ItemIsMovable, True)
            self.setFlag(QGraphicsItem.ItemSendsGeometryChanges, True)
            self.setCursor(Qt.SizeAllCursor)
        else:
            self.setCursor(Qt.PointingHandCursor)
        self.actualizar_tooltip()

    def boundingRect(self):
        return QRectF(-TARJETA_ANCHO / 2 - 6, -TARJETA_ALTO / 2 - 6, TARJETA_ANCHO + 12, TARJETA_ALTO + 12)

    def girar(self):
        self.rot = (self.rot + 90) % 360
        self.update()

    def set_estado(self, paciente, patologia, conectada, alarma, prealarma, parpadeo):
        nuevo = (paciente, patologia, conectada, alarma, prealarma, parpadeo)
        if nuevo != (self.paciente, self.patologia, self.conectada, self.alarma, self.prealarma,
                     self.parpadeo):
            (self.paciente, self.patologia, self.conectada, self.alarma, self.prealarma,
             self.parpadeo) = nuevo
            self.actualizar_tooltip()
            self.update()

    def actualizar_tooltip(self):
        pac = self.paciente or "Sin paciente"
        placa = "conectada" if self.conectada else "sin datos"
        extra = "<br><b style='color:#C00000'>¡ALARMA DE PRESIÓN!</b>" if self.alarma else ""
        if self.prealarma and not self.alarma:
            extra = "<br><b style='color:#E65100'>Prealarma de presión</b>"
        self.setToolTip(f"<b>{self.nombre}</b><br>{pac}<br><small>Placa: {placa}</small>{extra}")

    def _dibujar_icono(self, painter, zona: QRectF):
        """Cama vista desde arriba (con almohada), centrada en 'zona' y girada self.rot."""
        if self.rot % 180 == 0:                             # cama "parada"
            ancho, largo = zona.width() * 0.46, zona.height() * 0.72
        else:                                               # cama "acostada"
            largo, ancho = zona.width() * 0.82, zona.height() * 0.42
        painter.save()
        painter.translate(zona.center())
        painter.rotate(self.rot)
        r = QRectF(-ancho / 2, -largo / 2, ancho, largo)
        painter.setPen(QPen(QColor("#333333"), 1.5))
        painter.setBrush(QColor("white"))
        painter.drawRoundedRect(r, 5, 5)
        painter.setPen(QPen(QColor("#777777"), 1))
        painter.drawRoundedRect(QRectF(r.left() + 4, r.top() + 4, r.width() - 8, largo * 0.2), 3, 3)
        painter.drawLine(QLineF(r.left(), r.top() + largo * 0.38, r.right(), r.top() + largo * 0.38))
        painter.restore()

    def paint(self, painter, option, widget=None):
        r = QRectF(-TARJETA_ANCHO / 2, -TARJETA_ALTO / 2, TARJETA_ANCHO, TARJETA_ALTO)
        if self.alarma and self.parpadeo:
            fondo = QColor("#FF6B6B")
        elif self.alarma:
            fondo = QColor("#FFC9C9")
        elif self.prealarma:
            fondo = QColor("#FFD9A0")
        elif self.paciente:
            fondo = QColor("#CFE3FF")
        else:
            fondo = QColor("#F7F7F7")
        painter.setRenderHint(QPainter.Antialiasing)
        painter.setPen(QPen(QColor("#333333"), 2))
        painter.setBrush(fondo)
        painter.drawRect(r)

        # ícono de la cama
        icono = QRectF(r.left(), r.top(), TARJETA_ICONO, r.height())
        self._dibujar_icono(painter, icono)

        # columna de datos: cama / paciente / patología
        x_div = r.left() + TARJETA_ICONO
        painter.setPen(QPen(QColor("#333333"), 1.5))
        painter.drawLine(QLineF(x_div, r.top(), x_div, r.bottom()))
        alto_fila = r.height() / 3
        for k in (1, 2):
            y = r.top() + k * alto_fila
            painter.drawLine(QLineF(x_div, y, r.right(), y))

        if self.paciente:
            renglones = [(self.nombre, True, "black"), (self.paciente, False, "black"),
                         (self.patologia or "—", False, "#333333")]
        else:
            renglones = [(self.nombre, True, "black"), ("Sin paciente", False, "#777777"),
                         ("", False, "black")]
        ancho_txt = r.right() - x_div - 10
        for k, (txt, negrita, color) in enumerate(renglones):
            f = QFont()
            f.setPixelSize(16 if negrita else 13)
            f.setBold(negrita)
            f.setItalic(not self.paciente and k == 1)
            painter.setFont(f)
            painter.setPen(QColor(color))
            txt = painter.fontMetrics().elidedText(txt, Qt.ElideRight, int(ancho_txt))
            painter.drawText(QRectF(x_div + 5, r.top() + k * alto_fila, ancho_txt, alto_fila),
                             Qt.AlignCenter, txt)

        # indicador de placa (verde = enviando datos)
        painter.setPen(Qt.NoPen)
        painter.setBrush(QColor("#2DB82D") if self.conectada else QColor("#B0B0B0"))
        painter.drawEllipse(QPointF(r.right() - 1, r.top() + 1), 5, 5)

    def itemChange(self, change, value):
        if change == QGraphicsItem.ItemPositionChange and self.scene():
            x = min(max(round(value.x() / GRILLA) * GRILLA, TARJETA_ANCHO / 2),
                    ANCHO_PLANO - TARJETA_ANCHO / 2)
            y = min(max(round(value.y() / GRILLA) * GRILLA, TARJETA_ALTO / 2),
                    ALTO_PLANO - TARJETA_ALTO / 2)
            return QPointF(x, y)
        return super().itemChange(change, value)


def _ajustar_grilla(p: QPointF) -> QPointF:
    x = min(max(round(p.x() / GRILLA) * GRILLA, 0), ANCHO_PLANO)
    y = min(max(round(p.y() / GRILLA) * GRILLA, 0), ALTO_PLANO)
    return QPointF(x, y)


def _ajustar_angulo(a: QPointF, b: QPointF) -> QPointF:
    """Fuerza la línea a horizontal, vertical o diagonal a 45°."""
    dx, dy = b.x() - a.x(), b.y() - a.y()
    paso = round(math.atan2(dy, dx) / (math.pi / 4)) % 4     # 0: horiz, 1/3: diag, 2: vert
    if paso == 0:
        return QPointF(b.x(), a.y())
    if paso == 2:
        return QPointF(a.x(), b.y())
    d = round(((abs(dx) + abs(dy)) / 2) / GRILLA) * GRILLA
    return QPointF(a.x() + math.copysign(d, dx), a.y() + math.copysign(d, dy))


class VistaPlano(QGraphicsView):
    """Plano con paredes y camas. editable=False: solo ver y hacer clic en las camas."""
    cama_clic = pyqtSignal(str)

    MODO_PARED, MODO_BORRAR_PARED, MODO_AGREGAR_CAMA, MODO_ELIMINAR_CAMA = range(1, 5)
    PEN_PARED = QPen(QColor("#222222"), 5, Qt.SolidLine, Qt.RoundCap)

    def __init__(self, editable=False, parent=None):
        super().__init__(parent)
        self.editable = editable
        self.escena = QGraphicsScene(0, 0, ANCHO_PLANO, ALTO_PLANO, self)
        self.setScene(self.escena)
        self.setRenderHint(QPainter.Antialiasing)
        self.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.setVerticalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.setFrameShape(QFrame.StyledPanel)
        self.setMouseTracking(True)
        self.camas = {}                          # nombre -> ItemCama
        self.modo = None
        self.modificado = False
        self.linea_temp = None
        self.inicio_linea = None
        self.pos_al_presionar = {}
        # funciones que pone la pantalla de configuración
        self.pedir_nombre_cama = None            # () -> str | None
        self.puede_eliminar_cama = None          # (nombre) -> bool

    # ---------- carga / exportación ----------
    def cargar(self, paredes, camas):
        self.escena.clear()
        self.camas.clear()
        self.linea_temp = None
        for x1, y1, x2, y2 in paredes:
            self._agregar_pared(QLineF(x1, y1, x2, y2))
        for nombre, x, y, rot in camas:
            self._agregar_cama(nombre, x, y, rot)
        self.modificado = False

    def exportar(self):
        paredes = []
        for it in self.escena.items():
            if isinstance(it, QGraphicsLineItem) and it is not self.linea_temp:
                l = it.line()
                paredes.append((l.x1(), l.y1(), l.x2(), l.y2()))
        camas = [(n, c.pos().x(), c.pos().y(), c.rot) for n, c in self.camas.items()]
        return paredes, camas

    def _agregar_pared(self, linea: QLineF):
        it = self.escena.addLine(linea, self.PEN_PARED)
        it.setZValue(1)
        return it

    def _agregar_cama(self, nombre, x, y, rot=0.0):
        it = ItemCama(nombre, x, y, rot, editable=self.editable)
        self.escena.addItem(it)
        self.camas[nombre] = it
        return it

    def cama_en(self, p: QPointF):
        for it in self.escena.items(p):
            if isinstance(it, ItemCama):
                return it
        return None

    def set_modo(self, modo):
        self.modo = modo
        cursores = {self.MODO_PARED: Qt.CrossCursor, self.MODO_BORRAR_PARED: Qt.PointingHandCursor,
                    self.MODO_AGREGAR_CAMA: Qt.CrossCursor, self.MODO_ELIMINAR_CAMA: Qt.PointingHandCursor}
        self.viewport().setCursor(cursores.get(modo, Qt.ArrowCursor))
        for c in self.camas.values():
            c.setFlag(QGraphicsItem.ItemIsMovable, self.editable and modo is None)

    # ---------- dibujo ----------
    def _ajustar_vista(self):
        self.fitInView(self.escena.sceneRect().adjusted(-10, -10, 10, 10), Qt.KeepAspectRatio)

    def resizeEvent(self, e):
        super().resizeEvent(e)
        self._ajustar_vista()

    def showEvent(self, e):
        super().showEvent(e)
        self._ajustar_vista()

    def drawBackground(self, painter, rect):
        painter.fillRect(rect, QColor("#E9ECEF"))
        r = self.escena.sceneRect()
        painter.fillRect(r, QColor("white"))
        if self.editable:
            painter.setPen(QPen(QColor("#EEF1F4"), 0))
            x = 0.0
            while x <= ANCHO_PLANO:
                painter.drawLine(QLineF(x, 0, x, ALTO_PLANO))
                x += GRILLA * 2
            y = 0.0
            while y <= ALTO_PLANO:
                painter.drawLine(QLineF(0, y, ANCHO_PLANO, y))
                y += GRILLA * 2
        painter.setPen(QPen(QColor("#BBBBBB"), 0))
        painter.drawRect(r)
        if not self.camas and not self.editable:
            painter.setPen(QColor("#888888"))
            f = painter.font()
            f.setPointSize(16)
            painter.setFont(f)
            painter.drawText(r, Qt.AlignCenter, "Plano vacío\nUsá \"Configurar Plano\" para dibujarlo")

    # ---------- mouse ----------
    def mousePressEvent(self, e):
        p = self.mapToScene(e.pos())
        if not self.editable:
            cama = self.cama_en(p)
            if cama and e.button() == Qt.LeftButton:
                self.cama_clic.emit(cama.nombre)
            return

        if e.button() == Qt.RightButton:
            cama = self.cama_en(p)
            if cama:
                cama.girar()
                self.modificado = True
            return
        if e.button() != Qt.LeftButton:
            return

        if self.modo == self.MODO_PARED:
            self.inicio_linea = _ajustar_grilla(p)
            self.linea_temp = self.escena.addLine(QLineF(self.inicio_linea, self.inicio_linea),
                                                  QPen(QColor("#1565C0"), 4, Qt.DashLine))
        elif self.modo == self.MODO_BORRAR_PARED:
            zona = QRectF(p.x() - 8, p.y() - 8, 16, 16)
            for it in self.escena.items(zona):
                if isinstance(it, QGraphicsLineItem):
                    self.escena.removeItem(it)
                    self.modificado = True
                    break
        elif self.modo == self.MODO_AGREGAR_CAMA:
            nombre = self.pedir_nombre_cama() if self.pedir_nombre_cama else None
            if nombre:
                q = _ajustar_grilla(p)
                it = self._agregar_cama(nombre, q.x(), q.y())
                it.setPos(q)                     # ya en la escena: se ajusta a los bordes
                it.setFlag(QGraphicsItem.ItemIsMovable, False)
                self.modificado = True
        elif self.modo == self.MODO_ELIMINAR_CAMA:
            cama = self.cama_en(p)
            if cama and (self.puede_eliminar_cama is None or self.puede_eliminar_cama(cama.nombre)):
                self.escena.removeItem(cama)
                del self.camas[cama.nombre]
                self.modificado = True
        else:
            self.pos_al_presionar = {n: c.pos() for n, c in self.camas.items()}
            super().mousePressEvent(e)

    def mouseMoveEvent(self, e):
        if self.linea_temp is not None:
            fin = _ajustar_grilla(self.mapToScene(e.pos()))
            if not (e.modifiers() & Qt.ShiftModifier):          # Shift = ángulo libre
                fin = _ajustar_angulo(self.inicio_linea, fin)
            self.linea_temp.setLine(QLineF(self.inicio_linea, fin))
            return
        super().mouseMoveEvent(e)

    def mouseReleaseEvent(self, e):
        if self.linea_temp is not None:
            linea = self.linea_temp.line()
            self.escena.removeItem(self.linea_temp)
            self.linea_temp = None
            if linea.length() >= GRILLA:
                self._agregar_pared(linea)
                self.modificado = True
            return
        super().mouseReleaseEvent(e)
        if self.editable and self.modo is None:
            if any(self.pos_al_presionar.get(n) != c.pos() for n, c in self.camas.items()):
                self.modificado = True


# ======================================================================
# 9. MAPA DE PRESIÓN EN VIVO
# ======================================================================
class MapaPresion(QWidget):
    """Mapa de la cama completa: N_BLOQUES bloques de FILAS_BLOQUE x N_COLS apilados.

    La celda (0, 0) es la esquina superior izquierda y la última (N_FILAS_MAPA-1,
    N_COLS-1) la inferior derecha. Solo se pintan las filas que manda la placa
    (por ahora el bloque superior); los otros bloques muestran la cuadrícula vacía.
    """
    SEP_BLOQUES = 0.35                    # separación entre bloques (en lados de celda)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.valores = None
        self.t_presion = None
        self.texto_estado = "MAPA DE PRESIÓN VACÍO"
        self.vencido = False
        self.setMinimumSize(320, 520)

    def mostrar(self, valores, t_presion=None, texto_estado="", vencido=False):
        self.valores = None if valores is None else np.asarray(valores)
        self.t_presion = t_presion
        self.texto_estado = texto_estado
        self.vencido = vencido
        self.update()

    @staticmethod
    def _cartel(p: QPainter, zona: QRectF, texto: str, color: QColor):
        """Texto centrado en 'zona' sobre un recuadro blanco."""
        f = QFont()
        f.setPointSize(12)
        f.setBold(True)
        p.setFont(f)
        caja = p.boundingRect(zona.adjusted(10, 0, -10, 0), Qt.AlignCenter | Qt.TextWordWrap, texto)
        p.setPen(QPen(color, 1.5))
        p.setBrush(QColor(255, 255, 255, 235))
        p.drawRoundedRect(caja.adjusted(-10, -8, 10, 8), 6, 6)
        p.setPen(color)
        p.drawText(caja, Qt.AlignCenter | Qt.TextWordWrap, texto)

    MARGEN_BARRA = 80

    def _geometria(self):
        """(x0, y0, lado, sep): esquina de la celda (0, 0), lado de celda y separación de bloques."""
        filas, cols = N_FILAS_MAPA, N_COLS
        ancho_disp = self.width() - self.MARGEN_BARRA - 50
        alto_disp = self.height() - 50
        lado = max(10.0, min(ancho_disp / cols,
                             alto_disp / (filas + (N_BLOQUES - 1) * self.SEP_BLOQUES)))
        sep = lado * self.SEP_BLOQUES
        alto_total = lado * filas + sep * (N_BLOQUES - 1)
        x0 = 35 + (ancho_disp - lado * cols) / 2
        y0 = 30 + (alto_disp - alto_total) / 2
        return x0, y0, lado, sep

    def rect_celda(self, fila: int, col: int) -> QRectF:
        x0, y0, lado, sep = self._geometria()
        return QRectF(x0 + col * lado, y0 + fila * lado + (fila // FILAS_BLOQUE) * sep, lado, lado)

    def paintEvent(self, _e):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), QColor("white"))
        filas, cols = N_FILAS_MAPA, N_COLS
        x0, y0, lado, sep = self._geometria()
        alto_total = lado * filas + sep * (N_BLOQUES - 1)

        def y_fila(r):
            return y0 + r * lado + (r // FILAS_BLOQUE) * sep

        def rect_bloque(b):
            return QRectF(x0, y_fila(b * FILAS_BLOQUE), lado * cols, lado * FILAS_BLOQUE)

        m = matriz_pantalla(self.valores) if self.valores is not None else None
        tp = matriz_pantalla(self.t_presion) if self.t_presion is not None else None
        f = QFont()
        f.setPointSizeF(max(7.0, lado / 6.5))
        f.setBold(True)
        p.setFont(f)
        for r in range(filas):
            for c in range(cols):
                celda = QRectF(x0 + c * lado, y_fila(r), lado, lado)
                hay_dato = m is not None and not np.isnan(m[r, c])
                fondo = self.color_celda(r, c, m[r, c]) if hay_dato else QColor("white")
                p.setPen(QPen(QColor("#9E9E9E" if r < N_FILAS else "#D0D0D0"), 1))
                p.setBrush(fondo)
                p.drawRect(celda)
                if hay_dato:
                    p.setPen(color_texto(fondo))
                    p.drawText(celda, Qt.AlignCenter, self.texto_celda(r, c, m[r, c]))
                elif m is not None and r < N_FILAS:     # sensor sin calibrar
                    p.setPen(QColor("#999999"))
                    p.drawText(celda, Qt.AlignCenter, "S/C")
                # borde rojo: alarma; naranja oscuro: prealarma (NaN no entra)
                if tp is not None and tp[r, c] >= FRACCION_PREALARMA * T_ALARMA_MIN * 60:
                    en_alarma = tp[r, c] >= T_ALARMA_MIN * 60
                    p.setPen(QPen(QColor("#7F0000" if en_alarma else "#E65100"), 4))
                    p.setBrush(Qt.NoBrush)
                    p.drawRect(celda.adjusted(2, 2, -2, -2))

        # rótulos: columnas arriba, filas a la izquierda
        f2 = QFont()
        f2.setPointSize(8)
        p.setFont(f2)
        p.setPen(QColor("#555555"))
        for c in range(cols):
            p.drawText(QRectF(x0 + c * lado, y0 - 20, lado, 18), Qt.AlignCenter, f"C{c}")
        for r in range(filas):
            p.drawText(QRectF(x0 - 34, y_fila(r), 30, lado), Qt.AlignCenter, f"F{r}")

        # contorno de cada bloque
        p.setPen(QPen(QColor("#333333"), 2))
        p.setBrush(Qt.NoBrush)
        for b in range(N_BLOQUES):
            p.drawRect(rect_bloque(b))

        if m is None:
            self._cartel(p, QRectF(x0, y0, lado * cols, alto_total), self.texto_estado,
                         QColor("#1565C0"))
        elif self.vencido:
            activa = QRectF(x0, y0, lado * cols, y_fila(N_FILAS - 1) + lado - y0)
            p.fillRect(activa, QColor(255, 255, 255, 170))
            self._cartel(p, activa, self.texto_estado, QColor("#C00000"))

        p.setFont(f2)
        self.dibujar_escala(p, y0, alto_total)
        p.end()

    def color_celda(self, fila: int, col: int, valor: float) -> QColor:
        return color_presion(valor)

    def texto_celda(self, fila: int, col: int, valor: float) -> str:
        return fmt_peso(valor)

    def dibujar_escala(self, p: QPainter, y0: float, alto_total: float):
        """Barra de colores, a la derecha del mapa."""
        bx, by, bh = self.width() - self.MARGEN_BARRA + 20, y0, alto_total
        grad = QLinearGradient(0, by + bh, 0, by)
        for i, col in enumerate(COLORES_ESCALA):
            grad.setColorAt(i / (len(COLORES_ESCALA) - 1), QColor(col))
        p.setPen(QPen(QColor("#555555"), 1))
        p.setBrush(QBrush(grad))
        p.drawRect(QRectF(bx, by, 16, bh))
        for v in (0, UMBRAL_PRESION_G, PESO_MAX_ESC_G / 2, PESO_MAX_ESC_G * 0.75, PESO_MAX_ESC_G):
            y = by + bh - v / PESO_MAX_ESC_G * bh
            p.drawLine(QLineF(bx + 16, y, bx + 20, y))
            p.drawText(QRectF(bx + 22, y - 8, 50, 16), Qt.AlignVCenter | Qt.AlignLeft, f"{v:.0f} g")


class BarraTiempo(QWidget):
    """Tiempo bajo presión: barra de verde a rojo que se completa al llegar a la alarma,
    con el contador y un cronómetro al costado."""
    COLORES = ["#2DB82D", "#FFE600", "#FF9800", "#E00000"]
    ANCHO_CONTADOR = 240

    def __init__(self, parent=None):
        super().__init__(parent)
        self.t = None                        # s; None = sin paciente
        self.alarma = False
        self.setFixedHeight(46)

    def mostrar(self, t, alarma=False):
        self.t, self.alarma = t, alarma
        self.update()

    def paintEvent(self, _e):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        total = T_ALARMA_MIN * 60
        barra = QRectF(2, 9, self.width() - self.ANCHO_CONTADOR - 14, self.height() - 18)

        p.setPen(Qt.NoPen)
        p.setBrush(QColor("#E4E4E4"))
        p.drawRoundedRect(barra, 8, 8)
        if self.t:
            grad = QLinearGradient(barra.left(), 0, barra.right(), 0)
            for i, color in enumerate(self.COLORES):
                grad.setColorAt(i / (len(self.COLORES) - 1), QColor(color))
            p.save()
            p.setClipRect(QRectF(0, 0, barra.left() + barra.width() * min(self.t / total, 1.0),
                                 self.height()))
            p.setBrush(QBrush(grad))
            p.drawRoundedRect(barra, 8, 8)
            p.restore()
        p.setPen(QPen(QColor("#555555"), 1.5))
        p.setBrush(Qt.NoBrush)
        p.drawRoundedRect(barra, 8, 8)
        if self.t is None:
            p.drawText(barra, Qt.AlignCenter, "Sin paciente: el tiempo no se cuenta")

        color = QColor("#999999") if self.t is None else QColor("#C00000" if self.alarma else "#333333")
        x = barra.right() + 14
        self._cronometro(p, x + 13, self.height() / 2 + 3, 12, color)
        f = QFont()
        f.setPixelSize(20)
        f.setBold(True)
        p.setFont(f)
        p.setPen(color)
        texto = "--:--" if self.t is None else fmt_cronometro(self.t)
        p.drawText(QRectF(x + 34, 0, self.ANCHO_CONTADOR - 34, self.height()),
                   Qt.AlignVCenter | Qt.AlignLeft, f"{texto} / {fmt_cronometro(total)}")
        p.end()

    def _cronometro(self, p: QPainter, cx: float, cy: float, r: float, color: QColor):
        """Ícono de cronómetro; la aguja da una vuelta por minuto."""
        p.save()
        p.translate(cx, cy)
        p.setBrush(QColor("white"))
        p.setPen(QPen(color, 2.5, Qt.SolidLine, Qt.RoundCap))
        p.drawEllipse(QRectF(-r, -r, 2 * r, 2 * r))
        p.drawLine(QLineF(0, -r, 0, -r - 4))             # pulsador
        p.drawLine(QLineF(-4, -r - 5, 4, -r - 5))
        p.drawLine(QLineF(r * 0.78, -r * 0.78, r * 0.98, -r * 0.98))
        p.rotate(((self.t or 0) % 60) * 6)
        p.drawLine(QLineF(0, 0, 0, -r * 0.62))
        p.restore()


class MapaAlgoritmo(MapaPresion):
    """Resultado del algoritmo de la placa: presión filtrada (mmHg), con el color de su nivel."""
    MARGEN_BARRA = 110

    def __init__(self, parent=None):
        super().__init__(parent)
        self.nivel = None

    def mostrar_resultado(self, presion, nivel, texto_estado="", vencido=False, t_presion=None):
        self.nivel = nivel
        self.mostrar(presion, t_presion, texto_estado=texto_estado, vencido=vencido)

    def _nivel(self, fila: int, col: int):
        """Nivel de la celda, o None si no hay dato."""
        n = self.nivel[fila * N_COLS + col]
        return None if np.isnan(n) else int(min(max(n, 0), len(COLORES_NIVEL) - 1))

    def color_celda(self, fila, col, valor):
        n = self._nivel(fila, col)
        return QColor("white" if n is None else COLORES_NIVEL[n])

    def texto_celda(self, fila, col, valor):
        n = self._nivel(fila, col)
        return f"{valor:.0f}" if n is None else f"{valor:.0f}\nN{n}"

    def dibujar_escala(self, p, y0, alto_total):
        bx = self.width() - self.MARGEN_BARRA + 15
        p.setPen(QColor("#555555"))
        p.drawText(QRectF(bx, y0 - 20, 90, 18), Qt.AlignVCenter | Qt.AlignLeft, "mmHg")
        for n, (color, texto) in enumerate(zip(COLORES_NIVEL, TEXTOS_NIVEL)):
            y = y0 + (len(COLORES_NIVEL) - 1 - n) * 42         # el más alto arriba
            p.setPen(QPen(QColor("#555555"), 1))
            p.setBrush(QColor(color))
            p.drawRect(QRectF(bx, y, 18, 34))
            p.drawText(QRectF(bx + 24, y, 70, 34), Qt.AlignVCenter | Qt.AlignLeft,
                       f"Nivel {n}\n{texto}")


class MapaCalibracion(MapaPresion):
    """Mapa en vivo que marca el sensor a registrar y los ya calibrados.

    Clic en un sensor: elegirlo.
    """
    sensor_clic = pyqtSignal(int)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.actual = None                   # índice del sensor a registrar
        self.calibrados = set()              # índices de sensores

    def mousePressEvent(self, e):
        if e.button() == Qt.LeftButton:
            for s in range(N_SENSORES):
                if self.rect_celda(*divmod(s, N_COLS)).contains(QPointF(e.pos())):
                    self.sensor_clic.emit(s)
                    return

    def paintEvent(self, e):
        super().paintEvent(e)
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        for s in self.calibrados:
            celda = self.rect_celda(*divmod(s, N_COLS))
            lado = celda.width()
            p.setPen(Qt.NoPen)
            p.setBrush(QColor("#2E7D32"))
            d = lado * 0.32
            marca = QRectF(celda.right() - d - 1, celda.top() + 1, d, d)
            p.drawEllipse(marca)
            p.setPen(QPen(QColor("white"), max(1.2, d / 8)))
            p.drawPolyline(*[QPointF(marca.left() + d * fx, marca.top() + d * fy)
                             for fx, fy in ((0.25, 0.52), (0.43, 0.72), (0.76, 0.32))])
        if self.actual is not None:
            p.setPen(QPen(QColor("#FF6D00"), 4))
            p.setBrush(Qt.NoBrush)
            p.drawRect(self.rect_celda(*divmod(self.actual, N_COLS)).adjusted(1, 1, -1, -1))
        p.end()


# ======================================================================
# 10. DIÁLOGOS
# ======================================================================
class DialogoPaciente(QDialog):
    def __init__(self, cama: str, parent=None):
        super().__init__(parent)
        self.setWindowTitle(f"Ingresar paciente — {cama}")
        self.setMinimumWidth(380)
        form = QFormLayout()
        self.nombre = QLineEdit()
        self.apellido = QLineEdit()
        self.edad = QSpinBox()
        self.edad.setRange(0, 120)
        self.edad.setValue(60)
        self.edad.setSuffix(" años")
        self.sexo = QComboBox()
        self.sexo.addItems(["Femenino", "Masculino", "Otro"])
        self.patologia = QLineEdit()
        self.fecha = QDateEdit(QDate.currentDate())
        self.fecha.setCalendarPopup(True)
        self.fecha.setDisplayFormat("dd/MM/yyyy")
        form.addRow("Nombre:", self.nombre)
        form.addRow("Apellido:", self.apellido)
        form.addRow("Edad:", self.edad)
        form.addRow("Sexo:", self.sexo)
        form.addRow("Patología:", self.patologia)
        form.addRow("Fecha de ingreso:", self.fecha)
        botones = QDialogButtonBox(QDialogButtonBox.Ok | QDialogButtonBox.Cancel)
        botones.button(QDialogButtonBox.Ok).setText("Aceptar")
        botones.button(QDialogButtonBox.Cancel).setText("Cancelar")
        botones.accepted.connect(self._aceptar)
        botones.rejected.connect(self.reject)
        lay = QVBoxLayout(self)
        lay.addLayout(form)
        lay.addWidget(botones)

    def _aceptar(self):
        if not self.nombre.text().strip() or not self.apellido.text().strip():
            QMessageBox.warning(self, "Faltan datos", "Completá nombre y apellido.")
            return
        self.accept()

    def datos(self) -> dict:
        return {"nombre": self.nombre.text().strip(), "apellido": self.apellido.text().strip(),
                "edad": self.edad.value(), "sexo": self.sexo.currentText(),
                "patologia": self.patologia.text().strip(),
                "fecha_ingreso": self.fecha.date().toString("yyyy-MM-dd")}


class DialogoCalibracion(QDialog):
    """Calibración: por cada sensor se colocan los tres pesos y se envían sus tres valores.

    La tabla es la matriz de calibración: una fila por sensor con las tensiones medidas
    con cada peso (a, b, c) y el valor actual. "Registrar" toma el valor que mide la placa
    con el peso puesto; con los tres pesos de un sensor listos, "Enviar" se los manda y la
    placa (tarea de Procesamiento) calcula y guarda su curva de calibración.
    """
    ERRORES = {
        "sensor": "La placa no tiene ese sensor.",
        "sin_tara": "La placa se reinició: hay que tararla antes de seguir calibrando.",
        "no_creciente": "Los tres valores tienen que ser crecientes (a < b < c) y mayores que 0. "
                        "Repetí la medición del sensor.",
        "memoria": "La placa no pudo guardar la calibración. Probá enviarla de nuevo.",
    }
    COL_MEDIDO, COL_PESO, COL_ESTADO = 4, 5, 6

    def __init__(self, ventana, cama: str):
        super().__init__(ventana)
        self.v, self.cama = ventana, cama
        self.guardados = {}                      # sensor -> (a, b, c, modo), ya en la placa
        self.pendientes = {}                     # sensor -> [a, b, c] (None = falta), sin enviar
        self.medido = None                       # último vector_medido (décimas de cuenta)
        self.sensor, self.peso = 0, 0            # celda a registrar
        self.muestras = None                     # lista mientras se registra
        self.t_registro = 0.0
        self.por_enviar = []                     # sensores que falta enviar
        self.orden = None                        # "leer" o el sensor enviado: espera respuesta
        self.t_orden = 0.0

        self.setWindowTitle(f"Calibrar sensores — {cama}")
        self.resize(1200, 720)
        self.mapa = MapaCalibracion()
        self.mapa.sensor_clic.connect(lambda s: self._elegir(s, self._peso_faltante(s)))

        self.lbl_paso = QLabel()
        self.lbl_paso.setObjectName("titulo")
        ayuda = QLabel("Colocá el peso indicado sobre el sensor marcado en naranja, esperá a que se "
                       "estabilice y apretá <b>Registrar</b>. Con un clic en el mapa o en la tabla "
                       "se elige otro sensor u otro peso.")
        ayuda.setWordWrap(True)
        encabezados = ["Sensor"] + [f"{letra}: {g} g\n[V]" for letra, g in zip("abc", PESOS_CAL_G)] + \
                      ["Medido\nahora [V]", "Calibrado\n[g]", "Estado"]
        self.tabla = QTableWidget(N_SENSORES, len(encabezados))
        self.tabla.setHorizontalHeaderLabels(encabezados)
        self.tabla.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.tabla.setSelectionMode(QAbstractItemView.NoSelection)
        self.tabla.setFocusPolicy(Qt.NoFocus)
        self.tabla.verticalHeader().setVisible(False)
        self.tabla.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        for s in range(N_SENSORES):
            for col in range(len(encabezados)):
                it = QTableWidgetItem("({},{})".format(*divmod(s, N_COLS)) if col == 0 else "")
                it.setTextAlignment(Qt.AlignCenter)
                self.tabla.setItem(s, col, it)
        self.tabla.cellClicked.connect(
            lambda s, col: self._elegir(s, col - 1 if 1 <= col <= 3 else self._peso_faltante(s)))
        self.lbl_mensaje = QLabel()
        self.lbl_mensaje.setWordWrap(True)
        self.lbl_mensaje.setMinimumHeight(36)
        self.b_registrar = boton("Registrar")
        self.b_registrar.clicked.connect(self._registrar)
        self.b_enviar = boton("Enviar")
        self.b_enviar.clicked.connect(self._enviar)
        self.b_cerrar = boton("Cerrar")
        self.b_cerrar.clicked.connect(self.reject)
        botones = QHBoxLayout()
        for b in (self.b_registrar, self.b_enviar, self.b_cerrar):
            b.setMinimumWidth(0)
            b.setAutoDefault(False)
            botones.addWidget(b, 1)

        panel = QVBoxLayout()
        panel.addWidget(self.lbl_paso)
        panel.addWidget(ayuda)
        panel.addWidget(self.tabla, 1)
        panel.addWidget(self.lbl_mensaje)
        panel.addLayout(botones)
        lay = QHBoxLayout(self)
        lay.addWidget(self.mapa, 2)
        lay.addLayout(panel, 3)

        self.v.mqtt.calibracion.connect(self._on_respuesta)
        self.v.mqtt.medido.connect(self._on_medido)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self._tic)
        self.timer.start(300)
        self.t_modo = 0.0
        self._avisar_modo()
        self._ordenar("leer", "leer")
        self._elegir(0, 0)

    # ---------- registro de los pesos ----------
    def _peso_faltante(self, s: int) -> int:
        valores = self.pendientes.get(s, [None] * 3)
        return valores.index(None) if None in valores else 0

    def _ocupado(self) -> bool:
        return self.orden is not None or self.muestras is not None

    def _elegir(self, s: int, peso: int):
        if self.muestras is None and not self.por_enviar:
            self.sensor, self.peso = s, peso
            self.tabla.scrollToItem(self.tabla.item(s, 0))
            self._refrescar()

    def _registrar(self):
        if not self._ocupado():
            self.muestras, self.t_registro = [], time.time()
            self._mensaje("Midiendo... no mover el peso.")
            self._refrescar()

    def _on_medido(self, cama: str, vector):
        if cama != self.cama or not self.isVisible():
            return
        self.medido = vector
        if self.muestras is not None:
            self.muestras.append(vector[self.sensor])
            # la primera trama se descarta: su promedio empezó antes de apretar "Registrar"
            if len(self.muestras) > N_TRAMAS_CAL:
                valor = float(np.mean(self.muestras[1:]))
                self.muestras = None
                self._registrado(valor)
        self._refrescar()

    def _registrado(self, decimas: float):
        s = self.sensor
        if np.isnan(decimas):
            self._mensaje("El sensor está saturado: el valor no sirve para calibrar.", error=True)
            return
        valores = self.pendientes.setdefault(s, [None] * 3)
        valores[self.peso] = decimas
        self._mensaje("Sensor ({},{}) con {} g: {:.3f} V".format(
            *divmod(s, N_COLS), PESOS_CAL_G[self.peso], decimas_a_voltios(decimas)))
        if None in valores:
            self._elegir(s, self._peso_faltante(s))
        else:
            self._mensaje("Sensor ({},{}) completo: apretá Enviar.".format(*divmod(s, N_COLS)))

    # ---------- envío a la placa ----------
    def _completos(self):
        return [s for s in sorted(self.pendientes) if None not in self.pendientes[s]]

    def _ordenar(self, texto: str, orden) -> bool:
        if not self.v.mqtt.ordenar_calibracion(self.cama, texto):
            self._mensaje("No hay conexión con el broker MQTT.", error=True)
            return False
        self.orden, self.t_orden = orden, time.time()
        return True

    def _avisar_modo(self):
        """Mientras el menú está abierto la placa manda los pesos cada 1 s y sin filtrar."""
        if time.time() - self.t_modo >= T_CAL_MODO:
            self.t_modo = time.time()
            self.v.mqtt.ordenar_calibracion(self.cama, "modo,1")

    def _enviar(self):
        if not self._ocupado():
            self.por_enviar = self._completos()
            self._enviar_siguiente()

    def _enviar_siguiente(self):
        if self.por_enviar:
            s = self.por_enviar[0]
            f, c = divmod(s, N_COLS)
            abc = ",".join(f"{v:.0f}" for v in self.pendientes[s])
            if self._ordenar(f"sensor,{f},{c},{abc}", s):
                self._mensaje(f"Enviando los parámetros del sensor ({f},{c})...")
            else:
                self.por_enviar = []
        self._refrescar()

    # ---------- respuestas ----------
    def _on_respuesta(self, cama: str, campos: list):
        if cama != self.cama or not self.isVisible():
            return
        try:
            if campos[0] == "tara" and campos[1] == "0" and self.orden == "leer":
                self._abandonar("Primero hay que tarar los sensores: la placa no se taró desde que "
                                "se encendió.")
                return
            if campos[0] == "fin" and self.orden == "leer":
                self.orden = None
            elif campos[0] == "sensor":
                f, c, va, vb, vc = (int(x) for x in campos[1:6])
                self._sensor_guardado(f * N_COLS + c, (va, vb, vc, campos[6]))
            elif campos[0] == "error":
                self._error(int(campos[1]) * N_COLS + int(campos[2]), campos[3])
        except (ValueError, IndexError):
            print(f"[Calibrar] Respuesta inválida de '{cama}': {campos}")
        self._refrescar()

    def _sensor_guardado(self, s: int, datos: tuple):
        if not 0 <= s < N_SENSORES:
            return
        self.guardados[s] = datos
        if s != self.orden:                      # parte de la respuesta a "leer"
            return
        self.orden = None
        self.pendientes.pop(s, None)
        if s in self.por_enviar:
            self.por_enviar.remove(s)
        pac = self.v.pacientes.get(self.cama)
        self.v.bd.registrar_evento(pac["id"] if pac else None, self.cama, "calibracion",
                                   "sensor ({},{}): a={:.3f} b={:.3f} c={:.3f} V, {}".format(
                                       *divmod(s, N_COLS),
                                       *(decimas_a_voltios(v) for v in datos[:3]), datos[3]))
        if self.por_enviar:
            self._enviar_siguiente()
            return
        if datos[3] == "respaldo":
            self._mensaje("Sensor ({},{}) calibrado en modo de respaldo (interpolación lineal): "
                          "conviene revisarlo.".format(*divmod(s, N_COLS)), error=True)
        else:
            self._mensaje("Sensor ({},{}) calibrado.".format(*divmod(s, N_COLS)))
        # pasar al próximo sensor sin calibrar
        orden = [(s + k) % N_SENSORES for k in range(1, N_SENSORES)]
        sig = next((i for i in orden if i not in self.guardados), None)
        if sig is not None:
            self._elegir(sig, self._peso_faltante(sig))

    def _error(self, s: int, motivo: str):
        if s != self.orden:
            return
        self.orden, self.por_enviar = None, []
        if motivo == "no_creciente":             # hay que volver a medirlo
            self.pendientes.pop(s, None)
        self._elegir(s, self._peso_faltante(s))
        self._mensaje("Sensor ({},{}): ".format(*divmod(s, N_COLS)) +
                      self.ERRORES.get(motivo, f"la placa informó un error: {motivo}"), error=True)

    # ---------- cierre ----------
    def _cerrar(self):
        """Deja de escuchar a la placa."""
        self.timer.stop()
        self.v.mqtt.ordenar_calibracion(self.cama, "modo,0")
        self.v.mqtt.calibracion.disconnect(self._on_respuesta)
        self.v.mqtt.medido.disconnect(self._on_medido)

    def _abandonar(self, texto: str):
        self._cerrar()
        QMessageBox.warning(self, "Calibrar", texto)
        super().reject()

    def reject(self):                            # Cerrar, Esc o la X de la ventana
        if self.pendientes:
            r = QMessageBox.question(self, "Calibrar", "Hay valores registrados que no se enviaron a "
                                                       "la placa y se van a perder.\n¿Cerrar igual?")
            if r != QMessageBox.Yes or not self.isVisible():
                return
        self._cerrar()
        super().reject()

    # ---------- pantalla ----------
    def _tic(self):
        ahora = time.time()
        self._avisar_modo()
        if self.orden is not None and ahora - self.t_orden > T_CAL_MAX:
            inicio, self.orden, self.por_enviar = self.orden == "leer", None, []
            if inicio:
                self._abandonar("La placa no respondió. Verificá que esté conectada y que tenga el "
                                "firmware con calibración.")
                return
            self._mensaje("La placa no respondió. Probá enviar de nuevo.", error=True)
        if self.muestras is not None and ahora - self.t_registro > T_CAL_MAX:
            self.muestras = None
            self._mensaje("No llegan mediciones de la placa. Probá de nuevo.", error=True)
        self._refrescar()

    def _mensaje(self, texto: str, error: bool = False):
        self.lbl_mensaje.setStyleSheet(f"color: {'#C00000' if error else '#2E7D32'}")
        self.lbl_mensaje.setText(texto)

    def _refrescar(self):
        est = self.v.estado(self.cama)
        self.lbl_paso.setText("Sensor ({},{}) — {} g".format(*divmod(self.sensor, N_COLS),
                                                             PESOS_CAL_G[self.peso]))
        listo = not self._ocupado()
        completos = self._completos()
        self.b_registrar.setEnabled(listo and est.conectada())
        self.b_enviar.setEnabled(listo and bool(completos))
        self.b_enviar.setText(f"Enviar ({len(completos)} sensores)" if len(completos) > 1 else "Enviar")
        # Enter: enviar si el sensor elegido ya tiene los tres pesos; si no, registrar
        enter = self.b_enviar if self.sensor in completos else self.b_registrar
        for b in (self.b_registrar, self.b_enviar):
            b.setDefault(b is enter)
            nombre = "primario" if b is enter else ""
            if b.objectName() != nombre:
                b.setObjectName(nombre)
                b.style().unpolish(b)
                b.style().polish(b)
        self._refrescar_tabla(est)
        self.mapa.actual = self.sensor
        self.mapa.calibrados = set(self.guardados)
        if est.valores is None:
            self.mapa.mostrar(None, texto_estado="Esperando datos de la placa")
        else:
            self.mapa.mostrar(est.valores, vencido=not est.conectada(),
                              texto_estado="SIN DATOS DE LA PLACA")

    def _refrescar_tabla(self, est):
        def poner(fila, col, texto, color="black", fondo="white"):
            it = self.tabla.item(fila, col)
            if it.text() != texto:
                it.setText(texto)
            it.setForeground(QColor(color))
            it.setBackground(QColor(fondo))

        for s in range(N_SENSORES):
            nuevos = self.pendientes.get(s, [None] * 3)
            viejos = self.guardados.get(s)
            for k in range(3):
                fondo = "#FFCC80" if (s, k) == (self.sensor, self.peso) else "white"
                if nuevos[k] is not None:
                    poner(s, k + 1, f"{decimas_a_voltios(nuevos[k]):.3f}", "#1565C0", fondo)
                elif viejos:
                    poner(s, k + 1, f"{decimas_a_voltios(viejos[k]):.3f}", "black", fondo)
                else:
                    poner(s, k + 1, "—", "#999999", fondo)
            if self.medido is None:
                poner(s, self.COL_MEDIDO, "—")
            elif np.isnan(self.medido[s]):
                poner(s, self.COL_MEDIDO, "saturado", "#C00000")
            else:
                poner(s, self.COL_MEDIDO, f"{decimas_a_voltios(self.medido[s]):.3f}")
            g = np.nan if est.valores is None else est.valores[s]
            poner(s, self.COL_PESO, "—" if np.isnan(g) else fmt_peso(g))
            if s in self.pendientes:
                poner(s, self.COL_ESTADO, "Sin enviar", "#1565C0")
            elif viejos is None:
                poner(s, self.COL_ESTADO, "Sin calibrar", "#999999")
            elif viejos[3] == "respaldo":
                poner(s, self.COL_ESTADO, "Respaldo (revisar)", "#C00000")
            else:
                poner(s, self.COL_ESTADO, "Calibrado", "#2E7D32")


Posicion = namedtuple("Posicion", "pos ini fin rotacion")       # rotacion: terminó en un cambio de posición
Apoyo = namedtuple("Apoyo", "sensor ini fin p_max")            # sensor sobre el cierre capilar
Alarma = namedtuple("Alarma", "ini fin cortada")               # cortada: no se registró el final


def tramos_monitoreo(ts):
    """[(primera, última)] posición en ts de cada tramo sin cortes del monitoreo."""
    if not len(ts):
        return []
    cortes = np.flatnonzero(np.diff(ts) > T_CORTE_INFORME)
    return list(zip([0, *(cortes + 1)], [*cortes, len(ts) - 1]))


def historial_posiciones(eventos, ts, fin: float):
    """Posiciones detectadas por la placa, en orden y sin el tiempo no monitoreado.

    "rotacion" es True si la posición terminó porque el paciente pasó a la otra; no
    cuentan como rotación levantarse de la cama ni un corte del monitoreo.
    """
    cambios = []
    for e in eventos:
        if e["tipo"] == "posicion" and (not cambios or cambios[-1][0] != e["detalle"]):
            cambios.append((e["detalle"], e["ts"]))
    tramos = [(ts[a], ts[b]) for a, b in tramos_monitoreo(ts)]
    partes = []
    for k, (pos, ini) in enumerate(cambios):
        hasta = cambios[k + 1][1] if k + 1 < len(cambios) else fin
        for a, b in tramos:
            if min(b, hasta) > max(a, ini):
                partes.append((pos, float(max(a, ini)), float(min(b, hasta))))
    lista = []
    for k, (pos, a, b) in enumerate(partes):
        sig = partes[k + 1] if k + 1 < len(partes) else None
        rota = (sig is not None and sig[1] - b <= T_CORTE_INFORME and sig[0] != pos
                and "sin_paciente" not in (pos, sig[0]))
        lista.append(Posicion(pos, a, b, rota))
    return lista


def apoyos_criticos(ts, gramos):
    """Veces que cada sensor estuvo sobre el cierre capilar, con la regla de E6.

    Empieza al llegar a P_CC_MMHG y termina cuando baja de P_ALIVIO_MMHG durante
    T_ALIVIO_MIN (se toma el momento en que empezó a bajar) o se corta el monitoreo.
    """
    presion = gramos * MMHG_POR_G
    # 2 = sobre el cierre capilar, 0 = aliviado, 1 = intermedio o sin dato (no cambia el estado)
    clase = np.ones(presion.shape, dtype=np.int8)
    clase[presion >= P_CC_MMHG] = 2
    clase[presion < P_ALIVIO_MMHG] = 0
    lista = []
    for a, b in tramos_monitoreo(ts):
        for s in range(presion.shape[1]):
            c = clase[a:b + 1, s]
            if not (c == 2).any():
                continue
            inicios = np.concatenate(([0], np.flatnonzero(np.diff(c)) + 1)) + a
            ini = None
            for k, i in enumerate(inicios):
                hasta = inicios[k + 1] if k + 1 < len(inicios) else b
                if ini is None:
                    if clase[i, s] == 2:
                        ini = i
                elif clase[i, s] == 0 and ts[hasta] - ts[i] >= T_ALIVIO_MIN * 60:
                    lista.append(Apoyo(s, float(ts[ini]), float(ts[i]),
                                       float(np.nanmax(presion[ini:i + 1, s]))))
                    ini = None
            if ini is not None:
                lista.append(Apoyo(s, float(ts[ini]), float(ts[b]),
                                   float(np.nanmax(presion[ini:b + 1, s]))))
    return lista


def duracion_alarmas(eventos, ts, fin: float) -> dict:
    """id del evento alarma_inicio -> Alarma. Si no hay alarma_fin, dura hasta que se cortó el monitoreo."""
    finales = [e["ts"] for e in eventos if e["tipo"] in ("alarma_fin", "alta")]
    tramos = [(ts[a], ts[b]) for a, b in tramos_monitoreo(ts)]
    salida = {}
    for e in eventos:
        if e["tipo"] != "alarma_inicio":
            continue
        termina = min((t for t in finales if t >= e["ts"]), default=None)
        corte = next((b for a, b in tramos if a - T_CORTE_INFORME <= e["ts"] <= b + T_CORTE_INFORME),
                     e["ts"])
        limite = fin if termina is None else termina
        cortada = limite - corte > T_CORTE_INFORME
        salida[e["id"]] = Alarma(e["ts"], float(max(corte, e["ts"])) if cortada else limite, cortada)
    return salida


def segundos_en_alarma(alarmas) -> float:
    """Tiempo con alguna alarma activa (las simultáneas se cuentan una sola vez)."""
    total, hasta = 0.0, 0.0
    for a in sorted(alarmas, key=lambda a: a.ini):
        total += max(0.0, a.fin - max(a.ini, hasta))
        hasta = max(hasta, a.fin)
    return total


def inicio_del_dia(ts: float) -> datetime:
    return datetime.fromtimestamp(ts).replace(hour=0, minute=0, second=0, microsecond=0)


def inicio_de_semana(ts: float) -> datetime:
    dia = inicio_del_dia(ts)
    return dia - timedelta(days=dia.weekday())


def _lienzo(fig):
    """Figura de matplotlib -> widget de Qt."""
    try:
        from matplotlib.backends.backend_qtagg import FigureCanvasQTAgg
    except ImportError:
        from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg
    return FigureCanvasQTAgg(fig)


class DialogoInforme(QDialog):
    """Informe de un paciente: resumen, posiciones y rotación, zonas críticas, riesgo y mapas."""

    def __init__(self, bd: BaseDatos, pid: int, parent=None):
        super().__init__(parent)
        self.bd, self.pid = bd, pid
        pac = bd.paciente(pid)
        self.pac = pac
        self.ts, self.m, unidad, omitidas = bd.mediciones(pid)
        self.unidad = unidad
        self.fmt = UNIDADES[unidad]
        dec = self.fmt["dec"]
        eventos = bd.eventos(pid)
        fin = pac["ts_alta"] or time.time()

        self.setWindowTitle(f"Informe — {pac['apellido']}, {pac['nombre']}")
        self.resize(1050, 760)
        lay = QVBoxLayout(self)

        estado = f"Alta: {fmt_fecha(pac['ts_alta'])}" if pac["ts_alta"] else "Internado"
        cab = QLabel(
            f"<h2>{pac['apellido']}, {pac['nombre']}</h2>"
            f"Cama <b>{pac['cama']}</b> · {pac['edad']} años · {pac['sexo']} · "
            f"Patología: {pac['patologia'] or '—'}<br>"
            f"Fecha de ingreso: {fmt_fecha_iso(pac['fecha_ingreso'])} · "
            f"Registrado: {fmt_fecha(pac['ts_ingreso'])} · {estado}")
        cab.setTextFormat(Qt.RichText)
        lay.addWidget(cab)

        n = len(self.ts)
        self.fin = fin
        self.eventos = eventos
        self.posiciones = historial_posiciones(eventos, self.ts, fin)
        self.apoyos = apoyos_criticos(self.ts, self.m) if unidad == "g" else []
        self.alarmas = duracion_alarmas(eventos, self.ts, fin)

        rotaciones = [p.fin - p.ini for p in self.posiciones if p.rotacion]
        por_zona = {}
        for a in self.apoyos:
            por_zona[a.sensor] = por_zona.get(a.sensor, 0.0) + a.fin - a.ini
        monitoreado = sum(self.ts[b] - self.ts[a] for a, b in tramos_monitoreo(self.ts))
        filas = [("Tiempo desde el ingreso", fmt_duracion(fin - pac["ts_ingreso"])),
                 ("Tiempo monitoreado", f"{fmt_duracion(monitoreado)} ({n} mediciones)"),
                 ("Cambios de posición", str(len(rotaciones))),
                 ("Tiempo medio de rotación",
                  fmt_duracion(np.mean(rotaciones)) if rotaciones else "—"),
                 ("Tiempo total en alarma", fmt_duracion(segundos_en_alarma(self.alarmas.values()))),
                 ("Alarmas / prealarmas", " / ".join(
                     str(sum(1 for e in eventos if e["tipo"] == t)) for t in ("alarma_inicio", "prealarma"))),
                 ("Taras realizadas", str(sum(1 for e in eventos if e["tipo"] == "tara")))]
        if por_zona:
            peor = max(por_zona, key=por_zona.get)
            filas.append(("Zona más comprometida",
                          f"{nombre_sensor(peor)} ({fmt_duracion(por_zona[peor])} sobre {P_CC_MMHG:.0f} mmHg)"))
        if n:
            prom, maximos = self._por_sensor()
            idx_max = int(np.nanargmax(maximos))
            filas += [
                ("Carga media (todos los sensores)", f"{np.nanmean(self.m):.{dec}f} {unidad}"),
                ("Carga máxima registrada", f"{np.nanmax(self.m):.{dec}f} {unidad} en {nombre_sensor(idx_max)}"),
                ("Sensor con mayor carga promedio",
                 f"{nombre_sensor(int(np.nanargmax(prom)))} ({np.nanmax(prom):.{dec}f} {unidad})"),
            ]
            sin_cal = int(np.isnan(self.m[-1]).sum())
            if sin_cal:
                filas.append(("Sensores sin calibrar (sin vigilancia)", str(sin_cal)))
        if omitidas:
            filas.append(("Mediciones no incluidas",
                          f"{omitidas} en voltios, anteriores a la calibración"))
        tabla = QLabel("<table cellspacing='6'>" + "".join(
            f"<tr><td>{a}:</td><td><b>{b}</b></td></tr>" for a, b in filas) + "</table>")
        tabla.setTextFormat(Qt.RichText)
        tabla.setAlignment(Qt.AlignTop | Qt.AlignLeft)

        tabs = QTabWidget()
        tabs.addTab(tabla, "Resumen")
        tabs.addTab(self._tab_posiciones(), "Historial de posiciones")
        tabs.addTab(self._tab_zonas(), "Zonas críticas")
        tabs.addTab(self._tab_riesgo(), "Situaciones de riesgo")
        tabs.addTab(self._graficos() if n else self._aviso(
            "Todavía no hay mediciones guardadas para este paciente."), "Mapas y evolución")
        lay.addWidget(tabs, 1)

        botones = QHBoxLayout()
        b_csv = QPushButton("Exportar CSV")
        b_csv.setEnabled(n > 0)
        b_csv.clicked.connect(self._exportar_csv)
        b_cerrar = QPushButton("Cerrar")
        b_cerrar.clicked.connect(self.accept)
        botones.addStretch()
        botones.addWidget(b_csv)
        botones.addWidget(b_cerrar)
        lay.addLayout(botones)

    def _por_sensor(self):
        """(promedio, máximo) de cada sensor; NaN en los que nunca estuvieron calibrados."""
        prom = np.full(N_SENSORES, np.nan)
        maximos = prom.copy()
        hay = ~np.isnan(self.m).all(axis=0)
        prom[hay] = np.nanmean(self.m[:, hay], axis=0)
        maximos[hay] = np.nanmax(self.m[:, hay], axis=0)
        return prom, maximos

    @staticmethod
    def _aviso(texto: str) -> QLabel:
        lab = QLabel(texto)
        lab.setAlignment(Qt.AlignCenter)
        return lab

    @staticmethod
    def _llenar(tabla, filas, colores=None):
        """Carga las filas de texto; colores = {(fila, columna): color}."""
        tabla.setRowCount(len(filas))
        for i, celdas in enumerate(filas):
            for j, txt in enumerate(celdas):
                it = QTableWidgetItem(txt)
                if colores and (i, j) in colores:
                    it.setForeground(QColor(colores[(i, j)]))
                tabla.setItem(i, j, it)

    # ---------- historial de posiciones y rotación ----------
    def _tab_posiciones(self):
        from matplotlib.figure import Figure
        pag = QWidget()
        lay = QVBoxLayout(pag)
        self.c_periodo = QComboBox()
        for texto, dias in PERIODOS_INFORME:
            self.c_periodo.addItem(texto, dias)
        fila = QHBoxLayout()
        fila.addWidget(QLabel("Período:"))
        fila.addWidget(self.c_periodo)
        fila.addStretch()
        lay.addLayout(fila)
        self.l_rotacion = QLabel()
        self.l_rotacion.setTextFormat(Qt.RichText)
        lay.addWidget(self.l_rotacion)
        self.fig_pos = Figure(figsize=(9, 1.5), layout="constrained")
        self.lienzo_pos = _lienzo(self.fig_pos)
        self.lienzo_pos.setFixedHeight(140)
        lay.addWidget(self.lienzo_pos)
        self.t_pos = PantallaInformes._tabla(["Posición", "Desde", "Hasta", "Duración"])
        lay.addWidget(self.t_pos, 1)
        self.c_periodo.currentIndexChanged.connect(self._refrescar_posiciones)
        self.c_periodo.setCurrentIndex(1)
        return pag

    def _refrescar_posiciones(self, *_):
        import matplotlib.dates as mdates
        dias = self.c_periodo.currentData()
        desde = self.fin - dias * 86400 if dias else 0.0
        lista = [p for p in self.posiciones if p.fin > desde]
        rotaciones = [p.fin - p.ini for p in lista if p.rotacion]
        tiempos = {}
        for p in lista:
            tiempos[p.pos] = tiempos.get(p.pos, 0.0) + p.fin - max(p.ini, desde)
        acostado = sum(t for pos, t in tiempos.items() if pos != "sin_paciente")
        mayor = max((p.fin - p.ini for p in lista if p.pos != "sin_paciente"), default=None)

        texto = ("Tiempo medio de rotación: <b style='font-size:16px'>"
                 + (fmt_duracion(np.mean(rotaciones)) if rotaciones else "—")
                 + f"</b> · Cambios de posición: <b>{len(rotaciones)}</b>")
        if mayor is not None:
            texto += f" · Mayor tiempo en una misma posición: <b>{fmt_duracion(mayor)}</b>"
        partes = [f"{POSICIONES[pos][0].capitalize()}: <b>{fmt_duracion(tiempos[pos])}</b> "
                  f"({100 * tiempos[pos] / acostado:.0f} %)"
                  for pos in ("boca_arriba", "de_lado") if pos in tiempos]
        if "sin_paciente" in tiempos:
            veces = sum(1 for p in lista if p.pos == "sin_paciente")
            partes.append(f"Fuera de la cama (baño, levantarse, etc.): <b>{fmt_duracion(tiempos['sin_paciente'])}</b> "
                          f"({veces} {'vez' if veces == 1 else 'veces'}, no cuenta como rotación)")
        self.l_rotacion.setText(texto + ("<br>" + " · ".join(partes) if partes else ""))

        filas, colores = [], {}
        for i, p in enumerate(reversed(lista)):            # la más reciente arriba
            nombre, color = POSICIONES.get(p.pos, (p.pos, "#000000"))
            colores[(i, 0)] = color
            filas.append([nombre, self._hora(p.ini), self._hora(p.fin), fmt_duracion(p.fin - p.ini)])
        if not filas:
            filas = [["No hay posiciones registradas en este período", "", "", ""]]
        self._llenar(self.t_pos, filas, colores)

        self.fig_pos.clear()
        ax = self.fig_pos.add_subplot()
        for y, pos in enumerate(("sin_paciente", "de_lado", "boca_arriba")):
            barras = []
            for p in lista:
                if p.pos == pos:
                    ini = mdates.date2num(datetime.fromtimestamp(max(p.ini, desde)))
                    barras.append((ini, mdates.date2num(datetime.fromtimestamp(p.fin)) - ini))
            ax.broken_barh(barras, (y - 0.35, 0.7), color=POSICIONES[pos][1])
        ax.set_yticks(range(3), ["Sin paciente", "De lado", "Boca arriba"], fontsize=8)
        ax.set_ylim(-0.5, 2.5)
        if lista:
            a = mdates.date2num(datetime.fromtimestamp(max(lista[0].ini, desde)))
            b = mdates.date2num(datetime.fromtimestamp(lista[-1].fin))
            ax.set_xlim(a, max(b, a + 1 / 1440))
            ax.xaxis.set_major_locator(mdates.AutoDateLocator(maxticks=8))
            ax.xaxis.set_major_formatter(mdates.DateFormatter("%d/%m %H:%M"))
        else:
            ax.set_xticks([])
        ax.tick_params(axis="x", labelsize=8)
        ax.grid(axis="x", alpha=0.3)
        self.lienzo_pos.draw_idle()

    @staticmethod
    def _hora(ts: float) -> str:
        return datetime.fromtimestamp(ts).strftime("%d/%m/%Y %H:%M:%S")

    # ---------- zonas críticas ----------
    def _tab_zonas(self):
        if not self.apoyos:
            return self._aviso("No hay zonas críticas registradas." if self.unidad == "g" else
                               "Las mediciones de este paciente son anteriores a la calibración "
                               "(en voltios):\nno se pueden calcular las zonas críticas.")
        from matplotlib.figure import Figure
        pag = QWidget()
        lay = QVBoxLayout(pag)
        self.c_agrupar = QComboBox()
        self.c_agrupar.addItems(["Por día", "Por semana"])
        self.c_fecha = QComboBox()
        self.c_fecha.setMinimumWidth(260)
        fila = QHBoxLayout()
        fila.addWidget(self.c_agrupar)
        fila.addWidget(self.c_fecha)
        fila.addStretch()
        lay.addLayout(fila)
        ayuda = QLabel(f"Sensores que superaron {P_CC_MMHG:.0f} mmHg (cierre capilar). "
                       f"Alerta: {FRACCION_PREALARMA * T_ALARMA_MIN:g} min seguidos o más. "
                       f"Crítico: {T_ALARMA_MIN:g} min o más. "
                       "Cada apoyo se cuenta en el día en que empezó.")
        ayuda.setObjectName("ayuda")
        ayuda.setWordWrap(True)
        lay.addWidget(ayuda)
        self.t_zonas = PantallaInformes._tabla(["Zona", "Veces", "Promedio", "Mayor tiempo",
                                                "Tiempo total", "Presión máxima", "Estado"])
        self.fig_zonas = Figure(figsize=(3, 5), layout="constrained")
        self.lienzo_zonas = _lienzo(self.fig_zonas)
        self.lienzo_zonas.setFixedWidth(270)
        cuerpo = QHBoxLayout()
        cuerpo.addWidget(self.t_zonas, 1)
        cuerpo.addWidget(self.lienzo_zonas)
        lay.addLayout(cuerpo, 1)
        self.c_agrupar.currentIndexChanged.connect(self._cargar_fechas)
        self.c_fecha.currentIndexChanged.connect(self._refrescar_zonas)
        self._cargar_fechas()
        return pag

    def _inicio_periodo(self, ts: float) -> datetime:
        return inicio_de_semana(ts) if self.c_agrupar.currentIndex() else inicio_del_dia(ts)

    def _cargar_fechas(self, *_):
        semana = self.c_agrupar.currentIndex() == 1
        self.c_fecha.blockSignals(True)
        self.c_fecha.clear()
        for d in sorted({self._inicio_periodo(a.ini) for a in self.apoyos}, reverse=True):
            texto = d.strftime("%d/%m/%Y")
            if semana:
                texto = f"Semana del {texto} al {(d + timedelta(days=6)).strftime('%d/%m/%Y')}"
            self.c_fecha.addItem(texto, d)
        self.c_fecha.blockSignals(False)
        self._refrescar_zonas()

    def _refrescar_zonas(self, *_):
        from matplotlib.colors import LinearSegmentedColormap
        elegido = self.c_fecha.currentData()
        por_sensor = {}
        for a in self.apoyos:
            if self._inicio_periodo(a.ini) == elegido:
                por_sensor.setdefault(a.sensor, []).append(a)
        total = np.full(N_SENSORES, np.nan)
        for s, lista in por_sensor.items():
            total[s] = sum(a.fin - a.ini for a in lista)

        filas, colores = [], {}
        for i, s in enumerate(sorted(por_sensor, key=lambda s: -total[s])):
            lista = por_sensor[s]
            mayor = max(a.fin - a.ini for a in lista)
            if mayor >= T_ALARMA_MIN * 60:
                estado, colores[(i, 6)] = "Crítico", "#C00000"
            elif mayor >= FRACCION_PREALARMA * T_ALARMA_MIN * 60:
                estado, colores[(i, 6)] = "Alerta", "#B8860B"
            else:
                estado = "Normal"
            filas.append([nombre_sensor(s), str(len(lista)), fmt_duracion(total[s] / len(lista)),
                          fmt_duracion(mayor), fmt_duracion(total[s]),
                          f"{max(a.p_max for a in lista):.0f} mmHg", estado])
        self._llenar(self.t_zonas, filas, colores)

        self.fig_zonas.clear()
        ax = self.fig_zonas.add_subplot()
        mat = matriz_pantalla(total / 60)
        cmap = LinearSegmentedColormap.from_list("riesgo", ["#FFF3E0", "#FF9800", "#E00000"])
        im = ax.imshow(mat, cmap=cmap, vmin=0)
        for (r, c), v in np.ndenumerate(mat):
            if not np.isnan(v):
                ax.text(c, r, f"{v:.0f}" if v >= 1 else "<1", ha="center", va="center", fontsize=7)
        for b in range(1, N_BLOQUES):
            ax.axhline(b * FILAS_BLOQUE - 0.5, color="#333333", lw=1.2)
        ax.set_xticks(range(N_COLS), [f"C{c}" for c in range(N_COLS)], fontsize=7)
        ax.set_yticks(range(N_FILAS_MAPA), [f"F{f}" for f in range(N_FILAS_MAPA)], fontsize=7)
        ax.set_title("Tiempo total por zona (min)", fontsize=10)
        self.fig_zonas.colorbar(im, ax=ax, location="bottom", fraction=0.05)
        self.lienzo_zonas.draw_idle()

    # ---------- situaciones de riesgo ----------
    def _tab_riesgo(self):
        filas, colores = [], {}
        for e in reversed(self.eventos):                   # la más reciente arriba
            if e["tipo"] not in ("prealarma", "alarma_inicio"):
                continue
            # detalle: "<zona> · máximo <p> mmHg · <tiempo>" (ver Region.texto)
            campos = ((e["detalle"] or "").split(" · ") + ["", "", ""])[:3]
            es_alarma = e["tipo"] == "alarma_inicio"
            duracion = "—"
            if es_alarma:
                a = self.alarmas[e["id"]]
                duracion = fmt_duracion(a.fin - a.ini)
                if a.cortada:
                    duracion += " (se cortó el monitoreo)"
                colores[(len(filas), 1)] = "#C00000"
            else:
                colores[(len(filas), 1)] = "#B8860B"
            filas.append([self._hora(e["ts"]), "Alarma" if es_alarma else "Prealarma", campos[0],
                          campos[1].replace("máximo ", ""), campos[2], duracion])
        if not filas:
            return self._aviso("No se registraron situaciones de riesgo.")
        pag = QWidget()
        lay = QVBoxLayout(pag)
        ayuda = QLabel("\"Hasta el alivio\" es el tiempo desde que sonó la alarma hasta que dejó de haber "
                       "zonas en alarma en la cama: sirve para evaluar la respuesta del personal.")
        ayuda.setObjectName("ayuda")
        ayuda.setWordWrap(True)
        lay.addWidget(ayuda)
        t = PantallaInformes._tabla(["Fecha y hora", "Tipo", "Zona", "Presión máxima",
                                     "Tiempo bajo presión", "Hasta el alivio"])
        t.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeToContents)
        t.horizontalHeader().setStretchLastSection(True)
        self._llenar(t, filas, colores)
        lay.addWidget(t, 1)
        return pag

    def _graficos(self):
        from matplotlib.colors import LinearSegmentedColormap
        from matplotlib.figure import Figure
        import matplotlib.dates as mdates

        u = self.fmt
        prom, maximos = self._por_sensor()
        cmap = LinearSegmentedColormap.from_list("sapc", COLORES_ESCALA)
        fig = Figure(figsize=(10, 5.5), layout="constrained")
        gs = fig.add_gridspec(1, 3, width_ratios=[1, 1, 2.6])
        for k, (titulo, vec) in enumerate([("Mapa promedio", prom), ("Mapa de máximos", maximos)]):
            ax = fig.add_subplot(gs[0, k])
            mat = matriz_pantalla(vec)
            im = ax.imshow(mat, cmap=cmap, vmin=0, vmax=u["escala"])
            ax.set_title(titulo, fontsize=10)
            ax.set_xticks([])
            ax.set_yticks([])
            for b in range(1, N_BLOQUES):                    # separación entre bloques
                ax.axhline(b * FILAS_BLOQUE - 0.5, color="#333333", lw=1.2)
            for (r, c), v in np.ndenumerate(mat):
                if not np.isnan(v):
                    ax.text(c, r, f"{v:.{1 if u['dec'] else 0}f}", ha="center", va="center", fontsize=6.5)
        fig.colorbar(im, ax=fig.axes[:2], fraction=0.05, label=self.unidad, location="bottom")

        ax = fig.add_subplot(gs[0, 2])
        fechas = [datetime.fromtimestamp(t) for t in self.ts]
        ax.plot(fechas, np.nanmean(self.m, axis=1), label="Media", color="#1F4FFF", lw=1.2)
        ax.plot(fechas, np.nanmax(self.m, axis=1), label="Máxima", color="#E00000", lw=1.0)
        ax.axhline(u["umbral"], color="#888888", ls="--", lw=0.8, label="Umbral de riesgo")
        ax.set_ylim(0, u["eje"])
        ax.set_ylabel(u["nombre"])
        ax.set_title("Evolución de la presión", fontsize=10)
        ax.xaxis.set_major_formatter(mdates.DateFormatter("%d/%m %H:%M"))
        ax.tick_params(axis="x", labelrotation=30, labelsize=8)
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8, loc="upper right")
        return _lienzo(fig)

    def _exportar_csv(self):
        sugerido = os.path.join(os.path.expanduser("~"),
                                f"informe_{self.pac['cama']}_{self.pac['apellido']}.csv")
        ruta, _ = QFileDialog.getSaveFileName(self, "Exportar mediciones", sugerido, "CSV (*.csv)")
        if not ruta:
            return
        with open(ruta, "w", newline="", encoding="utf-8-sig") as f:
            w = csv.writer(f, delimiter=";")
            w.writerow(["fecha_hora"] + [nombre_sensor(i).replace(" ", "") + f" [{self.unidad}]" for i in range(N_SENSORES)])
            for t, fila in zip(self.ts, self.m):
                w.writerow([datetime.fromtimestamp(t).strftime("%Y-%m-%d %H:%M:%S")] +
                           ["" if np.isnan(v) else
                            f"{v:.{3 if self.unidad == 'V' else 0}f}".replace(".", ",") for v in fila])
        QMessageBox.information(self, "Exportar", f"Mediciones guardadas en:\n{ruta}")


# ======================================================================
# 11. PANTALLAS
# ======================================================================
def boton(texto: str) -> QPushButton:
    b = QPushButton(texto)
    b.setMinimumHeight(40)
    b.setMinimumWidth(190)
    return b


class PantallaPrincipal(QWidget):
    def __init__(self, ventana):
        super().__init__()
        self.v = ventana
        izq = QVBoxLayout()
        titulo = QLabel("SAPC")
        titulo.setObjectName("titulo")
        izq.addWidget(titulo)
        izq.addWidget(QLabel("Sistema de monitoreo de presión\nen camas"))
        self.resumen = QLabel()
        self.resumen.setObjectName("resumen")
        self.resumen.setTextFormat(Qt.RichText)
        izq.addSpacing(12)
        izq.addWidget(self.resumen)
        izq.addStretch()
        b_inf = boton("Informes")
        b_inf.clicked.connect(self.v.ir_informes)
        b_conf = boton("Configurar Plano")
        b_conf.clicked.connect(self.v.ir_config_plano)
        izq.addWidget(b_inf)
        izq.addSpacing(10)
        izq.addWidget(b_conf)
        izq.addSpacing(30)
        self.plano = VistaPlano(editable=False)
        self.plano.cama_clic.connect(self.v.ir_cama)
        lay = QHBoxLayout(self)
        lay.addLayout(izq)
        lay.addSpacing(20)
        lay.addWidget(self.plano, 1)

    def recargar(self):
        self.plano.cargar(self.v.bd.paredes(), self.v.bd.camas())
        self.refrescar()

    def refrescar(self):
        v = self.v
        conectadas = alarmas = prealarmas = sin_vigilar = 0
        for nombre, item in self.plano.camas.items():
            est = v.estado(nombre)
            pac = v.pacientes.get(nombre)
            texto_pac = f"{pac['nombre']} {pac['apellido']}" if pac else None
            patologia = pac["patologia"] if pac else None
            item.set_estado(texto_pac, patologia, est.conectada(), est.alarma, est.prealarma,
                            v.parpadeo)
            conectadas += est.conectada()
            alarmas += est.alarma
            prealarmas += est.prealarma and not est.alarma
            sin_vigilar += pac is not None and not est.vigilada()
        total = len(self.plano.camas)
        color_pre = "#E65100" if prealarmas else "#2E7D32"
        color_vig = "#C00000" if sin_vigilar else "#2E7D32"
        color_al = "#C00000" if alarmas else "#2E7D32"
        self.resumen.setText(
            f"<table cellspacing='3'>"
            f"<tr><td>Camas:</td><td><b>{total}</b></td></tr>"
            f"<tr><td>Ocupadas:</td><td><b>{len(v.pacientes)}</b></td></tr>"
            f"<tr><td>Placas conectadas:</td><td><b>{conectadas}</b></td></tr>"
            f"<tr><td>Alarmas:</td><td><b style='color:{color_al}'>{alarmas}</b></td></tr>"
            f"<tr><td>Prealarmas:</td><td><b style='color:{color_pre}'>{prealarmas}</b></td></tr>"
            f"<tr><td>Pacientes sin vigilar:</td><td><b style='color:{color_vig}'>{sin_vigilar}</b></td></tr>"
            f"</table><br><small>Hacé clic en una cama para abrirla.<br>"
            f"● verde = placa enviando datos</small>")


class PantallaConfigPlano(QWidget):
    TEXTOS_MODO = {
        None: "Arrastrá las camas para moverlas. Clic derecho sobre una cama: girar su ícono 90°.",
        VistaPlano.MODO_PARED: "Hacé clic y arrastrá para dibujar una pared (horizontal, vertical o "
                               "diagonal). Mantené Shift para un ángulo libre.",
        VistaPlano.MODO_BORRAR_PARED: "Hacé clic sobre una pared para borrarla.",
        VistaPlano.MODO_AGREGAR_CAMA: "Hacé clic en el plano donde va la cama.",
        VistaPlano.MODO_ELIMINAR_CAMA: "Hacé clic sobre una cama para eliminarla.",
    }

    def __init__(self, ventana):
        super().__init__()
        self.v = ventana
        self.plano = VistaPlano(editable=True)
        self.plano.pedir_nombre_cama = self._pedir_nombre
        self.plano.puede_eliminar_cama = self._puede_eliminar
        izq = QVBoxLayout()
        self.botones_modo = {}
        for texto, modo in [("Dibujar Paredes", VistaPlano.MODO_PARED),
                            ("Borrar Paredes", VistaPlano.MODO_BORRAR_PARED),
                            ("Agregar Cama", VistaPlano.MODO_AGREGAR_CAMA),
                            ("Eliminar Cama", VistaPlano.MODO_ELIMINAR_CAMA)]:
            b = boton(texto)
            b.setCheckable(True)
            b.clicked.connect(lambda marcado, m=modo: self._elegir_modo(m if marcado else None))
            self.botones_modo[modo] = b
            izq.addWidget(b)
            izq.addSpacing(8)
        b_guardar = boton("Guardar Cambios")
        b_guardar.setObjectName("primario")
        b_guardar.clicked.connect(self.guardar)
        b_volver = boton("Volver")
        b_volver.clicked.connect(self.volver)
        izq.addWidget(b_guardar)
        izq.addSpacing(8)
        izq.addWidget(b_volver)
        izq.addSpacing(16)
        self.ayuda = QLabel()
        self.ayuda.setWordWrap(True)
        self.ayuda.setMaximumWidth(200)
        self.ayuda.setObjectName("ayuda")
        izq.addWidget(self.ayuda)
        izq.addStretch()
        lay = QHBoxLayout(self)
        lay.addLayout(izq)
        lay.addSpacing(20)
        lay.addWidget(self.plano, 1)

    def recargar(self):
        self.plano.cargar(self.v.bd.paredes(), self.v.bd.camas())
        for nombre, item in self.plano.camas.items():
            pac = self.v.pacientes.get(nombre)
            if pac:
                item.set_estado(f"{pac['nombre']} {pac['apellido']}", pac["patologia"],
                                False, False, False)
        self._elegir_modo(None)

    def _elegir_modo(self, modo):
        for m, b in self.botones_modo.items():
            b.setChecked(m == modo)
        self.plano.set_modo(modo)
        self.ayuda.setText(self.TEXTOS_MODO[modo])

    def _pedir_nombre(self):
        nombre = ""
        while True:
            texto, ok = QInputDialog.getText(self, "Agregar Cama", "Nombre (ejemplo: cama01):",
                                             QLineEdit.Normal, nombre)
            if not ok:
                return None
            nombre = normalizar_nombre_cama(texto)
            if not RE_NOMBRE_CAMA.match(nombre):
                QMessageBox.warning(self, "Nombre inválido",
                                    "El nombre de la cama es el tópico MQTT: usá solo letras, "
                                    "números, '-' o '_', sin espacios (máx. 32). Ej.: cama01")
            elif nombre in self.plano.camas:
                QMessageBox.warning(self, "Nombre repetido", f"Ya existe una cama '{nombre}'.")
            else:
                return nombre

    def _puede_eliminar(self, nombre):
        if nombre in self.v.pacientes:
            QMessageBox.warning(self, "Cama ocupada",
                                f"La cama '{nombre}' tiene un paciente internado.\n"
                                "Dale el alta antes de eliminarla.")
            return False
        return True

    def guardar(self):
        paredes, camas = self.plano.exportar()
        self.v.bd.guardar_plano(paredes, camas)
        self.plano.modificado = False
        self.v.plano_actualizado()
        self.v.statusBar().showMessage("Plano guardado", 4000)

    def volver(self):
        if self.plano.modificado:
            r = QMessageBox.question(self, "Cambios sin guardar", "¿Guardar los cambios del plano?",
                                     QMessageBox.Save | QMessageBox.Discard | QMessageBox.Cancel)
            if r == QMessageBox.Cancel:
                return
            if r == QMessageBox.Save:
                self.guardar()
        self.v.ir_principal()


class PantallaCama(QWidget):
    TEXTO_TARAR = "Tarar\n(sin paciente)"

    def __init__(self, ventana):
        super().__init__()
        self.v = ventana
        self.cama = None
        izq = QVBoxLayout()
        self.titulo = QLabel()
        self.titulo.setObjectName("titulo")
        izq.addWidget(self.titulo)
        izq.addSpacing(10)

        self.paginas = QStackedWidget()
        # sin paciente
        p_sin = QWidget()
        l_sin = QVBoxLayout(p_sin)
        l_sin.setContentsMargins(0, 0, 0, 0)
        b_ingresar = boton("Ingresar Paciente")
        b_ingresar.setObjectName("primario")
        b_ingresar.clicked.connect(self.ingresar_paciente)
        l_sin.addWidget(QLabel("Cama libre."))
        l_sin.addWidget(b_ingresar)
        l_sin.addStretch()
        # con paciente
        p_con = QWidget()
        l_con = QVBoxLayout(p_con)
        l_con.setContentsMargins(0, 0, 0, 0)
        grupo = QGroupBox("Información del paciente")
        self.info = QLabel()
        self.info.setTextFormat(Qt.RichText)
        self.info.setWordWrap(True)
        QVBoxLayout(grupo).addWidget(self.info)
        l_con.addWidget(grupo)
        self.riesgo = QLabel()
        self.riesgo.setTextFormat(Qt.RichText)
        self.riesgo.setWordWrap(True)
        l_con.addWidget(self.riesgo)
        b_inf = boton("Informes")
        b_inf.clicked.connect(self.ver_informe)
        b_alta = boton("Dar de Alta al Paciente")
        b_alta.clicked.connect(self.dar_alta)
        l_con.addSpacing(8)
        l_con.addWidget(b_inf)
        l_con.addSpacing(6)
        l_con.addWidget(b_alta)
        l_con.addStretch()
        self.paginas.addWidget(p_sin)
        self.paginas.addWidget(p_con)
        izq.addWidget(self.paginas, 1)
        # calibración: con o sin paciente registrado (siempre con la cama vacía)
        self.b_tarar = boton(self.TEXTO_TARAR)
        self.b_tarar.clicked.connect(self.tarar)
        self.b_cal = boton("Calibrar")
        self.b_cal.clicked.connect(self.calibrar)
        calib = QHBoxLayout()
        for b in (self.b_tarar, self.b_cal):
            b.setMinimumWidth(0)
            b.setMinimumHeight(52)
            calib.addWidget(b, 1)
        izq.addLayout(calib)
        izq.addSpacing(6)
        b_volver = boton("Volver")
        b_volver.clicked.connect(self.v.ir_principal)
        izq.addWidget(b_volver)

        der = QVBoxLayout()
        self.posicion = QLabel()
        self.posicion.setTextFormat(Qt.RichText)
        der.addWidget(self.posicion)
        self.mapa = MapaPresion()
        marco = QFrame()
        marco.setFrameShape(QFrame.StyledPanel)
        QVBoxLayout(marco).addWidget(self.mapa)
        self.mapa_alg = MapaAlgoritmo()
        marco_alg = QFrame()
        marco_alg.setFrameShape(QFrame.StyledPanel)
        l_alg = QVBoxLayout(marco_alg)
        self.resumen_alg = QLabel()
        self.resumen_alg.setTextFormat(Qt.RichText)
        l_alg.addWidget(self.resumen_alg)
        l_alg.addWidget(self.mapa_alg, 1)
        self.vistas = QTabWidget()
        self.vistas.addTab(marco, "Peso (g)")
        self.vistas.addTab(marco_alg, "Algoritmo de riesgo (mmHg)")
        der.addWidget(self.vistas, 1)
        self.barra_tiempo = BarraTiempo()
        der.addWidget(self.barra_tiempo)
        self.estado_placa = QLabel()
        der.addWidget(self.estado_placa)

        lay = QHBoxLayout(self)
        contenedor = QWidget()
        contenedor.setLayout(izq)
        contenedor.setFixedWidth(300)
        lay.addWidget(contenedor)
        lay.addSpacing(16)
        lay.addLayout(der, 1)

    def mostrar(self, cama: str):
        self.cama = cama
        self.titulo.setText(cama.capitalize())
        self.actualizar_paciente()
        self.refrescar()

    def actualizar_paciente(self):
        pac = self.v.pacientes.get(self.cama)
        self.paginas.setCurrentIndex(1 if pac else 0)
        if pac:
            self.info.setText(
                f"<b>{pac['apellido']}, {pac['nombre']}</b><br>"
                f"Edad: {pac['edad']} años<br>Sexo: {pac['sexo']}<br>"
                f"Patología: {pac['patologia'] or '—'}<br>"
                f"Ingreso: {fmt_fecha_iso(pac['fecha_ingreso'])}<br>"
                f"<small>Monitoreado desde {fmt_fecha(pac['ts_ingreso'])}</small>")

    def refrescar(self):
        if self.cama is None:
            return
        est = self.v.estado(self.cama)
        pac = self.v.pacientes.get(self.cama)
        if est.valores is None:
            self.mapa.mostrar(None, texto_estado="MAPA DE PRESIÓN VACÍO\n\nEsperando datos de la placa "
                                                 f"'{self.cama}'")
        elif not est.conectada():
            self.mapa.mostrar(est.valores, est.t_presion if pac else None, vencido=True,
                              texto_estado=f"SIN DATOS hace {time.time() - est.t_ultimo:.0f} s")
        else:
            self.mapa.mostrar(est.valores, est.t_presion if pac else None)
        self._refrescar_algoritmo(est, pac)
        self._refrescar_posicion(est)
        self.barra_tiempo.mostrar(est.tiempo_riesgo() if pac else None, est.alarma)

        if est.tarando:
            self.estado_placa.setText("<b style='color:#B8860B'>Tarando... no apoyar peso sobre la cama</b>")
        elif est.conectada():
            self.estado_placa.setText(f"<span style='color:#2E7D32'>● Placa conectada</span> · "
                                      f"{est.n_tramas} tramas recibidas")
        else:
            self.estado_placa.setText("<span style='color:#888'>● Placa sin datos</span>")
        self.b_tarar.setEnabled(not est.tarando)
        self.b_tarar.setText("Tarando..." if est.tarando else self.TEXTO_TARAR)
        self.b_cal.setEnabled(not est.tarando)

        if pac:
            sin_cal = int(np.isnan(est.valores).sum()) if est.valores is not None else 0
            aviso = (f"<div><b style='color:#C00000'>{sin_cal} sensores sin calibrar: no se vigilan."
                     f"</b></div>" if sin_cal else "")
            if not est.vigilada():
                aviso = ("<div style='background:#FFC9C9'><b style='color:#C00000'>SIN VIGILANCIA:</b> "
                         "la placa no manda el resultado del algoritmo.</div>") + aviso
            partes = []
            for r in est.regiones:
                if r.alarma:
                    partes.append(f"<div style='background:#FFC9C9'><b style='color:#C00000'>¡ALARMA!</b> "
                                  f"{r.texto()}.<br>Cambiar de posición al paciente.</div>")
                elif r.prealarma:
                    partes.append(f"<div style='background:#FFD9A0'><b style='color:#E65100'>Prealarma:</b> "
                                  f"{r.texto()}</div>")
            if not partes:
                partes.append(f"Mayor tiempo bajo presión: <b>{fmt_duracion(float(est.t_presion.max()))}</b>")
            self.riesgo.setText(
                aviso + "".join(partes) +
                f"<p><small>Prealarma a los {fmt_duracion(FRACCION_PREALARMA * T_ALARMA_MIN * 60)} y alarma a "
                f"los {fmt_duracion(T_ALARMA_MIN * 60)} desde {P_CC_MMHG:g} mmHg. Se reinicia con "
                f"{fmt_duracion(T_ALIVIO_MIN * 60)} seguidos bajo {P_ALIVIO_MMHG:g} mmHg.</small></p>")

    def _refrescar_posicion(self, est):
        """Posición que detecta la placa y los tres chequeos de su última lectura."""
        detalle = ""
        if est.posicion is None or time.time() - est.t_posicion > T_SIN_ALGORITMO:
            texto, color = "SIN DATOS", "#999999"
        else:
            informada, lectura, *chequeos = est.posicion
            texto, color = POSICIONES[informada]
            if lectura != informada:
                detalle = f" · última lectura: {POSICIONES[lectura][0].lower()} (sin confirmar)"
            if lectura in ("boca_arriba", "de_lado"):
                detalle += " · " + " · ".join(
                    f"{nombre} {'sí' if c == '1' else 'no'}" for nombre, c in
                    zip(("dos picos:", "más ancha que alta:", "peso parejo:"), chequeos))
        self.posicion.setText(f"Posición: <b style='color:{color}; font-size:17px'>{texto}</b>"
                              f"<small style='color:#666'>{detalle}</small>")

    def _refrescar_algoritmo(self, est, pac):
        """Pestaña con el resultado del algoritmo que corre en la placa."""
        if est.presion is None:
            self.resumen_alg.clear()
            self.mapa_alg.mostrar_resultado(
                None, None, "SIN RESULTADO DEL ALGORITMO\n\n" + (
                    "La placa manda el primero a los 10 s" if est.conectada()
                    else f"Esperando datos de la placa '{self.cama}'"))
            return
        hace = time.time() - est.t_algoritmo
        vencido = hace > T_SIN_ALGORITMO
        self.mapa_alg.mostrar_resultado(est.presion, est.nivel, vencido=vencido,
                                        t_presion=est.t_presion if pac else None,
                                        texto_estado=f"SIN RESULTADO hace {hace:.0f} s")
        if vencido or np.isnan(est.presion).all():
            self.resumen_alg.clear()
            return
        n_riesgo = int((est.nivel >= 2).sum())
        i = int(np.nanargmax(est.presion))
        color = "#C00000" if n_riesgo else "#2E7D32"
        self.resumen_alg.setText(
            f"<b style='color:{color}'>{n_riesgo} sensores sobre el cierre capilar "
            f"({P_CC_MMHG:g} mmHg)</b> · máximo {est.presion[i]:.0f} mmHg en "
            f"{nombre_sensor(i)} · actualizado hace {hace:.0f} s")

    def ingresar_paciente(self):
        dlg = DialogoPaciente(self.cama, self)
        if dlg.exec_() == QDialog.Accepted:
            self.v.bd.ingresar_paciente(self.cama, dlg.datos())
            self.v.pacientes_actualizados()
            self.v.estado(self.cama).reiniciar_riesgo()
            self.actualizar_paciente()
            self.refrescar()

    def dar_alta(self):
        pac = self.v.pacientes.get(self.cama)
        if not pac:
            return
        r = QMessageBox.question(self, "Dar de alta",
                                 f"¿Dar de alta a {pac['nombre']} {pac['apellido']}?\n"
                                 "Sus datos e informes quedan guardados.")
        if r != QMessageBox.Yes:
            return
        est = self.v.estado(self.cama)
        if est.alarma:
            self.v.bd.registrar_evento(pac["id"], self.cama, "alarma_fin", "alta")
        self.v.bd.dar_alta(pac["id"], self.cama)
        est.reiniciar_riesgo()
        self.v.pacientes_actualizados()
        self.actualizar_paciente()
        self.refrescar()

    def ver_informe(self):
        pac = self.v.pacientes.get(self.cama)
        if pac:
            DialogoInforme(self.v.bd, pac["id"], self).exec_()

    def tarar(self):
        est = self.v.estado(self.cama)
        if not self.v.mqtt.conectado():
            QMessageBox.warning(self, "Tarar", "No hay conexión con el broker MQTT.")
            return
        if not est.conectada():
            r = QMessageBox.question(self, "Tarar", f"La placa '{self.cama}' no está enviando datos.\n"
                                                    "¿Enviar la orden de tara igual?")
            if r != QMessageBox.Yes:
                return
        caja = QMessageBox(QMessageBox.Information, "Tarar sensores",
                           "Asegúrese que el paciente no esté acostado, debe estar únicamente la "
                           "sábana sobre la cual se acuesta el paciente.",
                           QMessageBox.Ok | QMessageBox.Cancel, self)
        caja.button(QMessageBox.Ok).setText("Aceptar")
        caja.button(QMessageBox.Cancel).setText("Cancelar")
        if caja.exec_() != QMessageBox.Ok:
            return
        if self.v.mqtt.pedir_tara(self.cama):
            est.tarando, est.t_tara = True, time.time()
            pac = self.v.pacientes.get(self.cama)
            self.v.bd.registrar_evento(pac["id"] if pac else None, self.cama, "tara")
            self.refrescar()


    def calibrar(self):
        est = self.v.estado(self.cama)
        if not self.v.mqtt.conectado():
            QMessageBox.warning(self, "Calibrar", "No hay conexión con el broker MQTT.")
            return
        if not est.conectada():
            QMessageBox.warning(self, "Calibrar", f"La placa '{self.cama}' no está enviando datos.")
            return
        caja = QMessageBox(QMessageBox.Information, "Calibrar sensores",
                           "Asegúrese que el paciente no esté acostado y que los sensores ya estén "
                           "tarados.\n\nSobre cada sensor se van a colocar, de a uno por vez, pesos "
                           "de {} g, {} g y {} g.".format(*PESOS_CAL_G),
                           QMessageBox.Ok | QMessageBox.Cancel, self)
        caja.button(QMessageBox.Ok).setText("Aceptar")
        caja.button(QMessageBox.Cancel).setText("Cancelar")
        if caja.exec_() != QMessageBox.Ok:
            return
        est.calibrando = True
        try:
            DialogoCalibracion(self.v, self.cama).exec_()
        finally:
            est.calibrando = False
        self.refrescar()


class PantallaInformes(QWidget):
    def __init__(self, ventana):
        super().__init__()
        self.v = ventana
        lay = QVBoxLayout(self)
        titulo = QLabel("Informes")
        titulo.setObjectName("titulo")
        lay.addWidget(titulo)
        tabs = QTabWidget()
        self.t_camas = self._tabla(["Cama", "Placa", "Última trama", "Paciente", "Ingreso", "Alarma"])
        self.t_pac = self._tabla(["Apellido y nombre", "Cama", "Edad", "Patología", "Ingreso",
                                  "Alta", "Mediciones"])
        self.t_pac.cellDoubleClicked.connect(lambda fila, _c: self.ver_informe(fila))
        tabs.addTab(self.t_camas, "Estado de las camas")
        cont = QWidget()
        lp = QVBoxLayout(cont)
        lp.addWidget(self.t_pac)
        b_ver = boton("Ver informe del paciente")
        b_ver.clicked.connect(lambda: self.ver_informe(self.t_pac.currentRow()))
        fila = QHBoxLayout()
        fila.addStretch()
        fila.addWidget(b_ver)
        lp.addLayout(fila)
        tabs.addTab(cont, "Pacientes (historial)")
        lay.addWidget(tabs, 1)
        b_volver = boton("Volver")
        b_volver.clicked.connect(self.v.ir_principal)
        fila2 = QHBoxLayout()
        fila2.addWidget(b_volver)
        fila2.addStretch()
        lay.addLayout(fila2)
        self.ids = []

    @staticmethod
    def _tabla(columnas):
        t = QTableWidget(0, len(columnas))
        t.setHorizontalHeaderLabels(columnas)
        t.setEditTriggers(QAbstractItemView.NoEditTriggers)
        t.setSelectionBehavior(QAbstractItemView.SelectRows)
        t.setSelectionMode(QAbstractItemView.SingleSelection)
        t.verticalHeader().setVisible(False)
        t.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        return t

    def recargar(self):
        camas = [c[0] for c in self.v.bd.camas()]
        self.t_camas.setRowCount(len(camas))
        for i, nombre in enumerate(camas):
            est = self.v.estado(nombre)
            pac = self.v.pacientes.get(nombre)
            celdas = [nombre, "Conectada" if est.conectada() else "Sin datos",
                      fmt_fecha(est.t_ultimo),
                      f"{pac['apellido']}, {pac['nombre']}" if pac else "Sin paciente",
                      fmt_fecha_iso(pac["fecha_ingreso"]) if pac else "—",
                      "SÍ" if est.alarma else "No"]
            for j, txt in enumerate(celdas):
                it = QTableWidgetItem(txt)
                if j == 5 and est.alarma:
                    it.setForeground(QColor("#C00000"))
                self.t_camas.setItem(i, j, it)

        pacientes = self.v.bd.todos_los_pacientes()
        conteo = dict(self.v.bd.con.execute(
            "SELECT paciente_id, COUNT(*) FROM mediciones GROUP BY paciente_id").fetchall())
        self.ids = [p["id"] for p in pacientes]
        self.t_pac.setRowCount(len(pacientes))
        for i, p in enumerate(pacientes):
            celdas = [f"{p['apellido']}, {p['nombre']}", p["cama"], str(p["edad"]),
                      p["patologia"] or "—", fmt_fecha_iso(p["fecha_ingreso"]),
                      fmt_fecha(p["ts_alta"]) if p["ts_alta"] else "Internado",
                      str(conteo.get(p["id"], 0))]
            for j, txt in enumerate(celdas):
                self.t_pac.setItem(i, j, QTableWidgetItem(txt))

    def ver_informe(self, fila: int):
        if 0 <= fila < len(self.ids):
            DialogoInforme(self.v.bd, self.ids[fila], self).exec_()
        else:
            QMessageBox.information(self, "Informes", "Elegí un paciente de la lista.")


# ======================================================================
# 12. VENTANA PRINCIPAL
# ======================================================================
ESTILO = """
QWidget { font-size: 10pt; }
QLabel#titulo { font-size: 20pt; font-weight: bold; color: #1A237E; }
QLabel#ayuda { color: #555; font-size: 9pt; }
QPushButton { background: white; border: 1px solid #555; border-radius: 8px; padding: 6px 14px; }
QPushButton:hover { background: #E8F0FE; }
QPushButton:checked { background: #1565C0; color: white; border-color: #0D47A1; }
QPushButton:disabled { color: #999; border-color: #BBB; }
QPushButton#primario { background: #1565C0; color: white; border-color: #0D47A1; }
QPushButton#primario:hover { background: #1976D2; }
QGroupBox { font-weight: bold; border: 1px solid #BBB; border-radius: 6px; margin-top: 10px; padding: 8px; }
QGroupBox::title { subcontrol-origin: margin; left: 8px; padding: 0 4px; }
"""


class VentanaPrincipal(QMainWindow):
    def __init__(self, bd: BaseDatos, cliente: ClienteMQTT, msj_broker: str):
        super().__init__()
        self.bd = bd
        self.mqtt = cliente
        self.estados = {}
        self.pacientes = bd.pacientes_activos()
        self.nombres_camas = set()
        self.desconocidas = set()
        self.parpadeo = False

        self.setWindowTitle(APP_NOMBRE)
        self.resize(1200, 760)
        self.pilas = QStackedWidget()
        self.p_principal = PantallaPrincipal(self)
        self.p_config = PantallaConfigPlano(self)
        self.p_cama = PantallaCama(self)
        self.p_informes = PantallaInformes(self)
        for p in (self.p_principal, self.p_config, self.p_cama, self.p_informes):
            self.pilas.addWidget(p)
        self.setCentralWidget(self.pilas)

        self.lbl_broker = QLabel()
        self.lbl_ip = QLabel()
        self.statusBar().addPermanentWidget(self.lbl_ip)
        self.statusBar().addPermanentWidget(self.lbl_broker)
        self.statusBar().showMessage(msj_broker, 10000)
        self._mostrar_conexion(False)

        cliente.datos.connect(self.on_datos)
        cliente.algoritmo.connect(self.on_algoritmo)
        cliente.posicion.connect(self.on_posicion)
        cliente.tara_terminada.connect(self.on_tara_terminada)
        cliente.conexion.connect(self._mostrar_conexion)
        cliente.aviso.connect(lambda t: self.statusBar().showMessage(t, 5000))

        self.plano_actualizado()
        self.ir_principal()

        self.timer = QTimer(self)
        self.timer.timeout.connect(self._tic)
        self.timer.start(500)

    # ---------- navegación ----------
    def ir_principal(self):
        self.p_principal.recargar()
        self.pilas.setCurrentWidget(self.p_principal)

    def ir_config_plano(self):
        self.p_config.recargar()
        self.pilas.setCurrentWidget(self.p_config)

    def ir_cama(self, nombre: str):
        self.p_cama.mostrar(nombre)
        self.pilas.setCurrentWidget(self.p_cama)

    def ir_informes(self):
        self.p_informes.recargar()
        self.pilas.setCurrentWidget(self.p_informes)

    # ---------- datos ----------
    def estado(self, cama: str) -> EstadoCama:
        if cama not in self.estados:
            self.estados[cama] = EstadoCama()
        return self.estados[cama]

    def plano_actualizado(self):
        self.nombres_camas = {c[0] for c in self.bd.camas()}
        self.desconocidas -= self.nombres_camas

    def pacientes_actualizados(self):
        self.pacientes = self.bd.pacientes_activos()
        self.p_principal.refrescar()

    def _mostrar_conexion(self, ok: bool):
        self.lbl_broker.setText("  Broker MQTT: <b style='color:#2E7D32'>conectado</b>  " if ok else
                                "  Broker MQTT: <b style='color:#C00000'>desconectado</b>  ")
        self.lbl_ip.setText(f"IP de esta PC: <b>{ip_local()}</b> · puerto {self.mqtt.puerto}")
        self.lbl_ip.setToolTip("Dirección del broker que hay que cargar en el portal de "
                               "configuración de la placa (red SAPC-Config-XXXX)")

    def on_datos(self, cama: str, valores):
        if cama not in self.nombres_camas:
            if cama not in self.desconocidas:
                self.desconocidas.add(cama)
                self.statusBar().showMessage(
                    f"Llegan datos de '{cama}', que no está en el plano: agregá una cama con ese "
                    f"nombre en \"Configurar Plano\".", 15000)
            return
        ahora = time.time()
        est = self.estado(cama)
        est.valores, est.t_ultimo = valores, ahora
        est.n_tramas += 1

        # durante la calibración lo que se mide son los pesos de referencia, no el paciente
        pac = None if est.calibrando else self.pacientes.get(cama)
        if pac is not None:
            if ahora - est.t_guardado >= INTERVALO_GUARDADO_S - T_ENVIO_S / 2 and not est.tarando \
                    and not np.isnan(valores).all():
                self.bd.guardar_medicion(pac["id"], ahora, valores)
                est.t_guardado = ahora
        if self.pilas.currentWidget() is self.p_cama and self.p_cama.cama == cama:
            self.p_cama.refrescar()

    def on_algoritmo(self, cama: str, tipo: str, vector):
        """La placa manda la presión y enseguida el nivel: se muestran cuando están los dos."""
        if cama not in self.nombres_camas:
            return
        est = self.estado(cama)
        if tipo == SUFIJO_PRESION:
            est.presion_nueva = vector
            return
        if est.presion_nueva is None:
            return
        ahora = time.time()
        anterior, dt = est.presion, (ahora - est.t_algoritmo if est.t_algoritmo else 0.0)
        est.presion, est.nivel, est.t_algoritmo = est.presion_nueva, vector, ahora
        est.presion_nueva = None
        # durante la calibración lo que se mide son los pesos de referencia, no el paciente
        pac = None if est.calibrando else self.pacientes.get(cama)
        if pac is None:
            est.con_paciente = False
        else:
            self._vigilar(cama, est, pac, anterior, dt)
        if self.pilas.currentWidget() is self.p_cama and self.p_cama.cama == cama:
            self.p_cama.refrescar()

    def on_posicion(self, cama: str, campos):
        if cama not in self.nombres_camas:
            return
        est = self.estado(cama)
        est.posicion, est.t_posicion = campos, time.time()
        informada = campos[0]
        pac = None if est.calibrando else self.pacientes.get(cama)
        if pac is not None and informada not in ("indefinida", est.posicion_registrada):
            self.bd.registrar_evento(pac["id"], cama, "posicion", informada)
            est.posicion_registrada = informada
        if self.pilas.currentWidget() is self.p_cama and self.p_cama.cama == cama:
            self.p_cama.refrescar()

    def _vigilar(self, cama: str, est: EstadoCama, pac, anterior, dt: float):
        """E6 a E8: tiempos, alarmas y cambios de posición con el resultado que acaba de llegar."""
        seguido = dt <= T_SIN_ALGORITMO          # sin cortes desde el resultado anterior
        if est.con_paciente and seguido:
            dif = np.abs(est.presion - anterior)
            if not np.isnan(dif).all() and np.nanmean(dif) >= CAMBIO_POSICION_MMHG:
                self.bd.registrar_evento(pac["id"], cama, "cambio_posicion",
                                         f"cambio medio {np.nanmean(dif):.0f} mmHg")
        est.con_paciente = True

        estaba = est.alarma
        # si se cortó la comunicación, del corte solo se cuentan T_SIN_ALGORITMO segundos
        alarmas, prealarmas = est.actualizar_riesgo(min(dt, T_SIN_ALGORITMO))
        for r in prealarmas:
            self.bd.registrar_evento(pac["id"], cama, "prealarma", r.texto())
            self.statusBar().showMessage(f"Prealarma en {cama}: {r.donde()}", 30000)
        for r in alarmas:
            self.bd.registrar_evento(pac["id"], cama, "alarma_inicio", r.texto())
            self.statusBar().showMessage(f"ALARMA en {cama}: {r.donde()}", 30000)
        if estaba and not est.alarma:
            self.bd.registrar_evento(pac["id"], cama, "alarma_fin")
        if alarmas or prealarmas:
            QApplication.beep()

    def on_tara_terminada(self, cama: str):
        est = self.estado(cama)
        if est.tarando:
            est.tarando = False
            self.statusBar().showMessage(f"Tara de '{cama}' terminada", 6000)
            if self.pilas.currentWidget() is self.p_cama and self.p_cama.cama == cama:
                self.p_cama.refrescar()
                QMessageBox.information(self, "Tarar", f"La placa '{cama}' terminó de tarar.")

    def _tic(self):
        self.parpadeo = not self.parpadeo
        ahora = time.time()
        for cama, est in self.estados.items():
            if est.tarando and ahora - est.t_tara > T_TARA_MAX:
                est.tarando = False
                self.statusBar().showMessage(f"La placa '{cama}' no confirmó la tara", 10000)
        actual = self.pilas.currentWidget()
        if actual is self.p_principal:
            self.p_principal.refrescar()
        elif actual is self.p_cama:
            self.p_cama.refrescar()


# ======================================================================
# 13. PROGRAMA PRINCIPAL
# ======================================================================
def main():
    host, puerto = BROKER_HOST, BROKER_PORT
    if "--broker" in sys.argv:
        i = sys.argv.index("--broker")
        if i + 1 < len(sys.argv):
            h, _, p = sys.argv[i + 1].partition(":")
            host, puerto = h, int(p or BROKER_PORT)

    QApplication.setAttribute(Qt.AA_EnableHighDpiScaling, True)
    app = QApplication(sys.argv)
    app.setApplicationName(APP_NOMBRE)
    app.setStyle("Fusion")
    app.setStyleSheet(ESTILO)

    os.makedirs(CARPETA_DATOS, exist_ok=True)
    bd = BaseDatos(RUTA_BD)
    proc_broker, msj_broker = preparar_broker(host, puerto)

    cliente = ClienteMQTT(host, puerto)
    ventana = VentanaPrincipal(bd, cliente, msj_broker)
    cliente.iniciar()
    ventana.show()
    try:
        codigo = app.exec_()
    finally:
        cliente.detener()
        if proc_broker is not None:
            proc_broker.terminate()
        bd.con.close()
    sys.exit(codigo)


if __name__ == "__main__":
    main()
