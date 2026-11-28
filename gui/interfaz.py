import tkinter as tk
from tkinter import ttk, messagebox
import serial
import serial.tools.list_ports
import threading
import queue
import time
from collections import deque

from matplotlib.figure import Figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg

# =====================================================================
# CONFIGURACIÓN (ajustada al sketch "PID RPM (L298N canal B)")
# =====================================================================
CONFIG = {
    "titulo_ventana": "Control de Velocidad PID - Motor DC",
    "baudrate": 115200,           # Serial.begin(115200) en Arduino

    # Rango del eje Y (RPM). Si "autoescala" es True, el máximo se ajusta solo.
    "rpm_min": 0,
    "rpm_max": 300,
    "autoescala": True,

    "max_muestras_grafica": 200,  # con Ts = 10 ms -> ~5 s visibles
    "refresco_ui_ms": 50,         # cada cuánto se redibuja la gráfica
}
# =====================================================================


def parsear_telemetria(linea):
    """Convierte 'SP:400.00,RPM:395.12,PWM:120' en (sp, rpm, pwm). Si no es telemetría, None."""
    if not linea.startswith("SP:"):
        return None
    try:
        campos = dict(parte.split(":", 1) for parte in linea.split(","))
        return float(campos["SP"]), float(campos["RPM"]), int(float(campos["PWM"]))
    except (ValueError, KeyError):
        return None


class InterfazPID:
    def __init__(self, root):
        self.root = root
        self.root.title(CONFIG["titulo_ventana"])
        self.root.geometry("780x580")
        self.root.resizable(False, False)

        self.conexion_serial = None
        self.leyendo = False
        self.motor_activo = False
        self.cola = queue.Queue()

        n = CONFIG["max_muestras_grafica"]
        self.datos_rpm = deque([0.0] * n, maxlen=n)
        self.datos_setpoint = deque([0.0] * n, maxlen=n)

        self._construir_ui()
        self._actualizar_puertos()

        self.root.protocol("WM_DELETE_WINDOW", self._al_cerrar)
        self.root.after(CONFIG["refresco_ui_ms"], self._procesar_cola)

    # ------------------------------------------------------------------
    # UI
    # ------------------------------------------------------------------
    def _construir_ui(self):
        frame_superior = ttk.Frame(self.root, padding=10)
        frame_superior.pack(fill="x")

        # --- Botones Run / Stop ---
        frame_botones = ttk.Frame(frame_superior)
        frame_botones.pack(side="left", padx=(10, 25), anchor="n")

        self.btn_run = tk.Button(
            frame_botones, text="Run motor", bg="#e74c3c", fg="white",
            font=("Arial", 10, "bold"), width=14, height=2,
            command=self._arrancar_motor
        )
        self.btn_run.pack(pady=(15, 8))

        self.btn_stop = tk.Button(
            frame_botones, text="Stop motor", bg="#82c91e", fg="black",
            font=("Arial", 10, "bold"), width=14, height=2,
            command=self._detener_motor
        )
        self.btn_stop.pack(pady=5)

        # --- Parámetros ---
        frame_setting = ttk.LabelFrame(frame_superior, text="Setting", padding=10)
        frame_setting.pack(side="left", fill="x", expand=True)

        for col, texto in enumerate(["Set Speed (rpm)", "kP", "kI", "kD"]):
            ttk.Label(frame_setting, text=texto).grid(row=0, column=col, padx=5, sticky="w")

        # Valores iniciales = los que trae el sketch
        self.entry_rpm = self._crear_entry(frame_setting, "100", 0, 15)
        self.entry_kp = self._crear_entry(frame_setting, "0.5", 1, 12)
        self.entry_ki = self._crear_entry(frame_setting, "0.05", 2, 12)
        self.entry_kd = self._crear_entry(frame_setting, "0.0", 3, 12)

        ttk.Label(frame_setting, text="Present speed (rpm)").grid(row=2, column=0, padx=5, sticky="w")
        ttk.Label(frame_setting, text="PWM").grid(row=2, column=1, padx=5, sticky="w")

        self.lbl_present_speed = ttk.Label(frame_setting, text="0.00",
                                           font=("Consolas", 12, "bold"), foreground="#0052cc")
        self.lbl_present_speed.grid(row=3, column=0, padx=5, sticky="w")

        self.lbl_pwm = ttk.Label(frame_setting, text="0", font=("Consolas", 12, "bold"))
        self.lbl_pwm.grid(row=3, column=1, padx=5, sticky="w")

        # Puerto + conectar
        frame_com = ttk.Frame(frame_setting)
        frame_com.grid(row=4, column=0, columnspan=3, padx=5, pady=(10, 0), sticky="w")

        ttk.Label(frame_com, text="Puerto:").pack(side="left", padx=(0, 4))
        self.combo_puertos = ttk.Combobox(frame_com, state="readonly", width=12)
        self.combo_puertos.pack(side="left", padx=2)
        ttk.Button(frame_com, text="↻", width=3, command=self._actualizar_puertos).pack(side="left", padx=2)
        self.btn_conectar = ttk.Button(frame_com, text="Conectar", width=12, command=self._toggle_conexion)
        self.btn_conectar.pack(side="left", padx=2)

        self.btn_send = ttk.Button(frame_setting, text="Send", width=12, command=self._enviar_parametros_pid)
        self.btn_send.grid(row=3, column=3, padx=5, sticky="e")

        # --- Gráfica ---
        frame_grafica = ttk.Frame(self.root, padding=(15, 5, 15, 0))
        frame_grafica.pack(fill="both", expand=True)

        self.fig = Figure(figsize=(7.4, 3.3), dpi=100)
        self.fig.patch.set_facecolor("#f0f0f0")
        self.ax = self.fig.add_subplot(111)

        x = range(CONFIG["max_muestras_grafica"])
        self.linea_rpm, = self.ax.plot(x, list(self.datos_rpm), color="#0052cc",
                                       linewidth=1.8, label="Present Speed (RPM)")
        self.linea_sp, = self.ax.plot(x, list(self.datos_setpoint), color="#e74c3c",
                                      linestyle="--", linewidth=1.2, label="Set Speed")

        self.ax.set_xlim(0, CONFIG["max_muestras_grafica"] - 1)
        self.ax.set_ylim(CONFIG["rpm_min"], CONFIG["rpm_max"])
        self.ax.set_ylabel("rpm")
        self.ax.set_xlabel("muestras")
        self.ax.grid(True, linestyle="-", alpha=0.6)
        self.ax.legend(loc="upper right", fontsize=8)
        self.fig.tight_layout()

        self.canvas = FigureCanvasTkAgg(self.fig, master=frame_grafica)
        self.canvas.get_tk_widget().pack(fill="both", expand=True)

        # --- Barra de estado (respuestas del Arduino) ---
        self.lbl_estado = ttk.Label(self.root, text="Desconectado", anchor="w",
                                    relief="sunken", padding=(6, 2))
        self.lbl_estado.pack(fill="x", side="bottom")

    def _crear_entry(self, padre, valor, columna, ancho):
        e = ttk.Entry(padre, width=ancho)
        e.insert(0, valor)
        e.grid(row=1, column=columna, padx=5, pady=(2, 10))
        return e

    # ------------------------------------------------------------------
    # Conexión serial
    # ------------------------------------------------------------------
    def _actualizar_puertos(self):
        puertos = [p.device for p in serial.tools.list_ports.comports()]
        self.combo_puertos["values"] = puertos
        if puertos:
            self.combo_puertos.current(0)

    def _conectado(self):
        return self.conexion_serial is not None and self.conexion_serial.is_open

    def _toggle_conexion(self):
        if self._conectado():
            self._desconectar()
            return

        puerto = self.combo_puertos.get()
        if not puerto:
            messagebox.showwarning("Aviso", "Selecciona un puerto COM válido.")
            return
        try:
            self.conexion_serial = serial.Serial(puerto, CONFIG["baudrate"], timeout=0.1)
        except Exception as e:
            messagebox.showerror("Error", f"No se pudo abrir {puerto}:\n{e}")
            return

        self.leyendo = True
        threading.Thread(target=self._hilo_lectura, daemon=True).start()
        self.btn_conectar.config(text="Desconectar")
        self._estado(f"Conectado a {puerto}, esperando reinicio del Arduino...")

        # Abrir el puerto reinicia el Arduino: esperar ~2 s y activar el log
        self.root.after(2000, self._activar_log)

    def _activar_log(self):
        if self._conectado():
            self._enviar_comandos(["SET LOG 1"])

    def _desconectar(self, avisar_arduino=True):
        if self._conectado() and avisar_arduino:
            try:
                self._enviar_comandos(["SET SP 0", "SET LOG 0"])
            except Exception:
                pass
        self.leyendo = False
        self.motor_activo = False
        if self.conexion_serial is not None:
            try:
                self.conexion_serial.close()
            except Exception:
                pass
        self.conexion_serial = None
        self.btn_conectar.config(text="Conectar")
        self._estado("Desconectado")

    def _hilo_lectura(self):
        ser = self.conexion_serial
        while self.leyendo:
            try:
                raw = ser.readline()
            except Exception:
                if self.leyendo:
                    self.cola.put(("error", "Se perdió la conexión con el Arduino"))
                break
            if not raw:
                continue
            linea = raw.decode("ascii", errors="ignore").strip()
            if not linea:
                continue
            dato = parsear_telemetria(linea)
            if dato:
                self.cola.put(("dato", dato))
            else:
                self.cola.put(("msg", linea))   # "OK KP=...", "ERR: ...", banner, etc.

    # ------------------------------------------------------------------
    # Actualización de la UI (en el hilo de Tkinter)
    # ------------------------------------------------------------------
    def _procesar_cola(self):
        hay_datos = False
        ultimo = None
        try:
            while True:
                tipo, contenido = self.cola.get_nowait()
                if tipo == "dato":
                    sp, rpm, pwm = contenido
                    self.datos_rpm.append(rpm)
                    self.datos_setpoint.append(sp)
                    ultimo = contenido
                    hay_datos = True
                elif tipo == "msg":
                    self._estado(contenido)
                elif tipo == "error":
                    self._desconectar(avisar_arduino=False)
                    messagebox.showerror("Error", contenido)
        except queue.Empty:
            pass

        if hay_datos:
            sp, rpm, pwm = ultimo
            self.lbl_present_speed.config(text=f"{rpm:.2f}")
            self.lbl_pwm.config(text=str(pwm))
            self.linea_rpm.set_ydata(list(self.datos_rpm))
            self.linea_sp.set_ydata(list(self.datos_setpoint))
            if CONFIG["autoescala"]:
                tope = max(max(self.datos_rpm), max(self.datos_setpoint))
                self.ax.set_ylim(CONFIG["rpm_min"], max(tope * 1.15, 50))
            self.canvas.draw_idle()

        self.root.after(CONFIG["refresco_ui_ms"], self._procesar_cola)

    def _estado(self, texto):
        self.lbl_estado.config(text=texto)

    # ------------------------------------------------------------------
    # Comandos al Arduino
    # ------------------------------------------------------------------
    def _enviar_comandos(self, comandos):
        """Envía una lista de líneas 'SET ...' (una por línea)."""
        if not self._conectado():
            messagebox.showwarning("Sin conexión", "Conecta primero el puerto COM.")
            return False
        for cmd in comandos:
            self.conexion_serial.write((cmd + "\n").encode("ascii"))
            self.conexion_serial.flush()
            time.sleep(0.015)   # da tiempo al Arduino (buffer RX de 64 bytes)
        return True

    def _leer_entradas(self):
        try:
            rpm = float(self.entry_rpm.get())
            kp = float(self.entry_kp.get())
            ki = float(self.entry_ki.get())
            kd = float(self.entry_kd.get())
        except ValueError:
            messagebox.showerror("Dato inválido",
                                 "Escribe solo números en Set Speed, kP, kI y kD.")
            return None
        if rpm < 0:
            messagebox.showerror("Dato inválido", "Set Speed debe ser >= 0.")
            return None
        return rpm, kp, ki, kd

    def _comandos_ganancias(self, kp, ki, kd):
        return [f"SET KP {kp:.6g}", f"SET KI {ki:.6g}", f"SET KD {kd:.6g}"]

    def _arrancar_motor(self):
        valores = self._leer_entradas()
        if valores is None:
            return
        rpm, kp, ki, kd = valores
        if self._enviar_comandos(self._comandos_ganancias(kp, ki, kd) + [f"SET SP {rpm:.6g}"]):
            self.motor_activo = rpm > 0

    def _detener_motor(self):
        if self._enviar_comandos(["SET SP 0"]):
            self.motor_activo = False

    def _enviar_parametros_pid(self):
        """Actualiza ganancias; el setpoint solo se aplica si el motor está en marcha."""
        valores = self._leer_entradas()
        if valores is None:
            return
        rpm, kp, ki, kd = valores
        comandos = self._comandos_ganancias(kp, ki, kd)
        if self.motor_activo:
            comandos.append(f"SET SP {rpm:.6g}")
        self._enviar_comandos(comandos)

    def _al_cerrar(self):
        self._desconectar()
        self.root.destroy()


if __name__ == "__main__":
    root = tk.Tk()
    app = InterfazPID(root)
    root.mainloop()
