"""
GUI para el control PID de velocidad de un motor DC (Arduino UNO + L298N).

Se comunica con el sketch pid_motor.ino por serial:
    SET RPM|KP|KI|KD <valor>    -> "OK <PARAM> <valor>"
    READ ALL                    -> "ALL SP=.. RPM=.. KP=.. ..."
    STOP                        -> "OK STOP"
    Stream continuo             -> "DATA,<ms>,<setpoint>,<rpm>,<pwm>,<error>"

Requisitos:
    pip install pyserial matplotlib

Uso:
    python gui_pid_motor.py
"""

import csv
import queue
import threading
import time
from collections import deque
import tkinter as tk
from tkinter import ttk, messagebox, filedialog

import serial
import serial.tools.list_ports

import matplotlib
matplotlib.use("TkAgg")
from matplotlib.figure import Figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg

BAUDRATE = 115200
WINDOW_S = 20.0          # Segundos visibles en la grafica
MAX_POINTS = 5000        # Puntos guardados en memoria
PLOT_REFRESH_MS = 100    # Refresco de la grafica
RPM_MAX = 800.0
Y_RANGE = 200.0          # La grafica de RPM muestra centro +- Y_RANGE
Y_CENTER_WINDOW_S = 0.5  # El centro es el promedio de las RPM de este ultimo tramo
Y_FOLLOW_ALPHA = 0.25    # Suavizado del seguimiento (0..1, 1 = sin suavizar)
ERR_RANGE = 20.0         # Eje Y fijo de la grafica de error: +-ERR_RANGE


class SerialWorker:
    """Hilo que lee lineas del puerto serial y las pone en una cola."""

    def __init__(self):
        self.ser = None
        self.rx_queue = queue.Queue()
        self._thread = None
        self._running = False
        self._lock = threading.Lock()

    @property
    def connected(self):
        return self.ser is not None and self.ser.is_open

    def connect(self, port, baud=BAUDRATE):
        self.ser = serial.Serial(port, baud, timeout=0.1)
        # Abrir el puerto reinicia el Arduino UNO: esperar a que arranque
        time.sleep(2.0)
        self.ser.reset_input_buffer()
        self._running = True
        self._thread = threading.Thread(target=self._read_loop, daemon=True)
        self._thread.start()

    def disconnect(self):
        self._running = False
        if self._thread:
            self._thread.join(timeout=1.0)
        if self.ser:
            try:
                self.ser.close()
            except serial.SerialException:
                pass
        self.ser = None

    def send(self, line):
        if not self.connected:
            return False
        with self._lock:
            self.ser.write((line.strip() + "\n").encode("ascii"))
        return True

    def _read_loop(self):
        while self._running:
            try:
                raw = self.ser.readline()
            except (serial.SerialException, OSError) as e:
                self.rx_queue.put(("__ERROR__", str(e)))
                break
            if raw:
                line = raw.decode("ascii", errors="ignore").strip()
                if line:
                    self.rx_queue.put(("LINE", line))


class PIDGui(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("Control PID - Motor DC")
        self.geometry("1150x800")
        self.minsize(950, 720)

        self.worker = SerialWorker()

        # Datos de la grafica
        self.t = deque(maxlen=MAX_POINTS)
        self.sp = deque(maxlen=MAX_POINTS)
        self.rpm = deque(maxlen=MAX_POINTS)
        self.pwm = deque(maxlen=MAX_POINTS)
        self.err = deque(maxlen=MAX_POINTS)
        self.t0_ms = None
        self.paused = False
        self.y_center = None     # Centro (suavizado) del eje Y de RPM

        self._build_ui()
        self._build_plot()
        self.refresh_ports()

        self.after(20, self._poll_serial)
        self.after(PLOT_REFRESH_MS, self._update_plot)
        self.protocol("WM_DELETE_WINDOW", self.on_close)

    # ------------------------------------------------------------------ UI
    def _build_ui(self):
        style = ttk.Style(self)
        try:
            style.theme_use("clam")
        except tk.TclError:
            pass
        style.configure("Stop.TButton", foreground="white", background="#c62828",
                        font=("Segoe UI", 14, "bold"), padding=10)
        style.map("Stop.TButton", background=[("active", "#8e0000"),
                                              ("disabled", "#bdbdbd")])
        style.configure("Value.TLabel", font=("Consolas", 12, "bold"))

        left = ttk.Frame(self, padding=10)
        left.pack(side=tk.LEFT, fill=tk.Y)

        # --- Conexion
        conn = ttk.LabelFrame(left, text="Conexión", padding=8)
        conn.pack(fill=tk.X, pady=(0, 8))

        self.port_var = tk.StringVar()
        self.port_combo = ttk.Combobox(conn, textvariable=self.port_var,
                                       width=18, state="readonly")
        self.port_combo.grid(row=0, column=0, padx=(0, 4), pady=2)
        ttk.Button(conn, text="↻", width=3,
                   command=self.refresh_ports).grid(row=0, column=1)
        self.connect_btn = ttk.Button(conn, text="Conectar",
                                      command=self.toggle_connection)
        self.connect_btn.grid(row=1, column=0, columnspan=2,
                              sticky="ew", pady=(6, 0))
        self.status_var = tk.StringVar(value="Desconectado")
        ttk.Label(conn, textvariable=self.status_var,
                  foreground="#555").grid(row=2, column=0, columnspan=2,
                                          sticky="w", pady=(4, 0))

        # --- Parametros
        params = ttk.LabelFrame(left, text="Parámetros", padding=8)
        params.pack(fill=tk.X, pady=(0, 8))

        self.entries = {}
        fields = [("RPM", "RPM deseadas", "0"),
                  ("KP", "Kp", "0.30"),
                  ("KI", "Ki", "1.50"),
                  ("KD", "Kd", "0.005")]
        for i, (key, label, default) in enumerate(fields):
            ttk.Label(params, text=label).grid(row=i, column=0,
                                               sticky="w", pady=3)
            e = ttk.Entry(params, width=10, justify="right")
            e.insert(0, default)
            e.grid(row=i, column=1, padx=4, pady=3)
            e.bind("<Return>", lambda _ev, k=key: self.send_param(k))
            ttk.Button(params, text="Enviar", width=7,
                       command=lambda k=key: self.send_param(k)
                       ).grid(row=i, column=2, pady=3)
            self.entries[key] = e

        # Slider de RPM
        self.rpm_scale = ttk.Scale(params, from_=-RPM_MAX, to=RPM_MAX,
                                   orient=tk.HORIZONTAL,
                                   command=self._on_scale_move)
        self.rpm_scale.set(0)
        self.rpm_scale.grid(row=len(fields), column=0, columnspan=3,
                            sticky="ew", pady=(8, 0))
        self.rpm_scale.bind("<ButtonRelease-1>",
                            lambda _e: self.send_param("RPM"))

        btns = ttk.Frame(params)
        btns.grid(row=len(fields) + 1, column=0, columnspan=3,
                  sticky="ew", pady=(8, 0))
        ttk.Button(btns, text="Enviar todo",
                   command=self.send_all).pack(side=tk.LEFT, expand=True,
                                               fill=tk.X, padx=(0, 2))
        ttk.Button(btns, text="Leer del Arduino",
                   command=lambda: self.worker.send("READ ALL")
                   ).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=(2, 0))

        # --- STOP
        self.stop_btn = ttk.Button(left, text="■  DETENER MOTOR",
                                   style="Stop.TButton",
                                   command=self.stop_motor)
        self.stop_btn.pack(fill=tk.X, pady=(0, 8))
        self.bind("<Escape>", lambda _e: self.stop_motor())

        # --- Lecturas en vivo
        live = ttk.LabelFrame(left, text="Lecturas", padding=8)
        live.pack(fill=tk.X, pady=(0, 8))
        self.live_vars = {}
        for i, (key, label) in enumerate([("SP", "Setpoint"),
                                          ("RPM", "RPM"),
                                          ("PWM", "PWM"),
                                          ("ERR", "Error")]):
            ttk.Label(live, text=label + ":").grid(row=i, column=0,
                                                  sticky="w")
            v = tk.StringVar(value="--")
            ttk.Label(live, textvariable=v, style="Value.TLabel",
                      width=9, anchor="e").grid(row=i, column=1, sticky="e")
            self.live_vars[key] = v

        # --- Grafica: controles
        gctl = ttk.Frame(left)
        gctl.pack(fill=tk.X, pady=(0, 8))
        self.pause_btn = ttk.Button(gctl, text="Pausar gráfica",
                                    command=self.toggle_pause)
        self.pause_btn.pack(side=tk.LEFT, expand=True, fill=tk.X, padx=(0, 2))
        ttk.Button(gctl, text="Limpiar",
                   command=self.clear_plot).pack(side=tk.LEFT, expand=True,
                                                 fill=tk.X, padx=2)
        ttk.Button(gctl, text="CSV",
                   command=self.save_csv).pack(side=tk.LEFT, expand=True,
                                               fill=tk.X, padx=(2, 0))

        # --- Consola
        cons = ttk.LabelFrame(left, text="Consola", padding=6)
        cons.pack(fill=tk.BOTH, expand=True)
        self.log = tk.Text(cons, width=34, height=6, font=("Consolas", 9),
                           state=tk.DISABLED, wrap=tk.NONE)
        self.log.pack(fill=tk.BOTH, expand=True)
        self.cmd_entry = ttk.Entry(cons)
        self.cmd_entry.pack(fill=tk.X, pady=(4, 0))
        self.cmd_entry.bind("<Return>", self._send_raw)

        self._set_controls_state(False)

        # Contenedor de la grafica
        self.plot_frame = ttk.Frame(self, padding=(0, 10, 10, 10))
        self.plot_frame.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True)

    def _build_plot(self):
        self.fig = Figure(figsize=(7, 6), dpi=100, tight_layout=True)
        # Arriba: RPM (ancho completo). Abajo: PWM (izq) y Error (der)
        gs = self.fig.add_gridspec(2, 2)
        self.ax_rpm = self.fig.add_subplot(gs[0, :])
        self.ax_pwm = self.fig.add_subplot(gs[1, 0], sharex=self.ax_rpm)
        self.ax_err = self.fig.add_subplot(gs[1, 1], sharex=self.ax_rpm)

        (self.l_sp,) = self.ax_rpm.plot([], [], "--", color="#e65100",
                                        lw=1.5, label="Setpoint")
        (self.l_rpm,) = self.ax_rpm.plot([], [], color="#1565c0",
                                         lw=1.5, label="RPM medidas")
        self.ax_rpm.set_ylabel("RPM")
        self.ax_rpm.set_title("Respuesta del sistema")
        self.ax_rpm.grid(True, alpha=0.3)
        self.ax_rpm.legend(loc="upper left")

        (self.l_pwm,) = self.ax_pwm.plot([], [], color="#2e7d32",
                                         lw=1.2, label="PWM")
        self.ax_pwm.set_ylabel("PWM")
        self.ax_pwm.set_xlabel("Tiempo (s)")
        self.ax_pwm.set_ylim(-270, 270)
        self.ax_pwm.axhline(255, color="gray", lw=0.8, ls=":")
        self.ax_pwm.axhline(-255, color="gray", lw=0.8, ls=":")
        self.ax_pwm.grid(True, alpha=0.3)
        self.ax_pwm.legend(loc="upper left")

        (self.l_err,) = self.ax_err.plot([], [], color="#c62828",
                                         lw=1.2, label="Error")
        self.ax_err.set_ylabel("Error (RPM)")
        self.ax_err.set_xlabel("Tiempo (s)")
        self.ax_err.axhline(0, color="gray", lw=0.8, ls=":")
        self.ax_err.set_ylim(-ERR_RANGE, ERR_RANGE)
        self.ax_err.grid(True, alpha=0.3)
        self.ax_err.legend(loc="upper left")

        self.canvas = FigureCanvasTkAgg(self.fig, master=self.plot_frame)
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)

    # ------------------------------------------------------------ Conexion
    def refresh_ports(self):
        ports = [p.device for p in serial.tools.list_ports.comports()]
        self.port_combo["values"] = ports
        if ports and self.port_var.get() not in ports:
            self.port_var.set(ports[0])

    def toggle_connection(self):
        if self.worker.connected:
            self.stop_motor()
            time.sleep(0.05)
            self.worker.disconnect()
            self.status_var.set("Desconectado")
            self.connect_btn.config(text="Conectar")
            self._set_controls_state(False)
            self._log("-- Desconectado")
            return

        port = self.port_var.get()
        if not port:
            messagebox.showwarning("Puerto", "Selecciona un puerto serial.")
            return
        self.status_var.set(f"Conectando a {port}...")
        self.update_idletasks()
        try:
            self.worker.connect(port)
        except (serial.SerialException, OSError) as e:
            self.status_var.set("Error de conexión")
            messagebox.showerror("Error", f"No se pudo abrir {port}:\n{e}")
            return

        self.status_var.set(f"Conectado a {port} @ {BAUDRATE}")
        self.connect_btn.config(text="Desconectar")
        self._set_controls_state(True)
        self._log(f"-- Conectado a {port}")
        self.clear_plot()
        self.worker.send("SET STREAM 1")
        self.worker.send("READ ALL")

    def _set_controls_state(self, enabled):
        state = tk.NORMAL if enabled else tk.DISABLED
        for e in self.entries.values():
            e.config(state=state)
        self.stop_btn.config(state=state)
        self.cmd_entry.config(state=state)
        self.rpm_scale.state(["!disabled"] if enabled else ["disabled"])

    # ------------------------------------------------------------ Comandos
    def send_param(self, key):
        if not self.worker.connected:
            return
        text = self.entries[key].get().strip().replace(",", ".")
        try:
            value = float(text)
        except ValueError:
            messagebox.showerror("Valor inválido",
                                 f"'{text}' no es un número válido para {key}.")
            return
        if key == "RPM":
            if abs(value) > RPM_MAX:
                value = max(-RPM_MAX, min(RPM_MAX, value))
                self._set_entry("RPM", f"{value:g}")
            self.rpm_scale.set(value)
        elif value < 0:
            messagebox.showerror("Valor inválido", f"{key} debe ser >= 0.")
            return
        cmd = f"SET {key} {value:g}"
        self.worker.send(cmd)
        self._log("> " + cmd)

    def send_all(self):
        for key in ("KP", "KI", "KD", "RPM"):
            self.send_param(key)

    def stop_motor(self):
        if self.worker.connected:
            self.worker.send("STOP")
            self._log("> STOP")
        self._set_entry("RPM", "0")
        self.rpm_scale.set(0)

    def _send_raw(self, _event=None):
        cmd = self.cmd_entry.get().strip()
        if cmd and self.worker.send(cmd):
            self._log("> " + cmd)
        self.cmd_entry.delete(0, tk.END)

    def _on_scale_move(self, value):
        self._set_entry("RPM", f"{float(value):.0f}")

    def _set_entry(self, key, text):
        e = self.entries[key]
        prev = str(e.cget("state"))
        e.config(state=tk.NORMAL)
        e.delete(0, tk.END)
        e.insert(0, text)
        e.config(state=prev)

    # ------------------------------------------------------ Recepcion serial
    def _poll_serial(self):
        try:
            for _ in range(500):  # procesar en lotes para no bloquear la UI
                kind, payload = self.worker.rx_queue.get_nowait()
                if kind == "__ERROR__":
                    self._log("!! " + payload)
                    self.worker.disconnect()
                    self.status_var.set("Conexión perdida")
                    self.connect_btn.config(text="Conectar")
                    self._set_controls_state(False)
                    break
                self._handle_line(payload)
        except queue.Empty:
            pass
        self.after(20, self._poll_serial)

    def _handle_line(self, line):
        if line.startswith("DATA,"):
            parts = line.split(",")
            if len(parts) != 6:
                return
            try:
                ms, sp, rpm, pwm, err = (float(x) for x in parts[1:])
            except ValueError:
                return
            last_ms = self.t0_ms + self.t[-1] * 1000 if self.t else None
            if self.t0_ms is None or (last_ms is not None and ms < last_ms):
                # Primer dato, o el Arduino se reinicio (millis volvio a 0)
                self.t0_ms = ms
                self._clear_buffers()
            self.t.append((ms - self.t0_ms) / 1000.0)
            self.sp.append(sp)
            self.rpm.append(rpm)
            self.pwm.append(pwm)
            self.err.append(err)
            self.live_vars["SP"].set(f"{sp:.1f}")
            self.live_vars["RPM"].set(f"{rpm:.1f}")
            self.live_vars["PWM"].set(f"{pwm:.0f}")
            self.live_vars["ERR"].set(f"{err:.1f}")
            return

        self._log(line)

        if line.startswith("ALL "):
            # ALL SP=0.00 RPM=0.00 KP=0.3000 KI=1.5000 KD=0.0050 ...
            vals = dict(tok.split("=", 1) for tok in line[4:].split()
                        if "=" in tok)
            mapping = {"SP": "RPM", "KP": "KP", "KI": "KI", "KD": "KD"}
            for src, dst in mapping.items():
                if src in vals:
                    self._set_entry(dst, self._fmt(vals[src]))
            if "SP" in vals:
                try:
                    self.rpm_scale.set(float(vals["SP"]))
                except ValueError:
                    pass
        elif line.startswith("ERR"):
            self.status_var.set(line)

    @staticmethod
    def _fmt(s):
        try:
            return f"{float(s):g}"
        except ValueError:
            return s

    def _log(self, text):
        self.log.config(state=tk.NORMAL)
        self.log.insert(tk.END, text + "\n")
        # Mantener la consola corta
        if int(self.log.index("end-1c").split(".")[0]) > 300:
            self.log.delete("1.0", "100.0")
        self.log.see(tk.END)
        self.log.config(state=tk.DISABLED)

    # -------------------------------------------------------------- Grafica
    def _update_plot(self):
        if not self.paused and self.t:
            t = list(self.t)
            t_end = t[-1]
            t_start = max(0.0, t_end - WINDOW_S)

            self.l_sp.set_data(t, list(self.sp))
            self.l_rpm.set_data(t, list(self.rpm))
            self.l_pwm.set_data(t, list(self.pwm))
            err = list(self.err)
            self.l_err.set_data(t, err)

            self.ax_rpm.set_xlim(t_start, max(t_start + WINDOW_S, t_end))

            # Eje Y de +-Y_RANGE centrado en la RESPUESTA medida.
            # Centro = promedio de las RPM del ultimo tramo (quita ruido),
            # filtrado para que la grafica se deslice siguiendo al motor.
            t_min = t_end - Y_CENTER_WINDOW_S
            recent = [r for ti, r in zip(reversed(t), reversed(self.rpm))
                      if ti >= t_min] or [self.rpm[-1]]
            target = sum(recent) / len(recent)
            if self.y_center is None:
                self.y_center = target
            else:
                self.y_center += Y_FOLLOW_ALPHA * (target - self.y_center)
            self.ax_rpm.set_ylim(self.y_center - Y_RANGE,
                                 self.y_center + Y_RANGE)

            self.canvas.draw_idle()
        self.after(PLOT_REFRESH_MS, self._update_plot)

    def _clear_buffers(self):
        for d in (self.t, self.sp, self.rpm, self.pwm, self.err):
            d.clear()
        self.y_center = None

    def clear_plot(self):
        self._clear_buffers()
        self.t0_ms = None
        for line in (self.l_sp, self.l_rpm, self.l_pwm, self.l_err):
            line.set_data([], [])
        self.canvas.draw_idle()

    def toggle_pause(self):
        self.paused = not self.paused
        self.pause_btn.config(text="Reanudar gráfica" if self.paused
                              else "Pausar gráfica")

    def save_csv(self):
        if not self.t:
            messagebox.showinfo("CSV", "No hay datos para guardar.")
            return
        path = filedialog.asksaveasfilename(
            defaultextension=".csv", filetypes=[("CSV", "*.csv")],
            initialfile=time.strftime("pid_%Y%m%d_%H%M%S.csv"))
        if not path:
            return
        with open(path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t_s", "setpoint_rpm", "rpm", "pwm", "error"])
            w.writerows(zip(self.t, self.sp, self.rpm, self.pwm, self.err))
        self._log(f"-- Guardado {path}")

    # --------------------------------------------------------------- Cierre
    def on_close(self):
        if self.worker.connected:
            self.stop_motor()       # Por seguridad, detener el motor al salir
            time.sleep(0.1)
            self.worker.disconnect()
        self.destroy()


if __name__ == "__main__":
    PIDGui().mainloop()
