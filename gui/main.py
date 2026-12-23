import asyncio
import re
import threading
import time
import traceback
from collections import deque

import flet as ft
import flet_charts as fch
import serial
from serial.tools import list_ports

# ---------------------------------------------------------------- parámetros
BAUDS = ["9600", "19200", "38400", "57600", "115200", "230400", "460800", "921600"]
DEFAULT_BAUD = "115200"
UI_FPS = 30
MAX_POINTS_ON_SCREEN = 500

# ---------------------------------------------------------------- colores
BG = "#0E1014"
CARD = "#161A22"
BORDER = "#242A36"
TEXT = "#E6E9EF"
MUTED = "#8A93A6"
C_POT = "#4FC3F7"
C_DIST = "#FFB74D"
C_OK = "#4ADE80"
C_ERR = "#F87171"
C_IDLE = "#6B7280"

LINE_RE = re.compile(
    r">?\s*Pot_mV\s*:\s*(-?\d+(?:\.\d+)?)\s*,"
    r"\s*Dist_mm\s*:\s*(-?\d+(?:\.\d+)?)\s*,"
    r"\s*SDM_Density\s*:\s*(-?\d+(?:\.\d+)?)"
)


def main(page: ft.Page):
    page.title = "Monitor Serial – Potenciómetro y Distancia"
    page.theme_mode = ft.ThemeMode.DARK
    page.bgcolor = BG
    page.padding = 20
    page.window.width = 1100
    page.window.height = 800
    page.window.min_width = 800
    page.window.min_height = 600

    # ------------------------------------------------------------ estado
    lock = threading.Lock()
    write_lock = threading.Lock()
    data = deque(maxlen=20000)  # (t, pot, dist)
    state = {
        "sdm": None,
        "connected": False,
        "error": "",
        "t0": 0.0,
        "stop": threading.Event(),
        "n": 0,  # contador de muestras recibidas
        "ser": None,  # objeto serial.Serial activo, para poder escribir
    }
    # último valor 0-100 y dirección de cada motor, para reenviar al mover el slider
    motor_state = {
        "A": {"mode": "MAN", "dir": "STOP", "val": 0},
        "B": {"mode": "MAN", "dir": "STOP", "val": 0},
    }

    # ------------------------------------------------------------ helpers UI
    def card(content, **kw):
        return ft.Container(
            content=content,
            bgcolor=CARD,
            border=ft.Border.all(1, BORDER),
            border_radius=16,
            padding=16,
            **kw,
        )

    def make_chart(color):
        series = fch.LineChartData(
            points=[],
            color=color,
            stroke_width=2.5,
            curved=False,
            rounded_stroke_cap=True,
            below_line_bgcolor=ft.Colors.with_opacity(0.12, color),
        )
        chart = fch.LineChart(
            data_series=[series],
            min_x=0,
            max_x=15,
            min_y=0,
            max_y=1,
            expand=True,
            left_axis=fch.ChartAxis(label_size=56),
            bottom_axis=fch.ChartAxis(label_size=26),
            horizontal_grid_lines=fch.ChartGridLines(
                color=ft.Colors.with_opacity(0.08, "#FFFFFF"), width=1
            ),
            vertical_grid_lines=fch.ChartGridLines(
                color=ft.Colors.with_opacity(0.04, "#FFFFFF"), width=1
            ),
            border=ft.Border.all(1, BORDER),
        )
        return chart, series

    def axis_label(v, decimals=0):
        return fch.ChartAxisLabel(
            value=v,
            label=ft.Text(f"{v:.{decimals}f}", size=11, color=MUTED),
        )

    # ------------------------------------------------------------ controles
    port_dd = ft.Dropdown(
        label="Puerto",
        width=190,
        options=[],
        border_color=BORDER,
        text_size=14,
        dense=True,
    )
    baud_dd = ft.Dropdown(
        label="Baudios",
        width=130,
        value=DEFAULT_BAUD,
        options=[ft.DropdownOption(key=b, text=b) for b in BAUDS],
        border_color=BORDER,
        text_size=14,
        dense=True,
    )

    def refresh_ports(e=None):
        ports = [p.device for p in list_ports.comports()]
        port_dd.options = [ft.DropdownOption(key=p, text=p) for p in ports]
        if port_dd.value not in ports:
            port_dd.value = ports[0] if ports else None
        page.update()

    refresh_btn = ft.IconButton(
        icon=ft.Icons.REFRESH,
        tooltip="Actualizar puertos",
        icon_color=MUTED,
        on_click=refresh_ports,
    )

    connect_btn = ft.FilledButton(content="Conectar", icon=ft.Icons.PLAY_ARROW)
    clear_btn = ft.OutlinedButton(content="Limpiar", icon=ft.Icons.DELETE_SWEEP)

    window_slider = ft.Slider(
        min=5, max=60, divisions=11, value=15, label="{value} s", width=180
    )

    status_dot = ft.Container(width=10, height=10, border_radius=5, bgcolor=C_IDLE)
    status_txt = ft.Text("Desconectado", size=13, color=MUTED)

    # SDM: pequeño, solo monitoreo
    sdm_txt = ft.Text("—", size=13, weight=ft.FontWeight.W_600, color=TEXT)
    sdm_chip = ft.Container(
        content=ft.Row(
            [ft.Text("SDM", size=11, color=MUTED), sdm_txt],
            spacing=8,
            tight=True,
        ),
        bgcolor=ft.Colors.with_opacity(0.05, "#FFFFFF"),
        border=ft.Border.all(1, BORDER),
        border_radius=20,
        padding=ft.Padding.symmetric(horizontal=12, vertical=5),
        tooltip="SDM Density (solo monitoreo)",
    )

    # ------------------------------------------------------------ gráficas
    pot_chart, pot_series = make_chart(C_POT)
    dist_chart, dist_series = make_chart(C_DIST)

    pot_val = ft.Text("—", size=30, weight=ft.FontWeight.BOLD, color=C_POT)
    dist_val = ft.Text("—", size=30, weight=ft.FontWeight.BOLD, color=C_DIST)

    def chart_card(title, unit, val_txt, chart, color):
        return card(
            ft.Column(
                [
                    ft.Row(
                        [
                            ft.Row(
                                [
                                    ft.Container(
                                        width=4, height=18, bgcolor=color, border_radius=2
                                    ),
                                    ft.Text(title, size=15, weight=ft.FontWeight.W_600),
                                ],
                                spacing=10,
                            ),
                            ft.Row(
                                [val_txt, ft.Text(unit, size=14, color=MUTED)],
                                spacing=6,
                                vertical_alignment=ft.CrossAxisAlignment.END,
                            ),
                        ],
                        alignment=ft.MainAxisAlignment.SPACE_BETWEEN,
                    ),
                    chart,
                ],
                spacing=8,
                expand=True,
            ),
            expand=True,
        )

    # ------------------------------------------------------------ serial
    def reader_thread(ser, stop_evt):
        buf = b""
        try:
            while not stop_evt.is_set():
                chunk = ser.read(ser.in_waiting or 1)
                if not chunk:
                    continue
                buf += chunk
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    m = LINE_RE.search(line.decode("utf-8", errors="ignore"))
                    if not m:
                        continue
                    pot, dist, sdm = (float(g) for g in m.groups())
                    t = time.time() - state["t0"]
                    with lock:
                        data.append((t, pot, dist))
                        state["sdm"] = sdm
                        state["n"] += 1
                if len(buf) > 4096:  # evita crecer sin fin si no hay saltos de línea
                    buf = buf[-512:]
        except Exception as ex:  # puerto desconectado, etc.
            state["error"] = f"Error: {ex}"
        finally:
            try:
                ser.close()
            except Exception:
                pass
            state["connected"] = False

    def set_status(kind, text):
        status_dot.bgcolor = {"ok": C_OK, "err": C_ERR}.get(kind, C_IDLE)
        status_txt.value = text

    def send_command(cmd: str):
        """Envía una trama por serial (agrega \\n) y refleja el envío en pantalla."""
        ser = state["ser"]
        if not state["connected"] or ser is None:
            last_sent_txt.value = "No conectado — no se envió nada"
            last_sent_txt.color = C_ERR
            page.update()
            return
        line = cmd if cmd.endswith("\n") else cmd + "\n"
        try:
            with write_lock:
                ser.write(line.encode("utf-8"))
        except Exception as ex:
            last_sent_txt.value = f"Error al enviar: {ex}"
            last_sent_txt.color = C_ERR
            page.update()
            return
        last_sent_txt.value = f"Enviado: {cmd}"
        last_sent_txt.color = MUTED
        page.update()

    def connect(e=None):
        if state["connected"]:
            disconnect()
            return
        if not port_dd.value:
            set_status("err", "Selecciona un puerto")
            page.update()
            return
        try:
            ser = serial.Serial(port_dd.value, int(baud_dd.value), timeout=0.1)
        except Exception as ex:
            set_status("err", f"No se pudo abrir: {ex}")
            page.update()
            return

        ser.reset_input_buffer()
        with lock:
            data.clear()
            state["sdm"] = None
        state["t0"] = time.time()
        state["error"] = ""
        state["stop"] = threading.Event()
        state["connected"] = True
        state["ser"] = ser
        threading.Thread(
            target=reader_thread, args=(ser, state["stop"]), daemon=True
        ).start()

        set_status("ok", f"Conectado a {port_dd.value}")
        connect_btn.content = "Desconectar"
        connect_btn.icon = ft.Icons.STOP
        port_dd.disabled = baud_dd.disabled = refresh_btn.disabled = True
        set_controls_enabled(True)
        page.update()

    def disconnect(msg="Desconectado", kind="idle"):
        state["stop"].set()
        state["connected"] = False
        state["ser"] = None
        set_status(kind, msg)
        connect_btn.content = "Conectar"
        connect_btn.icon = ft.Icons.PLAY_ARROW
        port_dd.disabled = baud_dd.disabled = refresh_btn.disabled = False
        set_controls_enabled(False)
        page.update()

    def clear(e=None):
        with lock:
            data.clear()
            state["sdm"] = None
        state["t0"] = time.time()
        pot_series.points = []
        dist_series.points = []
        pot_val.value = dist_val.value = sdm_txt.value = "—"
        page.update()

    connect_btn.on_click = connect
    clear_btn.on_click = clear

    # ------------------------------------------------------------ refresco UI
    def nice_range(vals):
        lo, hi = min(vals), max(vals)
        if hi - lo < 1e-9:
            return lo - 1, hi + 1
        pad = (hi - lo) * 0.15
        return lo - pad, hi + pad

    def update_chart(chart, series, pts, t_lo, t_hi, decimals):
        series.points = [fch.LineChartDataPoint(x, y) for x, y in pts]
        lo, hi = nice_range([y for _, y in pts])
        chart.min_x, chart.max_x = t_lo, t_hi
        chart.min_y, chart.max_y = lo, hi
        chart.left_axis.labels = [
            axis_label(lo + (hi - lo) * i / 4, decimals) for i in range(5)
        ]
        chart.bottom_axis.labels = [
            axis_label(t_lo + (t_hi - t_lo) * i / 5, 0) for i in range(6)
        ]

    def refresh():
        with lock:
            snap = list(data)
            sdm = state["sdm"]
        if not snap:
            return
        win = window_slider.value
        t_now = snap[-1][0]
        t_lo = max(0.0, t_now - win)
        t_hi = max(t_now, win)
        vis = [d for d in snap if d[0] >= t_lo]
        step = max(1, len(vis) // MAX_POINTS_ON_SCREEN)
        vis = vis[::step]

        update_chart(pot_chart, pot_series, [(d[0], d[1]) for d in vis], t_lo, t_hi, 2)
        update_chart(dist_chart, dist_series, [(d[0], d[2]) for d in vis], t_lo, t_hi, 1)

        pot_val.value = f"{snap[-1][1]:.2f}"
        dist_val.value = f"{snap[-1][2]:.1f}"
        if sdm is not None:
            sdm_txt.value = f"{sdm:g}"

    async def ui_loop():
        """Corre en el event loop de Flet: refresca la UI a UI_FPS cuando hay datos nuevos."""
        last_n = -1
        while True:
            await asyncio.sleep(1 / UI_FPS)
            try:
                if state["error"]:
                    msg, state["error"] = state["error"], ""
                    disconnect(msg, "err")
                if state["connected"] and state["n"] != last_n:
                    last_n = state["n"]
                    refresh()
                    page.update()
            except Exception:
                traceback.print_exc()  # ya no se ocultan los errores

    # ------------------------------------------------------------ control de motores
    last_sent_txt = ft.Text("Sin enviar comandos aún", size=12, color=MUTED)
    control_widgets = []  # se deshabilitan/habilitan juntos según conexión

    def build_motor_panel(motor_id: str, color: str):
        ms = motor_state[motor_id]

        val_txt = ft.Text(f"{ms['val']}%", size=14, weight=ft.FontWeight.W_600, color=TEXT)
        val_slider = ft.Slider(
            min=0, max=100, divisions=100, value=ms["val"], expand=True
        )

        mode_man_btn = ft.FilledButton(content="Manual")
        mode_auto_btn = ft.OutlinedButton(content="Automático")

        dir_fwd_btn = ft.FilledButton(content="Adelante", icon=ft.Icons.ARROW_UPWARD)
        dir_rev_btn = ft.FilledButton(content="Reversa", icon=ft.Icons.ARROW_DOWNWARD)
        dir_stop_btn = ft.OutlinedButton(content="Detener", icon=ft.Icons.STOP_CIRCLE)

        def paint_mode():
            if ms["mode"] == "MAN":
                mode_man_btn.bgcolor, mode_man_btn.color = color, "#000000"
                mode_auto_btn.bgcolor, mode_auto_btn.color = None, None
                for b in (dir_fwd_btn, dir_rev_btn, dir_stop_btn, val_slider):
                    b.disabled = False
            else:
                mode_man_btn.bgcolor, mode_man_btn.color = None, None
                mode_auto_btn.bgcolor, mode_auto_btn.color = color, "#000000"
                for b in (dir_fwd_btn, dir_rev_btn, dir_stop_btn, val_slider):
                    b.disabled = True

        def paint_dir():
            for b, d in ((dir_fwd_btn, "FWD"), (dir_rev_btn, "REV"), (dir_stop_btn, "STOP")):
                active = ms["dir"] == d and ms["mode"] == "MAN"
                b.bgcolor = color if active else None
                b.color = "#000000" if active else None

        def set_mode(mode):
            ms["mode"] = mode
            paint_mode()
            paint_dir()
            page.update()
            if mode == "AUTO":
                send_command(f"SET:{motor_id}:AUTO:NONE:0")
            else:
                send_command(f"SET:{motor_id}:MAN:{ms['dir']}:{ms['val'] if ms['dir'] != 'STOP' else 0}")

        def set_dir(d):
            ms["dir"] = d
            if d == "STOP":
                ms["val"] = 0
                val_slider.value = 0
                val_txt.value = "0%"
            paint_dir()
            page.update()
            send_command(f"SET:{motor_id}:MAN:{d}:{ms['val'] if d != 'STOP' else 0}")

        def on_slider_change(e):
            val_txt.value = f"{int(val_slider.value)}%"
            page.update()

        def on_slider_end(e):
            ms["val"] = int(val_slider.value)
            val_txt.value = f"{ms['val']}%"
            page.update()
            # solo tiene sentido reenviar si hay una dirección activa
            if ms["mode"] == "MAN" and ms["dir"] != "STOP":
                send_command(f"SET:{motor_id}:MAN:{ms['dir']}:{ms['val']}")

        mode_man_btn.on_click = lambda e: set_mode("MAN")
        mode_auto_btn.on_click = lambda e: set_mode("AUTO")
        dir_fwd_btn.on_click = lambda e: set_dir("FWD")
        dir_rev_btn.on_click = lambda e: set_dir("REV")
        dir_stop_btn.on_click = lambda e: set_dir("STOP")
        val_slider.on_change = on_slider_change
        val_slider.on_change_end = on_slider_end

        paint_mode()
        paint_dir()

        control_widgets.extend(
            [mode_man_btn, mode_auto_btn, dir_fwd_btn, dir_rev_btn, dir_stop_btn, val_slider]
        )

        return card(
            ft.Column(
                [
                    ft.Row(
                        [
                            ft.Container(width=4, height=18, bgcolor=color, border_radius=2),
                            ft.Text(f"Motor {motor_id}", size=15, weight=ft.FontWeight.W_600),
                        ],
                        spacing=10,
                    ),
                    ft.Row([mode_man_btn, mode_auto_btn], spacing=8),
                    ft.Row(
                        [dir_fwd_btn, dir_rev_btn, dir_stop_btn],
                        spacing=8,
                        wrap=True,
                    ),
                    ft.Row(
                        [ft.Text("Velocidad", size=13, color=MUTED), val_slider, val_txt],
                        spacing=10,
                        vertical_alignment=ft.CrossAxisAlignment.CENTER,
                    ),
                ],
                spacing=12,
            ),
            expand=True,
        )

    motor_a_panel = build_motor_panel("A", C_POT)
    motor_b_panel = build_motor_panel("B", C_DIST)

    stby_switch = ft.Switch(value=False, active_color=C_OK)

    def on_stby_change(e):
        send_command(f"STBY:{'ON' if stby_switch.value else 'OFF'}")

    stby_switch.on_change = on_stby_change
    control_widgets.append(stby_switch)

    stby_card = card(
        ft.Row(
            [
                ft.Row(
                    [
                        ft.Icon(ft.Icons.POWER_SETTINGS_NEW, color=MUTED, size=20),
                        ft.Text("Standby general", size=14, weight=ft.FontWeight.W_600),
                    ],
                    spacing=8,
                ),
                ft.Row([stby_switch, last_sent_txt], spacing=14, vertical_alignment=ft.CrossAxisAlignment.CENTER),
            ],
            alignment=ft.MainAxisAlignment.SPACE_BETWEEN,
            vertical_alignment=ft.CrossAxisAlignment.CENTER,
        )
    )

    def set_controls_enabled(enabled: bool):
        for w in control_widgets:
            w.disabled = not enabled

    set_controls_enabled(False)

    # ------------------------------------------------------------ layout
    header = ft.Row(
        [
            ft.Row(
                [
                    ft.Icon(ft.Icons.SHOW_CHART, color=C_POT, size=28),
                    ft.Text("Monitor Serial", size=22, weight=ft.FontWeight.BOLD),
                ],
                spacing=10,
            ),
            ft.Row(
                [sdm_chip, ft.Container(width=8), status_dot, status_txt],
                spacing=8,
                vertical_alignment=ft.CrossAxisAlignment.CENTER,
            ),
        ],
        alignment=ft.MainAxisAlignment.SPACE_BETWEEN,
    )

    controls = card(
        ft.Row(
            [
                port_dd,
                refresh_btn,
                baud_dd,
                connect_btn,
                clear_btn,
                ft.Container(expand=True),
                ft.Text("Ventana", size=13, color=MUTED),
                window_slider,
            ],
            spacing=10,
            vertical_alignment=ft.CrossAxisAlignment.CENTER,
        )
    )

    page.add(
        ft.Column(
            [
                header,
                controls,
                chart_card("Potenciómetro", "mV", pot_val, pot_chart, C_POT),
                chart_card("Distancia", "mm", dist_val, dist_chart, C_DIST),
                ft.Row([motor_a_panel, motor_b_panel], spacing=14),
                stby_card,
            ],
            spacing=14,
            expand=True,
            scroll=ft.ScrollMode.AUTO,
        )
    )

    refresh_ports()
    page.run_task(ui_loop)


if __name__ == "__main__":
    ft.run(main)
