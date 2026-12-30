import tkinter as tk
import socket
import json
import math
import re
import threading

# Match FieldLandmarks.java exactly
FIELD_SIZE = 141.5
FIELD_CENTER = FIELD_SIZE / 2.0  # 70.75

ROBOT_HALF_LENGTH = 8.5
ROBOT_HALF_WIDTH = 7.23
ROBOT_RADIUS = max(ROBOT_HALF_LENGTH, ROBOT_HALF_WIDTH)
LINE_SAFETY = -3.5
LINE_STAGE_CLEAR = ROBOT_RADIUS + LINE_SAFETY

# Flowers derived from tileSeam(4) = 94.75 and tileSeam(2) = 46.75
FLOWERS = [
    (94.75 - 1.875, 94.75 + 1.875, 0, 3.5),                        # Audience Right
    (46.75 - 1.875, 46.75 + 1.875, FIELD_SIZE - 3.5, FIELD_SIZE),  # Rear Left
    (0, 3.5, 46.75 - 1.875, 46.75 + 1.875),                        # Park Left
    (FIELD_SIZE - 3.5, FIELD_SIZE, 94.75 - 1.875, 94.75 + 1.875)   # Blue Right
]

# Poles derived from HIVE_FRAME_WIDTH = 49.46 (24.73 half-width)
POLES = [
    (FIELD_CENTER - 24.73, FIELD_CENTER - 24.73 + 2.0, FIELD_CENTER - 19.475, FIELD_CENTER + 19.475),
    (FIELD_CENTER + 24.73 - 2.0, FIELD_CENTER + 24.73, FIELD_CENTER - 19.475, FIELD_CENTER + 19.475)
]

MIDFIELD_LINES = [
    (FIELD_CENTER - 0.5, FIELD_CENTER + 0.5, 0.0, FIELD_SIZE)
]

class PedroSocketVisualizer:
    def __init__(self, root):
        self.root = root
        self.root.title("PedroPathing TRUE Weaver Visualizer")
        self.root.configure(bg="#1e1e1e")

        self.midfield_enabled = tk.BooleanVar(value=True)
        self.is_red_alliance = tk.BooleanVar(value=True)

        self.simulating = False
        self.sim_path = []
        self.sim_index = 0

        self._sim_after_id = None
        self._sync_pending = False

        controls = tk.Frame(root, bg="#1e1e1e")
        controls.pack(fill="x", padx=10, pady=(10, 0))

        self.midfield_cb = tk.Checkbutton(
            controls,
            text="Midfield Obstacle Active [Key: M]",
            variable=self.midfield_enabled,
            command=self.request_update,
            bg="#1e1e1e", fg="white", selectcolor="#2b2b2b",
            activebackground="#1e1e1e", activeforeground="white",
            font=("Arial", 11, "bold")
        )
        self.midfield_cb.pack(side="left")

        self.midfield_badge = tk.Label(controls, text="ON", bg="#1e1e1e", fg="#ff9800", font=("Arial", 11, "bold"))
        self.midfield_badge.pack(side="left", padx=6)

        self.sim_btn = tk.Button(
            controls, text="▶ Simulate Path", command=self.start_simulation,
            bg="#3b3b3b", fg="white", activebackground="#4b4b4b", font=("Arial", 11, "bold")
        )
        self.sim_btn.pack(side="left", padx=20)

        self.alliance_cb = tk.Checkbutton(
            controls,
            text="Alliance: RED  [Key: A]",
            variable=self.is_red_alliance,
            command=self.request_update,
            bg="#1e1e1e", fg="#ff4444", selectcolor="#2b2b2b",
            activebackground="#1e1e1e", activeforeground="#ff4444",
            font=("Arial", 11, "bold")
        )
        self.alliance_cb.pack(side="right", padx=(20, 0))

        sim_controls = tk.Frame(root, bg="#1e1e1e")
        sim_controls.pack(fill="x", padx=10, pady=(6, 0))

        self.scrub_slider = tk.Scale(
            sim_controls, from_=0, to=100, orient="horizontal",
            showvalue=False,
            bg="#1e1e1e", fg="white", troughcolor="#3b3b3b",
            highlightthickness=0, highlightbackground="#1e1e1e"
        )
        self.scrub_slider.pack(side="left", fill="x", expand=True, padx=(0, 12))
        self.scrub_slider.config(state="disabled")
        self.scrub_slider.bind("<ButtonPress-1>", self._on_slider_interact)
        self.scrub_slider.bind("<B1-Motion>", self._on_slider_interact)
        self.scrub_slider.bind("<ButtonRelease-1>", self._on_slider_interact)
        self.scrub_slider.bind("<KeyPress-Left>", self._on_slider_interact)
        self.scrub_slider.bind("<KeyPress-Right>", self._on_slider_interact)
        self.scrub_slider.bind("<MouseWheel>", self._on_slider_interact)

        self.pos_label = tk.Label(
            sim_controls, text="Pos: (--, --) | --°",
            bg="#1e1e1e", fg="#cccccc", font=("Arial", 11, "bold"),
            width=22, anchor="w"
        )
        self.pos_label.pack(side="left", padx=(0, 8))

        self.clearance_label = tk.Label(
            sim_controls, text="Clearance: -- in",
            bg="#1e1e1e", fg="lime", font=("Arial", 11, "bold"),
            width=18, anchor="w"
        )
        self.clearance_label.pack(side="left")

        self.scale = 5.0
        self.canvas_size = int(FIELD_SIZE * self.scale)
        self.canvas = tk.Canvas(root, width=self.canvas_size, height=self.canvas_size, bg="#2b2b2b", highlightthickness=0)
        self.canvas.pack(padx=10, pady=10)

        self.robot_pos = [92.0, 30.0]
        self.ball_pos = [67.0, 18.0]
        self.dragging = None
        self.last_result = {"error": "Connecting..."}

        self._lock = threading.Lock()
        self._pending_req = None
        self._req_event = threading.Event()
        self._running = True

        self._worker = threading.Thread(target=self._network_worker, daemon=True)
        self._worker.start()

        self.canvas.bind("<ButtonPress-1>", self.on_press)
        self.canvas.bind("<B1-Motion>", self.on_drag)
        self.canvas.bind("<ButtonRelease-1>", self.on_release)

        self.root.bind("m", self.toggle_midfield)
        self.root.bind("M", self.toggle_midfield)
        self.root.bind("a", self.toggle_alliance)
        self.root.bind("A", self.toggle_alliance)
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)

        self.request_update()

    def on_close(self):
        self._cancel_simulation()
        self._running = False
        self._req_event.set()
        self.root.destroy()

    def toggle_midfield(self, _event=None):
        if _event is not None:
            self.midfield_enabled.set(not self.midfield_enabled.get())
        self.request_update()

    def toggle_alliance(self, _event=None):
        if _event is not None:
            self.is_red_alliance.set(not self.is_red_alliance.get())
        self.request_update()

    def to_canvas(self, x, y):
        return x * self.scale, self.canvas_size - (y * self.scale)

    def get_clearance(self, x, y):
        min_dist = float("inf")
        obstacles = list(FLOWERS) + list(POLES)
        mf_on = (
            self.last_result.get("midfieldEnabled", self.midfield_enabled.get())
            if "error" not in self.last_result
            else self.midfield_enabled.get()
        )
        if mf_on:
            obstacles.extend(MIDFIELD_LINES)

        for (x1, x2, y1, y2) in obstacles:
            dx = max(x1 - x, 0.0, x - x2)
            dy = max(y1 - y, 0.0, y - y2)
            dist = math.hypot(dx, dy)
            if dist < min_dist:
                min_dist = dist

        return min_dist - ROBOT_RADIUS

    def _cancel_simulation(self):
        self.simulating = False
        if self._sim_after_id is not None:
            self.root.after_cancel(self._sim_after_id)
            self._sim_after_id = None

    def _on_slider_interact(self, _event=None):
        if str(self.scrub_slider["state"]) == "disabled" or not self.sim_path:
            return
        self._cancel_simulation()
        if not self._sync_pending:
            self._sync_pending = True
            self.root.after_idle(self._sync_from_slider)

    def _sync_from_slider(self):
        self._sync_pending = False
        if str(self.scrub_slider["state"]) == "disabled" or not self.sim_path:
            return
        idx = max(0, min(len(self.sim_path) - 1, int(float(self.scrub_slider.get()))))
        self.sim_index = idx
        self.draw(sim_state=self.sim_path[idx])

    def request_update(self):
        self.draw()
        req_tuple = (
            self.robot_pos[0], self.robot_pos[1],
            self.ball_pos[0], self.ball_pos[1],
            1 if self.midfield_enabled.get() else 0,
            1 if self.is_red_alliance.get() else 0,
        )
        with self._lock:
            self._pending_req = req_tuple
        self._req_event.set()

    def _network_worker(self):
        while self._running:
            self._req_event.wait()
            self._req_event.clear()
            if not self._running:
                break

            with self._lock:
                req_tuple = self._pending_req
                self._pending_req = None

            if req_tuple is None:
                continue

            result = self.fetch_real_path(*req_tuple)
            if self._running:
                self.root.after(0, self._apply_result, result)

    def _apply_result(self, result):
        self.last_result = result
        if not self.simulating:
            if "error" not in result and result.get("safe", False):
                pts = self.parse_weaver_points(result.get("weaverDebug", ""))
                self.sim_path = self.generate_path_points(pts, result)
                if len(self.sim_path) > 1:
                    self.scrub_slider.config(state="normal", to=len(self.sim_path) - 1)
                    self.scrub_slider.set(0)
                else:
                    self.scrub_slider.config(state="disabled")
            else:
                self.sim_path = []
                self.scrub_slider.config(state="disabled")
            self.draw()

    def fetch_real_path(self, rx, ry, bx, by, mf, a):
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
                s.settimeout(1.0)
                s.connect(("localhost", 5005))
                req = f"{rx},{ry},{bx},{by},{mf},{a}\n"
                s.sendall(req.encode("utf-8"))
                chunks = []
                while True:
                    chunk = s.recv(16384)
                    if not chunk:
                        break
                    chunks.append(chunk)
                    if b"\n" in chunk:
                        break
                data = b"".join(chunks).decode("utf-8").strip()
                if not data:
                    return {"error": "Empty response"}
                return json.loads(data)
        except Exception as e:
            return {"error": str(e)}

    def parse_weaver_points(self, debug_str):
        pts = []
        if not debug_str:
            return pts
        blocks = re.findall(r"controlPoints=\[(.*?)\]", debug_str)
        num_pat = r"[-+]?\d+(?:\.\d+)?(?:[eE][-+]?\d+)?"
        for block in blocks:
            for pt_match in re.finditer(rf"Point\(x=({num_pat}),\s*y=({num_pat})", block):
                pts.append((float(pt_match.group(1)), float(pt_match.group(2))))
        return pts

    def generate_path_points(self, pts, result):
        path = []

        if pts:
            rx, ry = self.robot_pos[0], self.robot_pos[1]
            dist = math.hypot(pts[0][0] - rx, pts[0][1] - ry)
            if dist > 1.0:
                h = math.atan2(pts[0][1] - ry, pts[0][0] - rx)
                steps = int(dist * 2)
                for i in range(steps):
                    t = i / steps
                    path.append((rx + t * (pts[0][0] - rx), ry + t * (pts[0][1] - ry), h))

        if len(pts) >= 4 and (len(pts) - 1) % 3 == 0:
            for c in range((len(pts) - 1) // 3):
                idx = c * 3
                p0, p1, p2, p3 = pts[idx], pts[idx + 1], pts[idx + 2], pts[idx + 3]
                for i in range(25):
                    t = i / 25
                    u = 1 - t
                    x = u**3 * p0[0] + 3 * u**2 * t * p1[0] + 3 * u * t**2 * p2[0] + t**3 * p3[0]
                    y = u**3 * p0[1] + 3 * u**2 * t * p1[1] + 3 * u * t**2 * p2[1] + t**3 * p3[1]
                    dx = 3 * u**2 * (p1[0] - p0[0]) + 6 * u * t * (p2[0] - p1[0]) + 3 * t**2 * (p3[0] - p2[0])
                    dy = 3 * u**2 * (p1[1] - p0[1]) + 6 * u * t * (p2[1] - p1[1]) + 3 * t**2 * (p3[1] - p2[1])
                    path.append((x, y, math.atan2(dy, dx)))
            path.append((pts[-1][0], pts[-1][1], path[-1][2] if path else 0))

        elif len(pts) >= 2:
            for i in range(len(pts) - 1):
                p0, p1 = pts[i], pts[i + 1]
                h = math.atan2(p1[1] - p0[1], p1[0] - p0[0])
                for j in range(15):
                    t = j / 15
                    path.append((p0[0] + t * (p1[0] - p0[0]), p0[1] + t * (p1[1] - p0[1]), h))
            path.append((pts[-1][0], pts[-1][1], path[-1][2] if path else 0))

        if result.get("needsSweep", False) and all(k in result for k in ("stage", "control", "sweep", "creep")):
            sx, sy = result["stage"]
            cx, cy = result["control"]
            swx, swy = result["sweep"]
            crx, cry = result["creep"]

            sweep_heading = math.atan2(cry - swy, crx - swx)
            for i in range(20):
                t = i / 20
                u = 1 - t
                x = u**2 * sx + 2 * u * t * cx + t**2 * swx
                y = u**2 * sy + 2 * u * t * cy + t**2 * swy
                path.append((x, y, sweep_heading))

            for i in range(10):
                t = i / 10
                path.append((swx + t * (crx - swx), swy + t * (cry - swy), sweep_heading))
            path.append((crx, cry, sweep_heading))

        elif result.get("needsCreep", False) and "stage" in result and "creep" in result:
            sx, sy = result["stage"]
            cx, cy = result["creep"]
            h = math.atan2(cy - sy, cx - sx)
            for i in range(15):
                t = i / 15
                path.append((sx + t * (cx - sx), sy + t * (cy - sy), h))
            path.append((cx, cy, h))

        return path

    def start_simulation(self):
        if "error" in self.last_result or not self.last_result.get("safe", False):
            return
        if self.simulating:
            self._cancel_simulation()
        pts = self.parse_weaver_points(self.last_result.get("weaverDebug", ""))
        self.sim_path = self.generate_path_points(pts, self.last_result)
        if not self.sim_path:
            return

        if len(self.sim_path) > 1:
            self.scrub_slider.config(state="normal", to=len(self.sim_path) - 1)
            self.scrub_slider.set(0)

        self.simulating = True
        self.sim_index = 0
        self.sim_step()

    def sim_step(self):
        self._sim_after_id = None
        if not self.simulating or self.sim_index >= len(self.sim_path):
            self.simulating = False
            self.draw()
            return

        self.scrub_slider.set(self.sim_index)
        self.draw(sim_state=self.sim_path[self.sim_index])
        self.sim_index += 1
        self._sim_after_id = self.root.after(30, self.sim_step)

    def draw_bezier(self, p0, p1, p2, p3):
        for i in range(20):
            t1, t2 = i / 20, (i + 1) / 20

            def bez(t):
                u = 1 - t
                return self.to_canvas(
                    u**3 * p0[0] + 3 * u**2 * t * p1[0] + 3 * u * t**2 * p2[0] + t**3 * p3[0],
                    u**3 * p0[1] + 3 * u**2 * t * p1[1] + 3 * u * t**2 * p2[1] + t**3 * p3[1]
                )

            x1, y1 = bez(t1)
            x2, y2 = bez(t2)
            self.canvas.create_line(x1, y1, x2, y2, fill="magenta", width=3)

    def draw_quadratic_bezier(self, p0, p1, p2, color="yellow"):
        for i in range(20):
            t1, t2 = i / 20, (i + 1) / 20

            def bez(t):
                u = 1 - t
                return self.to_canvas(
                    u**2 * p0[0] + 2 * u * t * p1[0] + t**2 * p2[0],
                    u**2 * p0[1] + 2 * u * t * p1[1] + t**2 * p2[1]
                )

            x1, y1 = bez(t1)
            x2, y2 = bez(t2)
            self.canvas.create_line(x1, y1, x2, y2, fill=color, width=3, dash=(4, 4))

    def draw_robot(self, x, y, heading):
        cx, cy = self.to_canvas(x, y)
        hl = ROBOT_HALF_LENGTH * self.scale
        hw = ROBOT_HALF_WIDTH * self.scale
        corners = [(hl, -hw), (-hl, -hw), (-hl, hw), (hl, hw)]
        cos_h = math.cos(heading)
        sin_h = math.sin(heading)

        rotated_corners = []
        for dx, dy in corners:
            rotated_corners.extend([
                cx + (dx * cos_h - dy * sin_h),
                cy - (dx * sin_h + dy * cos_h)
            ])

        self.canvas.create_polygon(rotated_corners, fill="green", outline="lime", width=2)
        fx, fy = self.to_canvas(x + ROBOT_HALF_LENGTH * cos_h, y + ROBOT_HALF_LENGTH * sin_h)
        self.canvas.create_line(cx, cy, fx, fy, fill="white", width=2)

    def draw(self, sim_state=None):
        is_red = self.is_red_alliance.get()
        a_txt = "RED" if is_red else "BLUE"
        a_col = "#ff4444" if is_red else "#4444ff"

        self.alliance_cb.config(text=f"Alliance: {a_txt}  [Key: A]", fg=a_col, activeforeground=a_col)
        self.canvas.delete("all")

        for i in range(0, int(FIELD_SIZE), 24):
            x, _ = self.to_canvas(i, 0)
            _, y = self.to_canvas(0, i)
            self.canvas.create_line(x, 0, x, self.canvas_size, fill="#3b3b3b")
            self.canvas.create_line(0, y, self.canvas_size, y, fill="#3b3b3b")

        result = self.last_result
        mf_on = result.get("midfieldEnabled", self.midfield_enabled.get()) if "error" not in result else self.midfield_enabled.get()
        self.midfield_badge.config(text="ON" if mf_on else "OFF", fg="#ff9800" if mf_on else "#888888")

        for obs_list in [FLOWERS, POLES]:
            for (x1, x2, y1, y2) in obs_list:
                cx1, cy1 = self.to_canvas(x1, y2)
                cx2, cy2 = self.to_canvas(x2, y1)
                self.canvas.create_rectangle(cx1, cy1, cx2, cy2, fill="gray", outline="")

        for (x1, x2, y1, y2) in MIDFIELD_LINES:
            cx1, cy1 = self.to_canvas(x1, y2)
            cx2, cy2 = self.to_canvas(x2, y1)
            if mf_on:
                px1, py1 = self.to_canvas(max(0.0, x1 - LINE_STAGE_CLEAR), y2 + LINE_STAGE_CLEAR)
                px2, py2 = self.to_canvas(min(FIELD_SIZE, x2 + LINE_STAGE_CLEAR), y1 - LINE_STAGE_CLEAR)
                self.canvas.create_rectangle(px1, py1, px2, py2, outline="#ff9800", dash=(4, 4))
                self.canvas.create_rectangle(cx1, cy1, cx2, cy2, fill="#ff9800", outline="")
            else:
                self.canvas.create_rectangle(cx1, cy1, cx2, cy2, outline="#555555", dash=(2, 4))

        if "error" in result:
            self.canvas.create_text(10, 10, anchor="nw", text="[!] START JAVA SERVER IN ANDROID STUDIO", fill="red", font=("Arial", 16, "bold"))
        elif result.get("safe", False):
            self.canvas.create_text(
                10, 10, anchor="nw",
                text=f"Status: SAFE | Midfield: {'ON' if mf_on else 'OFF'} | {a_txt}",
                fill="lightgreen", font=("Arial", 14, "bold")
            )

            pts = self.parse_weaver_points(result.get("weaverDebug", ""))

            if pts:
                dist = math.hypot(pts[0][0] - self.robot_pos[0], pts[0][1] - self.robot_pos[1])
                if dist > 1.0:
                    rx_canvas, ry_canvas = self.to_canvas(self.robot_pos[0], self.robot_pos[1])
                    ex_canvas, ey_canvas = self.to_canvas(pts[0][0], pts[0][1])
                    self.canvas.create_line(rx_canvas, ry_canvas, ex_canvas, ey_canvas, fill="orange", width=3, dash=(4, 4))

            if len(pts) >= 4 and (len(pts) - 1) % 3 == 0:
                for c in range((len(pts) - 1) // 3):
                    idx = c * 3
                    self.draw_bezier(pts[idx], pts[idx + 1], pts[idx + 2], pts[idx + 3])
            elif len(pts) >= 2:
                for i in range(len(pts) - 1):
                    cx1, cy1 = self.to_canvas(pts[i][0], pts[i][1])
                    cx2, cy2 = self.to_canvas(pts[i + 1][0], pts[i + 1][1])
                    self.canvas.create_line(cx1, cy1, cx2, cy2, fill="magenta", width=3)

            if "stage" in result:
                sx, sy = self.to_canvas(result["stage"][0], result["stage"][1])
                r = ROBOT_RADIUS * self.scale
                self.canvas.create_oval(sx - r, sy - r, sx + r, sy + r, outline="white", dash=(2, 2))

                if result.get("needsSweep", False) and "control" in result and "sweep" in result and "creep" in result:
                    self.draw_quadratic_bezier(result["stage"], result["control"], result["sweep"], color="yellow")
                    sw_x, sw_y = self.to_canvas(result["sweep"][0], result["sweep"][1])
                    cr_x, cr_y = self.to_canvas(result["creep"][0], result["creep"][1])
                    self.canvas.create_line(sw_x, sw_y, cr_x, cr_y, fill="cyan", width=3, dash=(4, 4))
                elif result.get("needsCreep", False) and "creep" in result:
                    cr_x, cr_y = self.to_canvas(result["creep"][0], result["creep"][1])
                    self.canvas.create_line(sx, sy, cr_x, cr_y, fill="cyan", width=3, dash=(4, 4))
        else:
            err = result.get("lastError", "no error reported")
            self.canvas.create_text(
                10, 10, anchor="nw",
                text=f"Status: UNSAFE | {err} | Midfield: {'ON' if mf_on else 'OFF'} | {a_txt}",
                fill="red", font=("Arial", 13, "bold")
            )

        bx, by = self.to_canvas(self.ball_pos[0], self.ball_pos[1])
        br = 2.5 * self.scale
        self.canvas.create_oval(bx - br, by - br, bx + br, by + br, fill="yellow")

        if sim_state:
            rx, ry, rh = sim_state[0], sim_state[1], sim_state[2]
        else:
            rx, ry, rh = self.robot_pos[0], self.robot_pos[1], 0.0

        self.draw_robot(rx, ry, rh)
        clearance = self.get_clearance(rx, ry)
        color = "lime" if clearance > 0 else "#ff4444"
        self.pos_label.config(text=f"Pos: ({rx:.1f}, {ry:.1f}) | {math.degrees(rh):.0f}°")
        self.clearance_label.config(text=f"Clearance: {clearance:.2f} in", fg=color)

    def on_press(self, event):
        self._cancel_simulation()
        fx, fy = event.x / self.scale, (self.canvas_size - event.y) / self.scale
        if math.hypot(fx - self.robot_pos[0], fy - self.robot_pos[1]) < ROBOT_RADIUS:
            self.dragging = "robot"
        elif math.hypot(fx - self.ball_pos[0], fy - self.ball_pos[1]) < 10.0:
            self.dragging = "ball"

    def on_drag(self, event):
        if self.dragging:
            fx = max(0, min(FIELD_SIZE, event.x / self.scale))
            fy = max(0, min(FIELD_SIZE, (self.canvas_size - event.y) / self.scale))
            if self.dragging == "robot":
                self.robot_pos = [fx, fy]
            elif self.dragging == "ball":
                self.ball_pos = [fx, fy]
            self.request_update()

    def on_release(self, _event):
        self.dragging = None

if __name__ == "__main__":
    root = tk.Tk()
    app = PedroSocketVisualizer(root)
    root.mainloop()