import tkinter as tk
import socket
import json
import math
import threading

FIELD_SIZE = 141.5
FIELD_CENTER = FIELD_SIZE / 2.0
ROBOT_HALF_LENGTH = 8.5
ROBOT_HALF_WIDTH = 7.23
# FIX: Use the true corner radius for dynamic clearances
ROBOT_CORNER_RADIUS = math.hypot(ROBOT_HALF_LENGTH, ROBOT_HALF_WIDTH)
LINE_SAFETY = 0.34
LINE_STAGE_CLEAR = ROBOT_CORNER_RADIUS + LINE_SAFETY

FLOWERS = [
    (94.75 - 1.875, 94.75 + 1.875, 0, 3.5),
    (46.75 - 1.875, 46.75 + 1.875, FIELD_SIZE - 3.5, FIELD_SIZE),
    (0, 3.5, 46.75 - 1.875, 46.75 + 1.875),
    (FIELD_SIZE - 3.5, FIELD_SIZE, 94.75 - 1.875, 94.75 + 1.875)
]

POLES = [
    (FIELD_CENTER - 24.73, FIELD_CENTER - 24.73 + 2.0, FIELD_CENTER - 19.475, FIELD_CENTER + 19.475),
    (FIELD_CENTER + 24.73 - 2.0, FIELD_CENTER + 24.73, FIELD_CENTER - 19.475, FIELD_CENTER + 19.475)
]

# FIX: Increased line thickness visual to match Java configuration
MIDFIELD_LINES = [
    (FIELD_CENTER - 0.5, FIELD_CENTER + 0.5, 0.0, FIELD_SIZE)
]

class PedroSocketVisualizer:
    def __init__(self, root):
        self.root = root
        self.root.title("PedroPathing TRUE Weaver Visualizer (Dumb Terminal)")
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

        self.midfield_cb = tk.Checkbutton(controls, text="Midfield Active [Key: M]", variable=self.midfield_enabled, command=self.request_update, bg="#1e1e1e", fg="white", selectcolor="#2b2b2b", activebackground="#1e1e1e", activeforeground="white", font=("Arial", 11, "bold"))
        self.midfield_cb.pack(side="left")

        self.sim_btn = tk.Button(controls, text="▶ Simulate Path", command=self.start_simulation, bg="#3b3b3b", fg="white", activebackground="#4b4b4b", font=("Arial", 11, "bold"))
        self.sim_btn.pack(side="left", padx=20)

        self.alliance_cb = tk.Checkbutton(controls, text="Alliance: RED [Key: A]", variable=self.is_red_alliance, command=self.request_update, bg="#1e1e1e", fg="#ff4444", selectcolor="#2b2b2b", activebackground="#1e1e1e", activeforeground="#ff4444", font=("Arial", 11, "bold"))
        self.alliance_cb.pack(side="right", padx=(20, 0))

        sim_controls = tk.Frame(root, bg="#1e1e1e")
        sim_controls.pack(fill="x", padx=10, pady=(6, 0))

        self.scrub_slider = tk.Scale(sim_controls, from_=0, to=100, orient="horizontal", showvalue=False, bg="#1e1e1e", fg="white", troughcolor="#3b3b3b", highlightthickness=0)
        self.scrub_slider.pack(side="left", fill="x", expand=True, padx=(0, 12))
        self.scrub_slider.config(state="disabled")

        self.scrub_slider.bind("<ButtonRelease-1>", self._on_slider_interact)
        self.scrub_slider.bind("<B1-Motion>", self._on_slider_interact)

        self.pos_label = tk.Label(sim_controls, text="Pos: (--, --) | --°", bg="#1e1e1e", fg="#cccccc", font=("Arial", 11, "bold"), width=22, anchor="w")
        self.pos_label.pack(side="left", padx=(0, 8))

        self.clearance_label = tk.Label(sim_controls, text="Clearance: -- in", bg="#1e1e1e", fg="lime", font=("Arial", 11, "bold"), width=18, anchor="w")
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

        self.request_update()

    def toggle_midfield(self, _event=None):
        self.midfield_enabled.set(not self.midfield_enabled.get())
        self.request_update()

    def toggle_alliance(self, _event=None):
        self.is_red_alliance.set(not self.is_red_alliance.get())
        self.request_update()

    def to_canvas(self, x, y):
        return x * self.scale, self.canvas_size - (y * self.scale)

    def get_clearance(self, x, y):
        min_dist = float("inf")
        obstacles = list(FLOWERS) + list(POLES)
        mf_on = self.last_result.get("midfieldEnabled", self.midfield_enabled.get())
        if mf_on: obstacles.extend(MIDFIELD_LINES)
        for (x1, x2, y1, y2) in obstacles:
            dist = math.hypot(max(x1 - x, 0.0, x - x2), max(y1 - y, 0.0, y - y2))
            if dist < min_dist: min_dist = dist
        # FIX: Check robot's clearance using the true bounding circle
        return min_dist - ROBOT_CORNER_RADIUS

    def request_update(self):
        self.draw()
        req_tuple = (self.robot_pos[0], self.robot_pos[1], self.ball_pos[0], self.ball_pos[1], 1 if self.midfield_enabled.get() else 0, 1 if self.is_red_alliance.get() else 0)
        with self._lock: self._pending_req = req_tuple
        self._req_event.set()

    def _network_worker(self):
        while self._running:
            self._req_event.wait()
            self._req_event.clear()
            with self._lock:
                req_tuple = self._pending_req
                self._pending_req = None
            if req_tuple:
                result = self.fetch_real_path(*req_tuple)
                if self._running: self.root.after(0, self._apply_result, result)

    def _apply_result(self, result):
        self.last_result = result
        if not self.simulating:
            if "error" not in result and result.get("safe", False):
                self.sim_path = []
                render_paths = result.get("renderPaths", [])
                for p in render_paths:
                    self.sim_path.extend(p.get("frames", []))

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
                s.sendall(f"{rx},{ry},{bx},{by},{mf},{a}\n".encode("utf-8"))
                chunks = []
                while True:
                    chunk = s.recv(16384)
                    if not chunk: break
                    chunks.append(chunk)
                    if b"\n" in chunk: break
                return json.loads(b"".join(chunks).decode("utf-8").strip())
        except Exception as e:
            return {"error": str(e)}

    def _cancel_simulation(self):
        self.simulating = False
        if self._sim_after_id: self.root.after_cancel(self._sim_after_id); self._sim_after_id = None

    def _on_slider_interact(self, _event=None):
        if str(self.scrub_slider["state"]) == "disabled" or not self.sim_path: return
        self._cancel_simulation()
        self.sim_index = max(0, min(len(self.sim_path) - 1, int(float(self.scrub_slider.get()))))
        self.draw(sim_state=self.sim_path[self.sim_index])

    def start_simulation(self):
        if "error" in self.last_result or not self.last_result.get("safe", False) or not self.sim_path: return
        self._cancel_simulation()
        self.simulating = True
        self.sim_index = 0
        self.sim_step()

    def sim_step(self):
        if not self.simulating or self.sim_index >= len(self.sim_path):
            self.simulating = False; self.draw(); return
        self.scrub_slider.set(self.sim_index)
        self.draw(sim_state=self.sim_path[self.sim_index])
        self.sim_index += 1
        self._sim_after_id = self.root.after(30, self.sim_step)

    def draw_robot(self, x, y, heading):
        cx, cy = self.to_canvas(x, y)
        hl, hw = ROBOT_HALF_LENGTH * self.scale, ROBOT_HALF_WIDTH * self.scale
        cos_h, sin_h = math.cos(heading), math.sin(heading)
        corners = []
        for dx, dy in [(hl, -hw), (-hl, -hw), (-hl, hw), (hl, hw)]:
            corners.extend([cx + (dx * cos_h - dy * sin_h), cy - (dx * sin_h + dy * cos_h)])
        self.canvas.create_polygon(corners, fill="green", outline="lime", width=2)

        # Add visual circle representing the true clearance corner radius
        self.canvas.create_oval(cx - ROBOT_CORNER_RADIUS*self.scale, cy - ROBOT_CORNER_RADIUS*self.scale, cx + ROBOT_CORNER_RADIUS*self.scale, cy + ROBOT_CORNER_RADIUS*self.scale, outline="#00aa00", dash=(2, 4))

        self.canvas.create_line(cx, cy, self.to_canvas(x + ROBOT_HALF_LENGTH * cos_h, y + ROBOT_HALF_LENGTH * sin_h), fill="white", width=2)

    def draw(self, sim_state=None):
        self.canvas.delete("all")

        is_red = self.is_red_alliance.get()
        a_col = "#ff4444" if is_red else "#4444ff"
        self.alliance_cb.config(text=f"Alliance: {'RED' if is_red else 'BLUE'} [Key: A]", fg=a_col, activeforeground=a_col)

        for i in range(0, int(FIELD_SIZE), 24):
            self.canvas.create_line(self.to_canvas(i, 0)[0], 0, self.to_canvas(i, 0)[0], self.canvas_size, fill="#3b3b3b")
            self.canvas.create_line(0, self.to_canvas(0, i)[1], self.canvas_size, self.to_canvas(0, i)[1], fill="#3b3b3b")

        mf_on = self.last_result.get("midfieldEnabled", self.midfield_enabled.get())

        for obs in [FLOWERS, POLES]:
            for (x1, x2, y1, y2) in obs:
                self.canvas.create_rectangle(*self.to_canvas(x1, y2), *self.to_canvas(x2, y1), fill="gray", outline="")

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

        if self.last_result.get("safe", False):
            render_paths = self.last_result.get("renderPaths", [])
            for path_obj in render_paths:
                color = path_obj.get("color", "white")
                frames = path_obj.get("frames", [])
                if len(frames) > 1:
                    for i in range(len(frames) - 1):
                        x1, y1 = self.to_canvas(frames[i][0], frames[i][1])
                        x2, y2 = self.to_canvas(frames[i+1][0], frames[i+1][1])
                        self.canvas.create_line(x1, y1, x2, y2, fill=color, width=2)

        bx, by = self.to_canvas(self.ball_pos[0], self.ball_pos[1])
        self.canvas.create_oval(bx - 12, by - 12, bx + 12, by + 12, fill="yellow")

        if sim_state:
            rx, ry, rh = sim_state[0], sim_state[1], sim_state[2]
        else:
            rx, ry, rh = self.robot_pos[0], self.robot_pos[1], self.last_result.get("startHeading", 0.0)

        self.draw_robot(rx, ry, rh)

        clearance = self.get_clearance(rx, ry)
        self.pos_label.config(text=f"Pos: ({rx:.1f}, {ry:.1f}) | {math.degrees(rh):.0f}°")
        self.clearance_label.config(text=f"Clearance: {clearance:.2f} in", fg="lime" if clearance > 0 else "red")

    def on_press(self, event):
        self._cancel_simulation()
        fx, fy = event.x / self.scale, (self.canvas_size - event.y) / self.scale
        if math.hypot(fx - self.robot_pos[0], fy - self.robot_pos[1]) < ROBOT_CORNER_RADIUS: self.dragging = "robot"
        elif math.hypot(fx - self.ball_pos[0], fy - self.ball_pos[1]) < 10.0: self.dragging = "ball"

    def on_drag(self, event):
        if self.dragging:
            fx, fy = max(0, min(FIELD_SIZE, event.x / self.scale)), max(0, min(FIELD_SIZE, (self.canvas_size - event.y) / self.scale))
            if self.dragging == "robot": self.robot_pos = [fx, fy]
            elif self.dragging == "ball": self.ball_pos = [fx, fy]
            self.request_update()

    def on_release(self, event): self.dragging = None

if __name__ == "__main__":
    root = tk.Tk()
    app = PedroSocketVisualizer(root)
    root.mainloop()