"""
robot_gui.py
3DOF Industrial Robot Arm Controller
Config loaded from: roboto_config.yaml

Layout:
  Left  (73%): 3D robot visualization
  Right (27%): Joint angles display, End-Effector XYZ, sliders, mode toggle
  Bottom left: DH config table

Requirements:
  pip install matplotlib numpy pyyaml pyserial
"""

import numpy as np
import matplotlib.pyplot as plt
import yaml
from matplotlib.widgets import Slider, Button
import matplotlib.patches as mpatches
from arduinoMaster import ArduinoMaster

from utils import *





# ==============================================================================
# 1. LOAD ROBOT CONFIG FROM YAML
# ==============================================================================

def load_config(path="roboto_config.yaml"):
    """Load YAML file and return config dict."""
    with open(path, "r", encoding="utf-8") as f:
        return yaml.safe_load(f)

def parse_dh(config):
    """
    Extract DH parameter list from config.
    Returns list of dicts: [{name, a, alpha, d, offset}, ...]
    """
    params = []
    for joint in config["robot"]["dh_parameters"]:
        params.append({
            "name":   joint["joint"],
            "a":      joint["a"],
            "alpha":  joint["alpha"],
            "d":      joint["d"],
            "offset": joint["offset"],
        })
    return params

# ==============================================================================
# 2. FORWARD KINEMATICS (Standard DH Convention)
# ==============================================================================

def dh_matrix(a, alpha, d, theta):
    """
    Compute the 4x4 homogeneous transform using standard DH parameters.
    theta: joint angle in radians
    """
    ct, st = np.cos(theta), np.sin(theta)
    ca, sa = np.cos(alpha), np.sin(alpha)
    return np.array([
        [ct,  -st*ca,   st*sa,  a*ct],
        [st,   ct*ca,  -ct*sa,  a*st],
        [ 0,      sa,      ca,     d],
        [ 0,       0,       0,     1],
    ])

def forward_kinematics(dh_params, joint_angles_deg):
    """
    Compute positions of all frames from base to end-effector.

    Args:
        dh_params: list of DH parameter dicts
        joint_angles_deg: [q1, q2, q3] in degrees

    Returns:
        points: list of [x, y, z] for each frame origin
        T: final 4x4 transformation matrix
    """
    T = np.eye(4)
    points = [[0.0, 0.0, 0.0]]  # Base frame origin

    for param, angle_deg in zip(dh_params, joint_angles_deg):
        theta = np.deg2rad(angle_deg) + param["offset"]
        T = T @ dh_matrix(param["a"], param["alpha"], param["d"], theta)
        points.append(T[:3, 3].tolist())

    return points, T



class RobotGUI:

    # Colors
    LINK_COLORS = ["#E74C3C", "#2ECC71", "#3498DB"]  # Red / Green / Blue
    JOINT_COLOR = "#F39C12"   # Orange
    BASE_COLOR  = "#95A5A6"   # Grey
    BG_DARK     = "#1A1A2E"
    BG_PANEL    = "#16213E"
    BG_PLOT     = "#0D0D1A"

    GRIPPER_COLOR = "#9B59B6"

    GRIPPER_OPEN_MIN_DEG = 0.0
    GRIPPER_OPEN_MAX_DEG = 180.0
    GRIPPER_RADIUS_MIN_M = 0.0
    GRIPPER_RADIUS_MAX_M = 0.05

    def __init__(self, config_path="roboto_config.yaml"):
        cfg = load_config(config_path)
        self.dh_params   = parse_dh(cfg)
        self.robot_name  = cfg["robot"]["name"]
        self.joint_names = [p["name"] for p in self.dh_params]

        # self.manual_angles = list(ANGLE_ANCHOR_A)  # Start sliders at Anchor A angles
        self.manual_angles = [
            float(np.clip(ANGLE_ANCHOR_A[i], SLIDER_MIN[i], SLIDER_MAX[i])) 
            for i in range(4)
]
        self.mode = "manual"   # "manual" or "master"
    
        self.manual_command_changed = True

        self.arduino = ArduinoMaster()
        self.arduino.start()

        self._build_figure()

        # Refresh UI at ~10 Hz
        self._timer = self.fig.canvas.new_timer(interval=100)
        self._timer.add_callback(self._update_display)
        self._timer.start()

    # ── Figure layout ─────────────────────────────────────────────────────────

    def _build_figure(self):
        """
        Create the figure and place all axes manually using figure coordinates.
        Coordinates: [left, bottom, width, height]  (all in 0-1 range)
        """
        # self.fig = plt.figure(figsize=(15, 8), facecolor=self.BG_DARK)
        # self.fig.canvas.manager.set_window_title(
        #     f"Robot Controller – {self.robot_name}"
        # )

        self.fig = plt.figure(figsize=(15, 8), facecolor=self.BG_DARK)
        self.fig.canvas.manager.set_window_title(
            f"Robot Controller – {self.robot_name}"
        )

        manager = plt.get_current_fig_manager()
        manager.full_screen_toggle()

        # ── 3D Robot visualization (left 70%, upper 77%) ─────────────────────
        self.ax3d = self.fig.add_axes(
            [0.02, 0.22, 0.67, 0.75],
            projection="3d",
            facecolor=self.BG_PLOT,
        )
        self._style_3d_axes()

        # ── DH table (bottom left, below 3D plot) ─────────────────────────────
        self.ax_table = self.fig.add_axes(
            [0.02, 0.01, 0.67, 0.17],
            facecolor=self.BG_PANEL,
        )
        self.ax_table.axis("off")
        self.ax_table.set_title(
            "DH Parameters (current configuration)",
            color="#AAB7B8", fontsize=8.5, pad=4, loc="left",
        )
        self.txt_table = self.ax_table.text(
            0.01, 0.82, "",
            color="#AAD4F5", fontsize=8, va="top", family="monospace",
            transform=self.ax_table.transAxes,
        )

        # ── Right panel: joint info (top-right) ───────────────────────────────
        self.ax_info = self.fig.add_axes(
            [0.72, 0.70, 0.26, 0.27],
            facecolor=self.BG_PANEL,
        )
        self.ax_info.axis("off")
        self.ax_info.set_title(
            "Joint Angles & End-Effector",
            color="#AAB7B8", fontsize=8.5, pad=6, loc="left",
        )
        self.txt_info = self.ax_info.text(
            0.04, 0.90, "",
            color="#F0F0F0", fontsize=8.5, va="top", family="monospace",
            transform=self.ax_info.transAxes,
        )

        # ── Sliders (right panel, middle) ─────────────────────────────────────
        # Label above sliders
        # self.fig.text(
        #     0.722, 0.682, "Manual Joint Control  [0 – 180 deg]",
        #     color="#AAB7B8", fontsize=8, va="bottom",
        # )

        # slider_defs = [
        #     # [left, bottom, width, height], label, color
        #     ([0.737, 0.615, 0.225, 0.028], "J1", "#E74C3C"),
        #     ([0.737, 0.495, 0.225, 0.028], "J2", "#2ECC71"),
        #     ([0.737, 0.375, 0.225, 0.028], "J3", "#3498DB"),
        #     ([0.737, 0.255, 0.225, 0.028], "J4", "#9B59B6"),
        # ]               

        slider_defs = [
            ([0.737, 0.645, 0.225, 0.028], "J1", "#E74C3C"),
            ([0.737, 0.535, 0.225, 0.028], "J2", "#2ECC71"),
            ([0.737, 0.425, 0.225, 0.028], "J3", "#3498DB"),
            ([0.737, 0.315, 0.225, 0.028], "J4", "#9B59B6"),
        ]

        self.sliders = []
        for i, (pos, label, color) in enumerate(slider_defs):
            ax_sl = self.fig.add_axes(pos, facecolor="#0D1B2A")
            sl = Slider(
                ax_sl, label,
                valmin=SLIDER_MIN[i],
                valmax=SLIDER_MAX[i],
                valinit=self.manual_angles[i],
                color=color,
                track_color="#2C3E50",
            )
            sl.label.set_color(color)
            sl.label.set_fontsize(9)
            sl.label.set_fontweight("bold")
            sl.valtext.set_color("white")
            sl.valtext.set_fontsize(8.5)
            idx = i
            sl.on_changed(lambda val, j=idx: self._on_slider_change(j, val))
            self.sliders.append(sl)

        # ── Mode toggle button (right panel, bottom) ──────────────────────────
        self.fig.text(
            0.722, 0.295, "Control Mode",
            color="#AAB7B8", fontsize=8, va="bottom",
        )
        ax_btn = self.fig.add_axes(
            [0.737, 0.19, 0.225, 0.095],
            facecolor=self.BG_PANEL,
        )
        self.btn_mode = Button(
            ax_btn, "[ MANUAL ]",
            color="#0D2B0D", hovercolor="#1A4A1A",
        )
        self.btn_mode.label.set_color("#2ECC71")
        self.btn_mode.label.set_fontsize(11)
        self.btn_mode.label.set_fontweight("bold")
        self.btn_mode.on_clicked(self._on_mode_toggle)

        # Small status line under the button
        self.txt_mode_status = self.fig.text(
            0.737, 0.175, "",
            color="#7F8C8D", fontsize=7.5, va="top",
        )

    def _style_3d_axes(self):
        ax = self.ax3d
        ax.set_xlabel("X (m)", color="#AAB7B8", fontsize=8, labelpad=6)
        ax.set_ylabel("Y (m)", color="#AAB7B8", fontsize=8, labelpad=6)
        ax.set_zlabel("Z (m)", color="#AAB7B8", fontsize=8, labelpad=6)
        ax.set_title(
            f"{self.robot_name} - All rights reserved by Group 1 😁",
            color="white", fontsize=10, pad=8,
        )
        ax.tick_params(colors="#AAB7B8", labelsize=7)
        for pane in [ax.xaxis.pane, ax.yaxis.pane, ax.zaxis.pane]:
            pane.fill = False
            pane.set_edgecolor("#2C3E50")
        ax.grid(color="#2C3E50", linestyle="--", linewidth=0.5)

    # ── Callbacks ─────────────────────────────────────────────────────────────

    def _on_slider_change(self, joint_idx, value):
        """Update manual angle when slider is dragged."""
        self.manual_angles[joint_idx] = value
        self.manual_command_changed = True

    def _on_mode_toggle(self, event):
        """Toggle between Manual and Master (Arduino) mode."""
        if self.mode == "manual":
            self.mode = "master"
            self.btn_mode.label.set_text("[ MASTER ]")
            self.btn_mode.label.set_color("#F39C12")
            self.btn_mode.ax.set_facecolor("#2B1A00")
        else:
            self.mode = "manual"
            self.btn_mode.label.set_text("[ MANUAL ]")
            self.btn_mode.label.set_color("#2ECC71")
            self.btn_mode.ax.set_facecolor("#0D2B0D")
            self.manual_command_changed = True  # Ensure GUI angles are sent immediately when switching back to manual

        # Disable sliders in Master mode (Arduino drives the robot)
        for sl in self.sliders:
            sl.set_active(self.mode == "manual")

        self.fig.canvas.draw_idle()

    # ── Robot drawing ─────────────────────────────────────────────────────────

    def _get_current_angles(self):
        """Return active joint angles depending on current mode."""
        if self.mode == "master":
            return self.arduino.get_angles()
        return list(self.manual_angles)

    def _draw_robot(self, angles):
        """Clear and redraw 3D robot arm from current joint angles."""
        ax = self.ax3d
        ax.cla()
        self._style_3d_axes()

        points, T_end = forward_kinematics(self.dh_params, angles)

        # Axis limits based on robot reach
        reach = sum(p["a"] for p in self.dh_params) \
              + max(p["d"] for p in self.dh_params) + 0.15
        ax.set_xlim(-reach, reach)
        ax.set_ylim(-reach, reach)
        ax.set_zlim(0, reach * 1.1)

        # Base disc
        t_circ = np.linspace(0, 2 * np.pi, 20)
        r_base = 0.055
        ax.plot(
            r_base * np.cos(t_circ), r_base * np.sin(t_circ), np.zeros(20),
            color=self.BASE_COLOR, linewidth=2.5,
        )
        # Vertical column up to joint_1
        d0 = self.dh_params[0]["d"]
        ax.plot([0, 0], [0, 0], [0, d0], color=self.BASE_COLOR, linewidth=4)

        # Draw links
        for i in range(len(points) - 1):
            p0, p1 = points[i], points[i + 1]
            color = self.LINK_COLORS[i]
            ax.plot(
                [p0[0], p1[0]], [p0[1], p1[1]], [p0[2], p1[2]],
                color=color, linewidth=5, solid_capstyle="round",
            )

        # Draw joint spheres (all frame origins except the very first base)
        for i in range(1, len(points) - 1):
            ax.scatter(
                *points[i], color=self.JOINT_COLOR,
                s=100, zorder=5, depthshade=False,
            )

        # End-effector star
        ee = points[-1]
        ax.scatter(
            *ee, color="white", s=150, marker="*",
            zorder=6, depthshade=False,
        )

        # End-effector coordinate frame (R=X, G=Y, B=Z)
        axis_len = 0.05
        for col, vec in zip(
            ["#FF5555", "#55FF55", "#5599FF"],
            T_end[:3, :3].T,
        ):
            ax.quiver(
                ee[0], ee[1], ee[2],
                vec[0] * axis_len, vec[1] * axis_len, vec[2] * axis_len,
                color=col, linewidth=2.0,
            )
        # J4 is gripper opening, not arm FK
        grip_angle = angles[3]
        self._draw_gripper_circle(points, grip_angle)

        # Legend
        patches = [
            mpatches.Patch(color=self.LINK_COLORS[i], label=f"Link {i+1}")
            for i in range(3)
        ]
        patches += [
            mpatches.Patch(color=self.JOINT_COLOR, label="Joint"),
            mpatches.Patch(color="white",          label="End-Effector"),
        ]
        # ax.legend(
        #     handles=patches, loc="upper left", fontsize=7.5,
        #     facecolor=self.BG_PANEL, labelcolor="white",
        #     framealpha=0.85, edgecolor="#2C3E50",
        # )

        return ee, T_end
    
    def _gripper_radius_from_angle(self, grip_angle):
        """
        Map J4 from 0..180 deg to 0..0.02 m.
        """
        grip_angle = np.clip(
            grip_angle,
            self.GRIPPER_OPEN_MIN_DEG,
            self.GRIPPER_OPEN_MAX_DEG,
        )

        radius = np.interp(
            grip_angle,
            [GRIPPER_OPEN_MIN_DEG, GRIPPER_OPEN_MAX_DEG],
            [GRIPPER_RADIUS_MIN_M, GRIPPER_RADIUS_MAX_M],
        )

        return float(radius)
    
    def _draw_gripper_circle(self, points, grip_angle):
        """
        Draw a circle centered at the end of link 3.
        The circle plane is perpendicular to the last link direction.
        J4 controls the circle radius.
        """
        if len(points) < 2:
            return

        ee = np.array(points[-1], dtype=float)      # center of the circle
        prev = np.array(points[-2], dtype=float)    # previous point on link 3

        # normal vector of the circle plane = direction of the last link
        normal = ee - prev
        norm = np.linalg.norm(normal)

        if norm < 1e-9:
            return

        normal = normal / norm

        # choose a reference vector not parallel to normal
        ref = np.array([0.0, 0.0, 1.0])
        if abs(np.dot(normal, ref)) > 0.95:
            ref = np.array([0.0, 1.0, 0.0])

        # build two orthonormal vectors in the circle plane
        u = np.cross(normal, ref)
        u_norm = np.linalg.norm(u)
        if u_norm < 1e-9:
            return
        u = u / u_norm

        v = np.cross(normal, u)
        v = v / np.linalg.norm(v)

        radius = self._gripper_radius_from_angle(grip_angle)

        # if fully closed, circle radius is 0 -> no visible circle
        if radius <= 1e-6:
            self.ax3d.scatter(
                ee[0], ee[1], ee[2],
                color=self.GRIPPER_COLOR,
                s=20,
                depthshade=False,
            )
            return

        t = np.linspace(0, 2 * np.pi, 80)

        circle = (
            ee[:, None]
            + radius * np.cos(t)[None, :] * u[:, None]
            + radius * np.sin(t)[None, :] * v[:, None]
        )

        self.ax3d.plot(
            circle[0],
            circle[1],
            circle[2],
            color=self.GRIPPER_COLOR,
            linewidth=2.5,
        )

    # ── Text / data updates ───────────────────────────────────────────────────

    def _update_info_panel(self, angles, ee):
        """Write raw, filtered raw, angles and end-effector XYZ to right panel."""
        raw = self.arduino.get_raw_values()
        filtered = self.arduino.get_filtered_raw_values()

        lines = [
            "Raw -> Filtered -> Angle:",
        ]

        labels = ["J1", "J2", "J3", "Grip"]

        for i in range(4):
            lines.append(
                f"  {labels[i]:<5} "
                f"{raw[i]:7.1f} -> "
                f"{filtered[i]:7.1f} -> "
                f"{angles[i]:7.2f} deg"
            )

        lines += [
            "",
            "Last Arduino ACK:",
            f"  {self.arduino.get_last_ack()}",
            "",
            "End-Effector Position:",
            f"  X = {ee[0]:+.4f} m",
            f"  Y = {ee[1]:+.4f} m",
            f"  Z = {ee[2]:+.4f} m",
        ]

        # lines += [
        #     "",
        #     "End-Effector Position:",
        #     f"  X = {ee[0]:+.4f} m",
        #     f"  Y = {ee[1]:+.4f} m",
        #     f"  Z = {ee[2]:+.4f} m",
        # ]

        self.txt_info.set_text("\n".join(lines))

    def _update_dh_table(self, angles):
        """Write current DH config as a compact table."""
        header = (f"{'Joint':<12} {'a(m)':>7} {'alpha(deg)':>11}"
                  f" {'d(m)':>7} {'theta(deg)':>11}")
        sep = "─" * 52
        rows = [
            f"{p['name']:<12} {p['a']:>7.3f} {np.rad2deg(p['alpha']):>10.2f}°"
            f" {p['d']:>7.3f} {ang:>10.1f}°"
            for p, ang in zip(self.dh_params, angles)
        ]
        self.txt_table.set_text("\n".join([header, sep] + rows))

    def _update_mode_button_status(self):
        """Update the small status line under the mode button."""
        if self.mode == "master":
            self.txt_mode_status.set_text(f"Source: {self.arduino.status}")
        else:
            self.txt_mode_status.set_text("Source: GUI sliders")

    # ── Main update loop ──────────────────────────────────────────────────────

    # def _update_display(self):
    #     """Timer callback: refresh 3D plot and all text fields."""
    #     angles = self._get_current_angles()

    #     if self.mode == "master":
    #         for i, sl in enumerate(self.sliders):
    #             sl.set_val(np.clip(angles[i], SLIDER_MIN[i], SLIDER_MAX[i]))

    #         if self.arduino.has_new_data:
    #             self.arduino.send_command(angles)
    #             self.arduino.clear_new_data_flag()

    #     ee, _ = self._draw_robot(angles)
    #     self._update_info_panel(angles, ee)
    #     self._update_dh_table(angles)
    #     self._update_mode_button_status()

    #     self.fig.canvas.draw_idle()
    def _update_display(self):
        """Timer callback: refresh 3D plot and all text fields."""
        angles = self._get_current_angles()

        if self.mode == "master":
            # Arduino/raw sensor controls the GUI
            for i, sl in enumerate(self.sliders):
                sl.set_val(np.clip(angles[i], SLIDER_MIN[i], SLIDER_MAX[i]))

            if self.arduino.has_new_data:
                self.arduino.send_command(angles)
                self.arduino.clear_new_data_flag()

        else:
            # Manual GUI sliders control Arduino
            if self.manual_command_changed:
                self.arduino.send_command(self.manual_angles)
                self.manual_command_changed = False

        ee, _ = self._draw_robot(angles)
        self._update_info_panel(angles, ee)
        self._update_dh_table(angles)
        self._update_mode_button_status()

        self.fig.canvas.draw_idle()

    def run(self):
        """Show GUI and block until window is closed."""
        plt.show()
        self.arduino.stop()

# ==============================================================================
# 5. ENTRY POINT
# ==============================================================================

if __name__ == "__main__":
    import os, sys

    script_dir = os.path.dirname(os.path.abspath(__file__))
    candidates = [
        "roboto_config.yaml",
        os.path.join(script_dir, "roboto_config.yaml"),
    ]
    config_file = next((p for p in candidates if os.path.exists(p)), None)

    if config_file is None:
        print("[ERROR] roboto_config.yaml not found!")
        print("        Place the YAML file in the same folder as robot_gui.py")
        sys.exit(1)

    print(f"[INFO] Loading config: {config_file}")
    RobotGUI(config_file).run()