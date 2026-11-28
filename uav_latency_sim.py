import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter

# 1. Simulation Parameters (Discrete-Time 100Hz Control Loop)
dt = 0.01
T = 10.0
steps = int(T / dt)
t = np.linspace(0, T, steps)
delay_steps = 26  # 220ms sensor/vision latency (guaranteed phase margin collapse)

y_traj = 0.5 * t
corridor_half_width = 0.8

def simulate(use_smith_predictor=False):
    x, vx = 0.45, 0.0  # Start 0.45m off-center in a +/-0.8m corridor
    x_hist, u_hist = [], []
    meas_buffer = [x] * (delay_steps + 2)
    u_buffer = [0.0] * (delay_steps + 2)
    
    kp, kd = 7.5, 1.2
    crashed_step = None

    for k in range(steps):
        if crashed_step is not None:
            x_hist.append(x_hist[-1])
            u_hist.append(0.0)
            continue

        y_meas = meas_buffer[-delay_steps] + np.random.normal(0, 0.004)
        v_delayed = (meas_buffer[-delay_steps] - meas_buffer[-delay_steps - 1]) / dt

        if use_smith_predictor:
            x_pred = y_meas
            v_pred = v_delayed
            for j in range(delay_steps):
                u_past = u_buffer[-delay_steps + j]
                v_pred += u_past * dt
                x_pred += v_pred * dt
            u = -kp * x_pred - kd * v_pred
        else:
            u = -kp * y_meas - kd * v_delayed

        u = np.clip(u, -6.0, 6.0)
        vx += u * dt
        x += vx * dt

        if abs(x) >= corridor_half_width:
            x = np.sign(x) * corridor_half_width
            crashed_step = k

        meas_buffer.append(x)
        u_buffer.append(u)
        x_hist.append(x)
        u_hist.append(u)

    return np.array(x_hist), np.array(u_hist), crashed_step

np.random.seed(42)
x_base, u_base, crash_idx = simulate(use_smith_predictor=False)
x_comp, u_comp, _ = simulate(use_smith_predictor=True)

# 2. Generate Side-by-Side Animated GIF
fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(10.5, 5.2), dpi=110)
fig.patch.set_facecolor('#111827')

for ax, title in [
    (ax1, "Baseline PD (260ms Vision Delay)\nPhase Margin Collapse -> Wall Collision"),
    (ax2, "Proposed Smith Predictor (260ms Delay)\nDelay-Compensated Corridor Tracking")
]:
    ax.set_facecolor('#1F2937')
    ax.set_xlim(-1.1, 1.1)
    ax.set_ylim(0, 5.0)
    ax.axvline(-corridor_half_width, color='#F87171', linestyle='--', linewidth=1.8)
    ax.axvline(corridor_half_width, color='#F87171', linestyle='--', linewidth=1.8)
    ax.axvline(0, color='#6B7280', linestyle=':', linewidth=1.2)
    ax.set_title(title, color='white', fontsize=10, fontweight='bold', pad=10)
    ax.set_xlabel("Lateral Position X (m)", color='white')
    ax.set_ylabel("Forward Corridor Progress Y (m)", color='white')
    ax.tick_params(colors='white')

line_base, = ax1.plot([], [], color='#EF4444', linewidth=2.5)
dot_base, = ax1.plot([], [], 'o', color='#FCA5A5', markersize=8)
crash_marker, = ax1.plot([], [], 'X', color='#FBBF24', markersize=14, markeredgewidth=2)
crash_text = ax1.text(0, 2.5, "", color='#FBBF24', fontsize=10, fontweight='bold',
                      ha='center', bbox=dict(boxstyle='round,pad=0.3', facecolor='#7F1D1D', edgecolor='#F87171'))

line_comp, = ax2.plot([], [], color='#10B981', linewidth=2.5)
dot_comp, = ax2.plot([], [], 'o', color='#6EE7B7', markersize=8)

frame_indices = np.arange(0, steps, 8)

def update(frame):
    b_end = min(frame, crash_idx) if crash_idx is not None else frame
    line_base.set_data(x_base[:b_end+1], y_traj[:b_end+1])
    dot_base.set_data([x_base[b_end]], [y_traj[b_end]])

    if crash_idx is not None and frame >= crash_idx:
        crash_marker.set_data([x_base[crash_idx]], [y_traj[crash_idx]])
        crash_text.set_text(f"WALL IMPACT @ t={crash_idx*dt:.2f}s")
    else:
        crash_marker.set_data([], [])
        crash_text.set_text("")

    line_comp.set_data(x_comp[:frame+1], y_traj[:frame+1])
    dot_comp.set_data([x_comp[frame]], [y_traj[frame]])
    return line_base, dot_base, crash_marker, crash_text, line_comp, dot_comp

anim = FuncAnimation(fig, update, frames=frame_indices, interval=35, blit=True)
plt.tight_layout()
anim.save("uav_latency_showcase.gif", writer=PillowWriter(fps=25))

if crash_idx is not None:
    print(f"Saved uav_latency_showcase.gif! Baseline crashed at t={crash_idx*dt:.2f}s.")
else:
    print("Saved uav_latency_showcase.gif! Baseline oscillated without wall impact.")
