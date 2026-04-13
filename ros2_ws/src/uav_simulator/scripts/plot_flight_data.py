#!/usr/bin/env python3
import argparse
import os
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from pyulog import ULog
from scipy.interpolate import interp1d

# ---- Registra Axes3D do pip diretamente no registry do matplotlib ----
# O mpl_toolkits é um namespace package e mescla sistema+pip;
# o sistema (apt 3.5) sempre vence. Solucão: exec() do axes3d.py do pip.
_HAS_3D = False
try:
    import sys as _sys, types as _types, importlib as _imp
    _pip_mplot3d = os.path.expanduser(
        '~/.local/lib/python3.10/site-packages/mpl_toolkits/mplot3d')
    # Cria modulos falsos para mpl_toolkits.mplot3d e submods necessarios
    for _name in ['mpl_toolkits', 'mpl_toolkits.mplot3d',
                  'mpl_toolkits.mplot3d.axes3d', 'mpl_toolkits.mplot3d.proj3d',
                  'mpl_toolkits.mplot3d.art3d', 'mpl_toolkits.mplot3d.axis3d']:
        if _name not in _sys.modules:
            _sys.modules[_name] = _types.ModuleType(_name)
    # Carrega cada submodulo do pip em ordem de depêndencia
    for _fname in ['proj3d.py', 'art3d.py', 'axis3d.py', 'axes3d.py']:
        _fpath = os.path.join(_pip_mplot3d, _fname)
        _mod_name = 'mpl_toolkits.mplot3d.' + _fname[:-3]
        _spec = _imp.util.spec_from_file_location(_mod_name, _fpath)
        _m = _imp.util.module_from_spec(_spec)
        _sys.modules[_mod_name] = _m
        _spec.loader.exec_module(_m)
    # Registra Axes3D
    _Axes3D = _sys.modules['mpl_toolkits.mplot3d.axes3d'].Axes3D
    import matplotlib.projections as _mproj
    _mproj.register_projection(_Axes3D)
    _HAS_3D = True
except Exception as _e:
    print(f"[WARN] Axes3D não disponível: {_e}")


def plot_flight_data(ulc_path, output_dir, flat=False):
    """
    Parses a PX4 ULG file and plots Position, Attitude, and Tracking Error for an academic paper.
    Organizes results into timestamped subfolders.
    """
    try:
        ulog = ULog(ulc_path)
    except Exception as e:
        print(f"Error opening log file: {e}")
        return

    # 1. Extract Data: Vehicle Local Position (Actual)
    try:
        local_pos = ulog.get_dataset('vehicle_local_position')
        # Reference all timestamps to the first position record
        t_ref = local_pos.data['timestamp'][0]
        t_pos = (local_pos.data['timestamp'] - t_ref) / 1e6 # seconds
        x = local_pos.data['x']
        y = local_pos.data['y']
        z = -local_pos.data['z'] # Invert Z for intuitive "Altitude"
    except Exception as e:
        print(f"Error extracting position data: {e}")
        return

    # 2. Extract Data: Vehicle Attitude (Actual)
    try:
        att = ulog.get_dataset('vehicle_attitude')
        t_att = (att.data['timestamp'] - t_ref) / 1e6
        q0 = att.data['q[0]']
        q1 = att.data['q[1]']
        q2 = att.data['q[2]']
        q3 = att.data['q[3]']
        
        # Vectorized conversion to Euler
        roll = np.arctan2(2.0 * (q0 * q1 + q2 * q3), 1.0 - 2.0 * (q1 * q1 + q2 * q2)) * 180.0 / np.pi
        pitch = np.arcsin(2.0 * (q0 * q2 - q3 * q1)) * 180.0 / np.pi
    except Exception as e:
        print(f"Error extracting attitude data: {e}")
        return

    # 3. Extract Data: Vehicle Local Position Setpoints (Targets) & Calculate Error
    error = None
    try:
        local_pos_sp = ulog.get_dataset('vehicle_local_position_setpoint')
        x_sp = local_pos_sp.data['x']
        y_sp = local_pos_sp.data['y']
        z_sp = -local_pos_sp.data['z']
        
        # Absolute timestamps relative to t_ref
        t_pos_sp = (local_pos_sp.data['timestamp'] - t_ref) / 1e6
        
        # Interpolation functions for setpoints to match high-freq actual position data
        fx = interp1d(t_pos_sp, x_sp, bounds_error=False, fill_value=np.nan)
        fy = interp1d(t_pos_sp, y_sp, bounds_error=False, fill_value=np.nan)
        fz = interp1d(t_pos_sp, z_sp, bounds_error=False, fill_value=np.nan)
        
        # Calculate synchronized setpoints
        x_sp_sync = fx(t_pos)
        y_sp_sync = fy(t_pos)
        z_sp_sync = fz(t_pos)
        
        # Calculate Euclidean Error: sqrt((x-x_sp)^2 + (y-y_sp)^2 + (z-z_sp)^2)
        error = np.sqrt((x - x_sp_sync)**2 + (y - y_sp_sync)**2 + (z - z_sp_sync)**2)
        
        # Metrics calculation (NaN-safe)
        # We only care about error when the drone is NOT on the ground (Z > 0.1m)
        flying_mask = (z > 0.1) & (~np.isnan(error))
        if np.any(flying_mask):
            mean_error = np.mean(error[flying_mask])
            max_error = np.max(error[flying_mask])
            print(f"Active Flight Tracking Error: Mean={mean_error:.3f}m, Max={max_error:.3f}m")
        else:
            mean_error = np.nanmean(error)
            max_error = np.nanmax(error)
        
    except Exception as e:
        print(f"Warning: Could not calculate setpoint error: {e}")

    # Identify the active part of the flight for zooming
    try:
        takeoff_idx = np.where(z > 0.1)[0][0]
        land_idx = np.where(z > 0.1)[0][-1]
        t_start = max(0, t_pos[takeoff_idx] - 2.0)
        t_end = min(t_pos[-1], t_pos[land_idx] + 2.0)
        zoom_view = True
    except:
        t_start, t_end = 0, t_pos[-1]
        zoom_view = False

    # 4. Handle Subfolder Organization
    try:
        log_dir = os.path.dirname(ulc_path)
        log_date = os.path.basename(log_dir)
        log_time = os.path.basename(ulc_path).replace('.ulg', '')
        timestamp_str = f"{log_date}_{log_time}" if '-' in log_date else log_time
        
        # Create a dedicated subfolder for this specific flight
        if flat:
            flight_output_dir = output_dir
        else:
            flight_output_dir = os.path.join(output_dir, timestamp_str)
    except:
        timestamp_str = "unknown_time"
        if flat:
            flight_output_dir = output_dir
        else:
            flight_output_dir = os.path.join(output_dir, "unknown_flight")

    os.makedirs(flight_output_dir, exist_ok=True)
    print(f"Saving plots to: {flight_output_dir}")

    # Save Tracking Error Metrics
    if error is not None:
        try:
            import json
            metrics_file = os.path.join(flight_output_dir, "tracking_error_metrics.json")
            with open(metrics_file, "w") as f:
                json.dump({"mean_error": float(mean_error), "max_error": float(max_error)}, f)
        except Exception as e:
            print(f"Warning: Could not save tracking error metrics: {e}")

    # Plotting Logic
    # -------------------------------------------------------------------------
    # Plot 1: Simple Position (X, Y, Z) - Clean view
    plt.figure(figsize=(10, 6))
    plt.plot(t_pos, x, label='X (North)', linewidth=2)
    plt.plot(t_pos, y, label='Y (East)', linewidth=2)
    plt.plot(t_pos, z, label='Z (Altitude)', linewidth=2)
    plt.xlabel('Time (s)'); plt.ylabel('Position (m)')
    plt.title(f'UAV Position vs Time ({timestamp_str})')
    if zoom_view: plt.xlim(t_start, t_end)
    plt.grid(True); plt.legend(); plt.tight_layout()
    pos_file = os.path.join(flight_output_dir, f'position_plot_{timestamp_str}.png')
    plt.savefig(pos_file, dpi=300)
    print(f"Saved {pos_file}")

    # Plot 2: Position Tracking Alignment (Actual vs Target)
    plt.figure(figsize=(12, 10))
    for i, (data, sp, label, color) in enumerate([
        (x, x_sp_sync if error is not None else None, 'X Position', 'b'),
        (y, y_sp_sync if error is not None else None, 'Y Position', 'g'),
        (z, z_sp_sync if error is not None else None, 'Altitude (Z)', 'm')
    ]):
        plt.subplot(3, 1, i+1)
        plt.plot(t_pos, data, color + '-', label='Actual', linewidth=1.5)
        if sp is not None: plt.plot(t_pos, sp, 'r--', label='Target', alpha=0.7)
        plt.ylabel(f'{label} (m)')
        if zoom_view: plt.xlim(t_start, t_end)
        plt.grid(True); plt.legend(loc='upper right')
    
    plt.suptitle(f'Trajectory Tracking Alignment ({timestamp_str})')
    plt.tight_layout(rect=[0, 0.03, 1, 0.95])
    plt.savefig(os.path.join(flight_output_dir, f'tracking_alignment_{timestamp_str}.png'), dpi=300)

    # Plot 3: Tracking Error
    if error is not None:
        plt.figure(figsize=(10, 5))
        plt.plot(t_pos, error, 'r-', label='Euclidean Error', linewidth=1)
        if not np.isnan(mean_error):
             plt.axhline(y=mean_error, color='k', linestyle='--', label=f'Mean (active): {mean_error:.3f}m')
        plt.fill_between(t_pos, error, color='red', alpha=0.1)
        plt.xlabel('Time (s)')
        plt.ylabel('Error (m)')
        plt.title(f'Flight Trajectory Error Metrics ({timestamp_str})\nMax: {max_error:.3f}m')
        if zoom_view: plt.xlim(t_start, t_end)
        plt.grid(True); plt.legend(); plt.tight_layout()
        plt.savefig(os.path.join(flight_output_dir, f'tracking_error_{timestamp_str}.png'), dpi=300)

    # Plot 4: Attitude
    plt.figure(figsize=(10, 6))
    plt.plot(t_att, roll, label='Roll', linewidth=1.5)
    plt.plot(t_att, pitch, label='Pitch', linewidth=1.5)
    plt.xlabel('Time (s)'); plt.ylabel('Angle (deg)')
    if zoom_view: plt.xlim(t_start, t_end)
    plt.title(f'Vehicle Attitude (Tilt) Stability ({timestamp_str})')
    plt.grid(True); plt.legend(); plt.tight_layout()
    plt.savefig(os.path.join(flight_output_dir, f'attitude_plot_{timestamp_str}.png'), dpi=300)

    # Plot 5: 2D Trajectory
    plt.figure(figsize=(8, 8))
    plt.plot(y, x, 'b-', label='Actual Path', linewidth=2)
    if error is not None: plt.plot(y_sp_sync, x_sp_sync, 'r--', label='Target Path', alpha=0.5)
    plt.plot(y[0], x[0], 'go', label='Start')
    plt.plot(y[-1], x[-1], 'rs', label='End')
    plt.xlabel('Y (East) [m]'); plt.ylabel('X (North) [m]')
    plt.title(f'2D Path Tracking Comparison ({timestamp_str})')
    plt.axis('equal'); plt.grid(True); plt.legend(); plt.tight_layout()
    plt.savefig(os.path.join(flight_output_dir, f'trajectory_2d_{timestamp_str}.png'), dpi=300)
    
    # Plot 6: 3D Trajectory (requer mpl_toolkits compatível)
    if _HAS_3D:
        fig = plt.figure(figsize=(10, 8))
        ax = fig.add_subplot(111, projection='3d')
        ax.plot(y, x, z, 'b-', label='Actual Path', linewidth=2)
        if error is not None:
            ax.plot(y_sp_sync, x_sp_sync, z_sp_sync, 'r--', label='Target Path', alpha=0.6)
        ax.scatter(y[0], x[0], z[0], color='green', s=100, label='Start', marker='o')
        ax.scatter(y[-1], x[-1], z[-1], color='red', s=100, label='End', marker='s')
        ax.set_xlabel('Y (East) [m]')
        ax.set_ylabel('X (North) [m]')
        ax.set_zlabel('Z (Altitude) [m]')
        ax.set_title(f'3D Flight Trajectory ({timestamp_str})')
        ax.legend()
        ax.view_init(elev=25, azim=45)
        plt.tight_layout()
        plt.savefig(os.path.join(flight_output_dir, f'trajectory_3d_{timestamp_str}.png'), dpi=300)
    else:
        print("[WARN] Gráfico 3D ignorado: mpl_toolkits incompatível com a versão do matplotlib instalada.")
        print("       Para corrigir: pip install --upgrade matplotlib")

    print("All plots saved successfully.")

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description='Plot PX4 ULG Flight Data')
    parser.add_argument('file', nargs='?', help='Path to .ulg file')
    parser.add_argument('--out', default=os.path.expanduser('~/VLM_UAV_Sim/graphs'), help='Output directory')
    parser.add_argument('--flat', action='store_true', help='Do not create a timestamp subfolder')
    args = parser.parse_args()

    log_path = args.file
    if not log_path:
        base_log_dir = os.path.expanduser('~/VLM_UAV_Sim/PX4-Autopilot/build/px4_sitl_default/rootfs/log')
        if not os.path.exists(base_log_dir):
            print("Log dir not found.")
            exit(1)
        ulgs = []
        for root, dirs, files in os.walk(base_log_dir):
            for file in files:
                if file.endswith(".ulg"):
                    ulgs.append(os.path.join(root, file))
        if not ulgs:
            print("No logs found.")
            exit(1)
        log_path = max(ulgs, key=os.path.getmtime)
        print(f"Latest log: {log_path}")

    plot_flight_data(log_path, args.out, flat=args.flat)
