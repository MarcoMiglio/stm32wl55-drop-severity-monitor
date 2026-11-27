import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from typing import Tuple, Optional, Union
from pathlib import Path

#====================================================================
#
#  PLOT RAW INFORMATION For visual inspection
# 
#====================================================================

def plot_sensor_triad(
    df: pd.DataFrame, 
    col_x: str, 
    col_y: str, 
    col_z: str, 
    title: str, 
    unit: str,
    save_path: Optional[Union[str, Path]] = None
) -> Tuple[plt.Figure, plt.Axes]:
    """
    Plot selected axis, useful for visual inspection of RAW sensor data
    
    - df specifies dataframe of reference
    - colx/y/z defines clolumns in the dataframe to be plotted
    - title specifies plot title
    - param unit specifies unit of Y axis
    
    RETURN:
    - (fig,ax) if main code requires modifying basic figure appearence
    """
    if (df.empty): 
        print("DF",title,"empty!")
        return (None,None)

    fig, ax = plt.subplots(figsize=(9, 4.5))

    # Vector magnitude
    norm = np.sqrt(df[col_x]**2 + df[col_y]**2 + df[col_z]**2)

    ax.plot(df['time'], df[col_x], label='X', color='#e63946', alpha=0.85)
    ax.plot(df['time'], df[col_y], label='Y', color='#2a9d8f', alpha=0.85)
    ax.plot(df['time'], df[col_z], label='Z', color='#1d3557', alpha=0.85)
    
    ax.plot(df['time'], norm, label='Norm (|v|)', color='#457b9d', linestyle='--', linewidth=1.5, alpha=0.5)

    ax.set_xlim([df['time'].iloc[0], df['time'].iloc[-1]])
    ax.set_title(title, fontweight='bold')
    ax.set_xlabel("Time [s]")
    ax.set_ylabel(f"Amplitude [{unit}]")
    ax.grid(True, linestyle=':', alpha=0.6)
    ax.legend(loc='best')

    plt.tight_layout()
    
    if save_path is not None:

        # Create DIR if not present in path
        safe_path = Path(save_path)
        safe_path.parent.mkdir(parents=True, exist_ok=True)
        
        fig.savefig(save_path, dpi=300, bbox_inches='tight')
        print(f"Plot saved in: {save_path}")
    
    return fig, ax


#====================================================================
#
#  ZUPT Diagnostic
# 
#====================================================================

def plot_zupt_diagnostics(
    t: np.ndarray,
    acc_g: np.ndarray,
    gyr_dps: np.ndarray,
    acc_mag_filt: np.ndarray,
    is_stationary: np.ndarray,
    mag_mg: Optional[np.ndarray] = None,  
    title: str = "ZUPT Diagnostics",
    save_path: Optional[Union[str, Path]] = None
) -> Tuple[plt.Figure, np.ndarray]:
    """
    Creates a diagnostic plot to verify the efficiency of ZUPT filtering.
    Dynamically adjusts to include magnetometer data if provided.

    Args:
        t (np.ndarray): 1D array of timestamps in seconds.
        acc_g (np.ndarray): 2D array of accelerometer data in g-units.
        gyr_dps (np.ndarray): 2D array of gyroscope data in dps.
        acc_mag_filt (np.ndarray): 1D array of filtered accelerometer magnitude.
        is_stationary (np.ndarray): 1D boolean mask for stationary detection.
        mag_mg (Optional[np.ndarray], optional): 2D array of magnetometer data 
            in milliGauss. If None, the mag plot is omitted. Defaults to None.
        title (str, optional): Title of the figure. Defaults to "ZUPT Diagnostics".
        save_path (Optional[Union[str, Path]], optional): Path to save the plot.

    Returns:
        Tuple[plt.Figure, np.ndarray]: The matplotlib Figure and an array of Axes.
    """
    # If magnetometer present -> add one plot
    has_mag = mag_mg is not None
    n_panels = 3 if has_mag else 2
    
    # adapt fig high
    fig, axes = plt.subplots(n_panels, 1, figsize=(9, 3 * n_panels), sharex=True)
    fig.suptitle(title, fontweight='bold', fontsize=14)

    # Decide how to assign axes if MAG is present
    ax_gyr = axes[0]
    ax_acc = axes[-1] # last one always reserved for XL

    # --- GYRO ---
    ax_gyr.plot(t, gyr_dps[:, 0], color='#e63946', label='X', alpha=0.8)
    ax_gyr.plot(t, gyr_dps[:, 1], color='#2a9d8f', label='Y', alpha=0.8)
    ax_gyr.plot(t, gyr_dps[:, 2], color='#457b9d', label='Z', alpha=0.8)
    ax_gyr.set_title('Gyroscope', fontsize=11)
    ax_gyr.set_ylabel('Velocity [°/s]')
    ax_gyr.grid(True, linestyle=':', alpha=0.6)
    ax_gyr.legend(loc='upper right')
    
    # --- MAG (Optional) ---
    if has_mag:
        ax_mag = axes[1] # If present, sits in betweenGY and XL
        ax_mag.plot(t, mag_mg[:, 0], color='#e63946', label='X', alpha=0.8)
        ax_mag.plot(t, mag_mg[:, 1], color='#2a9d8f', label='Y', alpha=0.8)
        ax_mag.plot(t, mag_mg[:, 2], color='#457b9d', label='Z', alpha=0.8)
        ax_mag.set_title('Magnetometer', fontsize=11)
        ax_mag.set_ylabel('Magnetic field [mG]')
        ax_mag.grid(True, linestyle=':', alpha=0.6)
        ax_mag.legend(loc='upper right')

    # --- XL & ZUPT Mask ---
    ax_acc.plot(t, acc_g[:, 0], color='#e63946', label='X', alpha=0.8)
    ax_acc.plot(t, acc_g[:, 1], color='#2a9d8f', label='Y', alpha=0.8)
    ax_acc.plot(t, acc_g[:, 2], color='#457b9d', label='Z', alpha=0.8)
    
    ax_acc.plot(t, acc_mag_filt, color='black', linestyle='--', linewidth=1.5, label='Mag Filt')
    ax_acc.fill_between(t, 0, 1.5, where=is_stationary, color='gray', alpha=0.2, label='Stationary')

    ax_acc.set_title('Accelerometer & ZUPT Status', fontsize=11)
    ax_acc.set_xlabel('Time [s]')
    ax_acc.set_ylabel('Acceleration [g]')
    ax_acc.set_xlim([t[0], t[-1]])
    ax_acc.grid(True, linestyle=':', alpha=0.6)
    ax_acc.legend(loc='upper right')

    plt.tight_layout()

    # Save plot if requested
    if save_path is not None:
        safe_path = Path(save_path)
        safe_path.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(safe_path, dpi=300, bbox_inches='tight')

    return fig, axes


#====================================================================================
#
#  PLOT 3D VECTOR:
#  Useful for earth frame accel, translational velocities and position over time
# 
#====================================================================================

def plot_3d_vector(
    t: np.ndarray,
    data: np.ndarray,
    title: str,
    ylabel: str,
    save_path: Optional[Union[str, Path]] = None
) -> Tuple[plt.Figure, plt.Axes]:
    """
    This function can be used to plot any vector VS time.
    (Acceleration, Velocity and Spatial translation...)
    
    ARGS:
    - t = time array
    - data = 3d vector to plot vs time
    - title = plot title
    - ylabel = axis y label (x label default is time...)
    - save_path = if specified plot will be saved under specified path
    
    RETURN:
    - (fig,ax) if main code requires modifying basic figure appearence
    """
    fig, ax = plt.subplots(figsize=(9, 4))
    
    ax.plot(t, data[:, 0], color='#e63946', label='X', alpha=0.9)
    ax.plot(t, data[:, 1], color='#2a9d8f', label='Y', alpha=0.9)
    ax.plot(t, data[:, 2], color='#457b9d', label='Z', alpha=0.9)

    ax.set_title(title, fontweight='bold')
    ax.set_xlabel("Time [s]")
    ax.set_ylabel(ylabel)  
    ax.grid(True, linestyle=':', alpha=0.6)
    ax.legend(loc='upper right')
    
    # Line on y = 0 for visual reference
    ax.axhline(0, color='black', linewidth=1, linestyle='--')

    plt.tight_layout()

    if save_path is not None:
        safe_path = Path(save_path)
        safe_path.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(safe_path, dpi=300, bbox_inches='tight')

    return fig, ax



#====================================================================================
#
#  PLOT 3D TRAJECTORY
# 
#====================================================================================

def plot_3d_trajectory(
    pos_m: np.ndarray,
    title: str = "Estimated 3d trajectory",
    save_path: Optional[Union[str, Path]] = None
) -> Tuple[plt.Figure, plt.Axes]:
    """
    Track spatial 3d trajectory of a vecotr (X vs Y vs Z)
    Apply correction to guarantee 1:1:1 proportionality between axes.
    
    ARGS:
    - pos_m: np 3d array containing position in meters
    - title: plot title
    - save_path: optional save path
    
    RETURN:
    - (fig,ax) if main code requires modifying basic figure appearence
    """
    fig = plt.figure(figsize=(10, 8))
    ax = fig.add_subplot(111, projection='3d')

    # plot trajectory
    ax.plot3D(pos_m[:, 0], pos_m[:, 1], pos_m[:, 2], color='#1d3557', linewidth=2, label='Trajectory')

    # marker for mot start/end
    ax.scatter3D(pos_m[0, 0], pos_m[0, 1], pos_m[0, 2], color='#2a9d8f', s=120, label='Start', zorder=5)
    ax.scatter3D(pos_m[-1, 0], pos_m[-1, 1], pos_m[-1, 2], color='#e63946', marker='X', s=120, label='End', zorder=5)

    # ax labels
    ax.set_xlabel('X [m]')
    ax.set_ylabel('Y [m]')
    ax.set_zlabel('Z [m]')
    ax.set_title(title, fontweight='bold', fontsize=14)
    ax.legend()

    # ==========================================================
    # FIX PROPORTIONS 3D
    # ==========================================================
    max_range = np.array([
        pos_m[:, 0].max() - pos_m[:, 0].min(),
        pos_m[:, 1].max() - pos_m[:, 1].min(),
        pos_m[:, 2].max() - pos_m[:, 2].min()
    ]).max() / 2.0

    mid_x = (pos_m[:, 0].max() + pos_m[:, 0].min()) * 0.5
    mid_y = (pos_m[:, 1].max() + pos_m[:, 1].min()) * 0.5
    mid_z = (pos_m[:, 2].max() + pos_m[:, 2].min()) * 0.5

    ax.set_xlim(mid_x - max_range, mid_x + max_range)
    ax.set_ylim(mid_y - max_range, mid_y + max_range)
    ax.set_zlim(mid_z - max_range, mid_z + max_range)

    plt.tight_layout()

    if save_path is not None:
        safe_path = Path(save_path)
        safe_path.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(safe_path, dpi=300, bbox_inches='tight')

    return fig, ax