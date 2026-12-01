import numpy as np
import pandas as pd
from typing import Tuple, Optional
from scipy.signal import butter, filtfilt
from scipy.ndimage import binary_erosion
from ahrs.filters import Madgwick
from scipy.spatial.transform import Rotation as R
import ahrs

import os
import cv2
import matplotlib
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection


#====================================================================
#
#  CONSTANTS
# 
#====================================================================

IMU_PKT_SIZE = 7  # FIFO pkt size in bytes

# -- Calibration values --
XL_MG_LSB = 0.488
GY_DPS_LSB = 0.070
MG_MGAUSS_LSB = 1.5
# ------------------------


#====================================================================
#
#  ALIGN IMU SENSOR PROFILES ON TIME 
#  -> RETURN ARRAYS READY FOR PROCESSING
# 
#====================================================================


def prep_imu_arrays(
    df_xl: pd.DataFrame, 
    df_gy: pd.DataFrame,
    df_mg: Optional[pd.DataFrame] = None, 
    t_start: float = 0.0,                  # In seconds
    t_end: Optional[float] = None          # In seconds (Optional)
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, Optional[np.ndarray], pd.DataFrame]:
    """
    Synchronizes Accelerometer (XL), Gyroscope (GY), and optionally Magnetometer (MG) data.
    Extracts a specific time window (ROI), applies Zero-Order Hold (ffill) for missing 
    values, and converts XL units from mg to g.
    The function automatically aligns magnetometer axes to the LSM6DSOX ones, to be consistent with
    right hand rule.

    Args:
        df_xl (pd.DataFrame): DataFrame containing accelerometer data (expected in mg).
        df_gy (pd.DataFrame): DataFrame containing gyroscope data (expected in dps).
        df_mg (Optional[pd.DataFrame], optional): DataFrame containing magnetometer data. 
            Defaults to None.
        t_start (float, optional): Start time of the Region of Interest (ROI) in seconds, 
            relative to the beginning of the recording. Defaults to 0.0.
        t_end (Optional[float], optional): End time of the ROI in seconds, relative to 
            the beginning of the recording. Defaults to None (keeps all data up to the end).

    Returns:
        Tuple[np.ndarray, np.ndarray, np.ndarray, Optional[np.ndarray], pd.DataFrame]: A tuple containing:
            - t_data (np.ndarray): 1D array of aligned timestamps in seconds.
            - acc_array (np.ndarray): 2D array of accelerometer data converted to g-units.
            - gyr_array (np.ndarray): 2D array of gyroscope data in dps.
            - mag_array (Optional[np.ndarray]): 2D array of magnetometer data if provided, otherwise None.
            - df_merged (pd.DataFrame): The fully synchronized, cropped, and cleaned DataFrame containing all sensors.
    """
    
    # Fuse XL and GY into single dataframe
    df_merged = pd.merge_asof(
        df_xl, df_gy, 
        on='time', 
        direction='nearest', 
        tolerance=0.0005
    )

   # If magnetometer is present fuse it
    has_mag = df_mg is not None and not df_mg.empty
    if has_mag:
        df_merged = pd.merge_asof(
            df_merged, df_mg,
            on='time',
            direction='nearest',
            tolerance=0.0005 
        )

    # Filter data only in the window of interest 
    mask = df_merged["time"] >= t_start
    if t_end is not None:
        mask = mask & (df_merged["time"] <= t_end)
    df_merged = df_merged[mask]

    # (Zero-Order Hold) -> if one sensor is slower (lower samlping Fs) consider the previous sample
    df_merged.ffill(inplace=True)

    # Riempi con 0 i NaN iniziali del giroscopio (prima del suo primo campione valido)
    gy_cols = ["gx_dps", "gy_dps", "gz_dps"]
    df_merged[gy_cols] = df_merged[gy_cols].fillna(0.0)

    df_merged.dropna(inplace=True)
    df_merged.reset_index(drop=True, inplace=True)


    t_data = df_merged["time"].values
    
    # Convert XL from mg -> g
    acc_array = df_merged[["ax_mg", "ay_mg", "az_mg"]].values / 1000.0
    
    # Gyro in dps
    gyr_array = df_merged[["gx_dps", "gy_dps", "gz_dps"]].values
    
    # Process MAG only if USR enabled it
    if has_mag:
        mag_array = np.column_stack((
            -df_merged["mx_mgauss"].values,      # Reverse X-axis to match right hand rule
            df_merged["my_mgauss"].values,       
            df_merged["mz_mgauss"].values        
        ))
        
        # Update Merged DF as well
        df_merged["mx_mgauss"] = mag_array[:, 0]
        df_merged["my_mgauss"] = mag_array[:, 1]
        df_merged["mz_mgauss"] = mag_array[:, 2]
        
    else:
        mag_array = None

    return t_data, acc_array, gyr_array, mag_array, df_merged




#====================================================================
#
#  DETECT STATIONARY PERIODS
# 
#====================================================================

def detect_stationary_periods(
    acc_g: np.ndarray,
    fs: float,
    hp_cutoff: float = 0.2,     # Alzato a 0.2 Hz
    hp_order: int = 1,          # Ordine configurabile
    lp_cutoff: float = 5.0,
    lp_order: int = 2,          # Passato a ordine 2
    threshold: float = 0.02,    # Soglia più severa
    pad_seconds: float = 0.2    # Padding più stretto
) -> Tuple[np.ndarray, np.ndarray]:
    """
    Detects stationary periods by computing the acceleration magnitude envelope.
    
    The algorithm applies a High-Pass filter to remove static gravity, computes 
    the absolute value, and applies a Low-Pass filter to create a motion envelope. 
    A threshold is then applied, followed by morphological erosion to add a safety 
    time margin (padding) around the identified motion events, preventing premature 
    Zero Velocity Updates (ZUPT).

    Args:
        acc_g (np.ndarray): 2D array of accelerometer data in g-units (shape: Nx3).
        fs (float): Sampling frequency in Hz.
        hp_cutoff (float, optional): High-pass filter cutoff frequency in Hz. Defaults to 0.2.
        hp_order (int, optional): High-pass filter order. Defaults to 1.
        lp_cutoff (float, optional): Low-pass filter cutoff frequency in Hz. Defaults to 5.0.
        lp_order (int, optional): Low-pass filter order. Defaults to 2.
        threshold (float, optional): Magnitude threshold below which the sensor is 
            considered stationary. Defaults to 0.02.
        pad_seconds (float, optional): Safety padding margin in seconds. Shrinks the 
            stationary regions at the edges to ensure the sensor is fully at rest. Defaults to 0.2.

    Returns:
        Tuple[np.ndarray, np.ndarray]: A tuple containing:
            - stationary (np.ndarray): 1D boolean array where True indicates a stationary state.
            - mag_filt (np.ndarray): 1D array of the filtered acceleration magnitude used for thresholding.
    """
    
    acc_mag = np.linalg.norm(acc_g, axis=1)

    #  High-Pass Filter (remove static component due to gravity)
    b, a = butter(hp_order, hp_cutoff, btype='high', fs=fs)
    mag_filt = filtfilt(b, a, acc_mag)
    
    # Remove negative oscillations
    mag_filt = np.abs(mag_filt)

    # Low pass filtering to make changes slower 
    b, a = butter(lp_order, lp_cutoff, btype='low', fs=fs)
    mag_filt = filtfilt(b, a, mag_filt)

    # Detect motion threshold
    stationary = mag_filt < threshold

    # ZUPT Padding (Morphological Erosion)
    # Shrinks the 'True' (stationary) regions by artificially expanding the motion boundaries.
    # This safety margin prevents prematurely zeroing the velocity right at the exact onset 
    # or cessation of movement, where the sensor might still be experiencing low-g dynamics.
    margin_samples = int(pad_seconds * fs)
    if margin_samples > 0:
        structure = np.ones(margin_samples * 2 + 1, dtype=bool)
        stationary = binary_erosion(stationary, structure=structure, border_value=1)

    return stationary, mag_filt




#====================================================================
#
#  COMPUTE ORIENTATION
# 
#====================================================================



def compute_initial_quaternion(
    acc_g: np.ndarray,
    fs: float,
    init_period_sec: float = 2.0,
    t: Optional[np.ndarray] = None,
    mag_mg: Optional[np.ndarray] = None,
    n_iterations: int = 2000
) -> np.ndarray:
    """
    Estimates the initial orientation quaternion from stationary sensor data.
    Uses only the accelerometer (and optionally magnetometer) to determine
    the initial pitch, roll (and yaw if mag is available).
    The sensor MUST be at rest during the init_period_sec window.
    
    Args:
        acc_g:           Nx3 accelerometer data in g-units.
        fs:              Sampling frequency in Hz.
        init_period_sec: Seconds of data to average for initial orientation.
        t:               Optional timestamps. If None, uses sample count with fs.
        mag_mg:          Optional Nx3 magnetometer data in mGauss.
        n_iterations:    Convergence iterations (default 2000).
    
    Returns:
        np.ndarray: Initial quaternion [w, x, y, z] (AHRS convention).
    """
    # Determine how many samples to use
    if t is not None:
        idx_sel = np.searchsorted(t, t[0] + init_period_sec)
    else:
        idx_sel = int(init_period_sec * fs)
    idx_sel = max(idx_sel, 1)
    
    acc_init = np.mean(acc_g[:idx_sel], axis=0)
    gyr_init = np.array([1e-10, 1e-10, 1e-10])  # workaround AHRS v0.3.1 bug
    q = np.array([1.0, 0.0, 0.0, 0.0])
    
    madgwick = Madgwick(frequency=fs, gain=1.0)
    
    if mag_mg is not None:
        mag_init = np.mean(mag_mg[:idx_sel], axis=0)
        for _ in range(n_iterations):
            q = madgwick.updateMARG(q, gyr=gyr_init, acc=acc_init, mag=mag_init)
    else:
        for _ in range(n_iterations):
            q = madgwick.updateIMU(q, gyr=gyr_init, acc=acc_init)
    
    return q



def compute_orientation(
    t: np.ndarray,
    acc_g: np.ndarray,
    gyr_dps: np.ndarray,
    is_stationary: np.ndarray,
    fs: float,
    gain_rest: float = 0.1,
    gain_motion: float = 0.005,
    init_period_sec: float = 2.0,
    mag_mg: Optional[np.ndarray] = None,
    q_init: Optional[np.ndarray] = None,
) -> np.ndarray:
    """
    Computes spatial orientation quaternions using a high-performance, 
    adaptive-gain Madgwick filter (ZUPT-assisted).
    
    The algorithm dynamically adjusts the filter gain based on the motion state. 
    During stationary periods, a higher gain is applied to trust the accelerometer 
    for pitch/roll leveling. During motion, a lower gain is used to rely primarily 
    on gyroscope integration, preventing linear accelerations from distorting the attitude.
    
    Args:
        t:               1D array of timestamps in seconds.
        acc_g:           Nx3 accelerometer data in g-units.
        gyr_dps:         Nx3 gyroscope data in degrees/s.
        is_stationary:   1D boolean array, True when sensor is at rest.
        fs:              Sampling frequency in Hz.
        gain_rest:       Filter gain during stationary periods (default 0.1).
        gain_motion:     Filter gain during movement (default 0.005).
        init_period_sec: Seconds for initial convergence (default 2.0). 
                         Ignored if q_init is provided.
        mag_mg:          Optional Nx3 magnetometer data in mGauss.
        q_init:          Optional initial quaternion [w,x,y,z]. If provided, 
                         skips the internal convergence and uses this directly.
    
    Returns:
        np.ndarray: Nx4 array of quaternions [w, x, y, z].
    """
    num_samples = len(t)
    quat = np.zeros((num_samples, 4))
    has_mag = mag_mg is not None
    
    madgwick = Madgwick(frequency=fs, gain=gain_rest)
    
    # INITIAL ORIENTATION
    if q_init is not None:
        q_curr = q_init.copy()
    else:
        q_curr = compute_initial_quaternion(
            acc_g=acc_g,
            fs=fs,
            init_period_sec=init_period_sec,
            t=t,
            mag_mg=mag_mg,
        )
    
    # Convert gyroscope from dps to rad/s
    gyr_rad = np.radians(gyr_dps)
    
    # Main loop with adaptive gain
    for i in range(num_samples):
        if is_stationary[i]:
            madgwick.gain = gain_rest
        else:
            madgwick.gain = gain_motion
        
        if has_mag:
            q_curr = madgwick.updateMARG(q_curr, gyr=gyr_rad[i], acc=acc_g[i], mag=mag_mg[i])
        else:
            q_curr = madgwick.updateIMU(q_curr, gyr=gyr_rad[i], acc=acc_g[i])
        
        quat[i] = q_curr
    
    return quat


#====================================================================
#
#  COMPUTE EARTH ACCELERATION
# 
#====================================================================

def compute_earth_acceleration(
    acc_body_g: np.ndarray,
    quat_wxyz: np.ndarray,
    is_stationary: np.ndarray,
    remove_gravity: bool = True
) -> np.ndarray:
    """
    Rotates acceleration data from the sensor's Body Frame to the global Earth Frame.
    
    This function applies the provided quaternions to rotate the 3D acceleration vectors. 
    It then converts the data from g-units to m/s². If requested, it dynamically calculates 
    the local gravity baseline during stationary periods and subtracts it from the Z-axis, 
    yielding pure translational (linear) acceleration.

    Args:
        acc_body_g (np.ndarray): 2D array of accelerometer data in the Body Frame 
            in g-units (shape: Nx3).
        quat_wxyz (np.ndarray): 2D array of spatial orientation quaternions in 
            [w, x, y, z] format (shape: Nx4).
        is_stationary (np.ndarray): 1D boolean array where True indicates the sensor 
            is at rest (used to calibrate local gravity).
        remove_gravity (bool, optional): If True, subtracts the local gravity vector 
            to isolate pure linear acceleration. Defaults to True.

    Returns:
        np.ndarray: 2D array of pure translational acceleration in the Earth Frame 
            in m/s² (shape: Nx3).
    """
    # Make scipy happy with the quaternion format  [x, y, z, w].
    quat_xyzw = quat_wxyz[:, [1, 2, 3, 0]]

    # apply rotation
    rot = R.from_quat(quat_xyzw)
    acc_earth_g = rot.apply(acc_body_g)

    # If requested remove gravity
    if remove_gravity:
        if np.any(is_stationary):
            g_cal = np.mean(acc_earth_g[is_stationary, 2])
        else:
            g_cal = 1.0 
        
        acc_earth_g[:, 2] -= g_cal

    # Move XL from g-units -> m/s^2 
    acc_earth_mps2 = acc_earth_g * 9.81

    return acc_earth_mps2



#====================================================================
#
#  COMPUTE TRANSLATIONAL VELOCITIES
# 
#====================================================================

def compute_translational_velocity(
    t: np.ndarray,
    acc_earth_mps2: np.ndarray,
    is_stationary: np.ndarray
) -> Tuple[np.ndarray, np.ndarray]:
    """
    Integrates linear acceleration to compute translational velocity.
    
    This function applies the Zero Velocity Update (ZUPT) algorithm to mitigate 
    integration drift. It forces the velocity to zero during identified stationary 
    periods and models the error accumulated during motion as a linear drift, 
    subtracting it to reconstruct an accurate velocity profile.

    Args:
        t (np.ndarray): 1D array of timestamps in seconds.
        acc_earth_mps2 (np.ndarray): 2D array of pure translational acceleration 
            in the Earth Frame in m/s² (shape: Nx3).
        is_stationary (np.ndarray): 1D boolean array where True indicates the 
            sensor is fully at rest.

    Returns:
        Tuple[np.ndarray, np.ndarray]: A tuple containing:
            - vel_corrected (np.ndarray): 2D array of the ZUPT-corrected 
              translational velocity in m/s (shape: Nx3).
            - vel_drift (np.ndarray): 2D array of the calculated linear drift 
              that was subtracted, useful for diagnostic plotting (shape: Nx3).
    """
    num_samples = len(t)
    vel = np.zeros_like(acc_earth_mps2)
    
    # Compute dT variations in between IMU samples
    dt_array = np.insert(np.diff(t), 0, 0.0)
    
    for i in range(1, num_samples):
        # Trapezoidal integration
        vel[i, :] = vel[i-1, :] + acc_earth_mps2[i, :] * dt_array[i]
        
        # Use ZUPT knowledge to stop integration
        if is_stationary[i]:
            vel[i, :] = [0.0, 0.0, 0.0]

    # Remove accumulated drift
    vel_drift = np.zeros_like(vel)
    
    # Motion boundaries
    diff_stat = np.insert(np.diff(is_stationary.astype(int)), 0, 0)
    
    # diff_stat == -1 -> Motion init
    start_idxs = np.where(diff_stat == -1)[0]
    # diff_stat == 1 -> Motion end
    end_idxs = np.where(diff_stat == 1)[0]

    # drop uncompleted motions (end is missing...)
    if len(end_idxs) > 0 and (len(start_idxs) == 0 or end_idxs[0] < start_idxs[0]):
        end_idxs = end_idxs[1:]
    if len(start_idxs) > 0 and (len(end_idxs) == 0 or start_idxs[-1] > end_idxs[-1]):
        start_idxs = start_idxs[:-1]

    # Assume error to be linearly distributed among the samples
    for s_idx, e_idx in zip(start_idxs, end_idxs):
        accumulated_error = vel[e_idx - 1, :]
        
        motion_len = e_idx - s_idx
        if motion_len <= 0:
            continue
            
        # Drift per sample
        drift_rate = accumulated_error / motion_len
        
        # Create drift ramp
        ramp = np.arange(1, motion_len + 1).reshape(-1, 1)
        drift_profile = ramp * drift_rate
        
        vel_drift[s_idx:e_idx, :] = drift_profile

    # Drift correction
    vel_corrected = vel - vel_drift

    return vel_corrected, vel_drift


#====================================================================
#
#  COMPUTE TRANSLATIONAL POSITIONS
# 
#====================================================================

def compute_translational_position(
    t: np.ndarray,
    vel_mps: np.ndarray
) -> np.ndarray:
    """
    Integrates translational velocity over time to compute the 3D spatial position.

    This function calculates the instantaneous displacement using the time deltas 
    between consecutive samples and applies a vectorized cumulative sum. This 
    approach computes the entire spatial trajectory (X, Y, Z) instantaneously, 
    bypassing the need for slow iterative loops.

    Args:
        t (np.ndarray): 1D array of timestamps in seconds.
        vel_mps (np.ndarray): 2D array of translational velocity in m/s (shape: Nx3).

    Returns:
        np.ndarray: 2D array of the computed 3D spatial positions (X, Y, Z) 
            in meters (shape: Nx3).
    """
    # Determine dTs between samples
    dt_array = np.insert(np.diff(t), 0, 0.0)

    # compute translations dS
    ds = vel_mps * dt_array[:, np.newaxis]

    # Position over time = integral(dS)
    pos_m = np.cumsum(ds, axis=0)

    return pos_m





#====================================================================
#
#  Synchronize quaternions/trajectory with camera recordings
# 
#====================================================================

"""
Combines a .mov video with the 3D cylinder animation + XY trajectory,
synchronized in time with IMU data. Same validated quaternion-correction
and drawing logic, wrapped in a parametrized function.

Layout: video on top, [3D cylinder | top-down XY trajectory] below (side by side).
No interpolation between quaternions: for each video frame, the nearest IMU
sample in time is used (nearest-neighbor).
"""

def quat_wxyz_to_xyzw(q_wxyz):
    q_wxyz = np.asarray(q_wxyz)
    return q_wxyz[:, [1, 2, 3, 0]]



def generate_synced_visualization(
    quat,
    t_data,
    pos_m,
    video_path,
    output_save_path,
    video_sync_sec,
    t_sync,
    yaw_offset_deg=180.0,
    traj_rotation_deg=0.0,
    playback_speed=1.0,
    target_fps=None,
    TEST_MAX_FRAMES=None,
    v_up=(0.0, 0.0, 1.0),
    cyl_radius=0.35,
    cyl_half_height=0.20,
    floor_length=2.4,
    floor_width=1.6,
    floor_z=-0.7,
    cyl_fig_h_px=800,
    dpi=100,
):
    """
    Generates a video that places the camera footage side by side with the
    3D orientation derived from the IMU (cylinder) and the top-down XY
    trajectory, synchronized in time.

    Main parameters
    ---------------
    quat : array (N,4)
        Orientation quaternions, format [w, x, y, z] — ALL samples.
    t_data : array (N,)
        Timestamps corresponding to the quaternions [s] — ALL samples.
    pos_m : array (N,2)
        XY position [m] for the trajectory — same sample rate as t_data
        (pos_m[:,0]=X, pos_m[:,1]=Y).
    video_path : str
        Path to the .mov/.mp4 file used as the video reference.
    output_save_path : str
        Path of the output file to generate (e.g. "plots/synced_output.mp4").
    video_sync_sec : float
        Second in the VIDEO at which the known sync event occurs.
    t_sync : float
        Instant in t_data (same unit/scale) of the same known event.
        You can pass t_data[index] directly if you prefer to reason by index.
    yaw_offset_deg : float
        Yaw correction angle (degrees) to align the cylinder's orientation
        to an arbitrary reference (e.g. the camera).
    traj_rotation_deg : float
        Rotation angle (degrees) applied to the XY trajectory panel, same
        idea as yaw but in 2D, independent from yaw_offset_deg.

    Optional parameters (defaults are usually fine)
    -------------------------------------------------
    playback_speed : playback speed (1.0=real time, see GIF sync logic).
    target_fps : output video fps (default: same as source video).
    TEST_MAX_FRAMES : limit of source frames for a quick test (None = full video).
    v_up, cyl_radius, cyl_half_height, floor_length, floor_width, floor_z,
    cyl_fig_h_px, dpi : geometric/aesthetic parameters of the 3D panel.

    Returns
    -------
    output_abspath : str
        Absolute path of the generated file.
    """
    # Save the current (interactive) backend so we can restore it at the end.
    # We use switch_backend instead of matplotlib.use because it also works
    # if pyplot has already been imported/used elsewhere in the notebook.
    _original_backend = plt.get_backend()
    plt.switch_backend("Agg")

    print(f"Working directory: {os.getcwd()}")

    if t_sync is None:
        raise ValueError("Pass t_sync (or t_data[index] of the sync event) to the function")

    try:
        return _generate_synced_visualization_impl(
            quat=quat,
            t_data=t_data,
            pos_m=pos_m,
            video_path=video_path,
            output_save_path=output_save_path,
            video_sync_sec=video_sync_sec,
            t_sync=t_sync,
            yaw_offset_deg=yaw_offset_deg,
            traj_rotation_deg=traj_rotation_deg,
            playback_speed=playback_speed,
            target_fps=target_fps,
            TEST_MAX_FRAMES=TEST_MAX_FRAMES,
            v_up=v_up,
            cyl_radius=cyl_radius,
            cyl_half_height=cyl_half_height,
            floor_length=floor_length,
            floor_width=floor_width,
            floor_z=floor_z,
            cyl_fig_h_px=cyl_fig_h_px,
            dpi=dpi,
        )
    finally:
        # ALWAYS restore the original interactive backend, even if the
        # function raises partway through — so your other notebook plots
        # keep working normally afterwards.
        plt.switch_backend(_original_backend)
        print(f"Backend restored to: {_original_backend}")


"""
Combines a .mov video with the 3D cylinder animation + XY trajectory,
synchronized in time with IMU data. Same validated quaternion-correction
and drawing logic, wrapped in a parametrized function.

Layout: video on top, [3D cylinder | top-down XY trajectory] below (side by side).
No interpolation between quaternions: for each video frame, the nearest IMU
sample in time is used (nearest-neighbor).
"""

import os
import cv2
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
from scipy.spatial.transform import Rotation as R


def quat_wxyz_to_xyzw(q_wxyz):
    q_wxyz = np.asarray(q_wxyz)
    return q_wxyz[:, [1, 2, 3, 0]]


def generate_synced_visualization(
    quat,
    t_data,
    pos_m,
    video_path,
    output_save_path,
    video_sync_sec,
    t_sync,
    yaw_offset_deg=180.0,
    traj_rotation_deg=0.0,
    playback_speed=1.0,
    target_fps=None,
    TEST_MAX_FRAMES=None,
    v_up=(0.0, 0.0, 1.0),
    cyl_radius=0.35,
    cyl_half_height=0.20,
    floor_length=2.4,
    floor_width=1.6,
    floor_z=-0.7,
    cyl_fig_h_px=800,
    dpi=100,
):
    """
    Generates a video that places the camera footage side by side with the
    3D orientation derived from the IMU (cylinder) and the top-down XY
    trajectory, synchronized in time.

    Main parameters
    ---------------
    quat : array (N,4)
        Orientation quaternions, format [w, x, y, z] — ALL samples.
    t_data : array (N,)
        Timestamps corresponding to the quaternions [s] — ALL samples.
    pos_m : array (N,2)
        XY position [m] for the trajectory — same sample rate as t_data
        (pos_m[:,0]=X, pos_m[:,1]=Y).
    video_path : str
        Path to the .mov/.mp4 file used as the video reference.
    output_save_path : str
        Path of the output file to generate (e.g. "plots/synced_output.mp4").
    video_sync_sec : float
        Second in the VIDEO at which the known sync event occurs.
    t_sync : float
        Instant in t_data (same unit/scale) of the same known event.
        You can pass t_data[index] directly if you prefer to reason by index.
    yaw_offset_deg : float
        Yaw correction angle (degrees) to align the cylinder's orientation
        to an arbitrary reference (e.g. the camera).
    traj_rotation_deg : float
        Rotation angle (degrees) applied to the XY trajectory panel, same
        idea as yaw but in 2D, independent from yaw_offset_deg.

    Optional parameters (defaults are usually fine)
    -------------------------------------------------
    playback_speed : playback speed (1.0=real time, see GIF sync logic).
    target_fps : output video fps (default: same as source video).
    TEST_MAX_FRAMES : limit of source frames for a quick test (None = full video).
    v_up, cyl_radius, cyl_half_height, floor_length, floor_width, floor_z,
    cyl_fig_h_px, dpi : geometric/aesthetic parameters of the 3D panel.

    Returns
    -------
    output_abspath : str
        Absolute path of the generated file.
    """
    # Save the current (interactive) backend so we can restore it at the end.
    # We use switch_backend instead of matplotlib.use because it also works
    # if pyplot has already been imported/used elsewhere in the notebook.
    _original_backend = plt.get_backend()
    plt.switch_backend("Agg")

    print(f"Working directory: {os.getcwd()}")

    if t_sync is None:
        raise ValueError("Pass t_sync (or t_data[index] of the sync event) to the function")

    try:
        return _generate_synced_visualization_impl(
            quat=quat,
            t_data=t_data,
            pos_m=pos_m,
            video_path=video_path,
            output_save_path=output_save_path,
            video_sync_sec=video_sync_sec,
            t_sync=t_sync,
            yaw_offset_deg=yaw_offset_deg,
            traj_rotation_deg=traj_rotation_deg,
            playback_speed=playback_speed,
            target_fps=target_fps,
            TEST_MAX_FRAMES=TEST_MAX_FRAMES,
            v_up=v_up,
            cyl_radius=cyl_radius,
            cyl_half_height=cyl_half_height,
            floor_length=floor_length,
            floor_width=floor_width,
            floor_z=floor_z,
            cyl_fig_h_px=cyl_fig_h_px,
            dpi=dpi,
        )
    finally:
        # ALWAYS restore the original interactive backend, even if the
        # function raises partway through — so your other notebook plots
        # keep working normally afterwards.
        plt.switch_backend(_original_backend)
        print(f"Backend restored to: {_original_backend}")


def _generate_synced_visualization_impl(
    quat,
    t_data,
    pos_m,
    video_path,
    output_save_path,
    video_sync_sec,
    t_sync,
    yaw_offset_deg,
    traj_rotation_deg,
    playback_speed,
    target_fps,
    TEST_MAX_FRAMES,
    v_up,
    cyl_radius,
    cyl_half_height,
    floor_length,
    floor_width,
    floor_z,
    cyl_fig_h_px,
    dpi,
):
    offset = t_sync - video_sync_sec   # t_imu = v + offset

    # -----------------------------------------------------------------
    # Quaternion CORRECTION: leveling (mounting offset) + yaw, on ALL
    # samples (not subsampled), because we need to be able to pick any
    # index during video synchronization.
    # -----------------------------------------------------------------
    v_up = np.asarray(v_up, dtype=float)

    quats_xyzw = quat_wxyz_to_xyzw(quat)
    rot = R.from_quat(quats_xyzw)

    R0 = rot[0].as_matrix()
    z0_reported = R0[:, 2]
    c = z0_reported @ v_up
    z_target = z0_reported - c * v_up
    z_target = z_target / np.linalg.norm(z_target)
    u = R0.T @ z_target
    a_can = np.array([0.0, 0.0, 1.0])
    axis = np.cross(a_can, u)
    axis_norm = np.linalg.norm(axis)
    angle = np.arccos(np.clip(a_can @ u, -1.0, 1.0))
    if axis_norm < 1e-8:
        rot_mount = R.identity() if (a_can @ u) > 0 else R.from_rotvec(np.pi * np.array([1.0, 0.0, 0.0]))
    else:
        rot_mount = R.from_rotvec(angle * axis / axis_norm)
    rot = rot * rot_mount

    rot_yaw = R.from_euler("z", yaw_offset_deg, degrees=True)
    rot = rot_yaw * rot

    mats = rot.as_matrix()
    t_full = np.asarray(t_data)

    X_axis = mats[:, :, 0]
    Y_axis = mats[:, :, 1]
    Z_axis = mats[:, :, 2]

    print(f"Computed offset: {offset:.3f} s  (t_imu = video_time + offset)")

    # -----------------------------------------------------------------
    # Open video
    # -----------------------------------------------------------------
    cap = cv2.VideoCapture(video_path)
    if not cap.isOpened():
        raise RuntimeError(f"Could not open video: {video_path}")

    fps_video = cap.get(cv2.CAP_PROP_FPS)
    video_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    video_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    total_frames_video = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    print(f"Video: {video_w}x{video_h} @ {fps_video:.2f} fps, {total_frames_video} frames")

    if target_fps is None:
        target_fps = fps_video

    n_input_frames_to_scan = total_frames_video if TEST_MAX_FRAMES is None else min(TEST_MAX_FRAMES, total_frames_video)

    n_output_frames_estimated = int(n_input_frames_to_scan * target_fps / (playback_speed * fps_video))
    estimated_output_duration = n_output_frames_estimated / target_fps
    print(f"Playback speed: {playback_speed}x real time")
    print(f"Estimated output frames: {n_output_frames_estimated}  ->  estimated duration: {estimated_output_duration:.1f} s")

    # -----------------------------------------------------------------
    # Combined panel dimensions (multiple of 16 for codec compatibility)
    # -----------------------------------------------------------------
    cyl_fig_w_px = video_w
    combined_h_raw = video_h + cyl_fig_h_px
    combined_h_padded = int(np.ceil(combined_h_raw / 16) * 16)
    cyl_fig_h_px += (combined_h_padded - combined_h_raw)
    print(f"Panel height adjusted to {cyl_fig_h_px}px (combined total: {video_h + cyl_fig_h_px}px, multiple of 16)")

    # -----------------------------------------------------------------
    # Figure: 3D cylinder (left) + XY trajectory (right)
    # -----------------------------------------------------------------
    fig3d = plt.figure(figsize=(cyl_fig_w_px / dpi, cyl_fig_h_px / dpi), dpi=dpi)
    ax3d = fig3d.add_subplot(1, 2, 1, projection="3d")
    ax3d.set_xlim(-1, 1); ax3d.set_ylim(-1, 1); ax3d.set_zlim(-1, 1)
    ax3d.set_box_aspect([1, 1, 1])
    ax3d.view_init(elev=20, azim=-60)
    ax3d.set_axis_off()
    ax3d.computed_zorder = False

    colors = ["r", "g", "b"]
    quivers = [ax3d.quiver(0, 0, 0, 1, 0, 0, color=c, linewidth=2, zorder=20) for c in colors]

    floor_corners_local = np.array([
        [-floor_width / 2, -floor_length / 2, floor_z],
        [-floor_width / 2,  floor_length / 2, floor_z],
        [ floor_width / 2,  floor_length / 2, floor_z],
        [ floor_width / 2, -floor_length / 2, floor_z],
    ])
    floor_corners_world = floor_corners_local  # FISSO: nessuna rotazione, resta ancorato al mondo
    floor_poly = Poly3DCollection([floor_corners_world], facecolor="lightsteelblue", alpha=0.35, edgecolor="navy", linewidth=1.2)
    floor_poly.set_zorder(1)
    ax3d.add_collection3d(floor_poly)

    flow_start_local = np.array([floor_width / 2 * 0.75, -floor_length / 2 * 0.85, floor_z])
    flow_vec_local = np.array([0.0, +floor_length * 0.8, 0.0])
    flow_start_world = flow_start_local  # FISSO: nessuna rotazione
    flow_vec_world = flow_vec_local      # FISSO: nessuna rotazione
    ax3d.quiver(*flow_start_world, *flow_vec_world, color="navy", linewidth=3, arrow_length_ratio=0.12, zorder=2)

    flow_label_local = np.array([+floor_width / 2 * 1.25, 0.0, floor_z])
    flow_label_world = flow_label_local  # FISSO: nessuna rotazione
    ax3d.text(*flow_label_world, "Water flow", color="navy", fontsize=14, zorder=2, fontweight="bold",
              ha="center", va="center")

    n_theta = 24
    theta_cyl = np.linspace(0, 2 * np.pi, n_theta)
    Xb = cyl_radius * np.cos(theta_cyl)
    Yb = cyl_radius * np.sin(theta_cyl)
    cap_bottom_body = np.stack([Xb, Yb, np.full(n_theta, -cyl_half_height)], axis=-1)
    cap_top_body = np.stack([Xb, Yb, np.full(n_theta, +cyl_half_height)], axis=-1)

    quadrant_colors = np.array(["tomato", "gold", "tomato", "gold"])
    n_seg = len(quadrant_colors)
    theta_edges = np.linspace(0, 2 * np.pi, n_seg + 1)

    # -----------------------------------------------------------------
    # Top-down XY trajectory panel, next to the cylinder.
    # -----------------------------------------------------------------
    pos_X = np.asarray(pos_m[:, 0])
    pos_Y = np.asarray(pos_m[:, 1])
    if len(pos_X) != len(t_full):
        raise ValueError(
            f"pos_m has {len(pos_X)} samples but t_data has {len(t_full)}: they must have the same length "
            f"(same 'idx' used for both the cylinder and the trajectory)."
        )

    theta_rot = np.radians(traj_rotation_deg)
    rot2d = np.array([
        [np.cos(theta_rot), -np.sin(theta_rot)],
        [np.sin(theta_rot),  np.cos(theta_rot)],
    ])
    pos_X, pos_Y = rot2d @ np.vstack([pos_X, pos_Y])

    ax_traj = fig3d.add_subplot(1, 2, 2)
    ax_traj.set_aspect("equal")
    ax_traj.set_title("Top view (XY trajectory)", fontsize=14, fontweight="bold")
    ax_traj.set_xlabel("X [m]", fontsize=12, fontweight="bold")
    ax_traj.set_ylabel("Y [m]", fontsize=12, fontweight="bold")
    ax_traj.tick_params(axis="both", labelsize=11)
    ax_traj.grid(True, alpha=0.4)

    ax_traj.plot(pos_X, pos_Y, color="lightgray", linewidth=1.5, zorder=1)

    margin_frac = 0.1
    x_range = pos_X.max() - pos_X.min()
    y_range = pos_Y.max() - pos_Y.min()
    x_margin = x_range * margin_frac if x_range > 0 else 1.0
    y_margin = y_range * margin_frac if y_range > 0 else 1.0
    ax_traj.set_xlim(pos_X.min() - x_margin, pos_X.max() + x_margin)
    ax_traj.set_ylim(pos_Y.min() - y_margin, pos_Y.max() + y_margin)

    traj_artists = []
    cyl_artists = []

    def rotate_body_points(body_pts, Rmat):
        shape = body_pts.shape
        return (body_pts.reshape(-1, 3) @ Rmat.T).reshape(shape)

    def draw_trajectory(idx):
        nonlocal traj_artists
        for a in traj_artists:
            a.remove()
        traj_artists = []
        line, = ax_traj.plot(pos_X[:idx + 1], pos_Y[:idx + 1], color="navy", linewidth=2, zorder=2)
        point, = ax_traj.plot(pos_X[idx], pos_Y[idx], marker="o", color="red", markersize=9, zorder=3)
        traj_artists = [line, point]
        return traj_artists

    def draw_cylinder(idx):
        nonlocal cyl_artists
        for a in cyl_artists:
            a.remove()
        cyl_artists = []

        Rmat = mats[idx]

        for i in range(n_seg):
            th = np.linspace(theta_edges[i], theta_edges[i + 1], 6)
            xb = cyl_radius * np.cos(th)
            yb = cyl_radius * np.sin(th)
            seg_body = np.stack([
                np.stack([xb, yb, np.full_like(th, -cyl_half_height)], axis=-1),
                np.stack([xb, yb, np.full_like(th, +cyl_half_height)], axis=-1),
            ])
            seg_world = rotate_body_points(seg_body, Rmat)
            surf = ax3d.plot_surface(
                seg_world[..., 0], seg_world[..., 1], seg_world[..., 2],
                color=quadrant_colors[i], alpha=0.95, linewidth=0.4, edgecolor="k", shade=False,
            )
            surf.set_zorder(10)
            cyl_artists.append(surf)

        for cap_body, cap_color in [(cap_bottom_body, "dimgray"), (cap_top_body, "lightgray")]:
            cap_world = rotate_body_points(cap_body, Rmat)
            poly = Poly3DCollection([cap_world], facecolor=cap_color, alpha=0.9, edgecolor="k", linewidth=0.5)
            poly.set_zorder(10)
            ax3d.add_collection3d(poly)
            cyl_artists.append(poly)

        return cyl_artists

    def update_quivers(idx):
        nonlocal quivers
        for q in quivers:
            q.remove()
        quivers = []
        for vec, c in zip([X_axis[idx], Y_axis[idx], Z_axis[idx]], colors):
            qv = ax3d.quiver(0, 0, 0, *vec, color=c, linewidth=2)
            qv.set_zorder(20)
            quivers.append(qv)

    def render_cylinder_frame(idx, t_label):
        update_quivers(idx)
        draw_cylinder(idx)
        draw_trajectory(idx)
        ax3d.set_title(f"IMU derived orientation — t = {t_label:.2f} s", fontsize=14, fontweight="bold")
        fig3d.canvas.draw()
        buf = np.asarray(fig3d.canvas.buffer_rgba())
        img = cv2.cvtColor(buf, cv2.COLOR_RGBA2BGR)
        return img

    # -----------------------------------------------------------------
    # Video writing: cv2 (FFMPEG backend) with imageio fallback
    # -----------------------------------------------------------------
    os.makedirs(os.path.dirname(os.path.abspath(output_save_path)) or ".", exist_ok=True)

    combined_w = video_w
    fourcc = cv2.VideoWriter_fourcc(*"mp4v")
    writer_cv2 = cv2.VideoWriter(output_save_path, cv2.CAP_FFMPEG, fourcc, target_fps, (combined_w, video_h + cyl_fig_h_px))
    use_cv2_writer = writer_cv2.isOpened()

    writer_imageio = None
    if use_cv2_writer:
        print("Video writer: using cv2.VideoWriter (FFMPEG backend)")
    else:
        print("cv2.VideoWriter failed to open — trying imageio as a fallback...")
        try:
            import imageio
            writer_imageio = imageio.get_writer(output_save_path, fps=target_fps, codec="libx264", quality=8)
            print("Video writer: using imageio (fallback)")
        except Exception as e:
            raise RuntimeError(
                f"Neither cv2.VideoWriter nor imageio can write '{output_save_path}'. "
                f"imageio error: {e}. Try installing imageio-ffmpeg: pip install imageio[ffmpeg]"
            )

    # -----------------------------------------------------------------
    # Main loop
    # -----------------------------------------------------------------
    n_written = 0
    current_src_idx = -1
    last_frame = None
    j = 0
    ok_grab = True

    while True:
        src_idx = int(round(j * playback_speed * fps_video / target_fps))

        if src_idx >= n_input_frames_to_scan:
            break

        while current_src_idx < src_idx:
            ok_grab = cap.grab()
            if not ok_grab:
                break
            current_src_idx += 1
            if current_src_idx == src_idx:
                ret, last_frame = cap.retrieve()
                if not ret:
                    last_frame = None

        if not ok_grab or last_frame is None:
            print(f"Video ended / could not decode source frame {src_idx}")
            break

        video_time = src_idx / fps_video
        t_imu = video_time + offset
        idx = int(np.clip(np.searchsorted(t_full, t_imu), 0, len(t_full) - 1))

        cyl_img = render_cylinder_frame(idx, t_full[idx])

        if cyl_img.shape[1] != combined_w:
            cyl_img = cv2.resize(cyl_img, (combined_w, cyl_fig_h_px))

        combined = np.vstack([last_frame, cyl_img])

        if use_cv2_writer:
            writer_cv2.write(combined)
        else:
            writer_imageio.append_data(cv2.cvtColor(combined, cv2.COLOR_BGR2RGB))

        n_written += 1
        if n_written % 10 == 0:
            print(f"Output frame {n_written}  (from source frame {src_idx}/{n_input_frames_to_scan})  "
                  f"video_t={video_time:.2f}s -> imu_t={t_full[idx]:.2f}s (idx={idx})")

        j += 1

    cap.release()
    if use_cv2_writer:
        writer_cv2.release()
    else:
        writer_imageio.close()
    plt.close(fig3d)

    output_abspath = os.path.abspath(output_save_path)
    if os.path.exists(output_abspath):
        size_mb = os.path.getsize(output_abspath) / 1e6
        print(f"Done: {output_abspath}  ({size_mb:.1f} MB)")
    else:
        print(f"WARNING: the file was not found on disk at this path: {output_abspath}")

    return output_abspath