import struct
import matplotlib.pyplot as plt
import numpy as np

from .calibrate_magnetometer import MagnetometerCalibrator


#====================================================================
#
#  COMSTANTS
# 
#====================================================================

TARGET_1G = 2048.0  # 1G RAW bits with 16g full scale

# from lis2mdl raw to uT desired by library
# (1 T = 1 Gauss / 1e4) -> 1 uT = 10 mG -> 1.5 mG / LSB = (1.5/10) uT / LSB
RAW_TO_uT = 0.15


#====================================================================
#
#  CALIBRATION RESULTS FORXL AND GY
# 
#====================================================================

def compute_imu_calibration_packet(pos, neg):
    """
    Calculates calibration coefficients (offset and gain) for the Accelerometer (XL) 
    and Gyroscope (GY) based on two complementary static orientations, and packs 
    them into a binary payload for STM32 transmission.

    The Gyroscope offset is calculated as the weighted average of the static readings.
    The Accelerometer offset is the midpoint between the positive and negative 1G readings, 
    while the gain corrects the amplitude to match the target Full Scale range.

    Args:
        pos (dict): A dictionary containing the averaged sensor readings and sample 
                    counts for the positive static orientation.
        neg (dict): A dictionary containing the averaged sensor readings and sample 
                    counts for the flipped (negative) static orientation.

    Returns:
        bytes: A Little-Endian binary string containing the packed calibration data:
               [XL_Offset (int16), XL_Gain (float32), GY_Offset_X (int16), 
               GY_Offset_Y (int16), GY_Offset_Z (int16)].
    """
    
    # Compute GY compensation
    n_gy_tot = pos['cnt_gy'] + neg['cnt_gy']
    if n_gy_tot > 0:
        offset_gy_x = ((pos['gy_avg_x'] * pos['cnt_gy']) + (neg['gy_avg_x'] * neg['cnt_gy'])) / n_gy_tot
        offset_gy_y = ((pos['gy_avg_y'] * pos['cnt_gy']) + (neg['gy_avg_y'] * neg['cnt_gy'])) / n_gy_tot
        offset_gy_z = ((pos['gy_avg_z'] * pos['cnt_gy']) + (neg['gy_avg_z'] * neg['cnt_gy'])) / n_gy_tot
    else:
        offset_gy_x = offset_gy_y = offset_gy_z = 0.0

    # Compute XL compensation
    val_pos, val_neg = pos['xl_main_axis'], neg['xl_main_axis']
    offset_xl = (val_pos + val_neg) / 2.0
    gain_xl = (val_pos - val_neg) / (2.0 * TARGET_1G)

    # Prepara binary pkt for stm32 
    binary_packet = struct.pack('<hf3h', 
        int(round(offset_xl)), gain_xl, 
        int(round(offset_gy_x)), int(round(offset_gy_y)), int(round(offset_gy_z))
    )
    
    print("XL-offset:",int(round(offset_xl)))
    print("XL-gain  :",gain_xl)
    print("GY-X off.:",int(round(offset_gy_x)))
    print("GY-Y off.:",int(round(offset_gy_y)))
    print("GY-Z off.:",int(round(offset_gy_z)))
    
    return binary_packet



#====================================================================
#
#  FIFO decoder and intemediate reulst for xl and gy calib
# 
#====================================================================

def cal_XL_GY(buff):
    """
    Parses a raw Smart FIFO binary buffer to extract and average 
    Accelerometer (XL) and Gyroscope (GY) readings.

    It iterates through the multiplexed buffer, separates the data by sensor 
    tag, calculates the mean for each axis, and identifies the main 
    accelerometer axis (typically the one aligned with gravity).

    Args:
        buff (bytearray or bytes): The raw binary buffer containing 
                                   7-byte chunks of sensor data.

    Returns:
        dict: A dictionary containing:
            - 'xl_avg_x', 'xl_avg_y', 'xl_avg_z' (float): XL axis averages.
            - 'xl_main_axis' (float): The value of the dominant XL axis.
            - 'gy_avg_x', 'gy_avg_y', 'gy_avg_z' (float): GY axis averages.
            - 'cnt_xl', 'cnt_gy' (int): Total valid samples processed for each.
    """
    b_len = len(buff)
    
    sum_xl = {'x': 0, 'y': 0, 'z': 0}
    sum_gy = {'x': 0, 'y': 0, 'z': 0}
    cnt_xl = 0
    cnt_gy = 0
    
    for i in range(0, b_len, 7):
        chunk = buff[i : i+7]
        if len(chunk) < 7:
            break
            
        tag_id = chunk[0] >> 3
        
        if tag_id == 0x02: # ACCELEROMETER
            x, y, z = struct.unpack('<hhh', chunk[1:7])
            sum_xl['x'] += x
            sum_xl['y'] += y
            sum_xl['z'] += z
            cnt_xl += 1

        elif tag_id == 0x01: # GYROSCOPE
            x, y, z = struct.unpack('<hhh', chunk[1:7])
            sum_gy['x'] += x
            sum_gy['y'] += y
            sum_gy['z'] += z
            cnt_gy += 1
            
        elif tag_id == 0x0E: # SHUB0 -> MAGNETOMETER
            skip=1
        else:
            print("tag err", tag_id)
    
    # Results dictionary
    risultati = {
        'xl_avg_x': 0.0, 'xl_avg_y': 0.0, 'xl_avg_z': 0.0, 'xl_main_axis': 0.0,
        'gy_avg_x': 0.0, 'gy_avg_y': 0.0, 'gy_avg_z': 0.0,
        'cnt_xl': cnt_xl, 'cnt_gy': cnt_gy
    }

    # Compute average on XL
    if cnt_xl > 0:
        risultati['xl_avg_x'] = sum_xl['x'] / cnt_xl
        risultati['xl_avg_y'] = sum_xl['y'] / cnt_xl
        risultati['xl_avg_z'] = sum_xl['z'] / cnt_xl
        
        # identify major axis
        risultati['xl_main_axis'] = max(
            risultati['xl_avg_x'], 
            risultati['xl_avg_y'], 
            risultati['xl_avg_z'], 
            key=abs
        )

    # Compute averages on GY
    if cnt_gy > 0:
        risultati['gy_avg_x'] = sum_gy['x'] / cnt_gy
        risultati['gy_avg_y'] = sum_gy['y'] / cnt_gy
        risultati['gy_avg_z'] = sum_gy['z'] / cnt_gy

    return risultati



#====================================================================
#
# Decoder for mag pkts
# 
#====================================================================

def decode_mag_buffer(raw_buffer):
    """
    Parses a raw binary buffer to extract magnetometer data and converts 
    the raw values into microteslas (uT).
    
    Args:
        raw_buffer (bytearray or bytes): The raw binary data buffer containing 
                                         multiplexed sensor readings.
        
    Returns:
        numpy.ndarray: An Nx3 array of floating-point numbers representing 
                       the X, Y, and Z magnetometer readings in uT.
    """
    mag_raw = []
    
    for i in range(0, len(raw_buffer), 7):
        chunk = raw_buffer[i : i+7]
        if len(chunk) < 7:
            break
            
        tag_id = chunk[0] >> 3
        if tag_id == 0x0E: # SHUB0 -> MAGNETOMETER
            x, y, z = struct.unpack('<hhh', chunk[1:7])
            mag_raw.append([x * RAW_TO_uT, y * RAW_TO_uT, z * RAW_TO_uT])
            
    return np.array(mag_raw, dtype=float)




#====================================================================
#
# MAG Calibrator
# 
#====================================================================


def calibrate_MAG(data_matrix, expected_uT=None):
    """
    Filters spatial outliers from magnetometer data and calculates the 
    Hard-Iron and Soft-Iron calibration matrices by fitting an ellipsoid.

    If a specific magnetic field strength is provided, it forces the calibrator 
    to use that exact radius. Otherwise, it estimates the raw magnetic field 
    strength from the filtered data.

    Args:
        data_matrix (numpy.ndarray): An Nx3 array of uncalibrated magnetometer readings.
        expected_uT (float, optional): The expected local magnetic field strength 
                                       in microteslas (uT). Defaults to None.

    Returns:
        tuple: A tuple containing:
            - hard_iron (numpy.ndarray): A 1D array (size 3) representing the offset vector.
            - soft_iron (numpy.ndarray): A 3x3 array representing the transformation matrix.
    """
                
    # ===================================================================
    # OUTLIER FILTER ( Tukey / IQR on Median )
    # ===================================================================
    
    med_x = np.median(data_matrix[:, 0])
    med_y = np.median(data_matrix[:, 1])
    med_z = np.median(data_matrix[:, 2])
    
    distanze_mediane = np.sqrt((data_matrix[:, 0] - med_x)**2 + 
                               (data_matrix[:, 1] - med_y)**2 + 
                               (data_matrix[:, 2] - med_z)**2)
    
    # Quartiles
    Q1 = np.percentile(distanze_mediane, 25)
    Q3 = np.percentile(distanze_mediane, 75)
    IQR = Q3 - Q1
    
    # MAX tollerated Rad
    raggio_max_tollerato = Q3 + (1.5 * IQR)
    
    # Mask data and keep only valid ones
    maschera_buoni = distanze_mediane <= raggio_max_tollerato
    data_matrix = data_matrix[maschera_buoni]
    
    # ================= NOW DATA MATRIX Has filtered outliers
    
    if expected_uT is not None:
        # Use the explicit value provided by the user
        raw_rad = float(expected_uT)
    else:
        # Estimate the radius from the filtered data's centroid
        
        # define mean raw radius
        cx = np.mean(data_matrix[:, 0])
        cy = np.mean(data_matrix[:, 1])
        cz = np.mean(data_matrix[:, 2])

        rawR = np.sqrt((data_matrix[:, 0] - cx)**2 + 
                      (data_matrix[:, 1] - cy)**2 + 
                      (data_matrix[:, 2] - cz)**2)

        raw_rad = float(np.mean(rawR))

    # Init calibrator
    calibrator = MagnetometerCalibrator(magnetic_field_strength=raw_rad)

    # Fit elippsoid
    calibrator.calibrate(data_matrix)
    
    
    # After 1st calibration remove points with high residuous
    data_calib_check = calibrator.apply_calibration(data_matrix)
    residui = np.abs(np.sqrt(np.sum(data_calib_check**2, axis=1)) - raw_rad)
    soglia = np.percentile(residui, 95)  # Remove worst 5%
    mask = residui < soglia
    data_clean = data_matrix[mask]

    # Fit on data cleaned
    calibrator2 = MagnetometerCalibrator(magnetic_field_strength=raw_rad)
    calibrator2.calibrate(data_clean)
    
    
    
    # Extract correction
    hard_iron = calibrator2.b.flatten() # Vector 3x1 float
    soft_iron = calibrator2.A_1         # matrix 3x3 float

    print(f" -> Hard-Iron (b)   : {hard_iron[0]:.1f}, {hard_iron[1]:.1f}, {hard_iron[2]:.1f}")
    print(f" -> Soft-Iron (A_1) : \n{soft_iron}")

    # plot pre-calib data
    calibrator.plot_data(data_matrix, "RAW", save_prefix="raw")

    # post calib data
    data_calib = calibrator.apply_calibration(data_clean)
    calibrator.plot_data(data_calib, "CALIBRATED", save_prefix="cal")

    #plt.show()
    
    return hard_iron, soft_iron



#====================================================================
#
# MAG Calibrator
# 
#====================================================================

class LiveMagPlotter:
    """
    Manages a real-time 3D scatter plot for magnetometer calibration data.

    This class utilizes Matplotlib's interactive mode (plt.ion) to dynamically 
    accumulate and visualize sensor readings. It ensures isotropic scaling of 
    the 3D axes so that spherical or ellipsoidal data points are not visually 
    distorted.
    """
    
    def __init__(self):
        """Initializes the plotter state and enables interactive plotting."""
        #plt.ion()
        self.fig = None
        self.ax = None
        self.xs_accumulated = []
        self.ys_accumulated = []
        self.zs_accumulated = []
        
    def reset(self):
        self.xs_accumulated = []
        self.ys_accumulated = []
        self.zs_accumulated = []
        if self.ax is not None:
            self.ax.cla()

    def update_plot(self, raw_buffer):
        """
        Decodes a raw binary buffer, accumulates the new data points, and 
        refreshes the 3D plot.

        Args:
            raw_buffer (bytearray or bytes): The raw binary buffer containing 
                                             multiplexed magnetometer data.
        """
        new_data = decode_mag_buffer(raw_buffer)
        
        if len(new_data) == 0:
            return

        # Extract X, Y, Z coordinates and convert them from uT to milliGauss (1 uT = 10 mG)
        self.xs_accumulated.extend(new_data[:, 0] * 10) 
        self.ys_accumulated.extend(new_data[:, 1] * 10)
        self.zs_accumulated.extend(new_data[:, 2] * 10)

        num_samples = len(self.xs_accumulated)

        # Create the figure and 3D axis only on the first call, or if the user closed the window
        if self.fig is None or not plt.fignum_exists(self.fig.number):
            self.fig = plt.figure(figsize=(8, 8))
            self.ax = self.fig.add_subplot(111, projection='3d')
            self.fig.canvas.manager.set_window_title("Magnetometer calibration 3D")
        
        self.ax.cla()
        self.ax.scatter(self.xs_accumulated, self.ys_accumulated, self.zs_accumulated, c='b', marker='.', alpha=0.5)
        self.ax.set_title(f"Accumulated points: {num_samples}")
        self.ax.set_xlabel("X [mG]")
        self.ax.set_ylabel("Y [mG]")
        self.ax.set_zlabel("Z [mG]")
        
        # === Isotropic Axes ===
        xs, ys, zs = self.xs_accumulated, self.ys_accumulated, self.zs_accumulated
        max_range = np.array([max(xs)-min(xs), max(ys)-min(ys), max(zs)-min(zs)]).max() / 2.0
        mid_x = (max(xs)+min(xs)) * 0.5
        mid_y = (max(ys)+min(ys)) * 0.5
        mid_z = (max(zs)+min(zs)) * 0.5
        
        self.ax.set_xlim(mid_x - max_range, mid_x + max_range)
        self.ax.set_ylim(mid_y - max_range, mid_y + max_range)
        self.ax.set_zlim(mid_z - max_range, mid_z + max_range)
        
        self.fig.canvas.draw()
        self.fig.canvas.flush_events()
        plt.pause(0.001)
        
    def close(self):
        """Close safetly the plot."""
        if self.fig is not None:
            plt.close(self.fig)
            self.fig = None
            self.ax = None