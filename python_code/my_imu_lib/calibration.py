import numpy as np
import pandas as pd
from typing import Dict, Tuple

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
#  CALIBRATION PROFILES
# 
#====================================================================

_DATABASE_SENSORS = {
    # RED supply cable
    "PEBBLE_01": {
        "freq_fine_u": 253,  # CAL FACTOR FOR Output Data Rate (ODR) & Timestamping
        "accel": {
            "offset": np.array([63.0, -37.0, -16.0]),
            "sens": np.array([1.0081109297902962, 0.9957850406044408, 0.9988416169819079]) 
        },
        "gyro": {
            "offset": np.array([-12.0, -1.0, -7.0]),
        },
        "mag": { # Offset in milligauss
            "offset": np.array([-92, 106, 703]),
            "matrix": np.array([
                [ 1.08687084,  0.01092986, -0.03118448],
                [ 0.01092986,  1.05776886, -0.01405247],
                [-0.03118448, -0.01405247,  0.99429246]
            ])
        }
    },
    
    # BROWN/ORANGE supply cable
    "PEBBLE_02": {
        "freq_fine_u": 253,  # CAL FACTOR FOR Output Data Rate (ODR) & Timestamping
        "accel": {
            "offset": np.array([6.0, 23.0, -32.0]),
            "sens": np.array([1.00775826, 0.997055233, 0.999324739]) 
        },
        "gyro": {
            "offset": np.array([-6.0, -13.0, -7.0]),
        },
        "mag": { # Offset in milligauss
            "offset": np.array([-89, 160, -99]),
            "matrix": np.array([
                [ 1.01865986,  0.02955478, -0.00400089],
                [ 0.02955478,  1.00137262, -0.00860513],
                [-0.00400089, -0.00860513,  1.00902535]
            ])
        }
    }

    # ... PEBBLE_03, PEBBLE_04 ... RFU
}


#====================================================================
#
#  LOAD CALIBRATION PROFILE
# 
#====================================================================

def get_sensor_profile(sensor_id: str) -> dict:
    """
    Extract calibration curves (XL; GY; MAG) for the specified sensor ID.
    """
    cleaned_id = str(sensor_id).strip().upper()
    
    if cleaned_id not in _DATABASE_SENSORS:
        known_cals = ", ".join(_DATABASE_SENSORS.keys())
        raise KeyError(f"Dictionary '{cleaned_id}' not found! Available IDs: [{known_cals}]")
        
    return _DATABASE_SENSORS[cleaned_id]



#====================================================================
#
#  CALIBRATE RAW DATAFRAMES
# 
#====================================================================
def apply_calibration_and_align(
    df_xl: pd.DataFrame, 
    df_gy: pd.DataFrame, 
    df_mg: pd.DataFrame, 
    calib: Dict,
    align_time: bool = True
) -> Tuple[pd.DataFrame, pd.DataFrame, pd.DataFrame]:
    """
    Convert raw values to physicalisme ones (mg, dps, mGauss).
    
    Params:
    - 3 dataframes containing the data... Format ('time','x','y','z')
    - Calib dictionary (loaded from sensor_cal_profiles.py
    - align_time (default True) -> Ensures all 3 sensors start from timestamp of the latest sensor entering measuring state
    """
    
    # ACCEL: calib_val = (raw-offset)*sensitivity
    raw_acc = df_xl[['ax', 'ay', 'az']].values
    #calib_acc = (raw_acc - calib['accel']['offset']) * calib['accel']['sens'] * XL_MG_LSB
    calib_acc = raw_acc * XL_MG_LSB
    
    df_xl_cal = df_xl[['time']].copy()
    df_xl_cal[['ax_mg', 'ay_mg', 'az_mg']] = calib_acc

    # ACCEL: calib_val = (raw-offset)*sensitivity (sensitivity is default one derived from the DS)
    raw_gy = df_gy[['gx', 'gy', 'gz']].values
    #calib_gy = (raw_gy - calib['gyro']['offset']) * GY_DPS_LSB
    calib_gy = raw_gy * GY_DPS_LSB
    
    df_gy_cal = df_gy[['time']].copy()
    df_gy_cal[['gx_dps', 'gy_dps', 'gz_dps']] = calib_gy

    # MAGNETOMETER: calib_val = (raw-Hard Iron)*Soft Iron correction Matrix
    raw_mg = df_mg[['mx', 'my', 'mz']].values
    mg_mgauss = raw_mg * MG_MGAUSS_LSB
    
    calib_mg = np.dot(mg_mgauss - calib['mag']['offset'], calib['mag']['matrix'].T)
    
    df_mg_cal = df_mg[['time']].copy()
    df_mg_cal[['mx_mgauss', 'my_mgauss', 'mz_mgauss']] = calib_mg

    # Time alignment between the 3 sensors 
    if align_time:
        start_time_xl = df_xl_cal['time'].iloc[0]
        start_time_gy = df_gy_cal['time'].iloc[0]
        
        # exclude magnetometer if not present
        if (not df_mg_cal.empty):
            start_time_mg = df_mg_cal['time'].iloc[0]
        else:
            start_time_mg = 0
        
        common_start = max(start_time_xl, start_time_gy, start_time_mg)

        df_xl_cal = df_xl_cal[df_xl_cal['time'] >= common_start].reset_index(drop=True)
        df_gy_cal = df_gy_cal[df_gy_cal['time'] >= common_start].reset_index(drop=True)
        df_mg_cal = df_mg_cal[df_mg_cal['time'] >= common_start].reset_index(drop=True)
        
        # Make sure sensors start from zero
        #df_xl_cal['time'] -= common_start
        #df_gy_cal['time'] -= common_start
        #df_mg_cal['time'] -= common_start

    return df_xl_cal, df_gy_cal, df_mg_cal