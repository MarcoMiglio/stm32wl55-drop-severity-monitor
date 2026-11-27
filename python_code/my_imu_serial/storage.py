import os
from datetime import datetime


#====================================================================
#
#  Save raw Sensor data to file
# 
#====================================================================

def save_imu_dump(file_data, prefix="imu"):
    """
    Saves the downloaded binary data to a local file, automatically 
    appending a timestamp to the filename to ensure uniqueness.

    Args:
        file_data (bytearray or bytes): The binary payload to be written to disk.
        prefix (str, optional): A string prefix for the generated filename. 
                                Defaults to "imu".
                                
    Returns:
        None
    """
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    f_name = f"{prefix}_{timestamp}.bin"
    full_path = os.path.join(os.getcwd(), f_name)
    
    try:
        with open(full_path, 'wb') as f:
            f.write(file_data)
        print(f"[SAVED] File saved: {full_path}")
    except Exception as e:
        print(f"[SAVE ERR] File not found: {e}")