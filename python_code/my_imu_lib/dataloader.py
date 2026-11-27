from pathlib import Path
from typing import List, Dict, Union
from pathlib import Path
from collections import Counter
import struct
import ctypes
import numpy as np
import pandas as pd
from typing import Tuple




#====================================================================
#
#  CONSTANTS
# 
#====================================================================

FIFO_TAG_MAPPING = {
    0x01: "GYRO_NC",
    0x02: "ACCEL_NC",
    0x03: "TEMP",
    0x04: "TIMESTAMP",
    0x05: "CFG_CHANGE",
    0x06: "ACCEL_NC_T2",
    0x07: "ACCEL_NC_T1",
    0x08: "ACCEL_2C",
    0x09: "ACCEL_3C",
    0x0A: "GYRO_NC_T2",
    0x0B: "GYRO_NC_T1",
    0x0C: "GYRO_2C",
    0x0D: "GYRO_3C",
    0x0E: "SHUB_S0",
    0x0F: "SHUB_S1",
    0x12: "STEP_COUNTER",
    0x19: "SHUB_NACK",
    0x1E: "USR_META",
    0x1F: "USR_TIMESTAMP"  
}

IMU_PKT_SIZE = 7  # FIFO pkt size in bytes

SCAN_CHUNK_PKTS = 4096


#====================================================================
#
#  LOAD TIME CORRECTION FACTORS (Based on IMU internal registers)
# 
#====================================================================
def compute_silicon_timings(freq_fine_u: int, nominal_odr: float = 104.0) -> Dict[str, float]:
    """
    Calculates the actual ODR (Output Data Rate) and actual sampling period (Ts) 
    of the STMicroelectronics silicon based on the unsigned fine-tuning byte value.

    Args:
        freq_fine_u (int): The unsigned 8-bit fine-tuning byte value extracted 
            from the sensor's register/packet.
        nominal_odr (float, optional): The standard nominal Output Data Rate 
            configured for the sensor in Hz. Defaults to 104.0.

    Returns:
        Dict[str, float]: A dictionary containing the calculated timing parameters:
            - 'odr_actual': The true, calibrated Output Data Rate in Hz.
            - 'ts_actual': The true sampling period (Ts) in seconds.
    """

    freq_fine_s = struct.unpack('b', struct.pack('B', freq_fine_u))[0]
    
    # Correction factor for CLOCK (0.15% per LSB) -> see lsm6dsox datasheet for more details
    clock_scale = 1.0 + (0.0015 * freq_fine_s)
    
    ts_actual = 1.0 / (40000.0 * clock_scale)
    
    # Sync based on FIFO ODR
    if abs(nominal_odr - 104.0) < 1.0:
        odr_base = 6667.0 / 64.0
    elif abs(nominal_odr - 208.0) < 1.0:
        odr_base = 6667.0 / 32.0
    elif abs(nominal_odr - 52.0) < 1.0:
        odr_base = 6667.0 / 128.0
    else:
        odr_base = nominal_odr
        
    odr_actual = odr_base * clock_scale
    
    # theoretical Timestamp ticks in between 2 samples at given ODR
    time_cnts = round(1.0 / (ts_actual * odr_actual))

    return {
        "odr_actual": float(odr_actual),
        "ts_actual": float(ts_actual),
        "time_cnts": int(time_cnts)
    }


#====================================================================
#
#  FIFO SCAN
# 
#====================================================================

def scan_fifo_packets(file_path: Union[str, Path]) -> Dict[str, int]:
    """
    Reads a binary dump from the LSM6DSOX FIFO and calculates the occurrence 
    count for each packet tag.

    Args:
        file_path (Union[str, Path]): The absolute or relative path of the 
            binary dump file to be scanned. Can be passed as a string or a Path object.

    Returns:
        Dict[str, int]: A frequency dictionary mapping each packet type to its 
            total count, where the keys are the tag identifiers (e.g., sensor names 
            or hex tags) and the values are the total number of packets found.
    """
    safe_path = Path(file_path)
    if not safe_path.exists():
        raise FileNotFoundError(f"File not present: {safe_path}")

    tag_counts = Counter()

    with open(safe_path, 'rb') as f:
        while True:
            packet = f.read(7)
            if len(packet) < 7:
                break

            raw_tag = (packet[0] >> 3) & 0x1F
            tag_name = FIFO_TAG_MAPPING.get(raw_tag, f"UNKNOWN_0x{raw_tag:02X}")
            
            tag_counts[tag_name] += 1

    return dict(tag_counts)



#====================================================================
#
#  DEFINE MOTION SEQUENCES / MISSING SEQUENCES
# 
#====================================================================

def find_batch_markers(
    file_path: Union[str, Path], pkt_size: int = IMU_PKT_SIZE
) -> List[Dict[str, int]]:
    """
    Scans an IMU binary file to catalog every ping-pong batch marker (tag 0x1E).

    Args:
        file_path (Union[str, Path]): The absolute or relative path of the
            binary file to scan. Can be passed as a string or a Path object.
        pkt_size (int, optional): The byte size of a single IMU packet
            written in the file. Defaults to the IMU_PKT_SIZE constant.
    Returns:
        List[Dict[str, int]]: A list of dictionaries, where each element represents
            a cataloged batch and contains the following keys:
            - 'batch_id': Progressive numerical identifier of the batch.
            - 'seq': The sequence number extracted from the marker.
            - 'marker_byte': The absolute byte index of the marker packet.
            - 'start_byte': The absolute byte index where the batch data starts.
            - 'end_byte': The absolute byte index where the batch data ends.
            - 'size_bytes': The total byte size of the isolated batch.
    """
    safe_path = Path(file_path)
    if not safe_path.exists():
        raise FileNotFoundError(f"Binary file not present: {safe_path}")
    batch_catalog = []
    chunk_size = pkt_size * SCAN_CHUNK_PKTS
    absolute_pos = 0
    with open(safe_path, "rb") as f:
        while True:
            chunk = f.read(chunk_size)
            if not chunk:
                break
            for i in range(0, len(chunk) - pkt_size + 1, pkt_size):
                curr_tag = (chunk[i] >> 3) & 0x1F
                if curr_tag == 0x1E:
                    marker_pos = absolute_pos + i

                    seq = struct.unpack('>I', chunk[i+1 : i+5])[0]

                    if batch_catalog:
                        prev = batch_catalog[-1]
                        prev["end_byte"] = marker_pos
                        prev["size_bytes"] = marker_pos - prev["start_byte"]

                    batch_catalog.append({
                        "batch_id": len(batch_catalog),
                        "seq": seq,
                        "marker_byte": marker_pos,
                        "start_byte": marker_pos + pkt_size,
                        "end_byte": None,
                        "size_bytes": None
                    })
            absolute_pos += len(chunk)
    if batch_catalog:
        last = batch_catalog[-1]
        last["end_byte"] = absolute_pos
        last["size_bytes"] = absolute_pos - last["start_byte"]
    return batch_catalog


def find_motion_sequences(
    file_path: Union[str, Path], pkt_size: int = IMU_PKT_SIZE
) -> List[Dict[str, int]]:
    """
    Scans an IMU binary file to catalog the start, end, and timestamp 
    of each motion sequence delimited by the EOS tag (0x1F).
    
    Args:
        file_path (Union[str, Path]): The absolute or relative path of the 
            binary file to scan. Can be passed as a string or a Path object.
        pkt_size (int, optional): The byte size of a single IMU packet 
            written in the file. Defaults to the IMU_PKT_SIZE constant.

    Returns:
        List[Dict[str, int]]: A list of dictionaries, where each element represents 
            a cataloged sequence and contains the following keys:
            - 'seq_id': Progressive numerical identifier of the sequence.
            - 'start_byte': The absolute byte index where the data block starts.
            - 'end_byte': The absolute byte index where the data block ends.
            - 'stop_time_raw': The raw end-of-motion timestamp extracted from the EOS tag.
            - 'size_bytes': The total byte size of the isolated sequence.
    """
    safe_path = Path(file_path)
    if not safe_path.exists():
        raise FileNotFoundError(f"Binary file not present: {safe_path}")

    sequence_catalog = []
    chunk_size = pkt_size * SCAN_CHUNK_PKTS

    absolute_pos = 0
    current_seq_start = 0

    with open(safe_path, "rb") as f:
        while True:
            chunk = f.read(chunk_size)
            if not chunk:
                break

            for i in range(0, len(chunk) - pkt_size + 1, pkt_size):
                curr_tag = (chunk[i] >> 3) & 0x1F

                if curr_tag == 0x1F:
                    end_pos = absolute_pos + i + pkt_size
                    
                    stop_time = struct.unpack('>I', chunk[i+1 : i+5])[0]
                    mot_dur   = struct.unpack('>H', chunk[i+5 : i+7])[0] 

                    sequence_catalog.append({
                        "seq_id": len(sequence_catalog),
                        "start_byte": current_seq_start,
                        "end_byte": end_pos,
                        "stop_time_raw": stop_time,
                        "mot_dur_S": mot_dur/10,
                        "size_bytes": end_pos - current_seq_start
                    })

                    current_seq_start = end_pos

            absolute_pos += len(chunk)

    return sequence_catalog



#====================================================================
#
#  FIFO DECOMPRESSION
# 
#====================================================================

def extract_motion_sequence(
    buff: bytes, 
    all_sens_on: bool,
    odr_actual: float,
    ts_actual: float,
    time_cnts: int
) -> Tuple[pd.DataFrame, pd.DataFrame, pd.DataFrame]:
    """
    Elaborate FIFO binary samples read from LSM6DSOX.
    The function automatically recognizes FIFO TAGs (see datasheet) and applies 
    decompression rules for recosntructing the sequence.
    
    ARGS:
    - buff = raw binary buffer
    - all_sens_on = True if all sensors were active during the motion.
                    If False the code waits for cfg_change pkts from the IMU before considering a sensor stable. 
                      This only happens if motion interrupts were active on the HW
    - odr_actual = measured output data rate from the fifo (i.e. sampling frequency)
    - ts_actual  = actual sensitivity for one LSB of timestamp PKT in the sensor' FIFO 8nominal 25*1e-6)
    - time_cnt   = nominal raw time_cnts a FIFO timestamp pkt has to count before completing a full ODR cycle
    
    RETURN:
        (df_accel, df_gyro, df_mag)
    """
    buff_xl = {'time': [], 'ax': [], 'ay': [], 'az': []}
    buff_gy = {'time': [], 'gx': [], 'gy': [], 'gz': []}
    buff_mg = {'time': [], 'mx': [], 'my': [], 'mz': []}

    last_raw_ts = None
    hw_base_time = 0
    oldTagCNT = currTagCNT = time_anchor = curr_Ts = raw_ts = 0
    acc_skip_next = acc_anchor = 0
    acc_stable_time = 0
    gyro_on = gyro_skip_next = gy_anchor = 0
    gyro_on = all_sens_on
    
    mag_on  = all_sens_on
    mag_skip_next = 0
    mag_stable_time = 0
    
    last_NC_XL = {'time': 0, 'raw_x': 0, 'raw_y': 0, 'raw_z': 0}
    last_NC_GY = {'time': 0, 'raw_x': 0, 'raw_y': 0, 'raw_z': 0}
    
    i = 0

    def xl_sample_valid(t):
        stability_window = 3 * time_cnts * ts_actual

        # Small tolerance for floating-point timestamp reconstruction
        eps = 0.0001  # 0.1 ms

        return (
            (t >= acc_stable_time)
            or
            (t < acc_stable_time - stability_window - eps)
        )
    
    while i < len(buff):
        chunk = buff[i : i + IMU_PKT_SIZE]
        curr_tag = (chunk[0] >> 3) & 0x1F
        
        if curr_tag == 0x1F or curr_tag == 0x1E:
            # EOS is useful to detect end of motion and prepare results for that motion slice
            # on HW side. On python this function is simply preparing a unique "big" - DF 
            # All the processing is done afterwards -> Ignore EOS HERE!
            
            pass  # EOS detected 
            
            
        else:
            currTagCNT = (chunk[0] & 0x06) >> 1
            tagParity  = (chunk[0] & 0x01)
        
            if (currTagCNT != oldTagCNT) and (time_anchor == 1):
                if currTagCNT < oldTagCNT: 
                    diff_cnt = currTagCNT + 4 - oldTagCNT
                else:
                    diff_cnt = currTagCNT - oldTagCNT

                curr_Ts += diff_cnt / odr_actual

            # --- CFG CHANGE ---
            if curr_tag == 0x05:
                x_h, y_l, y_h, z_l, z_h = chunk[2], chunk[3], chunk[4], chunk[5], chunk[6]

                xl_hm_mode = (y_l >> 4) & 0x01 
                xl_ulp_en  = (y_l >> 5) & 0x01 
                bdr_shub   = y_h & 0x0F        
                gyro_startup = (y_h >> 6) & 0x01 
                bdr_gy     = (z_h >> 4) & 0x0F 

                if ((xl_ulp_en == 1) and (not xl_hm_mode)) or ((xl_ulp_en == 0) and xl_hm_mode):
                    acc_skip_next = 1

                if bdr_gy == 0x00:
                    gyro_on = 0
                elif (not gyro_on) and (not gyro_startup):
                    gyro_on = 1
                    gyro_skip_next = 1
                    
                if (not mag_on) and (bdr_shub != 0):
                    mag_skip_next = True
                    mag_on = True
                elif mag_on and (bdr_shub == 0):
                    mag_on = False

            # --- TIMESTAMP ---
            elif curr_tag == 0x04:
                time_anchor = 1
                raw_ts = struct.unpack('<I', chunk[1:5])[0]
                
                if last_raw_ts is None:
                    hw_base_time = raw_ts * ts_actual
                else:
                    delta_ticks = (raw_ts - last_raw_ts) & 0xFFFFFFFF
                    hw_base_time += (delta_ticks * ts_actual)
                    
                if acc_skip_next:
                    raw_temp = (raw_ts + 3 * time_cnts) & 0xFFFFFFFF  
                    acc_skip_next = False
                    acc_stable_time = raw_temp * ts_actual
                elif acc_stable_time is None:  # <-- Corretto "== None"
                    raw_temp = (raw_ts - 20 * time_cnts) & 0xFFFFFFFF  
                    acc_stable_time = raw_temp * ts_actual
                
                if mag_skip_next:
                    raw_temp = int(raw_ts + 0.06 * time_cnts * odr_actual) & 0xFFFFFFFF  
                    mag_stable_time = raw_temp * ts_actual
                    mag_skip_next = False
            
                last_raw_ts = raw_ts
                curr_Ts = hw_base_time

            # --- PROCESS DATA ---
            elif time_anchor == 1:

                #-- ACCELEROMETER --
                if curr_tag in (0x02, 0x06, 0x07, 0x08, 0x09):
                    
                    #-- NC ACCEL --#
                    if curr_tag in (0x02, 0x06, 0x07):
                        if curr_tag == 0x06:
                            curr_time = curr_Ts - (2 / odr_actual)
                        elif curr_tag == 0x07:
                            curr_time = curr_Ts - (1 / odr_actual)
                        else:
                            curr_time = curr_Ts 

                        raw_x, raw_y, raw_z = struct.unpack('<hhh', chunk[1:7])
                        last_NC_XL = {'time': curr_time, 'raw_x': raw_x, 'raw_y': raw_y, 'raw_z': raw_z}
                        
                        if xl_sample_valid(curr_time):
                            buff_xl['time'].append(curr_time)
                            buff_xl['ax'].append(raw_x)
                            buff_xl['ay'].append(raw_y)
                            buff_xl['az'].append(raw_z)
                        
                        acc_anchor = 1
                    
                    #-- ACCEL COMPRESSED --#
                    elif curr_tag in (0x08, 0x09) and (acc_anchor == 1):
                        
                        #-- ACCEL 2C --#
                        if curr_tag == 0x08:
                            dx2, dy2, dz2, dx1, dy1, dz1 = struct.unpack('<bbbbbb', chunk[1:7])
                            
                            t2 = curr_Ts - (2 / odr_actual)
                            x2 = ctypes.c_int16(last_NC_XL['raw_x'] + dx2).value
                            y2 = ctypes.c_int16(last_NC_XL['raw_y'] + dy2).value
                            z2 = ctypes.c_int16(last_NC_XL['raw_z'] + dz2).value
                            last_NC_XL = {'time': t2, 'raw_x': x2, 'raw_y': y2, 'raw_z': z2}
                            if xl_sample_valid(t2):
                                buff_xl['time'].append(t2)
                                buff_xl['ax'].append(x2)
                                buff_xl['ay'].append(y2)
                                buff_xl['az'].append(z2)

                            t1 = curr_Ts - (1 / odr_actual)
                            x1 = ctypes.c_int16(last_NC_XL['raw_x'] + dx1).value
                            y1 = ctypes.c_int16(last_NC_XL['raw_y'] + dy1).value
                            z1 = ctypes.c_int16(last_NC_XL['raw_z'] + dz1).value
                            last_NC_XL = {'time': t1, 'raw_x': x1, 'raw_y': y1, 'raw_z': z1}
                            if xl_sample_valid(t1):
                                buff_xl['time'].append(t1)
                                buff_xl['ax'].append(x1)
                                buff_xl['ay'].append(y1)
                                buff_xl['az'].append(z1)

                        #-- ACCEL 3C --#
                        elif curr_tag == 0x09:
                            words = struct.unpack('<HHH', chunk[1:7])
                            offsets = [-2.0, -1.0, 0.0]  # Correpsonding to T2, T1, T0

                            for w, offset in zip(words, offsets):
                                # Extract Delta (5 bits)
                                dx = (((w >>  0) & 0x1F) ^ 0x10) - 0x10
                                dy = (((w >>  5) & 0x1F) ^ 0x10) - 0x10
                                dz = (((w >> 10) & 0x1F) ^ 0x10) - 0x10

                                # Time and cast to int16_t (keep overflow controlled)
                                t = curr_Ts + (offset / odr_actual)
                                x = ctypes.c_int16(last_NC_XL['raw_x'] + dx).value
                                y = ctypes.c_int16(last_NC_XL['raw_y'] + dy).value
                                z = ctypes.c_int16(last_NC_XL['raw_z'] + dz).value

                                last_NC_XL = {'time': t, 'raw_x': x, 'raw_y': y, 'raw_z': z}

                                # 4. Salvataggio
                                if xl_sample_valid(t):
                                    buff_xl['time'].append(t)
                                    buff_xl['ax'].append(x)
                                    buff_xl['ay'].append(y)
                                    buff_xl['az'].append(z)
                        
                        #-- Anchor not available --
                        else:
                            # Compressed sample without reference val to decompress it -> SKIP
                            pass 

                #-- GYROSCOPE --
                elif (curr_tag in (0x01, 0x0A, 0x0B, 0x0C, 0x0D)) and (gyro_on == 1):
                    
                    #-- UNCOMPRESSED GYRO --
                    if curr_tag in (0x01, 0x0A, 0x0B):
                    
                        process_sample = False
                        curr_time = 0.0

                        if curr_tag == 0x0A:    # GY_NC_T2
                            if gyro_skip_next == 0:
                                curr_time = curr_Ts - (2.0 / odr_actual)
                                process_sample = True

                        elif curr_tag == 0x0B:  # GY_NC_T1
                            if gyro_skip_next == 0:
                                curr_time = curr_Ts - (1.0 / odr_actual)
                                process_sample = True
                            else:
                                gyro_skip_next = 0

                        elif curr_tag == 0x01:  # GY_NC_T0
                            if gyro_skip_next == 1:
                                gyro_skip_next = 0

                            curr_time = curr_Ts
                            process_sample = True

                        if process_sample:
                            raw_x, raw_y, raw_z = struct.unpack('<hhh', chunk[1:7])

                            last_NC_GY = {
                                'time': curr_time, 
                                'raw_x': raw_x, 
                                'raw_y': raw_y, 
                                'raw_z': raw_z
                            }

                            buff_gy['time'].append(curr_time)
                            buff_gy['gx'].append(raw_x)
                            buff_gy['gy'].append(raw_y)
                            buff_gy['gz'].append(raw_z)

                            gy_anchor = 1
                            
                    #-- COMPRESSED GYRO --#
                    elif (curr_tag in (0x0C,0x0D) and (gy_anchor == True)):
                        
                        #-- GY_2XC --#
                        if (curr_tag == 0x0C):

                            # Grab 6 bytes
                            deltas = struct.unpack('<6b', chunk[1:7])
                            
                            # (offset_time, (dx, dy, dz))
                            steps = [
                                (-2.0, deltas[0:3]),  # 1st 3 for T2 sample
                                (-1.0, deltas[3:6])   # 2nd 3 for T1 sample
                            ]

                            for offset, (dx, dy, dz) in steps:
                                t = curr_Ts + (offset / odr_actual)
                                x = ctypes.c_int16(last_NC_GY['raw_x'] + dx).value
                                y = ctypes.c_int16(last_NC_GY['raw_y'] + dy).value
                                z = ctypes.c_int16(last_NC_GY['raw_z'] + dz).value

                                last_NC_GY = {'time': t, 'raw_x': x, 'raw_y': y, 'raw_z': z}

                                buff_gy['time'].append(t)
                                buff_gy['gx'].append(x)
                                buff_gy['gy'].append(y)
                                buff_gy['gz'].append(z)
                                
                        #-- GY_3XC --#
                        elif curr_tag == 0x0D:
                            words = struct.unpack('<HHH', chunk[1:7])
                            offsets = [-2.0, -1.0, 0.0]  # T-2, T-1, T0

                            for w, offset in zip(words, offsets):
                                # Extract 5 bit pkts
                                dx = (((w >>  0) & 0x1F) ^ 0x10) - 0x10
                                dy = (((w >>  5) & 0x1F) ^ 0x10) - 0x10
                                dz = (((w >> 10) & 0x1F) ^ 0x10) - 0x10

                                t = curr_Ts + (offset / odr_actual)
                                x = ctypes.c_int16(last_NC_GY['raw_x'] + dx).value
                                y = ctypes.c_int16(last_NC_GY['raw_y'] + dy).value
                                z = ctypes.c_int16(last_NC_GY['raw_z'] + dz).value

                                last_NC_GY = {'time': t, 'raw_x': x, 'raw_y': y, 'raw_z': z}

                                buff_gy['time'].append(t)
                                buff_gy['gx'].append(x)
                                buff_gy['gy'].append(y)
                                buff_gy['gz'].append(z)
                        
                        # -- Compressed GY with no anchor --
                        else:
                            # Must skip this pkt
                            pass
                    

                #-- MAGNETOMETER --
                elif curr_tag == 0x0E:
                    if mag_on and (curr_Ts > mag_stable_time):
                        raw_x, raw_y, raw_z = struct.unpack('<hhh', chunk[1:7])
                        buff_mg['time'].append(curr_Ts)
                        buff_mg['mx'].append(raw_x)
                        buff_mg['my'].append(raw_y)
                        buff_mg['mz'].append(raw_z)
                 
                
                
            oldTagCNT = currTagCNT
            
            ################################ CODE BELOW IS EXECUTED AT EVERY CYCLE

        #oldTagCNT = currTagCNT
        i += IMU_PKT_SIZE
        

    # 2. CONVERSIONE E RILASCIO DEI DATI PULITI
    return pd.DataFrame(buff_xl), pd.DataFrame(buff_gy), pd.DataFrame(buff_mg)