from enum import IntEnum
import serial
import struct
from datetime import datetime, timedelta

import time

# %%
from my_imu_serial.storage import save_imu_dump
from my_imu_serial.ser_calib import (
    compute_imu_calibration_packet,
    cal_XL_GY,
    decode_mag_buffer,
    calibrate_MAG,
    LiveMagPlotter,
)
from my_imu_serial.serial import read_binary_payload, select_serial

# %%
class MainCommand(IntEnum):
    SD_ACTION = 0x01
    IMU_CALIBRATION = 0x02
    START_LOGGING = 0x03
    RESET = 0x04
    QUIT = 0xFF
    
# IDENTIFY CALIBRATION ENUM (IMU calibration phase)
class ImuCalibType(IntEnum):
    XL_X = 0x00
    XL_Y = 0x01
    XL_Z = 0x02
    MAG  = 0x03
    
class ImuCalAxis(IntEnum):
    X = 0x00
    Y = 0x01
    Z = 0x02

# COMMANDS SHARED WITH STM32-SIDE
class Command(IntEnum):
    START_LOGGING = 0x03
    
    SD_ENTER  = 0x10
    SD_LIST   = 0x11
    SD_DELETE = 0x12
    SD_READ   = 0x13
    SD_EXIT   = 0x14
    
    IMU_CAL_ENTER    = 0x20
    IMU_CAL_CAPTURE  = 0x21
    IMU_CAL_RESULT   = 0x22
    IMU_CAL_EXIT     = 0x23
    
    IMU_MAG_CAPTURE  = 0x24
    IMU_MAG_RESULT   = 0x25

# SERIAL STATUS SHARED WITH STM32-SIDE
class Status(IntEnum):
    OK                = 0x00
    ERR_GENERIC       = 0x01
    ERR_BUSY          = 0x02
    ERR_INVALID_STATE = 0x03
    ERR_INVALID_PARAM = 0x04
    ERR_FATFS         = 0x05
    ERR_INVALID_CMD   = 0x06

# %%


# %% [markdown]
# ### Main menu

# %%
def main_menu(sys_dirty=False):
    while True:
        print("\n====================")
        print("     MAIN MENU")
        print("====================")
        print("[0] Action on SD")
        print("[1] Calibrate IMU")

        if not sys_dirty:
            print("[2] Start logging")
        else:
            print("[2] Start logging  [NOT AVAILABLE - reset required]")

        print("[R] Reset system")
        print("[Q] Quit")

        choice = input("\n> ").strip().upper()

        if choice == "0":
            return MainCommand.SD_ACTION

        elif choice == "1":
            return MainCommand.IMU_CALIBRATION

        elif choice == "2":
            if sys_dirty:
                print("\nERR: reset required before starting")
                continue

            return MainCommand.START_LOGGING

        elif choice == "R":
            return MainCommand.RESET

        elif choice == "Q":
            return MainCommand.QUIT

        else:
            print("\nInvalid selection")

# %% [markdown]
# ### Utilities

# %%
SOF_1 = 0xAA
SOF_2 = 0x55

def build_frame(cmd, payload=b""):

    if len(payload) > 255:
        raise ValueError("Payload too large")

    length = len(payload)

    crc = int(cmd) ^ length

    for byte in payload:
        crc ^= byte

    frame = bytes([
        SOF_1,
        SOF_2,
        int(cmd),
        length,
    ])

    frame += payload
    frame += bytes([crc])

    return frame

# %%
RESPONSE_BIT = 0x80

def send_command(cmd, payload=b""):
    """
    Comando con risposta immediata.
    """

    write_command(cmd, payload)

    return read_command_response(cmd)

# %%
def write_command(cmd, payload=b""):
    frame = build_frame(cmd, payload)

    ser.reset_input_buffer()

    ser.write(frame)
    ser.flush()

    print(f"[TX] {frame.hex(' ')}")

# %%
def read_command_response(cmd):
    response_cmd, response_payload = read_frame()

    print(
        f"[RX] CMD=0x{response_cmd:02X} "
        f"PAYLOAD={response_payload.hex(' ')}"
    )

    expected_response_cmd = int(cmd) | RESPONSE_BIT

    if response_cmd != expected_response_cmd:
        raise RuntimeError(
            f"Unexpected response command: "
            f"0x{response_cmd:02X}"
        )

    if len(response_payload) < 1:
        raise RuntimeError(
            "Response does not contain status"
        )

    return Status(response_payload[0])

# %%
def read_frame():
    """
    Attende e restituisce un frame completo ricevuto dallo STM32.

    Frame:
        SOF1 | SOF2 | CMD | LEN | PAYLOAD | CRC

    Returns:
        (cmd, payload)
    """

    while True:

        # Cerca SOF1
        byte = read_exact(1)[0]
        

        if byte != SOF_1:
            continue

        # Cerca SOF2
        byte = read_exact(1)[0]

        if byte != SOF_2:
            continue

        # CMD
        cmd = read_exact(1)[0]

        # LEN
        length = read_exact(1)[0]

        # PAYLOAD
        payload = read_exact(length)

        received_crc = read_exact(1)[0]

        # Calculate expected CRC
        expected_crc = cmd ^ length

        for byte in payload:
            expected_crc ^= byte

        # Validate CRC
        if received_crc != expected_crc:
            raise ValueError(
                f"CRC error: "
                f"received 0x{received_crc:02X}, "
                f"expected 0x{expected_crc:02X}"
            )

        return cmd, payload

# %%
def read_exact(size, timeout = 30.0):
    data = bytearray()
    last_rx = time.monotonic()

    while len(data) < size:
        chunk = ser.read(size - len(data))

        if chunk:
            data.extend(chunk)
            last_rx = time.monotonic()
        
        elif time.monotonic() - last_rx >= timeout:
            raise TimeoutError(
                f"Serial timeout: "
                f"{len(data)}/{size} bytes received"
            )

    return bytes(data)

# %% [markdown]
# ### IMU sub menu

# %%
def imu_calibration_menu():
    while True:
        print("\n======================")
        print("   IMU CALIBRATION")
        print("======================")
        print("[0] Calibrate XL - X")
        print("[1] Calibrate XL - Y")
        print("[2] Calibrate XL - Z")
        print("[3] Calibrate MAG")
        print("[Q] Back")

        choice = input("\n> ").strip().upper()

        if choice == "0":
            return ImuCalibType.XL_X

        elif choice == "1":
            return ImuCalibType.XL_Y

        elif choice == "2":
            return ImuCalibType.XL_Z

        elif choice == "3":
            return ImuCalibType.MAG

        elif choice == "Q":
            return None

        else:
            print("Invalid selection")

# %%
def run_imu_calibration():

    status = send_command(
        Command.IMU_CAL_ENTER
    )

    if status != Status.OK:
        print(
            f"\nUnable to start IMU calibration: "
            f"{status.name}"
        )
        return

    try:

        while True:

            calib = imu_calibration_menu()

            if calib is None:
                break

            if calib == ImuCalibType.XL_X:
                calibrate_accelerometer(
                    ImuCalAxis.X
                )

            elif calib == ImuCalibType.XL_Y:
                calibrate_accelerometer(
                    ImuCalAxis.Y
                )

            elif calib == ImuCalibType.XL_Z:
                calibrate_accelerometer(
                    ImuCalAxis.Z
                )
                
            elif calib == ImuCalibType.MAG:
                calibrate_magnetometer()

    finally:

        status = send_command(
            Command.IMU_CAL_EXIT
        )

        if status == Status.OK:
            print("\nIMU calibration session closed.")
        else:
            print(
                f"\nError closing calibration session: "
                f"{status.name}"
            )

# %%
def calibrate_accelerometer(axis):

    axis_name = axis.name

    print(
        f"\n=== Accelerometer {axis_name} calibration ==="
    )

    # ==========================
    # Positive orientation
    # ==========================

    input(
        f"\nPlace sensor in {axis_name}-POS position.\n"
        "Press ENTER when ready..."
    )

    print("\n[CAL] Acquiring positive position...")

    pos_raw = request_imu_cal_capture()

    pos = cal_XL_GY(pos_raw)

    print(
        f"[CAL] POS samples: "
        f"XL={pos['cnt_xl']} "
        f"GY={pos['cnt_gy']}"
    )

    # ==========================
    # Negative orientation
    # ==========================

    input(
        f"\nFlip sensor to {axis_name}-NEG position.\n"
        "Press ENTER when ready..."
    )

    print("\n[CAL] Acquiring negative position...")

    neg_raw = request_imu_cal_capture()

    neg = cal_XL_GY(neg_raw)

    print(
        f"[CAL] NEG samples: "
        f"XL={neg['cnt_xl']} "
        f"GY={neg['cnt_gy']}"
    )

    # ==========================
    # Compute calibration
    # ==========================

    calib_packet = compute_imu_calibration_packet(
        pos,
        neg
    )

    # ==========================
    # Send result to STM32
    # ==========================

    payload = (
        bytes([int(axis)])
        + calib_packet
    )

    status = send_command(
        Command.IMU_CAL_RESULT,
        payload
    )

    if status != Status.OK:
        raise RuntimeError(
            f"Unable to save calibration: "
            f"{status.name}"
        )

    print(
        f"\n{axis_name}-axis calibration saved."
    )

# %%
IMU_CAL_FIFO_CHUNKS = 5


def request_imu_cal_capture():
    """
    Requests one static IMU calibration acquisition.

    Returns:
        bytes: concatenated raw FIFO data.
    """

    write_command(Command.IMU_CAL_CAPTURE)

    # ==========================
    # Sync
    # ==========================

    sync = read_exact(4)

    if sync != bytes([
        0xDE,
        0xAD,
        0xBE,
        0xEF
    ]):
        raise RuntimeError(
            f"Invalid IMU calibration sync: "
            f"{sync.hex(' ')}"
        )

    raw_data = bytearray()

    # ==========================
    # Receive 5 FIFO chunks
    # ==========================

    for chunk_idx in range(IMU_CAL_FIFO_CHUNKS):

        size_raw = read_exact(4)

        chunk_size = int.from_bytes(
            size_raw,
            byteorder="little"
        )

        print(
            f"[CAL] FIFO {chunk_idx + 1}/"
            f"{IMU_CAL_FIFO_CHUNKS}: "
            f"{chunk_size} bytes"
        )

        chunk = read_exact(chunk_size)

        raw_data.extend(chunk)

    # ==========================
    # Final framed ACK
    # ==========================

    status = read_command_response(
        Command.IMU_CAL_CAPTURE
    )

    if status != Status.OK:
        raise RuntimeError(
            f"IMU capture failed: {status.name}"
        )

    return bytes(raw_data)

# %%
def request_mag_cal_chunk():
    """
    Richiede allo STM32 5 FIFO di dati raw
    per la calibrazione del magnetometro.
    """

    write_command(
        Command.IMU_MAG_CAPTURE
    )

    # ----------------------
    # MAG sync
    # ----------------------

    sync = read_exact(4)

    expected_sync = bytes([
        0xDE,
        0xAD,
        0xBE,
        0xC0
    ])

    if sync != expected_sync:
        raise RuntimeError(
            f"Invalid MAG sync: {sync.hex(' ')}"
        )

    raw_data = bytearray()

    # ----------------------
    # Read 5 FIFO chunks
    # ----------------------

    for chunk_idx in range(IMU_CAL_FIFO_CHUNKS):

        size_raw = read_exact(4)

        chunk_size = int.from_bytes(
            size_raw,
            byteorder="little"
        )

        print(
            f"[MAG] FIFO "
            f"{chunk_idx + 1}/{IMU_CAL_FIFO_CHUNKS}: "
            f"{chunk_size} bytes"
        )

        chunk = read_exact(chunk_size)

        raw_data.extend(chunk)

    # ----------------------
    # Final framed ACK
    # ----------------------

    status = read_command_response(
        Command.IMU_MAG_CAPTURE
    )

    if status != Status.OK:
        raise RuntimeError(
            f"MAG capture failed: {status.name}"
        )

    return bytes(raw_data)

# %%
def calibrate_magnetometer():

    print("\n=== Magnetometer calibration ===")

    # Clean plot from previous calibration
    mag_plotter.reset()

    input(
        "\nPress ENTER when ready.\n"
        "Move the sensor continuously following "
        "a figure-8 motion..."
    )

    mag_calib_buff = bytearray()

    try:

        while True:

            print("\n[MAG CALIB] Acquiring samples...")

            # Acquire NEW raw data
            raw_chunk = request_mag_cal_chunk()

            # Save everything for final calibration
            mag_calib_buff.extend(raw_chunk)

            # Plot ONLY the new samples
            mag_plotter.update_plot(raw_chunk)

            print(
                f"[MAG CALIB] Total raw data: "
                f"{len(mag_calib_buff)} bytes"
            )

            while True:

                usr_sel = input(
                    "\n[MAG CALIB] "
                    "Acquire more samples? [Y/N]: "
                ).strip().upper()

                if usr_sel in ("Y", "N"):
                    break

                print("Invalid selection.")

            if usr_sel == "N":
                break

        # Decode the COMPLETE dataset
        mag_uT = decode_mag_buffer(
            mag_calib_buff
        )

        # Ask for known magnetic field
        target_uT = None

        while True:

            usr_sel = input(
                "\n[MAG CALIB] "
                "Use known magnetic field? [Y/N]: "
            ).strip().upper()

            if usr_sel in ("Y", "N"):
                break

            print("Invalid selection.")

        if usr_sel == "Y":

            while True:

                value = input(
                    "[MAG CALIB] "
                    "Field strength in uT "
                    "(e.g. 47.5): "
                ).strip()

                try:
                    target_uT = float(value)
                    break

                except ValueError:
                    print("Invalid value.")

        # Compute calibration
        hard_I, soft_I = calibrate_MAG(
            mag_uT,
            target_uT
        )

        # uT -> mGauss
        hi_mG = hard_I * 10.0

        si_flat = soft_I.flatten()

        bin_payload = struct.pack(
            "<12f",

            float(hi_mG[0]),
            float(hi_mG[1]),
            float(hi_mG[2]),

            float(si_flat[0]),
            float(si_flat[1]),
            float(si_flat[2]),

            float(si_flat[3]),
            float(si_flat[4]),
            float(si_flat[5]),

            float(si_flat[6]),
            float(si_flat[7]),
            float(si_flat[8]),
        )

        status = send_command(
            Command.IMU_MAG_RESULT,
            bin_payload
        )

        if status != Status.OK:
            raise RuntimeError(
                f"Unable to save MAG calibration: "
                f"{status.name}"
            )

        print("\n[MAG CALIB] Calibration saved successfully.")

    finally:
        # Do not necessarily close the plot here:
        # leaving it open lets the user inspect the final coverage.
        mag_plotter.reset()
        #pass

# %%


# %% [markdown]
# ### SD Sub-menu

# %%
def sd_menu():

    while True:
        print("\n====================")
        print("      SD MENU")
        print("====================")
        print("[0] List files")
        print("[1] Delete file")
        print("[2] Read file")
        print("[Q] Back")

        choice = input("\n> ").strip().upper()

        if choice == "0":
            return Command.SD_LIST

        elif choice == "1":
            return Command.SD_DELETE

        elif choice == "2":
            return Command.SD_READ

        elif choice == "Q":
            return None

        else:
            print("\nInvalid selection")

# %%
def read_serial_line(timeout = 30.0):
    data = bytearray()
    last_rx = time.monotonic()

    while True: 
        byte = ser.read(1)

        if byte:
            data.extend(byte)
            last_rx = time.monotonic()

            if byte == b'\n':
                return bytes(data)
        elif time.monotonic() - last_rx >= timeout:
            raise TimeoutError(
                "Serial timeout waiting for line"
            )

# %%
def request_sd_file_list():

    write_command(Command.SD_LIST)

    files = []

    while True:

        line = read_serial_line()

        if not line:
            raise TimeoutError(
                "Timeout while reading SD file list"
            )

        line = line.decode(
            "utf-8",
            errors="replace"
        ).strip()

        if not line:
            continue

        if line == "Files":
            continue

        if line == "NOFILES":
            continue

        if line == "ENDLIST":
            break

        files.append(line)

    # Solo ADESSO arriva l'ACK binario finale
    status = read_command_response(
        Command.SD_LIST
    )

    if status != Status.OK:
        raise RuntimeError(
            f"SD_LIST failed: {status.name}"
        )

    return files

# %%
def sd_list_files():

    files = request_sd_file_list()

    if not files:
        print("\nNo files found.")
        return []

    print("\nFiles:")

    for line in files:
        print(line)

    return files

# %%
def sd_delete_file():
    global sd_files

    # No valid file list available
    if not sd_files:
        print("\nFile list not available.")
        print("Run 'List files' first.")
        return

    print("\nFiles:")

    for line in sd_files:
        print(line)

    while True:
        choice = input(
            "\nFile index to delete [Q to cancel]: "
        ).strip().upper()

        if choice == "Q":
            return

        try:
            idx = int(choice)
        except ValueError:
            print("Invalid index.")
            continue

        if idx < 0 or idx >= len(sd_files):
            print("Invalid index.")
            continue

        break

    # User confirmation 
    confirm = input(
        f"\nDelete {sd_files[idx]}? [y/N]: "
    ).strip().lower()

    if confirm != "y":
        print("Delete cancelled.")
        return

    # STM32 receives ONLY the validated index
    status = send_command(
        Command.SD_DELETE,
        bytes([idx])
    )

    if status == Status.OK:
        print("\nFile deleted.")

        # STM32 invalidated its file_table,
        # so invalidate Python's copy too.
        sd_files = []

    else:
        print(
            f"\nDelete failed: {status.name}"
        )

# %%
SERIAL_STREAM_READY = 0xA5
SERIAL_STREAM_DONE  = 0x5A

SERIAL_DEFAULT_BAUD = 115200
SERIAL_STREAM_BAUD  = 941176

def request_sd_file_read(idx, output_file):

    # Send READ command with file index
    write_command(
        Command.SD_READ,
        bytes([idx])
    )

    # =========================
    # Read 8-byte header
    # =========================

    header = read_exact(8)

    if len(header) != 8:
        raise TimeoutError(
            "Incomplete SD_READ header"
        )

    if header[:4] != bytes([
        0xDE,
        0xAD,
        0xBE,
        0xEF
    ]):
        raise RuntimeError(
            f"Invalid SD_READ sync: {header.hex(' ')}"
        )

    file_size = int.from_bytes(
        header[4:8],
        byteorder="little"
    )

    print(
        f"\n[DOWNLOAD] File size: "
        f"{file_size} bytes"
    )

    # Tell STM32 we're ready
    ser.write(bytes([SERIAL_STREAM_READY]))
    ser.flush()

    # Switch baud
    ser.baudrate = SERIAL_STREAM_BAUD

    received = 0
    last_rx = time.monotonic()

    try:
        with open(output_file, "wb") as f:

            while received < file_size:

                remaining = file_size - received

                chunk = ser.read(
                    min(remaining, 4096)
                )

                if time.monotonic() - last_rx >= 10.0:
                    raise TimeoutError(
                        f"Download timeout: "
                        f"{received}/{file_size} bytes"
                    )
                elif chunk:
                    f.write(chunk)
                    received += len(chunk)

                    last_rx = time.monotonic()

        print(
            f"[DOWNLOAD] Received "
            f"{received} bytes"
        )

        # Tell STM32 raw transfer is complete
        ser.write(bytes([SERIAL_STREAM_DONE]))
        ser.flush()

    finally:
        ser.baudrate = SERIAL_DEFAULT_BAUD

    # Normal framed ACK, now back at 115200
    status = read_command_response(
        Command.SD_READ
    )

    if status != Status.OK:
        raise RuntimeError(
            f"SD_READ failed: {status.name}"
        )

    print(
        f"[DOWNLOAD] Saved to: {output_file}"
    )

# %%
def sd_read_file():
    global sd_files

    if not sd_files:
        print("\nFile list not available.")
        print("Run 'List files' first.")
        return

    print("\nFiles:")

    for line in sd_files:
        print(line)

    while True:
        choice = input(
            "\nFile index to read [Q to cancel]: "
        ).strip().upper()

        if choice == "Q":
            return

        try:
            idx = int(choice)

        except ValueError:
            print("Invalid index.")
            continue

        if idx < 0 or idx >= len(sd_files):
            print("Invalid index.")
            continue

        break

    # La lista ricevuta dallo STM32 è fatta così:
    #
    # [0] LOG001.BIN - 15632
    #
    # Estraiamo il nome del file.

    try:
        filename = (
            sd_files[idx]
            .split("] ", 1)[1]
            .rsplit(" - ", 1)[0]
        )

    except (IndexError, ValueError):
        filename = f"sd_file_{idx}.bin"

    print(f"\nDownloading '{filename}'...")

    try:
        request_sd_file_read(
            idx,
            filename
        )

    except Exception as e:
        print(f"\nDownload failed: {e}")

# %%
sd_files = []

def run_sd_menu():
    global sd_files
    
    status = send_command(Command.SD_ENTER)

    if status != Status.OK:
        print(
            f"\nUnable to acquire SD control: "
            f"{status.name}"
        )
        return

    print("\nSD control acquired.")

    try:

        while True:

            cmd = sd_menu()

            if cmd is None:
                break

            if cmd == Command.SD_LIST:
                sd_files = sd_list_files()

            elif cmd == Command.SD_DELETE:
                sd_delete_file()

            elif cmd == Command.SD_READ:
                sd_read_file()

    finally:

        status = send_command(Command.SD_EXIT)

        if status == Status.OK:
            print("\nSD control released.")
        else:
            print(
                f"\nError releasing SD control: "
                f"{status.name}"
            )

# %%


# %% [markdown]
# ### Start LOG CMD

# %%
def start_log_menu():

    # Start days from today
    while True:
        try:
            days = int(
                input(
                    "[START LOG] Days from today [0]: "
                ).strip() or "0"
            )

            if days < 0:
                raise ValueError
            break
        except ValueError:
            print("[ERROR] Invalid number of days")

    # Start time
    while True:
        raw = input(
                "[START LOG] Start time [HH:MM:SS]: "
            ).strip()

        try:
            start_clock = datetime.strptime(
                raw,
                "%H:%M:%S"
            )
            
            break
        except ValueError:
            print("[ERROR] Wrong format")

    # Current time
    while True:

        raw = input(
            "[START LOG] Init time "
            "(HH:MM:SS, or 'now'): "
        ).strip()

        try:
            if raw.lower() in ("", "now"):
                now = datetime.now()
            else:
                now = datetime.strptime(
                    raw,
                    "%H:%M:%S"
                )

            break

        except ValueError:
            print(
                "[ERROR] Wrong format. "
                "Example: 14:30:00"
            )

    current_seconds = (
        now.hour * 3600
        + now.minute * 60
        + now.second
    )

    start_dt = (
            now
            + timedelta(days=days)
        ).replace(
            hour=start_clock.hour,
            minute=start_clock.minute,
            second=start_clock.second,
            microsecond=0
        )
    
    delay_s = int(
        (start_dt-now).total_seconds()
    )

    if delay_s < 0:
        print(
            "[ERROR] Selected time already in the past"
        )

        return None

    print(
        f"\n[START_LOG] Scheduled start: "
        f"{start_dt.strftime('%Y-%m-%d %H:%M:%S')}"
    )

    print(
        f"[START LOG] Start in {delay_s} seconds"
    )

    return current_seconds, delay_s

# %%
def start_logging():

    result = start_log_menu()

    if result is None:
        return False
    
    current_seconds, delay_s = result

    payload = (
        current_seconds.to_bytes(
            4,
            byteorder="little",
            signed=False
        ) 
        +
        delay_s.to_bytes(
            4,
            byteorder="little",
            signed=False
        )
    )


    status = send_command(
        Command.START_LOGGING,
        payload
    )

    if status != Status.OK:
        print(
            f"\nUnable to start logging: "
            f"{status.name}"
        )
        return False

    
    print(
        f"\nLogging scheduled in "
        f"{delay_s} seconds."
    )

    return True

# %%


# %% [markdown]
# ### Serial client function

# %%
def run_cli():

    sys_dirty = False
    running = True

    while running:

        cmd = main_menu(sys_dirty)

        if cmd == MainCommand.SD_ACTION:

            run_sd_menu()

            sys_dirty = True

        elif cmd == MainCommand.IMU_CALIBRATION:

            run_imu_calibration()

            sys_dirty = True
            
        elif cmd == MainCommand.START_LOGGING:

            if sys_dirty:
                print(
                    "\nERR: reset required before starting"
                )
                continue

            if start_logging():
                 # Logging has started.
                 # Exit interactive CLI.
                running = False

        elif cmd == MainCommand.RESET:

            print("\n[DEBUG] Send RESET to STM32")

            sys_dirty = False

        elif cmd == MainCommand.QUIT:

            running = False

    print("\nCLI closed")

# %%

mag_plotter = LiveMagPlotter()

selected_port = select_serial()

try:
    ser = serial.Serial(port=selected_port, baudrate=115200, timeout=0.1)
    print(f"\nSuccessfully connected to {selected_port}.")
    run_cli()
except KeyboardInterrupt:
    print("\nSession aborted.")
except serial.SerialException as error:
    print(f"Serial error: {error}")        
finally:
    if 'ser' in locals() and ser.is_open:
        ser.close()
        print("Serial port safely closed.")

