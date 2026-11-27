import struct
import serial
import serial.tools.list_ports


#====================================================================
#
#  List available ports
# 
#====================================================================

def select_serial():
    """
    Scans for available serial ports and prompts the user to select one 
    via an interactive command-line menu.
    
    Returns:
        str: The device name of the selected serial port (e.g., 'COM3' or '/dev/ttyUSB0').
             Returns None if no serial ports are found.
    """
    ports = list(serial.tools.list_ports.comports())
    
    if not ports:
        print("No serial available!")
        return None
    
    print("--- Available serials ---")
    for i, port in enumerate(ports):
        print(f"[{i}] {port.device} - {port.description}")
    print("-------------------------")
    
    while True:
        scelta = input("\nSelect Port: ")
        try:
            indice = int(scelta)
            if 0 <= indice < len(ports):
                sel_port = ports[indice].device
                print(f"{sel_port} active")
                return sel_port
            else:
                print(f"Invalid IDX, use idx between 0 and {len(ports)-1}.")
        except ValueError:
            print("Use a number!")


#====================================================================
#
#  Read binary payload to buffer
# 
#====================================================================

def read_binary_payload(serial_connection):
    """
    Reads a 4-byte size header from the serial port and subsequently 
    downloads the expected binary payload.
    
    Args:
        serial_connection (serial.Serial): The active serial connection object.
        
    Returns:
        bytearray or None: The fully downloaded binary payload. 
                           Returns None if a timeout occurs during the header 
                           or payload reading phase.
    """
    size_bytes = serial_connection.read(4)
    if len(size_bytes) != 4:
        print("[ERRORE] Timeout lettura dimensione.")
        return None
        
    file_size = struct.unpack('<I', size_bytes)[0]
    print(f"File size: {file_size} bytes")
    
    payload = bytearray()
    while len(payload) < file_size:
        chunk = serial_connection.read(file_size - len(payload))
        if chunk:
            payload.extend(chunk)
        else:
            print(f"[ERR] Timeout! Received {len(payload)} out of {file_size} bytes.")
            return None
            
    return payload