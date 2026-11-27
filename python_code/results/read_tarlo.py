import pandas as pd
from pathlib import Path

SYNC = bytes.fromhex("DE AD BE AF")
RECORD_SIZE = 12

CLASS_NAMES = {
    0: "TRANSPORT",
    1: "IMPACT1",
    2: "IMPACT2",
    3: "ERROR",
}


def format_timestamp(timestamp_s: int) -> str:
    days, remaining = divmod(timestamp_s, 86400)
    hours, remaining = divmod(remaining, 3600)
    minutes, seconds = divmod(remaining, 60)

    return f"{days:02d} {hours:02d}:{minutes:02d}:{seconds:02d}"


def decode_ml_results(filepath):

    data = Path(filepath).read_bytes()

    if len(data) % RECORD_SIZE != 0:
        raise ValueError("Invalid file size")

    records = []

    for offset in range(0, len(data), RECORD_SIZE):
        packet = data[offset:offset + RECORD_SIZE]

        if packet[:4] != SYNC:
            raise ValueError(f"Invalid SYNC at offset {offset}")

        timestamp_s = int.from_bytes(packet[4:7], "big")
        class_id = packet[7]
        crc = int.from_bytes(packet[8:12], "big")

        records.append({
            "timestamp_s": timestamp_s,
            "timestamp": format_timestamp(timestamp_s),
            "class": class_id,
            "class_name": CLASS_NAMES.get(class_id, "UNKNOWN"),
            "crc": crc,
        })

    return pd.DataFrame(records)


if __name__ == "__main__":

    df = decode_ml_results("RES.BIN")

    print(df.to_string(index=False))

    df.to_csv("RESULTS.csv", index=False)