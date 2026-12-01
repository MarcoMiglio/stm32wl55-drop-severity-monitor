import pandas as pd
from pathlib import Path

# ============================================================
# CONFIGURATION
# ============================================================

SYNC = bytes.fromhex("DE AD BE AF")
RECORD_SIZE = 18

CLASS_NAMES = {
    0: "TRANSPORT",
    1: "IMPACT1",
    2: "IMPACT2",
    3: "ERROR",
}

# C: float [0,1] -> uint16 (float * 10000)
# Python: uint16 / 100 -> percentage [0,100]
PERCENT_SCALE = 100.0


# ============================================================
# TIMESTAMP FORMAT
# ============================================================

def format_timestamp(timestamp_s: int) -> str:

    days, remaining = divmod(timestamp_s, 86400)
    hours, remaining = divmod(remaining, 3600)
    minutes, seconds = divmod(remaining, 60)

    return f"{days:02d} {hours:02d}:{minutes:02d}:{seconds:02d}"


# ============================================================
# DECODER
# ============================================================

def decode_ml_results(filepath: str | Path) -> pd.DataFrame:

    data = Path(filepath).read_bytes()

    if len(data) % RECORD_SIZE != 0:
        raise ValueError(
            f"Invalid file size: {len(data)} bytes. "
            f"Expected a multiple of {RECORD_SIZE}."
        )

    records = []

    for offset in range(0, len(data), RECORD_SIZE):

        packet = data[offset:offset + RECORD_SIZE]

        # ----------------------------------------------------
        # SYNC (uint32, big-endian)
        # ----------------------------------------------------

        if packet[:4] != SYNC:
            raise ValueError(
                f"Invalid SYNC at offset {offset}"
            )

        # ----------------------------------------------------
        # Timestamp (uint24, big-endian)
        # ----------------------------------------------------

        timestamp_s = int.from_bytes(
            packet[4:7], "big"
        )

        # ----------------------------------------------------
        # Predicted class (uint8)
        # ----------------------------------------------------

        class_id = packet[7]

        # ----------------------------------------------------
        # Class probability (uint16, big-endian)
        # ----------------------------------------------------

        class_prob_int = int.from_bytes(
            packet[8:10], "big"
        )

        # ----------------------------------------------------
        # Extended uncertainty - HIGH LIMIT (uint16)
        # ----------------------------------------------------

        p_pc_HI_int = int.from_bytes(
            packet[10:12], "big"
        )

        # ----------------------------------------------------
        # Extended uncertainty - LOW LIMIT (uint16)
        # ----------------------------------------------------

        p_pc_LO_int = int.from_bytes(
            packet[12:14], "big"
        )

        # ----------------------------------------------------
        # CRC (uint32, big-endian)
        # ----------------------------------------------------

        crc = int.from_bytes(
            packet[14:18], "big"
        )

        # ----------------------------------------------------
        # Convert to percentages
        # ----------------------------------------------------

        class_probability = class_prob_int / PERCENT_SCALE
        p_pc_HI = p_pc_HI_int / PERCENT_SCALE
        p_pc_LO = p_pc_LO_int / PERCENT_SCALE

        # ----------------------------------------------------
        # Store result
        # ----------------------------------------------------

        records.append({
            "timestamp_s": timestamp_s,
            "timestamp": format_timestamp(timestamp_s),
            "class": class_id,
            "class_name": CLASS_NAMES.get(class_id, "UNKNOWN"),
            "class_probability_pct": class_probability,
            "p_pc_HI_pct": p_pc_HI,
            "p_pc_LO_pct": p_pc_LO,
            "crc": f"0x{crc:08X}",
        })

    return pd.DataFrame(
        records,
        columns=[
            "timestamp_s",
            "timestamp",
            "class",
            "class_name",
            "class_probability_pct",
            "p_pc_HI_pct",
            "p_pc_LO_pct",
            "crc",
        ],
    )


# ============================================================
# MAIN
# ============================================================

if __name__ == "__main__":

    df = decode_ml_results("raw_data/RES_0.BIN")

    print(df.to_string(index=False))

    df.to_csv("RESULTS_0.csv", index=False)