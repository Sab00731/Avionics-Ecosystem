import struct
import zlib
import csv
import sys
import argparse
from pathlib import Path
import matplotlib.pyplot as plt

# ============================================================================
# FIRMWARE CONSTANTS & STRUCT FORMATS
# ============================================================================
LOG_MAGIC = 0x524C464C
HEADER_FMT = "<III"  # Magic (uint32), Length (uint32), CRC32 (uint32)
HEADER_SIZE = struct.calcsize(HEADER_FMT)

# LogRecord struct: uint32, int32, 7x int16, 2x uint8
RECORD_FMT = "<IihhhhhhhBB"
RECORD_SIZE = struct.calcsize(RECORD_FMT)

STATES = {0: "ARMED", 1: "BOOST", 2: "COAST", 3: "EJECTED"}

# Event Bitmasks matching the V3 firmware
EVT_LAUNCH  = 0x01
EVT_BURNOUT = 0x02
EVT_APOGEE  = 0x04
EVT_EJECTED = 0x08

def decode_file(input_path, output_path, show_plots=True):
    print(f"Reading binary log: {input_path}")
    
    records_parsed = 0
    chunks_processed = 0
    bad_crc_chunks = 0
    
    # Data arrays for plotting
    times, alts, vels, ax, ay, az = [], [], [], [], [], []
    
    # Track the exact time events occur for graph markers
    event_times = {"LAUNCH": [], "BURNOUT": [], "APOGEE": [], "EJECTED": []}
    
    with open(input_path, "rb") as f_in, open(output_path, "w", newline="") as f_out:
        csv_writer = csv.writer(f_out)
        csv_writer.writerow([
            "Time (s)", "Altitude (m)", "Velocity Z (m/s)", 
            "Accel X (g)", "Accel Y (g)", "Accel Z (g)",
            "Gyro X (raw)", "Gyro Y (raw)", "Gyro Z (raw)",
            "State", "Events"
        ])

        while True:
            header_data = f_in.read(HEADER_SIZE)
            if not header_data: break
            if len(header_data) < HEADER_SIZE: break
                
            magic, length, chunk_crc = struct.unpack(HEADER_FMT, header_data)
            if magic != LOG_MAGIC:
                print(f"Error: Invalid magic number {hex(magic)} at byte {f_in.tell() - HEADER_SIZE}.")
                break
                
            payload = f_in.read(length)
            if len(payload) < length: break
                
            calc_crc = zlib.crc32(payload) & 0xFFFFFFFF
            if calc_crc != chunk_crc:
                print(f"Warning: CRC mismatch in chunk {chunks_processed}! Skipping bad chunk.")
                bad_crc_chunks += 1
                continue
                
            num_records = length // RECORD_SIZE
            for i in range(num_records):
                offset = i * RECORD_SIZE
                record_bytes = payload[offset : offset + RECORD_SIZE]
                
                (t_ms, alt_cm, vz_cms, ax_mg, ay_mg, az_mg, 
                 gx_raw, gy_raw, gz_raw, state, events) = struct.unpack(RECORD_FMT, record_bytes)
                
                # Scale to engineering units
                time_s = t_ms / 1000.0
                alt_m = alt_cm / 100.0
                vz_ms = vz_cms / 100.0
                ax_g, ay_g, az_g = ax_mg / 1000.0, ay_mg / 1000.0, az_mg / 1000.0
                
                # Decode event strings and log times for the plot
                event_labels = []
                if events & EVT_LAUNCH:  
                    event_labels.append("LAUNCH")
                    event_times["LAUNCH"].append(time_s)
                if events & EVT_BURNOUT: 
                    event_labels.append("BURNOUT")
                    event_times["BURNOUT"].append(time_s)
                if events & EVT_APOGEE:  
                    event_labels.append("APOGEE")
                    event_times["APOGEE"].append(time_s)
                if events & EVT_EJECTED: 
                    event_labels.append("EJECTED")
                    event_times["EJECTED"].append(time_s)
                
                state_str = STATES.get(state, f"UNKNOWN({state})")
                event_str = "|".join(event_labels)
                
                # Save to CSV
                csv_writer.writerow([
                    f"{time_s:.3f}", f"{alt_m:.2f}", f"{vz_ms:.2f}",
                    f"{ax_g:.3f}", f"{ay_g:.3f}", f"{az_g:.3f}",
                    gx_raw, gy_raw, gz_raw, state_str, event_str
                ])
                
                # Append to plotting arrays
                times.append(time_s)
                alts.append(alt_m)
                vels.append(vz_ms)
                ax.append(ax_g)
                ay.append(ay_g)
                az.append(az_g)
                
                records_parsed += 1
                
            chunks_processed += 1

    print("-" * 40)
    print(f"Extraction Complete. Valid records: {records_parsed}")
    print(f"Data saved to: {output_path}")

    # ========================================================================
    # GENERATE GRAPHS
    # ========================================================================
    if show_plots and records_parsed > 0:
        print("Generating telemetry graphs...")
        
        # Center the time axis around Launch (t=0) if a launch event exists
        t_offset = event_times["LAUNCH"][0] if event_times["LAUNCH"] else 0
        plot_times = [t - t_offset for t in times]
        
        fig, axs = plt.subplots(3, 1, figsize=(12, 9), sharex=True)
        fig.suptitle(f"Avionics V3 Flight Telemetry\n{input_path.name}", fontsize=16, fontweight='bold')
        
        # Plot 1: Altitude
        axs[0].plot(plot_times, alts, label="Altitude (m)", color="dodgerblue", linewidth=2)
        axs[0].set_ylabel("Altitude (m)")
        axs[0].grid(True, linestyle="--", alpha=0.6)
        axs[0].legend(loc="upper left")
        
        # Plot 2: Velocity
        axs[1].plot(plot_times, vels, label="Vertical Velocity (m/s)", color="darkorange", linewidth=2)
        axs[1].axhline(0, color='black', linewidth=1) # Zero line
        axs[1].set_ylabel("Velocity (m/s)")
        axs[1].grid(True, linestyle="--", alpha=0.6)
        axs[1].legend(loc="upper left")
        
        # Plot 3: Acceleration
        axs[2].plot(plot_times, az, label="Accel Z (g)", color="crimson", linewidth=1.5)
        axs[2].plot(plot_times, ax, label="Accel X (g)", color="green", alpha=0.5, linewidth=1)
        axs[2].plot(plot_times, ay, label="Accel Y (g)", color="blue", alpha=0.5, linewidth=1)
        axs[2].set_ylabel("Acceleration (g)")
        axs[2].set_xlabel("Time since launch (s)" if t_offset > 0 else "Time (s)")
        axs[2].grid(True, linestyle="--", alpha=0.6)
        axs[2].legend(loc="upper left")

        # Overlay Flight Events across all plots
        event_colors = {"LAUNCH": "green", "BURNOUT": "purple", "APOGEE": "red", "EJECTED": "blue"}
        for event_name, time_list in event_times.items():
            for t_raw in time_list:
                t_plot = t_raw - t_offset
                for ax_obj in axs:
                    ax_obj.axvline(x=t_plot, color=event_colors[event_name], linestyle="--", linewidth=1.5, alpha=0.8)
                # Add text label to the top plot
                axs[0].text(t_plot, max(alts) * 1.05, event_name, color=event_colors[event_name], 
                            rotation=90, verticalalignment='bottom', fontweight='bold')

        plt.tight_layout()
        plt.show()

if __name__ == "__main__":
    # --- PUT YOUR FILE PATH HERE ---
    FILE_PATH = r"D:\flight004.bin" 
    
    in_path = Path(FILE_PATH)
    if not in_path.is_file():
        print(f"Error: Could not find file {in_path}")
        sys.exit(1)
        
    out_path = in_path.with_suffix(".csv")
    decode_file(in_path, out_path, show_plots=True)