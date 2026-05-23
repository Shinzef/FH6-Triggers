#!/usr/bin/env python3
"""
Forza Horizon Telemetry 
================================
A standalone diagnostic UI to visualize raw UDP telemetry data.
"""

import socket
import struct
import threading
import tkinter as tk
from tkinter import ttk


# Format: (Name, Type, Description)
PACKET_FIELDS = [
    ("IsRaceOn",              "i", "1 when in-game, 0 in menus/pause"),
    ("TimestampMS",           "I", "Time since game start (milliseconds)"),
    ("EngineMaxRpm",          "f", "Redline RPM of the car"),
    ("EngineIdleRpm",         "f", "Resting RPM of the car"),
    ("CurrentEngineRpm",      "f", "Actual engine RPM"),
    ("AccelerationX",         "f", "Lateral G-force (Right = Positive)"),
    ("AccelerationY",         "f", "Longitudinal G-force (Accel = Positive)"),
    ("AccelerationZ",         "f", "Vertical G-force (Up = Positive)"),
    ("VelocityX",             "f", "Lateral speed (m/s)"),
    ("VelocityY",             "f", "Longitudinal speed (m/s)"),
    ("VelocityZ",             "f", "Vertical speed (m/s)"),
    ("AngularVelocityX",      "f", "Pitch rate (radians/sec)"),
    ("AngularVelocityY",      "f", "Yaw rate (radians/sec)"),
    ("AngularVelocityZ",      "f", "Roll rate (radians/sec)"),
    ("Yaw",                   "f", "Car orientation: Yaw"),
    ("Pitch",                 "f", "Car orientation: Pitch"),
    ("Roll",                  "f", "Car orientation: Roll"),
    ("NormalizedSuspTravelFL","f", "Front-Left suspension: 0.0 (dropped) to 1.0 (bottomed out)"),
    ("NormalizedSuspTravelFR","f", "Front-Right suspension: 0.0 to 1.0"),
    ("NormalizedSuspTravelRL","f", "Rear-Left suspension: 0.0 to 1.0"),
    ("NormalizedSuspTravelRR","f", "Rear-Right suspension: 0.0 to 1.0"),
    ("TireSlipRatioFL",       "f", "Front-Left longitudinal slip (Wheelspin/Lockup)"),
    ("TireSlipRatioFR",       "f", "Front-Right longitudinal slip"),
    ("TireSlipRatioRL",       "f", "Rear-Left longitudinal slip"),
    ("TireSlipRatioRR",       "f", "Rear-Right longitudinal slip"),
    ("WheelRotationSpeedFL",  "f", "Front-Left wheel rotation speed (radians/sec)"),
    ("WheelRotationSpeedFR",  "f", "Front-Right wheel rotation speed"),
    ("WheelRotationSpeedRL",  "f", "Rear-Left wheel rotation speed"),
    ("WheelRotationSpeedRR",  "f", "Rear-Right wheel rotation speed"),
    ("WheelOnRumbleStripFL",  "i", "Front-Left kerb hit: 1 = Yes, 0 = No"),
    ("WheelOnRumbleStripFR",  "i", "Front-Right kerb hit: 1 = Yes, 0 = No"),
    ("WheelOnRumbleStripRL",  "i", "Rear-Left kerb hit: 1 = Yes, 0 = No"),
    ("WheelOnRumbleStripRR",  "i", "Rear-Right kerb hit: 1 = Yes, 0 = No"),
    ("WheelInPuddleFL",       "f", "Front-Left puddle depth (0.0 to 1.0)"),
    ("WheelInPuddleFR",       "f", "Front-Right puddle depth (0.0 to 1.0)"),
    ("WheelInPuddleRL",       "f", "Rear-Left puddle depth (0.0 to 1.0)"),
    ("WheelInPuddleRR",       "f", "Rear-Right puddle depth (0.0 to 1.0)"),
    ("SurfaceRumbleFL",       "f", "Front-Left road texture vibration intensity"),
    ("SurfaceRumbleFR",       "f", "Front-Right road texture vibration intensity"),
    ("SurfaceRumbleRL",       "f", "Rear-Left road texture vibration intensity"),
    ("SurfaceRumbleRR",       "f", "Rear-Right road texture vibration intensity"),
    ("TireSlipAngleFL",       "f", "Front-Left lateral slip (Drift angle)"),
    ("TireSlipAngleFR",       "f", "Front-Right lateral slip (Drift angle)"),
    ("TireSlipAngleRL",       "f", "Rear-Left lateral slip (Drift angle)"),
    ("TireSlipAngleRR",       "f", "Rear-Right lateral slip (Drift angle)"),
    ("TireCombinedSlipFL",    "f", "Front-Left total slip magnitude"),
    ("TireCombinedSlipFR",    "f", "Front-Right total slip magnitude"),
    ("TireCombinedSlipRL",    "f", "Rear-Left total slip magnitude"),
    ("TireCombinedSlipRR",    "f", "Rear-Right total slip magnitude"),
    ("SuspTravelMFL",         "f", "Front-Left physical suspension travel (meters)"),
    ("SuspTravelMFR",         "f", "Front-Right physical suspension travel (meters)"),
    ("SuspTravelMRL",         "f", "Rear-Left physical suspension travel (meters)"),
    ("SuspTravelMRR",         "f", "Rear-Right physical suspension travel (meters)"),
    ("CarOrdinal",            "i", "Unique ID for the specific car model"),
    ("CarClass",              "i", "0=D, 1=C, 2=B, 3=A, 4=S1, 5=S2, 6=X"),
    ("CarPerformanceIndex",   "i", "PI Rating (e.g., 900)"),
    ("DrivetrainType",        "i", "0 = FWD, 1 = RWD, 2 = AWD"),
    ("NumCylinders",          "i", "Engine cylinder count (Useful for idle haptics)"),
    ("CarGroup",              "I", "Car group identifier"),
    ("SmashableVelDiff",      "f", "Velocity loss from smashable object collision (m/s)"),
    ("SmashableMass",         "f", "Mass of recently hit smashable object (kg)"),
    ("PositionX",             "f", "World position X"),
    ("PositionY",             "f", "World position Y"),
    ("PositionZ",             "f", "World position Z"),
    ("Speed",                 "f", "Absolute speed (meters per second)"),
    ("Power",                 "f", "Engine power output (Watts)"),
    ("Torque",                "f", "Engine torque (Newton-Meters)"),
    ("TireTempFL",            "f", "Front-Left tire temperature (Fahrenheit)"),
    ("TireTempFR",            "f", "Front-Right tire temperature (Fahrenheit)"),
    ("TireTempRL",            "f", "Rear-Left tire temperature (Fahrenheit)"),
    ("TireTempRR",            "f", "Rear-Right tire temperature (Fahrenheit)"),
    ("Boost",                 "f", "Turbo/Supercharger boost pressure (PSI)"),
    ("Fuel",                  "f", "Fuel remaining (Often unused/broken in Horizon)"),
    ("DistanceTraveled",      "f", "Total distance driven (meters)"),
    ("BestLap",               "f", "Best lap time (seconds)"),
    ("LastLap",               "f", "Last lap time (seconds)"),
    ("CurrentLap",            "f", "Current lap time (seconds)"),
    ("CurrentRaceTime",       "f", "Total race time (seconds)"),
    ("LapNumber",             "H", "Current lap number"),
    ("RacePosition",          "B", "Current race position (1 = 1st place)"),
    ("Accel",                 "B", "Throttle pedal input (0 to 255)"),
    ("Brake",                 "B", "Brake pedal input (0 to 255)"),
    ("Clutch",                "B", "Clutch pedal input (0 to 255)"),
    ("HandBrake",             "B", "Handbrake input (0 or 255)"),
    ("Gear",                  "B", "Current gear (0 = Reverse, 11 = Neutral)"),
    ("Steer",                 "b", "Steering input (-127 = Left, 127 = Right)"),
    ("NormalizedDrivingLine", "b", "Driving line deviation"),
    ("NormalizedAIBrakeDiff", "b", "AI braking difference"),
]

PACKET_FMT = "<" + "".join(f[1] for f in PACKET_FIELDS)
PACKET_SIZE = struct.calcsize(PACKET_FMT)

class TelemetryDebugger:
    def __init__(self):
        self.ip = "127.0.0.1"
        self.port = 20055
        self.sock = None
        self.is_listening = False
        self.is_paused = False
        self.latest_data = None
        self.packet_count = 0
        
        # Setup UI
        self.root = tk.Tk()
        self.root.title("Forza Telemetry Debugger")
        self.root.geometry("1100x700")
        self.root.configure(bg="#f0f0f0")
        # Keep the window always on top of other windows
        try:
            self.root.wm_attributes("-topmost", 1)
        except Exception:
            # Fallback for environments where wm_attributes may not be supported
            pass
        
        self.setup_ui()
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)

    def setup_ui(self):
        # Top Control Panel
        control_frame = tk.Frame(self.root, padx=10, pady=10)
        control_frame.pack(fill="x")
        
        tk.Label(control_frame, text="UDP Port:", font=("Segoe UI", 10, "bold")).pack(side="left")
        self.port_entry = tk.Entry(control_frame, width=8)
        self.port_entry.insert(0, str(self.port))
        self.port_entry.pack(side="left", padx=5)
        
        self.btn_listen = tk.Button(control_frame, text="Start Listening", command=self.toggle_listen, bg="#4CAF50", fg="white", font=("Segoe UI", 10, "bold"))
        self.btn_listen.pack(side="left", padx=5)
        
        self.btn_pause = tk.Button(control_frame, text="Pause Data", command=self.toggle_pause, state="disabled", font=("Segoe UI", 10))
        self.btn_pause.pack(side="left", padx=5)
        
        self.lbl_status = tk.Label(control_frame, text="Status: Disconnected | Packets: 0", font=("Segoe UI", 10))
        self.lbl_status.pack(side="right")

        # Treeview (Data Table)
        columns = ("Offset", "Type", "Variable Name", "Raw Value", "Formatted", "Description")
        self.tree = ttk.Treeview(self.root, columns=columns, show="headings", selectmode="none")
        
        self.tree.heading("Offset", text="Byte")
        self.tree.heading("Type", text="Type")
        self.tree.heading("Variable Name", text="Variable Name")
        self.tree.heading("Raw Value", text="Raw Value")
        self.tree.heading("Formatted", text="Formatted")
        self.tree.heading("Description", text="Description")
        
        self.tree.column("Offset", width=50, anchor="center")
        self.tree.column("Type", width=50, anchor="center")
        self.tree.column("Variable Name", width=180, anchor="w")
        self.tree.column("Raw Value", width=120, anchor="e")
        self.tree.column("Formatted", width=120, anchor="e")
        self.tree.column("Description", width=450, anchor="w")
        
        scrollbar = ttk.Scrollbar(self.root, orient=tk.VERTICAL, command=self.tree.yview)
        self.tree.configure(yscroll=scrollbar.set)
        
        scrollbar.pack(side="right", fill="y")
        self.tree.pack(fill="both", expand=True, padx=10, pady=(0, 10))

        offset = 0
        for name, dtype, desc in PACKET_FIELDS:
            self.tree.insert("", "end", iid=name, values=(offset, dtype, name, "---", "---", desc))
            offset += struct.calcsize("<" + dtype)

        self.update_ui()

    def toggle_listen(self):
        if not self.is_listening:
            try:
                self.port = int(self.port_entry.get())
                self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                self.sock.bind((self.ip, self.port))
                self.sock.settimeout(1.0)
                
                self.is_listening = True
                self.btn_listen.config(text="Stop Listening", bg="#f44336")
                self.btn_pause.config(state="normal")
                
                self.thread = threading.Thread(target=self.udp_listener, daemon=True)
                self.thread.start()
            except Exception as e:
                self.lbl_status.config(text=f"Error: {e}")
        else:
            self.is_listening = False
            self.btn_listen.config(text="Start Listening", bg="#4CAF50")
            self.btn_pause.config(state="disabled")
            if self.sock:
                self.sock.close()

    def toggle_pause(self):
        self.is_paused = not self.is_paused
        if self.is_paused:
            self.btn_pause.config(text="Resume Data", bg="#FFC107")
        else:
            self.btn_pause.config(text="Pause Data", bg="SystemButtonFace")

    def udp_listener(self):
        while self.is_listening:
            try:
                data, _ = self.sock.recvfrom(1024)
                if len(data) >= PACKET_SIZE and not self.is_paused:
                    self.latest_data = struct.unpack(PACKET_FMT, data[:PACKET_SIZE])
                    self.packet_count += 1
            except socket.timeout:
                continue
            except OSError:
                break

    def format_value(self, name, val):
        """Adds human-readable formatting to specific fields"""
        if isinstance(val, float):
            if "Rpm" in name: return f"{val:,.0f} RPM"
            if name == "Speed": return f"{val * 3.6:,.1f} km/h"
            if name == "Power": return f"{val / 745.7:,.0f} HP"
            if name == "Torque": return f"{val:,.0f} Nm"
            if "SuspTravel" in name and "Normalized" not in name: return f"{val * 100:,.1f} cm"
            if name == "SmashableMass": return f"{val:,.1f} kg"
            if name == "SmashableVelDiff": return f"{val:,.2f} m/s loss"
            if "TireTemp" in name: return f"{val:,.0f} °F"
            if "Slip" in name: return f"{val:,.3f}"
            return f"{val:,.3f}"
        
        if isinstance(val, int):
            if name == "IsRaceOn": return "Racing" if val == 1 else "Menu/Paused"
            if name == "Gear": return "R" if val == 0 else "N" if val == 11 else str(val)
            if "Pedal" in name or name in ["Accel", "Brake", "Clutch"]: return f"{int((val/255)*100)}%"
        return str(val)

    def update_ui(self):
        if self.is_listening:
            self.lbl_status.config(text=f"Status: LISTENING on {self.port} | Packets: {self.packet_count}")
        else:
            self.lbl_status.config(text=f"Status: Disconnected | Packets: {self.packet_count}")

        if self.latest_data and not self.is_paused:
            for idx, (name, dtype, desc) in enumerate(PACKET_FIELDS):
                raw_val = self.latest_data[idx]
                
                # Truncate raw floats to prevent visual UI bouncing
                if isinstance(raw_val, float):
                    raw_str = f"{raw_val:.5f}"
                else:
                    raw_str = str(raw_val)
                    
                formatted_str = self.format_value(name, raw_val)
                
                # Fetch existing values to see if we need to update the UI
                # (Updating tkinter only when values change saves CPU)
                existing = self.tree.item(name, "values")
                if existing[3] != raw_str:
                    self.tree.item(name, values=(existing[0], dtype, name, raw_str, formatted_str, desc))

        self.root.after(66, self.update_ui)

    def on_close(self):
        self.is_listening = False
        if self.sock:
            self.sock.close()
        self.root.destroy()

if __name__ == "__main__":
    app = TelemetryDebugger()
    app.root.mainloop()