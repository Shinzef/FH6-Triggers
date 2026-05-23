import socket
import struct
import threading
import time
import math
import hid
import sounddevice as sd
import numpy as np
from dataclasses import dataclass
from typing import Optional

try:
    from ds_triggers import DualSense as _DualSense, TriggerEffect as _TE
    DUALSENSE_AVAILABLE = True
except ImportError:
    DUALSENSE_AVAILABLE = False

#  Config
UDP_IP = "127.0.0.1"
UDP_PORT = 20055

ROAD_TEXTURE_BOOST      = 0.5   
ENGINE_BOOST            = 0.4   
HAPTIC_MASTER_VOLUME    = 1.0

# Left trigger (Brake)
BRAKE_BASELINE_FORCE   = 0      
BRAKE_MAX_FORCE        = 180
BRAKE_FULL_FORCE       = 255
BRAKE_FULL_THRESHOLD   = 0.98
BRAKE_HANDBRAKE_BONUS  = 75

ABS_VIBRATION_HZ       = 20
ABS_SLIP_THRESHOLD     = 0.05
ABS_MIN_SPEED_MS       = 3.0
ABS_MIN_BRAKE          = 0.15
ABS_PUNCH_FORCE        = 170

# Right trigger (Throttle)
THROTTLE_BASELINE_FORCE = 0     
THROTTLE_MAX_FORCE      = 80
THROTTLE_FULL_FORCE     = 255
THROTTLE_FULL_THRESHOLD = 0.98

SHIFT_THUMP_HZ          = 20
SHIFT_THUMP_DURATION    = 0.10
SHIFT_MIN_SPEED_MS      = 2.0
SHIFT_PUNCH_FORCE       = 255

REVLIMIT_BUZZ_HZ        = 35
REVLIMIT_RATIO          = 0.97
REV_PUNCH_FORCE         = 255


#  Forza Telementary

PACKET_FIELDS = [
    ("IsRaceOn",              "i"),   # 0
    ("TimestampMS",           "I"),   # 4
    ("EngineMaxRpm",          "f"),   # 8
    ("EngineIdleRpm",         "f"),   # 12
    ("CurrentEngineRpm",      "f"),   # 16
    ("AccelerationX",         "f"),   # 20
    ("AccelerationY",         "f"),   # 24
    ("AccelerationZ",         "f"),   # 28
    ("VelocityX",             "f"),   # 32
    ("VelocityY",             "f"),   # 36
    ("VelocityZ",             "f"),   # 40
    ("AngularVelocityX",      "f"),   # 44
    ("AngularVelocityY",      "f"),   # 48
    ("AngularVelocityZ",      "f"),   # 52
    ("Yaw",                   "f"),   # 56
    ("Pitch",                 "f"),   # 60
    ("Roll",                  "f"),   # 64
    ("NormalizedSuspTravelFL","f"),   # 68
    ("NormalizedSuspTravelFR","f"),   # 72
    ("NormalizedSuspTravelRL","f"),   # 76
    ("NormalizedSuspTravelRR","f"),   # 80
    ("TireSlipRatioFL",       "f"),   # 84
    ("TireSlipRatioFR",       "f"),   # 88
    ("TireSlipRatioRL",       "f"),   # 92
    ("TireSlipRatioRR",       "f"),   # 96
    ("WheelRotationSpeedFL",  "f"),   # 100
    ("WheelRotationSpeedFR",  "f"),   # 104
    ("WheelRotationSpeedRL",  "f"),   # 108
    ("WheelRotationSpeedRR",  "f"),   # 112
    ("WheelOnRumbleStripFL",  "i"),   # 116
    ("WheelOnRumbleStripFR",  "i"),   # 120
    ("WheelOnRumbleStripRL",  "i"),   # 124
    ("WheelOnRumbleStripRR",  "i"),   # 128
    ("WheelInPuddleFL",       "f"),   # 132
    ("WheelInPuddleFR",       "f"),   # 136
    ("WheelInPuddleRL",       "f"),   # 140
    ("WheelInPuddleRR",       "f"),   # 144
    ("SurfaceRumbleFL",       "f"),   # 148
    ("SurfaceRumbleFR",       "f"),   # 152
    ("SurfaceRumbleRL",       "f"),   # 156
    ("SurfaceRumbleRR",       "f"),   # 160
    ("TireSlipAngleFL",       "f"),   # 164
    ("TireSlipAngleFR",       "f"),   # 168
    ("TireSlipAngleRL",       "f"),   # 172
    ("TireSlipAngleRR",       "f"),   # 176
    ("TireCombinedSlipFL",    "f"),   # 180
    ("TireCombinedSlipFR",    "f"),   # 184
    ("TireCombinedSlipRL",    "f"),   # 188
    ("TireCombinedSlipRR",    "f"),   # 192
    ("SuspTravelMFL",         "f"),   # 196
    ("SuspTravelMFR",         "f"),   # 200
    ("SuspTravelMRL",         "f"),   # 204
    ("SuspTravelMRR",         "f"),   # 208
    ("CarOrdinal",            "i"),   # 212
    ("CarClass",              "i"),   # 216
    ("CarPerformanceIndex",   "i"),   # 220
    ("DrivetrainType",        "i"),   # 224
    ("NumCylinders",          "i"),   # 228
    ("CarGroup",              "I"),   # 232
    ("SmashableVelDiff",      "f"),   # 236
    ("SmashableMass",         "f"),   # 240
    ("PositionX",             "f"),   # 244
    ("PositionY",             "f"),   # 248
    ("PositionZ",             "f"),   # 252
    ("Speed",                 "f"),   # 256
    ("Power",                 "f"),   # 260
    ("Torque",                "f"),   # 264
    ("TireTempFL",            "f"),   # 268
    ("TireTempFR",            "f"),   # 272
    ("TireTempRL",            "f"),   # 276
    ("TireTempRR",            "f"),   # 280
    ("Boost",                 "f"),   # 284
    ("Fuel",                  "f"),   # 288
    ("DistanceTraveled",      "f"),   # 292
    ("BestLap",               "f"),   # 296
    ("LastLap",               "f"),   # 300
    ("CurrentLap",            "f"),   # 304
    ("CurrentRaceTime",       "f"),   # 308
    ("LapNumber",             "H"),   # 312
    ("RacePosition",          "B"),   # 314
    ("Accel",                 "B"),   # 315
    ("Brake",                 "B"),   # 316
    ("Clutch",                "B"),   # 317
    ("HandBrake",             "B"),   # 318
    ("Gear",                  "B"),   # 319
    ("Steer",                 "b"),   # 320
    ("NormalizedDrivingLine", "b"),   # 321
    ("NormalizedAIBrakeDiff", "b"),   # 322
]

PACKET_FMT  = "<" + "".join(f for _, f in PACKET_FIELDS)
PACKET_SIZE  = struct.calcsize(PACKET_FMT)
FIELD_NAMES  = [n for n, _ in PACKET_FIELDS]

@dataclass
class Telemetry:
    speed_ms:       float = 0.0
    rpm:            float = 0.0
    rpm_max:        float = 1.0
    gear:           int   = 0
    accel:          float = 0.0
    brake:          float = 0.0
    handbrake:      bool  = False
    tire_slip_fl:   float = 0.0
    tire_slip_fr:   float = 0.0
    tire_slip_rl:   float = 0.0
    tire_slip_rr:   float = 0.0
    is_race_on:     bool  = False
    boost:          float = 0.0
    fuel:           float = 0.0
    steer:          float = 0.0
    clutch:         float = 0.0
    accel_x:        float = 0.0
    accel_y:        float = 0.0
    accel_z:        float = 0.0
    rumble_fl:      float = 0.0
    rumble_fr:      float = 0.0
    rumble_rl:      float = 0.0
    rumble_rr:      float = 0.0
    susp_fl:        float = 0.0
    susp_fr:        float = 0.0
    susp_rl:        float = 0.0
    susp_rr:        float = 0.0
    puddle_fl:      float = 0.0
    puddle_fr:      float = 0.0
    puddle_rl:      float = 0.0
    puddle_rr:      float = 0.0
    raw_slip_rl:    float = 0.0
    num_cylinders:  int   = 8
    drivetrain:     int   = 1
    torque:         float = 0.0

global_tel = Telemetry()

def parse_packet(data: bytes):
    global global_tel
    if len(data) < PACKET_SIZE: return
    values = struct.unpack_from(PACKET_FMT, data, 0)
    d = dict(zip(FIELD_NAMES, values))
    
    t = Telemetry()
    t.is_race_on   = bool(d["IsRaceOn"])
    t.speed_ms     = float(d["Speed"])
    t.rpm          = float(d["CurrentEngineRpm"])
    t.rpm_max      = max(float(d["EngineMaxRpm"]), 1.0)
    t.gear         = int(d["Gear"])
    t.accel        = d["Accel"] / 255.0
    t.brake        = d["Brake"] / 255.0
    t.clutch       = d["Clutch"] / 255.0
    t.handbrake    = d["HandBrake"] > 127
    t.steer        = d["Steer"] / 127.0
    t.tire_slip_fl = abs(float(d["TireSlipRatioFL"]))
    t.tire_slip_fr = abs(float(d["TireSlipRatioFR"]))
    t.tire_slip_rl = abs(float(d["TireSlipRatioRL"]))
    t.tire_slip_rr = abs(float(d["TireSlipRatioRR"]))
    t.boost        = float(d["Boost"])
    t.fuel         = float(d["Fuel"])
    
    t.accel_x = float(d["AccelerationX"])
    t.accel_y = float(d["AccelerationY"])
    t.accel_z = float(d["AccelerationZ"])
    t.rumble_fl = float(d["SurfaceRumbleFL"])
    t.rumble_fr = float(d["SurfaceRumbleFR"])
    t.rumble_rl = float(d["SurfaceRumbleRL"])
    t.rumble_rr = float(d["SurfaceRumbleRR"])
    t.susp_fl = float(d["NormalizedSuspTravelFL"])
    t.susp_fr = float(d["NormalizedSuspTravelFR"])
    t.susp_rl = float(d["NormalizedSuspTravelRL"])
    t.susp_rr = float(d["NormalizedSuspTravelRR"])
    t.puddle_fl = float(d["WheelInPuddleFL"])
    t.puddle_fr = float(d["WheelInPuddleFR"])
    t.puddle_rl = float(d["WheelInPuddleRL"])
    t.puddle_rr = float(d["WheelInPuddleRR"])
    t.raw_slip_rl = float(d["TireSlipRatioRL"])
    t.num_cylinders = int(d["NumCylinders"])
    t.drivetrain = int(d["DrivetrainType"])
    t.torque = float(d["Torque"])
    
    global_tel = t

def telemetry_loop():
    global global_tel
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind((UDP_IP, UDP_PORT))
    sock.settimeout(0.5)
    print(f"[OK] Listening for Telemetry on {UDP_IP}:{UDP_PORT}")
    while True:
        try:
            data, _ = sock.recvfrom(512)
            parse_packet(data)
        except socket.timeout:
            global_tel = Telemetry()



#  Haptic stuff

class HapticEngine:
    def __init__(self):
        self.sample_rate = 48000
        
        self.p_eng = 0.0
        self.smooth_rpm = 0.0
        self.smooth_torque = 0.0
        self.max_torque = 300.0
        
        self.p_carrier = 0.0
        self.p_wheel_l = 0.0
        self.p_wheel_r = 0.0
        self.p_scrub_l = 0.0
        self.p_scrub_r = 0.0
        
        self.t_shift = 999.0
        self.shift_is_up = True
        self.shift_force = 0.0
        self.last_gear = 0
        
        self.t_impact_l = 999.0
        self.t_impact_r = 999.0
        self.impact_amp_l = 0.0
        self.impact_amp_r = 0.0
        self.last_susp = [0.0, 0.0, 0.0, 0.0]
        
        self.t_splash_l = 999.0
        self.t_splash_r = 999.0
        self.splash_depth_l = 0.0
        self.splash_depth_r = 0.0
        self.last_pud = [0.0, 0.0, 0.0, 0.0]
        
        self.t_judder = 999.0
        self.judder_amp = 0.0
        self.last_slip_sign_rl = 1
        
        self.t_crash = 999.0
        self.crash_severity = 0.0
        self.crash_bias_l = 0.5
        self.last_g_mag = 0.0

    def audio_callback(self, outdata, frames, time_info, status):
        tel = global_tel
        
        outdata.fill(0)
        if not tel.is_race_on:
            return
            
        dt = 1.0 / self.sample_rate
        t = np.arange(frames) * dt
        
        # ── EVENT DETECTION ──
        
        if tel.gear != self.last_gear and tel.speed_ms > 1.0:
            self.shift_is_up = (tel.gear > self.last_gear)
            self.t_shift = 0.0
            self.shift_force = min(1.0, max(0.1, tel.rpm / tel.rpm_max))
        self.last_gear = tel.gear
        
        cur_susp = [tel.susp_fl, tel.susp_fr, tel.susp_rl, tel.susp_rr]
        deltas = [cur_susp[i] - self.last_susp[i] for i in range(4)]
        self.last_susp = cur_susp
        
        if max(deltas[0], deltas[2]) > 0.15:
            self.t_impact_l = 0.0
            self.impact_amp_l = min(1.0, max(deltas[0], deltas[2]) * 3.0)
        if max(deltas[1], deltas[3]) > 0.15:
            self.t_impact_r = 0.0
            self.impact_amp_r = min(1.0, max(deltas[1], deltas[3]) * 3.0)
            
        cur_pud = [tel.puddle_fl, tel.puddle_fr, tel.puddle_rl, tel.puddle_rr]
        pud_deltas = [cur_pud[i] - self.last_pud[i] for i in range(4)]
        self.last_pud = cur_pud
        
        if max(pud_deltas[0], pud_deltas[2]) > 0.05:
            self.t_splash_l = 0.0
            self.splash_depth_l = min(1.0, max(cur_pud[0], cur_pud[2]) * 2.0)
        if max(pud_deltas[1], pud_deltas[3]) > 0.05:
            self.t_splash_r = 0.0
            self.splash_depth_r = min(1.0, max(cur_pud[1], cur_pud[3]) * 2.0)
            
        slip_sign_rl = 1 if tel.raw_slip_rl >= 0 else -1
        if slip_sign_rl != self.last_slip_sign_rl and abs(tel.raw_slip_rl) > 0.1:
            self.t_judder = 0.0
            self.judder_amp = min(1.0, abs(tel.raw_slip_rl))
        self.last_slip_sign_rl = slip_sign_rl
        
        g_mag = math.sqrt(tel.accel_x**2 + tel.accel_y**2 + tel.accel_z**2)
        g_delta = g_mag - self.last_g_mag
        if g_delta > 15.0:
            self.t_crash = 0.0
            self.crash_severity = min(g_delta / 40.0, 1.0)
            self.crash_bias_l = 0.5 - 0.4 * max(-1.0, min(1.0, tel.accel_y / 20.0))
        self.last_g_mag = g_mag

        # ── SYNTHESIS MATH ──
        
        if tel.torque > self.max_torque:
            self.max_torque = tel.torque
            
        torque_norm = max(0.0, min(1.0, tel.torque / self.max_torque)) if self.max_torque > 0 else 0.0
        load_factor = max(torque_norm, tel.accel)

        self.smooth_rpm = self.smooth_rpm + 0.15 * (tel.rpm - self.smooth_rpm)
        self.smooth_torque = self.smooth_torque + 0.20 * (load_factor - self.smooth_torque)
        smooth_rpm_norm = max(0.0, min(1.0, self.smooth_rpm / max(1.0, tel.rpm_max)))

        f0 = 45.0 + (smooth_rpm_norm * 65.0) 
        p_eng_arr = self.p_eng + 2 * np.pi * f0 * t
        self.p_eng = (self.p_eng + 2 * np.pi * f0 * frames * dt) % (2 * np.pi)

        sine_wave = np.sin(p_eng_arr)
        gritty_wave = np.clip(sine_wave * 1.8, -1.0, 1.0) 

        pulse_hz = 10.0 + (smooth_rpm_norm * 15.0)
        p_car_arr = self.p_carrier + 2 * np.pi * pulse_hz * t
        self.p_carrier = (self.p_carrier + 2 * np.pi * pulse_hz * frames * dt) % (2 * np.pi)
        chug_envelope = 0.7 + 0.3 * np.sin(p_car_arr)

        amp_base = 0.3 + (0.7 * self.smooth_torque)
        amp_eng = amp_base * chug_envelope * ENGINE_BOOST
        
        if tel.num_cylinders == 0:
            wave_eng = 0.0 # EVs have no combustion rumble
        else:
            wave_eng = gritty_wave * amp_eng

        w_hz = max(1.0, tel.speed_ms / (2 * np.pi * 0.33))
        p_w_arr = self.p_wheel_l + 2 * np.pi * w_hz * t
        self.p_wheel_l = (self.p_wheel_l + 2 * np.pi * w_hz * frames * dt) % (2 * np.pi)
        
        rumble_l = max(0.01, tel.rumble_fl, tel.rumble_rl) 
        rumble_r = max(0.01, tel.rumble_fr, tel.rumble_rr)
        road_l = np.random.normal(0, 1, frames) * rumble_l * (0.5 + 0.5 * np.sin(p_w_arr)) * ROAD_TEXTURE_BOOST
        road_r = np.random.normal(0, 1, frames) * rumble_r * (0.5 + 0.5 * np.sin(p_w_arr)) * ROAD_TEXTURE_BOOST

        slip_l = min(1.5, max(tel.tire_slip_fl, tel.tire_slip_rl))
        slip_r = min(1.5, max(tel.tire_slip_fr, tel.tire_slip_rr))
        
        sq_hz_l = 80 + slip_l * 100
        sq_hz_r = 80 + slip_r * 100
        
        p_sl_arr = self.p_scrub_l + 2 * np.pi * sq_hz_l * t
        self.p_scrub_l = (self.p_scrub_l + 2 * np.pi * sq_hz_l * frames * dt) % (2 * np.pi)
        scrub_l = ((p_sl_arr % (2 * np.pi)) / np.pi - 1.0) * (slip_l ** 1.5)
        
        p_sr_arr = self.p_scrub_r + 2 * np.pi * sq_hz_r * t
        self.p_scrub_r = (self.p_scrub_r + 2 * np.pi * sq_hz_r * frames * dt) % (2 * np.pi)
        scrub_r = ((p_sr_arr % (2 * np.pi)) / np.pi - 1.0) * (slip_r ** 1.5)

        t_shift_arr = self.t_shift + t
        self.t_shift += frames * dt
        if self.shift_is_up:
            wave_shift = np.sin(2 * np.pi * 120 * t_shift_arr) * np.exp(-t_shift_arr / 0.04) * self.shift_force * 5.0
        else:
            wave_shift = np.sin(2 * np.pi * 60 * t_shift_arr) * np.exp(-t_shift_arr / 0.08) * self.shift_force * 6.0
            
        t_imp_l = self.t_impact_l + t
        self.t_impact_l += frames * dt
        wave_imp_l = np.random.normal(0, 1, frames) * self.impact_amp_l * np.exp(-t_imp_l / 0.05)
        
        t_imp_r = self.t_impact_r + t
        self.t_impact_r += frames * dt
        wave_imp_r = np.random.normal(0, 1, frames) * self.impact_amp_r * np.exp(-t_imp_r / 0.05)
        
        t_spl_l = self.t_splash_l + t
        self.t_splash_l += frames * dt
        env_spl_l = (1.0 - np.exp(-t_spl_l / 0.03)) * np.exp(-t_spl_l / 0.12)
        wave_spl_l = np.random.normal(0, 1, frames) * env_spl_l * self.splash_depth_l * 1.5
        
        t_spl_r = self.t_splash_r + t
        self.t_splash_r += frames * dt
        env_spl_r = (1.0 - np.exp(-t_spl_r / 0.03)) * np.exp(-t_spl_r / 0.12)
        wave_spl_r = np.random.normal(0, 1, frames) * env_spl_r * self.splash_depth_r * 1.5
        
        t_jud = self.t_judder + t
        self.t_judder += frames * dt
        wave_jud = np.sign(np.sin(2 * np.pi * 10.0 * t_jud)) * np.exp(-t_jud / 0.15) * self.judder_amp
        
        t_cr = self.t_crash + t
        self.t_crash += frames * dt
        wave_cr_noise = np.random.normal(0, 1, frames) * self.crash_severity * np.exp(-t_cr / 0.03)

        # ── MASTER MIXDOWN ──
        mix_l = wave_eng + road_l + scrub_l + wave_shift + wave_imp_l + wave_spl_l + wave_jud + (wave_cr_noise * self.crash_bias_l)
        mix_r = wave_eng + road_r + scrub_r + wave_shift + wave_imp_r + wave_spl_r + wave_jud + (wave_cr_noise * (1.0 - self.crash_bias_l))

        outdata.fill(0)
        
        if outdata.shape[1] >= 4:
            outdata[:, 2] = np.clip(mix_l * HAPTIC_MASTER_VOLUME, -1.0, 1.0)
            outdata[:, 3] = np.clip(mix_r * HAPTIC_MASTER_VOLUME, -1.0, 1.0)


# Trigger states and logic

@dataclass
class TriggerState:
    last_gear:      int   = 0
    shift_active:   bool  = False
    shift_end_time: float = 0.0
    abs_phase:      float = 0.0
    rev_phase:      float = 0.0
    shift_phase:    float = 0.0

def advance_phase(phase: float, freq_hz: float, dt: float) -> float:
    return (phase + 2 * math.pi * freq_hz * dt) % (2 * math.pi)

def _force_to_feedback_params(force_norm: float):
    return 0, round(max(0.0, min(1.0, force_norm)) * 8)

def compute_left_trigger(tel: Telemetry, state: TriggerState, dt: float):
    brake = tel.brake
    max_front_slip = max(tel.tire_slip_fl, tel.tire_slip_fr)
    # 1. Base resistance
    force_norm = 1.0 if brake >= BRAKE_FULL_THRESHOLD else (brake * brake)
    if tel.handbrake:
        force_norm = min(1.0, force_norm + BRAKE_HANDBRAKE_BONUS / 255.0)

    # 2. ABS Pre-phase 
    pre_abs_slip = max(0.0, max_front_slip - (ABS_SLIP_THRESHOLD * 0.5))
    if pre_abs_slip > 0 and brake >= ABS_MIN_BRAKE and tel.speed_ms >= ABS_MIN_SPEED_MS:
        stiffen_factor = min(1.0, pre_abs_slip / (ABS_SLIP_THRESHOLD * 0.5))
        pre_abs_bump = 0.35 * stiffen_factor
        force_norm = min(1.0, force_norm + (1.0 - force_norm) * pre_abs_bump)

    pos, strength = _force_to_feedback_params(force_norm)

    # 3. ABS Active
    abs_condition = (
        brake >= ABS_MIN_BRAKE
        and tel.speed_ms >= ABS_MIN_SPEED_MS
        and max_front_slip >= ABS_SLIP_THRESHOLD
    )

    if abs_condition:
        slip_excess = max_front_slip - ABS_SLIP_THRESHOLD
        slip_norm = min(1.0, slip_excess / 0.5) 
        
        abs_hz = 10.0 + (slip_norm * 5.0)
        state.abs_phase = advance_phase(state.abs_phase, abs_hz, dt)
    
        phase_norm = (state.abs_phase % (2 * math.pi)) / (2 * math.pi)
        in_release = phase_norm > 0.50
        
        if in_release:
            drop_fraction = 0.8 + (slip_norm * 0.2)  
            strength = int(strength * (1.0 - drop_fraction))
        

    return {'effect': 'feedback', 'position': pos, 'strength': strength}

def compute_right_trigger(tel: Telemetry, state: TriggerState, dt: float):
    now = time.monotonic()
    accel = tel.accel
    rpm_ratio = tel.rpm / tel.rpm_max if tel.rpm_max > 0 else 0.0

    if tel.num_cylinders > 0:
        if tel.gear != state.last_gear and tel.speed_ms >= SHIFT_MIN_SPEED_MS:
            if tel.gear != 11:
                state.shift_active = True
                state.shift_end_time = now + SHIFT_THUMP_DURATION
    state.last_gear = tel.gear

    if tel.num_cylinders > 0 and state.shift_active:
        if now < state.shift_end_time:
            return {'effect': 'vibration', 'position': 0, 'amplitude': 8, 'frequency': SHIFT_THUMP_HZ}
        else:
            state.shift_active = False

    if tel.num_cylinders > 0 and rpm_ratio >= REVLIMIT_RATIO:
        return {'effect': 'vibration', 'position': 0, 'amplitude': 8, 'frequency': REVLIMIT_BUZZ_HZ}

    force_norm = 1.0 if accel >= THROTTLE_FULL_THRESHOLD else (accel * accel)
    strength = round(force_norm * 6)
    return {'effect': 'feedback', 'position': 0, 'strength': strength}

def apply_trigger(ds, side: str, eff: dict):
    if ds is None: return
    offset = ds.R_TRIG if side == 'right' else ds.L_TRIG
    kind = eff.get('effect', 'off')
    if kind == 'off' or (kind == 'feedback' and eff.get('strength', 0) == 0):
        _TE.off(ds.report, offset)
    elif kind == 'feedback':
        _TE.feedback(ds.report, offset, eff.get('position', 0), eff.get('strength', 0))
    elif kind == 'vibration':
        amp_raw = round(eff.get('amplitude', 4) / 8 * 80)
        _TE.simple_vibration(ds.report, offset, eff.get('position', 0), amp_raw, eff.get('frequency', 20))


# Main loop

def disable_legacy_rumble():
    try:
        devices = hid.enumerate(0x054c, 0x0ce6)
        if not devices: return False
        ds_device = hid.device()
        ds_device.open_path(devices[0]['path'])
        ds_device.set_nonblocking(1)
        report = bytearray([0x00] * 48)
        report[0] = 0x02  
        ds_device.write(report)
        ds_device.close()
        return True
    except Exception as e:
        print(f"HID Error: {e}")
        return False

def find_dualsense_audio_device():
    wasapi_index = None
    for idx, api in enumerate(sd.query_hostapis()):
        if "WASAPI" in api['name']:
            wasapi_index = idx
            break
            
    devices = sd.query_devices()
    # First, try to find the WASAPI 
    if wasapi_index is not None:
        for i, device in enumerate(devices):
            if "Wireless Controller" in device['name'] and device['max_output_channels'] >= 4 and device['hostapi'] == wasapi_index:
                return i
                
    # Fallback to any API 
    for i, device in enumerate(devices):
        if "Wireless Controller" in device['name'] and device['max_output_channels'] >= 4:
            return i
    return None

def main():
    print(" FH6 DualSense Mod ")
    
    try:
        ans = input("\nEnable Adaptive Triggers? (y/n) [y]: ").strip().lower()
        enable_triggers = ans != 'n'
    except (KeyboardInterrupt, EOFError):
        return
    
    # 1. Wakeup HID
    if disable_legacy_rumble():
        print("[OK] Sent HID Wakeup Packet.")
    else:
        print("[FAIL] Could not send HID Wakeup Packet.")
        
    time.sleep(0.2)
    
    # 2. Init Triggers
    ds = None
    if enable_triggers and DUALSENSE_AVAILABLE:
        try:
            ds = _DualSense()
            if ds.connect():
                print("[OK] DualSense HID Connected for Triggers.")
            else:
                ds = None
        except Exception as e:
            print(f"[WARN] DualSense Triggers failed: {e}")
            ds = None

    # 3. Init Audio
    audio_dev = find_dualsense_audio_device()
    if audio_dev is None:
        print("[ERROR] Could not find DualSense Audio Device. Exiting.")
        return
        
    engine = HapticEngine()
    wasapi_settings = None
    device_info = sd.query_devices(audio_dev)
    api_name = sd.query_hostapis(device_info['hostapi'])['name']
    
    if "WASAPI" in api_name:
        try:
            wasapi_settings = sd.WasapiSettings(exclusive=True)
            print(f"[OK] Starting HD Audio Stream on device {audio_dev} (WASAPI Exclusive Mode)")
        except AttributeError:
            print(f"[OK] Starting HD Audio Stream on device {audio_dev}")
    else:
        print(f"[OK] Starting HD Audio Stream on device {audio_dev} ({api_name})")
        
    stream = sd.OutputStream(
        device=audio_dev, channels=4, samplerate=48000, 
        callback=engine.audio_callback, dtype=np.float32,
        extra_settings=wasapi_settings, blocksize=256
    )
    
    # 4. Start Telemetry
    t_net = threading.Thread(target=telemetry_loop, daemon=True)
    t_net.start()
    
    # 5. Loop
    trig_state_l = TriggerState()
    trig_state_r = TriggerState()
    last_time = time.monotonic()
    
    with stream:
        print("\nPress Ctrl+C to stop.\n")
        try:
            while True:
                now = time.monotonic()
                dt = now - last_time
                last_time = now
                
                eff_l = compute_left_trigger(global_tel, trig_state_l, dt)
                eff_r = compute_right_trigger(global_tel, trig_state_r, dt)
                apply_trigger(ds, 'left', eff_l)
                apply_trigger(ds, 'right', eff_r)
                if ds is not None:
                    try:
                        ds.send()
                    except:
                        pass
                
                print(f"\r  RPM: {global_tel.rpm:5.0f} | Gear: {global_tel.gear:2d} | Speed: {global_tel.speed_ms*3.6:3.0f} km/h  ", end="")
                
                time.sleep(1/120.0) 
                
        except KeyboardInterrupt:
            print("\n\nShutting down...")

if __name__ == "__main__":
    main()
