import json, sys, struct
sys.path.insert(0, '.')
from sdo import request
E = json.load(open(sys.argv[1]))['endpoints']
st, rep, val = request(0, 0)
print('endpoint 0 (json crc):', val, 'status', st)
keys = ['vbus_voltage', 'ibus', 'config.dc_bus_overvoltage_trip_level', 'config.dc_bus_undervoltage_trip_level',
 'config.dc_max_positive_current', 'config.dc_max_negative_current', 'config.max_regen_current',
 'config.brake_resistor0.enable', 'config.brake_resistor0.resistance', 'config.brake_resistor0.enable_dc_bus_voltage_feedback',
 'config.brake_resistor0.dc_bus_voltage_feedback_ramp_start', 'config.brake_resistor0.dc_bus_voltage_feedback_ramp_end',
 'brake_resistor0.current_meas', 'brake_resistor0.is_saturated', 'can.config.baud_rate', 'can.config.protocol',
 'axis0.current_state', 'axis0.active_errors', 'axis0.disarm_reason', 'axis0.procedure_result',
 'axis0.config.motor.motor_type', 'axis0.config.motor.pole_pairs', 'axis0.config.motor.torque_constant',
 'axis0.config.motor.current_soft_max', 'axis0.config.motor.current_hard_max', 'axis0.config.motor.calibration_current',
 'axis0.config.motor.resistance_calib_max_voltage', 'axis0.config.motor.phase_resistance', 'axis0.config.motor.phase_inductance',
 'axis0.controller.config.control_mode', 'axis0.controller.config.input_mode', 'axis0.controller.config.vel_limit',
 'axis0.controller.config.vel_limit_tolerance', 'axis0.controller.config.enable_overspeed_error',
 'axis0.controller.config.enable_torque_mode_vel_limit', 'axis0.controller.config.vel_gain', 'axis0.controller.config.pos_gain',
 'axis0.config.enable_watchdog', 'axis0.config.watchdog_timeout', 'axis0.config.startup_closed_loop_control',
 'axis0.config.can.node_id', 'axis0.config.can.heartbeat_msg_rate_ms', 'axis0.config.can.encoder_msg_rate_ms',
 'axis0.config.can.iq_msg_rate_ms', 'axis0.config.can.bus_voltage_msg_rate_ms', 'axis0.config.can.error_msg_rate_ms',
 'axis0.config.can.torques_msg_rate_ms', 'axis0.config.I_bus_soft_min', 'axis0.config.I_bus_soft_max',
 'inc_encoder0.config.enabled', 'axis0.config.load_encoder', 'axis0.config.commutation_encoder', 'axis0.pos_estimate',
 'axis0.motor.fet_thermistor.temperature', 'axis0.motor.motor_thermistor.temperature', 'axis0.config.motor.direction']
for k in keys:
    e = E.get(k)
    if e is None: print(f'{k:62s} (not in this firmware)'); continue
    t = e['type']; st, rep, val = request(0, e['id'])
    if st != 1: print(f'{k:62s} id {e["id"]:4d}  status {st}'); continue
    if t == 'float': v = struct.unpack('<f', struct.pack('<I', val))[0]; v = f'{v:.6g}'
    elif t == 'int32': v = struct.unpack('<i', struct.pack('<I', val))[0]
    else: v = val
    print(f'{k:62s} id {e["id"]:4d}  {t:8s} {v}')
