#!/usr/bin/env python3
"""
RocketChip Mission Profile Generator (IVP-74)

Parses a human-readable .cfg file and generates a C++ header with a
constexpr MissionProfile struct. The generated header is compiled into
firmware — no runtime config loading.

Usage:
    python scripts/generate_profile.py profiles/rocket.cfg
    python scripts/generate_profile.py profiles/hab.cfg --symbol kHabProfile

The .cfg format is ArduPilot .param inspired: NAME VALUE # comment
"""

import argparse
import hashlib
import math
import os
import sys
from pathlib import Path

# ============================================================================
# Field definitions: (cfg_name, cpp_field, type, validation)
#
# Types: 'float', 'uint32', 'bool', 'opt_float', 'opt_uint32'
# Validation: (min, max) for scalars, (en_cfg_key, min, max) for opt_*, None for bools
# ============================================================================
FIELDS = [
    # IMPORTANT: Order must match MissionProfile struct declaration in
    # mission_profile.h. Designated initializers require declaration order.
    #
    # Timing
    ('ARMED_TIMEOUT_MS',    'armed_timeout_ms',          'uint32', (1000, 3600000)),
    ('ABORT_TIMEOUT_MS',    'abort_timeout_ms',           'uint32', (1000, 3600000)),
    ('COAST_TIMEOUT_MS',    'coast_timeout_ms',           'uint32', (1000, 600000)),
    ('LOS_TIMEOUT_S',       'los_timeout_s',              'float',  (1.0, 300.0)),
    # Guard thresholds
    ('LAUNCH_ACCEL',        'launch_accel_threshold',     'float',  (0.5, 500.0)),
    ('LAUNCH_HOLD_MS',      'launch_sustain_ms',          'uint32', (10, 5000)),
    ('BURNOUT_ACCEL',       'burnout_accel_threshold',    'float',  (0.1, 100.0)),
    ('BURNOUT_HOLD_MS',     'burnout_sustain_ms',         'uint32', (10, 5000)),
    ('APOGEE_VEL',          'apogee_velocity_threshold',  'float',  (0.01, 50.0)),
    ('APOGEE_HOLD_MS',      'apogee_sustain_ms',          'uint32', (10, 5000)),
    ('BARO_HOLD_MS',        'baro_peak_sustain_ms',       'uint32', (10, 5000)),
    ('MAIN_ALT_M',          'main_deploy_altitude_m',     'float',  (10.0, 10000.0)),
    ('MAIN_HOLD_MS',        'main_deploy_sustain_ms',     'uint32', (10, 5000)),
    ('LAND_VEL',            'landing_velocity_threshold', 'float',  (0.01, 10.0)),
    ('LAND_HOLD_MS',        'landing_sustain_ms',         'uint32', (100, 30000)),
    # Baro-stationary landing detection (IVP-120)
    ('BARO_LAND_RATE_MPS',  'baro_landing_rate_threshold_mps', 'float',  (0.05, 5.0)),
    ('BARO_LAND_HOLD_MS',   'baro_landing_sustain_ms',        'uint32', (500, 60000)),
    ('DESCENT_MAX_MS',      'descent_max_duration_ms',        'opt_uint32', ('DESCENT_MAX_EN', 1000, 36000000)),
    # Opening shock. Spike is specific force; delta-V is a drop in descent speed.
    ('CHUTE_SPIKE_MPS2',    'chute_spike_mps2',           'float',  (10.0, 200.0)),
    ('CHUTE_DELTAV_MPS',    'chute_deltav_mps',           'float',  (0.5, 50.0)),
    ('CHUTE_HOLD_MS',       'chute_sustain_ms',           'uint32', (10, 5000)),
    # Safety lockouts
    ('DEPLOY_LOCKOUT_MPS',  'deploy_lockout_mps',         'float',  (1.0, 1000.0)),
    ('APOGEE_LOCKOUT_MS',   'apogee_lockout_ms',          'uint32', (0, 60000)),
    # Timer backups
    ('BURNOUT_BACKUP_MS',   'burnout_backup_ms',          'uint32', (1000, 300000)),
    ('MAIN_BACKUP_MS',      'main_backup_ms',             'uint32', (5000, 3600000)),
    # Combinator config
    ('APOGEE_BOTH',         'apogee_require_both',        'bool',   None),
    # Abort behavior
    ('ABORT_DROGUE_BOOST',  'abort_fires_drogue_from_boost', 'bool', None),
    ('ABORT_DROGUE_COAST',  'abort_fires_drogue_from_coast', 'bool', None),
    # Pre-arm checks
    ('REQUIRE_GPS',         'require_gps_lock',           'bool',   None),
    ('REQUIRE_MAG',         'require_mag_cal',            'bool',   None),
    ('REQUIRE_RADIO',       'require_radio',              'bool',   None),
    # Pyro
    ('HAS_PYRO',            'has_pyro',                   'bool',   None),
    # USB console (sitting 5 catalog). Locked from console SET.
    ('USB_ARM_INH',         'usb_arm_inhibit',            'bool',   None),
    ('USB_CFG_EN',          'usb_config_en',              'bool',   None),
    # PIO backup timers (Option B: separate ENABLED/DISABLED state + numeric seconds)
    ('DROGUE_TIMER_S',      'drogue_timer_s',             'opt_float', ('DROGUE_TIMER_EN', 0.1, 3600.0)),
    ('MAIN_TIMER_S',        'main_timer_s',               'opt_float', ('MAIN_TIMER_EN',   0.1, 3600.0)),
    # Default location for WMM lookup (Core tier, no GPS)
    ('DEFAULT_LAT',         'default_lat_deg',            'float',  None),
    ('DEFAULT_LON',         'default_lon_deg',            'float',  None),
]

# Phase Q/R fields — 8-value rows (one value per flight phase).
# Order: IDLE ARMED BOOST COAST DROGUE_DESC MAIN_DESC LANDED ABORT
# These map to MissionProfile.phase_qr (PhaseQRTable struct).
QR_FIELDS = [
    # (cfg_name, struct_path, bounds)
    # Q scales — multipliers on baseline sigma^2 (must be >= 1.0)
    ('Q_ATT_SCALE',   'q_scale.attitude',   (1.0, 1000.0)),
    ('Q_VEL_SCALE',   'q_scale.velocity',   (1.0, 1000.0)),
    ('Q_ABIAS_SCALE', 'q_scale.accel_bias', (1.0, 1000.0)),
    ('Q_GBIAS_SCALE', 'q_scale.gyro_bias',  (1.0, 1000.0)),
    # R values — absolute measurement noise (must be > 0)
    ('R_BARO',        'r.r_baro',           (1e-6, 1e6)),
    ('R_MAG',         'r.r_mag',            (1e-6, 1e6)),
    ('R_GPS_POS',     'r.r_gps_pos',        (1e-6, 1e6)),
    ('R_GPS_VEL',     'r.r_gps_vel',        (1e-6, 1e6)),
]

# Radio config fields (IVP-96) — optional, defaults used if absent
RADIO_FIELDS = [
    # (cfg_name, default_value, type, validation)
    ('RADIO_MODE',      0,  'uint8',  (0, 2)),     # 0=TX, 1=RX, 2=relay
    ('RADIO_PROTOCOL',  0,  'uint8',  (0, 1)),     # 0=CCSDS, 1=MAVLink
    ('RADIO_RATE_HZ',   2,  'uint8',  (1, 10)),    # 1-10 Hz
    ('RADIO_POWER_DBM', 20, 'uint8',  (2, 20)),    # 2-20 dBm
]

NUM_PHASES = 8  # matches FlightPhase::kCount

# Profile ID mapping
PROFILE_IDS = {
    'Rocket':   'ProfileId::kRocket',
    'HAB':      'ProfileId::kHab',
    'Freeform': 'ProfileId::kFreeform',
}


def parse_cfg(filepath):
    """Parse a .cfg file into a dict of {NAME: raw_string_value}."""
    params = {}
    name = None

    with open(filepath, 'r') as f:
        for lineno, line in enumerate(f, 1):
            stripped = line.strip()
            if not stripped or stripped.startswith('#'):
                continue

            # Strip inline comment
            if '#' in stripped:
                stripped = stripped[:stripped.index('#')].strip()

            parts = stripped.split()
            if len(parts) < 2:
                print(f'WARNING: line {lineno}: expected NAME VALUE, got: {stripped}')
                continue

            key = parts[0]

            if key == 'PROFILE_NAME':
                name = parts[1]
            else:
                if key in params:
                    print(f'WARNING: line {lineno}: duplicate key {key}')
                # Store all values (multi-value for Q/R rows, single for others)
                params[key] = parts[1:]

    return name, params


def validate_radio_regulatory(radio_modem, power_dbm):
    """Enforce §3.6(1) Part 15 unlicensed narrowband FSK cap (<= 2 dBm)."""
    if radio_modem == 1 and power_dbm > 2:
        return (
            f'RADIO_POWER_DBM = {power_dbm}: narrowband FSK (RADIO_MODEM=1) '
            f'is locked to <= 2 dBm under §3.6(1) Part 15 guard '
            f'(kErrRegulatoryLocked)'
        )
    return None


def validate_and_convert(params):
    """Validate all fields and convert to typed values. Returns (scalars, qr) or exits."""
    result = {}
    errors = []

    for cfg_name, cpp_field, ftype, bounds in FIELDS:
        if cfg_name not in params:
            errors.append(f'Missing required field: {cfg_name}')
            continue

        raw = params[cfg_name][0]  # scalar fields: first (only) value

        try:
            if ftype == 'float':
                val = float(raw)
                if bounds and (val < bounds[0] or val > bounds[1]):
                    errors.append(
                        f'{cfg_name} = {val}: out of range '
                        f'[{bounds[0]}, {bounds[1]}]')
                result[cpp_field] = ('float', val)

            elif ftype == 'uint32':
                val = int(raw)
                if val < 0:
                    errors.append(f'{cfg_name} = {val}: must be non-negative')
                elif bounds and (val < bounds[0] or val > bounds[1]):
                    errors.append(
                        f'{cfg_name} = {val}: out of range '
                        f'[{bounds[0]}, {bounds[1]}]')
                result[cpp_field] = ('uint32', val)

            elif ftype == 'bool':
                if raw not in ('0', '1'):
                    errors.append(f'{cfg_name} = {raw}: must be 0 or 1')
                else:
                    result[cpp_field] = ('bool', raw == '1')

            elif ftype == 'opt_float':
                en_key, min_val, max_val = bounds
                if en_key not in params or not params[en_key]:
                    errors.append(f'Missing required enable field: {en_key}')
                    continue
                en_raw = params[en_key][0].upper()
                if en_raw not in ('ENABLED', 'DISABLED'):
                    errors.append(
                        f'{en_key} = {params[en_key][0]}: must be ENABLED or DISABLED')
                    continue
                enabled = (en_raw == 'ENABLED')
                val = float(raw)
                if not math.isfinite(val) or val < 0.0:
                    errors.append(f'{cfg_name} = {raw}: must be a finite value >= 0')
                elif enabled and (val < min_val or val > max_val):
                    errors.append(
                        f'{cfg_name} = {val}: when {en_key} is ENABLED, must be in '
                        f'[{min_val}, {max_val}]')
                result[cpp_field] = ('opt_float', (enabled, val))

            elif ftype == 'opt_uint32':
                en_key, min_val, max_val = bounds
                if en_key not in params or not params[en_key]:
                    errors.append(f'Missing required enable field: {en_key}')
                    continue
                en_raw = params[en_key][0].upper()
                if en_raw not in ('ENABLED', 'DISABLED'):
                    errors.append(
                        f'{en_key} = {params[en_key][0]}: must be ENABLED or DISABLED')
                    continue
                enabled = (en_raw == 'ENABLED')
                val = int(raw)
                if val < 0:
                    errors.append(f'{cfg_name} = {val}: must be non-negative')
                elif enabled and (val < min_val or val > max_val):
                    errors.append(
                        f'{cfg_name} = {val}: when {en_key} is ENABLED, must be in '
                        f'[{min_val}, {max_val}]')
                result[cpp_field] = ('opt_uint32', (enabled, val))

        except ValueError:
            errors.append(f'{cfg_name} = {raw}: invalid {ftype} value')

    # Validate Q/R phase fields (8 values per row)
    qr_data = {}  # cfg_name -> [float; 8]
    for cfg_name, struct_path, bounds in QR_FIELDS:
        if cfg_name not in params:
            errors.append(f'Missing required Q/R field: {cfg_name}')
            continue

        raw_vals = params[cfg_name]
        if len(raw_vals) != NUM_PHASES:
            errors.append(
                f'{cfg_name}: expected {NUM_PHASES} values, got {len(raw_vals)}')
            continue

        try:
            vals = [float(v) for v in raw_vals]
        except ValueError:
            errors.append(f'{cfg_name}: non-numeric value in row')
            continue

        for i, v in enumerate(vals):
            if v < bounds[0] or v > bounds[1]:
                errors.append(
                    f'{cfg_name}[{i}] = {v}: out of range '
                    f'[{bounds[0]}, {bounds[1]}]')
        qr_data[cfg_name] = vals

    # Validate QR_RAMP_STEPS (scalar)
    ramp_steps = 20  # default
    if 'QR_RAMP_STEPS' in params:
        try:
            ramp_steps = int(params['QR_RAMP_STEPS'][0])
            if ramp_steps < 1 or ramp_steps > 100:
                errors.append(
                    f'QR_RAMP_STEPS = {ramp_steps}: out of range [1, 100]')
        except ValueError:
            errors.append(f'QR_RAMP_STEPS: invalid integer')

    # Parse radio config fields (optional, defaults used if absent)
    radio_cfg = {}
    for cfg_name, default_val, ftype, bounds in RADIO_FIELDS:
        if cfg_name in params:
            try:
                val = int(params[cfg_name][0])
                if bounds and (val < bounds[0] or val > bounds[1]):
                    errors.append(
                        f'{cfg_name} = {val}: out of range '
                        f'[{bounds[0]}, {bounds[1]}]')
                radio_cfg[cfg_name] = val
            except ValueError:
                errors.append(f'{cfg_name}: invalid integer')
                radio_cfg[cfg_name] = default_val
        else:
            radio_cfg[cfg_name] = default_val

    radio_modem = 0
    if 'RADIO_MODEM' in params:
        try:
            radio_modem = int(params['RADIO_MODEM'][0])
            if radio_modem not in (0, 1):
                errors.append(f'RADIO_MODEM = {radio_modem}: must be 0 (LoRa) or 1 (FSK)')
        except ValueError:
            errors.append('RADIO_MODEM: invalid integer')
    reg_err = validate_radio_regulatory(radio_modem, radio_cfg['RADIO_POWER_DBM'])
    if reg_err:
        errors.append(reg_err)

    # Check for unknown fields
    known = {f[0] for f in FIELDS}
    known.update(f[3][0] for f in FIELDS if f[2] in ('opt_float', 'opt_uint32'))
    known.update(f[0] for f in QR_FIELDS)
    known.update(f[0] for f in RADIO_FIELDS)
    known.add('RADIO_MODEM')
    known.add('QR_RAMP_STEPS')
    known.add('DEFAULT_LOCATION_EN')
    known.add('MET_START')
    known.add('MET_DAYS')
    known.add('PIO_BACKUP_TIMER')
    known.add('LOG_POST_LAND_EN')
    known.add('LOG_POST_LAND_MS')
    known.add('LOG_PRETRIG_MS')
    known.add('LOG_DIAG_EN')
    known.add('LOG_FULL_POLICY')

    # Explicit DEFAULT_LOCATION_EN (replaces old 0,0 sentinel)
    default_loc_en = False
    if 'DEFAULT_LOCATION_EN' not in params or not params['DEFAULT_LOCATION_EN']:
        errors.append('Missing required enable field: DEFAULT_LOCATION_EN')
    else:
        loc_en_raw = params['DEFAULT_LOCATION_EN'][0].upper()
        if loc_en_raw not in ('ENABLED', 'DISABLED'):
            errors.append(
                f'DEFAULT_LOCATION_EN = {params["DEFAULT_LOCATION_EN"][0]}: '
                f'must be ENABLED or DISABLED')
        else:
            default_loc_en = (loc_en_raw == 'ENABLED')
    if 'default_lat_deg' in result and 'default_lon_deg' in result:
        dlat = result['default_lat_deg'][1]
        dlon = result['default_lon_deg'][1]
        if not math.isfinite(dlat):
            errors.append(f'DEFAULT_LAT = {dlat}: must be finite')
        elif default_loc_en and (dlat < -90.0 or dlat > 90.0):
            errors.append(
                f'DEFAULT_LAT = {dlat}: when DEFAULT_LOCATION_EN is ENABLED, '
                f'must be in [-90.0, 90.0]')
        if not math.isfinite(dlon):
            errors.append(f'DEFAULT_LON = {dlon}: must be finite')
        elif default_loc_en and (dlon < -180.0 or dlon > 180.0):
            errors.append(
                f'DEFAULT_LON = {dlon}: when DEFAULT_LOCATION_EN is ENABLED, '
                f'must be in [-180.0, 180.0]')
    result['has_default_location'] = ('bool', default_loc_en)

    met_raw = 'plug_in'
    if 'MET_START' in params and params['MET_START']:
        met_raw = params['MET_START'][0].lower()
    if met_raw in ('launch', 'boost'):
        result['met_start_mode'] = ('met_mode', 'MetStartMode::kLaunch')
    elif met_raw in ('plug_in', 'plug', 'boot'):
        result['met_start_mode'] = ('met_mode', 'MetStartMode::kPlugIn')
    else:
        errors.append(
            f'MET_START = {met_raw}: use launch or plug_in (numeric 0 is disallowed)')
        result['met_start_mode'] = ('met_mode', 'MetStartMode::kPlugIn')
    days_raw = '0'
    if 'MET_DAYS' in params and params['MET_DAYS']:
        days_raw = params['MET_DAYS'][0].lower()
    if days_raw in ('1', 'yes', 'true', 'on'):
        result['met_show_days'] = ('bool', True)
    elif days_raw in ('0', 'no', 'false', 'off'):
        result['met_show_days'] = ('bool', False)
    else:
        errors.append(f'MET_DAYS = {days_raw}: use yes or no')
        result['met_show_days'] = ('bool', False)
    pio_raw = '0'
    if 'PIO_BACKUP_TIMER' in params and params['PIO_BACKUP_TIMER']:
        pio_raw = params['PIO_BACKUP_TIMER'][0].lower()
    if pio_raw in ('1', 'yes', 'true', 'on'):
        result['pio_backup_timer_en'] = ('bool', True)
    elif pio_raw in ('0', 'no', 'false', 'off'):
        result['pio_backup_timer_en'] = ('bool', False)
    else:
        errors.append(f'PIO_BACKUP_TIMER = {pio_raw}: use 0 or 1')
        result['pio_backup_timer_en'] = ('bool', False)

    # Flight logging fields (Phase 2 Logging Rework; sensible flight defaults if omitted)
    log_pl_en_raw = params['LOG_POST_LAND_EN'][0].upper() if ('LOG_POST_LAND_EN' in params and params['LOG_POST_LAND_EN']) else 'ENABLED'
    if log_pl_en_raw not in ('ENABLED', 'DISABLED'):
        errors.append(f'LOG_POST_LAND_EN = {log_pl_en_raw}: must be ENABLED or DISABLED')
        log_pl_en = True
    else:
        log_pl_en = (log_pl_en_raw == 'ENABLED')
    log_pl_ms = 120000
    if 'LOG_POST_LAND_MS' in params and params['LOG_POST_LAND_MS']:
        try:
            log_pl_ms = int(params['LOG_POST_LAND_MS'][0])
            if log_pl_ms < 0:
                errors.append(f'LOG_POST_LAND_MS = {log_pl_ms}: must be non-negative')
            elif log_pl_en and (log_pl_ms < 1000 or log_pl_ms > 3600000):
                errors.append(f'LOG_POST_LAND_MS = {log_pl_ms}: when ENABLED, must be in [1000, 3600000]')
        except ValueError:
            errors.append('LOG_POST_LAND_MS: invalid integer')
    result['log_post_landing_stop_ms'] = ('opt_uint32', (log_pl_en, log_pl_ms))

    log_pretrig_ms = 2000
    if 'LOG_PRETRIG_MS' in params and params['LOG_PRETRIG_MS']:
        try:
            log_pretrig_ms = int(params['LOG_PRETRIG_MS'][0])
            if log_pretrig_ms < 500 or log_pretrig_ms > 10000:
                errors.append(f'LOG_PRETRIG_MS = {log_pretrig_ms}: out of range [500, 10000]')
        except ValueError:
            errors.append('LOG_PRETRIG_MS: invalid integer')
    result['log_pretrigger_ms'] = ('uint32', log_pretrig_ms)

    log_diag_raw = params['LOG_DIAG_EN'][0].lower() if ('LOG_DIAG_EN' in params and params['LOG_DIAG_EN']) else '0'
    if log_diag_raw in ('1', 'yes', 'true', 'on'):
        result['log_diagnostics_en'] = ('bool', True)
    elif log_diag_raw in ('0', 'no', 'false', 'off'):
        result['log_diagnostics_en'] = ('bool', False)
    else:
        errors.append(f'LOG_DIAG_EN = {log_diag_raw}: use 0 or 1')
        result['log_diagnostics_en'] = ('bool', False)

    log_pol_raw = params['LOG_FULL_POLICY'][0].lower() if ('LOG_FULL_POLICY' in params and params['LOG_FULL_POLICY']) else 'stop'
    pol_map = {
        'stop': 'LogFullPolicy::kStop',
        'trigger_ring': 'LogFullPolicy::kTriggerRing',
        'moving_ring': 'LogFullPolicy::kMovingRing',
    }
    if log_pol_raw in pol_map:
        result['log_full_policy'] = ('enum', pol_map[log_pol_raw])
    else:
        errors.append(f'LOG_FULL_POLICY = {log_pol_raw}: use stop, trigger_ring, or moving_ring')
        result['log_full_policy'] = ('enum', 'LogFullPolicy::kStop')

    # Cross-field table validation (cFS validator pattern)
    has_pyro = result.get('has_pyro', ('bool', False))[1]
    pio_en = result.get('pio_backup_timer_en', ('bool', False))[1]
    drg_en, drg_val = result.get('drogue_timer_s', ('opt_float', (False, 0.0)))[1]
    main_en, main_val = result.get('main_timer_s', ('opt_float', (False, 0.0)))[1]
    if (drg_en or main_en) and not has_pyro:
        errors.append('DROGUE_TIMER_EN/MAIN_TIMER_EN = ENABLED requires HAS_PYRO = 1')
    if (drg_en or main_en) and not pio_en:
        errors.append('DROGUE_TIMER_EN/MAIN_TIMER_EN = ENABLED requires PIO_BACKUP_TIMER = 1')
    if drg_en and main_en and main_val <= drg_val:
        errors.append(
            f'MAIN_TIMER_S ({main_val}) must be greater than DROGUE_TIMER_S '
            f'({drg_val}) when both are ENABLED')
    # HAB lockout skip is not implemented (WN-195). Re-adding the cfg key
    # must fail, not silently ignore, until a named HAB sitting wires it.
    rejected = {
        'EMERG_DEPLOY': 'HAB lockout skip is not implemented '
                        '(WN-195 / rem WB R-11); lockouts always apply',
        # Channel routing / fault policy are not MissionProfile fields.
        # PIO SM0/SM1 drive the pins they were inited with; in-flight
        # fault is degrade-in-place (R-21). PIO-backup sitting may wire
        # these later — until then a .cfg key must fail, not warn-and-drop.
        'DROGUE_TIMER_ACTION': 'not a MissionProfile field; drogue PIO '
                               'fires the drogue pin from init',
        'MAIN_TIMER_ACTION': 'not a MissionProfile field; main PIO '
                             'fires the main pin from init',
        'SAFE_MODE_ACTION': 'not a MissionProfile field; in-flight fault '
                            'is degrade-in-place (R-21), not a cfg switch',
    }
    for key in params:
        if key in rejected:
            errors.append(f'{key}: {rejected[key]}')
        elif key not in known:
            print(f'WARNING: unknown field: {key} (ignored)')

    if errors:
        print('ERRORS in profile:')
        for e in errors:
            print(f'  - {e}')
        sys.exit(1)

    return result, qr_data, ramp_steps, radio_cfg


def _emit_phase_qr(qr_data, ramp_steps):
    """Emit PhaseQRTable designated initializer block."""
    # Phase names for comments
    phase_names = ['IDLE', 'ARMED', 'BOOST', 'COAST',
                   'DROGUE_DESC', 'MAIN_DESC', 'LANDED', 'ABORT']

    # Build per-phase entries from the row data
    # QR_FIELDS order: Q_ATT, Q_VEL, Q_ABIAS, Q_GBIAS, R_BARO, R_MAG, R_GPS_POS, R_GPS_VEL
    q_att   = qr_data.get('Q_ATT_SCALE',   [1.0] * NUM_PHASES)
    q_vel   = qr_data.get('Q_VEL_SCALE',   [1.0] * NUM_PHASES)
    q_abias = qr_data.get('Q_ABIAS_SCALE', [1.0] * NUM_PHASES)
    q_gbias = qr_data.get('Q_GBIAS_SCALE', [1.0] * NUM_PHASES)
    r_baro  = qr_data.get('R_BARO',        [0.001] * NUM_PHASES)
    r_mag   = qr_data.get('R_MAG',         [0.008] * NUM_PHASES)
    r_gpos  = qr_data.get('R_GPS_POS',     [12.25] * NUM_PHASES)
    r_gvel  = qr_data.get('R_GPS_VEL',     [0.25] * NUM_PHASES)

    lines = []
    lines.append('    .phase_qr = {.phases = {')
    for i in range(NUM_PHASES):
        lines.append(f'        // {phase_names[i]} ({i})')
        lines.append(f'        {{.q_scale = {{{q_att[i]}f, {q_vel[i]}f, '
                     f'{q_abias[i]}f, {q_gbias[i]}f}},')
        lines.append(f'         .r = {{{r_baro[i]}f, {r_mag[i]}f, '
                     f'{r_gpos[i]}f, {r_gvel[i]}f}}}},')
    lines.append(f'    }}, .ramp_steps = {ramp_steps}}},')
    return lines


def _derive_rf_params(radio_cfg):
    """Derive SF/BW/CR from protocol + rate."""
    protocol = radio_cfg['RADIO_PROTOCOL']
    rate = radio_cfg['RADIO_RATE_HZ']

    # Packet size: CCSDS=54B, MAVLink=105B
    pkt_size = 54 if protocol == 0 else 105

    # At SF7, airtime per packet:
    #   BW125: ~100ms (54B), ~200ms (105B)
    #   BW250: ~50ms (54B),  ~100ms (105B)
    #   BW500: ~25ms (54B),  ~50ms (105B)
    # Max duty cycle target: 50% → max rate = 1000 / (2 * airtime_ms)

    # Start with BW125 (longest range), increase if rate requires it
    if protocol == 0:  # CCSDS 54B
        if rate <= 5:
            bw = 125  # airtime ~100ms, 5Hz = 50% duty
        else:
            bw = 250  # airtime ~50ms, 10Hz = 50% duty
    else:  # MAVLink 105B
        if rate <= 2:
            bw = 125  # airtime ~200ms, 2Hz = 40% duty
        elif rate <= 5:
            bw = 250  # airtime ~100ms, 5Hz = 50% duty
        else:
            bw = 500  # airtime ~50ms, 10Hz = 50% duty

    return 7, bw, 5  # SF7, derived BW, CR 4/5


def generate_header(name, values, qr_data, ramp_steps, cfg_path, symbol,
                    radio_cfg, output_path):
    """Generate the C++ header file."""
    # Compute source file hash for traceability (A2)
    with open(cfg_path, 'rb') as f:
        src_hash = hashlib.sha256(f.read()).hexdigest()[:16]

    repo_root = Path(__file__).resolve().parent.parent
    try:
        cfg_display = Path(cfg_path).resolve().relative_to(repo_root).as_posix()
    except ValueError:
        cfg_display = Path(cfg_path).as_posix()

    profile_id = PROFILE_IDS.get(name, 'ProfileId::kRocket')

    lines = []
    lines.append('// SPDX-License-Identifier: GPL-3.0-or-later')
    lines.append('// Copyright (c) 2025-2026 Rocket Chip Project')
    lines.append('// AUTO-GENERATED by scripts/generate_profile.py')
    lines.append(f'// GENERATED_FROM: {cfg_display} (sha256: {src_hash})')
    lines.append('//')
    lines.append('// Do not edit this file directly.')
    lines.append(f'// Edit {cfg_display} and re-run the generator.')
    lines.append('')
    # Include guard (JSF AV — standard #ifndef guard, not non-standard #pragma once).
    # Derived from the output filename so each generated header is unique.
    guard = 'ROCKETCHIP_' + os.path.splitext(os.path.basename(output_path))[0].upper() + '_H'
    lines.append(f'#ifndef {guard}')
    lines.append(f'#define {guard}')
    lines.append('#include "mission_profile.h"')
    lines.append('#include "rocketchip/radio_config.h"')
    lines.append('')
    lines.append('namespace rc {')
    lines.append('')
    lines.append(f'inline constexpr MissionProfile {symbol} = {{')
    lines.append(f'    .id = {profile_id},')

    # Name field — truncate to 15 chars (char[16] with null)
    safe_name = name[:15]
    lines.append(f'    .name = "{safe_name}",')
    lines.append('')

    # Emit scalar fields in struct order
    for _, cpp_field, _, _ in FIELDS:
        ftype, val = values[cpp_field]
        if ftype == 'float':
            lines.append(f'    .{cpp_field} = {val}f,')
        elif ftype == 'uint32':
            lines.append(f'    .{cpp_field} = {val},')
        elif ftype == 'bool':
            lines.append(f'    .{cpp_field} = {"true" if val else "false"},')
        elif ftype == 'opt_float':
            en, fval = val
            lines.append(
                f'    .{cpp_field} = {{.enabled = {"true" if en else "false"}, '
                f'.value = {fval}f}},')
        elif ftype == 'opt_uint32':
            en, uval = val
            lines.append(
                f'    .{cpp_field} = {{.enabled = {"true" if en else "false"}, '
                f'.value = {uval}}},')

    # has_default_location: explicit DEFAULT_LOCATION_EN key (replaces old 0,0 sentinel)
    lines.append(
        f'    .has_default_location = '
        f'{"true" if values["has_default_location"][1] else "false"},')
    lines.append(f'    .met_start_mode = {values["met_start_mode"][1]},')
    lines.append(f'    .met_show_days = {"true" if values["met_show_days"][1] else "false"},')
    lines.append(f'    .pio_backup_timer_en = {"true" if values["pio_backup_timer_en"][1] else "false"},')
    lpl_en, lpl_ms = values['log_post_landing_stop_ms'][1]
    lines.append(
        f'    .log_post_landing_stop_ms = {{.enabled = {"true" if lpl_en else "false"}, '
        f'.value = {lpl_ms}}},')
    lines.append(f'    .log_pretrigger_ms = {values["log_pretrigger_ms"][1]},')
    lines.append(f'    .log_diagnostics_en = {"true" if values["log_diagnostics_en"][1] else "false"},')
    lines.append(f'    .log_full_policy = {values["log_full_policy"][1]},')

    # Emit phase Q/R table
    lines.append('')
    lines.extend(_emit_phase_qr(qr_data, ramp_steps))

    lines.append('};')
    lines.append('')

    # Static assertions (A3)
    lines.append(f'// Compile-time validation')
    lines.append(f'static_assert({symbol}.launch_accel_threshold > 0.0f,')
    lines.append(f'              "LAUNCH_ACCEL must be positive");')
    lines.append(f'static_assert({symbol}.main_deploy_altitude_m > 0.0f,')
    lines.append(f'              "MAIN_ALT_M must be positive");')
    lines.append(f'static_assert({symbol}.armed_timeout_ms > 0,')
    lines.append(f'              "ARMED_TIMEOUT_MS must be positive");')
    lines.append(f'static_assert({symbol}.landing_sustain_ms >= 100,')
    lines.append(f'              "LAND_HOLD_MS must be at least 100ms");')
    lines.append(f'static_assert({symbol}.phase_qr.ramp_steps >= 1,')
    lines.append(f'              "QR_RAMP_STEPS must be >= 1");')
    lines.append(f'static_assert(!{symbol}.drogue_timer_s.enabled || {symbol}.drogue_timer_s.value > 0.0f,')
    lines.append(f'              "DROGUE_TIMER_S must be positive when DROGUE_TIMER_EN is ENABLED");')
    lines.append(f'static_assert(!{symbol}.main_timer_s.enabled || {symbol}.main_timer_s.value > 0.0f,')
    lines.append(f'              "MAIN_TIMER_S must be positive when MAIN_TIMER_EN is ENABLED");')
    lines.append(f'static_assert(!({symbol}.drogue_timer_s.enabled && {symbol}.main_timer_s.enabled) ||')
    lines.append(f'              {symbol}.main_timer_s.value > {symbol}.drogue_timer_s.value,')
    lines.append(f'              "MAIN_TIMER_S must exceed DROGUE_TIMER_S when both are ENABLED");')
    lines.append(f'static_assert({symbol}.coast_timeout_ms > 0,')
    lines.append(f'              "COAST_TIMEOUT_MS must be positive");')
    lines.append(f'static_assert({symbol}.main_backup_ms > 0,')
    lines.append(f'              "MAIN_BACKUP_MS must be positive");')
    lines.append(f'static_assert(!{symbol}.descent_max_duration_ms.enabled || {symbol}.descent_max_duration_ms.value > 0,')
    lines.append(f'              "DESCENT_MAX_MS must be positive when DESCENT_MAX_EN is ENABLED");')
    lines.append(f'static_assert(!{symbol}.has_default_location || ({symbol}.default_lat_deg >= -90.0f && {symbol}.default_lat_deg <= 90.0f && {symbol}.default_lon_deg >= -180.0f && {symbol}.default_lon_deg <= 180.0f),')
    lines.append(f'              "DEFAULT_LAT/LON out of range when DEFAULT_LOCATION_EN is ENABLED");')
    # Emit RadioConfig (IVP-96)
    sf, bw, cr = _derive_rf_params(radio_cfg)
    protocol_enum = 'EncoderType::kCcsds' if radio_cfg['RADIO_PROTOCOL'] == 0 else 'EncoderType::kMavlink'
    radio_symbol = symbol.replace('Profile', 'RadioConfig').replace('profile', 'radio_config')
    if radio_symbol == symbol:
        radio_symbol = symbol + 'Radio'

    lines.append('')
    mode_map = {0: 'RadioRole::kTx', 1: 'RadioRole::kRx', 2: 'RadioRole::kRelay'}
    mode_enum = mode_map.get(radio_cfg['RADIO_MODE'], 'RadioRole::kTx')

    lines.append(f'inline constexpr RadioConfig {radio_symbol} = {{')
    lines.append(f'    .mode             = {mode_enum},')
    lines.append(f'    .protocol         = {protocol_enum},')
    lines.append(f'    .nav_rate_hz      = {radio_cfg["RADIO_RATE_HZ"]},')
    lines.append(f'    .power_dbm        = {radio_cfg["RADIO_POWER_DBM"]},')
    lines.append(f'    .spreading_factor = {sf},')
    lines.append(f'    .bandwidth_khz    = {bw},')
    lines.append(f'    .coding_rate      = {cr},')
    lines.append('};')

    lines.append('')
    lines.append('} // namespace rc')
    lines.append('')
    lines.append(f'#endif  // {guard}')
    lines.append('')

    content = '\n'.join(lines)

    with open(output_path, 'w', newline='\n') as f:
        f.write(content)


def main():
    parser = argparse.ArgumentParser(
        description='Generate C++ MissionProfile header from .cfg file')
    parser.add_argument('config', help='Path to .cfg file')
    parser.add_argument('--symbol', default='kDefaultRocketProfile',
                        help='C++ symbol name (default: kDefaultRocketProfile)')
    parser.add_argument('--output',
                        default='src/flight_director/mission_profile_data.h',
                        help='Output header path')
    args = parser.parse_args()

    if not os.path.exists(args.config):
        print(f'ERROR: Config file not found: {args.config}')
        sys.exit(1)

    name, params = parse_cfg(args.config)
    if name is None:
        print('ERROR: PROFILE_NAME not found in config')
        sys.exit(1)

    values, qr_data, ramp_steps, radio_cfg = validate_and_convert(params)

    generate_header(name, values, qr_data, ramp_steps, args.config,
                    args.symbol, radio_cfg, args.output)

    print(f'Generated {args.output}')
    print(f'  Profile: {name}')
    print(f'  Symbol:  {args.symbol}')
    print(f'  Fields:  {len(values)}')
    print(f'  Source:  {args.config}')


if __name__ == '__main__':
    main()
