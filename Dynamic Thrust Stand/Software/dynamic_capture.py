"""Event-based dynamic motor test logger, intentionally WITHOUT hardware-sync claims.

DAQ timestamps are estimated at PC acquisition (provided by gsv86lib). Arduino
thrust timestamps are estimates based on host receive time minus Arduino-reported
HX711 age. Windows serial buffering and device latencies remain unknown.

Output files have separate sensor timing and are never padded with repeated
HX711 samples. The derived pairing file clearly labels approximate alignment.
"""
from bisect import bisect_left
from statistics import median
from datetime import datetime
from pathlib import Path
import csv
import json
import math
import time

AXES = ('Fx_N','Fy_N','Fz_N','Mx_Nm','My_Nm','Mz_Nm')


def finite(value):
    try:
        x = float(value)
        return x if math.isfinite(x) else ''
    except (TypeError, ValueError):
        return ''


def nearest_match(samples, target_s, max_delta_s=0.06):
    """Return (closest, delta) if <= tolerance, otherwise (None, delta/None)."""
    if not samples:
        return None, None
    times = [a[0] for a in samples]
    i = bisect_left(times, target_s)
    candidates = [samples[j] for j in (i - 1, i) if 0 <= j < len(samples)]
    matched = min(candidates, key=lambda e: abs(e[0]-target_s))
    delta = matched[0] - target_s
    if abs(delta) > max_delta_s:
        return None, delta
    return matched, delta


class DynamicRecorder:
    """Stream original readings to CSV, then create an approximate pairing table."""
    MAX_PAIR_DELTA_S = 0.06

    def __init__(self, root, mode, daq_sps=100, filter_samples=10):
        root = Path(root)
        root.mkdir(parents=True, exist_ok=True)
        self.folder = root / ('dynamic_' + datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
        self.folder.mkdir()
        self.start_mono = time.perf_counter()
        self.started_iso = datetime.now().astimezone().isoformat(timespec='milliseconds')
        self.mode = str(mode)
        self.daq_sps = int(daq_sps)
        self.filter_samples = int(filter_samples)
        self.closed = False
        self.last_thrust_seq = None
        self.fresh_thrust_count = 0
        self.daq_count = 0
        self.arduino_count = 0
        self.command_count = 0
        self.invalid_daq_count = 0
        self.daq_rows_for_matching = []
        self.thrust_rows_for_matching = []
        self.handles = {}
        self.writers = {}
        headers = {
            'daq_frames.csv': ['PC_HostMonotonic_s','TimeFromStart_s','CalibrationAssumed', 'FilterWindowSamples',
                               *AXES, *(f'Filtered_{a}' for a in AXES),
                               *(f'GUIZeroOffset_{a}' for a in AXES), 'TorqueSign',
                               'TorqueTotalSignedGUIOffset_Nm', 'Mz_GUIOutputSignedCorrected_Nm'],
            'arduino_packets.csv': ['PC_ReceiveMonotonic_s','TimeFromStart_s','EstimatedThrustSample_s',
                                    'ThrustSeq','FreshThrust','EstimatedThrustAge_ms',
                                    'PWM_us','RPM','Thrust_g','Voltage_V','Current_A','Airspeed_mps',
                                    'ArduinoTorque_Nm'],
            'thrust_samples.csv': ['EstimatedThrustSampleMonotonic_s','TimeFromStart_s','ThrustSeq',
                                    'Thrust_g','PC_ReceiveMonotonic_s','EstimatedSampleAge_ms',
                                    'PWM_us_latest_packet','RPM_latest_packet'],
            'commands.csv': ['PC_CommandMonotonic_s','TimeFromStart_s','Command','Description'],
        }
        for name, header in headers.items():
            handle = (self.folder / name).open('w', newline='', encoding='utf-8')
            writer = csv.writer(handle)
            writer.writerow(header)
            self.handles[name] = handle
            self.writers[name] = writer
        self.info = {'mode':self.mode,'start_wall_time':self.started_iso,
                     'DAQ_requested_SPS':self.daq_sps,'DAQ_display_filter_samples':self.filter_samples,
                     'GSV_calibration':'Already applied by DAQ; not independently verified by GUI',
                     'Arduino_thrust':'HX711, nominally 10 SPS; timestamps estimated from receive time and sample age',
                     'timing':'Separate PC timestamped streams; NOT common-clock/hardware-synchronized',
                     'pairing':'Nearest DAQ host-estimated timestamp, max abs delta 60 ms, missing values blank',
                     'warning':'Small timestamp gaps are not proof of simultaneous device sampling or low absolute latency',
                     'DAQ_Mz_is_primary_torque':'Valid only when sensor Z axis aligned with motor shaft',
                     'dynamic_limits':'HX711 10 SPS and Windows buffering limit rapid-transient accuracy'}
        self._write_info()

    def _write_info(self):
        (self.folder/'session_info.json').write_text(json.dumps(self.info, indent=2), encoding='utf-8')

    def add_daq(self, monotonic, raw, filtered, offsets, calibrated, sign,
                torque_signed_offset=0.0, filter_samples=None):
        if self.closed: return
        try:
            raw = tuple(raw[:6])
            if len(raw) != 6 or any(finite(v) == '' for v in raw):
                self.invalid_daq_count += 1
                return
            fil = tuple(filtered[:6]) if filtered is not None else ('',)*6
            offs = tuple(offsets[:6])
            t = float(monotonic)
            self.writers['daq_frames.csv'].writerow([
                f'{t:.6f}', f'{t-self.start_mono:.6f}', int(calibrated),
                self.filter_samples if filter_samples is None else int(filter_samples),
                *[finite(v) for v in raw], *[finite(v) for v in fil],
                *[finite(v) for v in offs], sign,
                float(torque_signed_offset),
                float(sign)*float(raw[5])-float(torque_signed_offset) if calibrated else ''])
            self.daq_rows_for_matching.append((t, float(raw[5]), float(torque_signed_offset),
                                               float(sign), bool(calibrated)))
            self.daq_count += 1
        except (TypeError, ValueError, IndexError):
            self.invalid_daq_count += 1
            return

    def add_arduino(self, packet, monotonic):
        if self.closed: return False
        t = float(monotonic)
        seq = packet.get('thrust_sequence')
        source = packet.get('thrust_sample_monotonic')
        if source is None or not math.isfinite(source): source = t
        is_new = seq is not None and seq > 0 and seq != self.last_thrust_seq
        if seq is not None and seq > 0:
            self.last_thrust_seq = seq
        self.writers['arduino_packets.csv'].writerow([
            f'{t:.6f}',f'{t-self.start_mono:.6f}',f'{source-self.start_mono:.6f}',
            seq if seq is not None else '',int(is_new),f'{(t-source)*1000:.2f}',
            *[finite(packet.get(k)) for k in ('pwm','rpm','thrust','volt','curr','airspeed','arduino_torque')]])
        self.arduino_count += 1
        if is_new:
            thrust = finite(packet.get('thrust'))
            if thrust != '':
                self.writers['thrust_samples.csv'].writerow([
                    f'{source:.6f}',f'{source-self.start_mono:.6f}',seq,thrust,
                    f'{t:.6f}',f'{(t-source)*1000:.2f}',
                    finite(packet.get('pwm')),finite(packet.get('rpm'))])
                self.thrust_rows_for_matching.append((source, seq, thrust, t,
                                                      finite(packet.get('pwm')), finite(packet.get('rpm'))))
                self.fresh_thrust_count += 1
        return is_new

    def add_command(self, command, description='', timestamp=None):
        if self.closed: return
        t = time.perf_counter() if timestamp is None else float(timestamp)
        self.writers['commands.csv'].writerow([f'{t:.6f}',f'{t-self.start_mono:.6f}',
                                                  str(command),str(description)])
        self.command_count += 1

    def close(self):
        if self.closed: return self.folder
        self.closed = True
        for h in self.handles.values(): h.close()
        self.info.update({'end_wall_time':datetime.now().astimezone().isoformat(timespec='milliseconds'),
                          'daq_frames':self.daq_count,'arduino_packets':self.arduino_count,
                          'fresh_thrust_samples':self.fresh_thrust_count,'commands':self.command_count,
                          'rejected_daq_frames':self.invalid_daq_count})
        self._write_info()
        daq = sorted(self.daq_rows_for_matching, key=lambda row: row[0])
        # Precompute timestamps ONCE: long 100-SPS runs must not rescan every
        # DAQ frame for each 10-SPS thrust sample (quadratic-time pairing).
        daq_times = [row[0] for row in daq]
        pairing_gaps_ms = []
        paired = 0
        verified_pairs = 0
        out = self.folder/'approximate_thrust_torque_pairs.csv'
        with out.open('w', newline='', encoding='utf-8') as f:
            w = csv.writer(f)
            w.writerow(['EstimatedThrustTimeFromStart_s','ThrustSequence','Thrust_g','PacketPWM_us',
                        'PacketRPM','MatchedDAQTimeFromStart_s','TimeDifference_DAQminusThrust_ms',
                        'AbsTimeDifference_ms','DAQ_Mz_Raw_Nm','DAQ_Mz_GUIZeroAndTareCorrected_Nm',
                        'DAQ_Mz_Signed_GUIZeroCorrected_Nm','PairStatus','NOT_HardwareSynchronized'])
            for source,seq,thrust,receive,pwm,rpm in sorted(self.thrust_rows_for_matching):
                i = bisect_left(daq_times, source)
                candidates = [daq[j] for j in (i-1, i) if 0 <= j < len(daq)]
                pair = min(candidates, key=lambda row: abs(row[0]-source)) if candidates else None
                delta = pair[0]-source if pair is not None else None
                if delta is not None and abs(delta) > self.MAX_PAIR_DELTA_S:
                    pair = None
                if pair is None:
                    w.writerow([f'{source-self.start_mono:.6f}',seq,thrust,pwm,rpm,'',
                                f'{delta*1000:.2f}' if delta is not None else '',
                                f'{abs(delta)*1000:.2f}' if delta is not None else '',
                                '','','','NO_CLOSE_DAQ_FRAME',1])
                else:
                    paired += 1
                    pairing_gaps_ms.append(abs(delta)*1000)
                    t,mz,offset,sign,calibrated = pair
                    if calibrated:
                        verified_pairs += 1
                    w.writerow([f'{source-self.start_mono:.6f}',seq,thrust,pwm,rpm,
                                f'{t-self.start_mono:.6f}',f'{delta*1000:.2f}',f'{abs(delta)*1000:.2f}',
                                mz,mz-offset/sign if sign else '',
                                sign*mz-offset if calibrated else '',
                                'APPROXIMATE_PC_TIMESTAMP_PAIR' if calibrated else 'UNVERIFIED_DAQ_UNITS',1])
        sorted_gaps = sorted(pairing_gaps_ms)
        def percentile_95(values):
            return values[max(0, math.ceil(.95*len(values))-1)] if values else None
        timing_quality = {
            'recording_mode': self.mode,
            'DAQ_frames': self.daq_count,
            'Arduino_packets': self.arduino_count,
            'fresh_thrust_samples': self.fresh_thrust_count,
            'approximate_pairs_within_60ms': paired,
            'pairs_with_confirmed_device_units': verified_pairs,
            'unmatched_fresh_thrust_samples': self.fresh_thrust_count - paired,
            'pair_coverage_percent': round(100*paired/self.fresh_thrust_count, 2) if self.fresh_thrust_count else None,
            'median_absolute_PC_timestamp_gap_ms': round(median(sorted_gaps), 3) if sorted_gaps else None,
            'p95_absolute_PC_timestamp_gap_ms': round(percentile_95(sorted_gaps), 3) if sorted_gaps else None,
            'max_allowed_pair_gap_ms': 60,
            'important_limitation': (
                'Timestamp gaps compare host-estimated frame times, NOT actual sensor sampling instants. '
                'They do NOT measure DAQ-versus-Arduino transport latency, sensor filtering delay, '
                'clock phase, or physical synchronization.'),
            'interpretation': 'Appropriate primarily for slow ramps/steady windows; do not infer millisecond transient response',
        }
        (self.folder/'timing_quality.json').write_text(json.dumps(timing_quality, indent=2), encoding='utf-8')
        self.info['timing_quality_file'] = 'timing_quality.json'
        self._write_info()
        return self.folder
