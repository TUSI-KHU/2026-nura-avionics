#!/usr/bin/env python3
"""Parse NURA SD/QSPI/plain flight logs into one readable CSV per input."""

from __future__ import annotations

import argparse
import csv
import struct
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Iterable


SCRIPT_DIR = Path(__file__).resolve().parent
REPO_ROOT = SCRIPT_DIR.parent
sys.path.insert(0, str(REPO_ROOT / "tools"))
import decode_flight_log as container_decoder  # noqa: E402


FRAME_MAGIC = 0x4E4C
FRAME_MAGIC_BYTES = struct.pack("<H", FRAME_MAGIC)
FRAME_VERSION = 1
MAX_FRAME_BYTES = 256

HEADER_STRUCT = struct.Struct("<HBBHII")
FAST_STRUCT = struct.Struct("<BBHII3h3h4hI3h3hIiiiH")
SLOW_STRUCT = struct.Struct("<BBHI3h3hIiiihhHBIIIHBBB")
EVENT_STRUCT = struct.Struct("<BBBBII")
DECISION_STRUCT = struct.Struct("<IBBBBBBHffff")

RECORD_TYPES = {
    1: "FAST_SAMPLE",
    2: "SLOW_SAMPLE",
    3: "EVENT",
    4: "DECISION",
}

STATES = {
    0: "INIT",
    1: "SAFE",
    2: "ARMED",
    3: "LAUNCH",
    4: "COAST",
    5: "APOGEE",
    6: "DROGUE",
    7: "DEPLOY",
    8: "GROUND",
    9: "FAULT",
}

EVENT_IDS = {
    1: "BOOT",
    2: "STATE_TRANSITION",
    3: "GROUND_STOP",
    4: "STORAGE_FAULT",
}

# Must stay in the exact enum order from missions/flight/flight_trace.h.
DECISION_KINDS = {
    0: "NONE",
    1: "LAUNCH_ACCEL",
    2: "BURNOUT_ACCEL",
    3: "APOGEE_PREDICTION",
    4: "APOGEE_DESCENT",
    5: "APOGEE_TIMER",
    6: "BARO_FAULT_TILT",
    7: "FORCE_DEPLOY",
    8: "BENCH_RESET",
    9: "MAIN_DEPLOY",
    10: "LANDING",
}

DECISION_RESULTS = {
    0: "OBSERVE",
    1: "REJECT",
    2: "ACCEPT",
}

DECISION_REASON_BITS = {
    1 << 0: "PRIMARY_SENSOR",
    1 << 1: "FALLBACK_SENSOR",
    1 << 2: "THRESHOLD_MET",
    1 << 3: "THRESHOLD_NOT_MET",
    1 << 4: "CONFIRMATION_MET",
    1 << 5: "TOO_EARLY",
    1 << 6: "SENSOR_FAULT",
    1 << 7: "TIMEOUT",
    1 << 8: "QUALITY_REJECT",
    1 << 9: "FORCED",
}

FAST_FLAG_BITS = {
    1 << 0: "LOW_IMU_UPDATED",
    1 << 1: "ATTITUDE_VALID",
    1 << 2: "TILT_VALID",
    1 << 3: "BARO_VALID",
    1 << 4: "BARO_REFERENCE_VALID",
    1 << 5: "BARO_FAULT",
    1 << 6: "GPS_FIX",
}

GPS_FLAG_BITS = {
    1 << 0: "GPS_VALID",
    1 << 1: "GPS_FIX",
}

HEALTH_FLAG_BITS = {
    1 << 0: "HIGH_ACCEL_OK",
    1 << 1: "MAG_OK",
    1 << 2: "STORAGE_OK",
    1 << 3: "PYRO_CONTINUITY_OK",
    1 << 4: "DEPLOY_FIRED",
}

BARO_FAULT_FLAG_BITS = {
    1 << 0: "READ_FAIL",
    1 << 1: "STALE",
    1 << 2: "BAD_VALUE",
    1 << 3: "STUCK",
}

BASE_COLUMNS = [
    "row_kind",
    "source_file",
    "source_path",
    "container_format",
    "container_session_id",
    "valid_container_blocks",
    "container_stop_reason",
    "logical_stream_bytes",
    "parse_status",
    "torn_tail_bytes",
    "skipped_corrupt_bytes",
    "crc_failures",
    "structure_failures",
    "sequence_discontinuities",
    "offset",
    "sequence",
    "timestamp_ms",
    "timestamp_s",
    "record_type_id",
    "record_type",
    "payload_length",
    "crc_hex",
]

PAYLOAD_COLUMNS = [
    "state_id",
    "state",
    "flags_raw",
    "flags",
    "health_flags_raw",
    "health_flags",
    "decision_seq",
    "low_imu_updated_ms",
    "low_accel_x_g",
    "low_accel_y_g",
    "low_accel_z_g",
    "low_gyro_x_dps",
    "low_gyro_y_dps",
    "low_gyro_z_dps",
    "roll_deg",
    "pitch_deg",
    "yaw_deg",
    "tilt_deg",
    "high_g_updated_ms",
    "high_raw_x",
    "high_raw_y",
    "high_raw_z",
    "high_accel_x_g",
    "high_accel_y_g",
    "high_accel_z_g",
    "baro_updated_ms",
    "pressure_pa",
    "raw_altitude_m",
    "filtered_altitude_m",
    "battery_mv",
    "gps_flags_raw",
    "gps_flags",
    "mag_updated_ms",
    "mag_raw_x",
    "mag_raw_y",
    "mag_raw_z",
    "mag_x_ut",
    "mag_y_ut",
    "mag_z_ut",
    "gps_updated_ms",
    "latitude_deg",
    "longitude_deg",
    "gps_altitude_m",
    "gps_speed_mps",
    "gps_course_deg",
    "gps_hdop",
    "gps_satellites",
    "gps_chars_processed",
    "gps_passed_checksum",
    "gps_failed_checksum",
    "baro_fault_flags",
    "baro_faults",
    "baro_consecutive_read_fail_count",
    "baro_consecutive_bad_value_count",
    "baro_total_bad_value_count",
    "event_id",
    "event",
    "previous_state_id",
    "previous_state",
    "current_state_id",
    "current_state",
    "reserved",
    "data0",
    "data1",
    "kind_id",
    "kind",
    "result_id",
    "result",
    "count0",
    "count1",
    "reason_raw",
    "reason",
    "value0",
    "value1",
    "value2",
    "value3",
    "payload_hex",
]


@dataclass
class ParsedFrame:
    offset: int
    sequence: int
    timestamp_ms: int
    record_type_id: int
    record_type: str
    payload_length: int
    crc: int
    payload: dict[str, Any]


@dataclass
class ContainerResult:
    stream: bytes
    format_name: str
    session_id: int | None = None
    valid_blocks: int = 0
    stop_reason: str = "physical_eof"
    empty_preallocated: bool = False
    damaged: bool = False


@dataclass
class ParseDiagnostics:
    torn_tail_bytes: int = 0
    skipped_corrupt_bytes: int = 0
    crc_failures: int = 0
    structure_failures: int = 0
    sequence_discontinuities: int = 0

    def status(self, container: ContainerResult, frame_count: int) -> str:
        if container.empty_preallocated:
            return "EMPTY_PREALLOCATED"
        statuses: list[str] = []
        if container.damaged:
            statuses.append("CONTAINER_DAMAGE")
        if self.crc_failures or self.structure_failures or self.skipped_corrupt_bytes:
            statuses.append("RECOVERED_CORRUPTION")
        if self.torn_tail_bytes:
            statuses.append("RECOVERED_TORN_TAIL")
        if self.sequence_discontinuities:
            statuses.append("SEQUENCE_DISCONTINUITY")
        if frame_count == 0:
            statuses.append("NO_VALID_FRAMES")
        return "|".join(statuses) if statuses else "OK"


def bit_names(value: int, table: dict[int, str]) -> str:
    names = [name for bit, name in table.items() if value & bit]
    return "|".join(names) if names else "NONE"


def mapped_name(value: int, table: dict[int, str]) -> str:
    return table.get(value, f"UNKNOWN_{value}")


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def parse_fast(payload: bytes) -> dict[str, Any]:
    (
        state,
        flags,
        health_flags,
        decision_seq,
        low_imu_updated_ms,
        low_ax_mg,
        low_ay_mg,
        low_az_mg,
        gyro_x_dps10,
        gyro_y_dps10,
        gyro_z_dps10,
        roll_deg10,
        pitch_deg10,
        yaw_deg10,
        tilt_deg10,
        high_g_updated_ms,
        high_raw_x,
        high_raw_y,
        high_raw_z,
        high_ax_mg,
        high_ay_mg,
        high_az_mg,
        baro_updated_ms,
        pressure_pa,
        raw_altitude_cm,
        filtered_altitude_cm,
        battery_mv,
    ) = FAST_STRUCT.unpack(payload)

    return {
        "state_id": state,
        "state": mapped_name(state, STATES),
        "flags_raw": flags,
        "flags": bit_names(flags, FAST_FLAG_BITS),
        "health_flags_raw": health_flags,
        "health_flags": bit_names(health_flags, HEALTH_FLAG_BITS),
        "decision_seq": decision_seq,
        "low_imu_updated_ms": low_imu_updated_ms,
        "low_accel_x_g": low_ax_mg / 1000.0,
        "low_accel_y_g": low_ay_mg / 1000.0,
        "low_accel_z_g": low_az_mg / 1000.0,
        "low_gyro_x_dps": gyro_x_dps10 / 10.0,
        "low_gyro_y_dps": gyro_y_dps10 / 10.0,
        "low_gyro_z_dps": gyro_z_dps10 / 10.0,
        "roll_deg": roll_deg10 / 10.0,
        "pitch_deg": pitch_deg10 / 10.0,
        "yaw_deg": yaw_deg10 / 10.0,
        "tilt_deg": tilt_deg10 / 10.0,
        "high_g_updated_ms": high_g_updated_ms,
        "high_raw_x": high_raw_x,
        "high_raw_y": high_raw_y,
        "high_raw_z": high_raw_z,
        "high_accel_x_g": high_ax_mg / 1000.0,
        "high_accel_y_g": high_ay_mg / 1000.0,
        "high_accel_z_g": high_az_mg / 1000.0,
        "baro_updated_ms": baro_updated_ms,
        "pressure_pa": pressure_pa,
        "raw_altitude_m": raw_altitude_cm / 100.0,
        "filtered_altitude_m": filtered_altitude_cm / 100.0,
        "battery_mv": battery_mv,
    }


def parse_slow(payload: bytes) -> dict[str, Any]:
    (
        state,
        gps_flags,
        health_flags,
        mag_updated_ms,
        mag_raw_x,
        mag_raw_y,
        mag_raw_z,
        mag_x_ut10,
        mag_y_ut10,
        mag_z_ut10,
        gps_updated_ms,
        latitude_e7,
        longitude_e7,
        gps_altitude_cm,
        gps_speed_cms,
        gps_course_deg10,
        gps_hdop100,
        gps_satellites,
        gps_chars_processed,
        gps_passed_checksum,
        gps_failed_checksum,
        baro_fault_flags,
        baro_consecutive_read_fail_count,
        baro_consecutive_bad_value_count,
        baro_total_bad_value_count,
    ) = SLOW_STRUCT.unpack(payload)

    return {
        "state_id": state,
        "state": mapped_name(state, STATES),
        "gps_flags_raw": gps_flags,
        "gps_flags": bit_names(gps_flags, GPS_FLAG_BITS),
        "health_flags_raw": health_flags,
        "health_flags": bit_names(health_flags, HEALTH_FLAG_BITS),
        "mag_updated_ms": mag_updated_ms,
        "mag_raw_x": mag_raw_x,
        "mag_raw_y": mag_raw_y,
        "mag_raw_z": mag_raw_z,
        "mag_x_ut": mag_x_ut10 / 10.0,
        "mag_y_ut": mag_y_ut10 / 10.0,
        "mag_z_ut": mag_z_ut10 / 10.0,
        "gps_updated_ms": gps_updated_ms,
        "latitude_deg": latitude_e7 / 10_000_000.0,
        "longitude_deg": longitude_e7 / 10_000_000.0,
        "gps_altitude_m": gps_altitude_cm / 100.0,
        "gps_speed_mps": gps_speed_cms / 100.0,
        "gps_course_deg": gps_course_deg10 / 10.0,
        "gps_hdop": gps_hdop100 / 100.0,
        "gps_satellites": gps_satellites,
        "gps_chars_processed": gps_chars_processed,
        "gps_passed_checksum": gps_passed_checksum,
        "gps_failed_checksum": gps_failed_checksum,
        "baro_fault_flags": baro_fault_flags,
        "baro_faults": bit_names(baro_fault_flags, BARO_FAULT_FLAG_BITS),
        "baro_consecutive_read_fail_count": baro_consecutive_read_fail_count,
        "baro_consecutive_bad_value_count": baro_consecutive_bad_value_count,
        "baro_total_bad_value_count": baro_total_bad_value_count,
    }


def parse_event(payload: bytes) -> dict[str, Any]:
    event_id, previous_state, current_state, reserved, data0, data1 = EVENT_STRUCT.unpack(payload)
    return {
        "event_id": event_id,
        "event": mapped_name(event_id, EVENT_IDS),
        "previous_state_id": previous_state,
        "previous_state": mapped_name(previous_state, STATES),
        "current_state_id": current_state,
        "current_state": mapped_name(current_state, STATES),
        "reserved": reserved,
        "data0": data0,
        "data1": data1,
    }


def parse_decision(payload: bytes) -> dict[str, Any]:
    (
        decision_seq,
        state,
        kind,
        result,
        count0,
        count1,
        reserved,
        reason,
        value0,
        value1,
        value2,
        value3,
    ) = DECISION_STRUCT.unpack(payload)
    return {
        "decision_seq": decision_seq,
        "state_id": state,
        "state": mapped_name(state, STATES),
        "kind_id": kind,
        "kind": mapped_name(kind, DECISION_KINDS),
        "result_id": result,
        "result": mapped_name(result, DECISION_RESULTS),
        "count0": count0,
        "count1": count1,
        "reserved": reserved,
        "reason_raw": reason,
        "reason": bit_names(reason, DECISION_REASON_BITS),
        "value0": value0,
        "value1": value1,
        "value2": value2,
        "value3": value3,
    }


PAYLOAD_PARSERS = {
    1: (FAST_STRUCT, parse_fast),
    2: (SLOW_STRUCT, parse_slow),
    3: (EVENT_STRUCT, parse_event),
    4: (DECISION_STRUCT, parse_decision),
}


def next_frame_magic(data: bytes, offset: int) -> int:
    return data.find(FRAME_MAGIC_BYTES, offset)


def skip_to_next_frame(data: bytes, offset: int, diagnostics: ParseDiagnostics) -> int | None:
    next_offset = next_frame_magic(data, offset + 1)
    if next_offset < 0:
        diagnostics.skipped_corrupt_bytes += len(data) - offset
        return None
    diagnostics.skipped_corrupt_bytes += next_offset - offset
    return next_offset


def parse_frame_stream(data: bytes) -> tuple[list[ParsedFrame], ParseDiagnostics]:
    frames: list[ParsedFrame] = []
    diagnostics = ParseDiagnostics()
    offset = 0
    previous_sequence: int | None = None

    while offset < len(data):
        remaining = len(data) - offset
        if remaining < HEADER_STRUCT.size:
            diagnostics.torn_tail_bytes = remaining
            break

        magic, version, record_type_id, payload_length, sequence, timestamp_ms = HEADER_STRUCT.unpack_from(data, offset)
        if magic != FRAME_MAGIC or version != FRAME_VERSION:
            diagnostics.structure_failures += 1
            next_offset = skip_to_next_frame(data, offset, diagnostics)
            if next_offset is None:
                break
            offset = next_offset
            continue

        frame_length = HEADER_STRUCT.size + payload_length + 2
        parser_entry = PAYLOAD_PARSERS.get(record_type_id)
        known_payload_mismatch = parser_entry is not None and payload_length != parser_entry[0].size
        if frame_length > MAX_FRAME_BYTES or known_payload_mismatch:
            diagnostics.structure_failures += 1
            next_offset = skip_to_next_frame(data, offset, diagnostics)
            if next_offset is None:
                break
            offset = next_offset
            continue

        if frame_length > remaining:
            next_offset = next_frame_magic(data, offset + 2)
            if next_offset < 0:
                diagnostics.torn_tail_bytes = remaining
                break
            diagnostics.structure_failures += 1
            diagnostics.skipped_corrupt_bytes += next_offset - offset
            offset = next_offset
            continue

        frame = data[offset : offset + frame_length]
        stored_crc = struct.unpack_from("<H", frame, frame_length - 2)[0]
        calculated_crc = crc16_ccitt(frame[:-2])
        if stored_crc != calculated_crc:
            diagnostics.crc_failures += 1
            next_offset = skip_to_next_frame(data, offset, diagnostics)
            if next_offset is None:
                break
            offset = next_offset
            continue

        payload = frame[HEADER_STRUCT.size : -2]
        if parser_entry is None:
            parsed_payload = {"payload_hex": payload.hex()}
        else:
            parsed_payload = parser_entry[1](payload)

        if previous_sequence is not None and sequence != ((previous_sequence + 1) & 0xFFFFFFFF):
            diagnostics.sequence_discontinuities += 1
        previous_sequence = sequence

        frames.append(
            ParsedFrame(
                offset=offset,
                sequence=sequence,
                timestamp_ms=timestamp_ms,
                record_type_id=record_type_id,
                record_type=mapped_name(record_type_id, RECORD_TYPES),
                payload_length=payload_length,
                crc=stored_crc,
                payload=parsed_payload,
            )
        )
        offset += frame_length

    return frames, diagnostics


def extract_sd_container(data: bytes) -> ContainerResult | None:
    block_bytes = container_decoder.SD_BLOCK_BYTES
    if len(data) < block_bytes:
        return None

    first = container_decoder.valid_sd_block(data[:block_bytes])
    if first is None:
        return None
    if first[1] != 0 or first[2] != 0:
        raise ValueError("SD journal does not begin at block sequence/stream offset zero")

    session_id = first[0]
    stream = bytearray()
    expected_sequence = 0
    expected_offset = 0
    valid_blocks = 0
    stop_reason = "physical_eof"
    damaged = False

    for base in range(0, len(data) - block_bytes + 1, block_bytes):
        block = data[base : base + block_bytes]
        valid = container_decoder.valid_sd_block(block)
        if valid is None:
            if block == bytes(block_bytes) or block == b"\xFF" * block_bytes:
                stop_reason = "unused_preallocated_tail"
            else:
                stop_reason = f"invalid_block_at_{base}"
                damaged = True
            break

        block_session, block_sequence, stream_offset, payload = valid
        if block_session != session_id:
            stop_reason = f"session_change_at_{base}"
            damaged = True
            break
        if block_sequence != expected_sequence:
            stop_reason = f"block_sequence_mismatch_at_{base}"
            damaged = True
            break
        if stream_offset != expected_offset:
            stop_reason = f"stream_offset_mismatch_at_{base}"
            damaged = True
            break

        stream.extend(payload)
        valid_blocks += 1
        expected_sequence += 1
        expected_offset += len(payload)

    return ContainerResult(
        stream=bytes(stream),
        format_name="sd_block_journal_v1",
        session_id=session_id,
        valid_blocks=valid_blocks,
        stop_reason=stop_reason,
        damaged=damaged,
    )


def unwrap_container(data: bytes) -> ContainerResult:
    sd_result = extract_sd_container(data)
    if sd_result is not None:
        return sd_result

    probe = data[:4096]
    if not data or (probe and (probe == bytes(len(probe)) or probe == b"\xFF" * len(probe))):
        return ContainerResult(
            stream=b"",
            format_name="sd_preallocated_empty",
            stop_reason="no_committed_sd_block",
            empty_preallocated=True,
        )

    flash_stream = container_decoder.extract_flash_journal(data, 4096)
    if flash_stream is not None:
        return ContainerResult(
            stream=flash_stream,
            format_name="qspi_raw_journal_v1",
            stop_reason="journal_scan_complete",
        )

    if data.startswith(FRAME_MAGIC_BYTES):
        return ContainerResult(
            stream=data,
            format_name="plain_nlg_stream_v1",
            stop_reason="physical_eof",
        )

    raise ValueError("unknown log container: no valid SD, QSPI, or plain NLG header")


def parse_status_row(
    input_path: Path,
    container: ContainerResult,
    diagnostics: ParseDiagnostics,
    status: str,
) -> dict[str, Any]:
    return {
        "row_kind": "FILE_STATUS",
        "source_file": input_path.name,
        "source_path": str(input_path),
        "container_format": container.format_name,
        "container_session_id": f"0x{container.session_id:08X}" if container.session_id is not None else "",
        "valid_container_blocks": container.valid_blocks,
        "container_stop_reason": container.stop_reason,
        "logical_stream_bytes": len(container.stream),
        "parse_status": status,
        "torn_tail_bytes": diagnostics.torn_tail_bytes,
        "skipped_corrupt_bytes": diagnostics.skipped_corrupt_bytes,
        "crc_failures": diagnostics.crc_failures,
        "structure_failures": diagnostics.structure_failures,
        "sequence_discontinuities": diagnostics.sequence_discontinuities,
        "record_type": "NO_FRAMES",
    }


def row_for_frame(
    frame: ParsedFrame,
    input_path: Path,
    container: ContainerResult,
    diagnostics: ParseDiagnostics,
    status: str,
) -> dict[str, Any]:
    row = {
        "row_kind": "FRAME",
        "source_file": input_path.name,
        "source_path": str(input_path),
        "container_format": container.format_name,
        "container_session_id": f"0x{container.session_id:08X}" if container.session_id is not None else "",
        "valid_container_blocks": container.valid_blocks,
        "container_stop_reason": container.stop_reason,
        "logical_stream_bytes": len(container.stream),
        "parse_status": status,
        "torn_tail_bytes": diagnostics.torn_tail_bytes,
        "skipped_corrupt_bytes": diagnostics.skipped_corrupt_bytes,
        "crc_failures": diagnostics.crc_failures,
        "structure_failures": diagnostics.structure_failures,
        "sequence_discontinuities": diagnostics.sequence_discontinuities,
        "offset": frame.offset,
        "sequence": frame.sequence,
        "timestamp_ms": frame.timestamp_ms,
        "timestamp_s": frame.timestamp_ms / 1000.0,
        "record_type_id": frame.record_type_id,
        "record_type": frame.record_type,
        "payload_length": frame.payload_length,
        "crc_hex": f"0x{frame.crc:04X}",
    }
    row.update(frame.payload)
    return row


def write_csv(path: Path, rows: list[dict[str, Any]]) -> None:
    fieldnames = BASE_COLUMNS + PAYLOAD_COLUMNS
    seen = set(fieldnames)
    for row in rows:
        for key in row:
            if key not in seen:
                fieldnames.append(key)
                seen.add(key)

    with path.open("w", newline="", encoding="utf-8-sig") as file:
        writer = csv.DictWriter(file, fieldnames=fieldnames, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(rows)


def mounted_log_candidates(file_name: str) -> list[Path]:
    media_root = Path("/run/media")
    if not media_root.exists():
        return []
    candidates: list[Path] = []
    for log_dir in media_root.glob("*/*/NURA_LOG"):
        candidate = log_dir / file_name
        if candidate.is_file():
            candidates.append(candidate.resolve())
    return sorted(set(candidates))


def resolve_input(value: str) -> Path:
    path = Path(value).expanduser()
    if path.exists():
        return path.resolve()

    names = [path.name]
    if path.suffix == "":
        names.append(f"{path.name}.NLG")
    candidates: list[Path] = []
    for name in names:
        candidates.extend(mounted_log_candidates(name))
    candidates = sorted(set(candidates))
    if len(candidates) == 1:
        return candidates[0]
    if len(candidates) > 1:
        matches = ", ".join(str(candidate) for candidate in candidates)
        raise ValueError(f"ambiguous mounted filename {value!r}: {matches}")
    raise FileNotFoundError(value)


def expand_inputs(values: Iterable[str]) -> list[Path]:
    inputs: list[Path] = []
    for value in values:
        path = resolve_input(value)
        if path.is_dir():
            inputs.extend(sorted(item.resolve() for item in path.glob("*.NLG") if item.is_file()))
        else:
            inputs.append(path)

    unique: list[Path] = []
    seen: set[Path] = set()
    for path in inputs:
        if path not in seen:
            unique.append(path)
            seen.add(path)
    if not unique:
        raise ValueError("no .NLG files found")
    return unique


def parse_file(input_path: Path, output_dir: Path) -> tuple[Path, int, str]:
    input_data = input_path.read_bytes()
    container = unwrap_container(input_data)
    frames, diagnostics = parse_frame_stream(container.stream)
    status = diagnostics.status(container, len(frames))
    rows = [row_for_frame(frame, input_path, container, diagnostics, status) for frame in frames]
    if not rows:
        rows.append(parse_status_row(input_path, container, diagnostics, status))

    output_path = output_dir / f"{input_path.stem}.csv"
    write_csv(output_path, rows)
    return output_path, len(frames), status


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Parse NURA .NLG files. CSV files default to this script's directory."
    )
    parser.add_argument(
        "inputs",
        nargs="+",
        help="One or more .NLG filenames, paths, or a NURA_LOG directory.",
    )
    parser.add_argument(
        "-o",
        "--output-dir",
        type=Path,
        default=SCRIPT_DIR,
        help="CSV destination (default: parser script directory).",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    output_dir = args.output_dir.expanduser().resolve()
    output_dir.mkdir(parents=True, exist_ok=True)

    try:
        inputs = expand_inputs(args.inputs)
    except (FileNotFoundError, ValueError) as error:
        print(f"ERROR: {error}", file=sys.stderr)
        return 2

    failures = 0
    for input_path in inputs:
        try:
            output_path, frame_count, status = parse_file(input_path, output_dir)
            print(f"{input_path.name}: {frame_count} frames, {status} -> {output_path}")
        except (OSError, ValueError, struct.error) as error:
            failures += 1
            print(f"ERROR {input_path}: {error}", file=sys.stderr)

    return 1 if failures else 0


if __name__ == "__main__":
    raise SystemExit(main())
