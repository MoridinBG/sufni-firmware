from __future__ import annotations

import os
import struct
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

SST_MAGIC = b"SST"
SST_VERSION = 4

HEADER_FORMAT = "<3sB4xq"
HEADER_SIZE = struct.calcsize(HEADER_FORMAT)
CHUNK_HEADER_FORMAT = "<BH"
CHUNK_HEADER_SIZE = struct.calcsize(CHUNK_HEADER_FORMAT)

CHUNK_TYPE_RATES = 0x00
CHUNK_TYPE_TRAVEL = 0x01
CHUNK_TYPE_MARKER = 0x02
CHUNK_TYPE_IMU = 0x03
CHUNK_TYPE_IMU_META = 0x04
CHUNK_TYPE_GPS = 0x05
CHUNK_TYPE_TEMPERATURE = 0x06

CHUNK_TYPES = {
    CHUNK_TYPE_RATES: "RATES",
    CHUNK_TYPE_TRAVEL: "TRAVEL",
    CHUNK_TYPE_MARKER: "MARKER",
    CHUNK_TYPE_IMU: "IMU",
    CHUNK_TYPE_IMU_META: "IMU_META",
    CHUNK_TYPE_GPS: "GPS",
    CHUNK_TYPE_TEMPERATURE: "TEMPERATURE",
}

RECORD_SIZE_RATES = 3
RECORD_SIZE_TRAVEL = 4
RECORD_SIZE_MARKER = 0
RECORD_SIZE_IMU = 12
RECORD_SIZE_IMU_META = 9
RECORD_SIZE_GPS = 46
RECORD_SIZE_TEMPERATURE = 13

RECORD_SIZES = {
    CHUNK_TYPE_RATES: RECORD_SIZE_RATES,
    CHUNK_TYPE_TRAVEL: RECORD_SIZE_TRAVEL,
    CHUNK_TYPE_MARKER: RECORD_SIZE_MARKER,
    CHUNK_TYPE_IMU: RECORD_SIZE_IMU,
    CHUNK_TYPE_IMU_META: RECORD_SIZE_IMU_META,
    CHUNK_TYPE_GPS: RECORD_SIZE_GPS,
    CHUNK_TYPE_TEMPERATURE: RECORD_SIZE_TEMPERATURE,
}

RATES_RECORD_FORMAT = "<BH"
IMU_META_RECORD_FORMAT = "<Bff"
TRAVEL_RECORD_FORMAT = "<HH"
TEMPERATURE_RECORD_FORMAT = "<qBf"

LOCATION_FRAME = 0
LOCATION_FORK = 1
LOCATION_REAR = 2

LOCATION_LABELS = {
    LOCATION_FRAME: "frame",
    LOCATION_FORK: "front/fork",
    LOCATION_REAR: "rear",
}


@dataclass(frozen=True)
class SstHeader:
    raw: bytes
    magic: bytes
    version: int
    timestamp: int


@dataclass(frozen=True)
class SstChunk:
    index: int
    offset: int
    body_offset: int
    chunk_type: int
    length: int
    payload: bytes


@dataclass(frozen=True)
class SstFile:
    path: Path
    file_size: int
    header: SstHeader
    chunks: list[SstChunk]
    warnings: list[str]
    stopped_reason: str
    final_offset: int


@dataclass(frozen=True)
class ChunkTypeSummary:
    chunk_type: int
    chunk_count: int
    record_count: int | None
    payload_bytes: int


class SstParseError(ValueError):
    pass


def type_label(chunk_type: int) -> str:
    return CHUNK_TYPES.get(chunk_type, f"UNKNOWN(0x{chunk_type:02X})")


def location_label(location_id: int) -> str:
    return LOCATION_LABELS.get(location_id, f"unknown({location_id})")


def hexdump(data: bytes, prefix: str = "    ", width: int = 16) -> str:
    lines = []
    for i in range(0, len(data), width):
        row = data[i : i + width]
        hex_part = " ".join(f"{b:02x}" for b in row)
        ascii_part = "".join(chr(b) if 32 <= b < 127 else "." for b in row)
        lines.append(f"{prefix}{i:04x}  {hex_part:<{width * 3}}  {ascii_part}")
    return "\n".join(lines)


def read_sst(path: Path | str) -> SstFile:
    sst_path = Path(path)
    file_size = os.path.getsize(sst_path)
    chunks: list[SstChunk] = []
    warnings: list[str] = []
    stopped_reason = "clean EOF"
    final_offset = 0

    with open(sst_path, "rb") as f:
        header_data = f.read(HEADER_SIZE)
        if len(header_data) != HEADER_SIZE:
            raise SstParseError(f"read {len(header_data)} of {HEADER_SIZE} header bytes")

        magic, version, timestamp = struct.unpack(HEADER_FORMAT, header_data)
        if magic != SST_MAGIC:
            raise SstParseError(f"invalid magic: {magic!r} (expected {SST_MAGIC!r})")

        header = SstHeader(header_data, magic, version, timestamp)
        if version != SST_VERSION:
            warnings.append(f"Unsupported SST version {version}; expected {SST_VERSION}")

        while True:
            chunk_offset = f.tell()
            chunk_header_data = f.read(CHUNK_HEADER_SIZE)
            if not chunk_header_data:
                stopped_reason = "clean EOF"
                final_offset = f.tell()
                break

            if len(chunk_header_data) < CHUNK_HEADER_SIZE:
                stopped_reason = "incomplete chunk header"
                final_offset = f.tell()
                warnings.append(
                    f"Malformed: incomplete chunk header at 0x{chunk_offset:X}; "
                    f"read {len(chunk_header_data)} of {CHUNK_HEADER_SIZE} bytes"
                )
                break

            chunk_type, chunk_len = struct.unpack(CHUNK_HEADER_FORMAT, chunk_header_data)
            body_offset = f.tell()
            payload = f.read(chunk_len)
            if len(payload) != chunk_len:
                stopped_reason = "incomplete chunk body"
                final_offset = f.tell()
                warnings.append(
                    f"Malformed: incomplete {type_label(chunk_type)} body at 0x{chunk_offset:X}; "
                    f"declared {chunk_len} bytes, read {len(payload)}"
                )
                break

            chunk = SstChunk(
                len(chunks),
                chunk_offset,
                body_offset,
                chunk_type,
                chunk_len,
                payload,
            )
            chunks.append(chunk)
            warnings.extend(validate_chunk(chunk))
            final_offset = f.tell()

    warnings.extend(validate_sst_chunks(chunks))
    return SstFile(sst_path, file_size, header, chunks, warnings, stopped_reason, final_offset)


def validate_chunk(chunk: SstChunk) -> list[str]:
    chunk_type = chunk.chunk_type
    chunk_len = chunk.length
    warnings: list[str] = []
    record_size = RECORD_SIZES.get(chunk_type)

    if record_size is None:
        warnings.append(
            f"#{chunk.index} @ 0x{chunk.offset:X}: unknown chunk type 0x{chunk_type:02X}, length {chunk_len}"
        )
        return warnings

    if chunk_type == CHUNK_TYPE_MARKER:
        if chunk_len != 0:
            warnings.append(
                f"#{chunk.index} @ 0x{chunk.offset:X}: {type_label(chunk_type)} expected "
                f"zero-length body, got {chunk_len}"
            )
        return warnings

    if chunk_type == CHUNK_TYPE_IMU_META:
        if chunk_len < 1:
            warnings.append(f"#{chunk.index} @ 0x{chunk.offset:X}: IMU_META missing count byte")
            return warnings
        count = chunk.payload[0]
        expected = 1 + count * RECORD_SIZE_IMU_META
        if chunk_len != expected:
            warnings.append(
                f"#{chunk.index} @ 0x{chunk.offset:X}: IMU_META count {count} expects "
                f"{expected} bytes, got {chunk_len}"
            )
        return warnings

    if chunk_len == 0:
        warnings.append(f"#{chunk.index} @ 0x{chunk.offset:X}: {type_label(chunk_type)} empty chunk (no records)")
    elif chunk_len % record_size != 0:
        warnings.append(
            f"#{chunk.index} @ 0x{chunk.offset:X}: {type_label(chunk_type)} length {chunk_len} "
            f"not a multiple of record size {record_size} (remainder {chunk_len % record_size})"
        )
    return warnings


def record_count_for_chunk(chunk: SstChunk) -> int | None:
    record_size = RECORD_SIZES.get(chunk.chunk_type)
    if record_size is None:
        return None
    if chunk.chunk_type == CHUNK_TYPE_MARKER:
        return 1
    if chunk.chunk_type == CHUNK_TYPE_IMU_META:
        return chunk.payload[0] if chunk.payload else 0
    if chunk.length == 0:
        return 0
    return chunk.length // record_size


def validate_sst_chunks(chunks: list[SstChunk]) -> list[str]:
    warnings: list[str] = []
    imu_locations: list[int] = []
    saw_imu = False

    for chunk in chunks:
        if chunk.chunk_type == CHUNK_TYPE_IMU_META:
            if saw_imu:
                warnings.append(
                    f"#{chunk.index} @ 0x{chunk.offset:X}: IMU_META appears after IMU data; "
                    "metadata should precede all IMU chunks"
                )
            try:
                imu_locations = [location_id for location_id, _raw in parse_imu_meta_payload(chunk.payload)]
            except ValueError:
                imu_locations = []
            continue

        if chunk.chunk_type != CHUNK_TYPE_IMU:
            continue

        saw_imu = True
        if not imu_locations:
            warnings.append(
                f"#{chunk.index} @ 0x{chunk.offset:X}: IMU chunk has no valid preceding IMU_META; "
                "cannot validate active IMU tick alignment"
            )
            continue

        tick_size = len(imu_locations) * RECORD_SIZE_IMU
        if chunk.length % tick_size != 0:
            warnings.append(
                f"#{chunk.index} @ 0x{chunk.offset:X}: IMU length {chunk.length} not a multiple "
                f"of active IMU tick size {tick_size} ({len(imu_locations)} sensors * "
                f"{RECORD_SIZE_IMU} bytes, remainder {chunk.length % tick_size})"
            )

    return warnings


def chunk_type_summaries(chunks: list[SstChunk]) -> list[ChunkTypeSummary]:
    chunk_counts: dict[int, int] = {}
    record_counts: dict[int, int | None] = {}
    payload_bytes: dict[int, int] = {}

    for chunk in chunks:
        chunk_type = chunk.chunk_type
        chunk_counts[chunk_type] = chunk_counts.get(chunk_type, 0) + 1
        payload_bytes[chunk_type] = payload_bytes.get(chunk_type, 0) + chunk.length

        count = record_count_for_chunk(chunk)
        if count is None:
            record_counts[chunk_type] = None
        elif chunk_type not in record_counts:
            record_counts[chunk_type] = count
        elif record_counts[chunk_type] is not None:
            record_counts[chunk_type] = record_counts.get(chunk_type, 0) + count

    return [
        ChunkTypeSummary(
            chunk_type=chunk_type,
            chunk_count=chunk_counts[chunk_type],
            record_count=record_counts.get(chunk_type),
            payload_bytes=payload_bytes[chunk_type],
        )
        for chunk_type in sorted(chunk_counts)
    ]


def parse_sample_rates(chunks: list[SstChunk]) -> dict[int, int]:
    sample_rates: dict[int, int] = {}
    for chunk in chunks:
        if chunk.chunk_type != CHUNK_TYPE_RATES:
            continue
        entry_count = chunk.length // RECORD_SIZE_RATES
        for i in range(entry_count):
            sample_type, sample_rate = struct.unpack_from(RATES_RECORD_FORMAT, chunk.payload, i * RECORD_SIZE_RATES)
            sample_rates[sample_type] = sample_rate
    return sample_rates


def parse_imu_meta_payload(payload: bytes) -> list[tuple[int, bytes]]:
    if len(payload) < 1:
        raise ValueError("IMU_META payload missing count byte")
    count = payload[0]
    expected = 1 + count * RECORD_SIZE_IMU_META
    if len(payload) != expected:
        raise ValueError(f"IMU_META count {count} expects {expected} bytes, got {len(payload)}")

    entries = []
    for i in range(count):
        offset = 1 + i * RECORD_SIZE_IMU_META
        raw = payload[offset : offset + RECORD_SIZE_IMU_META]
        entries.append((raw[0], raw))
    return entries


def imu_meta_locations(chunks: list[SstChunk]) -> list[int]:
    locations: list[int] = []
    for chunk in chunks:
        if chunk.chunk_type != CHUNK_TYPE_IMU_META:
            continue
        try:
            locations = [location_id for location_id, _raw in parse_imu_meta_payload(chunk.payload)]
        except ValueError:
            continue
    return locations


def compute_session_duration_ms(sst: SstFile) -> int | None:
    sample_rates = parse_sample_rates(sst.chunks)
    summaries = {summary.chunk_type: summary for summary in chunk_type_summaries(sst.chunks)}

    travel_rate = sample_rates.get(CHUNK_TYPE_TRAVEL, 0)
    travel_summary = summaries.get(CHUNK_TYPE_TRAVEL)
    if travel_rate > 0 and travel_summary and travel_summary.record_count is not None:
        return int(travel_summary.record_count * 1000 / travel_rate)

    imu_rate = sample_rates.get(CHUNK_TYPE_IMU, 0)
    imu_summary = summaries.get(CHUNK_TYPE_IMU)
    imu_locations = imu_meta_locations(sst.chunks)
    if (
        imu_rate > 0
        and imu_summary
        and imu_summary.record_count is not None
        and len(imu_locations) > 0
    ):
        tick_count = imu_summary.record_count // len(imu_locations)
        return int(tick_count * 1000 / imu_rate)

    return None


def format_timestamp_local(timestamp: int) -> str:
    try:
        dt = datetime.fromtimestamp(timestamp).astimezone()
    except (OSError, OverflowError, ValueError):
        return "invalid local time"
    timezone_name = dt.tzname() or dt.strftime("%z")
    return f"{dt:%Y-%m-%d %H:%M:%S} {timezone_name}".strip()


def format_duration_ms(duration_ms: int | None) -> str:
    if duration_ms is None:
        return "unknown"
    seconds_total, millis = divmod(duration_ms, 1000)
    minutes_total, seconds = divmod(seconds_total, 60)
    hours, minutes = divmod(minutes_total, 60)
    if hours:
        return f"{hours:d}:{minutes:02d}:{seconds:02d}.{millis:03d}"
    return f"{minutes:d}:{seconds:02d}.{millis:03d}"


def summary_lines(sst: SstFile) -> list[str]:
    lines = [
        f"File: {sst.path}",
        f"Size: {sst.file_size} bytes",
        "",
        f"SST Version: {sst.header.version}",
        f"Timestamp: {sst.header.timestamp} [{format_timestamp_local(sst.header.timestamp)}]",
        f"Session length: {format_duration_ms(compute_session_duration_ms(sst))}",
        "",
        f"Parsed {len(sst.chunks)} chunks ({sst.stopped_reason})",
        "Chunks found:",
    ]

    for summary in chunk_type_summaries(sst.chunks):
        records = "n/a" if summary.record_count is None else str(summary.record_count)
        lines.append(
            f"  {type_label(summary.chunk_type)} (0x{summary.chunk_type:02X}): "
            f"{summary.chunk_count} chunks, {records} records, {summary.payload_bytes} payload bytes"
        )

    sample_rates = parse_sample_rates(sst.chunks)
    if sample_rates:
        lines.append("")
        lines.append("Sample rates:")
        for sample_type, rate in sorted(sample_rates.items()):
            lines.append(f"  {type_label(sample_type)}: {rate} Hz")

    if sst.warnings:
        lines.append("")
        lines.append(f"Warnings ({len(sst.warnings)}):")
        for warning in sst.warnings:
            lines.append(f"  {warning}")

    trailing = sst.file_size - sst.final_offset
    lines.append("")
    lines.append(f"Stopped at offset {sst.final_offset} (0x{sst.final_offset:X}), {trailing} byte(s) unread")
    return lines
