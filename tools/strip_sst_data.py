#!/usr/bin/env python3
from __future__ import annotations

import argparse
import struct
import sys
from dataclasses import dataclass, field
from pathlib import Path

from sstv4 import (
    CHUNK_HEADER_FORMAT,
    CHUNK_TYPE_IMU,
    CHUNK_TYPE_IMU_META,
    CHUNK_TYPE_RATES,
    CHUNK_TYPE_TEMPERATURE,
    CHUNK_TYPE_TRAVEL,
    LOCATION_FORK,
    LOCATION_REAR,
    RECORD_SIZE_IMU,
    RECORD_SIZE_RATES,
    RECORD_SIZE_TEMPERATURE,
    RECORD_SIZE_TRAVEL,
    RATES_RECORD_FORMAT,
    SstChunk,
    SstFile,
    SstParseError,
    chunk_type_summaries,
    imu_meta_locations,
    location_label,
    parse_imu_meta_payload,
    read_sst,
    summary_lines,
    type_label,
)

TEMPERATURE_LOCATION_OFFSET = 8


@dataclass
class StripPlan:
    remove_types: set[int] = field(default_factory=set)
    remove_rate_types: set[int] = field(default_factory=set)
    strip_travel_front: bool = False
    strip_travel_rear: bool = False
    strip_imu_locations: set[int] = field(default_factory=set)
    strip_temperature_locations: set[int] = field(default_factory=set)

    def has_changes(self) -> bool:
        return bool(
            self.remove_types
            or self.remove_rate_types
            or self.strip_travel_front
            or self.strip_travel_rear
            or self.strip_imu_locations
            or self.strip_temperature_locations
        )


def default_output_path(input_path: Path) -> Path:
    suffix = input_path.suffix or ".sst"
    return input_path.with_name(f"{input_path.stem}.stripped{suffix}")


def split_tokens(value: str) -> list[str]:
    return [token.strip() for token in value.replace(",", " ").split() if token.strip()]


def parse_chunk_selection(selection: str, sst: SstFile) -> set[int]:
    summaries = chunk_type_summaries(sst.chunks)
    index_map = {str(i): summary.chunk_type for i, summary in enumerate(summaries, start=1)}
    selected: set[int] = set()
    for token in split_tokens(selection):
        if token not in index_map:
            raise ValueError(f"invalid menu option: {token}")
        selected.add(index_map[token])
    return selected


def print_chunk_menu(sst: SstFile) -> None:
    print("Selectable chunk types:")
    for i, summary in enumerate(chunk_type_summaries(sst.chunks), start=1):
        records = "n/a" if summary.record_count is None else str(summary.record_count)
        print(
            f"  {i}. {type_label(summary.chunk_type)} (0x{summary.chunk_type:02X}) - "
            f"{summary.chunk_count} chunks, {records} records, {summary.payload_bytes} payload bytes"
        )
    print()


def prompt_chunk_selection(sst: SstFile) -> set[int]:
    while True:
        selection = input("Chunk types to strip: ").strip()
        if not selection:
            return set()
        try:
            return parse_chunk_selection(selection, sst)
        except ValueError as exc:
            print(f"  {exc}")


def prompt_side_or_whole(label: str, front_available: bool = True, rear_available: bool = True) -> str | None:
    print(f"\n{label} selected.")
    options = [("whole", "remove the whole chunk type")]
    if front_available:
        options.append(("front", "strip front/fork data"))
    if rear_available:
        options.append(("rear", "strip rear data"))
    if front_available and rear_available:
        options.append(("both", "strip both front/fork and rear data"))
    options.append((None, "cancel this selection"))

    option_map = {}
    for index, (_action, description) in enumerate(options, start=1):
        option_map[str(index)] = _action
        print(f"  {index}. {description}")

    while True:
        choice = input("Choice number: ").strip()
        if choice in option_map:
            return option_map[choice]
        print("  Invalid menu option.")


def prompt_travel_action(front_present: bool, rear_present: bool) -> str | None:
    print("\nTRAVEL telemetry selected.")

    options = [("whole", "remove the whole TRAVEL chunk type")]

    match (front_present, rear_present):
        case (True, True):
            options.append(("front", "strip front/fork data"))
            options.append(("rear", "strip rear data"))
        case (True, False):
            print("  Detected only front/fork travel data.")
        case (False, True):
            print("  Detected only rear travel data.")
        case (False, False):
            print("  Detected no front/fork or rear travel data.")

    options.append((None, "cancel this selection"))

    option_map = {}
    for index, (action, description) in enumerate(options, start=1):
        option_map[str(index)] = action
        print(f"  {index}. {description}")

    while True:
        choice = input("Choice number: ").strip()
        if choice in option_map:
            return option_map[choice]
        print("  Invalid menu option.")


def travel_sides_present(chunks: list[SstChunk]) -> tuple[bool, bool]:
    front_present = False
    rear_present = False
    for chunk in chunks:
        if chunk.chunk_type != CHUNK_TYPE_TRAVEL:
            continue
        if chunk.length % RECORD_SIZE_TRAVEL != 0:
            continue
        for offset in range(0, chunk.length, RECORD_SIZE_TRAVEL):
            if chunk.payload[offset : offset + 2] != b"\x00\x00":
                front_present = True
            if chunk.payload[offset + 2 : offset + 4] != b"\x00\x00":
                rear_present = True
            if front_present and rear_present:
                return True, True
    return front_present, rear_present


def temperature_locations(chunks: list[SstChunk]) -> set[int]:
    locations: set[int] = set()
    for chunk in chunks:
        if chunk.chunk_type != CHUNK_TYPE_TEMPERATURE:
            continue
        if chunk.length % RECORD_SIZE_TEMPERATURE != 0:
            continue
        for offset in range(0, chunk.length, RECORD_SIZE_TEMPERATURE):
            locations.add(chunk.payload[offset + TEMPERATURE_LOCATION_OFFSET])
    return locations


def add_side_selection(target: set[int], action: str) -> None:
    if action in ("front", "both"):
        target.add(LOCATION_FORK)
    if action in ("rear", "both"):
        target.add(LOCATION_REAR)


def build_interactive_plan(sst: SstFile) -> StripPlan:
    print("\n".join(summary_lines(sst)))
    print()
    print_chunk_menu(sst)

    selected_types = prompt_chunk_selection(sst)
    plan = StripPlan()

    imu_locations = set(imu_meta_locations(sst.chunks))
    temp_locations = temperature_locations(sst.chunks)
    travel_front_present, travel_rear_present = travel_sides_present(sst.chunks)

    for chunk_type in sorted(selected_types):
        if chunk_type == CHUNK_TYPE_TRAVEL:
            action = prompt_travel_action(travel_front_present, travel_rear_present)
            if action == "whole":
                plan.remove_types.add(CHUNK_TYPE_TRAVEL)
                plan.remove_rate_types.add(CHUNK_TYPE_TRAVEL)
            elif action == "front":
                plan.strip_travel_front = True
            elif action == "rear":
                plan.strip_travel_rear = True
            continue

        if chunk_type == CHUNK_TYPE_IMU:
            front_available = LOCATION_FORK in imu_locations
            rear_available = LOCATION_REAR in imu_locations
            if not front_available and not rear_available:
                print("\nIMU selected, but IMU_META has no front/fork or rear locations. Removing whole IMU data.")
                action = "whole"
            else:
                action = prompt_side_or_whole(
                    "IMU telemetry", front_available=front_available, rear_available=rear_available
                )
            if action == "whole":
                plan.remove_types.update({CHUNK_TYPE_IMU, CHUNK_TYPE_IMU_META})
                plan.remove_rate_types.add(CHUNK_TYPE_IMU)
            elif action is not None:
                add_side_selection(plan.strip_imu_locations, action)
            continue

        if chunk_type == CHUNK_TYPE_TEMPERATURE:
            front_available = not temp_locations or LOCATION_FORK in temp_locations
            rear_available = not temp_locations or LOCATION_REAR in temp_locations
            action = prompt_side_or_whole(
                "TEMPERATURE telemetry", front_available=front_available, rear_available=rear_available
            )
            if action == "whole":
                plan.remove_types.add(CHUNK_TYPE_TEMPERATURE)
            elif action is not None:
                add_side_selection(plan.strip_temperature_locations, action)
            continue

        plan.remove_types.add(chunk_type)

    remaining_imu_locations = imu_locations - plan.strip_imu_locations
    if plan.strip_imu_locations and not remaining_imu_locations:
        plan.remove_rate_types.add(CHUNK_TYPE_IMU)

    return plan


def plan_descriptions(plan: StripPlan) -> list[str]:
    descriptions = []
    if plan.remove_types:
        names = ", ".join(type_label(chunk_type) for chunk_type in sorted(plan.remove_types))
        descriptions.append(f"Remove chunk types: {names}")
    if plan.remove_rate_types and CHUNK_TYPE_RATES not in plan.remove_types:
        names = ", ".join(type_label(chunk_type) for chunk_type in sorted(plan.remove_rate_types))
        descriptions.append(f"Remove sample-rate entries for: {names}")
    if plan.strip_travel_front:
        descriptions.append("Zero TRAVEL front/fork angle values")
    if plan.strip_travel_rear:
        descriptions.append("Zero TRAVEL rear/shock angle values")
    if plan.strip_imu_locations:
        locations = ", ".join(location_label(location_id) for location_id in sorted(plan.strip_imu_locations))
        descriptions.append(f"Remove IMU records for: {locations}; update IMU_META")
    if plan.strip_temperature_locations:
        locations = ", ".join(
            location_label(location_id) for location_id in sorted(plan.strip_temperature_locations)
        )
        descriptions.append(f"Remove TEMPERATURE records for: {locations}")
    return descriptions


def prompt_yes_no(prompt: str, default: bool = False) -> bool:
    suffix = " [Y/n]: " if default else " [y/N]: "
    while True:
        answer = input(prompt + suffix).strip().lower()
        if not answer:
            return default
        if answer in ("y", "yes"):
            return True
        if answer in ("n", "no"):
            return False
        print("  Please answer yes or no.")


def filter_rates_payload(payload: bytes, remove_rate_types: set[int]) -> bytes | None:
    if len(payload) % RECORD_SIZE_RATES != 0:
        raise ValueError(f"RATES payload length {len(payload)} is not a multiple of {RECORD_SIZE_RATES}")

    output = bytearray()
    for offset in range(0, len(payload), RECORD_SIZE_RATES):
        sample_type, _rate = struct.unpack_from(RATES_RECORD_FORMAT, payload, offset)
        if sample_type not in remove_rate_types:
            output.extend(payload[offset : offset + RECORD_SIZE_RATES])
    return bytes(output) if output else None


def strip_travel_payload(payload: bytes, strip_front: bool, strip_rear: bool) -> bytes:
    if len(payload) % RECORD_SIZE_TRAVEL != 0:
        raise ValueError(f"TRAVEL payload length {len(payload)} is not a multiple of {RECORD_SIZE_TRAVEL}")

    output = bytearray(payload)
    for offset in range(0, len(output), RECORD_SIZE_TRAVEL):
        if strip_front:
            output[offset : offset + 2] = b"\x00\x00"
        if strip_rear:
            output[offset + 2 : offset + 4] = b"\x00\x00"
    return bytes(output)


def filter_imu_meta_payload(payload: bytes, remove_locations: set[int]) -> bytes | None:
    entries = parse_imu_meta_payload(payload)
    kept = [raw for location_id, raw in entries if location_id not in remove_locations]
    if not kept:
        return None
    return bytes([len(kept)]) + b"".join(kept)


def strip_imu_payload(payload: bytes, locations: list[int], remove_locations: set[int]) -> bytes | None:
    if not locations:
        raise ValueError("cannot strip IMU payload without IMU_META location order")

    active_count = len(locations)
    tick_size = active_count * RECORD_SIZE_IMU
    if len(payload) % tick_size != 0:
        raise ValueError(f"IMU payload length {len(payload)} is not a multiple of tick size {tick_size}")

    keep_indices = [index for index, location_id in enumerate(locations) if location_id not in remove_locations]
    if not keep_indices:
        return None

    output = bytearray()
    for tick_offset in range(0, len(payload), tick_size):
        for index in keep_indices:
            record_offset = tick_offset + index * RECORD_SIZE_IMU
            output.extend(payload[record_offset : record_offset + RECORD_SIZE_IMU])
    return bytes(output)


def filter_temperature_payload(payload: bytes, remove_locations: set[int]) -> bytes | None:
    if len(payload) % RECORD_SIZE_TEMPERATURE != 0:
        raise ValueError(
            f"TEMPERATURE payload length {len(payload)} is not a multiple of {RECORD_SIZE_TEMPERATURE}"
        )

    output = bytearray()
    for offset in range(0, len(payload), RECORD_SIZE_TEMPERATURE):
        record = payload[offset : offset + RECORD_SIZE_TEMPERATURE]
        if record[TEMPERATURE_LOCATION_OFFSET] not in remove_locations:
            output.extend(record)
    return bytes(output) if output else None


def transform_chunk(chunk: SstChunk, plan: StripPlan, current_imu_locations: list[int] | None) -> bytes | None:
    if chunk.chunk_type in plan.remove_types:
        return None

    payload = chunk.payload
    if chunk.chunk_type == CHUNK_TYPE_RATES and plan.remove_rate_types:
        return filter_rates_payload(payload, plan.remove_rate_types)
    if chunk.chunk_type == CHUNK_TYPE_TRAVEL and (plan.strip_travel_front or plan.strip_travel_rear):
        return strip_travel_payload(payload, plan.strip_travel_front, plan.strip_travel_rear)
    if chunk.chunk_type == CHUNK_TYPE_IMU_META and plan.strip_imu_locations:
        return filter_imu_meta_payload(payload, plan.strip_imu_locations)
    if chunk.chunk_type == CHUNK_TYPE_IMU and plan.strip_imu_locations:
        return strip_imu_payload(payload, current_imu_locations or [], plan.strip_imu_locations)
    if chunk.chunk_type == CHUNK_TYPE_TEMPERATURE and plan.strip_temperature_locations:
        return filter_temperature_payload(payload, plan.strip_temperature_locations)
    return payload


def write_stripped_sst(sst: SstFile, output_path: Path, plan: StripPlan) -> None:
    current_imu_locations: list[int] | None = None

    with open(output_path, "wb") as output:
        output.write(sst.header.raw)

        for chunk in sst.chunks:
            if chunk.chunk_type == CHUNK_TYPE_IMU_META and plan.strip_imu_locations:
                current_imu_locations = [location_id for location_id, _raw in parse_imu_meta_payload(chunk.payload)]

            payload = transform_chunk(chunk, plan, current_imu_locations)
            if payload is None:
                continue
            if len(payload) > 0xFFFF:
                raise ValueError(f"{type_label(chunk.chunk_type)} transformed payload exceeds 65535 bytes")

            output.write(struct.pack(CHUNK_HEADER_FORMAT, chunk.chunk_type, len(payload)))
            output.write(payload)


def main() -> int:
    parser = argparse.ArgumentParser(description="Interactively strip chunks or front/rear telemetry from SSTv4 files")
    parser.add_argument("sst_file", type=Path, help="Input SST file")
    parser.add_argument(
        "-o",
        "--output",
        type=Path,
        help="Output SST file (default: input name with .stripped before the suffix)",
    )
    parser.add_argument("--force", action="store_true", help="Overwrite the output file without asking")
    parser.add_argument("--dry-run", action="store_true", help="Show the planned changes without writing a file")
    args = parser.parse_args()

    if not args.sst_file.exists():
        print(f"Error: SST file not found: {args.sst_file}", file=sys.stderr)
        return 1

    try:
        sst = read_sst(args.sst_file)
    except SstParseError as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 1

    if sst.header.version != 4:
        print(f"Error: unsupported SST version {sst.header.version}; expected 4", file=sys.stderr)
        return 1

    plan = build_interactive_plan(sst)
    if not plan.has_changes():
        print("No changes selected.")
        return 0

    print("\nPlanned changes:")
    for description in plan_descriptions(plan):
        print(f"  - {description}")

    output_path = args.output or default_output_path(args.sst_file)
    if output_path.resolve() == args.sst_file.resolve():
        print("Error: output path must not be the same as the input file", file=sys.stderr)
        return 1

    if args.dry_run:
        print(f"\nDry run only. Output would be: {output_path}")
        return 0

    if output_path.exists() and not args.force:
        if not prompt_yes_no(f"\nOutput exists: {output_path}\nOverwrite?", default=False):
            print("Aborted.")
            return 1

    if not prompt_yes_no(f"\nWrite stripped SST to {output_path}?", default=False):
        print("Aborted.")
        return 1

    try:
        write_stripped_sst(sst, output_path, plan)
    except (OSError, ValueError) as exc:
        print(f"Error: failed to write stripped SST: {exc}", file=sys.stderr)
        return 1

    print(f"\nWrote: {output_path}")
    try:
        stripped = read_sst(output_path)
    except SstParseError as exc:
        print(f"Warning: wrote file but could not re-read it: {exc}", file=sys.stderr)
        return 1

    print()
    print("\n".join(summary_lines(stripped)))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
