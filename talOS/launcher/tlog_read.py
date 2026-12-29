"""Binary .tlog header/record reader and node clock helper for Python tools.

Mirrors talOS/events/log/format.h (versions 7, 8, and compressed version 9).
"""

import struct
import sys
import time
import zlib

# talOS/events/log/format.h (versions 7, 8, and 9). EventKind (events/context.h)
# and SourceKind (events/manifest.h) both number TIMER 1; EventKind SEND is 4.
# Only TIMER and SEND records are read, so a GAP record (10, version 8+) is
# passed over like any other kind.
FILE = struct.Struct("<8sIIQqqII64sQ")
ENTRY = struct.Struct("<HHIIIqq64sQII")
RECORD = struct.Struct("<IHHQqqqQIIII")
BLOCK = struct.Struct("<IBBHIIIIq")
RECORD_MAGIC = 0x54524543
BLOCK_MAGIC = 0x54424C4B
BLOCK_CODEC_RAW = 0
BLOCK_CODEC_COLUMNAR_XOR_RAW = 1
BLOCK_CODEC_COLUMNAR_XOR_DEFLATE = 2
MAX_BLOCK_RECORDS = 65535
MAX_BLOCK_UNCOMPRESSED_BYTES = 16 << 20
RAW_DEFLATE_WBITS = -15
MASK_U64 = (1 << 64) - 1
SIGN_BIT_U64 = 1 << 63
VARINT_MAX_BYTES = 10
VARINT_PAYLOAD_MASK = 0x7F
VARINT_CONTINUE_BIT = 0x80
VARINT_SHIFT_STEP = 7
VARINT_TENTH_BYTE_MAX = 0x01
VERSIONS = (7, 8, 9)  # OLDEST_READABLE_VERSION to FORMAT_VERSION
TIMER, SEND = 1, 4


def node_clock_ns():
    """The clock a node stamps its event log with (talOS/events Poller)."""
    if sys.platform == "win32":
        return time.monotonic_ns()
    clock = time.CLOCK_MONOTONIC_RAW if sys.platform == "darwin" else time.CLOCK_MONOTONIC
    return time.clock_gettime_ns(clock)


def _file_size(stream):
    pos = stream.tell()
    stream.seek(0, 2)
    size = stream.tell()
    stream.seek(pos)
    return size


def _to_i64(value):
    value &= MASK_U64
    return value - (1 << 64) if (value & SIGN_BIT_U64) else value


def _zigzag_decode(value):
    return _to_i64((value >> 1) ^ (-(value & 1) & MASK_U64))


def _read_uvarint(buf, pos):
    value = 0
    shift = 0
    length = len(buf)
    for idx in range(VARINT_MAX_BYTES):
        if pos >= length:
            raise ValueError("truncated varint")
        byte = buf[pos]
        pos += 1
        if idx == VARINT_MAX_BYTES - 1 and byte > VARINT_TENTH_BYTE_MAX:
            raise ValueError("varint overflow")
        value |= (byte & VARINT_PAYLOAD_MASK) << shift
        if (byte & VARINT_CONTINUE_BIT) == 0:
            return value, pos
        shift += VARINT_SHIFT_STEP
    raise ValueError("varint too long")


def _read_svarint(buf, pos):
    raw, pos = _read_uvarint(buf, pos)
    return _zigzag_decode(raw), pos


def _decode_block_headers(codec, record_count, uncompressed_bytes, first_now_ns,
                          body):
    """Decodes (kind, source_id, event_ns, now_ns) tuples from a verified v9 block."""
    if codec == BLOCK_CODEC_RAW:
        if len(body) != uncompressed_bytes:
            raise ValueError("raw block size mismatch")
        records = []
        pos = 0
        for _ in range(record_count):
            if len(body) - pos < RECORD.size:
                raise ValueError("truncated record in raw block")
            magic, kind, source_id, _, event, now, *_, stored = (
                RECORD.unpack_from(body, pos))
            pos += RECORD.size
            if magic != RECORD_MAGIC or len(body) - pos < stored:
                raise ValueError("bad record in raw block")
            records.append((kind, source_id, event, now))
            pos += stored
        if pos != len(body) or not records or records[0][3] != first_now_ns:
            raise ValueError("raw block validation failed")
        return records

    if codec == BLOCK_CODEC_COLUMNAR_XOR_RAW:
        if len(body) != uncompressed_bytes:
            raise ValueError("columnar block size mismatch")
        precond = body
    elif codec == BLOCK_CODEC_COLUMNAR_XOR_DEFLATE:
        try:
            precond = zlib.decompress(body, RAW_DEFLATE_WBITS)
        except zlib.error as exc:
            raise ValueError(f"deflate decompression failed: {exc}") from None
        if len(precond) != uncompressed_bytes:
            raise ValueError("decompressed block size mismatch")
    else:
        raise ValueError(f"unknown block codec {codec}")

    # Columns 1..5 hold kind, source_id, dispatch_index, event_time_ns, and
    # now_ns (relative to event_time_ns), so we stop before columns 6..10 and
    # the XOR payload section.
    pos = 0
    kinds = [0] * record_count
    for i in range(record_count):
        v, pos = _read_uvarint(precond, pos)
        kinds[i] = v
    source_ids = [0] * record_count
    for i in range(record_count):
        v, pos = _read_uvarint(precond, pos)
        source_ids[i] = v
    for _ in range(record_count):
        _, pos = _read_svarint(precond, pos)  # dispatch_index delta
    events = [0] * record_count
    prev_event = 0
    for i in range(record_count):
        delta, pos = _read_svarint(precond, pos)
        prev_event = (prev_event + delta) & MASK_U64
        events[i] = _to_i64(prev_event)
    nows = [0] * record_count
    prev_now_rel = 0
    for i in range(record_count):
        delta, pos = _read_svarint(precond, pos)
        prev_now_rel = (prev_now_rel + delta) & MASK_U64
        nows[i] = _to_i64((events[i] + prev_now_rel) & MASK_U64)
    if not nows or nows[0] != first_now_ns:
        raise ValueError("block first_now_ns mismatch")
    return list(zip(kinds, source_ids, events, nows))


def read_tlog_header(stream, path):
    """Reads and validates a .tlog file header.

    Returns (header_bytes, origin_ns, manifest_count, process_name, schema_bytes).
    """
    file_size = _file_size(stream)
    header = stream.read(FILE.size)
    if len(header) < FILE.size:
        raise ValueError(f"{path}: truncated file header")
    (magic, version, header_bytes, _, origin, _, count, _, process,
     schema_bytes) = FILE.unpack(header)
    if magic != b"TALOSLOG" or version not in VERSIONS:
        raise ValueError(f"{path}: not a version 7, 8, or 9 .tlog")
    if header_bytes < FILE.size or header_bytes > file_size:
        raise ValueError(f"{path}: invalid header_bytes {header_bytes}")
    manifest_end = header_bytes + count * ENTRY.size
    if manifest_end > file_size:
        raise ValueError(f"{path}: truncated manifest")
    if manifest_end + schema_bytes > file_size:
        raise ValueError(f"{path}: truncated schema section")
    try:
        process_name = process.split(b"\0", 1)[0].decode("utf-8")
    except UnicodeDecodeError:
        raise ValueError(f"{path}: invalid UTF-8 process name") from None
    return header_bytes, origin, count, process_name, schema_bytes


def _iter_v9_blocks(stream, path, end, *, allow_truncated):
    while raw := stream.read(BLOCK.size):
        if len(raw) < BLOCK.size:
            if allow_truncated:
                break
            raise ValueError(f"truncated block header: {path}")
        (magic, codec, flags, reserved, record_count, uncompressed_bytes,
         compressed_bytes, expected_crc, first_now_ns) = BLOCK.unpack(raw)
        if (magic != BLOCK_MAGIC or flags != 0 or reserved != 0 or
                record_count == 0 or record_count > MAX_BLOCK_RECORDS or
                uncompressed_bytes == 0 or
                uncompressed_bytes > MAX_BLOCK_UNCOMPRESSED_BYTES or
                compressed_bytes == 0 or
                compressed_bytes > MAX_BLOCK_UNCOMPRESSED_BYTES):
            if allow_truncated:
                break
            raise ValueError(f"bad block header: {path}")
        if stream.tell() + compressed_bytes > end:
            if allow_truncated:
                break
            raise ValueError(f"truncated block body: {path}")
        body = stream.read(compressed_bytes)
        if len(body) < compressed_bytes:
            if allow_truncated:
                break
            raise ValueError(f"truncated block body: {path}")
        header_zero_crc = BLOCK.pack(
            magic, codec, flags, reserved, record_count, uncompressed_bytes,
            compressed_bytes, 0, first_now_ns)
        actual_crc = zlib.crc32(body, zlib.crc32(header_zero_crc)) & 0xFFFFFFFF
        if actual_crc != expected_crc:
            if allow_truncated:
                break
            raise ValueError(f"block checksum mismatch: {path}")
        try:
            records = _decode_block_headers(
                codec, record_count, uncompressed_bytes, first_now_ns, body)
        except ValueError:
            if allow_truncated:
                break
            raise
        yield from records


def iter_tlog_records(stream, path, *, allow_truncated=True):
    """Yields (kind, source_id, event_ns, now_ns) from record headers.

    Supports both v7/v8 raw records (RECORD_MAGIC) and v9 compressed blocks
    (BLOCK_MAGIC). Payloads are skipped without decoding. When
    `allow_truncated` is True, a truncated or damaged tail ends iteration (as a
    SIGKILLed run leaves); when False, a short header or truncated body raises
    ValueError.
    """
    end = _file_size(stream)
    start = stream.tell()
    if start >= end:
        return
    peek = stream.read(4)
    stream.seek(start)
    if len(peek) == 4 and struct.unpack("<I", peek)[0] == BLOCK_MAGIC:
        yield from _iter_v9_blocks(
            stream, path, end, allow_truncated=allow_truncated)
        return

    while raw := stream.read(RECORD.size):
        if len(raw) < RECORD.size:
            if allow_truncated:
                break
            raise ValueError(f"truncated log header: {path}")
        magic, kind, source_id, _, event, now, *_, stored = RECORD.unpack(raw)
        if magic != RECORD_MAGIC:
            if allow_truncated:
                break
            raise ValueError(f"bad record magic: {path}")
        if stream.tell() + stored > end:
            if allow_truncated:
                break
            raise ValueError(f"truncated record payload: {path}")
        yield kind, source_id, event, now
        stream.seek(stored, 1)


def read_tlog(path):
    """A .tlog's origin, manifest and record headers; payloads are skipped.

    A truncated or damaged tail ends the records, as a SIGKILLed run leaves.
    """
    with open(path, "rb") as stream:
        header_bytes, origin, count, process, schema_bytes = read_tlog_header(
            stream, path)
        stream.seek(header_bytes)
        sources = {}
        for _ in range(count):
            raw = stream.read(ENTRY.size)
            if len(raw) < ENTRY.size:
                raise ValueError(f"{path}: truncated manifest")
            source_id, kind, _, _, armed, period, offset, name, *_ = ENTRY.unpack(raw)
            try:
                source_name = name.split(b"\0", 1)[0].decode("utf-8")
            except UnicodeDecodeError:
                raise ValueError(f"{path}: invalid UTF-8 source name") from None
            sources[source_id] = {
                "kind": kind,
                "name": source_name,
                "armed": armed != 0,
                "period_ns": period,
                "offset_ns": offset,
            }
        stream.seek(schema_bytes, 1)
        records = list(iter_tlog_records(stream, path, allow_truncated=True))
    return {"process": process, "origin_ns": origin,
            "sources": sources, "records": records}
