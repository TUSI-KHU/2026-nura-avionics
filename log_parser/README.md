# NURA Log Parser

`parse_nlg.py` converts NURA binary flight logs into one Excel-readable CSV per
input file. It decodes the current packed FAST, SLOW, EVENT, and DECISION record
layouts and auto-detects these containers:

- 512-byte preallocated microSD block journal (`NSDB`, version 1)
- raw W25Q128/QSPI journal dump
- plain legacy NLG frame stream (`NL`, version 1)

## Usage

Run it directly from this directory:

```bash
cd log_parser
./parse_nlg.py 08080117.NLG
```

A filename without a path is searched under mounted
`/run/media/*/*/NURA_LOG/` directories. An explicit file or directory is also
accepted:

```bash
./parse_nlg.py /run/media/sb/_______/NURA_LOG/08080117.NLG
./parse_nlg.py /run/media/sb/_______/NURA_LOG
```

By default, output is written beside `parse_nlg.py`, not beside the source log.
For example, `08080117.NLG` becomes `log_parser/08080117.csv`. To select another
destination:

```bash
./parse_nlg.py 08080117.NLG --output-dir /tmp/nura_csv
```

## Output And Recovery

Each CSV contains all record types in frame sequence order. Record-specific
columns remain blank on rows of other types. The common columns include source
path, container/session information, frame sequence, timestamp, payload length,
CRC, and parse diagnostics. CSV files use UTF-8 with BOM for reliable Excel
opening.

The parser validates both storage and application layers:

- SD block header, session, block sequence, stream offset, payload CRC, and
  header CRC
- NLG frame magic, version, exact known payload size, maximum frame size,
  CRC16-CCITT, and frame sequence continuity
- W25Q128 sector/page headers and CRC through the repository flash decoder

Power loss can leave the final committed SD block containing only part of the
last NLG frame. Complete CRC-valid frames are retained and every output row is
marked `RECOVERED_TORN_TAIL`; the number of discarded tail bytes is recorded in
`torn_tail_bytes`. A zero-filled preallocated file with no committed block still
produces one `FILE_STATUS` row marked `EMPTY_PREALLOCATED`.
