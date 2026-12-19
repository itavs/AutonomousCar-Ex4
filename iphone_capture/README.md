# Passive iPhone USB capture

For the separate Windows adapter capture and comparison against an existing
iPhone session, follow [Stage B.6](../docs/STAGE_B.md#stage-b6-stationary-calibration).

Task 9 diagnostic for the owner's iPhone and vehicle. No vehicle commands,
packet replay or PC connection to the car are needed. Only the official
app operates the vehicle. Close all PC driving and camera programs.

## Windows setup

The prepared environment is separate from the project environment. To
recreate it with Python 3.12 and an existing TShark installation, run
these commands from the repository root.

```powershell
& .\.venv\Scripts\python.exe -m venv .local/iphone
& .\.local\iphone\Scripts\python.exe -m pip install -r iphone_capture/requirements.txt
& .\.local\iphone\Scripts\python.exe -m pip check
```

Connect one unlocked iPhone by USB data cable. If requested, trust the
PC in Apple Devices and confirm on the phone. The script checks an existing
USB pairing without starting a new one. No capture starts with this command.

```powershell
& .\.local\iphone\Scripts\python.exe -m iphone_capture --check
```

## Supervised stationary session

1. Keep the official WL Tech FPV Car app fully closed. Secure all four wheels
   clear of the ground, with an observer and independent power cutoff.
   Keep hands, cables and clothing away. Power up and join the vehicle Wi-Fi
   on the iPhone only. Keep USB connected and the phone unlocked.
2. Start the following command **before** opening the app. Wait for
   **READY**. The 45-second timer starts there.

   ```powershell
   & .\.local\iphone\Scripts\python.exe -m iphone_capture
   ```

3. Open the app immediately. Leave controls untouched for about five seconds.
   Wait for **First vehicle packet saved**. If it never appears, do not
   operate controls. Only if steering is independent of throttle, briefly
   apply a small left input, release to center and wait three seconds.
   Only after a clear and correct response try a small right input and
   release. Never touch throttle. Cut power immediately for wheel spin,
   unclear response, failure to center, instability or any unexpected motion.
4. Keep a short note of the action times. Leave several seconds of neutral
   traffic, close the app and switch off the vehicle. Leave USB connected
   until the report appears. Ctrl+C or a disconnected stream can leave
   an incomplete `partial.pcapng`. No existing capture is overwritten.
5. To analyze the newest completed file again, run the following command.
   Optionally append a specific relative PCAPNG path under `runs/`.

   ```powershell
   & .\.local\iphone\Scripts\python.exe -m iphone_capture.analyze
   ```

## Reading the results

Each session uses its own ignored `runs/iphone/` subdirectory. Keep it
private. The iOS [pcapd service](https://github.com/doronz88/pymobiledevice3/blob/master/pymobiledevice3/services/pcapd.py)
mirrors device traffic, not exclusively the foreground app. Only IPv4
packets to or from `172.16.11.1` are written. MAC addresses and process
metadata are omitted. **The capture can contain video and session data.**
Do not share the capture or reports. A host clock fallback count above zero
means interval estimates may be unreliable.

- Open `car.pcapng` in Wireshark with `ip.addr == 172.16.11.1`.
  [TShark](https://www.wireshark.org/docs/man-pages/tshark.html) runs
  offline with name resolution disabled. There is no port filter.
- `car.timeline.csv` records relative time from the first matching frame,
  direction, ports, protocol, IP length, TCP flags and candidate fields.
  Inspect the opening packets, especially any before the first candidate.
  A preceding exchange alone does not prove a required handshake.
- `car.summary.json` groups both directions by flow. Compare port, initial
  centering, steering byte 9, throttle byte 10, XOR of bytes 9–11 against
  byte 14, and cadence against the [project encoder](../vehicle_control/protocol.py).
  Byte indices start at zero. All frame lengths are inventoried before
  comparison. Only 16-byte UDP payloads or individual TCP segments get
  hypothetical field interpretations. Check fixed offsets and checksum
  before interpreting those fields. Unknown, encrypted, split or bundled
  formats need separate review. Counts for each flow distinguish all
  packets, fixed-layout candidates and exact current steering-only matches.
  Compare the timing groups separately. Frequency is intervals divided by
  elapsed time. Duplicate observations, retransmissions and startup pauses
  can bias it. A match does not confirm physical execution.
- `packet_profile` and per-flow `profile_matches` compare all 16 bytes
  against both profiles at the observed steering value and neutral throttle.
  Legacy `match`, fixed-layout and variant counts remain relative to
  naomital. The offline encoder comparison does not change any live limit.
- The separate `variants` table includes neutral-throttle candidates with
  exactly one changed fixed byte. Every other byte must match the offline
  encoder at the observed steering value, including the checksum. Segments
  group values above or below center without assuming physical direction.
  A candidate does not count as an exact match or establish the byte's role.

Offline test with synthetic traffic and real TShark, no phone needed.

```powershell
& .\.local\iphone\Scripts\python.exe -m unittest iphone_capture.test_capture
```
