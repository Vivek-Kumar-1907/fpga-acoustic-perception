# FFT-Based Note Detector (Python Golden Model)

A real-time musical note detector written around a **custom recursive radix-2 FFT**. It reads audio from the microphone, finds the dominant pitch, and reports the frequency, the nearest note name, and how many cents sharp or flat it is.

The code is also a **golden model for an FPGA implementation** (Verilog microphone reader + Xilinx FFT IP). Each processing stage maps to one hardware block, and the script exports test vectors for Verilog testbenches.

---

## 1. Requirements and usage

```
pip install numpy sounddevice
python <your_script>.py
```

On start-up the script:

1. Runs `self_test()`, which prints results for synthetic signals and writes three test-vector files.
2. Starts listening to the default microphone and prints one line per processed frame:

```
  440.12 Hz    A4   +0.5 cents  [120 ms, dropped 1]
```

Use `mic_stream(device=...)` to select a different input device (see `sounddevice.query_devices()`).

---

## 2. Parameters

| Name | Value | Meaning |
|---|---|---|
| `fs` | 48000 Hz | Sampling rate |
| `N` | 4096 | FFT length (must be a power of 2) |
| Bin size | `fs/N` = 11.71875 Hz | Frequency spacing between FFT bins |
| Frame length | `N/fs` ≈ 85.3 ms | Audio duration per analysis frame |
| `min_bin` | 4 | Lowest bin searched (skips DC and rumble) |
| `silence_thresh` | 1e-2 | Minimum peak power to count as a note (**tune this**, see §8) |
| `sub_ratio` | 0.1 | Octave-guard strength: -10 dB relative to the main peak |

---

## 3. Signal chain

```
mic (float32, 4096 samples)
   │
   ▼
finite-sample check ──► (reject frame if any NaN/Inf)
   │
   ▼
Hann window (WINDOW)
   │
   ▼
custom FFT  fft()
   │
   ▼
power spectrum  re² + im²   (first N/2 bins only)
   │
   ▼
peak search (bins min_bin .. N/2-2) ──► silence gate
   │
   ▼
octave guard (subharmonic check)
   │
   ▼
parabolic interpolation on log-power
   │
   ▼
frequency ──► MIDI note + cents
```

`process_frame(chunk)` runs the whole chain on one frame and returns `(freq_hz, midi_note, cents)` or `None`.

---

## 4. Stage-by-stage description

### 4.1 `fft(x)`: custom FFT

A recursive **decimation-in-time radix-2** Cooley-Tukey FFT with O(N log N) complexity.

- Splits the input into even-indexed and odd-indexed samples and transforms each half recursively. A single sample is its own transform.
- Combines the halves with a butterfly, where `w = exp(-j·2π/n)` is the twiddle factor:
  ```
  y[i]       = Even[i] + w^i · Odd[i]
  y[i + n/2] = Even[i] - w^i · Odd[i]
  ```
- The **negative exponent** is the forward-transform convention, the same as `numpy.fft.fft` and the Xilinx FFT IP. Real and imaginary outputs can therefore be compared directly with hardware.
- The input length must be a power of 2. The output is unscaled, with no 1/N factor.

### 4.2 `hann(N)` and `WINDOW`: windowing

A **periodic Hann window**, `0.5 - 0.5·cos(2πn/N)`, computed once at start-up.

An FFT assumes the frame repeats forever. A tone that does not fit a whole number of cycles in the frame has a discontinuity at the frame edge, which spreads energy across many bins (*spectral leakage*). The window tapers the frame to zero at both ends and keeps the energy concentrated near the true frequency. This matters for interpolation, which needs a clean three-bin peak shape.

Window cost: the main lobe is 4 bins wide, and the amplitude is scaled by 0.5 on average. A sine of amplitude A peaks at about `1024·A` in the FFT output.

### 4.3 `power_spectrum(y)`

Returns `re² + im²` for every bin. This avoids the square root, which is expensive in software and in hardware. Only bins `0 .. N/2-1` are used, because real input gives a mirror-symmetric spectrum.

### 4.4 `max_freq(y, ...)`: peak detection

**a) Peak search.** Finds the strongest bin `j` in `min_bin .. N/2-2`.
- Bins 0 and 1 are skipped because mic DC offset and low-frequency rumble dominate them.
- The upper limit keeps `j+1` inside the array.

**b) Silence gate.** If the peak power is below `silence_thresh`, the function returns `None`.

**c) Octave guard (subharmonic check).** The loudest bin is often a *harmonic* (2f₀, 4f₀) rather than the fundamental f₀, because many instruments, voices and small speakers or mics have strong second harmonics and weak fundamentals. A pitch tracker that trusts `argmax` then reads one octave too high (for example C4 shows up as C5).

The guard looks in a ±2-bin window around `j/2`:
- If that window contains a **genuine local maximum** whose power is more than `sub_ratio` (10%) of the current peak, then `j` was a harmonic and the search moves down to that bin.
- It repeats, so a dominant 4th harmonic also resolves to the fundamental.
- The loop ends when no qualifying peak is found or the window would fall below `min_bin`.

The local-maximum requirement prevents the window from latching onto the sloping side of the main peak or onto noise. A pure tone has nothing at `j/2`, so its result is unchanged.

**d) Parabolic interpolation.** Bin resolution is 11.7 Hz, but adjacent notes in the low register are only about 5 Hz apart (E2 at 82.4 Hz and F2 at 87.3 Hz), so the raw bin index is not precise enough. A parabola is fitted through the log-power of the peak bin and its two neighbours:

```
prev, cur, nxt = log(power[j-1]), log(power[j]), log(power[j+1])
freq = bin_size·(j - 0.5) + bin_size·(cur - prev) / (2·cur - nxt - prev)
```

This is algebraically the standard formula `j + 0.5·(nxt - prev) / (2·cur - prev - nxt)`. The fractional part lies in ±0.5 bin. Using log-power instead of log-magnitude gives the same answer, because the ratio is scale-invariant, and it avoids a square root. A `1e-30` offset prevents `log(0)`.

**Guards.** The interpolation is only applied when the denominator is positive and `cur` is at least as large as both neighbours (a true local maximum). Otherwise the bin centre `bin_size·j` is returned. The function also returns `None` if `freq` is not finite or not positive. These guards prevent the NaN crash from `int(round(nan))`.

**e) Note mapping.**
```
midi  = 69 + 12·log2(freq / 440)
note  = round(midi)
cents = 100·(midi - note)
```
MIDI 69 is A4 (440 Hz). `cents` is the signed deviation from the nearest equal-tempered note, in the range ±50.

### 4.5 `note_name(midi)`

Converts a MIDI number to a name, e.g. 69 → `A4`, 60 → `C4`, using `NOTE_NAMES[midi % 12]` and octave `midi // 12 - 1`.

### 4.6 `process_frame(chunk)`

1. Returns `None` if any sample is NaN or infinite (glitchy audio device).
2. Multiplies by `WINDOW`.
3. Runs `fft`.
4. Runs `max_freq`.

---

## 5. Microphone streaming: `mic_stream`

A generator that yields `(chunk, dropped)`.

- `sounddevice.InputStream` captures mono float32 audio in blocks of 4096 samples. A **callback** runs on PortAudio's audio thread for each block and copies the data (`indata` is reused by PortAudio) into a **bounded queue** (`maxsize=8`).
- The consumer blocks on `q.get()`, then **drains the queue and keeps only the newest chunk**. `dropped` is the number of stale chunks skipped.
- If the callback finds the queue full, it discards the new block instead of blocking the audio thread.

**Why this matters.** One frame is 85.3 ms of audio. If processing a frame takes longer than that, an unbounded queue would grow without limit and the output would lag further behind real time on every frame. Dropping stale chunks keeps the latency bounded at roughly one chunk plus processing time. A nonzero `dropped` means processing is slower than real time. The detector still works, but it analyses non-contiguous frames, which is acceptable for a tuner.

---

## 6. Fixed-point mirror and test-vector export

These functions mimic the hardware's integer arithmetic.

- `quantize(xf, bits=16)`: scales float [-1, 1) to a signed 16-bit integer (×32767, rounded, clipped). This is the output of the hardware microphone reader.
- `window_fixed(xq, wbits=16)`: multiplies by a Q15 integer window (`round(WINDOW·32767)`), then arithmetic-shifts right by 15. This matches a DSP48 multiply and truncate.
- `export_vectors(frame_float, prefix)`: writes three text files:

| File | Contents |
|---|---|
| `<prefix>_mic_in.txt` | 4096 quantized 16-bit samples, one per line (hardware mic-reader output) |
| `<prefix>_windowed.txt` | 4096 windowed integers (input to the Xilinx FFT) |
| `<prefix>_fft_expected.txt` | 4096 rows of `real imag` (3 decimals): the unscaled forward FFT of the windowed integers, all N bins |

The expected FFT is computed in floating point from integer inputs, so it matches an **unscaled-mode** Xilinx FFT up to the IP's rounding. If the IP is configured as scaled or block floating point, divide by the corresponding scale factor before comparing.

`self_test()` exports the 440 Hz case with prefix `vec_a440`.

---

## 7. Self-test

`self_test()` runs on every start and prints:

| Test | Input | Expected result |
|---|---|---|
| 3-tone mix | on-bin tones at bins 22, 38, 65 (1.0 / 0.4 / 0.2) | peak at bin 38 = 445.31 Hz → A4, about +20.8 cents. Both guard checks must leave bin 38 alone |
| 440 Hz | off-bin sine | about 440 Hz, A4, near 0 cents (small interpolation bias possible) |
| E2 | 82.41 Hz | about 82.4 Hz, E2, near 0 cents |
| Silence | zeros | `None` |
| Timing | one `fft()` call | measured time vs the 85.3 ms frame period |

The 3-tone test uses exact bin centres and the other tests use off-bin tones, so together they cover both the leakage-free and leakage cases.

---

## 8. Tuning and known limitations

- **Silence threshold.** The power for a sine of amplitude A is about `(1024·A)²`, so `1e-2` is roughly amplitude 1e-4 (about -80 dBFS), which is below most room noise. Print `half[j]` in a quiet room and while playing a note, and set `silence_thresh` between the two. A value near 1.0 is a reasonable starting point.
- **`sub_ratio`.** Lower values catch weaker fundamentals but let noise or mains hum near `j/2` (for example 50/60 Hz) cause false octave-down results. Raise it if that happens.
- **Harmonic cases not handled.** The guard tests only divisors of 2. A dominant 3rd harmonic (fundamental at `j/3`) is missed. A signal with a completely absent fundamental still reads one octave high. A harmonic product spectrum is the next step if needed.
- **Low notes.** With 11.7 Hz bins, notes below about E2 (82 Hz) are unreliable. Interpolation bias is a larger fraction of the note spacing there. A longer FFT or lower sampling rate improves low-register accuracy.
- **Interpolation bias.** The log-parabola fit is exact for a Gaussian-shaped peak, and the Hann main lobe is only approximately Gaussian, so a small systematic error remains.
- **Speed.** The pure-Python recursive FFT makes about 49,000 `np.power` calls per frame and is likely slower than the 85.3 ms frame period. Check the timing line in the self-test output. It is acceptable for a golden model, and frames get dropped in the live demo.
- **Single note.** Only the strongest pitch is reported. Chords and polyphony are not supported.

---

## 9. Mapping to the hardware design

| Python | Hardware block |
|---|---|
| `mic_stream` / `quantize` | Microphone reader (PDM + CIC/FIR, or I2S) producing 16-bit samples and a valid strobe |
| `WINDOW` / `window_fixed` | Window ROM (`$readmemh`) + multiplier, then truncate |
| `fft` | Xilinx FFT IP: forward, unscaled, natural order, AXI-Stream with `tlast` on sample N |
| `power_spectrum` | `re² + im²` (DSP48), after truncating the FFT output to a narrower width |
| Peak search + octave guard | Power values in BRAM, a max-tracking pass over bins 2..N/2-2, then read-back around `j/2` |
| Interpolation + note mapping | Fabric (log2 approximation + divider) or a soft core / host script |

Test flow: feed `vec_*_windowed.txt` into the FFT testbench and compare the IP output with `vec_*_fft_expected.txt`.

---

## 10. File outputs

Running the script creates three files in the working directory:

```
vec_a440_mic_in.txt
vec_a440_windowed.txt
vec_a440_fft_expected.txt
```
