# Acoustic Localization Using GCC-PHAT
## Mathematical notes, algorithm, implementation, and experimental limitations

## 1. Project objective

This project is a **two-channel acoustic time-difference-of-arrival (TDOA) prototype**. It compares two recordings of the same impulsive sound (claps in the current experiment) to estimate the relative arrival-time difference. Under a suitable microphone geometry and a far-field sound-source assumption, that delay can be converted into an approximate direction-of-arrival (DoA) angle.

The Python implementation is an offline experiment. It currently uses recordings made by **two separate phones**. It demonstrates the processing pipeline, but it does **not** establish a calibrated or validated direction measurement. For a reliable localization result, both microphones should be sampled synchronously using a common clock, ideally by the intended two-microphone hardware setup.

### Pipeline at a glance

1. Load both WAV files and convert stereo signals to mono if needed.
2. Check that both files have the same sample rate.
3. Estimate a coarse offset between recording timelines using short-time RMS envelopes.
4. Align the approximate overlapping portions of the recordings.
5. Detect clap events from a smoothed amplitude envelope.
6. For each event, estimate a fine inter-channel lag with GCC-PHAT.
7. Convert lag in samples to delay in seconds.
8. Convert the delay to an approximate angle using the microphone spacing and speed of sound.
9. Print per-clap estimates and save diagnostic plots.

---

## 2. Signal model and TDOA

Let the two microphone signals be \(x_1(t)\) and \(x_2(t)\). In an ideal single-source, direct-path model, they contain versions of the same source waveform with different propagation delays:

\[
x_1(t) = a_1 s(t - t_1) + n_1(t), \qquad
x_2(t) = a_2 s(t - t_2) + n_2(t)
\]

where:

- \(s(t)\) is the emitted sound,
- \(t_1\) and \(t_2\) are the acoustic arrival times,
- \(a_1\) and \(a_2\) represent channel gains,
- \(n_1(t)\) and \(n_2(t)\) represent noise and other disturbances.

The **time difference of arrival** is

\[
\tau = t_2 - t_1.
\]

A positive or negative sign indicates which channel is later, but the exact sign interpretation depends on the cross-correlation convention and channel order. In this code the cross-spectrum is formed as `B * conj(A)`, where `A` is the first argument (phone 1) and `B` is the second argument (phone 2). Always verify the sign convention with a known, simulated delay before interpreting a real-world angle.

The signals are sampled at \(f_s\) samples per second. If the estimated discrete lag is \(k\) samples, its time equivalent is

\[
\widehat{\tau} = \frac{k}{f_s}.
\]

The time between adjacent samples is \(T_s=1/f_s\). At 48 kHz,

\[
T_s = \frac{1}{48000} \approx 20.83\ \mu\text{s}.
\]

Consequently, the integer-lag implementation has a one-sample resolution of approximately 20.83 microseconds at 48 kHz. This is the grid resolution, not a guarantee of accuracy; noise, reverberation, clocks, and the peak shape can cause much larger errors.

---

## 3. Coarse alignment using short-time RMS envelopes

### Why this stage exists

The phone recordings may have started at different times. Before comparing local clap waveforms, the code estimates a rough offset between the two files. It does this using signal-energy envelopes rather than the raw audio samples, because the envelope can reveal when loud events occur even if the waveforms are not sample-aligned.

### RMS envelope

For a frame of \(N\) samples, the root-mean-square amplitude is

\[
E[m] = \sqrt{\frac{1}{N}\sum_{n=0}^{N-1}x^2[mN+n]}.
\]

The code uses a frame hop of 5 ms:

```python
hop = int(0.005 * fs)
```

It computes the RMS envelope for each recording, standardizes each envelope by subtracting its mean and dividing by its standard deviation, and then calculates their full cross-correlation. The lag with the largest correlation is taken as the coarse offset.

In general, cross-correlation compares one sequence with shifted versions of another. For sequences \(u[m]\) and \(v[m]\), one common definition is

\[
R_{uv}[\ell] = \sum_m u[m]v[m-\ell].
\]

The exact sign of \(\ell\) depends on the software convention and order of the inputs. The code converts the selected envelope lag to samples by multiplying it by the 5 ms hop, then slices the files to retain their estimated overlap.

### Important qualification

This is only a **coarse timeline alignment**. It cannot synchronize independent hardware clocks, undo phone-specific latency, or guarantee sample-level alignment. The strongest envelope event may also be different between the two files. Therefore, this step should not be interpreted as a calibration procedure.

---

## 4. Clap-event detection

After coarse alignment, the code divides the overlapping signals into 5 ms frames. For each frame it calculates the largest absolute sample in each channel, then takes the larger of the two values:

\[
P[m] = \max\left(
\max_{n\in m}|x_1[n]|,\,
\max_{n\in m}|x_2[n]|
\right).
\]

This peak envelope is smoothed with a three-frame moving average to reduce repeated detections around a single clap. The script then calls `scipy.signal.find_peaks` with:

- a minimum peak height equal to 20% of the maximum envelope value,
- a minimum separation of 0.8 seconds between peaks,
- a prominence requirement equal to 10% of the maximum envelope value.

These are **heuristic thresholds**, chosen for the current recordings rather than learned or universally valid values. If claps are missed or a single clap is detected multiple times, these thresholds and the minimum separation may need adjustment.

For each detected event, the script takes a local window extending 25 ms before and 25 ms after the detected center, subject to the available recording boundaries. GCC-PHAT is applied to this local segment instead of the entire recording so that unrelated sounds elsewhere have less influence on the delay estimate.

---

## 5. GCC-PHAT: mathematical method

### 5.1 Ordinary cross-correlation

The basic idea is to find the relative shift that makes two recordings most similar. For discrete signals, a cross-correlation sequence can be written, under one common convention, as

\[
R_{xy}[k] = \sum_n x[n]y[n+k].
\]

The delay estimate is associated with a peak of the correlation function. In reverberant or noisy recordings, ordinary correlation can be affected by channel amplitude and frequency-response differences.

### 5.2 Cross-spectrum

The implementation transforms each event window into the frequency domain using the real FFT:

\[
X(f)=\mathcal{F}\{x[n]\}, \qquad
Y(f)=\mathcal{F}\{y[n]\}.
\]

It then forms the cross-spectrum

\[
G_{xy}(f)=Y(f)X^*(f),
\]

where \(X^*(f)\) is the complex conjugate of \(X(f)\). The phase of the cross-spectrum contains information about the relative delay.

### 5.3 Phase transform weighting

GCC-PHAT normalizes the cross-spectrum by its magnitude:

\[
\Psi_{\mathrm{PHAT}}(f)=
\frac{G_{xy}(f)}{|G_{xy}(f)|+\epsilon},
\]

where \(\epsilon\) is a small positive constant that prevents division by zero. The code uses `1e-12` for this safeguard.

The generalized cross-correlation function is then obtained by the inverse Fourier transform:

\[
R_{\mathrm{PHAT}}[k] =
\mathcal{F}^{-1}\left\{
\frac{Y(f)X^*(f)}
{|Y(f)X^*(f)|+\epsilon}
\right\}.
\]

The estimated lag is the lag at which the absolute value of this function is largest within the physically allowed lag range:

\[
\widehat{k} =
\underset{k\in\mathcal{K}}{\operatorname{arg\,max}}
\left|R_{\mathrm{PHAT}}[k]\right|.
\]

Using the absolute peak permits detection when the correlation peak is negative due to polarity inversion, but it can also select a misleading peak. Peak quality and physical plausibility must still be checked.

### 5.4 FFT implementation details

The script chooses an FFT length that is a power of two and large enough for the two input segments. It computes the cross-spectrum, applies PHAT normalization, calculates the inverse real FFT, and rearranges the circular output so the lag array runs from negative to positive values. It then discards lags outside the configured maximum.

The implementation returns an **integer-sample lag**. It does not currently fit a parabola around the correlation peak or use another interpolation method for sub-sample delay estimation.

### Why PHAT can help—and where it can fail

PHAT deemphasizes spectral magnitude and emphasizes phase consistency across frequencies. This can make the delay peak sharper in some acoustic conditions. It is not universally robust: strong reverberation, low signal-to-noise ratio, multiple simultaneous sources, dissimilar phone processing, and weak or clipped events can still create incorrect or ambiguous peaks.

---

## 6. Restricting the search using microphone geometry

For two microphones separated by distance \(d\), the maximum possible direct-path arrival-time difference for a plane wave is

\[
|\tau|_{\max} \leq \frac{d}{c},
\]

where \(c\) is the speed of sound. The corresponding sample bound is

\[
|k|_{\max} \leq \frac{d f_s}{c}.
\]

The script uses \(c=343\ \text{m/s}\), an approximate speed of sound in air near room temperature, and calculates an integer search limit using the ceiling of \(d f_s/c\). The ceiling retains the nearest integer sample at the edge of the physically possible range; it can admit a discrete lag that is slightly outside the exact continuous-time bound, so the geometric angle check later rejects impossible ratios.

With the script's current values \(d=0.055\ \text{m}\) and \(f_s=48000\ \text{Hz}\),

\[
|\tau|_{\max}\approx \frac{0.055}{343}
\approx 160.3\ \mu\text{s},
\]

\[
|k|_{\max}\approx \frac{0.055\times48000}{343}
\approx 7.7\ \text{samples}.
\]

Thus the integer search covers approximately \(-8\) to \(+8\) samples.

For the project's planned microphone spacing of \(d=0.15\ \text{m}\), the maximum delay is approximately \(437.3\ \mu\text{s}\), or about 21 samples at 48 kHz. If the physical spacing changes, `MIC_SPACING` must be updated to the **measured distance between the acoustic microphone elements**, not simply the distance between phone bodies or circuit boards.

---

## 7. Converting TDOA to an approximate angle

For a two-microphone linear pair and a far-field source, the wavefront can be approximated as a plane wave. If \(\theta\) is defined relative to the array's broadside direction under the convention used for this prototype, the geometric relationship is

\[
\tau = \frac{d\sin\theta}{c}.
\]

Rearranging gives

\[
\boxed{\theta =
\sin^{-1}\left(\frac{c\tau}{d}\right)}
\]

and in degrees,

\[
\theta_{\text{deg}} =
\frac{180}{\pi}
\sin^{-1}\left(\frac{c\tau}{d}\right).
\]

The script calculates the ratio \(r=c\widehat{\tau}/d\). If \(|r|>1\), it records the angle as invalid (`NaN`) because the delay is inconsistent with the ideal geometry. Otherwise it calculates the inverse sine.

### Interpretation cautions

- The angle formula assumes a known microphone baseline, a suitable far-field geometry, and a consistent angle/sign convention.
- The angle's sign depends on microphone order and the cross-correlation lag convention. Verify with a source placed at a known side before interpreting positive and negative angles.
- A two-microphone pair generally cannot resolve every front/back or full-3D ambiguity by itself.
- If the source is close to the microphones, the plane-wave approximation may be inaccurate.
- With a 5.5 cm baseline at 48 kHz, one sample corresponds to about \(20.83\ \mu\text{s}\). Around broadside, this represents roughly \(7.5^\circ\) per sample for the ideal angle formula. Integer-sample estimates therefore produce coarse angular steps; a small estimated angle should not be over-interpreted.
- A computed angle is only as trustworthy as the TDOA estimate and the timing/calibration of the acquisition system.

---

## 8. Per-event output and plots

For every detected clap, the script prints:

| Field | Meaning |
|---|---|
| `Clap` | Sequential number of the event processed |
| `Time(s)` | Approximate center time of the local event window in the aligned overlap |
| `Lag(samples)` | Integer GCC-PHAT lag |
| `Delay(us)` | Lag divided by sample rate, expressed in microseconds |
| `Angle(deg)` | Angle calculated from the delay and microphone spacing, or `invalid` if geometrically impossible |

At the end, it reports the number of events analyzed, median lag, median delay, and median of valid angle estimates. The median is used as a simple robust summary across events; it does not prove that the measurements are accurate.

The script saves the following figures to `images/` when at least one event is successfully processed:

- `gcc_phat_delay_estimates.png` — estimated lag for each detected clap.
- `approximate_angle_estimates.png` — calculated angles for valid estimates.

The plots are diagnostic. Consistent estimates across repeated events are useful, but consistency alone does not rule out a systematic clock offset or a hardware timing bias.

---

## 9. Running the code

### Requirements

Python 3.9 or later is recommended. Install the required packages:

```bash
python -m pip install numpy scipy soundfile matplotlib
```

### Files

- `real_audio_test._v2.py` — complete processing pipeline.
- `clap_phone1.wav` — first phone recording.
- `clap_phone2.wav` — second phone recording.
- `images/` — output directory for plots.

### Execute

Open a terminal in the project folder and run:

```bash
python real_audio_test._v2.py
```

Both WAV files should have the same sample rate. The code converts stereo audio to mono by averaging channels. It prints a warning if the sample rate differs from 48 kHz; the actual file sample rate is used in calculations.

### Parameters to review

At the top of the script:

```python
FS_EXPECTED = 48000
SPEED_OF_SOUND = 343.0
MIC_SPACING = 0.055
```

Change `MIC_SPACING` to the measured baseline for the actual setup. Do not change it to 0.15 m unless the microphones really are separated by 15 cm. Thresholds for clap detection are set in the event-detection section and may need tuning for other recordings.

---

## 10. Current experiment: what the results do and do not establish

The present files were recorded on two independent phones. Such devices may have different start times, sample-clock rates, automatic gain control, noise suppression, filtering, and other audio processing. Coarse envelope alignment compensates for a rough start-time offset but cannot guarantee synchronized sampling or remove all device-specific delay.

Therefore:

1. Treat the output angles as **exploratory estimates**, not validated ground truth.
2. Do not use a near-zero lag as proof that the sound arrived simultaneously at the two microphones.
3. A clap near the midpoint or directly above the pair may produce a small physical TDOA, but the phones' recording pipelines can be comparable to or larger than that delay.
4. For a defensible experiment, record both microphones simultaneously with a shared sampling clock; measure the microphone baseline; keep the geometry fixed; test a source at known angles; and compare estimated TDOA/angle with those known positions.
5. For stronger validation, inspect the GCC-PHAT peak and neighboring peaks, repeat trials, test multiple known source angles, and consider sub-sample peak interpolation after the basic timing setup is validated.

A useful next-stage test is a synthetic signal with a known integer delay. The estimator should recover that known delay before being trusted on acoustic recordings. Then validate with a synchronous two-microphone capture and known source positions.

---

## 11. References

The following references support the signal-processing methods and their use for time-delay estimation. The equations above are written to match the conventions and implementation used in this script; sign conventions may differ between references and software libraries.

1. **C. H. Knapp and G. C. Carter**, “The Generalized Correlation Method for Estimation of Time Delay,” *IEEE Transactions on Acoustics, Speech, and Signal Processing*, vol. 24, no. 4, pp. 320–327, August 1976. DOI: [10.1109/TASSP.1976.1162830](https://doi.org/10.1109/TASSP.1976.1162830).  
   Foundational paper on generalized cross-correlation methods for estimating time delay between spatially separated sensors.

2. **MathWorks**, “GCC-PHAT — Generalized cross-correlation,” *Phased Array System Toolbox Documentation*. [Online documentation](https://www.mathworks.com/help/phased/ref/gccphat.html).  
   Practical reference for the GCC-PHAT function and its use in estimating delays between signals.

3. **D. Salvati, C. Drioli, and G. L. Foresti**, “Time Delay Estimation for Speaker Localization Using CNN-Based Parametrized GCC-PHAT Features,” *Proceedings of Interspeech 2021*, pp. 1479–1483. DOI: [10.21437/Interspeech.2021-988](https://doi.org/10.21437/Interspeech.2021-988).  
   A more recent paper discussing GCC-PHAT-based time-delay estimation in the context of speaker localization.

4. **SciPy documentation**, `scipy.signal.correlate`, `scipy.signal.correlation_lags`, and `scipy.signal.find_peaks`.  
   - [Cross-correlation](https://docs.scipy.org/doc/scipy/reference/generated/scipy.signal.correlate.html)  
   - [Correlation lags](https://docs.scipy.org/doc/scipy/reference/generated/scipy.signal.correlation_lags.html)  
   - [Peak finding](https://docs.scipy.org/doc/scipy/reference/generated/scipy.signal.find_peaks.html)  
   These document the library functions used for coarse envelope alignment and clap detection.

5. **SoundFile documentation**, for reading WAV audio files in Python: [python-soundfile documentation](https://python-soundfile.readthedocs.io/).

---

## 12. Short glossary

- **AoA / DoA:** Angle or direction of arrival of a sound wave at a sensor array.
- **TDOA:** Time difference of arrival between two microphones.
- **GCC:** Generalized cross-correlation, a family of weighted cross-correlation methods.
- **PHAT:** Phase transform weighting, which normalizes cross-spectrum magnitude.
- **Sample rate \(f_s\):** Number of audio samples recorded per second.
- **Baseline \(d\):** Physical separation between the two microphone elements.
- **Far-field assumption:** Approximation that the incoming sound wavefront is planar across the microphone pair.
- **Common clock:** A shared sampling timebase for both channels, needed for reliable sample-level inter-microphone timing.
