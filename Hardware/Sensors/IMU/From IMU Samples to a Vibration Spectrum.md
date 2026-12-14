# From IMU Samples to a Vibration Spectrum

A peak at 30 Hz in an [[IMU]] log could be real vibration, a higher-frequency tone folded into the sampled band, or a consequence of processing the wrong timestamps. A Fourier transform describes the samples that arrived. It cannot tell which continuous signal produced them.

---

## Worked experiment: when 70 Hz becomes 30 Hz

For uniformly spaced samples, frequencies differing by a whole multiple of the sample rate are indistinguishable; real signals also have mirrored spectra. Sample a 70 Hz cosine at 100 Hz and it is identical to a 30 Hz cosine at the sampling instants. Sample the same source at 200 Hz and its 70 Hz peak is below the new 100 Hz Nyquist limit.

```python
import numpy as np

for fs in (100, 200):
    t = np.arange(fs) / fs                  # one second, endpoint excluded
    x = np.cos(2 * np.pi * 70 * t)
    freq = np.fft.rfftfreq(len(t), 1 / fs)
    peak = freq[np.argmax(np.abs(np.fft.rfft(x)))]
    print(fs, peak)                         # 100 → 30 Hz; 200 → 70 Hz
```

On physical hardware, verify the sensor's **internal** sampling, anti-alias filter, output data rate, and host readout independently. Increasing host polling from 100 to 200 Hz does not help if the IMU still publishes 100 new values per second. Filter before each downsampling step; a digital filter applied *after* 70 Hz has folded onto a real 30 Hz component cannot separate the two.

---

## A different problem: leakage

Keep the sample rate at 200 Hz. Compare a 70 Hz tone with a 70.5 Hz tone in a one-second record. The first spans exactly 70 cycles; the second does not join smoothly when the rectangular record is periodically repeated. Its energy spreads into adjacent FFT bins. This is **leakage**, not aliasing: both tones are below Nyquist. A Hann window reduces distant sidelobes at the price of a wider central peak. Extending the actual observation time improves bin spacing $\Delta f=1/T$; zero-padding merely interpolates the plotted spectrum.

```python
fs = 200
x = np.cos(2 * np.pi * 70.5 * np.arange(fs) / fs)
for window in (np.ones(len(x)), np.hanning(len(x))):
    spectrum = np.fft.rfft((x - x.mean()) * window)
    amplitude = np.abs(spectrum) / window.sum()
    amplitude[1:-1] *= 2   # one-sided peak amplitude, even N; not DC or Nyquist
    print(np.round(amplitude[68:74], 3))
```

This estimates sinusoidal **peak amplitude** in the input units, not power spectral density. Even with coherent-gain correction the tallest bin underestimates an off-bin tone. For broadband noise, report a PSD with units such as $(m/s^2)^2/Hz$, window and segment length; Welch averaging trades frequency resolution for a less variable estimate.

---

## Trace the real signal chain

| Stage | Evidence to keep | Failure that changes the interpretation |
|---|---|---|
| Sensor and mount | Axis, units, full-scale setting, mounting location | Clipping generates harmonics; a flexible mount adds its own resonance |
| Sampling/filtering | Output data rate and filter bandwidth | Out-of-band vibration aliases before the log exists |
| FIFO and timestamps | Sensor sample times, missing sequence numbers | Bursty host reads look like jitter if mistaken for sample times |
| Record selection | Duration and motor speed over the record | A changing shaft speed smears a peak; one FFT hides the timing |
| Spectrum estimate | Window, scaling, sample rate, axis | Bin magnitude mistaken for PSD or acceleration mistaken for angular rate |

**Interpretation check:** compare the peak with an independent [[Encoder]] or tachometer. At 1,800 rpm, shaft rate is 30 Hz; a peak at that frequency is *consistent* with rotation, not proof of imbalance. Vary speed or acquisition settings independently. Log all axes rather than taking a vector magnitude first: the nonlinear magnitude operation can introduce harmonics.

---

## Related notes and sources

- [[IMU]], [[Encoder]], [[cuFFT]] — measurement, independent speed reference, and transform implementation.
- [NumPy FFT conventions](https://numpy.org/doc/stable/reference/routines.fft.html) and [SciPy spectral analysis guide](https://docs.scipy.org/doc/scipy/tutorial/signal.html#spectral-analysis) — frequency bins, scaling, windows, and PSD.
