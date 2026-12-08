# STM-G474 Signal Swiss Knife

[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

**Version 1.0 · NUCLEO-G474RE · STM32G474RE · Python / Tkinter**

STM-G474 Signal Swiss Knife is a compact, software-defined signal laboratory built around a single STM32 Nucleo board. It combines an oscilloscope, a single-channel logic analyzer, a spectrum analyzer, a waveform generator, a continuous recorder and a physical signal replay engine. One pin acquires the signal, another generates it, and a desktop application controls both through the microcontroller's native USB interface.

The central idea is to let hardware peripherals do time-critical work and let the computer do everything that benefits from memory, floating-point arithmetic and an interactive display. The firmware moves samples rather than drawing waveforms; the host interprets, stores, filters and displays them. This document explains the complete design, from electrical connections to the binary protocol and recording format, including the reasoning behind the implementation choices.

## Contents

1. [Capabilities and operating envelope](#1-capabilities-and-operating-envelope)
2. [Design philosophy and architecture](#2-design-philosophy-and-architecture)
3. [Hardware and electrical connections](#3-hardware-and-electrical-connections)
4. [Firmware build and installation](#4-firmware-build-and-installation)
5. [Python installation and startup](#5-python-installation-and-startup)
6. [Operating the instrument](#6-operating-the-instrument)
7. [Acquisition engine and codecs](#7-acquisition-engine-and-codecs)
8. [Host processing, triggering and display](#8-host-processing-triggering-and-display)
9. [Spectrum analysis](#9-spectrum-analysis)
10. [DAC output, generation and replay](#10-dac-output-generation-and-replay)
11. [Replay downsampling](#11-replay-downsampling)
12. [Streaming, timing and bandwidth](#12-streaming-timing-and-bandwidth)
13. [G474 recording format](#13-g474-recording-format)
14. [G4S1 USB protocol](#14-g4s1-usb-protocol)
15. [Lifecycle, synchronization and fault handling](#15-lifecycle-synchronization-and-fault-handling)
16. [Repository layout](#16-repository-layout)
17. [Validation and tests](#17-validation-and-tests)
18. [Scope and limitations](#18-scope-and-limitations)
19. [Licensing, third-party components and references](#19-licensing-third-party-components-and-references)

## 1. Capabilities and operating envelope

| Function | Implementation |
| --- | --- |
| Oscilloscope | One 12-bit analog input, software trigger, sweep averaging, cursors and measurements |
| Logic analyzer | One digital input, packed one-bit samples, lossless RLE when beneficial |
| Spectrum analyzer | NumPy FFT, selectable windows and amplitude units, waterfall snapshots |
| Waveform generator | Sine, triangle, sawtooth and rectangular waveforms, configurable amplitude, offset and frequency |
| Recorder | Continuous capture to a self-contained `.g474` file |
| Replay | Physical DAC output from a selected recording interval; gain, offset, speed, loop and optional FIR decimation |
| Offline analysis | Open and navigate recordings without attached hardware; export the visible signal or spectrum |
| Connection | Native USB Full Speed CDC, one shared serial connection, binary G4S1 protocol |

| Parameter | Value / constraint |
| --- | --- |
| System and timer clock | Nominal 170 MHz |
| Analog acquisition | 10 kS/s–2 MS/s selectable; 450 kS/s nominal default |
| Digital acquisition | 10 kS/s–17 MS/s selectable; 6 MS/s nominal default |
| Output update rate | 1–1,000,000 S/s requested, subject to timer rounding |
| Resident DAC capacity | 4,096 valid samples |
| Streamed DAC ring | 16,384 samples, two 8,192-sample halves |
| Analog block | 1,024 samples |
| Digital block | 16,384 samples |
| Maximum time-domain sweep / viewport | Approximately 2 million samples |
| FFT sizes | 1,024–32,768 points |
| Input and output voltage domain | 0–VREF; nominal reference setting 3.3 V |

The selectable rates are software configuration limits, **not measured sustainable acquisition rates or analog bandwidth specifications**. USB throughput depends on signal compressibility, host scheduling and firmware processing time. DAC update rate is distinct from analog bandwidth, settling time and output accuracy. The reference setting is used in numerical conversions; it does not change the board's physical reference voltage.

## 2. Design philosophy and architecture

The instrument has two firmware engines, not a separate embedded implementation for every GUI mode:

- **RX:** samples A5 as an analog ADC input or a digital GPIO input, compresses completed blocks and sends them to the host.
- **Output:** plays 12-bit DAC samples on A2 using a hardware timer and DMA. Both the generator and replay use this same engine.

The host is responsible for waveform synthesis, trigger detection, measurements, FFT, recording interpretation, replay transformation, filtering and GUI rendering. The device does not need to understand files, waveform equations, trigger settings or spectral units. This keeps the firmware interface small and makes host-side processing changes independent of the sampling peripherals.

```mermaid
flowchart LR
    A5[A5 / PC0] --> RX[ADC1 or GPIOC / TIM2 / DMA1 CH1]
    RX --> ENC[Bit packing / RLE / FOR-Delta]
    ENC --> USB[Native USB CDC / G4S1]
    USB <--> DEV[Python Device / single reader]
    DEV --> RING[Acquisition ring / trigger]
    RING --> GUI[Tkinter time view / measurements]
    RING --> FFT[NumPy FFT / waterfall]
    DEV --> REC[Continuous recorder]
    REC --> FILE[.g474 file]
    FILE --> DSP[Replay / FIR / gain / offset]
    SYN[Waveform synthesis] --> DSP
    DSP --> DEV
    USB --> DEC[FOR-Delta decoder]
    DEC --> BUF[Resident table or stream ring]
    BUF --> DAC[TIM6 / DMA1 CH2 / DAC1]
    DAC --> A2[A2 / PA4]
```

A hardware timer defines sample spacing. USB packet timing, GUI refresh and operating-system scheduling must not define the sampling clock. DMA transfers samples without requiring an interrupt for each individual sample. Interrupts instead identify buffer boundaries and faults.

A short periodic output needs only one period stored locally. Replaying it through circular DMA avoids repeatedly sending identical samples over USB. Long recordings use streaming and explicit flow control. To avoid allocating another large SRAM buffer, streaming reuses the acquisition DMA storage. Consequently RX and streamed output are mutually exclusive, while resident output has independent storage and can coexist with RX.

Lossless compression is a transport optimization rather than a signal-processing operation: the decoded acquisition samples must equal the original ADC codes or logic bits. Display decimation, triggered averaging, FFT windowing and optional replay downsampling are separate operations with deliberately different semantics.

## 3. Hardware and electrical connections

### Board resources

| Resource | Assignment |
| --- | --- |
| A5 / PC0 | ADC1_IN6 or GPIOC digital input, selected by Python |
| A2 / PA4 | DAC1 channel 1, analog output |
| TIM2 | Acquisition sample clock |
| DMA1 channel 1 / DMAMUX | ADC or GPIO acquisition |
| TIM6 | DAC trigger (TRGO) |
| DMA1 channel 2 / DMAMUX | DAC sample transfer |
| LD2 / PA5 | User LED, non-blocking status patterns |
| USER / PC13 | Stop both engines |
| D7 / PA8 | Unused by the application |
| LD1 | Reserved for ST-LINK |

### Two USB connections

The Nucleo's ST-LINK USB connector is used for programming and, if desired, board power. The signal transport instead uses the native USB peripheral of the STM32G474. The ST-LINK virtual COM port is not a substitute for that data connection.

For a native USB data breakout, verify the board revision and connector numbering against UM2505 before wiring:

| USB signal | STM32 pin | Nucleo connector |
| --- | --- | --- |
| D+ | PA12 | CN10 pin 12 |
| D− | PA11 | CN10 pin 14 |
| Ground | GND | CN10 pin 20 |

Keep the data wiring short. When powering the board through ST-LINK, the native USB breakout only needs D+, D− and GND; leave VBUS disconnected.

### Electrical operating conditions

The analog input and DAC output operate in the 0–VREF range with a common signal ground. Input conditioning depends on the signal: attenuation, DC bias for bipolar waveforms and buffering can be used as needed. ADC settling depends on source impedance and sampling time; DAC swing, load and settling specifications are given in the STM32G474 datasheet.

## 4. Firmware build and installation

The repository contains the complete STM32CubeIDE project and its existing build configuration in `firmware/`, including hidden Eclipse project files, startup code, linker scripts, STM32 HAL/CMSIS and USB Device Library sources.

1. Install STM32CubeIDE with STM32G4 support.
2. Extract or clone the repository. Open STM32CubeIDE and choose **File → Import → General → Existing Projects into Workspace**. Select `firmware/` as the root directory.
3. Select the **Release** configuration, clean the project and build it with the ARM toolchain. Check that `Core/Src/output.c` is included in the build. Inspect the linker map for FLASH, stack and DMA-accessible SRAM usage.
4. Connect ST-LINK, program the board and reset it. Use the native USB data connection for the Python application.

The checked-in firmware and build settings are authoritative. The `.ioc` file does not describe the custom acquisition and DAC/TIM6 register configuration completely: the firmware combines HAL setup/calibration with direct peripheral control. Use the existing project rather than regenerating it with CubeMX.

The firmware and host in this repository share the G4S1 protocol. Use them together. A reset and matching firmware are required if the serial connection reports incompatible framing or a stale acquisition session.

## 5. Python installation and startup

### Linux (primary setup)

Install Python 3.10 or newer, its virtual-environment support and Tkinter. On Debian/Ubuntu and compatible distributions:

```bash
sudo apt update
sudo apt install python3 python3-venv python3-tk
```

Open a terminal in the repository root (the directory containing this README, `host/` and `firmware/`):

```bash
cd /path/to/STM-G474_Signal_Swiss_Knife
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r host/requirements.txt
python host/g474_scope.py
```

The virtual environment isolates the project's Python packages from the operating system. `python -m pip` ensures packages are installed into the currently selected interpreter. The requirements file installs NumPy (`>=1.24,<3`) and pySerial (`>=3.5,<4`). Tkinter belongs to Python/the OS rather than the pip requirements. NumPy performs sample processing and FFT; pySerial handles the USB CDC serial interface. No Matplotlib, SciPy or Qt installation is required.

On subsequent launches, reuse the existing environment:

```bash
source .venv/bin/activate
python host/g474_scope.py
```

Exit the environment with `deactivate`. The `.venv/` directory is local and excluded from Git.

If serial access is denied, check the device permissions. On Linux systems using the `dialout` group, the following may be required (log out and back in afterwards):

```bash
sudo usermod -aG dialout "$USER"
ls -l /dev/ttyACM* /dev/serial/by-id/
```

### Windows and macOS

The host uses portable Python libraries. On Windows PowerShell, with Python and Tk installed:

```powershell
py -3 -m venv .venv
.venv\Scripts\Activate.ps1
python -m pip install -r host/requirements.txt
python host/g474_scope.py --port COM5
```

Replace `COM5` with the actual native CDC port. If PowerShell activation is restricted, use `.venv\Scripts\python.exe` directly for both the pip and launch commands instead of changing system-wide policy.

On macOS, install a Python distribution with working Tkinter, use the Linux venv commands (without `apt`), and select the appropriate `/dev/cu.usbmodem…` port. Test Tk with `python -m tkinter` if the GUI does not start.

### Command-line interface

| Option | Purpose |
| --- | --- |
| `--port /dev/ttyACM0` | Select a serial device explicitly; otherwise the application attempts detection |
| `--analog-rate 450000` | Initial analog acquisition rate in S/s |
| `--digital-rate 6000000` | Initial digital acquisition rate in S/s |
| `--self-test` | Run hardware-free host regression tests and exit |
| `--version` | Print application name and version |
| `--help` | Display command-line help |

Example: `python host/g474_scope.py --port /dev/ttyACM0 --analog-rate 100000`.

## 6. Operating the instrument

### First acquisition

1. Connect the native USB data port and start the application.
2. In **DEVICE**, scan/select the USB port, choose `analog` or `digital` for A5 and set the corresponding sample rate.
3. Set VREF to the appropriate numerical reference.
4. Click **RUN**. The acquisition mode and rate are applied on the next RUN, not changed in the middle of a session. **STOP** stops acquisition only.
5. In **SCOPE**, select the timebase, trigger mode/edge/level, pretrigger percentage and holdoff. Use V/div, Center, Auto fit vertical and the A/B cursors to inspect the trace.

The timebase represents ten horizontal divisions. It sets the sweep length, not the ADC conversion clock. Use the separate digital/analog rate settings to change sample spacing. Digital trigger level is the logic threshold rather than the analog voltage field.

### Navigation and export

| Control | Action |
| --- | --- |
| Mouse wheel | Horizontal zoom around the pointer |
| Drag | Horizontal pan; near an enabled cursor, move that cursor |
| Middle/right drag | Pan without grabbing a cursor |
| Ctrl + wheel | Vertical zoom in the time plot |
| Shift + drag | Vertical pan in the time plot |
| Double-click / Fit | Fit the available data |
| Follow | Return to trigger timebase (Fit in offline mode) |
| Toolbar `+`, `−`, arrows | Navigate the selected graph |
| Click graph in Time + FFT | Choose which graph receives navigation and graph export |
| Space / R / Ctrl+S | Run/stop, record/stop recording, export displayed sweep |

With RUN active, sweeps continue to update. For detailed inspection of one trace, press STOP first. Navigation is independent of the trigger: zooming and panning do not rearm the acquisition.

- **RECORD** writes continuous decoded acquisition data, independent of the displayed sweep, averaging and graphical zoom. Stop recording to finalize one `.g474` file.
- **G474 Time** and time-domain **Export CSV** save the actual sample interval visible on the horizontal axis, not the screen pixels. If sweep averaging is active, the exported values are the displayed averages. Vertical clipping of the view does not remove samples from the data.
- **CSV FFT** exports the visible frequency bins in the selected amplitude scale. **Save SVG** exports the selected graph; waterfall SVG includes an embedded raster. G474 Time always refers to time-domain data.
- **Open capture** opens a recording for offline analysis. Use DEVICE → Return to live USB → RUN to resume hardware capture. Large files can be browsed with bounded reads; Fit shows the initial maximum supported window when the file exceeds the viewport limit.

- **Export visible output (.g474)** saves the output preview: one generator period or the displayed replay interval (the first 1,024 samples for streamed replay).

## 7. Acquisition engine and codecs

### Timer-driven acquisition

The clock configuration uses HSI and PLL to obtain nominal 170 MHz. TIM2 runs with prescaler zero and ARR equal to the selected divider minus one. For a requested sample rate, the host rounds the clock/rate ratio to an integer divider within the supported range. The effective rate is:

```
fs = 170,000,000 / divider
```

For example, the default 450 kS/s analog request gives divider 378 and an effective nominal rate of about 449,735.45 S/s. The protocol carries the actual divider, not an assumed exact decimal rate. This value drives time axes, recording metadata and spectral analysis. The digital divider range is 10–17,000; analog is 85–17,000.

In analog mode, PC0 is switched to analog configuration with no pull resistor. ADC1 is calibrated, configured for single-ended 12-bit right-aligned conversion on channel 6, triggered by TIM2 TRGO. Oversampling is disabled. ADC1 uses a synchronous PCLK/4 clock and 24.5-cycle sampling through 1 MS/s; above that the firmware uses 6.5 cycles. This is a trade-off between acquisition time and settling accuracy, not a way to increase analog input bandwidth without qualification. DMA transfers ADC halfwords to SRAM.

In digital mode, PC0 is a GPIO input without pulls. TIM2 update DMA requests transfer the low byte of GPIOC_IDR into SRAM; only PC0's bit is retained when packing. No per-sample GPIO polling loop is required. The digital DMA peripheral access is a halfword and the memory transfer a byte; the ADC path uses halfword memory transfers.

### DMA ownership and queueing

RX uses aligned 32 KiB raw storage. The digital path uses two 16,384-byte halves; the analog path uses two 1,024-sample halfword blocks within that storage. Half-transfer and transfer-complete interrupts publish completed halves using a producer counter and a memory barrier. The main loop processes only the completed half, validates ownership before and after the copy/packing, and compresses a private queue slot rather than DMA-owned memory. An unexpected interrupt boundary or overwritten half stops acquisition instead of silently publishing corrupt data.

The firmware has a 16-slot response/transmit queue with a slot reserved for control. Published slots stay owned by the USB transfer until completion. Up to four already available consecutive acquisition frames can be batched: contiguous raw slots are transmitted directly where possible, and compressed frames are gathered into a compact staging buffer when necessary. It never waits for a batch to fill or combines control frames with data batches. A full queue is a fault, not permission to discard samples.

### Digital bit packing and RLE

A block of 16,384 digital readings becomes 2,048 bytes, one bit per sample, least-significant bit first. This is an 8:1 reduction from byte-per-sample storage before compression. `pack.h` implements the packing; `rle.h` operates on the packed bytes. Each RLE record is:

```
[count_low: u8][count_high: u8][value: u8]
```

The count is an unsigned little-endian 16-bit run length, 1–65,535. For example, 2,048 consecutive zero bytes compress to `00 08 00`. The encoder attempts compression within a 1,536-byte cap and falls back to the original 2,048-byte packed block if it cannot fit. This makes the scheme useful for slowly changing logic signals without inflating incompressible ones. The decoder checks record structure and exact reconstructed block length.

### Analog frame-of-reference / delta codec

A block contains 1,024 12-bit ADC/DAC codes, partitioned into 16 groups of 64. Each group has a three-byte header: a little-endian 16-bit base followed by a width/tag byte. The low seven bits encode the width, the high bit selects Delta instead of frame-of-reference (FOR). Payload bits are packed LSB first.

- FOR uses the group minimum as base and encodes 64 unsigned differences from that base. Width is the bit length of max minus min, 0–12. A constant group has no payload.
- Delta uses the first sample as base and encodes the remaining 63 consecutive signed differences using zigzag mapping (non-negative `2*d`, negative `-2*d-1`). Delta is selected only when its required width is strictly smaller than FOR. Its payload is zero-padded to the same `8*width` bytes used by FOR.

A group occupies `3 + 8*width` bytes; therefore a complete block occupies 48–1,584 bytes instead of 2,048 bytes of unpacked uint16 data. A perfectly constant block uses 48 bytes (excluding the USB header). Smooth waveforms often benefit from small differences, while signals spanning a small amplitude range benefit from FOR. Both encodings reconstruct the original codes exactly.

The shared C codec (`adc_for.h`) encodes RX and decodes output; Python has matching implementations. Decoders reject malformed lengths, invalid widths, noncanonical bases/widths, out-of-range reconstructed values and invalid padding as applicable. A final short output block is padded by repeating its last value for the codec only; the valid count tells the device how many samples to actually consume. This is not the same as the local zero padding used by the DAC engine.

## 8. Host processing, triggering and display

### Data path and concurrency

`device.py` owns one serial connection and one reader thread. It validates frame kind and length, separates control replies from acquisition data and delivers data through a bounded queue. Commands are serialized using a request lock; acquisition, output and heartbeat share this transport. The acquisition worker checks sequence continuity, mode and divider, decompresses frames, feeds the recorder and the scope engine. A separate disk writer handles recording. Shared snapshots and immutable trace arrays allow the Tk event loop to render independently of serial reads.

The acquisition ring uses absolute sample indices and bounded NumPy arrays. It retains up to the maximum sweep length plus 32,768 samples for processing context. This allows pretrigger history and edges crossing USB block boundaries to be handled without relying on USB arrival times. Sweep publication is limited to approximately 25 FPS, bounding display and averaging work. The sampling rate itself is not limited by this refresh rate.

### Trigger algorithm

| Mode | Behaviour |
| --- | --- |
| Auto | Search for an eligible edge; free-running fallback after about 350 ms if no edge is pending |
| Normal | Wait for a qualifying edge; retain the last sweep while waiting |
| Single | Capture the first eligible complete sweep, then request RX STOP |
| Free | Publish the latest complete untriggered sweep |

The edge detector compares adjacent samples, including the final sample of the preceding block. Analog threshold is converted from volts to ADC codes; digital threshold is 0.5 in the 0/1 representation. Pretrigger sets how much of the sweep precedes the edge. Once an eligible edge is found, the engine waits for enough posttrigger samples. Holdoff and the sweep length prevent overlapping triggered acquisitions; continuous modes limit publication work. There is no hardware trigger comparator or guaranteed nanosecond-level trigger timing.

Analog sweep averaging operates only on distinct triggered sweeps (not Single or free-running fallback). It accumulates a running floating-point mean within non-overlapping batches of the selected size. This reduces uncorrelated noise for repeatable signals, but can blur nonrepeatable features or trigger jitter. The continuous recorder is upstream of this display processing.

### Rendering and measurements

The time view uses sample indices and the actual sample rate, with voltage conversion `V = code * VREF / 4095`. When there are more samples than available screen columns, the renderer builds a minimum/maximum envelope for each bin. Unlike simply dropping every nth sample, this preserves visible narrow peaks and excursions. It is still only a rendering representation; the underlying sample array is preserved for export and measurement.

Measurements include minimum, maximum, peak-to-peak, mean, RMS (including DC), estimated period, frequency and duty cycle. Frequency and duty use midpoint crossings in the displayed sweep, reject flat/tiny signals and require sufficiently long, reasonably consistent periods. They are estimates, not calibrated counters, and cannot resolve aliasing. Time cursors use the displayed time coordinate. Offline navigation performs bounded random-access file reads rather than loading arbitrary-length recordings into RAM.

## 9. Spectrum analysis

The FFT is calculated by NumPy on the host and requires analog samples. Live analysis uses contiguous ADC samples from the acquisition ring, independently of trigger and sweep averaging; FFT snapshots are published at approximately 100 ms intervals when data is available. Offline analysis uses up to 32,768 stored samples ending at the right edge of the viewport, which may themselves be averaged if saved from the time view.

Select **FFT** → View: Time, FFT, Time + FFT or Waterfall. Choose size, window, amplitude scale, DC removal and linear/log frequency display. The available windows are Rectangular, Hann, Hamming, Blackman and Flat Top. Rectangular gives narrow bins for coherent signals but high leakage for noncoherent signals; tapered windows trade resolution for lower sidelobes. Flat Top favors amplitude accuracy near a spectral peak at the cost of a wider main lobe.

For N actual samples, converted to volts and optionally mean-subtracted, the implementation computes `rfft(x*w)` and divides magnitudes by `sum(w)` (coherent gain normalization). Interior one-sided bins are doubled; DC and the Nyquist bin for even N are not doubled. There is no artificial zero padding. Bin spacing is `fs/N`; Nyquist frequency is `fs/2`. A peak between bins can be underestimated, and bin spacing alone does not determine the ability to resolve two tones.

| Scale | Meaning |
| --- | --- |
| Vpk | One-sided peak amplitude in volts |
| Vrms | Peak amplitude divided by sqrt(2) for interior sinusoidal bins; DC and Nyquist handled separately |
| dBV | `20 log10(Vrms / 1 V)` |
| dBFS | `20 log10(Vpk / (VREF/2))` |

A small numerical floor avoids logarithms of zero. The result is an amplitude spectrum, not a calibrated power spectral density. The waterfall is a history of displayed FFT snapshots, not a gap-free timestamped STFT. There is no calibrated THD, THD+N, SNR, SINAD, SFDR or ENOB calculation, spectral peak hold or spectrum averaging.

## 10. DAC output, generation and replay

### One output engine

The host supplies unsigned 12-bit samples regardless of their origin. DAC1 channel 1 is driven by TIM6 TRGO and DMA1 channel 2, with a 32-bit peripheral access to the DAC holding register and 16-bit memory samples. The DAC high-frequency interface setting is selected for the 170 MHz AHB clock. The timer defines output cadence; the DAC peripheral and DMA handle transfers, not the USB or Python event loop. The output firmware is implemented in `output.c` and uses an independent resident table of 4,096 samples plus two local tail cells.

The requested output rate is an integer from 1 to 1,000,000 S/s. The firmware and Python calculate matching prescaler and reload values: round the nominal clock/rate ratio to `d`, choose `p = ceil(d/65536)`, then round `d/p` to `a`. TIM6 uses PSC = p−1 and ARR = a−1; the actual rate is `170,000,000/(p*a)`. The firmware acknowledges the effective divider. Quantization of the rate is therefore explicit rather than an accumulated USB timing error.

### Generator

The generator computes one uniformly sampled period of a sine, triangle, sawtooth or rectangular signal in Python. Let N be the number of samples per period, f the requested frequency, A the peak-to-peak amplitude and O the DC offset. The nominal sample rate is `round(N*f)` and the actual repetition frequency is `fs/N`. The normalized waveform is scaled as `O + (A/2)*waveform`, then converted to DAC codes using `round(4095*V/VREF)`.

N must be between 2 and 4,096. A rectangular waveform represents its high interval with `round(N*duty/100)` samples, which must be between 1 and N−1. Frequency, rate, duty, amplitude and offset are validated. The requested voltage range must fit 0–VREF; there is no automatic scaling or clipping of an invalid waveform. Choosing more samples per period improves time discretization but increases the required update rate.

The generator always uses resident output. Upload the period once, then use circular DMA for continuous repetition. During a loop, only status/control traffic is required over USB; no sample payload is repeated. For a finite waveform, turn loop off. RETIME + RESTART stops the complete resident table, changes the timer rate and restarts it without another upload; phase continuity across that operation is not promised.

### Replay

`ReplaySource` opens a native recording and validates a selected interval. Start sample is zero-based; Count=0 means through the end. Speed must be positive and defaults to 1. Gain and Offset are applied in volts using the recorded reference for input conversion and the current output reference for quantization. Unfiltered digital replay maps stored zero/one to analog DAC levels, not a high-speed logic output. Fractional ADC codes from averaged recordings remain fractional until final DAC quantization.

| Transport | Storage | Loop behaviour | Live RX allowed? |
| --- | --- | --- | --- |
| Buffered | Up to 4,096 valid samples | Circular DMA, no repeated sample upload | Yes |
| Streamed | Ring of 16,384 samples | Host supplies repeated or finite intervals | No |
| Auto | Selects after optional downsampling | As selected | As selected |

The GUI displays the processed sample count, actual timer rate, duration and selected transport. Buffered rejects an interval that does not fit. Streamed explicitly requests the shared ring even for a short interval. Auto uses the resident path whenever possible. Long recordings are read in blocks; the whole source need not fit into RAM. Keep the recording immutable during use. Finite streamed output supports up to `UINT32_MAX - 16384` valid samples (4,294,950,911); indefinite streamed looping uses a modulo-2^32 cumulative offset. Neither limit is a guarantee of uninterrupted playback.

### DAC pipeline and resident playback

A timer trigger transfers the DAC holding register to the output register; DMA then refills the holding register. To align playback with that pipeline, the first resident sample is preloaded. For a loop the table is rotated in place from `[s0, s1, …, sN-1]` to `[s1, …, sN-1, s0]`; circular DMA feeds it in that order. The original order is restored on stop. For a one-shot, DMA begins at the second sample and two zero cells are appended. Completion stops the timer after the trigger converting the first trailing zero. The timing model covers short tables, including one or two samples; actual first/last sample timing remains a bench measurement.

## 11. Replay downsampling

Downsampling reduces the number of samples and their update rate, rather than intentionally slowing the waveform. This is useful when a recorded signal has more time resolution than needed for the intended playback, when USB cannot sustain the original rate, or when a shorter processed interval can fit entirely in the resident table. It necessarily sacrifices bandwidth and may not be suitable for signals containing essential high-frequency content.

In OUTPUT → Replay, Downsample ÷ is an integer D in the range 1 to the smaller of 4,096 and the selected input count. The default is 1 (no filtering or decimation). Choose a preset or type a value and press Enter. Start sample and Count continue to refer to the original recording; output reads and transport offsets refer to the processed sequence.

For N selected input samples, input rate fs and Speed S:

```
N_out = ceil(N/D)
requested_rate = round(fs*S/D)
effective_rate = 170,000,000 / actual_timer_divider
useful_duration = N_out / effective_rate
```

At Speed=1, the original duration is approximately preserved, subject to rounding of the sample count, requested rate and timer divider. Speed changes time scale; D changes time resolution. Neither is silently adjusted by the application.

### Anti-aliasing filter

Simply keeping every Dth sample would fold frequencies above the new Nyquist frequency into the replay band. The host therefore applies a centered symmetric FIR low-pass filter before decimation. For D>1, the radius is 16D, giving 32D+1 taps. With integer tap index k from −16D to +16D, the kernel is proportional to `sinc(0.8*k/D) * Kaiser(k, beta=8.6)` and is normalized to unit sum. Its nominal cutoff is 0.8 times the new Nyquist frequency. The selected interval is extended with constant endpoint values at its boundaries; filtering is centered on each retained sample, so no additional group delay is introduced into the output sequence.

The filter reads the necessary overlap around each block and computes only the retained output samples. Bounded batches and NumPy strided windows avoid materializing a huge sliding-window matrix. Because the interval and kernel are fixed, block boundaries do not change the result. FIR ringing is constrained to the recorded ADC rails (0–4095 for analog, 0–1 for digital) before applying Gain and Offset. This is distinct from clipping the requested output voltage, which is not permitted. Filtering can round edges, attenuate narrow pulses and introduce intermediate voltage levels when replaying digital recordings. The recorded file is not modified.

### Preparation before streaming

For filtered streaming, `ReplaySource.prepared()` completes FIR processing and quantization in blocks before the DAC starts, storing the result as temporary uint16 data (two bytes per output sample). This keeps expensive FIR work out of the time-critical refill path while keeping RAM usage bounded. The temporary file supports arbitrary reads and looping, and is closed on completion, cancellation or error. STOP OUTPUT can cancel preparation. Unfiltered streaming reads directly from the source; FOR/Delta encoding still occurs during refill in both cases.

As an example, the synthetic test recording contains 102,400 samples at 10 kS/s (10.24 seconds). With D=1 it requires streaming. With D=32 it becomes 3,200 samples, requests 312 S/s after integer rounding, and fits the resident table in Auto mode. Useful duration remains close to the original, but the available signal bandwidth is much lower. The fixture contains 137 Hz and 19 Hz tones; at D=32 the nominal FIR cutoff is 125 Hz, so the 137 Hz component is attenuated. This example tests transport selection, not fidelity for every waveform.

## 12. Streaming, timing and bandwidth

### Shared ring and credit-based refill

The 32 KiB RX storage is reused as a circular DAC ring of 16,384 uint16 samples. It is split into two halves of 8,192 samples. The separate resident table remains independent. The firmware interlock reserves the shared storage during loading, ready and playing states, not just during actual DAC output. It rejects streaming configuration while RX is running or draining and rejects RUN while a stream owns the storage. The GUI enforces the same rule; neither engine implicitly stops the other to acquire the buffer.

The host sends 1,024-sample FOR/Delta blocks. Before START it fills the entire ring, or the complete shorter finite signal plus local zero padding. The DMA interrupt advances the consumer at half-transfer and transfer-complete boundaries; the producer writes only released space. A memory barrier precedes publication of newly written samples. The next half must be ready when DMA reaches its boundary. Otherwise the engine stops rather than replaying stale memory.

Credits count free sample cells, not packets. The host queries OUT_CREDIT when its local credit is insufficient, decrements credit after each successful block ACK and checks the firmware state reported with credit. The decoder validates the block before publishing it. Offsets must be contiguous and match the current transfer ID. Only a no-credit rejection (NACK 8) permits a retry of the same block; a transport timeout is not permission to resend blindly. One request is in flight at a time (stop-and-wait), which simplifies ownership and error recovery at the expense of round-trip overhead.

A streamed loop is constructed by concatenating the selected interval on the host. There is no codec padding between successive repetitions even if the interval is not a multiple of 1,024. The DAC pipeline starts with a zero in the holding register, so the first trigger emits zero and loads the first useful sample. A finite stream appends at least two local zeros, rounded up to a half-buffer boundary (2–8,193 zero cells). DONE is published at that boundary, so it may occur approximately 8,193/fs after the last useful sample in the worst case. This tail is not additional recording data and is not transmitted over USB. At very low rates, the tail can be long; STOP OUTPUT terminates it.

### Refill budget and USB limits

Each freed half must be refilled before the other half finishes. Eight 1,024-sample blocks fit into one half. Ignoring overhead, the refill window is `8192/fs` seconds, and the average time available per block is `1024/fs` seconds.

| Output rate | Half-buffer duration | Blocks per second |
| ---: | ---: | ---: |
| 10 kS/s | 819.20 ms | 9.77 |
| 100 kS/s | 81.92 ms | 97.66 |
| 450 kS/s | 18.20 ms | 439.45 |
| 500 kS/s | 16.384 ms | 488.28 |
| 1 MS/s | 8.192 ms | 976.56 |

At 450 kS/s this leaves about 2.28 ms per block on average, including reading, encoding, USB transactions, ACKs and scheduling. A larger ring absorbs short latency excursions; it cannot overcome insufficient average throughput. USB Full Speed has a nominal signalling rate of 12 Mbit/s, not a guaranteed application payload rate. The worst-case FOR/Delta block is 1,584 bytes or 1.546875 bytes/sample. At 1 MS/s the sample payload alone is about 1.547 MB/s, already above the nominal bus bit rate before protocol overhead. Highly compressible signals reduce payload but do not eliminate transaction latency. Similar signal dependence applies to high-rate RX: raw packed digital data at 17 MS/s would require 2.125 MB/s before overhead.

The 1 MS/s output configuration ceiling is particularly useful for locally resident signals. Sustainable streamed rates depend on the refill budget. The host distinguishes DAC/DMA faults from refill starvation and reports the cause without changing the rate or restarting playback automatically.

## 13. G474 recording format

### Container and metadata

A recording is a single `.g474` file: a ZIP archive with exactly two entries, `samples` and `metadata.json`. The sample entry uses ZIP_STORED (no DEFLATE), allowing direct random access to the data without decompressing the preceding file. ZIP64 is supported. USB compression and on-disk representation are separate design decisions: bus bandwidth benefits from compression, while offline browsing and streaming benefit from direct seeking.

```text
capture.g474
├── samples
└── metadata.json
```

Example UTF-8 metadata:

```json
{
  "format": "G474",
  "version": 1,
  "mode": "analog",
  "encoding": "uint16_le",
  "resolution_bits": 12,
  "sample_rate_hz": 10000.0,
  "sample_count": 102400,
  "vref": 3.3,
  "clean": true,
  "source": "recording",
  "first_sample": 0
}
```

Required keys are `format`, `version`, `mode`, `encoding`, `resolution_bits`, `sample_rate_hz`, `sample_count`, and `vref`. The integer format version is 1. Optional fields describe completeness (`clean`), origin (`source`, `first_sample`, `time_origin_s`), averaging, clock/divider, end reason and UTC creation time. Samples are uniformly spaced; `time_origin_s` describes the first sample in the original plot, while offline display uses a time axis relative to the file's first sample.

| Mode | Encoding | Sample representation | Byte count for N samples |
| --- | --- | --- | --- |
| analog | `uint16_le` | Little-endian integer codes 0–4095 | 2N |
| analog | `float32_le` | Fractional ADC codes 0–4095, e.g. averaged sweeps | 4N |
| digital | `packed_lsb` | One bit per sample, LSB first | ceil(N/8) |

The sample count, not the final byte padding or USB block size, determines the number of valid samples. A file can contain a single sample or a length not divisible by a transport block. Export preserves the underlying displayed values rather than inventing samples from pixels. No other recording version or direct CSV/WAV/NPY import is supported.

### Continuous recording and integrity

`capture.py` centralizes metadata validation, encoding, writing and reading. Metadata is limited to 65,536 bytes by the reader; the rate must be finite and positive, VREF must be greater than zero and at most 3.6 V, and the sample count must be a nonnegative integer (replay requires a nonempty interval). `Capture.read(start,count)` uses direct access to the stored ZIP member and validates lengths and sample ranges. `Capture.verify()` performs an explicit full CRC check. Random-access reads do not perform a full archive CRC on every operation, because that would defeat bounded-cost navigation and replay. Do not edit or replace a file while it is open.

The continuous recorder receives decoded raw blocks before display processing. A bounded disk queue (4,096 items) keeps the acquisition path from blocking on file writes. If storage cannot keep up, the recorder retains a marked prefix rather than silently dropping samples and joining discontinuous data. It first writes raw data to a `.partial` file in the destination directory. At STOP REC or acquisition termination, it drains the queue, records the actual sample count/completeness and finalizes a single ZIP archive. Archive writing uses a temporary file and CRC verification before atomic publication. RECORD uses a hard link on the same filesystem to avoid overwriting an existing file; a filesystem supporting hard links is required (for example ext4, NTFS or APFS). If finalization fails, the raw partial file is retained; it is not itself a valid G474 recording and automatic crash recovery is not implemented. Ensure sufficient disk space for temporary data and final archive.

## 14. G4S1 USB protocol

### Wire representation

USB CDC Full Speed transports a binary little-endian byte stream. A frame header is 20 bytes, described in Python by `struct.Struct('<4sIIII')`:

| Offset | Type | Field |
| ---: | --- | --- |
| 0 | 4 ASCII bytes | `G4S1` magic |
| 4 | uint32 | kind |
| 8 | uint32 | seq |
| 12 | uint32 | arg |
| 16 | uint32 | payload size in bytes |
| 20 | bytes | payload, exactly size bytes |

The maximum host-to-device payload is 1,596 bytes (1,584-byte codec plus 12-byte OUT_DATA prefix); maximum command frame is 1,616 bytes. The device-to-host raw digital DATA payload is 2,048 bytes, for a 2,068-byte frame. USB packet boundaries are not application frame boundaries. There is no application CRC: the USB link provides error detection and the application validates framing, size, sequence and codec structure. This protocol is distinct from the recording container.

### Host → device

| Kind | Command | arg | Payload | Reply |
| ---: | --- | --- | --- | --- |
| `0x100` | INFO | 0 | Empty | INFO: capacity fields |
| `0x101` | RUN | TIM2 divider + analog flag (bit 31) | Empty | START, or NACK |
| `0x102` | STOP | 0 | Empty | ACK; RX END after drain if active |
| `0x110` | OUT_CONFIG | 0 | `<III>` rate Hz, sample count, flags | ACK arg = effective TIM6 divider; seq = transfer ID |
| `0x111` | OUT_DATA | 0 | `<III>` transfer ID, sample offset, valid count + FOR/Delta | ACK arg = next offset |
| `0x112` | OUT_START | Transfer ID | Empty | ACK |
| `0x113` | OUT_STOP | 0 | Empty | ACK; retain complete resident table, invalidate incomplete upload/stream |
| `0x114` | OUT_RATE | Rate Hz | Empty | ACK arg = effective divider; complete stopped resident table only |
| `0x115` | STOP_ALL | 0 | Empty | ACK; stop RX, reset output |
| `0x116` | STATUS | 0 | Empty | STATUS_REPLY, packed arg |
| `0x117` | OUT_ABORT | Transfer ID | Empty | ACK; invalidate transfer and stop output |
| `0x118` | OUT_CREDIT | 0 | Empty | ACK: credit, output state and fault packed in arg |

OUT_CONFIG flags: bit 0 LOOP, bit 1 STREAM. Other flags are rejected. Buffered count is 1–4,096. Streamed one-shot count is 1–`UINT32_MAX-16384`; streamed loop requires count=0 (indefinite). All OUT_DATA blocks contain 1,024 valid samples except a final finite block, which may contain 1–1,024. Codec padding repeats the last sample; the device copies only valid_count. Transfer ID and cumulative offset are checked. Loop offsets wrap modulo 2^32. No RAW12 alternative is implemented.

### Device → host

| Kind | Name | seq | arg | Payload |
| ---: | --- | --- | --- | --- |
| 1 | START | 0 | Divider + analog flag | Empty |
| 2 | DATA | Block index | Divider + analog flag | 2,048 B raw packed digital |
| 3 | END | Next block index | END reason | Empty |
| 4 | REJECT | Reserved | — | Not emitted |
| 5 | INFO | Request echo | Resident/stream capacity | Empty |
| 6 | DATA_RLE | Block index | Divider + analog flag | 3–1,536 B digital RLE |
| 7 | DATA_FOR | Block index | Divider + analog flag | 48–1,584 B analog FOR/Delta |
| `0x200` | ACK | Request echo | Result or 0 | Empty |
| `0x201` | NACK | Request echo | Error code | Empty |
| `0x202` | OUT_EVENT | Reserved | — | Not emitted |
| `0x203` | STATUS_REPLY | Request echo | Packed state | Empty |

The host allows one pending RUN and associates START (seq=0) with it. Data frame sequences start at zero and must remain contiguous, with END carrying the next expected sequence number. Normal STOP drains already queued data before END; it does not imply preservation of a partially filled DMA half.

### Packed response arguments

| Response | Bits | Meaning |
| --- | --- | --- |
| INFO | 0–15 | Resident capacity, 4,096 |
| INFO | 16–31 | Stream capacity, 16,384 |
| STATUS | 0–7 | Output state |
| STATUS | 8–15 | RX state (0 idle, 1 running, 2 draining) |
| STATUS | 16 | Input selection (0 digital, 1 analog) |
| STATUS | 17 | Stream reservation active |
| STATUS | 24–31 | Output fault code |
| CREDIT | 0–15 | Free stream sample cells |
| CREDIT | 16–23 | Output state |
| CREDIT | 24–31 | Output fault code |

Output states: 0 Empty, 1 Loading, 2 Ready, 3 Playing, 4 Done, 5 Fault. DONE is observed through status polling, not an asynchronous event.

| NACK code | Meaning |
| ---: | --- |
| 1 | Invalid length |
| 2 | Invalid flags or unsupported command |
| 3 | Busy / interlock |
| 4 | Out of range |
| 5 | Invalid sequence or transfer ID |
| 6 | Invalid codec |
| 7 | Not ready |
| 8 | Insufficient stream credit (block not accepted) |

| END reason | Meaning |
| ---: | --- |
| 0 | Normal stop, including USER |
| 1 | DMA transfer error |
| 2 | Raw DMA overrun |
| 3 | USB queue overrun |
| 4 | DMA progress timeout |
| 5 | Command overflow |
| 6 | USB error or suspend |
| 7 | Reserved |
| 8 | ADC overrun |
| 9 | ADC start failure |
| 10 | ADC format error |

| Output fault | Meaning |
| ---: | --- |
| 0 | No fault |
| 1 | DMA transfer error |
| 2 | DAC DMA underrun (peripheral request not serviced) |
| 3 | DMA boundary interrupt missed or out of order |
| 4 | Stream underrun: USB/host refill too slow (next ring half incomplete) |

A stream underrun is not proof of a DAC hardware speed limit. It identifies exhausted buffering; it does not identify whether the bottleneck is disk, codec CPU time, USB latency, host scheduling or a combination.

### USB flow control

`logic_usb.c` implements a 2,048-byte command receive ring. It rearms the OUT endpoint only when at least 64 bytes are free; otherwise USB NAK provides backpressure. The cooperative command parser in `main.c` consumes at most 1,616 bytes and one complete command per iteration. Malformed magic/size or receive overflow stops both engines. Recover lost framing by resetting the board, not by sending arbitrary batches of requests. The host serial connection uses one reader and a single pending request; acquisition frames have a bounded 256-frame queue. The serial port's nominal 115200 baud setting is a CDC line-coding setting, not a measurement of USB Full Speed throughput.

## 15. Lifecycle, synchronization and fault handling

A fresh connection queries INFO, sends STOP_ALL, waits for RX to drain and discards residual acquisition frames before accepting a new operation. This prevents inheriting a previous session or resident output loop. The heartbeat sends STATUS approximately once per second; a five-second firmware lease from the most recent parsed command limits how long active output or a reserved stream can continue after a host failure. USB deconfiguration/suspend and generation changes also invalidate output.

| Action | RX effect | Output effect |
| --- | --- | --- |
| STOP | Stop and drain RX | No change |
| STOP OUTPUT | No change | Stop DAC; retain complete resident table, invalidate stream or incomplete upload |
| STOP ALL / Disconnect | Stop RX | Stop and invalidate output |
| USER button | Stop RX | Stop and invalidate output |
| Fault | End affected session as applicable | Stop DAC on output fault, report reason |

Output fault stops playback at DAC code zero and remains reported until an explicit stop or new configuration as applicable. There is no automatic restart or fallback rate. The firmware checks state and ownership independently of GUI button state. The host receive loop can wake on a local STOP request even when no new acquisition frame has arrived, and then drains the device response before another RUN. Control timeouts and sequence gaps are surfaced as errors. When necessary, reset the device and reconnect using matching firmware.

### LD2 status indication

LD2 uses a non-blocking timing pattern so that status indication does not stall the acquisition or output path. The USER button is used for STOP ALL rather than input-mode selection. No external LED is needed.

| State | LED pattern (one-second cycle except fault) |
| --- | --- |
| Idle | Off |
| Digital RX | One 100 ms pulse |
| Analog RX | Steady on |
| Output only | 500 ms on / 500 ms off |
| Digital RX + output | Two 100 ms pulses |
| Analog RX + output | Three 100 ms pulses |
| Fault | 100 ms on / 100 ms off |

## 16. Repository layout

```text
STM-G474_Signal_Swiss_Knife/
├── README.md
├── LICENSE.md
├── .gitignore
├── firmware/                       STM32CubeIDE project
│   ├── Core/Src/main.c              RX, parser, scheduling, interlock, LED/USER
│   ├── Core/Src/output.c            DAC/TIM6/DMA, resident and streamed output
│   ├── Core/Src/logic_usb.c         Native CDC transport and backpressure
│   ├── Core/Src/stm32g4xx_it.c      Interrupt handlers
│   ├── Core/Inc/adc_for.h           Analog lossless encoder/decoder
│   ├── Core/Inc/pack.h              Digital bit packing
│   ├── Core/Inc/rle.h               Digital RLE
│   ├── Core/Inc/output.h            Output API, flags, capacities
│   ├── Drivers/                    HAL, CMSIS and original licenses
│   ├── Middlewares/                STM32 USB Device Library
│   └── USB_Device/                 USB application and target configuration
├── host/
│   ├── g474_scope.py               GUI, trigger, acquisition, recorder, render/export
│   ├── device.py                   Shared USB connection and output transport
│   ├── signal_tools.py             Generator, FOR encoder, replay, FIR, FFT
│   ├── capture.py                  G474 reader/writer and validation
│   └── requirements.txt
└── tests/                          Regression tests, C model/stubs, synthetic fixture
```

The firmware sources and host modules are the implementation reference. This README is the consolidated user and developer documentation. The repository excludes local virtual environments, build output, Python caches, recordings and partial files through `.gitignore`. Keep the project metadata and original vendor license files under version control.

## 17. Validation and tests

### Reproducible software tests

With the virtual environment active and dependencies installed, run from the repository root. The C model requires a native C compiler; on Debian/Ubuntu install `build-essential`, and use Xvfb for headless Tk tests:

```bash
sudo apt install build-essential xvfb xauth
python host/g474_scope.py --self-test
python -m unittest discover -s tests -v
xvfb-run -a python tests/gui_smoke.py
xvfb-run -a python tests/gui_navigation.py
```

`test_signal_protocol.py` covers signal generation, FFT and protocol/codec behaviour; `test_stream.py` covers streaming, credit/refill, interlock and the C output model; `test_capture.py` checks the native file container; `test_downsample.py` exercises filtering, boundaries, duration and preparation. The Tk scripts exercise the acquisition path with a controlled serial peer, STOP without incoming frames, display/FFT/waterfall, offline navigation and exports.

The source release's recorded validation results are:

| Test | Result |
| --- | --- |
| Host self-test | 15/15 pass |
| Unit tests (including C model) | 27/27 pass |
| Tk smoke and navigation scripts | 2/2 pass |
| ARM Cortex-M4 compilation with Clang of `main.c` and `output.c` | Pass, individual object files |
| Full GNU ARM link and quantitative electrical qualification | No complete report included |

These 44 software checks cover host logic and the simulated output engine. Physical throughput and analog performance depend on the board and host. GitHub Actions automates the host regression suite.

The fixture generator creates a reproducible recording (102,400 samples at 10 kS/s by default):

```bash
python tests/make_stream_fixture.py stream_test.g474
```

It accepts `--blocks`, `--rate` and `--pattern tone|random`; the seeded random pattern provides a less compressible input for streaming tests.

### Troubleshooting

| Symptom | Check |
| --- | --- |
| Tk window does not open | Verify `python -m tkinter`, the selected venv and installed Tk system package |
| No USB device / permission denied | Check native data wiring, actual CDC device, serial permissions and matching firmware |
| G4S1 framing or reply error | Check the selected port and firmware, reset the board and reconnect |
| No triggered sweep | Check input, level/edge, sample rate, timebase and pretrigger; try Auto or Free |
| Clipped or distorted analog signal | Verify physical input range, reference, source impedance and external conditioning |
| Stream busy | Stop RX and wait for drain; or stop the active stream before RUN |
| Stream underrun | Check rate, compression and host load; use an explicit suitable downsampling factor or resident output |
| Replay rate/range rejection | Check Speed, D, interval, Gain, Offset and VREF; the host does not clip or slow the signal automatically |
| RECORD cannot finalize | Check available disk space, destination permissions and hard-link support; retain partial data |

## 18. Scope and limitations

The instrument uses one input and one analog output, with software triggering and digital replay through the DAC. Its FFT and waterfall provide amplitude spectra and snapshot history rather than calibrated harmonic measurements, gap-free STFT or phase-referenced Bode analysis. The ADC and DAC resolution is 12 bits; effective resolution and accuracy depend on the analog setup.

The design favors bounded memory, explicit rate and voltage choices, lossless transport and fail-stop behaviour over silent sample loss or automatic recovery. Practical acquisition and streaming rates depend on the signal, board and host, as discussed in Section 12.

## 19. Licensing, third-party components and references

### Licensing

The original source code and documentation of STM-G474 Signal Swiss Knife are released under the **MIT License**. See the [LICENSE](LICENSE) file in the repository root for the full license text.

Permission is granted to use, copy, modify, distribute and commercially exploit the original project code, subject to the conditions of the MIT License and preservation of the applicable copyright and permission notices.

### Third-party components

Bundled third-party components remain subject to their respective original licenses and copyright notices. The MIT License applies only to the original project material and does not supersede or replace third-party licensing terms.

The firmware includes ARM and STMicroelectronics components. Retain the original copyright notices, source headers and license files:

- **CMSIS:** [original license](firmware/Drivers/CMSIS/LICENSE.txt).
- **CMSIS Device STM32G4:** [original license](firmware/Drivers/CMSIS/Device/ST/STM32G4xx/LICENSE.txt).
- **STM32G4 HAL:** [original license](firmware/Drivers/STM32G4xx_HAL_Driver/LICENSE.txt).
- **STM32 USB Device Library:** `firmware/Middlewares/ST/STM32_USB_Device_Library/`; source headers reference ST Ultimate Liberty SLA0044 ([license terms](https://www.st.com/SLA0044)). Redistribution and use remain subject to the applicable STMicroelectronics license terms.

NumPy and pySerial are separately installed dependencies, not bundled Python libraries. Tkinter is supplied by the Python installation or operating system. Each dependency retains its own licensing terms.

The upstream license texts and copyright notices must be preserved.

### Disclaimer

This is an independent project and is not affiliated with, sponsored by or endorsed by STMicroelectronics, ARM or any other third-party organization.

All trademarks and registered trademarks belong to their respective owners.

The original project software and documentation are provided **"AS IS"**, without warranty of any kind, express or implied, as specified in the MIT License.

The instrument is intended for development, experimentation, education and general-purpose signal analysis. It is not a certified or calibrated measurement instrument and is not intended for safety-critical applications.

Users are responsible for verifying electrical compatibility, operating conditions and suitability for their intended applications.

### Hardware references

- STMicroelectronics [UM2505 — STM32 Nucleo-64 boards (MB1367)](https://www.st.com/resource/en/user_manual/um2505-stm32g4-nucleo64-boards-mb1367-stmicroelectronics.pdf): board connectors, pinout and power configuration.
- STMicroelectronics [RM0440 — STM32G4 Series reference manual](https://www.st.com/resource/en/reference_manual/dm00355726-stm32g4-series-advanced-arm-based-32-bit-mcus-stmicroelectronics.pdf): peripheral registers, DMA/DMAMUX, timers, ADC and DAC.
- STMicroelectronics [STM32G474 datasheet](https://www.st.com/resource/en/datasheet/stm32g474re.pdf): electrical conditions, conversion and settling specifications, absolute maximum ratings.