# STM32-FIR-Filter

> Disclaimer: This README was generated with the help of AI and may contain mistakes. Please verify details against the source code and project files.

Real-time FIR (Finite Impulse Response) filtering on an STM32H5 Nucleo board, plus a small Python GUI to design FIR coefficients.

## What it does

- Samples an analog input with **ADC1** triggered by **TIM1**.
- Runs a **floating-point FIR** on each sample.
- Outputs the filtered signal through **DAC1 channel 2**.

The default firmware is set up for the **NUCLEO-H503RB** (STM32H503RBT6).

## Repo structure

- `firmware/` — STM32CubeIDE project (CubeMX `.ioc` + generated HAL project).
- `Filter-designer/` — Python/Tkinter GUI that designs FIR coefficients and prints a ready-to-paste C array.

## Hardware / IO (default)

- Board: **NUCLEO-H503RB**
- ADC input: **ADC1_INP1** (pin `PA1`)
- DAC output: **DAC1_OUT2** (pin `PA5`)

## How the firmware works

- **TIM1 TRGO (update event)** triggers a single ADC conversion.
- `HAL_ADC_ConvCpltCallback()` pushes samples into a ring buffer.
- The `while(1)` loop consumes buffered samples, applies the FIR, clamps to 12-bit, and writes to the DAC.

Key parameters live in `firmware/Core/Src/main.c`:

- `FIR_TAPS` — number of FIR taps
- `fir_coeffs[]` — filter coefficients
- `ADC_BUFFER_LEN` — ring buffer length

Tip: you can watch `adc_buffer_overruns` in the debugger; if it increments, the main loop can’t keep up.

## Build & flash (STM32CubeIDE)

1. Open **STM32CubeIDE**.
2. Import the project from `firmware/` (existing STM32CubeIDE project).
3. Build the `Debug` configuration.
4. Flash/run via the onboard ST-LINK.

If you change pinout/peripheral settings, edit `firmware/FIR-Filter.ioc` and let CubeMX regenerate.

## Designing / updating the FIR coefficients

The GUI generates coefficients using `scipy.signal.firwin` and also produces a C snippet that matches the firmware style.

1. Install Python deps:

	```bash
	python -m pip install -r Filter-designer/requirements.txt
	```

2. Run the designer:

	```bash
	python Filter-designer/FIR_Filter_Designer.py
	```

3. In the GUI, choose the filter type/order/cutoffs and copy the **C array** output.
4. Paste into `firmware/Core/Src/main.c`, replacing both `#define FIR_TAPS ...` (or the `FIR_TAPS` value) and `fir_coeffs[]`.

Notes:

- Keep `FIR_TAPS` in sync with the coefficient count.
- Coefficients are float literals with an `f` suffix.

## License

- The Python designer includes an MIT license header.
- The Cube/HAL content under `firmware/Drivers/` follows the corresponding STMicroelectronics license files included in that tree.

