# esp_rspdx — native SDRplay RSPdx R2 front end

Native driver for the Tanmatsu's USB-A port. It implements the `sdr_source` interface used by
`main/radio.c`:

- USB host install, enumeration of `1df7:3060` (and the ROM/`3030`/`3050` PIDs), interface 0 claim.
- Upload of the MIT `msi2500-pps` firmware (6103 bytes) with `0x40/0x44`, reboot to RAM with
  `0x40/0x40`, wait for re-enumeration.
- MSi2500 register access `0x41` and XDATA reads `0x42`; MSi001 SPI tunnel through register 9.
- RSPdx-R2 init words (`reg8=0xEA80`, `reg5=0x0C`, `reg0=0x0200`, `reg2=0x4801`, MSi001
  `reg14=0`, `reg5=0x28BB8`).
- Tune: the 30 MHz – 1.766 GHz zero-IF plan (`rspdx_tune.c`), gain ladder, antenna A/B/C on the
  MCP23S18 expander, and `sdr_set_freq_correction()` ppm applied to the MSi001 PLL.
- Tune is incremental: the MSi001 shadow in `struct sdr_source` means a retune only writes the
  registers that changed, with register 2 (which starts the calibration) last and re-sent whenever
  0, 3 or 5 changed.
- Bulk IQ stream on endpoint `0x81`, alt 3: 8 x 16 kB URBs, `504_S8` at 2.304 MS/s, half-band
  decimation to 1.152 MS/s CU8 (or straight through at 2.304). Every 1024-byte block is checked
  for the firmware's `BVDB` stamp; a lost or short packet re-aligns the grid on the next stamp
  instead of leaving the stream wrong until a restart.
- `sdr_flush()` empties the ring, the half-built block and the transfers in flight without
  stopping the stream.

License: AGPL-3.0-only for this component. The protocol and sequences are ported from
libmirisdr-6 (GPL-2.0-or-later, Copyright (C) 2013 Miroslav Slugen and contributors); the
embedded firmware is msi2500-pps (MIT, Copyright (c) 2026 Bertold Van den Bergh), generated into
`src/fw_pps.c`.

## Third-party notices

### msi2500-pps — `src/fw_pps.c`

The firmware image uploaded to the MSi2500 is built from
https://github.com/BertoldVdb/msi2500-pps and is redistributed unmodified as a byte array:

    MIT License

    Copyright (c) 2026 Bertold Van den Bergh

    Permission is hereby granted, free of charge, to any person obtaining a copy
    of this software and associated documentation files (the "Software"), to deal
    in the Software without restriction, including without limitation the rights
    to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
    copies of the Software, and to permit persons to whom the Software is
    furnished to do so, subject to the following conditions:

    The above copyright notice and this permission notice shall be included in all
    copies or substantial portions of the Software.

    THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
    IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
    FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
    AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
    LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
    OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
    SOFTWARE.

### libmirisdr-6 — band plan, tuner sequences and power-up words

Ported from https://github.com/f4exb/libmirisdr-6, which is distributed under the GNU General
Public License version 2 or later:

    Copyright (C) 2013 Miroslav Slugen and contributors

    This program is free software; you can redistribute it and/or modify it under the terms of
    the GNU General Public License as published by the Free Software Foundation; either version 2
    of the License, or (at your option) any later version.

    This program is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY;
    without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
    See the GNU General Public License for more details.

GPL-2.0-or-later may be combined with this component's AGPL-3.0-only; the derived parts keep
their copyright notice, and the whole binary is distributed under the AGPL-3.0-only.
