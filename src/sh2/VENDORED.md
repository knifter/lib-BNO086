# Vendored: CEVA SH-2 sensor hub driver

Source: https://github.com/ceva-dsp/sh2
Commit: b514b1e2586ddc195e553dac89fc94c637b25298 (release v1.4.0, 2023-09-14)
License: Apache License 2.0 (see `LICENSE-2.0.txt`, `NOTICE.txt` and the file headers)

The `.c` / `.h` files in this directory are copied from upstream, so they can
be diffed against a newer release. `README.md` was renamed to `README-CEVA.md`;
`VENDORED.md` and `LICENSE-2.0.txt` were added.

## Local changes

One patch, marked `[lib-BNO086 patch]`:

- `sh2.c`, `opProcess()`: upstream operations have no timeout (`timeout_us = 0`
  means "wait forever"), so a hub that stops answering hangs every blocking
  call. Operations without their own timeout now use
  `SH2_DEFAULT_OP_TIMEOUT_US` (default 1 s) and return `SH2_ERR_TIMEOUT`.
  Define it as `0` (build flag) to restore upstream behaviour.

The upstream headers have no `extern "C"` guards; `BNO086_Core.h` wraps the includes.

Compile-time limits live in `sh2_hal.h` (`SH2_HAL_MAX_TRANSFER_IN` = 1024,
`SH2_HAL_MAX_TRANSFER_OUT` = 128). The driver keeps a single global instance
(`_sh2` in `sh2.c`, one SHTP instance in `shtp.c`): one BNO08x per program.
