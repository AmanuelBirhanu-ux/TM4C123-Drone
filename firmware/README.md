# Firmware

This directory contains the project firmware source, FreeRTOS configuration,
and the MIT-licensed FreeRTOS kernel files used by the build.

## Build dependency

The firmware also requires TI TivaWare DriverLib, TI startup/linker support,
and the ARM GNU toolchain. TI-owned source is not included because its license
restricts redistribution. Obtain the files from TI and install them locally
under `firmware/lib` and `firmware/src` as expected by the Makefile. The local
vendor paths are ignored by Git; do not commit them.

From the repository root, build with:

```powershell
make -C firmware/src all
```

Generated outputs are written to `firmware/src/gcc` and ignored by Git. This
public source snapshot is not independently buildable until the required TI
files are installed locally.