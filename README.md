# HISPEC Fiber Switcher

[![TeamCity](https://img.shields.io/github/checks-status/COO-Utilities/hispec-fiber-switcher/main?label=TeamCity)](http://plum.caltech.edu:8112/buildConfiguration/CooUtilities_hispec_fiber_switcher) [![version](https://img.shields.io/github/v/tag/COO-Utilities/hispec-fiber-switcher?sort=semver&label=version)](https://github.com/COO-Utilities/hispec-fiber-switcher/tags) ![python](https://img.shields.io/badge/python-%E2%89%A53.10-blue) <!-- teamcity-status -->

A Python driver for the fiber-optic port switcher PLC used by HISPEC. The
switcher routes a fiber between a 13-position "Port A" selector and a
5-position "Port B" selector and inserts/retracts the connector at
whichever position is currently selected.

The PLC acts as a TCP *server*; this driver is the TCP *client*. Commands
are fixed-format ASCII hex strings documented by the vendor. Every command
this driver sends was checked byte-for-byte against the vendor's worked
examples.

## Installation

```bash
pip install .
```

For development:

```bash
pip install -e ".[dev]"
python -m pytest
```

## Usage

```python
from fiber_switcher import FiberSwitcher

switcher = FiberSwitcher()
switcher.connect("192.168.0.183", 9001)  # first unit; second unit uses a different port
try:
    switcher.home()  # always do this once after PLC power-on
    switcher.set_target_positions(port_a=5, port_b=2)
    switcher.move_to_target()
    switcher.insert_fiber()

    status = switcher.read_status()
    print(status)
finally:
    switcher.disconnect()
```

Or as a context manager:

```python
with FiberSwitcher() as switcher:
    switcher.connect("192.168.0.183", 9001)
    switcher.home()
```

## Implementation

The switcher's PLC speaks the Mitsubishi MELSEC MC protocol (3E frame,
ASCII) over TCP. This driver delegates protocol framing, device addressing, and error decoding to [`pymcprotocol`](https://pypi.org/project/pymcprotocol/)'s `Type3E` client.
Errors from the PLC (bad device, bad value, unsupported command, etc.)
surface directly as `pymcprotocol.mcprotocolerror.MCProtocolError` (which
carries the PLC's own error code) or `UnsupportedComandError`, rather than
a generic exception.
