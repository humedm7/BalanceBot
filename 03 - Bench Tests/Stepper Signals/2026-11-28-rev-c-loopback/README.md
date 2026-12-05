# Rev C STEP, DIR, and DIS loopback

USB-only test with the battery and motor-driver wiring disconnected. The runner verified the ESP32 filesystem was empty, then soft-reset MicroPython. Five jumpers connect the Nano outputs to separate sense inputs.

| Signal | Jumper | Result |
|---|---|---|
| Left STEP | D2 → D7 | 1,600 edges with DIR low and 1,600 with DIR high |
| Right STEP | D4 → D11 | 1,600 edges with DIR low and 1,600 with DIR high |
| Left DIR | D3 → D8 | Read back low and high |
| Right DIR | D5 → D9 | Read back low and high |
| Shared DIS | D6 → D10 | Read back high at program start, low during the enable checks, and high at the end |

The script sends identical 1,600-pulse trains at nominal 800 Hz. A hardware counter measures one sense input per repeat. The inactive channel read zero on every repeat, and both channels counted zero during the 250 ms idle checks. The first attempt picked up extra counts with the inactive STEP pin configured as an input. The passing run drove the inactive STEP output low during transmission.

The 4 µs pulse width was programmed in the RMT peripheral. This test verifies GPIO levels and pulse counts at the Nano pins. Driver reset-time behavior, pulse shape and motor response are outside this setup.

[Board result](board-result.json) · [Combined test script](../check_rev_c_signals.py)
