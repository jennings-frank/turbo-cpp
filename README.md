# TURBO-CPP 3.0 // Shrike-Fi Edition

**A Self-Contained 1992 Borland Turbo C++ 3.0 DOS IDE & Hardware Bridge for the Vicharak Shrike-Fi (ESP32-S3 + Renesas ForgeFPGA)**

TURBO-CPP transforms the Vicharak Shrike-Fi dual-silicon board into a pocket-sized, wireless 1990s DOS C/C++ workstation. At boot, the ESP32-S3 configures the onboard **Renesas ForgeFPGA (`SLG47910V`)** with a **PicoRV32 RISC-V soft-core**, broadcasts a Wi-Fi Access Point (`TURBO-CPP`) with optional upstream STA + NAPT internet bridging, and serves the iconic royal-blue Borland Turbo C++ 3.0 IDE directly to your browser—complete with MS-DOS cold-boot POST, syntax highlighting, syntax/semantic error checking, BGI graphics canvas, WebAudio PC-speaker synthesis, and live SPI register access.

---

## Overview & The Nostalgic Factor

![Turbo CPP screenshot](tcpp.png)

For an entire generation of engineers in the early 1990s, learning to program meant launching `TC.EXE` in MS-DOS and staring at that unmistakable royal-blue editor (`#0000AA`), yellow and white syntax highlights, double-line box borders, and cyan message panes. You wrote `void main()`, hit compile, dropped straight into the black `C:\TC\BIN>` DOS User Screen, and poked hardware ports directly without layers of OS abstractions standing in the way.

**TURBO-CPP** brings that exact workflow to modern **MCU + FPGA** hardware:

* **MS-DOS 6.22 + `TC.EXE` Boot Sequence:** Opens with a nostalgic DOS memory check and Shrike-Fi SPI driver initialization before launching the Borland TUI.
* **Authentic Borland TUI with Modern Polish:** Features single-pass C/C++ syntax highlighting, a docked cyan Message/Watch pane, toggleable line-number gutter (`Alt+L`), red error-line highlighting with automatic cursor jump, subtle VGA scanlines (`CRT`), and synthesized WebAudio keyclicks, floppy-drive seek chirps, and square-wave `sound()` output.
* **Direct Dual-Silicon Hardware Access:** Write standard C/C++ loops, structs, classes, and pointers on the ESP32-S3 while reading and writing memory-mapped registers (`0x00`–`0x0F`) inside the ForgeFPGA fabric over SPI in real time.

---

## System Architecture

```text
+-------------------------+     Wi-Fi / WebSockets     +--------------------------+
|   Browser Borland IDE   | <========================> |         ESP32-S3         |
|  - Royal Blue TUI       |    [http://192.168.42.1](http://192.168.42.1)     |  - SoftAP ("TURBO-CPP")  |
|  - Syntax Validator     |                            |  - Mini-C/C++ Engine     |
|  - DOS User Screen      |                            |  - LittleFS (.CPP Files) |
|  - WebAudio PC Speaker  |                            +------------+-------------+
+-------------------------+                                         |
                                                             Internal SPI Bus
                                                            (16-bit RW Frames)
                                                                    |
                                                       +------------v-------------+
                                                       |    Renesas ForgeFPGA     |
                                                       |       (SLG47910V)        |
                                                       |  - PicoRV32 RISC-V Core  |
                                                       |  - 16 Regs (0x00 - 0x0F) |
                                                       +--------------------------+
```

---

## Key Features

### Borland Turbo C++ 3.0 Web IDE
* **Single-Pass Syntax Highlighter:** Crisp white keywords, green `#include` preprocessor directives, cyan strings, magenta numbers, and italic gray comments.
* **Compile-Time Syntax & Semantic Validator (`Alt+C`):** Performs delimiter balance checks, function header validation, and a dry-run body pass to catch missing semicolons (`;`), undefined variables/functions, and malformed loops—highlighting the exact error line in red and jumping your cursor directly to it.
* **Black DOS User Screen (`Alt+R` / `Alt+U`):** Full-screen `C:\TC\BIN>` console supporting live `printf()` formatting (`%d`, `%i`, `%x`, `%X`, `%c`, `%s`), C++ `cout << ... << endl`, and interactive `scanf("%d", &var)` input prompts.
* **Flash File Persistence (`Alt+S` / `Alt+O`):** Save and load `.CPP`, `.C`, `.H`, `.HPP`, and `.PRJ` files on the ESP32-S3's LittleFS flash partition, accompanied by synthesized floppy-disk seek audio.
* **Browser-Safe Shortcuts:** Mapped to `Alt + Letter` combinations so browser hotkeys (`F1`, `F3`, `F10`, `Ctrl+W`) never interfere with IDE actions.

### Supported C/C++ Subset & Hardware API
* **Data Types, OOP & Memory:** `int`, `long`, `char`, `bool` (`true`/`false`), `void`, `const`, `enum`, `struct`, `class` (with constructors and methods), `new` / `delete`, pointers (`*`), address-of (`&`), member access (`.` and `->`), `sizeof`, 1D arrays (`int notes[5] = {...};`), local block scoping, and user-defined functions with parameters and `return`.
* **Operators & Control Flow:** Arithmetic (`+`, `-`, `*`, `/`, `%`), ternary (`? :`), bitwise (`&`, `|`, `^`, `~`, `<<`, `>>`), logical (`&&`, `||`, `!`), compound assignments (`=`, `+=`, `-=`, `*=`, `/=`, `%=`, `&=`, `|=`, `^=`, `<<=`, `>>=`), prefix/postfix increment/decrement (`++`, `--`), `if / else`, `switch / case / default`, `for`, `while`, `do-while`, `continue`, and `break`.
* **BGI `<graphics.h>`, Shrike-Fi & Classic DOS Functions:**
  * `initgraph()`, `closegraph()`, `cleardevice()`, `setcolor()`, `setfillstyle()`, `line()`, `rectangle()`, `bar()`, `circle()`, `ellipse()`, `putpixel()`, `outtextxy()`, and mouse helpers `mousex()`, `mousey()`, `mouseclick()`.
  * `fpga_poke(addr, val)` / `fpga_peek(addr)`: Read/write ForgeFPGA registers `0x00`–`0x0F` over SPI.
  * `fpga_xfer(byte)`: Raw SPI byte exchange with the FPGA fabric.
  * `outportb(gpio, state)` / `inportb(gpio)`: Digital I/O on ESP32-S3 pins.
  * `clrscr()`, `textcolor(color)`, `delay(ms)`, `sound(freq)`, `nosound()`, `kbhit()`, `getch()`, `millis()`, `rand()`, `abs(x)`.

---

## Hardware & Software Requirements

* **Board:** Vicharak Shrike-Fi (ESP32-S3 + Renesas SLG47910V ForgeFPGA)
* **Cable:** USB-C data cable (or USB-C OTG adapter for flashing via Android/ArduinoDroid)
* **FPGA Bitstream:** `shrike_picorv32.bin` from Vicharak's official `vicharak-in/shrike` repository
* **Arduino Libraries:**
  * `Shrike` (Vicharak ShrikeFlash library)
  * `ESP_Async_WebServer` (ESP32 Arduino Core 3.x compatible)
  * `Async_TCP`
  * Built-in ESP32 libraries: `WiFi`, `SPI`, `LittleFS`

> **Library Note:** Ensure only `ESP_Async_WebServer` and `Async_TCP` (with underscores) are installed in your Arduino libraries folder to avoid header collisions on ESP32 Core 3.x.

---

## Setup & Installation

### 1. Generate `bitstream.h`
1. Obtain `shrike_picorv32.bin` from `github.com/vicharak-in/shrike` (under `examples/picorv32/`).
2. Convert the binary into a C byte array saved as `bitstream.h` in the same folder as `TURBO_CPP.ino`:

```cpp
#pragma once
#include <Arduino.h>

const uint8_t shrike_picorv32_bin[] PROGMEM = {
  // 0xXX, 0xXX, ...
};

const size_t shrike_picorv32_bin_len = sizeof(shrike_picorv32_bin);
```

### 2. Flash the Shrike-Fi
1. Select **`ESP32S3 Dev Module`** (`4MB` Flash) in Arduino IDE or ArduinoDroid.
2. Connect your USB cable to the **UART** USB-C port on the Shrike-Fi.
3. Compile and upload `TURBO_CPP.ino`.
   * *If auto-reset does not trigger:* Hold **BOOT**, press and release **RESET**, then release **BOOT** and upload.

---

## Getting Started

1. **Connect to Wi-Fi:** Join the **`TURBO-CPP`** hotspot using password **`12345678`**.
2. **Launch the IDE:** Open **`http://192.168.42.1`** in your browser.
3. **Explore Built-In Demos:** Click **`≡`** in the top-left menu bar to load:
   * **Demo: FPGA Bus Sweep** (`fpga_poke` / `fpga_peek` across registers `0x00`–`0x07`)
   * **Demo: Project Euler #1** (C++ `cout` loop benchmark)
   * **Demo: PC Speaker Synth** (`sound()` / `nosound()` square-wave melody)
   * **Demo: Interactive `scanf()`** (live user input from the DOS console)

---

## Keyboard Shortcuts

| Shortcut | Action | Description |
| :--- | :--- | :--- |
| **`Alt + C`** | Compile | Runs syntax & semantic checks and opens the Borland Compile dialog. |
| **`Alt + R`** | Run | Compiles, switches to the black DOS User Screen, and executes `main()`. |
| **`Alt + U`** | User Screen | Toggles the `C:\TC\BIN>` DOS output console. |
| **`Alt + S`** | Save | Saves the active `.CPP` file to LittleFS flash. |
| **`Alt + O`** | Open | Lists and loads saved `.CPP` files from LittleFS flash. |
| **`Alt + N`** | New | Clears the editor and starts a fresh `NONAME00.CPP` template. |
| **`Alt + G`** | Inspect Regs | Dumps live hex values from ForgeFPGA registers `0x00`–`0x0F`. |
| **`Alt + L`** | Line Numbers | Toggles the left-hand line-number gutter. |
| **`Alt + F`** | Fullscreen | Expands the IDE to fill the entire display. |
| **`Alt + H`** | Help | Displays version info and shortcut reference. |
| **`Esc`** | Back / Close | Closes modal dialogs or returns from the DOS User Screen to the editor. |

---

## Example Program: FPGA Register Sweep

```cpp
#include <stdio.h>
#include <dos.h>
#include <shrike.h>

void main() {
    int i, val;
    clrscr();
    printf("BORLAND TURBO C++ 3.0 // SHRIKE-FI\n");
    printf("==================================\n");
    for (i = 0; i < 8; i++) {
        val = (i + 1) * 17;
        fpga_poke(i, val);
        printf("FPGA REG[0x%02X] -> 0x%02X (%d)\n", i, fpga_peek(i), val);
        delay(80);
    }
    printf("\nDone! Press ESC to return to IDE.");
}
```

---

## License

Released under the **MIT License**.
