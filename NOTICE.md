# Notices

The code in this repository is MIT licensed (LICENSE), except as below.

## The RP2040 boot ROM

The core needs the chip's 16 KB boot ROM to start. It isn't in this repository or in `dist/rp2040.wasm`:
`scripts/fetch-bootrom.mjs` downloads the official image (raspberrypi/pico-bootrom-rp2040, release b2), and a host
hands it to the core at start-up. It comes under two licences:

- Most of it is BSD-3-Clause:

  > Copyright 2020 (c) 2020 Raspberry Pi (Trading) Ltd.
  >
  > Redistribution and use in source and binary forms, with or without modification, are permitted provided that the
  > following conditions are met:
  >
  > 1. Redistributions of source code must retain the above copyright notice, this list of conditions and the
  >    following disclaimer.
  > 2. Redistributions in binary form must reproduce the above copyright notice, this list of conditions and the
  >    following disclaimer in the documentation and/or other materials provided with the distribution.
  > 3. Neither the name of the copyright holder nor the names of its contributors may be used to endorse or promote
  >    products derived from this software without specific prior written permission.
  >
  > THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED
  > WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
  > PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT,
  > INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
  > SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
  > THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
  > ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

- Its floating-point library (`bootrom/mufplib.S`, `bootrom/mufplib-double.S`, © 2020 Mark Owen) is licensed by
  Raspberry Pi "solely on a Raspberry Pi RP2040 device", and by its author under GPLv2. Check those terms before you
  distribute a build with the ROM in it (`scripts/build.mjs --rom`).

## rp2040js

`tests/rp2040js/` runs the tests of [rp2040js](https://github.com/wokwi/rp2040js) against this core, and
`tests/rp2040js/adapted/` holds some of them rewritten for it:

> The MIT License (MIT) — Copyright (c) 2021 Uri Shaked

## MicroPython

`tests/fixtures/micropython.uf2` is the official MicroPython v1.29.0 build for the Pico
([micropython.org](https://micropython.org/download/RPI_PICO/)): MIT, © Damien P. George and contributors, with the
licences of what it bundles ([list](https://github.com/micropython/micropython/blob/master/LICENSE)).
