# Notices

The code in this repository is MIT licensed (LICENSE), except as below.

## The RP2040 boot ROM

`dist/bootrom-b2.bin` is the RP2040's boot ROM: the official image from
[raspberrypi/pico-bootrom-rp2040](https://github.com/raspberrypi/pico-bootrom-rp2040), release b2, whose source is
there at tag b2 (`scripts/fetch-bootrom.mjs` checks the file against the release). It is kept apart from the core,
which loads it at start-up, and it comes under two licences:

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

- Its floating-point library (`bootrom/mufplib.S` and `bootrom/mufplib-double.S`, © 2020 Mark Owen) is licensed by
  Raspberry Pi for use on an RP2040 device, and by its author under the GNU General Public License v2, under which
  it is distributed here. Its source is at
  https://github.com/raspberrypi/pico-bootrom-rp2040/tree/b2/bootrom.

## rp2040js

`tests/rp2040js/` runs the tests of [rp2040js](https://github.com/wokwi/rp2040js) against this core, and
`tests/rp2040js/adapted/` holds some of them rewritten for it:

> The MIT License (MIT) — Copyright (c) 2021 Uri Shaked

## MicroPython

`tests/fixtures/micropython.uf2` is the official MicroPython v1.29.0 build for the Pico
([micropython.org](https://micropython.org/download/RPI_PICO/)): MIT, © Damien P. George and contributors, with the
licences of what it bundles ([list](https://github.com/micropython/micropython/blob/master/LICENSE)).
