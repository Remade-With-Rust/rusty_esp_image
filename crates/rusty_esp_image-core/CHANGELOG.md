# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

## [0.1.4](https://github.com/Remade-With-Rust/rusty_esp_image/compare/rusty_esp_image-core-v0.1.3...rusty_esp_image-core-v0.1.4) - 2026-12-31

### Fixed

- a YUYV crop that starts inside a pair is refused
- a slot under two bytes is too small, not a panic

### Other

- pie-s3 builds for the ESP32-S3
- rusty_jpeg 0.5.3; the capture firmware takes published crates
- max_bytes holds every picture; the crate declares the Rust it needs
- a stuffed FF 00 no longer leaves the word loop
- the word loop has the registers to itself, four words a trip
- ask whether ring and slot share their words before copying the head
- with pie-s3 the padding search stays behind the vector seam
- say what encode does with RGB and Gray8 now
- a register table is written in one frame
- RGB to Y'CbCr in four products, not nine
- a Gray8 row is handed over whole
- the pattern doubles itself down the frame
- a colour bar is a run, not a decision per pixel
- a register write builds its bytes once
- padding is zeros, sixteen of them in one test
- the ends of a run are not read twice either
- the end-of-image walk sleeps while there is nothing to see
- a stuffed FF 00 is one step, not two trips round the loop
- copy a run while it is searched, one pass instead of two
- look for FF four bytes at a time

## [0.1.3](https://github.com/Remade-With-Rust/rusty_esp_image/compare/rusty_esp_image-core-v0.1.2...rusty_esp_image-core-v0.1.3) - 2026-11-29

### Other

- bump rusty_esp_core to 0.1.5 ([#5](https://github.com/Remade-With-Rust/rusty_esp_image/pull/5))
- bump rusty_jpeg to 0.4.12 ([#6](https://github.com/Remade-With-Rust/rusty_esp_image/pull/6))
