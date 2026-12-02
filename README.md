# OpenWrt on the Apple AirPort Time Capsule A1470

*Version française : [LISEZMOI.md](LISEZMOI.md).*

Linux (OpenWrt, kernel 6.18) on the 5th-generation AirPort Time Capsule (model A1470, 2013), booted **without a serial console**, with both BCM4360 Wi-Fi radios driven by a new free driver. Apple stopped updating this device in 2019; it now runs as a router.

> **Status, December 2026.** This first release (v0.1) covers the base system: the boot selector, OpenWrt with Ethernet, switch, USB, SATA, fans and LEDs. **The Wi-Fi driver is not in v0.1**; it comes in v0.2, see [Wi-Fi](#wi-fi). Tested on one A1470 only.

## Fixes in v0.1.2

If you built an image with v0.1 or v0.1.1, rebuild it with v0.1.2.

- **The `flash1` image built by following the guide did not boot.** The device tree describes the memory at `0x80000000`, but `construit.py` made the selector copy the kernel to `0x01000000`. The kernel then dies before any output: no fan, no Ethernet link. The unit stays recoverable: hold the reset button during the green blinking to start the Apple firmware. `construit.py` now reads the memory base from the device tree and computes the load address from it (`0x81000000`); a `--charge` value that contradicts the device tree is refused.
- **Hosts on two different LAN ports could not reach each other.** The boot loader leaves switch ports 0 to 4 protected (register page 0x00, offset 0x24), so they only talk to the CPU, and the `b53` driver never clears it. Each wired host still reached the router and the Wi-Fi. New kernel patch `721-net-dsa-b53-clear-protected-ports-on-Northstar.patch` (in `openwrt/a1470.patch`) clears it, as the Apple firmware does.

## What works

| Part | State |
|---|---|
| Boot | A small selector in the second flash bank starts OpenWrt by default; holding reset while the LED blinks green starts the untouched Apple firmware. No serial console, no soldering. |
| Ethernet, switch | WAN and three LAN ports; routing with NAT measured at 890 Mbit/s down and 821 Mbit/s up (1 Gbit/s fibre access) |
| Both CPU cores | Yes (Apple's firmware uses only one) |
| USB, SATA, fans, temperature, LEDs, reset button | Yes; the internal disk is seen, disk sharing is not set up |
| Wi-Fi 5 GHz and 2.4 GHz (v0.2, not in this release) | Working with our driver (v0.2): 802.11ac VHT80, WPA2/WPA3 and 802.11w; 575 to 609 Mbit/s each way to a phone at 1 m, the same as Apple's firmware at the same spot |

## What we found on the unit

Measured on the device, without a serial console (details in `docs/`, mostly in French):

- **The SoC is a Broadcom BCM53018**, not the BCM53019 listed online: two Cortex-A9 cores at 1 GHz, of which Apple's firmware uses only one. **256 MB of RAM**, not 512.
- **Flash**: a 32 MB Macronix MX25L25635 in a **WSON-8** package (a SOIC clip does not fit), five partitions: two identical Apple banks, an NVRAM, a configuration area, the boot loader.
- **The boot loader is a Broadcom CFE adapted by Apple**, and a bank is **not encrypted in flash**. It only checks an **Adler-32** sum, no signature: your own code can run without touching the boot loader.
- **Apple's ACPd daemon rewrites `flash0` from `flash1`** at start if the footer of `flash0` is invalid and the one of `flash1` valid. Hence the `flash1` image without a footer, and no `sysupgrade`.
- **No serial console pads were found** on the board: hence the selector, installed and tuned without a console.
- **The boot loader leaves the L2 cache on**: the first version of the selector, which copied Apple's firmware in RAM before jumping to it, blocked the Apple path. The Linux path served as the way out, and the emulator bench now detects this case.
- **SATA goes through an ASMedia ASM1061 controller on PCIe**, not the SoC. Both BCM4360 radios are on PCIe: `pcie0` is 5 GHz, `pcie1` 2.4 GHz. Their factory calibration (171 variables per radio) is in the NVRAM.
- **The SoC's internal thermal sensor reads 418 °C** (wrong); reliable temperatures come from the board's EMC1413 sensor.
- **Apple firmware 7.7.3 and 7.9.1**: same Wi-Fi microcode 840.1; 7.9.1 fixes NetBSD's network stack, not the flaws of Apple's Wi-Fi driver (CVE-2019-9501/9502).
- **Wi-Fi**: uplink throughput was capped at MCS 7 by the RX IQ calibration (two coefficients swapped and one sign inverted in our spec). Once fixed, the unit matches Apple's firmware.

## Wi-Fi

The two radios are Broadcom BCM4360 chips. No free Linux driver could run their "AC-PHY" until now: `b43` stops at older PHYs and `brcmfmac` does not cover this chip. This project extends `brcmsmac` (the in-kernel driver for older Broadcom SoftMAC chips) to the AC-PHY, written in a **clean room** from prose specifications: see [driver provenance](docs/publication/provenance.md). The chip's d11 microcode and init tables are never distributed: `a1470-fwcutter` extracts them, on first boot, from the Apple firmware stored in your own unit, like `b43-fwcutter` does for `b43`.

The same chip sits in the AirPort Extreme A1521, in Macs from about 2013 to 2015 and in several Northstar routers (RT-AC68U, R7000…). Reports are welcome; nothing outside the A1470 has been tried.

## Roadmap

### In progress

- **v0.2, the Wi-Fi driver.** It already runs both radios as access points on the author's unit. Before publishing: build the Wi-Fi package with its install steps, pin the package by its SHA-256 (today the service loads kernel modules from the first USB stick that carries a package, which a person with physical access could abuse), and make the driver's tuned settings its defaults.
- **Security of the driver.** A version instrumented with UBSan has run on the unit with no report. Still to do: fuzzing of the receive path (A-MSDU de-aggregation, descriptor and length parsing) with libFuzzer on a PC, then a session of malformed frames over the air, and KFENCE in the next image.
- **CPU load.** At full Wi-Fi uplink, the core that serves the radios is about 90 % busy; zero-copy reception is written and being evaluated. Wired routing at 890 Mbit/s keeps the other core at 95 to 98 %.

### Missing

- **DFS channels (52 to 140)**: radar detection is written, transmission on these channels is not enabled; the 5 GHz access point uses channels 36 to 48.
- **Country rules other than the EU** table, and any measurement of radiated power.
- **The internal disk**: seen by Linux, but no file sharing or Time Machine service yet.
- **A web interface** (LuCI is not in the image, to keep it small) and **ready-made images**: everything is built from source.
- **A more robust boot**: a selector isolated in its own flash block and a hardware watchdog with a boot counter that falls back automatically.
- **Other units and firmware versions**: only one A1470 with Apple firmware 7.7.3 has been tried.
- **Unused hardware**: the current sensor and the accelerometer on I2C have no driver; the SoC's own thermal sensor reads a wrong value.

### Next steps

- **Upstream**: the A1470 board support (Ethernet) to OpenWrt first, then `a1470-fwcutter`, then the AC-PHY to Linux (`linux-wireless`), which will need the clean-room specifications to be published.
- **Other BCM4360 devices** (AirPort Extreme A1521, Macs of 2013 to 2015, Northstar routers): the driver itself is generic, but it needs the chip's init tables from a firmware the user owns.
- **A free d11 microcode**, the last closed piece of the Wi-Fi chain, as a long-term goal.

## Install

Read [docs/install.md](docs/install.md) entirely first. In short: enable SSH on the Apple firmware, back up the whole flash, build the image, write the second bank, then flip the last 8 bytes of the first bank. Expect an afternoon.

**Risks.** You write the flash of a device with no serial console. Until the final switch the Apple firmware stays untouched and the tools read back every write and stop at the first mismatch; after it, each path is the other's fallback, but while the selector itself is being written there is none: a power cut at the wrong moment, or ignoring a rule of the guide, can leave the unit needing an SPI programmer (WSON-8 package). No warranty.

**Radio rules.** The Wi-Fi driver is set for the European Union (country table "EU"), channels 1 to 13 and 36 to 48, never louder than Apple's firmware. Outside the EU, check your local rules first.

## Layout

| Path | Content |
|---|---|
| `openwrt/a1470.patch`, `openwrt/BASE` | everything added to OpenWrt (board, device tree, image, kernel fixes), against the OpenWrt commit in `BASE` |
| `openwrt/feed/` (v0.2) | packages of this port: Wi-Fi driver, `a1470-fwcutter` |
| `outillage/selecteur/` | the boot selector (ARM assembly), its image builder and an emulator bench |
| `outillage/openwrt/` | build container, configuration seed, files added to the image |
| `bin/` | build and install helpers |
| `docs/` | decisions (`adr/`), research notes and guides, mostly in French |

## About

Personal learning project by **Amdbs2**, written with Claude Code (Anthropic). Licences: [LICENSE](LICENSE). Security reports: [SECURITY.md](SECURITY.md). Contributions: [CONTRIBUTING.md](CONTRIBUTING.md).

AirPort and Time Capsule are trademarks of Apple Inc. This project is not affiliated with Apple or Broadcom.
