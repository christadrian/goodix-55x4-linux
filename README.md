# Goodix 55x4 Fingerprint Driver for Linux

[![CI](https://github.com/GuNanOvO/goodix-55x4-linux/actions/workflows/build.yml/badge.svg)](https://github.com/GuNanOvO/goodix-55x4-linux/actions/workflows/build.yml)

Linux driver for the Goodix 55x4 series fingerprint sensors — the `27c6:55a4` / `27c6:55b4` USB modules found in many Lenovo ThinkBook, ThinkPad, IdeaPad, and DIY modules.

Built on the work of [TheWeirdDev/libfprint](https://github.com/TheWeirdDev/libfprint), [jedbillyb/libfprint](https://github.com/jedbillyb/libfprint/tree/goodix-55b4-fixes), and [mpi3d/goodix-fp-dump](https://github.com/mpi3d/goodix-fp-dump).

[中文文档](docs/README_CN.md) · [Build Guide](docs/BUILDING.md) · [Technical Details](docs/TECHNICAL.md) · [Security](docs/SECURITY.md) · [RE Notes](docs/RE_NOTES.md)

---

## The Problem

Goodix does not provide Linux drivers. Their sensors ship firmware configured for Windows-only use (Intel SGX-based PSK provisioning, Windows Biometric Driver Interface). The distribution libfprint used during this adaptation did not support the 55x4 family; this repository supplies the experimental community driver.

## The Solution

This driver replaces the system libfprint with a patched build that:

| Capability | Detail |
|------------|--------|
| **Hardware detection** | Recognizes sensors by USB ID (`27c6:55a4`, `27c6:55b4`) |
| **Firmware acceptance** | Accepts `GF32*_RTSEC_APP_*` variants (`10041`, `10056`, and stock Lenovo `10062`/`10063` without flashing firmware) |
| **PSK auto-provision** | Detects Windows-provisioned sensors and writes the community key on first use. No manual PSK step needed. |
| **OTP & Windows FDT flow** | Decodes per-sensor OTP calibration, uses live manual FDT thresholds, and applies ridge/valley quality gates |
| **Status ring LED** | Turns the sensor status LED (`0xae`) on while waiting for a finger and off on sleep/close |
| **SIGFM matching** | Local contrast normalization and mutual nearest-neighbor SIFT matching (`40` enroll presses) |
| **TLS cipher & handshake fix** | Works with OpenSSL 3.x+ (`PSK:@SECLEVEL=0`) and skips `0xd4` on firmware `>= 10060` |
| **Distro & OpenCV support** | Automates Debian/Ubuntu and Arch/CachyOS setup (`opencv4`, `opencv5`, or `opencv`) |
| **Dual-boot safe** | Optional systemd service auto-calibrates PSK when switching from Windows to Linux |

## Supported Hardware

| USB ID | Chip / Firmware | Tested On |
|--------|-----------------|-----------|
| `27c6:55a4` | GF3208 / GF3268, `GF3208` / `GF3268_RTSEC_APP_10063` (stock Lenovo, no flash) | CachyOS (Arch Linux), Lenovo ThinkBook 15 G2 ITL (`20VE`) |
| `27c6:55a4` | GF3208 / GF3268, `GF3268_RTSEC_APP_10041` | Debian forky/sid, Lenovo ThinkBook 16 G4+ IAP |
| `27c6:55b4` | GF3268, `GF3268_RTSEC_APP_10056` | Void Linux, Lenovo IdeaPad Flex 5 |
| `27c6:5584` | GF3268 | Not enabled; awaiting confirmation |

## Install

### Quick: Pre-built .deb

> **Note:** Release artifacts are automatically built by GitHub Actions and are **not GPG-signed**. For production or security-sensitive environments, consider building from source. SHA256 checksums are provided on the release page for verification.

```bash
# Download the ubuntu-24.04 .deb and SHA256SUMS from the same release first.
sha256sum -c SHA256SUMS  # verify integrity
sudo dpkg -i goodix-gf32xx-driver_*.deb
sudo apt install --fix-broken -y   # pull missing deps if any
```

Download assets from [Releases](https://github.com/GuNanOvO/goodix-55x4-linux/releases). CI builds for Ubuntu 24.04 only. Use source builds on Debian, Arch, or other distributions. The .deb contains the runtime library; it does not replace distribution development headers or GIR files.

### From Source

```bash
git clone https://github.com/christadrian/goodix-55x4-linux.git
cd goodix-55x4-linux
sudo ./tools/install.sh
```

The install script supports **Debian/Ubuntu** (`apt`) and **Arch/CachyOS** (`pacman`), handles dependencies, builds the driver (`opencv4`/`opencv5`/`opencv`), and installs udev rules. It also installs the optional PSK helper without enabling it. The driver already provisions PSK on activation. To opt into the boot helper, run `sudo env INSTALL_PSK_SERVICE=1 ./tools/install.sh`.

> **Arch/CachyOS note:** If `/usr/local/bin/python3` points to a custom Python without `distutils`, invoke `sudo env "PATH=/usr/bin:$PATH" ./tools/install.sh` so `g-ir-scanner` uses `/usr/bin/python3`.

See [BUILDING.md](docs/BUILDING.md) for manual steps and Arch Linux instructions.

### Legacy Firmware Flash (Optional — Pre-10062 Only)

> **Note:** Sensors already on Lenovo universal firmware (`10062` / `10063`, e.g., `GF3208_RTSEC_APP_10063` / `GF3268_RTSEC_APP_10063`) work **out of the box without flashing firmware**. Only older incompatible firmware revisions require flashing community `10041` firmware via [mpi3d/goodix-fp-dump](https://github.com/mpi3d/goodix-fp-dump).

> **Warning:** The firmware flashing tool runs third-party Python code with root privileges via USB. Review the source at [mpi3d/goodix-fp-dump](https://github.com/mpi3d/goodix-fp-dump) before execution. The tool backs up your current firmware automatically before flashing.

```bash
git clone --recurse-submodules https://github.com/mpi3d/goodix-fp-dump.git
cd goodix-fp-dump
python3 -m venv .venv && source .venv/bin/activate
pip install pyusb crcmod python-periphery spidev
sudo systemctl stop fprintd
python3 -c "import driver_55x4; driver_55x4.main(0x55a4)"
sudo systemctl start fprintd
```

The tool backs up your current firmware before flashing. After this one-time step, the PSK auto-provision handles all future scenarios.

## Usage

```bash
# Install fprintd if missing
sudo apt install -y fprintd libpam-fprintd

# Enroll a finger
fprintd-enroll -f right-index-finger $USER

# Verify
fprintd-verify $USER
#   verify-match     → correct finger
#   verify-no-match  → wrong finger (expected)

# Enable system-wide fingerprint auth (sudo / login / lockscreen)
sudo pam-auth-update
# Check "Fingerprint authentication" → OK
```

On KDE, the lock screen uses a separate `kde-fingerprint` PAM stack. Keep its `kde` password stack separate to avoid duplicate device claims. Settings in `common-auth` do not automatically control the dedicated fingerprint stack.

## What the Source Installer Installs

| File | Purpose |
|------|---------|
| `/usr/lib/x86_64-linux-gnu/libfprint-2.so*` | Patched libfprint with goodixtls55x4 driver |
| `/etc/udev/rules.d/99-goodix-fp.rules` | USB device permissions (`0660`, group `plugdev`, for `27c6:55a4`/`55b4`) |
| `/usr/local/bin/goodix-psk-autofix` | PSK detection and auto-repair script |
| `/etc/systemd/system/goodix-psk-autofix.service` | Optional; runs before `fprintd.service` when explicitly enabled |

## Dual-Boot

Switching between Windows and Linux rewrites the PSK. This driver handles it automatically:

```
First fingerprint activation after boot
  → driver reads sensor PSK hash
  → mismatch? driver writes the community key
  → TLS connection and fingerprint capture start
```

The optional boot helper performs this check earlier and verifies the written hash. Windows may provision its own PSK again when it uses the sensor.

## Troubleshooting

### "failed to claim device: The device has already been opened"

Another process has the device locked. Usually fprintd itself.

```bash
sudo systemctl restart fprintd
```

### fprintd-list shows no device

Check USB visibility:

```bash
lsusb -d 27c6:
# Expected: "Shenzhen Goodix Technology Co.,Ltd. Goodix FingerPrint Device"
```

If the device is visible but fprintd doesn't see it, the udev rules may not be loaded:

```bash
sudo udevadm control --reload-rules && sudo udevadm trigger
```

### Enroll hangs / no finger detection

Some hardware revisions don't fire the finger-down interrupt reliably. Workaround: run the [goodix-fp-dump](https://github.com/mpi3d/goodix-fp-dump) `run_55a4.py` script to verify the sensor can capture images. If Python works but fprintd doesn't, the sensor may need a different FDT threshold — open an issue.

### "Device reported an error: Cannot run while suspended"

The sensor overheated or timed out. Wait 30 seconds and retry.

## Modifications

This driver is built on `TheWeirdDev/libfprint` (`55b4-experimental`) and combines upstream community improvements:

- PSK auto-reprovision (write white-box PSK on mismatch, skip on match) and PSK write framing fix
- Firmware family matching (`GF32*_RTSEC_APP_*`) with automatic TLS `0xd4` skip on `>= 10060`
- OTP calibration decoding, live manual FDT thresholds, ridge/valley quality gates, and Realtek sleep teardown for `10062`/`10063` sensors
- Status LED (`0xae`) control (on during active waiting, off on sleep/deinit) + safe USB read-loop cancellation on close
- OpenSSL 3.x+ `PSK:@SECLEVEL=0` cipher enablement
- SIGFM local contrast normalization, mutual nearest-neighbor matching, and clean enroll / print serialization fixes
- OpenCV 4 / OpenCV 5 pkg-config fallback, Arch/Debian installer, udev rules, PSK auto-fix systemd service, and CI/CD workflows

Full technical documentation in [TECHNICAL.md](docs/TECHNICAL.md).

## Security

The community PSK is hardcoded and public. The TLS channel encrypts transport using a public key; it is not a strong host authentication boundary. This driver matches fingerprints on the host using SIGFM/OpenCV. Templates are stored by fprintd at `/var/lib/fprint/` (0600), not managed as MCU templates by this driver. The OpenSSL `@SECLEVEL=0` configuration is scoped to the in-process sensor socketpair and does not affect any other TLS usage on the system.

See [SECURITY.md](docs/SECURITY.md) for full details.

## License

LGPL-2.1

## Acknowledgments

This project stands on the work of:

- [GuNanOvO/goodix-55x4-linux](https://github.com/GuNanOvO/goodix-55x4-linux) — PSK provisioning hardening, Debian packaging, and test suite
- [jith/goodix-55a4-fingerprint](https://github.com/jith/goodix-55a4-fingerprint) — Windows-style FDT flow for `10062`/`10063`, OTP calibration, SIGFM tuning, and clean enroll completion
- [f360c4/fingerprint-goodix-55a4-lenovo-fedora](https://github.com/f360c4/fingerprint-goodix-55a4-lenovo-fedora) — OpenCV 5 pkg-config fallback and downstream packaging
- [TheWeirdDev/libfprint](https://github.com/TheWeirdDev/libfprint) — original goodixtls driver
- [jedbillyb/libfprint](https://github.com/jedbillyb/libfprint/tree/goodix-55b4-fixes) — PSK reprovisioning, OpenSSL fixes, firmware matching
- [mpi3d/goodix-fp-dump](https://github.com/mpi3d/goodix-fp-dump) — firmware flashing & PSK provisioning tool
- [goodix-fp-linux-dev](https://github.com/goodix-fp-linux-dev) — community firmware maintenance
