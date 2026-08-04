# AGENTS.md

## Cursor Cloud specific instructions

### What this repository is
ESP32-Matter-RF is embedded firmware (Espressif ESP-IDF **v5.5.2**, target `esp32`). It has two
independent firmware applications plus a shared component:
- `firmware/matter-bridge` — C++ app. A Matter bridge that exposes on/off endpoints and relays
  commands over 433 MHz RF (CC1101). Requires the **esp-matter** SDK (bundles connectedhomeip).
- `firmware/relay-device` — C app. Receives the RF commands and drives 8 relays. Only needs ESP-IDF.
- `firmware/components/cc1101` — shared CC1101 driver component used by both apps.

There is no host/server process: "running" these apps means cross-compiling the firmware image with
`idf.py build` (flashing/monitoring needs physical ESP32 + CC1101 hardware, unavailable in the VM).

### Toolchains (provisioned during environment setup, persisted in the VM snapshot)
These are NOT committed to the repo; they live in `$HOME` and are captured by the VM snapshot:
- ESP-IDF v5.5.2 at `~/esp-idf` (installed via `./install.sh esp32`).
- esp-matter (main) at `~/esp-matter`, with connectedhomeip submodules checked out for
  `esp32 linux` and host tools bootstrapped (`./install.sh`).

The startup update script only re-runs `~/esp-idf/install.sh esp32` (fast, idempotent) to refresh
the ESP-IDF Python venv/tools; it intentionally does NOT re-clone/rebuild the heavy SDKs. If the
toolchains are ever missing from the snapshot, recreate them manually (system prereqs first):
```
# ESP-IDF
git clone -b v5.5.2 --depth 1 --recursive --shallow-submodules \
  https://github.com/espressif/esp-idf.git ~/esp-idf && ~/esp-idf/install.sh esp32
# esp-matter (needs system libs: libevent-dev libdbus-1-dev libglib2.0-dev libavahi-client-dev
#   libgirepository1.0-dev libcairo2-dev libreadline-dev python3-dev libffi-dev libssl-dev)
git clone --depth 1 https://github.com/espressif/esp-matter.git ~/esp-matter
cd ~/esp-matter && git submodule update --init --depth 1 ./connectedhomeip/connectedhomeip
cd ~/esp-matter/connectedhomeip/connectedhomeip && ./scripts/checkout_submodules.py --platform esp32 linux --shallow
cd ~/esp-matter && . ~/esp-idf/export.sh && ./install.sh
```

### How to build / lint / test each app
Always activate the environment first in a fresh shell:
```
. ~/esp-idf/export.sh                 # both apps
export ESP_MATTER_PATH=~/esp-matter   # matter-bridge only
. ~/esp-matter/export.sh              # matter-bridge only (adds connectedhomeip tools to PATH)
```

- `relay-device`:
  `cd firmware/relay-device && cp -f sdkconfig.example sdkconfig && idf.py build`
- `matter-bridge`:
  `cd firmware/matter-bridge && cp -f sdkconfig.example sdkconfig && idf.py build`

Lint / static analysis: this project has no separate linter. The compiler warnings during
`idf.py build` are the lint signal. There is no automated test suite in the repo; `idf.py build`
(which cross-compiles and links the full image) is the end-to-end correctness check.

### RF protocol between the two firmwares (non-obvious)
- Wire protocol (both directions share one sync word, address check disabled):
  SET `S<relay><0|1><seq>`, QUERY `Q<relay><seq>`, ACK `A<relay>:<0|1><seq>`.
  The `<seq>` byte correlates an ACK with its request; the bridge requires an
  ACK of length >= 5.
- **Firmware update order matters:** flash `relay-device` BEFORE `matter-bridge`.
  A new bridge expects the 5-byte ACK (with `<seq>`); an old relay only sends a
  4-byte ACK, so a new-bridge/old-relay combo sees every transaction as
  "no ACK" and marks all relays offline.
- Security: the RF link has no authentication/encryption (anyone in range can
  drive a relay). This is a known, deliberately deferred limitation; the
  sequence number is for correlation only, not anti-replay.
- Shared relay state in the bridge (`g_state`/`g_relay_offline`/…) is `volatile`
  and touched by both the CHIP callback thread and the single `rf_task`. A mutex
  is intentionally avoided (lock-order inversion risk with the CHIP stack lock);
  single-byte accesses are atomic on Xtensa and the periodic sync self-heals.

### Non-obvious gotchas discovered during setup
- **Do NOT run `idf.py set-target esp32`.** Both `sdkconfig.example` files already target `esp32`.
  `set-target` regenerates `sdkconfig` from defaults and silently drops Matter-required options
  (e.g. `CONFIG_MBEDTLS_HKDF_C=y`), which then fails at link time with
  `undefined reference to 'mbedtls_hkdf'`. Just `cp sdkconfig.example sdkconfig` and `idf.py build`.
- `sdkconfig`, `build/`, and `managed_components/` are git-ignored and are (re)generated per build.
  `matter-bridge` pulls managed components (cjson, mdns, esp_secure_cert_mgr, etc.) from the
  component registry on first build.
- The first `matter-bridge` build is heavy (~1500 ninja steps, includes building libCHIP). Later
  builds are incremental. Changing `sdkconfig` forces mbedtls/chip to recompile.
- The `matter-bridge` CMake fails fast if `ESP_MATTER_PATH` is unset (`Please set ESP_MATTER_PATH`).
- esp-matter's `install.sh` may exit non-zero at the very end with `pw: command not found` while
  "Checking the environment"; this is a benign pigweed shell check and does not affect firmware
  builds once host tools + Python env show "done".
