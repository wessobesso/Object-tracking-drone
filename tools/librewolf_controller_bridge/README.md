# LibreWolf One-Click FrSky Taranis Controller Bridge

Self-contained Windows per-user companion bridge for `http://192.168.4.1/` (manual-first indoor STABILIZE object tracking).

## Why this bridge exists
- The ESP32-S3 web UI is served over plain HTTP (`http://192.168.4.1/`), where `navigator.getGamepads()` is unavailable in secure-context browsers and can also be visibility-gated in Firefox/LibreWolf.
- This bridge uses Firefox Native Messaging (stdio framing — **no listening localhost port**, **no HTTPS/TLS**, **no admin rights**, **no startup service**) to launch a small local Python helper when you click **Connect Controller** on `http://192.168.4.1/`.
- The helper reads the USB Taranis locally via `pygame`/SDL, relays raw axes to the page for channel mapping & calibration, and **only after explicit mapping + host-verified neutral R/P/Y + low throttle (`<= 5%`) confirmation** POSTs mapped controls directly to `http://192.168.4.1/api/auto/pilot` at 20 Hz.

## 1. One-time Windows per-user setup
Run from PowerShell (no Administrator privileges required):

```powershell
powershell -ExecutionPolicy Bypass -File .\tools\librewolf_controller_bridge\install.ps1
```

What `install.ps1` does:
1. Validates a local Python `3.10`–`3.15` interpreter (auto-detected via `python`/`py`, or override with `-PythonExe <path>`).
2. Creates a per-user Python venv in `%LOCALAPPDATA%\GreenLaserDetection\taranis_bridge\venv`.
3. Installs pinned `pygame-ce==2.5.8` (prebuilt Windows wheels for `cp310`–`cp315`, including Python 3.15, providing `import pygame`) from `host\requirements.txt` with `--only-binary=:all:`.
4. Writes `run_taranis_bridge_host.cmd` and the Firefox Native Messaging host manifest `com.greenlaserdetection.taranis_bridge.json` (restricted to Gecko ID `taranis-bridge@greenlaserdetection.local`).
5. Registers `HKCU\Software\Mozilla\NativeMessagingHosts\com.greenlaserdetection.taranis_bridge`.

## 2. Load the extension in LibreWolf

### Local evaluation (temporary add-on — unsigned dev XPI)
1. Open `about:debugging#/runtime/this-firefox` in LibreWolf.
2. Click **Load Temporary Add-on…**.
3. Select either:
   - `tools\librewolf_controller_bridge\dist\taranis_bridge_dev.xpi`, or
   - `tools\librewolf_controller_bridge\extension\manifest.json`.
4. The add-on stays active until LibreWolf restarts.

### Persistent installation (Mozilla signing requirement)
Standard LibreWolf / Firefox releases enforce signed add-ons (`xpinstall.signatures.required`). **Do not weaken LibreWolf signature settings.** For persistent installation across restarts:
1. Obtain a Mozilla Add-ons (AMO) API key/secret (`AMO_JWT_ISSUER` / `AMO_JWT_SECRET`) on your own Mozilla developer account.
2. Sign the extension as an **unlisted (self-distributed)** add-on using `web-ext sign --channel=unlisted --source-dir=extension` (do not upload source publicly unless intended).
3. Install the resulting Mozilla-signed `.xpi` in LibreWolf via `about:addons` → **Install Add-on From File…**.

## 3. First-run & flight workflow
1. Plug the FrSky Taranis into the PC via USB (USB Joystick / HID mode).
2. Connect the PC to the ESP Wi-Fi AP and open `http://192.168.4.1/`.
3. In the **Indoor Object Tracking** panel, click **Connect Controller** (on first run, confirm any browser prompt if shown).
4. Map `RC1 Roll`, `RC2 Pitch`, `RC3 Thr`, and `RC4 Yaw` using the dropdowns or live **Detect** buttons (e.g., Mission Planner Taranis HID order such as `RC1=Y, RC2=Z, RC3=X, RC4=Rx`), set `Inv` if needed, and verify live assigned values.
5. Optionally click **Detect Pushbutton** and press/release the controller switch once. The mapping is saved for that controller.
6. Center Roll/Pitch/Yaw (`1500 ± 40 µs`) and lower Throttle to `<= 5.0%`, then click **Confirm Mapping & Neutral**.
7. The native helper then sends 20 Hz controls to `http://192.168.4.1/api/auto/pilot` (never auto-arms; FC must report `STABILIZE`). When tracking is ready, the page plays one short tone; pressing the mapped switch starts tracking only while its readiness checks pass.
8. Clicking **Disconnect Controller** or closing the tab sends `connected: false` immediately; host crashes are covered by the ESP's 400 ms pilot input timeout.

## 4. Uninstall
```powershell
powershell -ExecutionPolicy Bypass -File .\tools\librewolf_controller_bridge\uninstall.ps1
```
