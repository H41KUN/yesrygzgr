# SteamVR glide driver
Right thumbstick = smooth movement in any SteamVR game, by shifting the playspace.
Moves in the direction you're looking (horizontal only); stick left/right strafes.

## Build (no local toolchain)
1. Create a GitHub repo, push this folder, open the Actions tab, run "build".
2. Download the `glide` artifact (contains `bin/win64/driver_glide.dll`, manifest, settings).

## Install
Copy the `glide` folder to `...\SteamVR\drivers\`, or run
`"<Steam>\steamapps\common\SteamVR\bin\win64\vrpathreg.exe" adddriver C:\path\to\glide`
then restart SteamVR. Check `vrserver.txt` / SteamVR logs for "[glide] hooks installed".

## Controls / settings
- Ctrl+Alt+Up / Down: speed up / down (live). Ctrl+Alt+Backspace: reset position offset.
- `resources/settings/default.vrsettings`: speed (m/s), speed_step, deadzone, hand (right/left/any),
  strafe, swallow_stick (true = games no longer see that stick).

## Caveats
- Untested. Hook slots (vtable indices) assume OpenVR 2.x driver interfaces.
- If a controller's stick component is created before this driver loads, it can't be seen; restart SteamVR.
- Chaperone/play-area bounds don't follow the offset, so they won't warn you about your real room.

## Debugging (v2)
The driver writes `C:\Users\<you>\glide_log.txt` every launch. It lists every stick it finds,
which hand it resolved, and a status line every 5 seconds. Send that file if something's wrong.
