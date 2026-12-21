# Quick Commands Cheat Sheet

## Run Commands
```powershell
python "land_aruco_hover\web_app.py" --source usb --usb-device 0 --auto-start
python "land_aruco_hover\main.py" --source usb --usb-device 0
```
*(Use `--source pluto` instead of `--source usb --usb-device 0` for the Pluto camera module at `192.168.0.1`.)*

## Keyboard Controls (`main.py`)
| Key | Action |
|---|---|
| `SPACE` | Arm + Takeoff |
| `X` | Land |
| `Z` | **Emergency motor cut (disarm)** |
| `W` / `S` | Forward / Backward nudge |
| `A` / `D` | Left / Right nudge |
| `UP` / `DOWN` | Target height `+5 cm` / `-5 cm` (MSP 227) |
| `LEFT` / `RIGHT` | Yaw left / right nudge |
| `J` / `L` / `K` | `YAW_TRIM` `-10` / `+10` / `0` |
| `P` | Capture photo |
| `Q` | Quit (lands if airborne) |

## Top 5 Field Tunables (`config.py`)
1. `TARGET_ALTITUDE_CM` (`80`) — initial hover height in cm
2. `KP_ROLL` / `KP_PITCH` (`0.55`) — centering responsiveness
3. `KD_ROLL` / `KD_PITCH` (`0.38`) — oscillation damping
4. `HOVER_ROLL_MAX_ADJUST` / `HOVER_PITCH_MAX_ADJUST` (`48`) — max tilt authority (PWM)
5. `INVERT_ROLL` / `INVERT_PITCH` (`False`) — flip axis sign if camera is rotated
