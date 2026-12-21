# Run the GCS on a laptop and open it on a phone

One computer runs the GCS. Any phone or laptop on the same Wi-Fi only opens it in a browser; nothing is installed there.

| You want to | Use |
|---|---|
| Fly the real drones | The arena PC (section 1) |
| Try the GUI on your own laptop, with the simulator | Ubuntu, or Windows with WSL (section 2) |
| See or control it from a phone | Section 3 |

## 1. Arena PC

```bash
cd <your corona checkout>
./start_gui.sh            # opens http://localhost:8000
```

## 2. Your own laptop

You need Ubuntu 22.04, or Windows with WSL (`wsl --install -d Ubuntu-22.04`, then work in the Ubuntu terminal).
ROS 2 is not needed for the built-in simulator.

Once:

```bash
sudo apt install -y python3-venv
cd corona_final   # the repository root
python3 -m venv --system-site-packages .venv
.venv/bin/pip install -r monitoring/gcs/backend/requirements.txt
```

Every time:

```bash
cd corona_final/monitoring/gcs/backend   # from the repository root
PLUTO_GCS_PING=0 ../../../.venv/bin/python -m uvicorn app.main:app --host 127.0.0.1 --port 8000
```

Open <http://localhost:8000>, then **Simulation -> Built-in**. Ctrl-C in the terminal stops it. With `--host 127.0.0.1`
only this laptop can open it. `PLUTO_GCS_PING=0` stops it from pinging the real drones.

Logins are in [README.md](README.md). Gazebo needs ROS 2 and `./build.sh` once (README, "Simulation on Gazebo").

## 3. Phone

1. **Change the default passwords first.** Anyone on the Wi-Fi who knows them can command the drones. The users exist
   after the first start. Run this on the computer that runs the GCS:

   ```bash
   cd corona_final/monitoring/gcs/backend   # from the repository root
   ../../../.venv/bin/python manage_users.py add admin    'a-new-password' admin
   ../../../.venv/bin/python manage_users.py add operator 'another-one'    operator
   ../../../.venv/bin/python manage_users.py add observer 'a-third-one'    observer
   ```

   `start_gui.sh` keeps its users in `logs/runtime/gui`: on the arena PC put `PLUTO_GCS_DATA=../../../logs/runtime/gui` in
   front of each command, and use the Python that `start_gui.sh` uses.
2. Start the GCS so the network can reach it: `--host 0.0.0.0` instead of `--host 127.0.0.1` (`start_gui.sh` already does).
3. Put the phone on the **same Wi-Fi** as that computer.
4. Find the computer's address: `hostname -I` on Ubuntu, `ipconfig` on Windows (the IPv4 address of the Wi-Fi adapter).
5. Open `http://<that address>:8000` in the phone's browser. Type `http://`, not `https://`.

Ubuntu with a firewall: `sudo ufw allow 8000/tcp`.

Windows with WSL: WSL has its own network, so forward the port. In PowerShell **as administrator** (again after each
reboot, the WSL address changes):

```powershell
$ip = (wsl -d Ubuntu-22.04 hostname -I).Trim().Split(' ')[0]
netsh interface portproxy add v4tov4 listenport=8000 listenaddress=0.0.0.0 connectport=8000 connectaddress=$ip
New-NetFirewallRule -DisplayName "Pluto GCS" -Direction Inbound -Protocol TCP -LocalPort 8000 -Action Allow -Profile Private
```

The Wi-Fi must be set to "Private" in Windows. To undo it:

```powershell
netsh interface portproxy delete v4tov4 listenport=8000 listenaddress=0.0.0.0
Remove-NetFirewallRule -DisplayName "Pluto GCS"
```

## If the page does not open on the phone

| What you see | Fix |
|---|---|
| Opens on the laptop, not on the phone | Started with `127.0.0.1`, firewall, or (WSL) no port forward |
| Nothing loads at all | Phone is on another Wi-Fi, on mobile data, or on a guest network that isolates devices |
| "Address already in use" | Another GCS is running: stop it, or use `PLUTO_GCS_PORT=8001` and `--port 8001` |
| Back at the sign-in page | A sign-in lasts 12 hours: sign in again |
| Old screens after an update | Reload the page |
