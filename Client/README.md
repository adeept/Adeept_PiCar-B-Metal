# Desktop clients

Two PySide6 front-ends for Adeept PiCar-B-Metal. Neither needs to run on the Pi.

| File | Profile | What it does |
|------|---------|--------------|
| `web_client.py` | `web` | Thin window around the robot's own console (`http://<ip>:5000`), i.e. the existing `Server/dist` Vue UI. |
| `app_client.py` | `app` | Native control panel: drive, camera head, auto modes, lights, vision, radar, system info. |

## Install

```bash
pip install PySide6
```

On Raspberry Pi OS the Qt WebEngine package is also needed for `web_client.py`:

```bash
sudo apt-get install -y python3-pyside6.qwebenginewidgets
```

## Run

```bash
python3 Client/app_client.py --host 192.168.4.1     # app profile server
python3 Client/web_client.py --host 192.168.4.1     # web profile server
```

The robot server must run the matching profile: `sudo python3 Server/Server.py --mode app`
(or `--mode web`), or set `server.mode` in `Server/runtime.yml`.

`app_client.py` talks WebSocket `ws://<ip>:8888` (commands) and HTTP
`http://<ip>:5000/video_feed` (camera). Keyboard arrows drive the car while the
window has focus; `Esc` stops everything. The radar dialog draws the points
returned by `scan` (`[distance_cm, theta_deg]`, theta 0 = left, 180 = right).

`web_client.py` remembers the last robot IP in `QSettings`; `F11` toggles
fullscreen and `F5` reloads the page.
