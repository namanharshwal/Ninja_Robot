# Ninja Robot Communication Protocol Specification

## 1. Bluetooth SPP (`HC-05` UART @ `9600` baud, newline-delimited ASCII)

### Commands (Android App → Robot)
| Frame | Meaning | Example |
| :--- | :--- | :--- |
| `J:<vx>,<omega>\n` | 360° Joystick drive (`vx`, `omega` in `[-1.0, 1.0]`) | `J:0.75,-0.30\n` |
| `S\n` | Emergency STOP (wheels & TTS playback) | `S\n` |
| `G:<name>\n` | Trigger arm gesture (`hello`, `namaste`, `wow`, `neutral`) | `G:namaste\n` |
| `N:<pan>,<tilt>\n` | Manual neck servo angles (degrees) | `N:105.0,85.0\n` |
| `T:<0\|1>\n` | Toggle automatic camera face tracking | `T:1\n` |
| `M:<dir>\n` | Discrete voice/pad step (`forward`, `backward`, `left`, `right`, `stop`) | `M:forward\n` |
| `W:<text>\n` | Speak text immediately via Microsoft female voice | `W:Namaste students!\n` |
| `A:<0\|1>\n` | Force AI active listening (`1`) or idle sleep (`0`) | `A:1\n` |

### Telemetry (Robot → Android App @ 2 Hz)
`D:<distance_cm>,ST:<state>,U:<active_user>\n`  
Example: `D:124,ST:LISTENING,U:Rajkumar\n`

---

## 2. Wi-Fi HTTP / JSON API (`http://<pi-ip>:8080`)

| Endpoint | Method | Payload / Response |
| :--- | :--- | :--- |
| `/api/status` | `GET` | JSON telemetry (`state`, `active_user`, `pan_deg`, `tilt_deg`, `distance_cm`, `obstacle`, `hardware`, `enrolled_faces`) |
| `/snapshot.jpg` | `GET` | Live annotated camera JPEG snapshot |
| `/api/command` | `POST` | `{"type":"joystick","vx":0.5,"omega":0.0}` or `{"type":"gesture","text":"hello"}` |
| `/api/faces/enroll` | `POST` | `{"name":"Rajkumar"}` — captures current live face embedding |
| `/api/faces/delete` | `POST` | `{"name":"Rajkumar"}` — removes enrolled person |
