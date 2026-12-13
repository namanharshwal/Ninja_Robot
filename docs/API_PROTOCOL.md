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
| `Q:<text>\n` | Ask AI assistant a question (sparks conversation + TTS) | `Q:Who invented Python?\n` |
| `AU:<0\|1>\n` | Toggle Autonomous mode (`1`) vs Manual mode (`0`) | `AU:1\n` |
| `PA:<0\|1>\n` | Toggle Autonomous Roam / Obstacle-Avoidance Patrol | `PA:1\n` |
| `A:<0\|1>\n` | Force AI active listening (`1`) or idle sleep (`0`) | `A:1\n` |

### Telemetry (Robot → Android App @ 2 Hz)
`AU:<0|1>,PA:<0|1>,D:<distance_cm>,ST:<state>,U:<active_user>\n`  
Example: `AU:1,PA:0,D:124,ST:LISTENING,U:Rajkumar\n`

---

## 2. Wi-Fi HTTP / JSON API & Built-In Mobile App (`http://<pi-ip>:8080`)

| Endpoint | Method | Payload / Response |
| :--- | :--- | :--- |
| `/` | `GET` | Built-in Mobile Single Controller PWA (Chrome "Add to Home Screen") |
| `/api/status` | `GET` | JSON telemetry (`state`, `autonomous`, `patrol`, `autonomous_phase`, `active_user`, `pan_deg`, `tilt_deg`, `distance_cm`, `obstacle`, `hardware`, `enrolled_faces`, `transcript`) |
| `/snapshot.jpg` | `GET` | Live annotated camera JPEG snapshot |
| `/api/command` | `POST` | `{"type":"autonomous","a":1}`, `{"type":"patrol","a":1}`, `{"type":"joystick","vx":0.5,"omega":0.0}`, `{"type":"move","text":"forward"}`, `{"type":"gesture","text":"hello"}`, `{"type":"prompt","text":"..."}` |
| `/api/faces/enroll` | `POST` | `{"name":"Rajkumar"}` — captures current live face embedding |
| `/api/faces/delete` | `POST` | `{"name":"Rajkumar"}` — removes enrolled person |
