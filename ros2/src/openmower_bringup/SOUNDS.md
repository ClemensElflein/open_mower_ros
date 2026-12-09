# V2 sound in ROS 2

Enable sound for a V2 board with a speaker in the installation YAML.

```yaml
parameters:
  ll:
    services:
      sound:
        enabled: true
        language: en
        volume: -1
```

`language` selects an installed `sounds_<language>.yaml` unless `config_file` selects a definition explicitly. `volume: -1` preserves the firmware's stored volume. Use 0 through 100 to set a master volume. The supervisor uses the configured local xbot bind address and remote firmware IPv4 peer. Each File and Sound advertisement and reply must come from the selected peer, including when Sound restarts before applying volume.

The default overlay is `<data_dir>/sounds`. Set `sounds_dir` for another local overlay. A custom `config_file` can set its own `sound_path` for the base assets, or set the supervisor's `sound_path` override alongside it. Relative paths in `ll.services.sound` resolve from the installation YAML. The shipped definitions and their legacy absolute paths resolve to the installed stock assets. The overlay supplies local recordings ahead of the stock assets under the existing soundctl lookup rules.

For a local announcement, place a licensed 16 kHz mono MP3 in the overlay and reference it as a `{file: name.mp3}` variant in the definition. A pre-rendered text variant uses its matching `soundctl` sidecar. The ROS 2 startup process only runs `soundctl sync`, so it works without synthesis credentials or an internet connection. If a render is missing or stale, the supervisor records the affected filename in its local log and reports the incomplete announcements in `openmower doctor`. Stock tones and usable local recordings still synchronize. The firmware retains its existing clip when a stale render is skipped.

A fresh online hardware session triggers one synchronization at a time. Disconnects stop the current attempt, and a new session starts a new synchronization after the previous process exits. Each run has a five-minute deadline and at most three attempts for a session. The standalone `soundctl` tool manages the FileService claim and sends definitions and volume through the existing SoundService protocol. Other firmware services retain their existing consumers, including Remote GPIO. Wait for automatic synchronization to finish before running a manual `soundctl sync` on the same board.

V1 sounds continue through the native bridge settings. Sound synchronization stays off in simulation, including when the virtual mower uses a copy of physical sound settings.
