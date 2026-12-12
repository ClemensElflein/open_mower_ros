# V2 sound

For a V2 board with a speaker, add these settings to [`mower_params.yaml`](../../docs/installation.md).

```yaml
firmware:
  services:
    sound:
      enabled: true
      language: en
      volume: -1
```

| Setting | Effect |
| --- | --- |
| `language` | Select an installed [`sounds_<language>.yaml`](config/sounds) file. Use `config_file` for another definition. |
| `volume` | Keep the stored volume with `-1` or set the master volume from 0 to 100. |
| `sounds_dir` | Look for local recordings before stock files. The default is `<data_dir>/sounds`. |
| `sound_path` | Override the base assets in a custom definition. Stock definitions use the active ROS installation. |

Relative paths under `firmware.services.sound` start at the installation YAML directory.

## Add an announcement

1. Put a licensed 16 kHz mono MP3 in the local recordings directory.
2. Reference it as a `{file: name.mp3}` variant in the definition.
3. For pre-rendered text, include the matching [`soundctl` sidecar](../../../utils/soundctl/README.md). See the [sound asset guide](../../../sounds/README.md).

Startup only runs `soundctl sync`. It needs no synthesis credentials or internet connection.
If a render is missing or stale, check `openmower doctor` and the local log.
The board keeps the previous clip. Other usable recordings and tones still synchronize.

## Synchronization

[The supervisor](openmower_bringup/sound_sync.py) starts one sync per online hardware session.
Each attempt has a five-minute limit. A session permits up to three attempts.
A disconnect stops the attempt. A new session waits for the previous process to exit.

`soundctl` claims FileService and sends definitions and volume through SoundService.
Advertisements and replies must come from the configured IPv4 peer, including after Sound restarts.
Other services, including remote GPIO, keep their existing clients.
Wait for automatic synchronization to finish before a manual sync.

V1 uses the [bridge settings](../../../native/README.md). Simulation disables sound synchronization.
