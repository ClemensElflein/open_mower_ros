# Sounds

MP3 files for the HW v2 sound system, plus the `sounds_<lang>.yaml` definitions
(`ros2/src/openmower_bringup/config/sounds/`) that reference them.

## Files

The effects and music sit flat in this directory; the generated announcements sit in one
subdirectory per language:

| what                                                   | example                     |
| ------------------------------------------------------ | --------------------------- |
| `zz_*.mp3` - effect / background sound, sorts last     | `zz_ping.mp3`               |
| `<language>/<language>_<sound>_<n>.mp3` - a tts render | `de/de_boot_complete_1.mp3` |

A definition references a file by bare name (`file: zz_ping.mp3`), a tts render derives its
name from language and sound id. The lookup adds the language subdirectory by itself (see
[Runtime](#runtime)).

**Format:** MP3, 16 kHz mono, CBR — the firmware decodes at 16 kHz and does *not*
resample. `soundctl validate --check-mp3` checks it.

Generated announcements live in `sounds/<language>/` alongside their JSON
sidecars. Run the [Render sounds workflow](../.github/workflows/render-sounds.yaml)
on the target ref and extract its `sounds` artifact into this directory before
building the ROS 2 install tree to include those renders in an image. You can
also run `soundctl tts` on a machine with ffmpeg and the configured engine's
credentials, then place the renders and sidecars in the installation's sound
overlay. Definitions can reference an existing recording with `{file: name.mp3}`.

## Sound IDs

`SoundId` in `services/sound_service.json` is the catalogue of playable sounds, and the
keys in `sounds_<lang>.yaml` are these names. The list is ordered so that the sounds the
low level needs most sit together (flash-friendly grouping of the persisted overrides).

The value is wire format **and** the key of the overrides the low level persists in flash,
so from now on values are only ever **appended**, never renumbered or reordered — a
renumbered id would silently address a different sound.

|   id | name                  | when                                                                          |
| ---: | --------------------- | ----------------------------------------------------------------------------- |
|    0 | `BOOT_PING`           | stage 2 waits for ROS (repeats every 2 s)                                     |
|    1 | `BOOT_COMPLETE`       | the firmware is up                                                            |
|    2 | `SUCCESS`             | generic positive ack                                                          |
|    3 | `WARNING`             | generic warning                                                               |
|    4 | `ERROR`               | generic error                                                                 |
|    5 | `EMERGENCY`           | an audible emergency was latched (preempts everything)                        |
|    6 | `EMERGENCY_CLEARED`   | the emergency is over                                                         |
|    7 | `ROS_CONNECTED`       | the high level is up                                                          |
|    8 | `ROS_DISCONNECTED`    | the high level heartbeat stopped                                              |
|    9 | `GPS_RTK_FIX`         | RTK fix acquired                                                              |
|   10 | `GPS_RTK_LOST`        | RTK fix lost                                                                  |
|   11 | `AUTONOMOUS_NOTICE`   | "stay back, autonomous mower at work"                                         |
|   12 | `VOLUME_UP`           | one step louder                                                               |
|   13 | `VOLUME_DOWN`         | one step quieter                                                              |
|   14 | `LOW_BATTERY`         | battery is low                                                                |
|   15 | `CHARGING_START`      | charging started                                                              |
|   16 | `CHARGING_DONE`       | battery full                                                                  |
|   17 | `SHUTDOWN_SAFE`       | the Pi is down, safe to power off                                             |
|   18 | `MOWING_START`        | starting to mow (the theme song, one take at random)                          |
|   19 | `MOWING_PAUSED`       | mowing paused (state `PAUSED`)                                                |
|   20 | `MOWING_RESUMED`      | mowing continues                                                              |
|   21 | `MOWING_COMPLETE`     | not yet used, due to missing progress data                                    |
|   22 | `MOWING_AMBIENCE`     | background effects while mowing (rolled by the LL)                            |
|   23 | `DOCKING_START`       | heading back when the reason is not "lawn done"                               |
|   24 | `AREA_RECORDING_MODE` | entering the area-recording mode                                              |
|   25 | `RAIN_DETECTED`       | rain, heading back: defined, but not triggered yet (no rain input, see below) |
|   26 | `LIFT_TRIGGERED`      | wheel-lift sensor triggered an emergency                                      |
|   27 | `STOP_BUTTON`         | the stop button was pressed                                                   |
|   28 | `COLLISION_TRIGGERED` | collision sensor triggered an emergency                                       |
|   29 | `MOWER_RPM_TIMEOUT`   | the blade never reached its speed                                             |
|   30 | `MOWER_RPM_LIMIT`     | the blade RPM went over the safe limit                                        |
|   31 | `RECOVERED`           | Not yet used                                                                  |

Ids the high level fills in carry **no ROM sound**: they stay silent until
`sounds_<lang>.yaml` defines an announcement (TTS text or recording), so a trigger that
has no definition yet cannot beep by accident.

### Who triggers what

`mower_comms` sends the ROS 2 mission state to the firmware over xbot.
The firmware's sound state machine uses that state and its own hardware
observations to choose announcements.

### Debugging a silent mower

The firmware logs **every change of a sound input**, with or without a sound:

```
Sound: input link: 1 -> 0
Sound: input hl: IDLE -> UNDOCKING
Sound: input blade: 0 -> 1
Sound: input emergency: NONE -> STOP
Sound: input emergency_latched: 0 -> 1
Sound: announced 'lift_triggered' (alert=EMERGENCY hl=DOCKING charging=0 blade=0, queued)
```

These lines come from the firmware log. Check `openmower doctor` for the
ROS 2 supervisor's synchronization status and any unavailable clips.

## Engine and voices

The engine is picked per language file, so one language can use ElevenLabs and another
Cartesia. Every language file currently uses **ElevenLabs** with the voice
`TX3LPaxmHKxFdv7VOQHJ` ("Liam", `eleven_v4`); the definition's `language` travels with the
request as the language hint, so a two-word announcement is not left to the model's language detection. The `cartesia` block is kept alongside so that
one language can be switched to `engine: cartesia` (voice
`b7187e84-fe22-4344-ba4a-bc013fcb533e`, "Sebastian", `sonic-3.6`) without touching anything
else.

```yaml
# ElevenLabs (sounds_en.yaml)
tts:
  engine: elevenlabs
  bitrate: 32k             # our encoder
  loudnorm: true           # EBU R128, so all announcements are equally loud
  elevenlabs:
    model: eleven_v4       # or eleven_multilingual_v2 / eleven_flash_v2_5
    voice: TX3LPaxmHKxFdv7VOQHJ
    stability: 0.5
    similarity_boost: 0.75
    style: 0.0
    use_speaker_boost: true

# Cartesia (sounds_de.yaml)
tts:
  engine: cartesia
  bitrate: 32k
  loudnorm: true
  cartesia:
    model: sonic-3.6             # release alias: follows the newest 3.6 build
    voice: b7187e84-fe22-4344-ba4a-bc013fcb533e
```


The text goes to the selected engine; the returned audio is converted to 16 kHz mono,
normalised and encoded locally by ffmpeg.

The API key never belongs in these files: it comes from `--api-key`,
`--api-key-file`, `$ELEVENLABS_API_KEY` / `$CARTESIA_API_KEY` or
`/var/lib/openmower/data/sounds/.elevenlabs.key` or
`/var/lib/openmower/data/sounds/.cartesia.key`
(see `utils/soundctl/README.md`).

Because a hosted model can change, the render fingerprint is a *request*
fingerprint: `soundctl tts --force` re-rolls an announcement after a model update.

### Variants and ambience

Every mp3 sound lists its takes under `variants`: a plain string is a tts text,
`{file: x.mp3}` an existing recording. A tts variant is stored as
`<language>_<sound>_<n>.mp3`. The low level picks one take per playback
(`pick: random` (default) | `rotate` | `first`), from a small store that `sync`
uploads together with the definitions.

`every` and `chance` let the *low level* decide whether a background sound plays
at all: `every: 120s` evaluates once per interval, `chance: 0.25` plays it with
25 % probability (a sound without `every` only plays when the high level asks for
it). soundctl validates both and puts them into the definitions blob; the state
machine below rolls them.

## Runtime

- The image ships the definitions in package share at
  `/opt/openmower/install/openmower_bringup/share/openmower_bringup/config/sounds`,
  the assets at `/opt/openmower/install/openmower_bringup/share/openmower_bringup/sounds`, and the
  sound IDs in the package share's `firmware` directory. Colcon installs all
  three under the active prefix for a local build.
- The sound overlay is `<data_dir>/sounds`, under the persistent data volume at
  `/var/lib/openmower/data/sounds` in the image. For each file, soundctl searches
  `<overlay>/<lang>`, `<sound_path>/<lang>`, `<overlay>`, and `<sound_path>` in order.
  A text render needs a sidecar matching the definition and the MP3. If a render
  is stale, soundctl checks the next location.
- With sound enabled, bringup supervises `soundctl sync` for the active V2
  hardware session. It uploads definitions and available recordings over the
  firmware FileService and SoundService. If an announcement is missing, the
  board retains its existing clip and the supervisor reports the missing file.
  Rendering takes place separately from mower startup.

[Configuration and troubleshooting](../ros2/src/openmower_bringup/SOUNDS.md)

## Where the renders live

The Render sounds workflow caches generated clips in a container registry
package scoped to the repository. It can run independently or as a reusable
workflow. The normal ROS 2 release build packages whatever audio is present in
`sounds/` at colcon install time.

```
ghcr.io/<owner>/<repo>/tts-sounds:<tag>
```

Each tag holds one *stand*: a tarball of `sounds/<lang>/` (MP3s plus sidecars).
Three kinds of tag per language, read in this order:

| tag             | what                                                                      | written by  |
| --------------- | ------------------------------------------------------------------------- | ----------- |
| `<lang>-<hash>` | content tag: exactly these definitions (`soundctl tts --print-store-key`) | every run   |
| `<lang>-<ref>`  | owner tag: the last stand of a branch, pull request or release tag        | that ref    |
| `<lang>`        | base tag: the fallback for a ref that finds neither of the others         | `main` only |

The first tag that exists is restored, then the sidecars decide per file what
still has to be rendered - the tags are transport, the sidecars are the cache.
Why three:

- The content tag makes a stand reachable from every branch: a branch whose
  definitions match main's reuses main's renders, after a merge main finds what
  the branch paid for, and undoing an edit is free (the old key is still there).
- A text edit changes the key, so the owner tag keeps a branch's own earlier
  renders across edits. That matters most for a new language, which has no base
  tag yet: without it every text tweak would re-render the whole language.
- The base tag covers the first run of a branch whose definitions already differ
  from main's.

How a run writes:

- It pushes its stand under the content tag and points its owner tag at the
  same manifest. Tarball and manifest are byte-identical for identical content,
  so an unchanged stand uploads nothing and adds no package version.
- Outside `main`, a stand restored from the content tag may only be completed
  (files added). A run that changed one of its files - another
  encoder, a `--force` - keeps that result under its owner tag only, because
  `main` and release builds restore the content tag first.
- Nothing is ever removed from a stand: the render of a removed or renamed
  variant stays (it is small, and the text may come back).

What a run never does:

- Render a language whose store could not be read (network, registry error -
  anything but "does not exist"). Rendering it from scratch would pay for every
  announcement again; the language is skipped with an error instead.
- Spend more than `TTS_RENDER_BUDGET` TTS requests (repository variable,
  default 150, `0` = no limit). A language that would exceed it is skipped with
  an error, and the next run continues from what this one stored. Raise it for
  a deliberate full re-render.
- Ship stored renders it did not render itself (no key - e.g. a fork PR - or a
  skipped language) unless they match the definitions exactly. A language with
  stale restored audio has no files in that run's artifact.

Why a registry and not `actions/cache`: the cache is evicted after 7 days
unused and by LRU above 10 GB per repository - which the image build's Docker
layer cache fills on its own - and a cache written by a pull request is
invisible to `main`. A registry tag lives until it is deleted and every ref can
read it.

The package is public: any branch and any pull request, forks included, can
read it; only workflows of this repository can write it. Old stands are pruned
by `prune-sound-store.yaml` (manual, dry run by default; the rules are at the
top of that file). Base tags are never deleted.

The languages are the `ros2/src/openmower_bringup/config/sounds/sounds_<lang>.yaml` files; the tag
naming rules live in `.github/scripts/sound-store.sh`.

## Tooling

The engines, the renderer and the checks live in `soundctl`:
[`utils/soundctl/README.md`](../utils/soundctl/README.md) covers installing both
engines and their models/voices, auditioning a text with `say`, and validating or
rendering a definition from a checkout.
