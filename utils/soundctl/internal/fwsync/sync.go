package fwsync

import (
	"context"
	"errors"
	"fmt"
	"hash/crc32"
	"log/slog"
	"os"
	"time"

	"github.com/xtech/definitions-open-mower/golang/fileservice"
	"github.com/xtech/definitions-open-mower/golang/soundservice"
	"github.com/xtech/xbot_framework/xbot_service_interface_go/xbot"
)

// Options configures a sync run.
type Options struct {
	ConfigPath   string
	SoundIDsPath string
	BindIP       string
	PeerIP       string
	Heartbeat    time.Duration
	RPCTimeout   time.Duration
	Volume       int // master volume 0..100; < 0 leaves the firmware value unchanged

	// SoundsDir is the writable overlay that holds customised / re-rendered
	// files (on the mower /var/lib/openmower/data/sounds). It takes precedence over sound_path,
	// which stays read-only. Empty means "read everything from sound_path".
	SoundsDir string

	// SoundPath overrides the definition's sound_path when not empty. Only the
	// CLI --sound-path flag sets it (host runs from a checkout, where the
	// absolute image path of the YAML does not exist).
	SoundPath string

	// SoundCheckTimeout bounds the "does this board have sound hardware?" probe
	// (i.e. is the SoundService advertised). Zero uses defaultSoundCheckTimeout.
	SoundCheckTimeout time.Duration

	// Wait bounds the FileService discovery. It is deliberately separate from
	// the SoundService probe and starts when the wait for the FileService starts:
	// a service advertises only every xbot.AdvertisementInterval (10 s) once
	// the low level has been up for a minute, so a shorter window can miss a
	// perfectly healthy LL — and a budget shared with the probe makes it worse.
	// Zero waits as long as the caller's context allows.
	Wait time.Duration

	// Check reports what would be uploaded and changes nothing: no upload, no
	// definitions, no cleanup. It exists to answer "did the last sync arrive?"
	// (the per-file CRC is logged, which can be compared with the low level's own
	// `File: exists … (hash=…)` line).
	Check bool
}

// defaultSoundCheckTimeout bounds the SoundService probe when not overridden. It
// must cover the advertisement interval (a claimed service advertises slowly), but
// should not be so long that a soundless robot wastes the whole --wait window.
const defaultSoundCheckTimeout = 10 * time.Second

// soundCheckTimeout is the probe budget: a service that does not answer must not
// turn a successful sync into a hang.
func soundCheckTimeout(opts Options) time.Duration {
	if opts.SoundCheckTimeout > 0 {
		return opts.SoundCheckTimeout
	}
	return defaultSoundCheckTimeout
}

// reconnectTimeout is the budget for the reconnect that follows the definitions
// transaction. It spans several advertisement periods on purpose: the firmware has
// just restarted the service, and a claimed service advertises only every 10 s, so
// the probe budget would lose the master volume to a single dropped UDP packet.
func reconnectTimeout(opts Options) time.Duration {
	return 3 * soundCheckTimeout(opts)
}

// Sync uploads the MP3 files the definition references but the firmware is
// missing (or whose content hash differs), removes /sounds/ files that are no
// longer referenced, and pushes the sound definitions to the SoundService.
func Sync(ctx context.Context, opts Options) error {
	cfg, err := LoadConfig(opts.ConfigPath)
	if err != nil {
		return err
	}
	ids, err := LoadSoundIDs(opts.SoundIDsPath)
	if err != nil {
		return err
	}
	if errs := cfg.Validate(ids); len(errs) > 0 {
		for _, e := range errs {
			// Message, not an attribute: the reason is what a user reads, and a
			// quoted value would escape every quote inside it.
			slog.Error("invalid config: " + e)
		}
		return fmt.Errorf("invalid config: %d error(s)", len(errs))
	}
	// Uploads can overwrite files referenced by the running configuration.
	// Check that the replacement definitions fit before writing any files.
	encoded, err := encodeDefinitions(cfg)
	if err != nil {
		return err
	}

	// Resolve where the MP3s live: the writable overlay first, the shipped
	// image second (see Layout). Doing this before touching the robot means a
	// missing or stale file fails the run without side effects.
	layout := NewLayout(cfg, opts.SoundsDir)
	if opts.SoundPath != "" {
		layout.SoundPath = opts.SoundPath
	}
	// Renders whose sidecar no longer matches the definition are skipped, not
	// uploaded: the low level keeps the file it already has (it stays referenced in
	// the blob), so an older announcement keeps playing instead of a mismatched one.
	// That must never block the rest of the sync - `soundctl tts` is the fix.
	use, stale := resolveRenders(layout, cfg)

	// Validate the requested master volume up front: an out-of-range value must
	// fail the run before uploads, cleanup or SetDefinitions change the robot.
	if opts.Volume >= 0 {
		if err := validateVolume(opts.Volume); err != nil {
			return err
		}
	}

	// The SoundService only runs when the board has sound hardware, so probe it
	// first: a soundless robot is left completely untouched. It is never claimed,
	// because the high-level system owns it — pushing definitions and the volume
	// are one-way messages.
	soundTimeout := soundCheckTimeout(opts)
	soundCtx, cancel := context.WithTimeout(ctx, soundTimeout)
	ss, err := soundservice.Dial(soundCtx, xbot.Options{NoClaim: true, BindIP: opts.BindIP, PeerIP: opts.PeerIP})
	cancel()
	if err != nil {
		// A cancelled/deadline-exceeded parent context is an abort, not "no sound
		// hardware": propagate it so shutdowns and --wait expiries fail the run.
		if ctxErr := ctx.Err(); ctxErr != nil {
			return ctxErr
		}
		// Only the probe's own timeout means "this board has no SoundService";
		// anything else (bind or multicast-listen failure) is a real error.
		if !errors.Is(err, context.DeadlineExceeded) {
			return fmt.Errorf("SoundService probe: %w", err)
		}
		slog.Info("no SoundService reachable — nothing to configure", "timeout", soundTimeout)
		return nil
	}
	defer func() { _ = ss.Close() }()
	slog.Info("SoundService available", "addr", ss.Endpoint(),
		"hint", "pass it to 'soundctl play --addr' for instant playback")

	// The FileService is always present, so connecting to it doubles as the "LL is
	// up" gate: its discovery waits out the boot/update window (--wait). Connecting
	// claims it, which is fine — that is also how the MP3 upload gets its replies.
	// The window starts here (not at process start), so the probe above cannot eat
	// into it, and it must cover xbot's slow (10 s) advertisement interval.
	fsCtx := ctx
	if opts.Wait > 0 {
		var cancel context.CancelFunc
		fsCtx, cancel = context.WithTimeout(ctx, opts.Wait)
		defer cancel()
	}
	slog.Info("connecting to FileService", "bind", opts.BindIP, "wait", opts.Wait)
	fs, err := DialFileService(fsCtx, opts)
	if err != nil {
		return err
	}
	defer func() { _ = fs.Close() }()
	slog.Info("FileService connected")

	files := cfg.Files()
	reportStorage(ctx, fs, layout, use, files)
	if len(files) == 0 {
		slog.Info("no MP3 files in definition")
	} else {
		for _, file := range files {
			if err := ctx.Err(); err != nil {
				return err
			}
			if reason, ok := stale[file]; ok {
				slog.Warn("skipping a stale render", "file", file, "reason", reason)
				continue
			}
			local, ok := use[file]
			if !ok {
				var err error
				if local, err = layout.Find(file); err != nil {
					return err
				}
			}
			if err := uploadFile(ctx, fs, local, file, opts.Check); err != nil {
				return err
			}
		}
	}

	if opts.Check {
		slog.Info("check only: nothing was uploaded, no definitions sent, nothing removed")
		return nil
	}

	// Apply the new definitions before removing orphaned files: if SetDefinitions
	// fails, the firmware still runs the previous definitions, which must not
	// reference files that cleanup is about to delete.
	if err := applyDefinitions(ctx, encoded, opts, ss); err != nil {
		return err
	}

	if err := cleanup(ctx, fs, cfg); err != nil {
		return err
	}
	slog.Info("sync complete")
	return nil
}

func encodeDefinitions(cfg *Config) ([]byte, error) {
	blob, err := cfg.Blob()
	if err != nil {
		return nil, fmt.Errorf("marshal definitions: %w", err)
	}
	encoded := xbot.HeatshrinkEncode(blob)
	slog.Info("sound definitions", "sounds", len(cfg.Sounds), "json_bytes", len(blob), "compressed_bytes", len(encoded))

	/* The definitions travel as a single register transaction: one packet, one descriptor.
	   A value above that would be refused by the client, so say why instead of failing
	   with the transport error. */
	const maxDefinitionsBytes = xbot.MaxPacketSize - xbot.HeaderSize - xbot.DescriptorSize
	if len(encoded) > maxDefinitionsBytes {
		return nil, fmt.Errorf("sound definitions are %d bytes compressed, a single packet carries %d - "+
			"reduce the number of sounds or variants", len(encoded), maxDefinitionsBytes)
	}
	return encoded, nil
}

// applyDefinitions sends the sound-definitions blob (heatshrink-compressed) to
// the SoundService and, optionally, the master volume.
//
// The update is a configuration transaction, and the firmware restarts the service
// for it (Service::HandleConfigurationTransaction does Stop() followed by Start()).
// That is why the volume is sent over a fresh connection: the one used for the blob
// is stale afterwards. A failure there is only a warning — the definitions, which
// matter most, are already applied.
func applyDefinitions(ctx context.Context, encoded []byte, opts Options, ss *soundservice.Client) error {
	if err := ss.SetSoundDefinitions(encoded); err != nil {
		return fmt.Errorf("SetDefinitions: %w", err)
	}
	slog.Info("sound definitions sent")

	if opts.Volume < 0 {
		return nil
	}

	reconnectCtx, cancel := context.WithTimeout(ctx, reconnectTimeout(opts))
	ss, err := soundservice.Dial(reconnectCtx, xbot.Options{NoClaim: true, BindIP: opts.BindIP, PeerIP: opts.PeerIP})
	cancel()
	if err != nil {
		slog.Warn("could not reconnect after the restart — master volume not sent", "error", err)
		return nil
	}
	defer func() { _ = ss.Close() }()

	if err := ss.SendVolume(int8(opts.Volume)); err != nil {
		slog.Warn("could not send the master volume", "error", err)
		return nil
	}
	slog.Info("master volume sent", "volume", opts.Volume)
	return nil
}

// resolveRenders maps every render job to the file to upload and, for the jobs with
// no usable copy, to the reason. The copy that is uploaded is the most specific one
// whose sidecar still matches (Layout.FindRender), so a stale overlay render falls
// back to the render the image ships instead of silencing the announcement.
//
// Stale copies that were skipped in favour of a valid one are warned about: they
// are the leftover of a definition change, and only `soundctl tts` (or deleting
// them) cleans them up.
func resolveRenders(layout Layout, cfg *Config) (use map[string]string, stale map[string]string) {
	use = make(map[string]string)
	stale = make(map[string]string)
	for _, job := range cfg.RenderJobs() {
		path, shadowed, reason := layout.FindRender(job.File, job.Identity)
		if path == "" {
			stale[job.File] = reason
			continue
		}
		for _, s := range shadowed {
			slog.Warn("ignoring a stale render", "file", job.File, "path", s.Path, "reason", s.Reason,
				"using", path, "hint", "run 'soundctl tts --force' to refresh it, or delete the file")
		}
		use[job.File] = path
	}
	return use, stale
}

// reportStorage logs the low level's LittleFS usage and warns when the local sound
// set is bigger than what is still free. It never fails the sync: files whose hash
// already matches are not uploaded, so the real need is usually far smaller, and a
// full flash surfaces as a FileWrite error anyway.
func reportStorage(ctx context.Context, fs *fileservice.Client, layout Layout, use map[string]string, files []string) {
	raw, err := busyRetry(func() ([]uint32, error) { return fs.FileStats(ctx) })
	if err != nil {
		slog.Warn("could not read the low level's storage usage", "error", err)
		return
	}
	stats, err := ParseFileStats(raw)
	if err != nil {
		slog.Warn("unexpected FileStats answer", "error", err)
		return
	}
	slog.Info("low level storage", "usage", stats.String())

	var need uint64
	for _, file := range files {
		path, ok := use[file]
		if !ok {
			var err error
			if path, err = layout.Find(file); err != nil {
				continue
			}
		}
		if st, err := os.Stat(path); err == nil {
			need += uint64(st.Size())
		}
	}
	if need > uint64(stats.FreeBytes) {
		slog.Warn("the local sound set is bigger than the free space (already uploaded files are skipped, so this may still fit)",
			"set_bytes", need, "free_bytes", stats.FreeBytes)
	}
}

// crcHex renders the CRC the way the low level logs it (`%#010x`), so the two values
// can be compared by eye.
func crcHex(crc uint32) string { return fmt.Sprintf("%#010x", crc) }

type uploadFileService interface {
	FileExists(ctx context.Context, path string, crc uint32) (uint8, error)
	FileWrite(ctx context.Context, path string, offset uint32, data []byte, crc uint32) (int32, error)
}

func uploadFile(ctx context.Context, fs uploadFileService, localPath, remoteName string, check bool) error {
	data, err := os.ReadFile(localPath)
	if err != nil {
		return fmt.Errorf("read %s: %w", localPath, err)
	}

	// The firmware does not resample, so a file in the wrong format plays at the
	// wrong speed. A hand-made file may be intentional, so this only warns — but
	// loudly, because it is almost always a mistake.
	if info, err := ParseMP3(data); err != nil {
		slog.Warn("not a parsable MP3", "file", remoteName, "error", err)
	} else if !info.Is16kMono() {
		slog.Warn("MP3 is not 16 kHz mono — the firmware does not resample", "file", remoteName, "format", info.String())
	}

	crc := crc32.ChecksumIEEE(data)
	remote := "/sounds/" + remoteName

	exists, err := busyRetry(func() (uint8, error) { return fs.FileExists(ctx, remote, crc) })
	if err != nil {
		return fmt.Errorf("FileExists(%s): %w", remote, err)
	}
	if exists == 1 {
		slog.Debug("up to date", "file", remoteName, "crc", crcHex(crc))
		return nil
	}
	if check {
		// The low level says "no such file, or the hash differs". Its own log line
		// ("File: exists '<path>' -> 0 (hash=…)") shows which of the two, and the
		// crc here is what we compared against.
		slog.Info("would upload", "file", remoteName, "bytes", len(data), "crc", crcHex(crc))
		return nil
	}

	// The chunk size comes from the generated client: it knows the framing of the call.
	chunkSize := fileservice.MaxFileWriteData(remote)
	slog.Debug("uploading", "file", remoteName, "bytes", len(data), "crc", crcHex(crc), "chunk", chunkSize)
	for off := 0; off < len(data); off += chunkSize {
		end := off + chunkSize
		if end > len(data) {
			end = len(data)
		}
		chunk := data[off:end]
		isLast := end == len(data)
		var h uint32
		if isLast {
			h = crc
		}
		n, err := busyRetry(func() (int32, error) {
			return fs.FileWrite(ctx, remote, uint32(off), chunk, h)
		})
		if err != nil {
			return fmt.Errorf("FileWrite(%s @%d): %w", remote, off, err)
		}
		if !isLast && n != int32(len(chunk)) {
			return fmt.Errorf("FileWrite(%s @%d): short write %d != %d", remote, off, n, len(chunk))
		}
	}

	ok, err := busyRetry(func() (uint8, error) { return fs.FileExists(ctx, remote, crc) })
	if err != nil {
		return fmt.Errorf("verify FileExists(%s): %w", remote, err)
	}
	if ok != 1 {
		return fmt.Errorf("verify failed for %s", remote)
	}
	slog.Debug("uploaded", "file", remoteName)
	return nil
}

// cleanup removes any /sounds/ file that is no longer referenced by the
// definition (an orphan), so the firmware never keeps stale MP3s. It also logs
// what it finds so the sync run is easy to follow.
func cleanup(ctx context.Context, fs *fileservice.Client, cfg *Config) error {
	// Files the definition currently references.
	referenced := make(map[string]bool)
	for _, f := range cfg.Files() {
		referenced["/sounds/"+f] = true
	}

	existing, err := listAllFiles(ctx, fs)
	if err != nil {
		return fmt.Errorf("FileList: %w", err)
	}
	slog.Info("found files in /sounds/", "count", len(existing))

	var orphans []fileEntry
	for _, e := range existing {
		if !referenced[e.Path] {
			orphans = append(orphans, e)
		}
	}
	if len(orphans) == 0 {
		slog.Debug("no orphaned files")
		return nil
	}

	slog.Info("orphaned files", "count", len(orphans))
	for _, o := range orphans {
		ok, err := busyRetry(func() (uint8, error) { return fs.FileRemove(ctx, o.Path) })
		if err != nil {
			return fmt.Errorf("FileRemove(%s): %w", o.Path, err)
		}
		if ok == 0 {
			slog.Debug("removed orphan", "path", o.Path)
		} else {
			return fmt.Errorf("FileRemove(%s): firmware reported failure", o.Path)
		}
	}
	return nil
}

// listAllFiles pages through FileList until every /sounds/ entry is collected.
func listAllFiles(ctx context.Context, fs *fileservice.Client) ([]fileEntry, error) {
	var all []fileEntry
	var offset uint32
	for {
		raw, err := busyRetry(func() ([]byte, error) { return fs.FileList(ctx, "/sounds/", offset) })
		if err != nil {
			return nil, err
		}
		total, entries, err := parseFileList(raw)
		if err != nil {
			return nil, err
		}
		all = append(all, entries...)
		offset += uint32(len(entries))
		if len(entries) == 0 || offset >= total {
			break
		}
	}
	return all, nil
}
