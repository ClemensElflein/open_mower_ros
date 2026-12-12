// Package cli contains the soundctl command-line interface.
package cli

import (
	"context"
	"os"
	"os/signal"
	"syscall"

	"github.com/spf13/cobra"
)

// The installed bringup package supplies both the stock sounds and their firmware IDs.
const (
	// defaultSharePath locates the installed ROS 2 bringup package.
	defaultSharePath = "/opt/openmower/install/openmower_bringup/share/openmower_bringup"
	// defaultConfigPath selects the English definitions when the caller omits --config.
	defaultConfigPath = defaultSharePath + "/config/sounds/sounds_en.yaml"
	// defaultSoundIDsPath supplies the firmware enum values used to validate sound names.
	defaultSoundIDsPath = defaultSharePath + "/firmware/sound_service.json"
)

// version is what `soundctl version` prints and what `soundctl tts` writes into
// the sidecar's "generator" field.
var version = "dev"

// Execute runs the root command.
func Execute() error {
	root := newRootCmd()

	// One signal context for the whole run. Commands take it from cmd.Context(),
	// so Ctrl-C or SIGTERM also aborts what they are waiting for - a discovery
	// window, an upload chunk or a retry sleep - instead of only ending the
	// process between two steps.
	ctx, stop := signal.NotifyContext(context.Background(), os.Interrupt, syscall.SIGTERM)
	defer stop()

	// SilenceErrors keeps cobra from printing, so the one error line goes through the
	// (possibly prefixed) writer like every other line.
	err := root.ExecuteContext(ctx)
	if err != nil {
		printError(root, err)
	}
	return err
}

// newRootCmd assembles the subcommands and applies shared logging after flag parsing.
func newRootCmd() *cobra.Command {
	var logOpts logOptions

	root := &cobra.Command{
		Use:   "soundctl",
		Short: "Manage the OpenMower HW v2 sound definitions and MP3 files",
		Long: "Manage the sound definitions and MP3 files of an OpenMower HW v2 robot.\n" +
			"\n" +
			"\"sync\" and \"validate\" work on the sounds_*.yaml definition, \"tts\" renders its\n" +
			"tts: texts, \"say\" renders a single text locally and plays it, \"play\" and\n" +
			"\"stop\" trigger sounds on a running robot, and \"discover\" lists the services\n" +
			"the low level advertises (the first thing to look at when a sync cannot\n" +
			"reach it).\n" +
			"\n" +
			"Sound names, types and waveforms come from the shared SoundService definition\n" +
			"(sound_service.json, a git submodule of this repo); override its location with\n" +
			"--sound-ids when running outside the container.",
		SilenceUsage:  true,
		SilenceErrors: true,
		// The flags are parsed at this point, so this is the first place the log
		// format can be applied - and the last one before a command prints anything.
		PersistentPreRun: func(cmd *cobra.Command, _ []string) {
			logOpts.apply(cmd)
		},
	}
	logOpts.register(root)
	root.AddCommand(newSyncCmd(), newStorageCmd(), newValidateCmd(), newTTSCmd(), newVersionCmd(), newPlayCmd(), newStopCmd(), newDiscoverCmd(), newSayCmd())
	return root
}
