package cli

import (
	"github.com/spf13/cobra"

	"github.com/ClemensElflein/open_mower_ros/utils/soundctl/internal/fwsync"
)

// soundPathHelp describes the shared override for the read-only sound directory.
const soundPathHelp = "override the YAML sound_path (for a checkout or custom install prefix)"

// newLayout resolves files like the runtime does. soundPath overrides the
// definition's sound_path when it is not empty, overlay is the writable
// --sounds-dir (may be empty).
func newLayout(cfg *fwsync.Config, soundPath, overlay string) fwsync.Layout {
	layout := fwsync.NewLayout(cfg, overlay)
	if soundPath != "" {
		layout.SoundPath = soundPath
	}
	return layout
}

// layoutFlag registers --sound-path on cmd.
func layoutFlag(cmd *cobra.Command, target *string) {
	cmd.Flags().StringVar(target, "sound-path", "", soundPathHelp)
}
